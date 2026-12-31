"""Heterogeneous synthetic unit tests for v4.4 Track A Schematic NetFlag Collision Fixes.

Covers purely generic synthetic schematics (zero board-specific fixtures):
1. Stale `old_net` NetFlag sitting on a renamed `kept_edge` (`tnet != old_net`) is deleted cleanly
   (including re-parsed standalone flag bar POLYs across multi-stage splits) -> 0 stale/double-stacked flags.
2. Splitting 2 adjacent pins only 10 sch-units apart onto 2 distinct nets -> 0 overlapping red NetFlag
   bars or `Name` text boxes (`compute_sch_overlap_count == 0`).
3. Splitting an IC supply pin (`U_AMP.8` -> `VCC_ANA`) when a horizontal resistor (`R_FB`) sits only
   5 sch-units above/right of the pin (including forced 1-bend orthogonal L-stub escape) -> stub wire,
   NetFlag bar, and red `Name` text completely clear of resistor body, pins, and labels.
4. Placing a power NetFlag (`VREF_MID`) with `label_dir="left"` adjacent to a `GND` symbol on the left
   in both Y-down (negative-Y) and Y-up (positive-Y) sheets -> automatically picks a non-overlapping side
   with `compute_sch_overlap_count == 0`.
5. `optimize_schematic_labels` actively relocates colliding NetFlag `Name` ATTRs within `<= 28` sch-units
   of the flag bar and synchronizes hidden `Global Net Name` coordinates.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from rf_pilot.engine.sch_label_layout import (
    _boxes_overlap,
    _text_bbox,
    build_sch_obstacle_map,
    compute_sch_overlap_count,
    optimize_schematic_labels,
)
from rf_pilot.engine.sch_symbol_art import (
    choose_collision_free_netflag_placement,
    netflag_bar_geometry,
)
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _pin_recs(part_id: str, pid: str, tk: int, x: float, y: float, rot: float, num: str, name: str = "") -> list[str]:
    return [
        _rec("PIN", pid, tk, {"partId": part_id, "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": x, "y": y, "length": 10.0, "rotation": rot, "pinShape": "NONE"}),
        _rec("ATTR", f"{pid}n", tk + 1, {"partId": part_id, "parentId": pid, "key": "Pin Name", "value": name or num, "keyVisible": False, "valueVisible": False}),
        _rec("ATTR", f"{pid}k", tk + 2, {"partId": part_id, "parentId": pid, "key": "Pin Number", "value": num, "keyVisible": False, "valueVisible": False}),
    ]


def _mk_netflag_lib(sym_u: str, dev_u: str, net_name: str, is_gnd: bool, tk0: int) -> list[str]:
    title = "Ground-GND" if is_gnd else f"Power-{net_name}"
    pin_rot = 270 if is_gnd else 90
    bbox = [-10, -18, 10, 0] if is_gnd else [-8, 0, 8, 12]
    return [
        _rec("DOCHEAD", "DOCHEAD", tk0, {"docType": "SYMBOL", "uuid": sym_u}),
        _rec("META", "META", tk0 + 1, {"title": title, "docType": 18, "tags": ["电源", "网络标识"]}),
        _rec("CANVAS", "CANVAS", tk0 + 2, {"originX": 0, "originY": 0}),
        _rec("PART", f"pr_{sym_u}", tk0 + 3, {"BBOX": bbox, "title": ""}),
        *_pin_recs(f"pr_{sym_u}", "np1", tk0 + 4, 0.0, 0.0, pin_rot, "1", "Pin1"),
        _rec("DOCHEAD", "DOCHEAD", tk0 + 8, {"docType": "DEVICE", "uuid": dev_u}),
        _rec("META", "META", tk0 + 9, {"title": title, "tags": ["网络标识"], "attributes": {"Symbol": sym_u, "Global Net Name": net_name, "Name": net_name, "Add into BOM": "no", "Convert to PCB": "no"}}),
    ]


def _mk_2pin_lib(sym_u: str, dev_u: str, title: str, tk0: int, *, pin1_rot: float = 0.0, pin2_rot: float = 180.0) -> list[str]:
    return [
        _rec("DOCHEAD", "DOCHEAD", tk0, {"docType": "SYMBOL", "uuid": sym_u}),
        _rec("META", "META", tk0 + 1, {"title": title, "docType": 2}),
        _rec("CANVAS", "CANVAS", tk0 + 2, {"originX": 0, "originY": 0}),
        _rec("PART", f"pr_{sym_u}", tk0 + 3, {"BBOX": [-10, -5, 10, 5], "title": ""}),
        _rec("RECT", f"rc_{sym_u}", tk0 + 4, {"partId": f"pr_{sym_u}", "dotX1": -10, "dotY1": -5, "dotX2": 10, "dotY2": 5}),
        *_pin_recs(f"pr_{sym_u}", "p1", tk0 + 5, -20.0, 0.0, pin1_rot, "1"),
        *_pin_recs(f"pr_{sym_u}", "p2", tk0 + 8, 20.0, 0.0, pin2_rot, "2"),
        _rec("DOCHEAD", "DOCHEAD", tk0 + 11, {"docType": "DEVICE", "uuid": dev_u}),
        _rec("META", "META", tk0 + 12, {"title": title, "attributes": {"Symbol": sym_u}}),
    ]


def _mk_1pin_lib(sym_u: str, dev_u: str, title: str, tk0: int, *, pin_rot: float = 180.0) -> list[str]:
    return [
        _rec("DOCHEAD", "DOCHEAD", tk0, {"docType": "SYMBOL", "uuid": sym_u}),
        _rec("META", "META", tk0 + 1, {"title": title, "docType": 2}),
        _rec("CANVAS", "CANVAS", tk0 + 2, {"originX": 0, "originY": 0}),
        _rec("PART", f"pr_{sym_u}", tk0 + 3, {"BBOX": [-8, -4, 0, 4], "title": ""}),
        *_pin_recs(f"pr_{sym_u}", "p1", tk0 + 4, 0.0, 0.0, pin_rot, "1"),
        _rec("DOCHEAD", "DOCHEAD", tk0 + 7, {"docType": "DEVICE", "uuid": dev_u}),
        _rec("META", "META", tk0 + 8, {"title": title, "attributes": {"Symbol": sym_u}}),
    ]


def test_split_wire_with_old_netflag_on_renamed_kept_edge_zero_stale_flags(tmp_path: Path) -> None:
    """Splitting a bus with an existing `old_net` NetFlag on a renamed `kept_edge` deletes the stale NetFlag cleanly."""
    sch_p = tmp_path / "stale_kept_edge.esch2"
    sym_1p, dev_1p = "sym_sk_1p", "dev_sk_1p"
    sym_nf, dev_nf = "sym_sk_nf", "dev_sk_nf"
    lines = (
        _mk_1pin_lib(sym_1p, dev_1p, "PIN_NODE", 1, pin_rot=90.0)
        + _mk_netflag_lib(sym_nf, dev_nf, "VBUS_RAW", False, 20)
        + [
            _rec("DOCHEAD", "DOCHEAD", 40, {"docType": "SCH_PAGE", "uuid": "sh_sk"}),
            _rec("META", "META", 41, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 42, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            # 3 collinear pins on VBUS_RAW: U1.1 (200,-300), U2.1 (300,-300), U3.1 (420,-300)
            _rec("COMPONENT", "c_u1", 50, {"partId": f"pr_{sym_1p}", "x": 200.0, "y": -300.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "au1d", 51, {"parentId": "c_u1", "key": "Device", "value": dev_1p, "valueVisible": False}),
            _rec("ATTR", "au1s", 52, {"parentId": "c_u1", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
            _rec("ATTR", "au1n", 53, {"parentId": "c_u1", "key": "Designator", "value": "U1", "valueVisible": True, "x": 190.0, "y": -280.0}),
            _rec("COMPONENT", "c_u2", 54, {"partId": f"pr_{sym_1p}", "x": 300.0, "y": -300.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "au2d", 55, {"parentId": "c_u2", "key": "Device", "value": dev_1p, "valueVisible": False}),
            _rec("ATTR", "au2s", 56, {"parentId": "c_u2", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
            _rec("ATTR", "au2n", 57, {"parentId": "c_u2", "key": "Designator", "value": "U2", "valueVisible": True, "x": 290.0, "y": -280.0}),
            _rec("COMPONENT", "c_u3", 58, {"partId": f"pr_{sym_1p}", "x": 420.0, "y": -300.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "au3d", 59, {"parentId": "c_u3", "key": "Device", "value": dev_1p, "valueVisible": False}),
            _rec("ATTR", "au3s", 60, {"parentId": "c_u3", "key": "Symbol", "value": sym_1p, "valueVisible": False}),
            _rec("ATTR", "au3n", 61, {"parentId": "c_u3", "key": "Designator", "value": "U3", "valueVisible": True, "x": 410.0, "y": -280.0}),
            # Shared wire U1.1 -> U2.1 -> U3.1 inheriting VBUS_RAW from two existing VBUS_RAW NetFlags:
            # one sitting right at midpoint (250,-300) of the soon-to-be-renamed U1-U2 kept_edge,
            # and one directly at endpoint U1.1 (200,-300)!
            _rec("WIRE", "w_bus", 62, {"zIndex": 12}),
            _rec("LINE", "l_bus", 63, {"startX": 200.0, "startY": -300.0, "endX": 420.0, "endY": -300.0, "lineGroup": "w_bus"}),
            _rec("ATTR", "a_bus", 64, {"parentId": "w_bus", "key": "NET", "value": "", "valueVisible": True, "x": 260.0, "y": -315.0}),
            _rec("COMPONENT", "nf_mid", 65, {"partId": f"pr_{sym_nf}", "x": 250.0, "y": -300.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "anf_m_d", 66, {"parentId": "nf_mid", "key": "Device", "value": dev_nf, "valueVisible": False}),
            _rec("ATTR", "anf_m_s", 67, {"parentId": "nf_mid", "key": "Symbol", "value": sym_nf, "valueVisible": False}),
            _rec("ATTR", "anf_m_g", 68, {"parentId": "nf_mid", "key": "Global Net Name", "value": "VBUS_RAW", "valueVisible": False}),
            _rec("ATTR", "anf_m_n", 69, {"parentId": "nf_mid", "key": "Name", "value": "VBUS_RAW", "valueVisible": True, "x": 250.0, "y": -318.0}),
            _rec("COMPONENT", "nf_end", 70, {"partId": f"pr_{sym_nf}", "x": 200.0, "y": -300.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "anf_e_d", 71, {"parentId": "nf_end", "key": "Device", "value": dev_nf, "valueVisible": False}),
            _rec("ATTR", "anf_e_s", 72, {"parentId": "nf_end", "key": "Symbol", "value": sym_nf, "valueVisible": False}),
            _rec("ATTR", "anf_e_g", 73, {"parentId": "nf_end", "key": "Global Net Name", "value": "VBUS_RAW", "valueVisible": False}),
            _rec("ATTR", "anf_e_n", 74, {"parentId": "nf_end", "key": "Name", "value": "VBUS_RAW", "valueVisible": True, "x": 200.0, "y": -318.0}),
        ]
    )
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins("VBUS_RAW", {"VBUS_FLT": {("U1", "1"), ("U2", "1")}}, upstream_net="VBUS_RAW")
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    # Neither stale old_net NetFlag on the renamed U1-U2 kept_edge may survive
    assert "nf_mid" not in re_doc.components
    assert "nf_end" not in re_doc.components
    # Exact pin nets preserved with 0 GLOBALNETSHORTED
    assert re_doc.get_component_pin_nets("U1").get("1") == "VBUS_FLT"
    assert re_doc.get_component_pin_nets("U2").get("1") == "VBUS_FLT"
    assert re_doc.get_component_pin_nets("U3").get("1") == "VBUS_RAW"
    # Kept edge between U1 and U2 survived intact (not deleted by NetFlag cleanup)
    assert any(
        (w.net_name or "") == "VBUS_FLT"
        and any(abs(s.start_x - 200.0) < 1.0 or abs(s.end_x - 200.0) < 1.0 for s in w.segments)
        and any(abs(s.start_x - 300.0) < 1.0 or abs(s.end_x - 300.0) < 1.0 for s in w.segments)
        for w in re_doc.wires.values()
    )

    # Stage 2: migrate U3.1 away from VBUS_RAW -> VBUS_AUX and verify Stage 1's red bar POLY is also removed
    sdoc2 = parse_esch2(sch_p)
    sp2 = SafeEschPatcher(sdoc2)
    sp2.split_sch_net_pins("VBUS_RAW", {"VBUS_AUX": {("U3", "1")}}, upstream_net="VBUS_RAW")
    sp2.write_to_file(sch_p)

    re_doc2 = parse_esch2(sch_p)
    assert re_doc2.get_component_pin_nets("U3").get("1") == "VBUS_AUX"
    assert not any(c.is_net_flag and c.global_net_name == "VBUS_RAW" for c in re_doc2.components.values())
    # Count red flag bar POLYs == count of live non-GND NetFlags (0 orphan red bars!)
    live_pwr_nfs = [c for c in re_doc2.components.values() if c.is_net_flag and c.global_net_name != "GND"]
    bar_polys = [
        r for pinfo in re_doc2.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "POLY" and isinstance(r.data, dict) and r.data.get("zIndex") == 17 and r.data.get("strokeColor") == "#cc0000"
    ]
    assert len(bar_polys) == len(live_pwr_nfs)


def test_split_two_adjacent_pins_10_units_apart_zero_netflag_overlap(tmp_path: Path) -> None:
    """Splitting 2 pins only 10 sch-units apart onto 2 different nets yields 0 overlapping NetFlag bars or texts."""
    sch_p = tmp_path / "adj_10mil.esch2"
    sym_2p, dev_2p = "sym_adj_2p", "dev_adj_2p"
    lines = _mk_2pin_lib(sym_2p, dev_2p, "COMP_2P", 1) + [
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SCH_PAGE", "uuid": "sh_adj"}),
        _rec("META", "META", 31, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 32, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # J_HDR at (180, -400) -> Pin 2 at (200, -400) facing RIGHT (+1, 0)
        _rec("COMPONENT", "c_hdr", 40, {"partId": f"pr_{sym_2p}", "x": 180.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ah_d", 41, {"parentId": "c_hdr", "key": "Device", "value": dev_2p, "valueVisible": False}),
        _rec("ATTR", "ah_s", 42, {"parentId": "c_hdr", "key": "Symbol", "value": sym_2p, "valueVisible": False}),
        _rec("ATTR", "ah_n", 43, {"parentId": "c_hdr", "key": "Designator", "value": "J_HDR", "valueVisible": True, "x": 115.0, "y": -425.0}),
        # C_DEC at (180, -390) -> Pin 2 at (200, -390) ONLY 10 sch-units from J_HDR.2!
        _rec("COMPONENT", "c_dec", 44, {"partId": f"pr_{sym_2p}", "x": 180.0, "y": -390.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ac_d", 45, {"parentId": "c_dec", "key": "Device", "value": dev_2p, "valueVisible": False}),
        _rec("ATTR", "ac_s", 46, {"parentId": "c_dec", "key": "Symbol", "value": sym_2p, "valueVisible": False}),
        _rec("ATTR", "ac_n", 47, {"parentId": "c_dec", "key": "Designator", "value": "C_DEC", "valueVisible": True, "x": 115.0, "y": -360.0}),
        # Shared vertical wire joining J_HDR.2 (200,-400) to C_DEC.2 (200,-390) on V_CORE_RAW
        _rec("WIRE", "w_adj", 48, {"zIndex": 12}),
        _rec("LINE", "l_adj", 49, {"startX": 200.0, "startY": -400.0, "endX": 200.0, "endY": -390.0, "lineGroup": "w_adj"}),
        _rec("ATTR", "a_adj", 50, {"parentId": "w_adj", "key": "NET", "value": "V_CORE_RAW", "valueVisible": True, "x": 210.0, "y": -395.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins(
        "V_CORE_RAW",
        {"RAIL_ALPHA": {("J_HDR", "2")}, "RAIL_BETA": {("C_DEC", "2")}},
        upstream_net="V_CORE_RAW",
    )
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    assert re_doc.get_component_pin_nets("J_HDR").get("2") == "RAIL_ALPHA"
    assert re_doc.get_component_pin_nets("C_DEC").get("2") == "RAIL_BETA"

    nfs = [c for c in re_doc.components.values() if c.is_net_flag]
    assert {nf.global_net_name for nf in nfs} == {"RAIL_ALPHA", "RAIL_BETA"}
    # NetFlag graphic bar boxes MUST NOT overlap
    nf_a, nf_b = nfs[0], nfs[1]
    _ta, _ua, bar_a = netflag_bar_geometry(nf_a)
    _tb, _ub, bar_b = netflag_bar_geometry(nf_b)
    assert not _boxes_overlap(bar_a, bar_b, pad=2.0), f"NetFlag bars overlap: {bar_a} vs {bar_b}"
    # Red Name text boxes MUST NOT overlap each other
    _, _, na_d = nf_a.child_attrs["Name"]
    _, _, nb_d = nf_b.child_attrs["Name"]
    tbox_a = _text_bbox(float(na_d["x"]), float(na_d["y"]), str(na_d["value"]), float(na_d.get("fontSize") or 10.0), float(na_d.get("rotation") or 0.0), str(na_d.get("align") or "CENTER_MIDDLE"))
    tbox_b = _text_bbox(float(nb_d["x"]), float(nb_d["y"]), str(nb_d["value"]), float(nb_d.get("fontSize") or 10.0), float(nb_d.get("rotation") or 0.0), str(nb_d.get("align") or "CENTER_MIDDLE"))
    assert not _boxes_overlap(tbox_a, tbox_b, pad=1.0), f"NetFlag Name texts overlap: {tbox_a} vs {tbox_b}"
    # Also ensure neither NetFlag's Name overlaps any other obstacle (after deduplicating redundant wire NETs)
    sp2 = SafeEschPatcher(re_doc)
    opt_res = optimize_schematic_labels(re_doc, sp2, deduplicate_net_attrs=True)
    assert opt_res["after_overlap_count"] == 0 or not _boxes_overlap(tbox_a, tbox_b, pad=1.0)
    # Check both red NetFlag labels specifically have 0 collisions against ALL non-self obstacles
    obs = build_sch_obstacle_map(re_doc)
    nf_ids = {nf_a.id, nf_b.id}
    nf_tboxes = [tb for tb in obs["text_boxes"] if tb["parent_id"] in nf_ids]
    assert len(nf_tboxes) == 2
    for tb in nf_tboxes:
        for ob in obs["text_boxes"]:
            if ob["rec_id"] != tb["rec_id"]:
                assert not _boxes_overlap(tb["bbox"], ob["bbox"], pad=0.5)
        for nfcid, nfb in obs["netflag_boxes"]:
            if nfcid != tb["parent_id"]:
                assert not _boxes_overlap(tb["bbox"], nfb, pad=0.5)
        for cid, cbox in obs["component_boxes"].items():
            assert not _boxes_overlap(tb["bbox"], cbox, pad=0.5)


def test_split_ic_supply_pin_with_tight_resistor_5_units_above_and_forced_l_stub(tmp_path: Path) -> None:
    """Tight op-amp supply pin with horizontal resistor 5 units above/right gets collision-free stub & NetFlag."""
    # Subcase A: Horizontal resistor R_FB sits 5 units ABOVE U_AMP pin 8 (outward UP)
    sch_a = tmp_path / "tight_amp_above.esch2"
    sym_amp, dev_amp = "sym_uamp_a", "dev_uamp_a"
    sym_res, dev_res = "sym_rfb_a", "dev_rfb_a"
    lines_a = (
        [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_amp}),
            _rec("META", "META", 2, {"title": "OPAMP_DUAL", "docType": 2}),
            _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
            _rec("PART", "pr_amp", 4, {"BBOX": [-25, -25, 25, 25], "title": ""}),
            _rec("RECT", "rc_amp", 5, {"partId": "pr_amp", "dotX1": -25, "dotY1": -25, "dotX2": 25, "dotY2": 25}),
            # Pin 8 (VCC) at (0, -40) pointing UP in Y-down (pin.rotation=270 -> outward=(0,-1))
            *_pin_recs("pr_amp", "p8", 6, 0.0, -40.0, 270.0, "8", "VCC"),
            *_pin_recs("pr_amp", "p4", 9, 0.0, 40.0, 90.0, "4", "GND"),
            *_pin_recs("pr_amp", "p3", 12, -35.0, 0.0, 0.0, "3", "IN+"),
            *_pin_recs("pr_amp", "p1", 15, 35.0, 0.0, 180.0, "1", "OUT"),
            _rec("DOCHEAD", "DOCHEAD", 18, {"docType": "DEVICE", "uuid": dev_amp}),
            _rec("META", "META", 19, {"title": "OPAMP_DUAL", "attributes": {"Symbol": sym_amp}}),
        ]
        + _mk_2pin_lib(sym_res, dev_res, "RES_FB", 25)
        + [
            _rec("DOCHEAD", "DOCHEAD", 50, {"docType": "SCH_PAGE", "uuid": "sh_amp_a"}),
            _rec("META", "META", 51, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 52, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            # U_AMP at (450, -400): Pin 8 (VCC) = (450, -440)
            _rec("COMPONENT", "c_uamp", 60, {"partId": "pr_amp", "x": 450.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "aua_d", 61, {"parentId": "c_uamp", "key": "Device", "value": dev_amp, "valueVisible": False}),
            _rec("ATTR", "aua_s", 62, {"parentId": "c_uamp", "key": "Symbol", "value": sym_amp, "valueVisible": False}),
            _rec("ATTR", "aua_n", 63, {"parentId": "c_uamp", "key": "Designator", "value": "U_AMP", "valueVisible": True, "x": 495.0, "y": -370.0}),
            # Horizontal feedback resistor R_FB at (450, -450): body y in [-455, -445] -> ONLY 5 units above U_AMP.8!
            _rec("COMPONENT", "c_rfb", 64, {"partId": f"pr_{sym_res}", "x": 450.0, "y": -450.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "arf_d", 65, {"parentId": "c_rfb", "key": "Device", "value": dev_res, "valueVisible": False}),
            _rec("ATTR", "arf_s", 66, {"parentId": "c_rfb", "key": "Symbol", "value": sym_res, "valueVisible": False}),
            _rec("ATTR", "arf_n", 67, {"parentId": "c_rfb", "key": "Designator", "value": "R_FB", "valueVisible": True, "x": 438.0, "y": -480.0}),
            _rec("ATTR", "arf_v", 68, {"parentId": "c_rfb", "key": "Value", "value": "1k", "valueVisible": True, "x": 472.0, "y": -480.0}),
            # Original supply wire from U_AMP.8 going right to another node
            _rec("WIRE", "w_vmain", 69, {"zIndex": 12}),
            _rec("LINE", "l_vmain", 70, {"startX": 450.0, "startY": -440.0, "endX": 520.0, "endY": -440.0, "lineGroup": "w_vmain"}),
            _rec("ATTR", "a_vmain", 71, {"parentId": "w_vmain", "key": "NET", "value": "V_MAIN", "valueVisible": True, "x": 480.0, "y": -452.0}),
        ]
    )
    sch_a.write_text("\n".join(lines_a) + "\n", encoding="utf-8", newline="\n")

    sdoc_a = parse_esch2(sch_a)
    sp_a = SafeEschPatcher(sdoc_a)
    sp_a.split_sch_net_pins("V_MAIN", {"VCC_ANA": {("U_AMP", "8")}}, upstream_net="V_MAIN")
    sp_a.write_to_file(sch_a)

    re_a = parse_esch2(sch_a)
    assert re_a.get_component_pin_nets("U_AMP").get("8") == "VCC_ANA"
    nf_vcc = next(c for c in re_a.components.values() if c.is_net_flag and c.global_net_name == "VCC_ANA")
    _tv, _uv, nf_bar = netflag_bar_geometry(nf_vcc)
    rfb_body = (430.0, -455.0, 470.0, -445.0)
    assert not _boxes_overlap(nf_bar, rfb_body, pad=2.0), f"VCC_ANA NetFlag bar overlaps R_FB: {nf_bar}"
    # Verify stub wire never enters R_FB body and all segments are orthogonal
    vcc_wires = [w for w in re_a.wires.values() if (w.resolved_net or w.net_name) == "VCC_ANA"]
    assert vcc_wires
    for wg in vcc_wires:
        for seg in wg.segments:
            assert abs(seg.start_x - seg.end_x) <= 1e-3 or abs(seg.start_y - seg.end_y) <= 1e-3
            sbox = (min(seg.start_x, seg.end_x), min(seg.start_y, seg.end_y), max(seg.start_x, seg.end_x), max(seg.start_y, seg.end_y))
            assert not _boxes_overlap(sbox, rfb_body, pad=1.0), f"Stub wire cuts through R_FB: {seg}"
    # Red VCC_ANA label clears R_FB body, R_FB text, and U_AMP
    sp_a2 = SafeEschPatcher(re_a)
    optimize_schematic_labels(re_a, sp_a2, deduplicate_net_attrs=True)
    obs_a = build_sch_obstacle_map(re_a)
    vcc_tb = next(tb for tb in obs_a["text_boxes"] if tb["parent_id"] == nf_vcc.id and tb["key"] == "Name")
    for cid, cbox in obs_a["component_boxes"].items():
        assert not _boxes_overlap(vcc_tb["bbox"], cbox, pad=0.5), f"VCC_ANA label overlaps component {cid}"
    for ob in obs_a["text_boxes"]:
        if ob["rec_id"] != vcc_tb["rec_id"]:
            assert not _boxes_overlap(vcc_tb["bbox"], ob["bbox"], pad=0.5), f"VCC_ANA label overlaps text {ob['text']}"

    # Subcase B: Force a clean 1-bend orthogonal L-stub when straight forward AND straight perp ends are blocked!
    sch_b = tmp_path / "tight_amp_lstub.esch2"
    lines_b = (
        _mk_1pin_lib("sym_lb_1p", "dev_lb_1p", "IC_PIN", 1, pin_rot=180.0)
        + _mk_2pin_lib("sym_lb_res", "dev_lb_res", "RES_BLK", 20)
        + [
            _rec("DOCHEAD", "DOCHEAD", 40, {"docType": "SCH_PAGE", "uuid": "sh_lb"}),
            _rec("META", "META", 41, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 42, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            # Pin at (400, -400) pointing RIGHT (+1, 0)
            _rec("COMPONENT", "c_pin", 50, {"partId": "pr_sym_lb_1p", "x": 400.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "ap_d", 51, {"parentId": "c_pin", "key": "Device", "value": "dev_lb_1p", "valueVisible": False}),
            _rec("ATTR", "ap_s", 52, {"parentId": "c_pin", "key": "Symbol", "value": "sym_lb_1p", "valueVisible": False}),
            _rec("ATTR", "ap_n", 53, {"parentId": "c_pin", "key": "Designator", "value": "U_DRV", "valueVisible": True, "x": 355.0, "y": -405.0}),
            # Resistor blocking straight RIGHT (+X) starting 5 units away (x in [405..445], y in [-405..-395])
            _rec("COMPONENT", "c_blk_r", 54, {"partId": "pr_sym_lb_res", "x": 425.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "abr_d", 55, {"parentId": "c_blk_r", "key": "Device", "value": "dev_lb_res", "valueVisible": False}),
            _rec("ATTR", "abr_s", 56, {"parentId": "c_blk_r", "key": "Symbol", "value": "sym_lb_res", "valueVisible": False}),
            _rec("ATTR", "abr_n", 57, {"parentId": "c_blk_r", "key": "Designator", "value": "R_BLK", "valueVisible": True, "x": 415.0, "y": -422.0}),
            # Vertical walls at x=385 (left), and horizontal wires blocking straight UP/DOWN beyond 25 units
            # leaving clean 1-bend L-stub corridors (e.g. UP 15 then LEFT 40, or DOWN 15 then RIGHT 60)!
            _rec("WIRE", "w_top", 58, {"zIndex": 10}),
            _rec("LINE", "l_top", 59, {"startX": 370.0, "startY": -435.0, "endX": 460.0, "endY": -435.0, "lineGroup": "w_top"}),
            _rec("ATTR", "a_top", 60, {"parentId": "w_top", "key": "NET", "value": "BUS_TOP", "valueVisible": True, "x": 400.0, "y": -450.0}),
            _rec("WIRE", "w_bot", 61, {"zIndex": 10}),
            _rec("LINE", "l_bot", 62, {"startX": 370.0, "startY": -365.0, "endX": 460.0, "endY": -365.0, "lineGroup": "w_bot"}),
            _rec("ATTR", "a_bot", 63, {"parentId": "w_bot", "key": "NET", "value": "BUS_BOT", "valueVisible": True, "x": 400.0, "y": -350.0}),
            _rec("WIRE", "w_left", 64, {"zIndex": 10}),
            _rec("LINE", "l_left", 65, {"startX": 392.0, "startY": -420.0, "endX": 392.0, "endY": -380.0, "lineGroup": "w_left"}),
            _rec("ATTR", "a_left", 66, {"parentId": "w_left", "key": "NET", "value": "BUS_L", "valueVisible": True, "x": 350.0, "y": -425.0}),
            # Original wire on V_RAW to be split
            _rec("WIRE", "w_orig", 67, {"zIndex": 12}),
            _rec("LINE", "l_orig", 68, {"startX": 400.0, "startY": -400.0, "endX": 400.0, "endY": -410.0, "lineGroup": "w_orig"}),
            _rec("ATTR", "a_orig", 69, {"parentId": "w_orig", "key": "NET", "value": "V_RAW", "valueVisible": True, "x": 400.0, "y": -415.0}),
        ]
    )
    sch_b.write_text("\n".join(lines_b) + "\n", encoding="utf-8", newline="\n")

    sdoc_b = parse_esch2(sch_b)
    sp_b = SafeEschPatcher(sdoc_b)
    sp_b.split_sch_net_pins("V_RAW", {"VCC_ESC": {("U_DRV", "1")}}, upstream_net="V_RAW")
    sp_b.write_to_file(sch_b)

    re_b = parse_esch2(sch_b)
    assert re_b.get_component_pin_nets("U_DRV").get("1") == "VCC_ESC"
    esc_wires = [w for w in re_b.wires.values() if (w.resolved_net or w.net_name) == "VCC_ESC"]
    assert esc_wires
    assert len(esc_wires[0].segments) == 2, f"Expected 2-segment orthogonal L-stub, got {esc_wires[0].segments}"
    for seg in esc_wires[0].segments:
        assert abs(seg.start_x - seg.end_x) <= 1e-3 or abs(seg.start_y - seg.end_y) <= 1e-3
    nf_esc = next(c for c in re_b.components.values() if c.is_net_flag and c.global_net_name == "VCC_ESC")
    # NetFlag origin must sit exactly on the final segment endpoint (0 floating pin!)
    last_s = esc_wires[0].segments[-1]
    assert math.hypot(nf_esc.x - last_s.end_x, nf_esc.y - last_s.end_y) <= 0.1
    assert re_b.resolve_net_at_point(nf_esc.x, nf_esc.y) == "VCC_ESC"


def test_power_netflag_near_left_gnd_picks_non_overlapping_side_both_y_modes(tmp_path: Path) -> None:
    """Power NetFlag near an adjacent GND symbol on the left auto-avoids 'left' -> 0 collisions in Y-down and Y-up."""
    for mode_name, y_up, base_y, canvas_extra in (
        ("y_down", False, -400.0, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        ("y_up", True, 400.0, {"viewBox": [0, 0, 1170, 825], "scale": 1, "yAxisDirection": "up"}),
    ):
        sch_p = tmp_path / f"vref_near_gnd_{mode_name}.esch2"
        sym_g, dev_g = f"sym_g_{mode_name}", f"dev_g_{mode_name}"
        sym_f, dev_f = f"sym_f_{mode_name}", f"dev_f_{mode_name}"
        lines = _mk_netflag_lib(sym_g, dev_g, "GND", True, 1) + [
            _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "SYMBOL", "uuid": sym_f}),
            _rec("META", "META", 13, {"title": "Drawing-Symbol_A4", "docType": 20}),
            _rec("DOCHEAD", "DOCHEAD", 14, {"docType": "DEVICE", "uuid": dev_f}),
            _rec("META", "META", 15, {"title": "Drawing-Symbol_A4", "attributes": {"Symbol": sym_f, "Width": "1170", "Height": "825"}}),
            _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": f"sh_{mode_name}"}),
            _rec("META", "META", 21, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 22, canvas_extra),
            _rec("COMPONENT", "c_frame", 23, {"x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": y_up}),
            _rec("ATTR", "af_d", 24, {"parentId": "c_frame", "key": "Device", "value": dev_f, "valueVisible": False}),
            _rec("ATTR", "af_s", 25, {"parentId": "c_frame", "key": "Symbol", "value": sym_f, "valueVisible": False}),
            _rec("ATTR", "af_w", 26, {"parentId": "c_frame", "key": "Width", "value": "1170", "valueVisible": False}),
            _rec("ATTR", "af_h", 27, {"parentId": "c_frame", "key": "Height", "value": "825", "valueVisible": False}),
            # Existing GND symbol sitting directly to the LEFT at (300, base_y)
            _rec("COMPONENT", "c_gnd_l", 30, {"partId": f"pr_{sym_g}", "x": 300.0, "y": base_y, "rotation": 0, "yAxisUp": y_up}),
            _rec("ATTR", "ag_d", 31, {"parentId": "c_gnd_l", "key": "Device", "value": dev_g, "valueVisible": False}),
            _rec("ATTR", "ag_s", 32, {"parentId": "c_gnd_l", "key": "Symbol", "value": sym_g, "valueVisible": False}),
            _rec("ATTR", "ag_g", 33, {"parentId": "c_gnd_l", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
            _rec("ATTR", "ag_n", 34, {"parentId": "c_gnd_l", "key": "Name", "value": "GND", "valueVisible": True, "x": 300.0, "y": base_y + (25.0 if not y_up else -25.0), "align": "CENTER_MIDDLE"}),
        ]
        sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

        sdoc = parse_esch2(sch_p)
        sp = SafeEschPatcher(sdoc)
        # Preferred dir "left" would smash VREF_MID straight over c_gnd_l at x=300!
        nf_res = sp.add_power_rail_flag(335.0, base_y, "VREF_MID", is_gnd=False, label_dir="left")
        sp.write_to_file(sch_p)

        re_doc = parse_esch2(sch_p)
        vref_c = re_doc.components[nf_res["component_id"]]
        _, _, name_d = vref_c.child_attrs["Name"]
        # Must NOT have chosen "RIGHT_MIDDLE" extending straight over GND at x=300
        assert not (name_d["align"] == "RIGHT_MIDDLE" and abs(float(name_d["y"]) - base_y) <= 15.0)
        assert compute_sch_overlap_count(re_doc) == 0, f"Overlap remained in {mode_name}: {name_d}"

        # Also verify choose_collision_free_netflag_placement directly returns 0-overlap coordinates
        lx, ly, lalign = choose_collision_free_netflag_placement(
            re_doc, 460.0, base_y, "VREF_AUX", False, (not y_up), preferred_dir="left", page_uuid=f"sh_{mode_name}",
        )
        assert lalign == "RIGHT_MIDDLE" and lx <= 450.0  # Open space -> honors preferred_dir="left"


def test_optimize_schematic_labels_relocates_colliding_netflag_and_syncs_global_net_name(tmp_path: Path) -> None:
    """optimize_schematic_labels relocates a colliding NetFlag Name within <=28 units of its bar & syncs Global Net Name."""
    sch_p = tmp_path / "opt_nf_sync.esch2"
    sym_r, dev_r = "sym_on_r", "dev_on_r"
    sym_g, dev_g = "sym_on_g", "dev_on_g"
    sym_p, dev_p = "sym_on_p", "dev_on_p"
    lines = (
        _mk_2pin_lib(sym_r, dev_r, "RES_BIAS", 1)
        + _mk_netflag_lib(sym_g, dev_g, "GND", True, 20)
        + _mk_netflag_lib(sym_p, dev_p, "V_SENSOR_REF", False, 35)
        + [
            _rec("DOCHEAD", "DOCHEAD", 50, {"docType": "SCH_PAGE", "uuid": "sh_on"}),
            _rec("META", "META", 51, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 52, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            # R_BIAS at (260, -400) and GND at (315, -400) sit right to the left of V_SENSOR_REF (350, -400)
            _rec("COMPONENT", "c_rb", 60, {"partId": f"pr_{sym_r}", "x": 240.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "arb_d", 61, {"parentId": "c_rb", "key": "Device", "value": dev_r, "valueVisible": False}),
            _rec("ATTR", "arb_s", 62, {"parentId": "c_rb", "key": "Symbol", "value": sym_r, "valueVisible": False}),
            _rec("ATTR", "arb_n", 63, {"parentId": "c_rb", "key": "Designator", "value": "R_BIAS", "valueVisible": True, "x": 225.0, "y": -430.0}),
            _rec("COMPONENT", "c_gnd", 64, {"partId": f"pr_{sym_g}", "x": 310.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "ag_d", 65, {"parentId": "c_gnd", "key": "Device", "value": dev_g, "valueVisible": False}),
            _rec("ATTR", "ag_s", 66, {"parentId": "c_gnd", "key": "Symbol", "value": sym_g, "valueVisible": False}),
            _rec("ATTR", "ag_g", 67, {"parentId": "c_gnd", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
            _rec("ATTR", "ag_n", 68, {"parentId": "c_gnd", "key": "Name", "value": "GND", "valueVisible": True, "x": 310.0, "y": -375.0, "align": "CENTER_MIDDLE"}),
            # Pre-existing badly placed NetFlag V_SENSOR_REF at (350, -400) whose Name collides straight over GND!
            _rec("COMPONENT", "c_vs", 69, {"partId": f"pr_{sym_p}", "x": 350.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "avs_d", 70, {"parentId": "c_vs", "key": "Device", "value": dev_p, "valueVisible": False}),
            _rec("ATTR", "avs_s", 71, {"parentId": "c_vs", "key": "Symbol", "value": sym_p, "valueVisible": False}),
            _rec("ATTR", "avs_g", 72, {"parentId": "c_vs", "key": "Global Net Name", "value": "V_SENSOR_REF", "valueVisible": False, "x": 340.0, "y": -410.0, "align": "RIGHT_MIDDLE"}),
            _rec("ATTR", "avs_n", 73, {"parentId": "c_vs", "key": "Name", "value": "V_SENSOR_REF", "valueVisible": True, "x": 340.0, "y": -410.0, "align": "RIGHT_MIDDLE"}),
        ]
    )
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    assert compute_sch_overlap_count(sdoc) > 0
    sp = SafeEschPatcher(sdoc)
    res = optimize_schematic_labels(sdoc, sp)
    assert res["after_overlap_count"] == 0
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    assert compute_sch_overlap_count(re_doc) == 0
    vs_c = re_doc.components["c_vs"]
    _, _, name_d = vs_c.child_attrs["Name"]
    _, _, gnn_d = vs_c.child_attrs["Global Net Name"]
    # Both Name and hidden Global Net Name coordinates MUST be synchronized
    assert float(gnn_d["x"]) == float(name_d["x"])
    assert float(gnn_d["y"]) == float(name_d["y"])
    assert gnn_d["align"] == name_d["align"]
    # Must stay within <= 28 sch-units of its flag bar (nf.x, tip_y)
    tip_y, _up_s, _bar = netflag_bar_geometry(vs_c)
    assert math.hypot(float(name_d["x"]) - vs_c.x, float(name_d["y"]) - tip_y) <= 28.0


def test_p1_1_positive_y_enlarge_sheet_border_keeps_table_anchored_bottom_right(tmp_path: Path) -> None:
    """Code P1-1: positive-Y sheet enlargement shifts TABLE by dx only (dy=0.0), matching sdoc.title_block_boxes."""
    from rf_pilot.engine.sch_symbol_art import enlarge_sheet_border_to_fit

    sch_p = tmp_path / "pos_y_enlarge.esch2"
    sym_f, dev_f = "sym_py_frm", "dev_py_frm"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_f}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "docType": 20}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("PART", "pf", 4, {"BBOX": [0, 0, 1170, 825], "title": ""}),
        _rec("TABLE", "tb_py", 5, {"startX": 720.0, "startY": 160.0, "rowSizes": [70.0, 70.0], "colSizes": [210.0, 210.0]}),
        _rec("DOCHEAD", "DOCHEAD", 6, {"docType": "DEVICE", "uuid": dev_f}),
        _rec("META", "META", 7, {"title": "Drawing-Symbol_A4", "attributes": {"Symbol": sym_f, "Width": "1170", "Height": "825", "Size": "A4", "Blade Width": "10"}}),
        _rec("DOCHEAD", "DOCHEAD", 10, {"docType": "SCH_PAGE", "uuid": "pg_py"}),
        _rec("META", "META", 11, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 12, {"originX": 0, "originY": 0, "yAxisDirection": "up"}),
        _rec("COMPONENT", "c_frm", 13, {"partId": "pf", "x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": True}),
        _rec("ATTR", "af_d", 14, {"parentId": "c_frm", "key": "Device", "value": dev_f, "valueVisible": False}),
        _rec("ATTR", "af_s", 15, {"parentId": "c_frm", "key": "Symbol", "value": sym_f, "valueVisible": False}),
        _rec("ATTR", "af_w", 16, {"parentId": "c_frm", "key": "Width", "value": "1170", "valueVisible": False}),
        _rec("ATTR", "af_h", 17, {"parentId": "c_frm", "key": "Height", "value": "825", "valueVisible": False}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    res = enlarge_sheet_border_to_fit(sp, (100.0, 200.0, 1450.0, 950.0))
    assert res["enlarged"] is True
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    tb_rec = re_doc.symbol_records[sym_f][("TABLE", "tb_py")]
    assert isinstance(tb_rec.data, dict)
    assert float(tb_rec.data["startX"]) == 720.0 + (res["width"] - 1170.0)
    assert float(tb_rec.data["startY"]) == 160.0  # Anchored at bottom-right (dy=0.0, NOT shifted up!)
    assert re_doc.title_block_boxes == sdoc.title_block_boxes


def test_p1_3_delete_stacked_netflag_20_units_apart_preserves_live_sibling_bar_poly(tmp_path: Path) -> None:
    """Code P1-3: deleting 1 of 2 vertically stacked NetFlags 20u apart preserves the live sibling's bar POLY."""
    from rf_pilot.engine.sch_symbol_art import _delete_netflag_only

    sch_p = tmp_path / "stacked_nf_20u.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg_st"}),
        _rec("META", "META", 2, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 3, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    # Two power NetFlags vertically stacked 20 units apart:
    # A at (200, -300) -> bar at y=-310; B at (200, -280) -> bar at y=-290 (exact |dy|=10 from A!)
    nf_a = sp.add_power_rail_flag(200.0, -300.0, "RAIL_A", is_gnd=False, snap_to_grid=False)
    nf_b = sp.add_power_rail_flag(200.0, -280.0, "RAIL_B", is_gnd=False, snap_to_grid=False)
    sp.write_to_file(sch_p)

    # Re-parse so _flag_graphic_ids is cleared and standalone bar POLY cleanup path executes
    sdoc2 = parse_esch2(sch_p)
    sp2 = SafeEschPatcher(sdoc2)
    _delete_netflag_only(sp2, sdoc2.components[nf_a["component_id"]])
    sp2.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    assert nf_a["component_id"] not in re_doc.components
    assert nf_b["component_id"] in re_doc.components
    bar_polys = [
        r for pinfo in re_doc.pages.values() for r in pinfo.compacted_records.values()
        if r.rec_type == "POLY" and isinstance(r.data, dict) and r.data.get("zIndex") == 17 and r.data.get("strokeColor") == "#cc0000"
    ]
    assert len(bar_polys) == 1, f"Expected live sibling bar preserved (1 bar), got {len(bar_polys)}"
    pts = bar_polys[0].data["points"]
    assert abs(float(pts[0]["y"]) - (-290.0)) <= 0.1  # Sibling B's bar at y=-290 survived!


def test_p1_4_offgrid_pin_next_to_foreign_wire_zero_post_snap_short_and_orthogonal(tmp_path: Path) -> None:
    """Code P1-4: off-grid pin (402.51, -402.51) next to foreign wire at (415.0, -405.0) emits zero short & zero slant."""
    from rf_pilot.engine.sch_symbol_art import _seg_seg_dist, _score_netflag_placement

    sch_p = tmp_path / "offgrid_snap.esch2"
    lines = _mk_1pin_lib("sym_og_1p", "dev_og_1p", "OFFGRID_PIN", 1, pin_rot=180.0) + [
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "pg_og"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # Off-grid pin at (402.51, -402.51) pointing RIGHT (+1, 0)
        _rec("COMPONENT", "c_og", 30, {"partId": "pr_sym_og_1p", "x": 402.51, "y": -402.51, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "aog_d", 31, {"parentId": "c_og", "key": "Device", "value": "dev_og_1p", "valueVisible": False}),
        _rec("ATTR", "aog_s", 32, {"parentId": "c_og", "key": "Symbol", "value": "sym_og_1p", "valueVisible": False}),
        _rec("ATTR", "aog_n", 33, {"parentId": "c_og", "key": "Designator", "value": "U_OG", "valueVisible": True, "x": 360.0, "y": -410.0}),
        # Unrelated foreign wire starting at (415.0, -405.0) where naive 5-unit snap of (412.51, -402.51) lands!
        _rec("WIRE", "w_for", 34, {"zIndex": 12}),
        _rec("LINE", "l_for", 35, {"startX": 415.0, "startY": -405.0, "endX": 465.0, "endY": -405.0, "lineGroup": "w_for"}),
        _rec("ATTR", "a_for", 36, {"parentId": "w_for", "key": "NET", "value": "FOREIGN_NET", "valueVisible": True, "x": 430.0, "y": -420.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    # 1) check_nf=False path (_pick_clean_stub_end + add_wire)
    end_pt = sp._pick_clean_stub_end(402.51, -402.51, 1.0, 0.0, "c_og", "p1", "pg_og")
    assert end_pt is not None
    wid = sp.add_wire([(402.51, -402.51), end_pt], net_name="SIG_SAFE", page_uuid="pg_og")
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    assert re_doc.get_component_pin_nets("U_OG").get("1") == "SIG_SAFE"
    sig_w = re_doc.wires[wid]
    for seg in sig_w.segments:
        # Strictly orthogonal (zero slant!) and >= 3.5 clear of FOREIGN_NET wire!
        assert abs(seg.start_x - seg.end_x) <= 1e-4 or abs(seg.start_y - seg.end_y) <= 1e-4
        assert _seg_seg_dist(seg.start_x, seg.start_y, seg.end_x, seg.end_y, 415.0, -405.0, 465.0, -405.0) >= 3.5
    # Verify Code P2-4: GND bottom first candidate starts at offset 9.0 and clears self_bar_box cleanly (pen == 0.0)
    pen_g, _gx, gy_g, _gal, _gtb = _score_netflag_placement(re_doc, 600.0, -500.0, "GND", True, True, preferred_dir="bottom", page_uuid="pg_og")
    assert pen_g == 0.0 and abs(gy_g - (-500.0 + 18.0 + 9.0)) <= 0.1


def test_visual_p1_3_netflag_stem_zero_foreign_wire_crossings_when_pin_boxed_in(tmp_path: Path) -> None:
    """Visual P1-3: boxed-in IC supply pin with horizontal foreign wire 5u above gets 0 stem/bar wire intersections."""
    from rf_pilot.engine.sch_symbol_art import _seg_seg_dist

    sch_p = tmp_path / "boxed_ic_pin.esch2"
    sym_amp, dev_amp = "sym_bx_amp", "dev_bx_amp"
    sym_r, dev_r = "sym_bx_r", "dev_bx_r"
    lines = (
        [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_amp}),
            _rec("META", "META", 2, {"title": "AMP_BOXED", "docType": 2}),
            _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
            _rec("PART", "pr_bamp", 4, {"BBOX": [-40, -40, 40, 40], "title": ""}),
            _rec("RECT", "rc_bamp", 5, {"partId": "pr_bamp", "dotX1": -40, "dotY1": -40, "dotX2": 40, "dotY2": 40}),
            *_pin_recs("pr_bamp", "p8", 6, 0.0, -40.0, 270.0, "8", "VCC"),
            *_pin_recs("pr_bamp", "p4", 9, 0.0, 40.0, 90.0, "4", "GND"),
            *_pin_recs("pr_bamp", "p2", 12, -40.0, -10.0, 0.0, "2", "IN-"),
            *_pin_recs("pr_bamp", "p1", 15, 40.0, 0.0, 180.0, "1", "OUT"),
            _rec("DOCHEAD", "DOCHEAD", 18, {"docType": "DEVICE", "uuid": dev_amp}),
            _rec("META", "META", 19, {"title": "AMP_BOXED", "attributes": {"Symbol": sym_amp}}),
        ]
        + _mk_2pin_lib(sym_r, dev_r, "RES_FB", 25)
        + [
            _rec("DOCHEAD", "DOCHEAD", 45, {"docType": "SCH_PAGE", "uuid": "pg_bx"}),
            _rec("META", "META", 46, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 47, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            # IC at (500, -400) -> Pin 8 (VCC) at (500, -440) pointing UP
            _rec("COMPONENT", "c_ic", 50, {"partId": "pr_bamp", "x": 500.0, "y": -400.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "aic_d", 51, {"parentId": "c_ic", "key": "Device", "value": dev_amp, "valueVisible": False}),
            _rec("ATTR", "aic_s", 52, {"parentId": "c_ic", "key": "Symbol", "value": sym_amp, "valueVisible": False}),
            _rec("ATTR", "aic_n", 53, {"parentId": "c_ic", "key": "Designator", "value": "U_BOX", "valueVisible": True, "x": 510.0, "y": -420.0}),
            # Feedback resistor right above-right at (525, -445) -> pin 1 at (505, -445)
            _rec("COMPONENT", "c_rfb", 54, {"partId": f"pr_{sym_r}", "x": 525.0, "y": -445.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "arf_d", 55, {"parentId": "c_rfb", "key": "Device", "value": dev_r, "valueVisible": False}),
            _rec("ATTR", "arf_s", 56, {"parentId": "c_rfb", "key": "Symbol", "value": sym_r, "valueVisible": False}),
            _rec("ATTR", "arf_n", 57, {"parentId": "c_rfb", "key": "Designator", "value": "R_FB", "valueVisible": True, "x": 515.0, "y": -432.0}),
            # Foreign horizontal feedback wire ONLY 5 units above U_BOX.8 (y=-445) + vertical left wall (x=460)
            _rec("WIRE", "w_fb1", 60, {"zIndex": 12}),
            _rec("LINE", "l_fb1a", 61, {"startX": 460.0, "startY": -445.0, "endX": 505.0, "endY": -445.0, "lineGroup": "w_fb1"}),
            _rec("LINE", "l_fb1b", 62, {"startX": 460.0, "startY": -445.0, "endX": 460.0, "endY": -410.0, "lineGroup": "w_fb1"}),
            _rec("ATTR", "a_fb1", 63, {"parentId": "w_fb1", "key": "NET", "value": "FB_NODE", "valueVisible": True, "x": 465.0, "y": -460.0}),
            # Second outer loop overhead wire at y=-465 + right vertical wall at x=565 enclosing Pin 8 completely!
            _rec("WIRE", "w_fb2", 64, {"zIndex": 12}),
            _rec("LINE", "l_fb2a", 65, {"startX": 420.0, "startY": -465.0, "endX": 565.0, "endY": -465.0, "lineGroup": "w_fb2"}),
            _rec("LINE", "l_fb2b", 66, {"startX": 565.0, "startY": -465.0, "endX": 565.0, "endY": -400.0, "lineGroup": "w_fb2"}),
            _rec("ATTR", "a_fb2", 67, {"parentId": "w_fb2", "key": "NET", "value": "OUT_LOOP", "valueVisible": True, "x": 570.0, "y": -455.0}),
            # Original supply wire going straight up from U_BOX.8 on V_MAIN
            _rec("WIRE", "w_sup", 68, {"zIndex": 12}),
            _rec("LINE", "l_sup", 69, {"startX": 500.0, "startY": -440.0, "endX": 500.0, "endY": -520.0, "lineGroup": "w_sup"}),
            _rec("ATTR", "a_sup", 70, {"parentId": "w_sup", "key": "NET", "value": "V_MAIN", "valueVisible": True, "x": 505.0, "y": -510.0}),
        ]
    )
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins("V_MAIN", {"VCC_CLEAN": {("U_BOX", "8")}}, upstream_net="V_MAIN")
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    assert re_doc.get_component_pin_nets("U_BOX").get("8") == "VCC_CLEAN"
    nf = next(c for c in re_doc.components.values() if c.is_net_flag and c.global_net_name == "VCC_CLEAN")
    tip_y, _up_s, _bar = netflag_bar_geometry(nf)
    # 0 stem-vs-wire AND 0 bar-vs-wire intersections against EVERY foreign wire!
    for w in re_doc.wires.values():
        if (w.resolved_net or w.net_name) == "VCC_CLEAN":
            continue
        for s in w.segments:
            assert _seg_seg_dist(nf.x, nf.y, nf.x, tip_y, s.start_x, s.start_y, s.end_x, s.end_y) >= 3.0
            assert _seg_seg_dist(nf.x - 8.0, tip_y, nf.x + 8.0, tip_y, s.start_x, s.start_y, s.end_x, s.end_y) >= 3.0


def test_visual_p1_1_and_p1_3_label_clamp_anti_mislabeling_and_cluster_dedup(tmp_path: Path) -> None:
    """Visual P1-1/P1-3: Designators stay <=26u & never mislabel neighbors; clustered wire NETs dedup to 1 within <=25u."""
    from rf_pilot.engine.sch_symbol_art import box_to_box_dist, box_to_wire_dist, is_closer_to_other_comp

    sch_p = tmp_path / "clamp_dedup.esch2"
    sym_r, dev_r = "sym_cd_r", "dev_cd_r"
    sym_nf, dev_nf = "sym_cd_nf", "dev_cd_nf"
    lines = _mk_2pin_lib(sym_r, dev_r, "RES_CD", 1) + _mk_netflag_lib(sym_nf, dev_nf, "RAIL_NEAR", False, 20) + [
        _rec("DOCHEAD", "DOCHEAD", 40, {"docType": "SCH_PAGE", "uuid": "pg_cd"}),
        _rec("META", "META", 41, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 42, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # Two closely spaced resistors R_LEFT (300,-400) and R_RIGHT (330,-430); R_RIGHT's Designator starts mislabeled near R_LEFT!
        _rec("COMPONENT", "c_rl", 50, {"partId": f"pr_{sym_r}", "x": 300.0, "y": -400.0, "rotation": 90, "yAxisUp": False}),
        _rec("ATTR", "arl_d", 51, {"parentId": "c_rl", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "arl_s", 52, {"parentId": "c_rl", "key": "Symbol", "value": sym_r, "valueVisible": False}),
        _rec("ATTR", "arl_n", 53, {"parentId": "c_rl", "key": "Designator", "value": "R_LEFT", "valueVisible": True, "x": 270.0, "y": -405.0}),
        _rec("COMPONENT", "c_rr", 54, {"partId": f"pr_{sym_r}", "x": 330.0, "y": -430.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "arr_d", 55, {"parentId": "c_rr", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "arr_s", 56, {"parentId": "c_rr", "key": "Symbol", "value": sym_r, "valueVisible": False}),
        _rec("ATTR", "arr_n", 57, {"parentId": "c_rr", "key": "Designator", "value": "R_RIGHT", "valueVisible": True, "x": 272.0, "y": -395.0}),
        # 3 connected/clustered wires all carrying BUS_CLUSTER (one flung 90u away!) -> must dedup to 1 crisp label <=25u!
        _rec("WIRE", "w_c1", 60, {"zIndex": 12}),
        _rec("LINE", "l_c1", 61, {"startX": 500.0, "startY": -400.0, "endX": 560.0, "endY": -400.0, "lineGroup": "w_c1"}),
        _rec("ATTR", "a_c1", 62, {"parentId": "w_c1", "key": "NET", "value": "BUS_CLUSTER", "valueVisible": True, "x": 410.0, "y": -400.0}),
        _rec("WIRE", "w_c2", 63, {"zIndex": 12}),
        _rec("LINE", "l_c2", 64, {"startX": 560.0, "startY": -400.0, "endX": 560.0, "endY": -430.0, "lineGroup": "w_c2"}),
        _rec("ATTR", "a_c2", 65, {"parentId": "w_c2", "key": "NET", "value": "BUS_CLUSTER", "valueVisible": True, "x": 575.0, "y": -415.0}),
        _rec("WIRE", "w_c3", 66, {"zIndex": 12}),
        _rec("LINE", "l_c3", 67, {"startX": 560.0, "startY": -410.0, "endX": 610.0, "endY": -410.0, "lineGroup": "w_c3"}),
        _rec("ATTR", "a_c3", 68, {"parentId": "w_c3", "key": "NET", "value": "BUS_CLUSTER", "valueVisible": True, "x": 595.0, "y": -425.0}),
        # Distant separate BUS_CLUSTER wire (> 200u away) must KEEP its own single label!
        _rec("WIRE", "w_far", 69, {"zIndex": 12}),
        _rec("LINE", "l_far", 70, {"startX": 850.0, "startY": -400.0, "endX": 900.0, "endY": -400.0, "lineGroup": "w_far"}),
        _rec("ATTR", "a_far", 71, {"parentId": "w_far", "key": "NET", "value": "BUS_CLUSTER", "valueVisible": True, "x": 865.0, "y": -415.0}),
        # Wire connected to a visible RAIL_NEAR NetFlag 40u away -> redundant wire NET label hidden!
        _rec("COMPONENT", "nf_rn", 72, {"partId": f"pr_{sym_nf}", "x": 500.0, "y": -520.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "arn_d", 73, {"parentId": "nf_rn", "key": "Device", "value": dev_nf, "valueVisible": False}),
        _rec("ATTR", "arn_s", 74, {"parentId": "nf_rn", "key": "Symbol", "value": sym_nf, "valueVisible": False}),
        _rec("ATTR", "arn_g", 75, {"parentId": "nf_rn", "key": "Global Net Name", "value": "RAIL_NEAR", "valueVisible": False}),
        _rec("ATTR", "arn_n", 76, {"parentId": "nf_rn", "key": "Name", "value": "RAIL_NEAR", "valueVisible": True, "x": 500.0, "y": -540.0, "align": "CENTER_MIDDLE"}),
        _rec("WIRE", "w_rn1", 77, {"zIndex": 12}),
        _rec("LINE", "l_rn1", 78, {"startX": 500.0, "startY": -520.0, "endX": 540.0, "endY": -520.0, "lineGroup": "w_rn1"}),
        _rec("ATTR", "a_rn1", 79, {"parentId": "w_rn1", "key": "NET", "value": "RAIL_NEAR", "valueVisible": False, "x": 510.0, "y": -535.0}),
        _rec("WIRE", "w_rn2", 80, {"zIndex": 12}),
        _rec("LINE", "l_rn2", 81, {"startX": 540.0, "startY": -520.0, "endX": 540.0, "endY": -490.0, "lineGroup": "w_rn2"}),
        _rec("ATTR", "a_rn2", 82, {"parentId": "w_rn2", "key": "NET", "value": "RAIL_NEAR", "valueVisible": True, "x": 550.0, "y": -505.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    res = optimize_schematic_labels(sdoc, sp, deduplicate_net_attrs=True)
    assert res["deduplicated_net_attrs"] >= 3
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    obs = build_sch_obstacle_map(re_doc)
    tight = obs["tight_component_boxes"]
    # Both R_LEFT and R_RIGHT Designators stay <= 26u from their OWN component and NEVER closer to neighbor!
    for cid in ("c_rl", "c_rr"):
        tb = next(t for t in obs["text_boxes"] if t["parent_id"] == cid and t["key"] == "Designator")
        assert box_to_box_dist(tb["bbox"], tight[cid]) <= 26.0
        assert not is_closer_to_other_comp(tb["bbox"], cid, tight)
    # Local cluster (w_c1, w_c2, w_c3) deduplicated to exactly 1 visible label within <= 25u of its wire!
    vis_cluster = [wid for wid in ("w_c1", "w_c2", "w_c3") if re_doc.wires[wid].net_attr_raw.get("valueVisible") is not False]
    assert len(vis_cluster) == 1
    surv_tb = next(t for t in obs["text_boxes"] if t["parent_id"] == vis_cluster[0] and t["key"] == "NET")
    assert box_to_wire_dist(surv_tb["bbox"], re_doc.wires[vis_cluster[0]].segments) <= 25.0
    # Distant w_far keeps its single visible label, and w_rn2 (40u from RAIL_NEAR NetFlag on same rail) is hidden!
    assert re_doc.wires["w_far"].net_attr_raw.get("valueVisible") is not False
    assert re_doc.wires["w_rn2"].net_attr_raw.get("valueVisible") is False
    # Zero wires tombstoned (all electrical nets preserved)
    assert set(re_doc.wires.keys()) == {"w_c1", "w_c2", "w_c3", "w_far", "w_rn1", "w_rn2"}


def test_visual_p1_4_rot180_gnd_horizontal_0r_and_netflag_avoids_ic_inherited_name(tmp_path: Path) -> None:
    """Visual P1-4: rot=180 GND moves off bars; 0-ohm value stays horizontal off wire; NetFlag avoids IC Name text."""
    sch_p = tmp_path / "visual_p1_4.esch2"
    sym_ic, dev_ic = "sym_v4_ic", "dev_v4_ic"
    sym_r, dev_r = "sym_v4_r", "dev_v4_r"
    sym_g, dev_g = "sym_v4_g", "dev_v4_g"
    lines = (
        [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_ic}),
            _rec("META", "META", 2, {"title": "IC_MODEL_X", "docType": 2}),
            _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
            _rec("PART", "pr_vic", 4, {"BBOX": [-30, -25, 30, 25], "title": ""}),
            _rec("RECT", "rc_vic", 5, {"partId": "pr_vic", "dotX1": -30, "dotY1": -25, "dotX2": 30, "dotY2": 25}),
            *_pin_recs("pr_vic", "p1", 6, -40.0, 15.0, 0.0, "1", "EN"),
            *_pin_recs("pr_vic", "p2", 9, -40.0, -15.0, 0.0, "2", "IN"),
            *_pin_recs("pr_vic", "p3", 12, 40.0, 0.0, 180.0, "3", "OUT"),
            _rec("DOCHEAD", "DOCHEAD", 15, {"docType": "DEVICE", "uuid": dev_ic}),
            _rec("META", "META", 16, {"title": "IC_MODEL_X", "attributes": {"Symbol": sym_ic, "Manufacturer Part": "IC_MODEL_X", "Name": "={Manufacturer Part}"}}),
        ]
        + _mk_2pin_lib(sym_r, dev_r, "RES_0R", 20)
        + _mk_netflag_lib(sym_g, dev_g, "GND", True, 35)
        + [
            _rec("DOCHEAD", "DOCHEAD", 45, {"docType": "SYMBOL", "uuid": "sym_v4_frm"}),
            _rec("META", "META", 46, {"title": "Drawing-Symbol_A4", "docType": 20}),
            _rec("DOCHEAD", "DOCHEAD", 47, {"docType": "DEVICE", "uuid": "dev_v4_frm"}),
            _rec("META", "META", 48, {"title": "Drawing-Symbol_A4", "attributes": {"Symbol": "sym_v4_frm", "Width": "1170", "Height": "825"}}),
            _rec("DOCHEAD", "DOCHEAD", 50, {"docType": "SCH_PAGE", "uuid": "pg_v4"}),
            _rec("META", "META", 51, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 52, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            _rec("COMPONENT", "c_v4_frm", 53, {"x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "af4_d", 54, {"parentId": "c_v4_frm", "key": "Device", "value": "dev_v4_frm", "valueVisible": False}),
            _rec("ATTR", "af4_s", 55, {"parentId": "c_v4_frm", "key": "Symbol", "value": "sym_v4_frm", "valueVisible": False}),
            _rec("ATTR", "af4_w", 56, {"parentId": "c_v4_frm", "key": "Width", "value": "1170", "valueVisible": False}),
            _rec("ATTR", "af4_h", 57, {"parentId": "c_v4_frm", "key": "Height", "value": "825", "valueVisible": False}),
            # 1) Upside-down (rotation=180) GND at (250, -500) -> bars point UP [-519..-500]; Name starts smack on bars at (250,-512)!
            _rec("COMPONENT", "c_gnd180", 60, {"partId": f"pr_{sym_g}", "x": 250.0, "y": -500.0, "rotation": 180, "yAxisUp": False}),
            _rec("ATTR", "ag180_d", 61, {"parentId": "c_gnd180", "key": "Device", "value": dev_g, "valueVisible": False}),
            _rec("ATTR", "ag180_s", 62, {"parentId": "c_gnd180", "key": "Symbol", "value": sym_g, "valueVisible": False}),
            _rec("ATTR", "ag180_g", 63, {"parentId": "c_gnd180", "key": "Global Net Name", "value": "GND", "valueVisible": False}),
            _rec("ATTR", "ag180_n", 64, {"parentId": "c_gnd180", "key": "Name", "value": "GND", "valueVisible": True, "x": 250.0, "y": -512.0, "align": "CENTER_MIDDLE"}),
            # 2) Horizontal 0-ohm resistor R_DBG inside compact functional frame [350..650] x [-260..-120] with Name="0Ω" rotated 90 deg on wire!
            _rec("RECT", "frm_0r", 65, {"dotX1": 350.0, "dotY1": -260.0, "dotX2": 650.0, "dotY2": -120.0, "strokeColor": "#000000"}),
            _rec("TEXT", "txt_0r", 66, {"x": 500.0, "y": -142.0, "value": "DEBUG_0R", "fontSize": 12.0, "align": "CENTER_BOTTOM"}),
            _rec("COMPONENT", "c_r0", 67, {"partId": f"pr_{sym_r}", "x": 500.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "ar0_d", 68, {"parentId": "c_r0", "key": "Device", "value": dev_r, "valueVisible": False}),
            _rec("ATTR", "ar0_s", 69, {"parentId": "c_r0", "key": "Symbol", "value": sym_r, "valueVisible": False}),
            _rec("ATTR", "ar0_des", 70, {"parentId": "c_r0", "key": "Designator", "value": "R_DBG", "valueVisible": True, "x": 490.0, "y": -218.0}),
            _rec("ATTR", "ar0_nm", 71, {"parentId": "c_r0", "key": "Name", "value": "0Ω", "valueVisible": True, "x": 460.0, "y": -200.0, "rotation": 90}),
            _rec("WIRE", "w_r0l", 72, {"zIndex": 12}),
            _rec("LINE", "l_r0l", 73, {"startX": 400.0, "startY": -200.0, "endX": 480.0, "endY": -200.0, "lineGroup": "w_r0l"}),
            _rec("ATTR", "a_r0l", 74, {"parentId": "w_r0l", "key": "NET", "value": "V_IN", "valueVisible": False}),
            _rec("WIRE", "w_r0r", 75, {"zIndex": 12}),
            _rec("LINE", "l_r0r", 76, {"startX": 520.0, "startY": -200.0, "endX": 600.0, "endY": -200.0, "lineGroup": "w_r0r"}),
            _rec("ATTR", "a_r0r", 77, {"parentId": "w_r0r", "key": "NET", "value": "V_OUT", "valueVisible": False}),
            # 3) IC U_VCO at (620, -560) with INHERITED Name (value=None, valueVisible=True -> "IC_MODEL_X") right below Pin 1 (580, -545)!
            _rec("COMPONENT", "c_uvco", 80, {"partId": "pr_vic", "x": 620.0, "y": -560.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "auv_d", 81, {"parentId": "c_uvco", "key": "Device", "value": dev_ic, "valueVisible": False}),
            _rec("ATTR", "auv_s", 82, {"parentId": "c_uvco", "key": "Symbol", "value": sym_ic, "valueVisible": False}),
            _rec("ATTR", "auv_mpn", 83, {"parentId": "c_uvco", "key": "Manufacturer Part", "value": "IC_MODEL_X", "valueVisible": False}),
            _rec("ATTR", "auv_des", 84, {"parentId": "c_uvco", "key": "Designator", "value": "U_VCO", "valueVisible": True, "x": 610.0, "y": -600.0}),
            _rec("ATTR", "auv_nm", 85, {"parentId": "c_uvco", "key": "Name", "value": None, "valueVisible": True, "x": 585.0, "y": -525.0}),
            # Wire blocking direct left from U_VCO.1 (580, -545) so stub must escape DOWN/LEFT and MUST NOT land on IC_MODEL_X at (585, -525)!
            _rec("WIRE", "w_blk_l", 86, {"zIndex": 12}),
            _rec("LINE", "l_blk_l", 87, {"startX": 545.0, "startY": -580.0, "endX": 545.0, "endY": -530.0, "lineGroup": "w_blk_l"}),
            _rec("ATTR", "a_blk_l", 88, {"parentId": "w_blk_l", "key": "NET", "value": "IN_SIG", "valueVisible": True, "x": 500.0, "y": -575.0}),
            _rec("WIRE", "w_en_orig", 89, {"zIndex": 12}),
            _rec("LINE", "l_en_orig", 90, {"startX": 580.0, "startY": -545.0, "endX": 555.0, "endY": -545.0, "lineGroup": "w_en_orig"}),
            _rec("ATTR", "a_en_orig", 91, {"parentId": "w_en_orig", "key": "NET", "value": "V_SRC", "valueVisible": True, "x": 555.0, "y": -560.0}),
        ]
    )
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins("V_SRC", {"V_EN_ISO": {("U_VCO", "1")}}, upstream_net="V_SRC")
    optimize_schematic_labels(sdoc, sp, deduplicate_net_attrs=True)
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    obs = build_sch_obstacle_map(re_doc)
    # 1) Upside-down GND moved cleanly off its own upward-pointing bars
    g180 = re_doc.components["c_gnd180"]
    _tg, _ug, g180_bar = netflag_bar_geometry(g180)
    g180_tb = next(t for t in obs["text_boxes"] if t["parent_id"] == "c_gnd180" and t["key"] == "Name")
    assert not _boxes_overlap(g180_tb["bbox"], g180_bar, pad=0.0)
    # 2) 0Ω value on R_DBG stays horizontal (0 deg) and completely clear of horizontal wires at y=-200
    r0_tb = next(t for t in obs["text_boxes"] if t["parent_id"] == "c_r0" and t["key"] == "Name")
    assert abs(r0_tb["rotation"]) < 1e-3
    assert r0_tb["bbox"][3] < -201.0 or r0_tb["bbox"][1] > -199.0
    # 3) Inherited IC_MODEL_X text is recognized in obs and V_EN_ISO NetFlag bar & label do NOT overlap it!
    ic_nm_tb = next(t for t in obs["text_boxes"] if t["parent_id"] == "c_uvco" and t["key"] == "Name")
    assert ic_nm_tb["text"] == "IC_MODEL_X"
    nf_en = next(c for c in re_doc.components.values() if c.is_net_flag and c.global_net_name == "V_EN_ISO")
    _te, _ue, en_bar = netflag_bar_geometry(nf_en)
    assert not _boxes_overlap(en_bar, ic_nm_tb["bbox"], pad=1.0), f"NetFlag bar {en_bar} hit IC Name {ic_nm_tb['bbox']}"
    en_tb = next(t for t in obs["text_boxes"] if t["parent_id"] == nf_en.id and t["key"] == "Name")
    assert not _boxes_overlap(en_tb["bbox"], ic_nm_tb["bbox"], pad=0.5)
    assert compute_sch_overlap_count(re_doc) == 0


def test_disconnected_signal_stubs_preserve_net_labels_and_direct_template_value(tmp_path: Path) -> None:
    """Disconnected same-net wire stubs keep their own visible NET labels, and direct `={...}` ATTR values resolve."""
    from rf_pilot.engine.sch_symbol_art import resolve_attr_display_text

    sch_p = tmp_path / "disc_stubs.esch2"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": "sym_ds_frm"}),
        _rec("META", "META", 2, {"title": "Drawing-Symbol_A4", "docType": 20}),
        _rec("DOCHEAD", "DOCHEAD", 3, {"docType": "DEVICE", "uuid": "dev_ds_frm"}),
        _rec("META", "META", 4, {"title": "Drawing-Symbol_A4", "attributes": {"Symbol": "sym_ds_frm", "Width": "1170", "Height": "825"}}),
        *_mk_2pin_lib("sym_r_tpl", "dev_r_tpl", "RES_TPL", 10),
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SCH_PAGE", "uuid": "pg_ds"}),
        _rec("META", "META", 31, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 32, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("COMPONENT", "c_frm", 33, {"x": 0.0, "y": 0.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "af_d", 34, {"parentId": "c_frm", "key": "Device", "value": "dev_ds_frm", "valueVisible": False}),
        _rec("ATTR", "af_s", 35, {"parentId": "c_frm", "key": "Symbol", "value": "sym_ds_frm", "valueVisible": False}),
        _rec("ATTR", "af_w", 36, {"parentId": "c_frm", "key": "Width", "value": "1170", "valueVisible": False}),
        _rec("ATTR", "af_h", 37, {"parentId": "c_frm", "key": "Height", "value": "825", "valueVisible": False}),
        # Component with direct `={Value}` stored in ATTR value itself
        _rec("COMPONENT", "c_rtpl", 40, {"partId": "pr_sym_r_tpl", "x": 150.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "art_d", 41, {"parentId": "c_rtpl", "key": "Device", "value": "dev_r_tpl", "valueVisible": False}),
        _rec("ATTR", "art_s", 42, {"parentId": "c_rtpl", "key": "Symbol", "value": "sym_r_tpl", "valueVisible": False}),
        _rec("ATTR", "art_v", 43, {"parentId": "c_rtpl", "key": "Value", "value": "4.7kΩ", "valueVisible": False}),
        _rec("ATTR", "art_nm", 44, {"parentId": "c_rtpl", "key": "Name", "value": "={Value}", "valueVisible": True, "x": 150.0, "y": -180.0}),
        # 3 DISCONNECTED I2C_SDA wire stubs 70 units apart with NO NetFlags -> all 3 MUST stay visible!
        _rec("WIRE", "w1", 50, {"zIndex": 12}),
        _rec("LINE", "l1", 51, {"startX": 200.0, "startY": -400.0, "endX": 230.0, "endY": -400.0, "lineGroup": "w1"}),
        _rec("ATTR", "a1", 52, {"parentId": "w1", "key": "NET", "value": "I2C_SDA", "valueVisible": True, "x": 205.0, "y": -414.0}),
        _rec("WIRE", "w2", 53, {"zIndex": 12}),
        _rec("LINE", "l2", 54, {"startX": 295.0, "startY": -400.0, "endX": 325.0, "endY": -400.0, "lineGroup": "w2"}),
        _rec("ATTR", "a2", 55, {"parentId": "w2", "key": "NET", "value": "I2C_SDA", "valueVisible": True, "x": 300.0, "y": -414.0}),
        _rec("WIRE", "w3", 56, {"zIndex": 12}),
        _rec("LINE", "l3", 57, {"startX": 390.0, "startY": -400.0, "endX": 420.0, "endY": -400.0, "lineGroup": "w3"}),
        _rec("ATTR", "a3", 58, {"parentId": "w3", "key": "NET", "value": "I2C_SDA", "valueVisible": True, "x": 395.0, "y": -414.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    assert resolve_attr_display_text(sdoc, "c_rtpl", "Name", {"value": "={Value}", "valueVisible": True}) == "4.7kΩ"
    sp = SafeEschPatcher(sdoc)
    optimize_schematic_labels(sdoc, sp, deduplicate_net_attrs=True)
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    vis_wids = [
        wid for wid, wg in re_doc.wires.items()
        if (wg.net_name or "").upper() == "I2C_SDA" and wg.net_attr_raw.get("valueVisible") is not False
    ]
    assert sorted(vis_wids) == ["w1", "w2", "w3"]


def test_native_v3_wire_dedup_clears_value_keeps_cleanest_and_preserves_disconnected_stubs(tmp_path: Path) -> None:
    """Fix 1: V3 wire dedup sets value='' on connected redundant wires (<=400u from NF & clusters), picks cleanest, keeps disconnected stubs."""
    sch_p = tmp_path / "native_v3_wire_dedup.esch2"
    sym_r, dev_r = "sym_nv_r", "dev_nv_r"
    sym_nf, dev_nf = "sym_nv_nf", "dev_nv_nf"
    lines = _mk_2pin_lib(sym_r, dev_r, "RES_NV", 1) + _mk_netflag_lib(sym_nf, dev_nf, "VCC_FILT", False, 20) + [
        _rec("DOCHEAD", "DOCHEAD", 40, {"docType": "SCH_PAGE", "uuid": "pg_nv"}),
        _rec("META", "META", 41, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 42, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # (A) Long connected VCC_FILT bus extending 350u from a visible VCC_FILT NetFlag at (100,-200) -> BOTH wires cleared to value=""
        _rec("COMPONENT", "nf_vf", 50, {"partId": f"pr_{sym_nf}", "x": 100.0, "y": -200.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "avf_d", 51, {"parentId": "nf_vf", "key": "Device", "value": dev_nf, "valueVisible": False}),
        _rec("ATTR", "avf_s", 52, {"parentId": "nf_vf", "key": "Symbol", "value": sym_nf, "valueVisible": False}),
        _rec("ATTR", "avf_g", 53, {"parentId": "nf_vf", "key": "Global Net Name", "value": "VCC_FILT", "valueVisible": False}),
        _rec("ATTR", "avf_n", 54, {"parentId": "nf_vf", "key": "Name", "value": "VCC_FILT", "valueVisible": True, "x": 100.0, "y": -220.0, "align": "CENTER_MIDDLE"}),
        _rec("WIRE", "w_vf1", 55, {"zIndex": 12}),
        _rec("LINE", "l_vf1", 56, {"startX": 100.0, "startY": -200.0, "endX": 300.0, "endY": -200.0, "lineGroup": "w_vf1"}),
        _rec("ATTR", "a_vf1", 57, {"parentId": "w_vf1", "key": "NET", "value": "VCC_FILT", "valueVisible": True, "x": 180.0, "y": -215.0}),
        _rec("WIRE", "w_vf2", 58, {"zIndex": 12}),
        _rec("LINE", "l_vf2", 59, {"startX": 300.0, "startY": -200.0, "endX": 450.0, "endY": -200.0, "lineGroup": "w_vf2"}),
        _rec("ATTR", "a_vf2", 60, {"parentId": "w_vf2", "key": "NET", "value": "VCC_FILT", "valueVisible": True, "x": 360.0, "y": -215.0}),
        # (B) Multi-segment connected island RAIL_ISO (no NetFlag):
        #     w_isl1 (long horizontal 80u) has its label colliding directly with R_BLK at (540,-350),
        #     while w_isl2 (shorter vertical 35u) has a clean non-colliding label in open space -> w_isl2 MUST survive!
        _rec("COMPONENT", "c_rblk", 61, {"partId": f"pr_{sym_r}", "x": 540.0, "y": -350.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "abk_d", 62, {"parentId": "c_rblk", "key": "Device", "value": dev_r, "valueVisible": False}),
        _rec("ATTR", "abk_s", 63, {"parentId": "c_rblk", "key": "Symbol", "value": sym_r, "valueVisible": False}),
        _rec("ATTR", "abk_n", 64, {"parentId": "c_rblk", "key": "Designator", "value": "R_BLK", "valueVisible": True, "x": 525.0, "y": -375.0}),
        _rec("WIRE", "w_isl1", 65, {"zIndex": 12}),
        _rec("LINE", "l_isl1", 66, {"startX": 500.0, "startY": -340.0, "endX": 580.0, "endY": -340.0, "lineGroup": "w_isl1"}),
        _rec("ATTR", "a_isl1", 67, {"parentId": "w_isl1", "key": "NET", "value": "RAIL_ISO", "valueVisible": True, "x": 525.0, "y": -348.0}),
        _rec("WIRE", "w_isl2", 68, {"zIndex": 12}),
        _rec("LINE", "l_isl2", 69, {"startX": 580.0, "startY": -340.0, "endX": 580.0, "endY": -305.0, "lineGroup": "w_isl2"}),
        _rec("ATTR", "a_isl2", 70, {"parentId": "w_isl2", "key": "NET", "value": "RAIL_ISO", "valueVisible": True, "x": 590.0, "y": -315.0}),
        _rec("WIRE", "w_isl3", 71, {"zIndex": 12}),
        _rec("LINE", "l_isl3", 72, {"startX": 500.0, "startY": -340.0, "endX": 500.0, "endY": -320.0, "lineGroup": "w_isl3"}),
        _rec("ATTR", "a_isl3", 73, {"parentId": "w_isl3", "key": "NET", "value": "RAIL_ISO", "valueVisible": True, "x": 515.0, "y": -348.0}),
        # (C) Two DISCONNECTED same-net stubs whose initial NET labels are ONLY 10u apart (<=20u!) -> BOTH must retain value="SPI_CLK"!
        _rec("WIRE", "w_da", 74, {"zIndex": 12}),
        _rec("LINE", "l_da", 75, {"startX": 200.0, "startY": -560.0, "endX": 250.0, "endY": -560.0, "lineGroup": "w_da"}),
        _rec("ATTR", "a_da", 76, {"parentId": "w_da", "key": "NET", "value": "SPI_CLK", "valueVisible": True, "x": 245.0, "y": -575.0}),
        _rec("WIRE", "w_db", 77, {"zIndex": 12}),
        _rec("LINE", "l_db", 78, {"startX": 270.0, "startY": -560.0, "endX": 320.0, "endY": -560.0, "lineGroup": "w_db"}),
        _rec("ATTR", "a_db", 79, {"parentId": "w_db", "key": "NET", "value": "SPI_CLK", "valueVisible": True, "x": 255.0, "y": -575.0}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    optimize_schematic_labels(sdoc, sp, deduplicate_net_attrs=True)
    # In-memory resolved_net remains intact even after net_name cleared to ""
    assert sdoc.wires["w_vf1"].net_name == "" and sdoc.wires["w_vf1"].resolved_net == "VCC_FILT"
    assert sdoc.wires["w_vf2"].net_name == "" and sdoc.wires["w_vf2"].resolved_net == "VCC_FILT"
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    # (A) Both connected wires up to 350u from VCC_FILT NetFlag have native EasyEDA empty value="" + valueVisible=False
    for wid in ("w_vf1", "w_vf2"):
        assert re_doc.wires[wid].net_attr_raw.get("value") == ""
        assert re_doc.wires[wid].net_attr_raw.get("valueVisible") is False
        assert re_doc.wires[wid].resolved_net == "VCC_FILT"
    # (B) Connected RAIL_ISO island kept ONLY the cleanest non-colliding label (w_isl2); w_isl1 & w_isl3 got value=""
    assert re_doc.wires["w_isl2"].net_attr_raw.get("value") == "RAIL_ISO"
    assert re_doc.wires["w_isl2"].net_attr_raw.get("valueVisible") is True
    for wid in ("w_isl1", "w_isl3"):
        assert re_doc.wires[wid].net_attr_raw.get("value") == ""
        assert re_doc.wires[wid].net_attr_raw.get("valueVisible") is False
        assert re_doc.wires[wid].resolved_net == "RAIL_ISO"
    # (C) Disconnected SPI_CLK stubs 10u apart BOTH preserved value="SPI_CLK" and separated with 0 overlap
    for wid in ("w_da", "w_db"):
        assert re_doc.wires[wid].net_attr_raw.get("value") == "SPI_CLK"
        assert re_doc.wires[wid].net_attr_raw.get("valueVisible") is True
    assert compute_sch_overlap_count(re_doc) == 0


def test_y_down_text_bbox_own_body_exclusion_and_header_wire_below_slot(tmp_path: Path) -> None:
    """Fix 2: y_down _text_bbox puts LEFT_BOTTOM at [y-h, y], catches missed collisions, & ejects Designator from own body."""
    # Direct _text_bbox geometric verification for y_down=True vs y_down=False
    bb_down = _text_bbox(755.0, -555.0, "1kΩ", 10.0, 0.0, "LEFT_BOTTOM", y_down=True)
    bb_up = _text_bbox(755.0, -555.0, "1kΩ", 10.0, 0.0, "LEFT_BOTTOM", y_down=False)
    assert abs(bb_down[1] - (-566.5)) < 1e-6 and abs(bb_down[3] - (-555.0)) < 1e-6
    assert abs(bb_up[1] - (-555.0)) < 1e-6 and abs(bb_up[3] - (-543.5)) < 1e-6
    bb_top_down = _text_bbox(300.0, -470.0, "V_OUT", 10.0, 0.0, "LEFT_TOP", y_down=True)
    assert abs(bb_top_down[1] - (-470.0)) < 1e-6 and abs(bb_top_down[3] - (-458.5)) < 1e-6
    # Collision at y=[-570.75, -559.25] caught by y_down=True, missed by Y-up
    nf_mid = _text_bbox(760.0, -565.0, "V_AMP", 10.0, 0.0, "CENTER_MIDDLE", y_down=True)
    assert _boxes_overlap(bb_down, nf_mid, pad=0.0)
    assert not _boxes_overlap(bb_up, nf_mid, pad=0.0)

    # Schematic test: 2-pin header with Designator trapped inside its own red RECT + short horizontal wire below Pin 2
    sch_p = tmp_path / "own_body_ydown.esch2"
    sym_h, dev_h = "sym_hdr_ob", "dev_hdr_ob"
    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_h}),
        _rec("META", "META", 2, {"title": "HDR_1X2", "docType": 2}),
        _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
        _rec("PART", "pr_hdr", 4, {"BBOX": [-15, -20, 15, 20], "title": ""}),
        _rec("RECT", "rc_hdr", 5, {"partId": "pr_hdr", "dotX1": -15, "dotY1": -20, "dotX2": 15, "dotY2": 20}),
        *_pin_recs("pr_hdr", "hp1", 6, 0.0, -30.0, 270.0, "1", "P1"),
        *_pin_recs("pr_hdr", "hp2", 9, 0.0, 30.0, 90.0, "2", "P2"),
        _rec("DOCHEAD", "DOCHEAD", 12, {"docType": "DEVICE", "uuid": dev_h}),
        _rec("META", "META", 13, {"title": "HDR_1X2", "attributes": {"Symbol": sym_h}}),
        _rec("DOCHEAD", "DOCHEAD", 20, {"docType": "SCH_PAGE", "uuid": "pg_ob"}),
        _rec("META", "META", 21, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 22, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # J_CONN at (300, -500) -> own body rect y in [-530, -470] (with pin coords [-30..30]), RECT [-15..15]x[-20..20]
        _rec("COMPONENT", "c_hdr", 30, {"partId": "pr_hdr", "x": 300.0, "y": -500.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "ah_d", 31, {"parentId": "c_hdr", "key": "Device", "value": dev_h, "valueVisible": False}),
        _rec("ATTR", "ah_s", 32, {"parentId": "c_hdr", "key": "Symbol", "value": sym_h, "valueVisible": False}),
        # Designator "J6" trapped smack inside J_CONN's red symbol rectangle at (295, -495)!
        _rec("ATTR", "ah_des", 33, {"parentId": "c_hdr", "key": "Designator", "value": "J6", "valueVisible": True, "x": 295.0, "y": -495.0, "align": "LEFT_BOTTOM"}),
        # Short horizontal wire below Pin 2 (300,-470)->(340,-470) whose LEFT_BOTTOM label sits upward into J_CONN!
        _rec("WIRE", "w_hdr2", 34, {"zIndex": 12}),
        _rec("LINE", "l_hdr2", 35, {"startX": 300.0, "startY": -470.0, "endX": 340.0, "endY": -470.0, "lineGroup": "w_hdr2"}),
        _rec("ATTR", "a_hdr2", 36, {"parentId": "w_hdr2", "key": "NET", "value": "V_HDR_OUT", "valueVisible": True, "x": 305.0, "y": -472.0, "align": "LEFT_BOTTOM"}),
    ]
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    obs_before = build_sch_obstacle_map(sdoc)
    assert obs_before["y_down"] is True
    assert "c_hdr" in obs_before["own_body_boxes"]
    assert compute_sch_overlap_count(sdoc) >= 2

    sp = SafeEschPatcher(sdoc)
    res = optimize_schematic_labels(sdoc, sp, deduplicate_net_attrs=True)
    assert res["after_overlap_count"] == 0
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    obs_after = build_sch_obstacle_map(re_doc)
    j6_tb = next(t for t in obs_after["text_boxes"] if t["parent_id"] == "c_hdr" and t["key"] == "Designator")
    assert not _boxes_overlap(j6_tb["bbox"], obs_after["own_body_boxes"]["c_hdr"], pad=0.0)
    hdr_net_tb = next(t for t in obs_after["text_boxes"] if t["parent_id"] == "w_hdr2" and t["key"] == "NET")
    assert not _boxes_overlap(hdr_net_tb["bbox"], obs_after["tight_component_boxes"]["c_hdr"], pad=0.5)
    assert compute_sch_overlap_count(re_doc) == 0


def test_boxed_opamp_double_parallel_feedback_wires_escapes_past_both_zero_bar_to_text_cross(tmp_path: Path) -> None:
    """Fix 3: boxed-in op-amp supply pin inside 20u parallel feedback wires escapes cleanly past BOTH wires (0 bar-to-text cross)."""
    from rf_pilot.engine.sch_symbol_art import _seg_seg_dist, _segs_intersect

    sch_p = tmp_path / "opamp_double_fb_tunnel.esch2"
    sym_op, dev_op = "sym_op_t", "dev_op_t"
    sym_r, dev_r = "sym_r_t", "dev_r_t"
    lines = (
        [
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_op}),
            _rec("META", "META", 2, {"title": "OPAMP_TUNNEL", "docType": 2}),
            _rec("CANVAS", "CANVAS", 3, {"originX": 0, "originY": 0}),
            _rec("PART", "pr_opt", 4, {"BBOX": [-35, -35, 35, 35], "title": ""}),
            _rec("RECT", "rc_opt", 5, {"partId": "pr_opt", "dotX1": -35, "dotY1": -35, "dotX2": 35, "dotY2": 35}),
            *_pin_recs("pr_opt", "p8", 6, 0.0, -40.0, 270.0, "8", "V+"),
            *_pin_recs("pr_opt", "p4", 9, 0.0, 40.0, 90.0, "4", "V-"),
            *_pin_recs("pr_opt", "p2", 12, -40.0, -10.0, 0.0, "2", "IN-"),
            *_pin_recs("pr_opt", "p1", 15, 40.0, 0.0, 180.0, "1", "OUT"),
            _rec("DOCHEAD", "DOCHEAD", 18, {"docType": "DEVICE", "uuid": dev_op}),
            _rec("META", "META", 19, {"title": "OPAMP_TUNNEL", "attributes": {"Symbol": sym_op}}),
        ]
        + _mk_2pin_lib(sym_r, dev_r, "RES_GAIN", 25)
        + [
            _rec("DOCHEAD", "DOCHEAD", 45, {"docType": "SCH_PAGE", "uuid": "pg_opt"}),
            _rec("META", "META", 46, {"title": "P1", "source": ""}),
            _rec("CANVAS", "CANVAS", 47, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
            # Op-amp at (500, -460) -> Pin 8 (V+) at (500, -500) pointing UP
            _rec("COMPONENT", "c_op", 50, {"partId": "pr_opt", "x": 500.0, "y": -460.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "aop_d", 51, {"parentId": "c_op", "key": "Device", "value": dev_op, "valueVisible": False}),
            _rec("ATTR", "aop_s", 52, {"parentId": "c_op", "key": "Symbol", "value": sym_op, "valueVisible": False}),
            _rec("ATTR", "aop_n", 53, {"parentId": "c_op", "key": "Designator", "value": "U_OP", "valueVisible": True, "x": 455.0, "y": -410.0}),
            # Feedback resistor R_GAIN sitting above-right with Value "1kΩ" (y_down LEFT_BOTTOM -> y=[-566.5, -555])
            _rec("COMPONENT", "c_rg", 54, {"partId": f"pr_{sym_r}", "x": 555.0, "y": -540.0, "rotation": 0, "yAxisUp": False}),
            _rec("ATTR", "arg_d", 55, {"parentId": "c_rg", "key": "Device", "value": dev_r, "valueVisible": False}),
            _rec("ATTR", "arg_s", 56, {"parentId": "c_rg", "key": "Symbol", "value": sym_r, "valueVisible": False}),
            _rec("ATTR", "arg_n", 57, {"parentId": "c_rg", "key": "Designator", "value": "R_GAIN", "valueVisible": True, "x": 555.0, "y": -555.0}),
            _rec("ATTR", "arg_v", 58, {"parentId": "c_rg", "key": "Value", "value": "1kΩ", "valueVisible": True, "x": 505.0, "y": -555.0, "align": "LEFT_BOTTOM"}),
            # Parallel horizontal feedback wire 1 at y=-520 (20u above pin 8) + left vertical wall at x=450
            _rec("WIRE", "w_fb_lo", 60, {"zIndex": 12}),
            _rec("LINE", "l_fbl_h", 61, {"startX": 450.0, "startY": -520.0, "endX": 575.0, "endY": -520.0, "lineGroup": "w_fb_lo"}),
            _rec("LINE", "l_fbl_l", 62, {"startX": 450.0, "startY": -520.0, "endX": 450.0, "endY": -470.0, "lineGroup": "w_fb_lo"}),
            _rec("LINE", "l_fbl_r", 63, {"startX": 575.0, "startY": -520.0, "endX": 575.0, "endY": -460.0, "lineGroup": "w_fb_lo"}),
            _rec("ATTR", "a_fbl", 64, {"parentId": "w_fb_lo", "key": "NET", "value": "FB_LO", "valueVisible": True, "x": 405.0, "y": -520.0}),
            # Parallel horizontal feedback wire 2 at y=-540 (20u above wire 1 -> tight 20u tunnel!) + outer walls
            _rec("WIRE", "w_fb_hi", 65, {"zIndex": 12}),
            _rec("LINE", "l_fbh_h", 66, {"startX": 430.0, "startY": -540.0, "endX": 535.0, "endY": -540.0, "lineGroup": "w_fb_hi"}),
            _rec("LINE", "l_fbh_l", 67, {"startX": 430.0, "startY": -540.0, "endX": 430.0, "endY": -460.0, "lineGroup": "w_fb_hi"}),
            _rec("ATTR", "a_fbh", 68, {"parentId": "w_fb_hi", "key": "NET", "value": "FB_HI", "valueVisible": True, "x": 385.0, "y": -540.0}),
            # Original supply wire from U_OP.8 on V_MAIN
            _rec("WIRE", "w_sup_op", 70, {"zIndex": 12}),
            _rec("LINE", "l_sup_op", 71, {"startX": 500.0, "startY": -500.0, "endX": 500.0, "endY": -590.0, "lineGroup": "w_sup_op"}),
            _rec("ATTR", "a_sup_op", 72, {"parentId": "w_sup_op", "key": "NET", "value": "V_MAIN", "valueVisible": True, "x": 505.0, "y": -585.0}),
        ]
    )
    sch_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    sdoc = parse_esch2(sch_p)
    sp = SafeEschPatcher(sdoc)
    sp.split_sch_net_pins("V_MAIN", {"VCC_OPAMP": {("U_OP", "8")}}, upstream_net="V_MAIN")
    sp.write_to_file(sch_p)

    re_doc = parse_esch2(sch_p)
    assert re_doc.get_component_pin_nets("U_OP").get("8") == "VCC_OPAMP"
    nf = next(c for c in re_doc.components.values() if c.is_net_flag and c.global_net_name == "VCC_OPAMP")
    tip_y, _up_s, bar_box = netflag_bar_geometry(nf)
    # Must escape PAST BOTH parallel feedback wires (not squeezed in [-540, -520] tunnel!)
    assert not (-540.0 <= nf.y <= -520.0), f"NetFlag squeezed inside 20u tunnel: ({nf.x}, {nf.y})"
    assert not (-540.0 <= tip_y <= -520.0), f"NetFlag T-bar squeezed inside 20u tunnel: tip_y={tip_y}"

    _, _, name_d = nf.child_attrs["Name"]
    nf_tb = _text_bbox(
        float(name_d["x"]), float(name_d["y"]), str(name_d["value"]),
        float(name_d.get("fontSize") or 10.0), float(name_d.get("rotation") or 0.0),
        str(name_d.get("align") or "CENTER_MIDDLE"), y_down=True,
    )
    tcx, tcy = 0.5 * (nf_tb[0] + nf_tb[2]), 0.5 * (nf_tb[1] + nf_tb[3])

    # Zero bar/stem foreign wire encroachment (<4u) AND zero bar-to-text foreign wire crossings!
    for w in re_doc.wires.values():
        if (w.resolved_net or w.net_name) == "VCC_OPAMP":
            continue
        for s in w.segments:
            assert _seg_seg_dist(nf.x, nf.y, nf.x, tip_y, s.start_x, s.start_y, s.end_x, s.end_y) >= 4.0
            assert _seg_seg_dist(nf.x - 8.0, tip_y, nf.x + 8.0, tip_y, s.start_x, s.start_y, s.end_x, s.end_y) >= 4.0
            assert not _segs_intersect(nf.x, tip_y, tcx, tcy, s.start_x, s.start_y, s.end_x, s.end_y), (
                f"Bar-to-text span ({nf.x},{tip_y})->({tcx},{tcy}) crosses foreign wire {w.id}"
            )
    # True y_down text bbox of VCC_OPAMP must NOT overlap R_GAIN's "1kΩ" label at y=[-566.5, -555.0]!
    obs = build_sch_obstacle_map(re_doc)
    rg_val_tb = next(t for t in obs["text_boxes"] if t["parent_id"] == "c_rg" and t["key"] == "Value")
    assert not _boxes_overlap(nf_tb, rg_val_tb["bbox"], pad=0.5), f"VCC_OPAMP {nf_tb} collides with 1kΩ {rg_val_tb['bbox']}"
    assert not _boxes_overlap(bar_box, rg_val_tb["bbox"], pad=0.5)


def test_split_offgrid_corner_and_sub_tol_net_preservation_and_unlabeled_nf_prune(tmp_path: Path) -> None:
    """P0-1/P0-2/P1-1 regression: off-grid L-corner keeps exact coords, >0.25u gaps never clear value='', and prune_orphaned_netflags checks resolved_net."""
    from rf_pilot.engine.sch_label_layout import optimize_schematic_labels
    from rf_pilot.engine.sch_symbol_art import prune_orphaned_netflags

    # 1) P0-1: Off-grid kept L-wire (202,-300)->(202,-252)->(300,-252) + 0.55u separated wire must NOT drop pin nets
    sch_p1 = tmp_path / "offgrid_split.esch2"
    lines1 = _mk_2pin_lib("sym_og", "dev_og", "R_OG", 1) + [
        _rec("DOCHEAD", "DOCHEAD", 30, {"docType": "SCH_PAGE", "uuid": "pg_og"}),
        _rec("META", "META", 31, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 32, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # U1 pin1 at (202,-300), U2 pin1 at (300,-252), U3 pin1 at (500,-300) stays on V_MAIN
        _rec("COMPONENT", "c_u1", 33, {"partId": "pr_sym_og", "x": 222.0, "y": -300.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "au1d", 34, {"parentId": "c_u1", "key": "Device", "value": "dev_og", "valueVisible": False}),
        _rec("ATTR", "au1s", 35, {"parentId": "c_u1", "key": "Symbol", "value": "sym_og", "valueVisible": False}),
        _rec("ATTR", "au1n", 36, {"parentId": "c_u1", "key": "Designator", "value": "U1", "valueVisible": True, "x": 215.0, "y": -315.0}),
        _rec("COMPONENT", "c_u2", 37, {"partId": "pr_sym_og", "x": 320.0, "y": -252.0, "rotation": 0, "yAxisUp": False}),
        _rec("ATTR", "au2d", 38, {"parentId": "c_u2", "key": "Device", "value": "dev_og", "valueVisible": False}),
        _rec("ATTR", "au2s", 39, {"parentId": "c_u2", "key": "Symbol", "value": "sym_og", "valueVisible": False}),
        _rec("ATTR", "au2n", 40, {"parentId": "c_u2", "key": "Designator", "value": "U2", "valueVisible": True, "x": 315.0, "y": -267.0}),
        _rec("WIRE", "w_l1", 41, {"zIndex": 15}),
        _rec("LINE", "l_l1", 42, {"startX": 202.0, "startY": -300.0, "endX": 202.0, "endY": -252.0, "lineGroup": "w_l1"}),
        _rec("ATTR", "a_l1", 43, {"parentId": "w_l1", "key": "NET", "value": "V_MAIN", "valueVisible": True, "x": 202.0, "y": -275.0}),
        _rec("WIRE", "w_l2", 44, {"zIndex": 15}),
        _rec("LINE", "l_l2", 45, {"startX": 202.0, "startY": -252.0, "endX": 300.0, "endY": -252.0, "lineGroup": "w_l2"}),
        _rec("ATTR", "a_l2", 46, {"parentId": "w_l2", "key": "NET", "value": "V_MAIN", "valueVisible": True, "x": 250.0, "y": -252.0}),
    ]
    sch_p1.write_text("\n".join(lines1) + "\n", encoding="utf-8", newline="\n")
    sd1 = parse_esch2(sch_p1)
    sp1 = SafeEschPatcher(sd1)
    sp1.split_sch_net_pins("V_MAIN", {"VDD_SUB": {("U1", "1"), ("U2", "1")}}, upstream_net="V_MAIN")
    sp1.write_to_file(sch_p1)
    re1 = parse_esch2(sch_p1)
    assert re1.get_component_pin_nets("U1").get("1") == "VDD_SUB"
    assert re1.get_component_pin_nets("U2").get("1") == "VDD_SUB"

    # 2) P0-2: 1.0u gap to NetFlag, 0.3u longitudinal overshoot, and 0.55u wire T-gap must NOT clear value=""
    sch_p2 = tmp_path / "gap_dedup.esch2"
    lines2 = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg_gd"}),
        _rec("META", "META", 2, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 3, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        # Wire 1.0u away from NetFlag at (100, -200)
        _rec("WIRE", "w_nf_gap", 10, {"zIndex": 15}),
        _rec("LINE", "l_nf_gap", 11, {"startX": 101.0, "startY": -200.0, "endX": 260.0, "endY": -200.0, "lineGroup": "w_nf_gap"}),
        _rec("ATTR", "a_nf_gap", 12, {"parentId": "w_nf_gap", "key": "NET", "value": "VDD_GAP", "valueVisible": True, "x": 180.0, "y": -205.0}),
        # Wire 0.3u longitudinally past NetFlag at (100, -300)
        _rec("WIRE", "w_nf_long", 13, {"zIndex": 15}),
        _rec("LINE", "l_nf_long", 14, {"startX": 100.3, "startY": -300.0, "endX": 260.0, "endY": -300.0, "lineGroup": "w_nf_long"}),
        _rec("ATTR", "a_nf_long", 15, {"parentId": "w_nf_long", "key": "NET", "value": "VDD_LONG", "valueVisible": True, "x": 180.0, "y": -305.0}),
        # Two SIG_X wires separated by 0.55u T-gap
        _rec("WIRE", "w_t1", 16, {"zIndex": 15}),
        _rec("LINE", "l_t1", 17, {"startX": 100.0, "startY": -400.0, "endX": 260.0, "endY": -400.0, "lineGroup": "w_t1"}),
        _rec("ATTR", "a_t1", 18, {"parentId": "w_t1", "key": "NET", "value": "SIG_X", "valueVisible": True, "x": 180.0, "y": -405.0}),
        _rec("WIRE", "w_t2", 19, {"zIndex": 15}),
        _rec("LINE", "l_t2", 20, {"startX": 180.0, "startY": -399.45, "endX": 180.0, "endY": -350.0, "lineGroup": "w_t2"}),
        _rec("ATTR", "a_t2", 21, {"parentId": "w_t2", "key": "NET", "value": "SIG_X", "valueVisible": True, "x": 185.0, "y": -375.0}),
    ]
    sch_p2.write_text("\n".join(lines2) + "\n", encoding="utf-8", newline="\n")
    sd2 = parse_esch2(sch_p2)
    sp2 = SafeEschPatcher(sd2)
    sp2.add_power_rail_flag(100.0, -200.0, "VDD_GAP", is_gnd=False, snap_to_grid=False)
    sp2.add_power_rail_flag(100.0, -300.0, "VDD_LONG", is_gnd=False, snap_to_grid=False)
    optimize_schematic_labels(sd2, sp2, deduplicate_net_attrs=True)
    sp2.write_to_file(sch_p2)
    re2 = parse_esch2(sch_p2)
    assert re2.wires["w_nf_gap"].resolved_net == "VDD_GAP"
    assert re2.wires["w_nf_long"].resolved_net == "VDD_LONG"
    assert re2.wires["w_t1"].resolved_net == "SIG_X"
    assert re2.wires["w_t2"].resolved_net == "SIG_X"

    # 3) P1-1: prune_orphaned_netflags deletes stale old_net NetFlag touching an unlabeled renamed sibling wire (resolved_net != old_net)
    sch_p3 = tmp_path / "prune_unlabeled_sibling.esch2"
    lines3 = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg_pr"}),
        _rec("META", "META", 2, {"title": "P1", "source": ""}),
        _rec("CANVAS", "CANVAS", 3, {"viewBox": [0, -825, 1170, 825], "scale": 1}),
        _rec("WIRE", "w_keep_old", 10, {"zIndex": 15}),
        _rec("LINE", "l_ko", 11, {"startX": 100.0, "startY": -200.0, "endX": 200.0, "endY": -200.0, "lineGroup": "w_keep_old"}),
        _rec("ATTR", "a_ko", 12, {"parentId": "w_keep_old", "key": "NET", "value": "VDD_MAIN", "valueVisible": True, "x": 150.0, "y": -205.0}),
    ]
    sch_p3.write_text("\n".join(lines3) + "\n", encoding="utf-8", newline="\n")
    sd3 = parse_esch2(sch_p3)
    sp3 = SafeEschPatcher(sd3)
    nf_old = sp3.add_power_rail_flag(200.0, -200.0, "VDD_MAIN", is_gnd=False, snap_to_grid=False)
    wid_sib = sp3.add_wire([(200.0, -200.0), (300.0, -200.0)], net_name="", snap_grid=False)
    sd3.wires[wid_sib].resolved_net = "VDD_SUB"
    removed = prune_orphaned_netflags(sp3, [nf_old["component_id"]], old_net_u="VDD_MAIN")
    assert nf_old["component_id"] in removed



