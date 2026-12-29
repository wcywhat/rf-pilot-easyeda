"""Comprehensive regression tests for Track P5 (`UPG-004a/b`, `UPG-005b`, `UPG-006a/b`,
`UPG-007`, `UPG-008`, `UPG-010a`, `UPG-012b`, `UPG-013a`):
- Exact `OVAL`, elliptical & rounded-`RECT` `pad_to_geometry` (`src/rf_pilot/eprj3/geometry.py`).
- All 12 universal deterministic checks in `src/rf_pilot/engine/cad_dfm_rules.py` on synthetic fixtures,
  real `Lab1..LAB5`, reference `cases/*`, and 1,060-component `H610` performance benchmark.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

import pytest
from shapely.geometry import LineString, Point

from rf_pilot.engine.cad_dfm_rules import run_cad_dfm_and_analog_interface_audit
from rf_pilot.eprj3.geometry import pad_to_geometry
from rf_pilot.eprj3.parser import PadPrimitive, find_epcb2_files, parse_epcb2

REPO_ROOT = Path(__file__).resolve().parents[1]
USER_LABS = REPO_ROOT / "output" / "user_labs"
LAB1_PATH = USER_LABS / "Lab1" / "Lab1.epru"
LAB2_PATH = USER_LABS / "LAB2" / "LAB2.epru"
LAB3_PATH = USER_LABS / "LAB3" / "LAB3.epru"
LAB4_PATH = USER_LABS / "LAB4" / "LAB4.epru"
LAB5_DIR = REPO_ROOT / "output" / "blind_study_labs" / "LAB5" / "LAB5" / "LAB5"
CASES_DIR = REPO_ROOT / "cases"
H610_DIR = REPO_ROOT / "output" / "wild_boards_bench" / "prepared" / "github_open_source" / "gh_h610_motherboard"


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _write_board(
    path: Path,
    extra: list[str],
    *,
    width_mil: float = 1600.0,
    height_mil: float = 1200.0,
    with_outline: bool = True,
    pre_blocks: list[str] | None = None,
) -> Path:
    lines: list[str] = list(pre_blocks or [])
    lines.extend([
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"p5-test","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", '["LAYER",3]', 3, {"layerType": "SILKSCREEN", "layerName": "TopSilkscreenLayer", "use": True}),
        _rec("LAYER", '["LAYER",4]', 4, {"layerType": "SILKSCREEN", "layerName": "BottomSilkscreenLayer", "use": True}),
        _rec("LAYER", '["LAYER",5]', 5, {"layerType": "SOLDERMASK", "layerName": "TopSolderMaskLayer", "use": True}),
        _rec("LAYER", '["LAYER",6]', 6, {"layerType": "SOLDERMASK", "layerName": "BottomSolderMaskLayer", "use": True}),
        _rec("LAYER", '["LAYER",11]', 7, {"layerType": "MECHANICAL", "layerName": "BoardOutline", "use": True}),
    ])
    if with_outline:
        lines.append(
            _rec(
                "POLY",
                "outline_1",
                8,
                {"layerId": 11, "netName": "", "width": 8, "path": [[0, 0, "L", width_mil, 0, width_mil, height_mil, 0, height_mil, 0, 0]]},
            )
        )
    lines.extend(extra)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def _safe_rule_rec(name: str, ticket: int, *, state: str = "DEFAULT", tt: float = 4.0157, tp: float = 5.9843, pour: float = 10.0) -> str:
    content = [
        [tt],
        [tp, tp],
        [tp, tp, tp],
        [tp, tp, tp, tp],
        [tp, tp, tp, tp, tp],
        [tp, tp, tp, tp, tp, tp],
        [tp, tp, tp, tp, tp, tp, tp],
        [pour, pour, pour, pour, pour, pour, pour, pour],
    ]
    return _rec(
        "RULE",
        json.dumps(["RULE", "SAFE", name], separators=(",", ":"), ensure_ascii=False),
        ticket,
        {"ruleState": state, "ruleContext": {"unit": "mm", "isForAll": "ALL", "safeSpacing": [{"layerId": 1, "isOpen": True, "content": content}]}},
    )


def _sym_block(sym_uuid: str, dev_uuid: str, title: str, pins: list[tuple[str, str, str]]) -> list[str]:
    out = [
        f'{{"type":"DOCHEAD"}}||{{"docType":"SYMBOL","uuid":"{sym_uuid}","client":"test"}}|',
    ]
    t = 1
    for pnum, pname, ptype in pins:
        pid = f"pin_{pnum}"
        out.append(_rec("ATTR", f"a_{pid}_num", t, {"parentId": pid, "key": "Pin Number", "value": pnum}))
        out.append(_rec("ATTR", f"a_{pid}_name", t + 1, {"parentId": pid, "key": "Pin Name", "value": pname}))
        out.append(_rec("ATTR", f"a_{pid}_type", t + 2, {"parentId": pid, "key": "Pin Type", "value": ptype}))
        t += 3
    out.extend([
        f'{{"type":"DOCHEAD"}}||{{"docType":"DEVICE","uuid":"{dev_uuid}","client":"test"}}|',
        _rec("META", "meta_dev", 1, {"title": title, "attributes": {"Symbol": sym_uuid, "Manufacturer Part": title}}),
    ])
    return out


# ---------------------------------------------------------------------------
# 1. UPG-006a: Exact OVAL, Elliptical & Rounded-Rect `pad_to_geometry`
# ---------------------------------------------------------------------------
def test_pad_to_geometry_oval_ellipse_and_rounded_rect() -> None:
    # 1. OVAL vertical rotated -90 deg -> horizontal stadium 73.425 x 24.803 mil
    p_oval = PadPrimitive(
        id="p1", ticket=1, net_name="N1", layer_id=1, num="1",
        center_x=100.0, center_y=200.0, pad_angle=-90.0,
        default_pad={"padType": "OVAL", "width": 24.803, "height": 73.425},
    )
    g_oval = pad_to_geometry(p_oval)
    x0, y0, x1, y1 = g_oval.bounds
    assert (x1 - x0) == pytest.approx(73.425, abs=0.05)
    assert (y1 - y0) == pytest.approx(24.803, abs=0.05)
    # Corner of bounding box must NOT be inside the OVAL stadium!
    assert not g_oval.contains(Point(x1 - 0.5, y1 - 0.5))
    # Exact stadium area = (L - W) * W + pi * (W/2)^2
    r = 24.803 / 2.0
    expected_area = (73.425 - 24.803) * 24.803 + math.pi * r * r
    assert g_oval.area == pytest.approx(expected_area, rel=0.02)

    # 2. ELLIPSE with w != h (rotated 90 deg) -> scaled ellipse, NOT circle of max(w, h)/2
    p_ell = PadPrimitive(
        id="p2", ticket=1, net_name="N2", layer_id=1, num="2",
        center_x=0.0, center_y=0.0, pad_angle=90.0,
        default_pad={"padType": "ELLIPSE", "width": 40.0, "height": 20.0},
    )
    g_ell = pad_to_geometry(p_ell)
    ex0, ey0, ex1, ey1 = g_ell.bounds
    assert (ex1 - ex0) == pytest.approx(20.0, abs=0.1)
    assert (ey1 - ey0) == pytest.approx(40.0, abs=0.1)
    assert g_ell.area == pytest.approx(math.pi * 20.0 * 10.0, rel=0.02)

    # 3. Rounded RECT with radius > 0 (both normal and clamped > min(w,h)/2)
    p_rrect = PadPrimitive(
        id="p3", ticket=1, net_name="N3", layer_id=1, num="3",
        center_x=50.0, center_y=50.0, pad_angle=0.0,
        default_pad={"padType": "RECT", "width": 40.0, "height": 20.0, "radius": 5.0},
    )
    g_rr = pad_to_geometry(p_rrect)
    assert (g_rr.bounds[2] - g_rr.bounds[0]) == pytest.approx(40.0, abs=0.05)
    assert (g_rr.bounds[3] - g_rr.bounds[1]) == pytest.approx(20.0, abs=0.05)
    assert not g_rr.contains(Point(70.0 - 0.3, 60.0 - 0.3))
    expected_rr_area = 40.0 * 20.0 - (4.0 - math.pi) * (5.0 ** 2)
    assert g_rr.area == pytest.approx(expected_rr_area, rel=0.02)

    # Clamped radius > min(w,h)/2 degenerates smoothly to stadium without empty geometry
    p_clamp = PadPrimitive(
        id="p4", ticket=1, net_name="N4", layer_id=1, num="4",
        center_x=0.0, center_y=0.0, pad_angle=45.0,
        default_pad={"padType": "RECT", "width": 40.0, "height": 20.0, "radius": 50.0},
    )
    g_cl = pad_to_geometry(p_clamp)
    assert not g_cl.is_empty and g_cl.area == pytest.approx(20.0 * 20.0 + math.pi * 100.0, rel=0.02)


@pytest.mark.skipif(not (LAB1_PATH.is_file() and LAB2_PATH.is_file()), reason="Lab1/LAB2 fixtures missing")
def test_exact_oval_clearance_on_lab1_and_lab2() -> None:
    lab1 = parse_epcb2(LAB1_PATH)
    p1_cid = next(cid for cid, c in lab1.components.items() if c.designator == "P1")
    p1_3 = next(p for p in lab1.pads.values() if p.id.startswith(p1_cid) and p.num == "3")
    g_p1_3 = pad_to_geometry(p1_3)
    d_lab1 = min(LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(g_p1_3) - ln.width / 2.0 for ln in lab1.net_lines("$1N27", 1))
    assert d_lab1 == pytest.approx(5.9843, abs=0.02)

    lab2 = parse_epcb2(LAB2_PATH)
    u3_cid = next(cid for cid, c in lab2.components.items() if c.designator == "U3")
    u3_6 = next(p for p in lab2.pads.values() if p.id.startswith(u3_cid) and p.num == "6")
    g_u3_6 = pad_to_geometry(u3_6)
    d_lab2 = min(LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(g_u3_6) - ln.width / 2.0 for ln in lab2.net_lines("$1N62", 1))
    assert d_lab2 == pytest.approx(5.9843, abs=0.02)


# ---------------------------------------------------------------------------
# 2. Checks 1-6: Outline, Floating Vias, Via-in-Pad, Clearance DRC, Mask, Rules
# ---------------------------------------------------------------------------
def test_check1_missing_board_outline(tmp_path: Path) -> None:
    bad = _write_board(
        tmp_path / "no_outline.epcb2",
        [_rec("COMPONENT", "c1", 10, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "R1"}})],
        with_outline=False,
    )
    hits = [i for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(bad)) if i.code == "MISSING_BOARD_OUTLINE"]
    assert len(hits) == 1 and hits[0].severity == "CRITICAL"

    good = _write_board(
        tmp_path / "with_outline.epcb2",
        [_rec("COMPONENT", "c1", 10, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "R1"}})],
        with_outline=True,
    )
    assert not any(i.code == "MISSING_BOARD_OUTLINE" for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(good)))


def test_check2_floating_unassigned_vias_and_aggregation(tmp_path: Path) -> None:
    # 25 floating vias punching a GND pour -> must aggregate cleanly into 1 CRITICAL finding, plus 1 isolated -> 1 WARNING
    recs = [
        _rec("POUR", "p_gnd", 10, {"netName": "GND", "layerId": 2, "name": "POUR1", "path": [[100, 100, "L", 700, 100, 700, 700, 100, 700, 100, 100]]}),
        _rec("VIA", "v_ok", 11, {"netName": "GND", "centerX": 200, "centerY": 200, "holeDiameter": 12, "viaDiameter": 24}),
        _rec("VIA", "v_warn", 12, {"netName": "", "centerX": 1200, "centerY": 900, "holeDiameter": 12, "viaDiameter": 24}),
    ]
    for k in range(25):
        recs.append(_rec("VIA", f"vf_{k}", 20 + k, {"netName": "", "centerX": 150 + k * 15, "centerY": 300, "holeDiameter": 12, "viaDiameter": 24}))
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "fvia.epcb2", recs)))
    fvs = [i for i in issues if i.code == "FLOATING_UNASSIGNED_VIA"]
    crits = [i for i in fvs if i.severity == "CRITICAL"]
    warns = [i for i in fvs if i.severity == "WARNING"]
    assert len(crits) == 1 and crits[0].metrics["floating_via_count"] == 25
    assert len(warns) == 1 and warns[0].metrics["floating_via_count"] == 1


def test_check3_unplugged_via_in_smd_pad(tmp_path: Path) -> None:
    recs = [
        _rec("COMPONENT", "c_u1", 10, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "U1"}}),
        _rec("COMPONENT", "c_u2", 11, {"layerId": 1, "x": 700, "y": 300, "angle": 0, "attrs": {"Designator": "U2"}}),
        _rec("PAD", "c_u1e1", 12, {"netName": "5V", "layerId": 1, "num": "3", "centerX": 300, "centerY": 300, "defaultPad": {"padType": "RECT", "width": 160, "height": 160}}),
        _rec("PAD", "c_u2e1", 13, {"netName": "GND", "layerId": 1, "num": "EP", "centerX": 700, "centerY": 300, "defaultPad": {"padType": "RECT", "width": 160, "height": 160}}),
        # 2 open vias in U1.3 -> WARNING aggregated for U1
        _rec("VIA", "v1", 14, {"netName": "5V", "centerX": 270, "centerY": 300, "holeDiameter": 12, "viaDiameter": 24}),
        _rec("VIA", "v2", 15, {"netName": "5V", "centerX": 330, "centerY": 300, "holeDiameter": 12, "viaDiameter": 24}),
        # Resin-plugged POFV via in U2.EP -> must NOT fire!
        _rec("VIA", "v3", 16, {"netName": "GND", "centerX": 700, "centerY": 300, "holeDiameter": 12, "viaDiameter": 24, "ruleName": "VIPPO_RESIN"}),
    ]
    hits = [i for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "vip.epcb2", recs))) if i.code == "UNPLUGGED_VIA_IN_SMD_PAD"]
    assert len(hits) == 1
    assert hits[0].severity == "WARNING" and hits[0].designators == ["U1"] and hits[0].metrics["via_count"] == 2


def test_check4_copper_clearance_drc_rules_and_zero_fp_on_exact_rule(tmp_path: Path) -> None:
    recs = [
        _safe_rule_rec("1oz", 10, state="DEFAULT", tt=4.0157, tp=5.9843, pour=10.0),
        _rec("COMPONENT", "c_u1", 11, {"layerId": 1, "x": 200, "y": 200, "angle": 0, "attrs": {"Designator": "U1"}}),
        # OVAL pad centered (200, 200), 20x60 mil -> top edge at y=230
        _rec("PAD", "c_u1e1", 12, {"netName": "NET_P", "layerId": 1, "num": "1", "centerX": 200, "centerY": 200, "defaultPad": {"padType": "OVAL", "width": 20, "height": 60}}),
        # Compliant trace at y=240.9843, w=10 -> gap = 240.9843 - 5 - 230 = 5.9843 mil -> 0 violation!
        _rec("LINE", "l_ok", 13, {"netName": "NET_OK", "layerId": 1, "startX": 150, "startY": 240.9843, "endX": 250, "endY": 240.9843, "width": 10}),
        # Violating track-to-track: 2.2 mil gap (< 3.0 mil -> CRITICAL)
        _rec("LINE", "l_a", 14, {"netName": "SIG_A", "layerId": 1, "startX": 500, "startY": 500, "endX": 700, "endY": 500, "width": 10}),
        _rec("LINE", "l_b", 15, {"netName": "SIG_B", "layerId": 1, "startX": 500, "startY": 512.2, "endX": 700, "endY": 512.2, "width": 10}),
        # Violating track-to-pad: 4.5 mil gap (< 5.9843 - 0.15, >= 3.0 -> WARNING)
        _rec("LINE", "l_warn", 16, {"netName": "NET_W", "layerId": 1, "startX": 150, "startY": 160.5, "endX": 250, "endY": 160.5, "width": 10}),
    ]
    hits = [i for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "drc.epcb2", recs))) if i.code == "COPPER_CLEARANCE_DRC_VIOLATION"]
    by_nets = {tuple(sorted((h.metrics["net_a"], h.metrics["net_b"]))): h for h in hits}
    assert ("NET_OK", "NET_P") not in by_nets
    assert by_nets[("SIG_A", "SIG_B")].severity == "CRITICAL" and by_nets[("SIG_A", "SIG_B")].metrics["clearance_mil"] == pytest.approx(2.2, abs=0.05)
    assert by_nets[("NET_P", "NET_W")].severity == "WARNING" and by_nets[("NET_P", "NET_W")].metrics["clearance_mil"] == pytest.approx(4.5, abs=0.05)


def test_check5_solder_mask_opening_bridge_risk(tmp_path: Path) -> None:
    recs = [
        # Single-net thermal opening -> MUST produce 0 findings!
        _rec("FILL", "m_single", 10, {"layerId": 5, "netName": "", "path": [["R", 100, 300, 120, 120, 0, 0]]}),
        _rec("LINE", "l_gnd_only", 11, {"netName": "GND", "layerId": 1, "startX": 120, "startY": 240, "endX": 200, "endY": 240, "width": 20}),
        # Multi-net opening co-exposing 5V and OUT at 6.5 mil -> CRITICAL!
        _rec("FILL", "m_bridge", 12, {"layerId": 5, "netName": "", "path": [["R", 500, 400, 200, 120, 0, 0]]}),
        _rec("LINE", "l_5v", 13, {"netName": "5V", "layerId": 1, "startX": 520, "startY": 350, "endX": 680, "endY": 350, "width": 10}),
        _rec("LINE", "l_out", 14, {"netName": "OUT", "layerId": 1, "startX": 520, "startY": 333.5, "endX": 680, "endY": 333.5, "width": 10}),
        # Multi-net opening co-exposing SIG1 and SIG2 at 12.0 mil (non-power SMD) -> WARNING!
        _rec("FILL", "m_warn", 15, {"layerId": 6, "netName": "", "path": [["R", 900, 400, 200, 120, 0, 0]]}),
        _rec("LINE", "l_s1", 16, {"netName": "SIG1", "layerId": 2, "startX": 920, "startY": 350, "endX": 1080, "endY": 350, "width": 10}),
        _rec("LINE", "l_s2", 17, {"netName": "SIG2", "layerId": 2, "startX": 920, "startY": 328.0, "endX": 1080, "endY": 328.0, "width": 10}),
    ]
    hits = {i.metrics["opening_id"]: i for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "mask.epcb2", recs))) if i.code == "SOLDER_MASK_OPENING_BRIDGE_RISK"}
    assert "m_single" not in hits
    assert hits["m_bridge"].severity == "CRITICAL" and hits["m_bridge"].metrics["min_gap_mil"] == pytest.approx(6.5, abs=0.1)
    assert hits["m_warn"].severity == "WARNING" and hits["m_warn"].metrics["min_gap_mil"] == pytest.approx(12.0, abs=0.1)


def test_check6_asymmetric_custom_rule_binding(tmp_path: Path) -> None:
    base = [
        _safe_rule_rec("default_1oz", 10, state="DEFAULT", pour=10.0),
        _safe_rule_rec("RF_CPWG", 11, state="NORMAL", pour=6.0),
        _rec("COMPONENT", "c_sma", 12, {"layerId": 1, "x": 300, "y": 300, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "SMA-KWE"}}),
        _rec("PAD", "c_smae1", 13, {"netName": "RF_OUT", "layerId": 12, "num": "1", "centerX": 300, "centerY": 300, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD", "c_smae2", 14, {"netName": "GND", "layerId": 12, "num": "2", "centerX": 380, "centerY": 300, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD_NET", '["PAD_NET","c_sma","1","e1"]', 15, {"padNet": "RF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_sma","2","e2"]', 16, {"padNet": "GND"}),
        _rec("RULE_SELECTOR", '["RULE_SELECTOR",["NET","GND"]]', 17, {"ruleOrder": 4, "ruleKeyValue": {"SAFE": "RF_CPWG"}}),
    ]
    # Asymmetric (only GND bound) -> WARNING
    asym_hits = [i for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "asym.epcb2", base))) if i.code == "ASYMMETRIC_CUSTOM_RULE_BINDING"]
    assert len(asym_hits) == 1 and asym_hits[0].severity == "WARNING" and "RF_OUT" in asym_hits[0].metrics["unbound_rf_nets"]

    # Symmetric (both GND and RF_OUT bound) -> 0 findings!
    sym_recs = base + [_rec("RULE_SELECTOR", '["RULE_SELECTOR",["NET","RF_OUT"]]', 18, {"ruleOrder": 4, "ruleKeyValue": {"SAFE": "RF_CPWG"}})]
    assert not any(i.code == "ASYMMETRIC_CUSTOM_RULE_BINDING" for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "sym.epcb2", sym_recs))))


# ---------------------------------------------------------------------------
# 3. Checks 7-12: Analog Op-Amp, Coax Series-R, Digital Header, Sparse GND, Silk & BOM
# ---------------------------------------------------------------------------
def test_checks7_8_9_opamp_cap_load_dc_gain_and_coax_series_r(tmp_path: Path) -> None:
    sym = _sym_block(
        "sym_op", "dev_op", "OPA2376",
        [("1", "OUT1", "OUT"), ("2", "IN1-", "IN"), ("3", "IN1+", "IN"), ("4", "V-", "Power"),
         ("5", "IN2+", "IN"), ("6", "IN2-", "IN"), ("7", "OUT2", "OUT"), ("8", "V+", "Power")],
    )
    recs = [
        _rec("COMPONENT", "c_u1", 10, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "Device": "dev_op"}}),
        # CH1: unity-gain follower driving direct 220 nF to GND -> CRITICAL OPAMP_CAPACITIVE_LOAD_STABILITY_RISK
        _rec("PAD_NET", '["PAD_NET","c_u1","1","e1"]', 11, {"padNet": "VREF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","2","e2"]', 12, {"padNet": "VREF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","3","e3"]', 13, {"padNet": "VREF_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","4","e4"]', 14, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","8","e8"]', 15, {"padNet": "5V"}),
        _rec("COMPONENT", "c_c1", 16, {"layerId": 1, "x": 380, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "Value": "220nF"}}),
        _rec("PAD_NET", '["PAD_NET","c_c1","1","e1"]', 17, {"padNet": "VREF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_c1","2","e2"]', 18, {"padNet": "GND"}),
        # CH2: single-supply high DC gain (1 + 47k/1k = 48x >= 20x) + 10k series R before output SMA J1
        _rec("PAD_NET", '["PAD_NET","c_u1","5","e5"]', 19, {"padNet": "SIG_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","6","e6"]', 20, {"padNet": "FB_NODE"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","7","e7"]', 21, {"padNet": "AMP_OUT"}),
        _rec("COMPONENT", "c_rfb", 22, {"layerId": 1, "x": 450, "y": 400, "angle": 0, "attrs": {"Designator": "R1", "Value": "47k"}}),
        _rec("PAD_NET", '["PAD_NET","c_rfb","1","e1"]', 23, {"padNet": "AMP_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_rfb","2","e2"]', 24, {"padNet": "FB_NODE"}),
        _rec("COMPONENT", "c_rg", 25, {"layerId": 1, "x": 450, "y": 450, "angle": 0, "attrs": {"Designator": "R2", "Value": "1k"}}),
        _rec("PAD_NET", '["PAD_NET","c_rg","1","e1"]', 26, {"padNet": "FB_NODE"}),
        _rec("PAD_NET", '["PAD_NET","c_rg","2","e2"]', 27, {"padNet": "GND"}),
        _rec("COMPONENT", "c_rser", 28, {"layerId": 1, "x": 550, "y": 400, "angle": 0, "attrs": {"Designator": "R3", "Value": "10k"}}),
        _rec("PAD_NET", '["PAD_NET","c_rser","1","e1"]', 29, {"padNet": "AMP_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_rser","2","e2"]', 30, {"padNet": "COAX_MID"}),
        _rec("COMPONENT", "c_cc", 31, {"layerId": 1, "x": 620, "y": 400, "angle": 0, "attrs": {"Designator": "C2", "Value": "1uF"}}),
        _rec("PAD_NET", '["PAD_NET","c_cc","1","e1"]', 32, {"padNet": "COAX_MID"}),
        _rec("PAD_NET", '["PAD_NET","c_cc","2","e2"]', 33, {"padNet": "COAX_OUT"}),
        _rec("COMPONENT", "c_j1", 34, {"layerId": 1, "x": 750, "y": 400, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "SMA-KWE"}}),
        _rec("PAD_NET", '["PAD_NET","c_j1","1","e1"]', 35, {"padNet": "COAX_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_j1","2","e2"]', 36, {"padNet": "GND"}),
    ]
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "analog.epcb2", recs, pre_blocks=sym)))
    by_code = {i.code: i for i in issues}
    assert by_code["OPAMP_CAPACITIVE_LOAD_STABILITY_RISK"].severity == "CRITICAL"
    assert by_code["OPAMP_CAPACITIVE_LOAD_STABILITY_RISK"].metrics["total_direct_cap_nf"] == pytest.approx(220.0, abs=0.1)
    assert by_code["OPAMP_HIGH_DC_GAIN_OFFSET_RISK"].severity == "WARNING"
    assert by_code["OPAMP_HIGH_DC_GAIN_OFFSET_RISK"].metrics["dc_gain"] == pytest.approx(48.0, abs=0.1)
    assert by_code["OUTPUT_PORT_HIGH_SERIES_IMPEDANCE"].severity == "WARNING"
    assert by_code["OUTPUT_PORT_HIGH_SERIES_IMPEDANCE"].metrics["series_resistor"] == "R3"

    # Negative guard: adding R_iso between OUT1 and C1 + C_block in series with R2 + 50R R3 -> all 3 clear!
    clean_recs = [
        _rec("COMPONENT", "c_u1", 10, {"layerId": 1, "x": 300, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "Device": "dev_op"}}),
        _rec("PAD_NET", '["PAD_NET","c_u1","1","e1"]', 11, {"padNet": "VREF_DRV"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","2","e2"]', 12, {"padNet": "VREF_DRV"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","3","e3"]', 13, {"padNet": "VREF_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","4","e4"]', 14, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","8","e8"]', 15, {"padNet": "5V"}),
        _rec("COMPONENT", "c_riso", 16, {"layerId": 1, "x": 350, "y": 400, "angle": 0, "attrs": {"Designator": "R0", "Value": "22R"}}),
        _rec("PAD_NET", '["PAD_NET","c_riso","1","e1"]', 17, {"padNet": "VREF_DRV"}),
        _rec("PAD_NET", '["PAD_NET","c_riso","2","e2"]', 18, {"padNet": "VREF_OUT"}),
        _rec("COMPONENT", "c_c1", 19, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "Value": "220nF"}}),
        _rec("PAD_NET", '["PAD_NET","c_c1","1","e1"]', 20, {"padNet": "VREF_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_c1","2","e2"]', 21, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","5","e5"]', 22, {"padNet": "SIG_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","6","e6"]', 23, {"padNet": "FB_NODE"}),
        _rec("PAD_NET", '["PAD_NET","c_u1","7","e7"]', 24, {"padNet": "AMP_OUT"}),
        _rec("COMPONENT", "c_rfb", 25, {"layerId": 1, "x": 450, "y": 400, "angle": 0, "attrs": {"Designator": "R1", "Value": "47k"}}),
        _rec("PAD_NET", '["PAD_NET","c_rfb","1","e1"]', 26, {"padNet": "AMP_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_rfb","2","e2"]', 27, {"padNet": "FB_NODE"}),
        _rec("COMPONENT", "c_rg", 28, {"layerId": 1, "x": 450, "y": 450, "angle": 0, "attrs": {"Designator": "R2", "Value": "1k"}}),
        _rec("PAD_NET", '["PAD_NET","c_rg","1","e1"]', 29, {"padNet": "FB_NODE"}),
        _rec("PAD_NET", '["PAD_NET","c_rg","2","e2"]', 30, {"padNet": "AC_MID"}),
        _rec("COMPONENT", "c_cblk", 31, {"layerId": 1, "x": 450, "y": 500, "angle": 0, "attrs": {"Designator": "C3", "Value": "10uF"}}),
        _rec("PAD_NET", '["PAD_NET","c_cblk","1","e1"]', 32, {"padNet": "AC_MID"}),
        _rec("PAD_NET", '["PAD_NET","c_cblk","2","e2"]', 33, {"padNet": "GND"}),
        _rec("COMPONENT", "c_rser", 34, {"layerId": 1, "x": 550, "y": 400, "angle": 0, "attrs": {"Designator": "R3", "Value": "50R"}}),
        _rec("PAD_NET", '["PAD_NET","c_rser","1","e1"]', 35, {"padNet": "AMP_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_rser","2","e2"]', 36, {"padNet": "COAX_OUT"}),
        _rec("COMPONENT", "c_j1", 37, {"layerId": 1, "x": 750, "y": 400, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "SMA-KWE"}}),
        _rec("PAD_NET", '["PAD_NET","c_j1","1","e1"]', 38, {"padNet": "COAX_OUT"}),
        _rec("PAD_NET", '["PAD_NET","c_j1","2","e2"]', 39, {"padNet": "GND"}),
    ]
    clean_codes = {i.code for i in run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "analog_ok.epcb2", clean_recs, pre_blocks=sym)))}
    assert not (clean_codes & {"OPAMP_CAPACITIVE_LOAD_STABILITY_RISK", "OPAMP_HIGH_DC_GAIN_OFFSET_RISK", "OUTPUT_PORT_HIGH_SERIES_IMPEDANCE"})


def test_checks10_11_12_digital_header_sparse_gnd_silk_and_bom(tmp_path: Path) -> None:
    # 1600 x 1200 mil = 1238.7 mm^2 -> 2 GND vias = 619 mm^2/via (> 250 mm^2/via) -> SPARSE_GND_STITCHING_VIAS!
    recs = [
        _rec("POUR", "p1", 10, {"netName": "GND", "layerId": 1, "name": "P1", "path": [[20, 20, "L", 1580, 20, 1580, 1180, 20, 1180, 20, 20]]}),
        _rec("POUR", "p2", 11, {"netName": "GND", "layerId": 2, "name": "P2", "path": [[20, 20, "L", 1580, 20, 1580, 1180, 20, 1180, 20, 20]]}),
        _rec("VIA", "vg1", 12, {"netName": "GND", "centerX": 200, "centerY": 200, "holeDiameter": 12, "viaDiameter": 24}),
        _rec("VIA", "vg2", 13, {"netName": "GND", "centerX": 400, "centerY": 200, "holeDiameter": 12, "viaDiameter": 24}),
        # Digital SPI header H1 with 0 GND pins -> DIGITAL_CONNECTOR_MISSING_GND_RETURN
        _rec("COMPONENT", "c_h1", 14, {"layerId": 1, "x": 300, "y": 900, "angle": 0, "attrs": {"Designator": "H1", "DeviceName": "HDR-1x4P", "Supplier Part": "C999999", "FootprintName": "HDR-A"}}),
        _rec("PAD_NET", '["PAD_NET","c_h1","1","e1"]', 15, {"padNet": "SPI_SCK"}),
        _rec("PAD_NET", '["PAD_NET","c_h1","2","e2"]', 16, {"padNet": "SPI_MOSI"}),
        _rec("PAD_NET", '["PAD_NET","c_h1","3","e3"]', 17, {"padNet": "SPI_CS"}),
        _rec("PAD_NET", '["PAD_NET","c_h1","4","e4"]', 18, {"padNet": "3V3"}),
        # Second header H2 with SAME Supplier Part C999999 but different FootprintName + GND pin -> BOM_FOOTPRINT_INCONSISTENCY (and NO missing GND on H2)
        _rec("COMPONENT", "c_h2", 19, {"layerId": 1, "x": 1200, "y": 900, "angle": 0, "attrs": {"Designator": "H2", "DeviceName": "HDR-1x4P", "Supplier Part": "C999999", "FootprintName": "HDR-B"}}),
        _rec("PAD_NET", '["PAD_NET","c_h2","1","e1"]', 20, {"padNet": "I2C_SDA"}),
        _rec("PAD_NET", '["PAD_NET","c_h2","2","e2"]', 21, {"padNet": "I2C_SCL"}),
        _rec("PAD_NET", '["PAD_NET","c_h2","3","e3"]', 22, {"padNet": "GND"}),
        # SMA connector J1 for LO port at (1300, 300) + misplaced 'LO' silkscreen 400 mil away colliding with 'MIXER'
        _rec("COMPONENT", "c_j1", 23, {"layerId": 1, "x": 1300, "y": 300, "angle": 0, "attrs": {"Designator": "J1", "DeviceName": "SMA-KWE"}}),
        _rec("PAD", "c_j1e1", 24, {"netName": "LO", "layerId": 12, "num": "5", "centerX": 1300, "centerY": 300, "defaultPad": {"padType": "ELLIPSE", "width": 60, "height": 60}}),
        _rec("PAD_NET", '["PAD_NET","c_j1","5","e1"]', 25, {"padNet": "LO"}),
        _rec("STRING", "s_lo", 26, {"layerId": 3, "text": "LO", "x": 1300, "y": 720, "fontSize": 80, "strokeWidth": 8, "origin": "LEFT_BOTTOM", "angle": 0}),
        _rec("STRING", "s_mix", 27, {"layerId": 3, "text": "MIXER", "x": 1250, "y": 740, "fontSize": 50, "strokeWidth": 6, "origin": "LEFT_BOTTOM", "angle": 0}),
    ]
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(_write_board(tmp_path / "misc.epcb2", recs)))
    by_code = {i.code: i for i in issues}
    assert by_code["DIGITAL_CONNECTOR_MISSING_GND_RETURN"].designators == ["H1"]
    assert by_code["SPARSE_GND_STITCHING_VIAS"].severity == "WARNING" and by_code["SPARSE_GND_STITCHING_VIAS"].metrics["gnd_via_count"] == 2
    assert by_code["PORT_LABEL_SILKSCREEN_MISPLACED"].metrics["text"] == "LO"
    assert "MIXER" in by_code["PORT_LABEL_SILKSCREEN_MISPLACED"].metrics["collides_with"]
    assert by_code["BOM_FOOTPRINT_INCONSISTENCY"].severity == "INFO" and set(by_code["BOM_FOOTPRINT_INCONSISTENCY"].designators) == {"H1", "H2"}


# ---------------------------------------------------------------------------
# 4. Real Boards (`Lab1..LAB5`, `cases/*`, 1,060-comp `H610`) & Line-Count Guard
# ---------------------------------------------------------------------------
def test_cad_dfm_rules_hard_line_ceiling() -> None:
    n_lines = len((REPO_ROOT / "src" / "rf_pilot" / "engine" / "cad_dfm_rules.py").read_text(encoding="utf-8").splitlines())
    assert n_lines <= 1000, f"cad_dfm_rules.py exceeded 1000-line hard ceiling ({n_lines} lines)"


def test_reference_cases_zero_spurious_findings() -> None:
    for case_dir in sorted(CASES_DIR.iterdir()):
        pcb = case_dir / "pcb" / "PCB1.epcb2"
        if not pcb.is_file():
            continue
        issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(pcb))
        assert not any(i.severity == "CRITICAL" for i in issues), f"Spurious CRITICAL on {case_dir.name}: {issues}"
        assert not any(i.code == "COPPER_CLEARANCE_DRC_VIOLATION" for i in issues), f"False clearance DRC on {case_dir.name}: {issues}"


@pytest.mark.skipif(not LAB1_PATH.is_file(), reason="Lab1 fixture missing")
def test_real_lab1_findings_and_zero_clearance_fp() -> None:
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(LAB1_PATH))
    codes = {i.code for i in issues}
    assert "COPPER_CLEARANCE_DRC_VIOLATION" not in codes
    assert {"UNPLUGGED_VIA_IN_SMD_PAD", "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK", "DIGITAL_CONNECTOR_MISSING_GND_RETURN"} <= codes
    vip = next(i for i in issues if i.code == "UNPLUGGED_VIA_IN_SMD_PAD")
    assert vip.designators == ["U2"] and vip.metrics["via_count"] == 6
    op = next(i for i in issues if i.code == "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK")
    assert op.severity == "CRITICAL" and "U4" in op.designators and op.metrics["total_direct_cap_nf"] >= 1000.0
    dig = next(i for i in issues if i.code == "DIGITAL_CONNECTOR_MISSING_GND_RETURN")
    assert dig.designators == ["H1"]


@pytest.mark.skipif(not LAB2_PATH.is_file(), reason="LAB2 fixture missing")
def test_real_lab2_findings_and_zero_clearance_fp() -> None:
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(LAB2_PATH))
    codes = {i.code for i in issues}
    assert "COPPER_CLEARANCE_DRC_VIOLATION" not in codes
    assert {"OPAMP_HIGH_DC_GAIN_OFFSET_RISK", "OUTPUT_PORT_HIGH_SERIES_IMPEDANCE", "SPARSE_GND_STITCHING_VIAS", "BOM_FOOTPRINT_INCONSISTENCY"} <= codes
    dcg = next(i for i in issues if i.code == "OPAMP_HIGH_DC_GAIN_OFFSET_RISK")
    assert "U3" in dcg.designators and dcg.metrics["dc_gain"] == pytest.approx(91.91, abs=0.5)
    outz = next(i for i in issues if i.code == "OUTPUT_PORT_HIGH_SERIES_IMPEDANCE")
    assert outz.metrics["connector"] == "U2" and outz.metrics["series_resistor"] == "R11"
    sp = next(i for i in issues if i.code == "SPARSE_GND_STITCHING_VIAS")
    assert sp.metrics["gnd_via_count"] == 2 and sp.metrics["worst_smd_gnd_pad"] == "U3.4" and sp.metrics["worst_smd_gnd_pad_dist_mil"] > 390.0
    bom = next(i for i in issues if i.code == "BOM_FOOTPRINT_INCONSISTENCY")
    assert set(bom.designators) == {"H1", "H2"} and bom.metrics["supplier_part"] == "C54950603"


@pytest.mark.skipif(not LAB3_PATH.is_file(), reason="LAB3 fixture missing")
def test_real_lab3_missing_board_outline() -> None:
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(LAB3_PATH))
    assert any(i.code == "MISSING_BOARD_OUTLINE" and i.severity == "CRITICAL" for i in issues)


@pytest.mark.skipif(not LAB4_PATH.is_file(), reason="LAB4 fixture missing")
def test_real_lab4_floating_vias_mask_bridge_and_asymmetric_rule() -> None:
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(LAB4_PATH))
    by_code = {i.code: i for i in issues}
    assert by_code["FLOATING_UNASSIGNED_VIA"].severity == "CRITICAL" and by_code["FLOATING_UNASSIGNED_VIA"].metrics["floating_via_count"] == 5
    assert by_code["SOLDER_MASK_OPENING_BRIDGE_RISK"].severity == "CRITICAL"
    assert by_code["SOLDER_MASK_OPENING_BRIDGE_RISK"].metrics["min_gap_mil"] == pytest.approx(6.371, abs=0.05)
    assert set(by_code["SOLDER_MASK_OPENING_BRIDGE_RISK"].metrics["exposed_nets"]) >= {"5V", "OUT"}
    assert "OUT" in by_code["ASYMMETRIC_CUSTOM_RULE_BINDING"].metrics["unbound_rf_nets"]


@pytest.mark.skipif(not LAB5_DIR.is_dir(), reason="LAB5 fixture missing")
def test_real_lab5_mask_bridge_asymmetric_rule_and_lo_silkscreen() -> None:
    issues = run_cad_dfm_and_analog_interface_audit(parse_epcb2(find_epcb2_files(LAB5_DIR)[0]))
    masks = [i for i in issues if i.code == "SOLDER_MASK_OPENING_BRIDGE_RISK"]
    assert any(m.severity == "CRITICAL" and m.metrics["min_gap_mil"] < 10.0 and "LO" in m.metrics["exposed_nets"] for m in masks)
    asym = next(i for i in issues if i.code == "ASYMMETRIC_CUSTOM_RULE_BINDING")
    assert set(asym.metrics["unbound_rf_nets"]) == {"IF", "LO", "RF"}
    lo_silk = [i for i in issues if i.code == "PORT_LABEL_SILKSCREEN_MISPLACED" and i.metrics.get("text") == "LO"]
    assert len(lo_silk) == 1 and lo_silk[0].metrics["nearest_connector"] == "U4" and lo_silk[0].metrics["distance_to_connector_mil"] > 250.0


@pytest.mark.skipif(not H610_DIR.is_dir(), reason="H610 motherboard wild benchmark missing")
def test_h610_1060_comp_performance_under_1s() -> None:
    doc = parse_epcb2(find_epcb2_files(H610_DIR)[0])
    assert len(doc.components) >= 1000
    t0 = time.perf_counter()
    issues = run_cad_dfm_and_analog_interface_audit(doc)
    elapsed = time.perf_counter() - t0
    assert elapsed < 1.0, f"H610 audit took {elapsed:.3f}s (must be < 1.0s!)"
    assert not any(i.severity == "CRITICAL" for i in issues), f"Unexpected CRITICAL on H610: {[i for i in issues if i.severity == 'CRITICAL']}"


def test_footprint_canvas_origin_offset_eliminates_false_clearance_short(tmp_path: Path) -> None:
    """EasyEDA FOOTPRINT CANVAS (originX, originY) must be subtracted before component rotation/translation."""
    fp_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_off", "client": "t"}),
        _rec("CANVAS", "CANVAS", 2, {"originX": 16.7323, "originY": 0.0, "unit": "mil"}),
        _rec("PAD", "p1", 3, {"num": "1", "centerX": 0.0, "centerY": 0.0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25.0, "height": 23.0}}),
        _rec("PAD", "p2", 4, {"num": "2", "centerX": 33.4646, "centerY": 0.0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 25.0, "height": 23.0}}),
    ]
    pcb_lines = fp_lines + [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_off", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LINE", "o1", 2, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1000, "endY": 0, "width": 10}),
        _rec("LINE", "o2", 3, {"netName": "", "layerId": 11, "startX": 1000, "startY": 0, "endX": 1000, "endY": 1000, "width": 10}),
        _rec("LINE", "o3", 4, {"netName": "", "layerId": 11, "startX": 1000, "startY": 1000, "endX": 0, "endY": 1000, "width": 10}),
        _rec("LINE", "o4", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 1000, "endX": 0, "endY": 0, "width": 10}),
        _rec("COMPONENT", "c10", 10, {"layerId": 1, "x": 500.0, "y": 500.0, "angle": 90.0, "attrs": {"Designator": "C10", "Footprint": "fp_off"}}),
        _rec("PAD_NET", '["PAD_NET","c10","1","p1"]', 11, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","c10","2","p2"]', 12, {"padNet": "SIG"}),
        # Track landing right on pad 2 after subtracting originX: (500, 500 + 16.7323 = 516.7323)
        _rec("LINE", "l_sig", 13, {"netName": "SIG", "layerId": 1, "startX": 460.0, "startY": 516.7, "endX": 500.0, "endY": 516.7, "width": 8.0}),
    ]
    p = tmp_path / "pcb" / "fp_origin.epcb2"
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    p1 = doc.pads["c10p1"]
    p2 = doc.pads["c10p2"]
    assert p1.center_x == pytest.approx(500.0, abs=0.05)
    assert p1.center_y == pytest.approx(483.2677, abs=0.05)
    assert p2.center_x == pytest.approx(500.0, abs=0.05)
    assert p2.center_y == pytest.approx(516.7323, abs=0.05)
    issues = run_cad_dfm_and_analog_interface_audit(doc)
    assert not any(i.code == "COPPER_CLEARANCE_DRC_VIOLATION" for i in issues)


def test_p2_polish_collinear_series_cap_and_empty_outline_detached_silkscreen(tmp_path: Path) -> None:
    """Verify Carbon High P2-002 (no collinear DC-block cap crosstalk) & P2-003 (detached refdes when outline missing)."""
    from rf_pilot.engine.analyzer import analyze_rf_pcb
    from rf_pilot.engine.preflight import run_preflight_audit

    lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "FOOTPRINT", "uuid": "fp_0603", "client": "t"}),
        _rec("PAD", "p1", 2, {"num": "1", "centerX": -25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("PAD", "p2", 3, {"num": "2", "centerX": 25, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 24, "height": 28}}),
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_p2", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 1, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 2, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POUR", "gnd2", 3, {"netName": "GND", "layerId": 2, "path": [[0, 0, "L", 1200, 0, 1200, 800, 0, 800, 0, 0]]}),
        _rec("COMPONENT", "c1", 10, {"layerId": 1, "x": 500, "y": 400, "angle": 0, "attrs": {"Designator": "C1", "Footprint": "fp_0603", "Value": "100pF"}}),
        _rec("PAD_NET", '["PAD_NET","c1","1","p1"]', 11, {"padNet": "RF_IN"}),
        _rec("PAD_NET", '["PAD_NET","c1","2","p2"]', 12, {"padNet": "RF_STAGE"}),
        # Collinear end-to-end segments separated by 36 mil across series cap C1 (par_len = 0.0 mil!)
        _rec("LINE", "l1", 13, {"netName": "RF_IN", "layerId": 1, "startX": 250, "startY": 400, "endX": 475, "endY": 400, "width": 32}),
        _rec("LINE", "l2", 14, {"netName": "RF_STAGE", "layerId": 1, "startX": 525, "startY": 400, "endX": 750, "endY": 400, "width": 32}),
        # Refdes floating 460 mil away from parent on a board with NO BoardOutline
        _rec("ATTR", "a_c1_des", 15, {"parentId": "c1", "key": "Designator", "value": "C1", "x": 960, "y": 400, "layerId": 3, "fontSize": 45, "origin": "LEFT_BOTTOM", "valueVisible": True}),
    ]
    p = tmp_path / "pcb" / "p2_polish.epcb2"
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(p)
    rep_rf = analyze_rf_pcb(doc, net_name="RF_IN", freq_ghz=2.45)
    assert not any(d.code == "CROSSTALK_3W_VIOLATION" for d in rep_rf.defects)
    pf = run_preflight_audit(doc)
    assert any(f.code == "SILKSCREEN_OUT_OF_BOARD" and "C1" in f.designators and f.metrics.get("no_board_outline") for f in pf.findings)
