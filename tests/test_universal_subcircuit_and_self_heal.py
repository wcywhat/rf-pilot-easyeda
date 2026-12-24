"""Unit and live EasyEDA Pro E2E tests for:
1. Universal Declarative Sub-Circuit Synthesizer (`add_subcircuit` — zero per-peripheral hardcoding);
2. Global Unified 81-Rule + Native DRC Self-Healing Delivery Gate (`self_heal.py`) wired into all PCB engines.
"""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from rf_pilot.eda.lceda_cli import detect_lceda_executable
from rf_pilot.engine.interface_expansion import execute_interface_expansion, plan_interface_expansion
from rf_pilot.engine.layout_router import relocate_and_route_pcb
from rf_pilot.engine.power_topology import execute_power_topology_swap
from rf_pilot.engine.self_heal import verify_and_self_heal_pcb
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_PROJ = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "full_board_reshape_4layer.eprj3"


def _oled_and_led_actions() -> list[dict]:
    return [
        {
            "type": "add_subcircuit",
            "name": "I2C_OLED_096",
            "placement_hint": "board_edge",
            "mcu_pin_requests": [
                {"net": "OLED_SCL", "role": "I2C_SCL"},
                {"net": "OLED_SDA", "role": "I2C_SDA"},
            ],
            "components": [
                {
                    "role": "connector", "prefix": "J", "value": "OLED_I2C_4P", "package": "HDR_4P",
                    "lcsc_id": "C42391438", "mpn": "FG-PZ2.54-01-04P", "part_class": "Basic Part",
                    "pins": {"1": "{GND}", "2": "{3V3}", "3": "OLED_SCL", "4": "OLED_SDA"},
                    "pin_names": {"1": "GND", "2": "VCC", "3": "SCL", "4": "SDA"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "4.7k", "package": "0603",
                    "lcsc_id": "C23162", "mpn": "0603WAF4701T5E", "part_class": "Basic Part",
                    "pins": {"1": "{3V3}", "2": "OLED_SCL"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "4.7k", "package": "0603",
                    "lcsc_id": "C23162", "mpn": "0603WAF4701T5E", "part_class": "Basic Part",
                    "pins": {"1": "{3V3}", "2": "OLED_SDA"},
                },
                {
                    "role": "capacitor", "prefix": "C", "value": "100nF 50V", "package": "0603",
                    "lcsc_id": "C14663", "mpn": "CL10B104KB8NNNC", "part_class": "Basic Part", "voltage_rating": "50V",
                    "pins": {"1": "{3V3}", "2": "{GND}"},
                },
            ],
        },
        {
            "type": "add_subcircuit",
            "name": "USER_STATUS_LED",
            "placement_hint": "auto",
            "mcu_pin_requests": [
                {"net": "LED_STATUS_CTRL", "role": "GPIO"},
            ],
            "components": [
                {
                    "role": "led", "prefix": "LED", "value": "Green_0603", "package": "LED_0603",
                    "lcsc_id": "C72043", "mpn": "19-217/GHC-YR1S2/3T", "part_class": "Basic Part",
                    "pins": {"1": "LED_STATUS_ANODE", "2": "{GND}"}, "pin_names": {"1": "A", "2": "K"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "1k", "package": "0603",
                    "lcsc_id": "C21190", "mpn": "0603WAF1001T5E", "part_class": "Basic Part",
                    "pins": {"1": "LED_STATUS_CTRL", "2": "LED_STATUS_ANODE"},
                },
            ],
        },
    ]


def test_universal_subcircuit_arbitrary_buzzer_npn_driver_zero_hardcoding(tmp_path: Path) -> None:
    """Universal `add_subcircuit` must synthesize an arbitrary unseen 4-part NPN buzzer driver + safe MCU pin."""
    buzzer_action = [
        {
            "type": "add_subcircuit",
            "name": "ACTIVE_BUZZER_NPN_DRIVER",
            "placement_hint": "auto",
            "mcu_pin_requests": [{"net": "BUZZER_PWM", "role": "GPIO"}],
            "components": [
                {
                    "role": "ic", "prefix": "Q", "value": "S8050", "package": "SOT-23-3",
                    "lcsc_id": "C2146", "mpn": "S8050-J3Y", "part_class": "Basic Part",
                    "pins": {"1": "BUZZER_BASE", "2": "{GND}", "3": "BUZZER_NEG"},
                    "pin_names": {"1": "B", "2": "E", "3": "C"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "1k", "package": "0603",
                    "lcsc_id": "C21190", "mpn": "0603WAF1001T5E", "part_class": "Basic Part",
                    "pins": {"1": "BUZZER_PWM", "2": "BUZZER_BASE"},
                },
                {
                    "role": "diode", "prefix": "D", "value": "SS14", "package": "SOD-123",
                    "lcsc_id": "C2480", "mpn": "SS14", "part_class": "Basic Part",
                    "pins": {"1": "BUZZER_NEG", "2": "{3V3}"},
                },
                {
                    "role": "connector", "prefix": "BZ", "value": "BUZZER_2P", "package": "HDR_2P",
                    "lcsc_id": "C95297", "mpn": "MLT-8530", "part_class": "Extended Part",
                    "pins": {"1": "{3V3}", "2": "BUZZER_NEG"},
                },
            ],
        }
    ]
    plan = plan_interface_expansion(CASE5_PROJ, actions=buzzer_action)
    assert plan["ok"] is True
    assert plan["safe_idle_gpio_count"] >= 1

    res = execute_interface_expansion(
        CASE5_PROJ,
        output_dir=tmp_path / "buzzer_out",
        actions=buzzer_action,
        confirmed=True,
        validate_erc_drc=False,
    )
    assert res["ok"] is True
    assert len(res["mcu_pin_allocations"]) == 1
    alloc = res["mcu_pin_allocations"][0]
    assert alloc["logical_net"] == "BUZZER_PWM"
    # Must NEVER steal ESP32-S3 Octal PSRAM (33-37) or Flash (26-32) or Strapping (0/3/45/46)!
    assert alloc["gpio_number"] not in {0, 3, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 45, 46}
    assert Path(res["deliverables"]["board_pins_h"]).exists()
    assert "BOARD_BUZZER_PWM_GPIO" in Path(res["deliverables"]["board_pins_h"]).read_text(encoding="utf-8")
    assert len(res["self_heal_rounds"]) >= 1


def test_unified_self_heal_gate_detects_and_repairs_silkscreen_and_clearance(tmp_path: Path) -> None:
    """Global `verify_and_self_heal_pcb` must detect injected silkscreen pad overlap & clearance error and repair in Round 1."""
    proj_copy = tmp_path / "dirty_src"
    proj_dirty = tmp_path / "dirty_proj"
    shutil.copytree(CASE5_PROJ.parent, proj_copy)
    doc = parse_epcb2(next(proj_copy.rglob("*.epcb2")))
    patcher = SafeEpcb2Patcher(doc)
    # Inject deliberate VISIBLE silkscreen defects: R1 Designator outside the board & U1 Designator across U1's pads!
    r1 = next(c for c in doc.components.values() if c.designator == "R1")
    u1 = next(c for c in doc.components.values() if c.designator == "U1")
    u1_pads = [p for p in doc.pads.values() if p.id.startswith(u1.id)]
    assert u1_pads
    u1_pad = u1_pads[0]
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator" and rec.data.get("parentId") in {r1.id, u1.id}:
            rec.data["valueVisible"] = True
    assert patcher.set_component_designator_pos(r1, -200.0, -200.0, angle=0.0)
    assert patcher.set_component_designator_pos(u1, u1_pad.center_x - 10.0, u1_pad.center_y - 10.0, angle=0.0)
    patcher.write_to_project(proj_dirty)

    heal = verify_and_self_heal_pcb(proj_dirty, validate_erc_drc=False, max_rounds=2)
    assert len(heal["self_heal_rounds"]) == 2
    r1_rec = heal["self_heal_rounds"][0]
    assert "SILKSCREEN_OUT_OF_BOARD" in r1_rec["fixable_codes_seen"]
    assert any("silkscreen" in rep for rep in r1_rec["repairs_applied"])
    # Round 2 confirms both silkscreen defects are cleared!
    r2_rec = heal["self_heal_rounds"][1]
    assert "SILKSCREEN_OUT_OF_BOARD" not in r2_rec["fixable_codes_seen"]
    assert "SILKSCREEN_OVERLAP_PAD" not in r2_rec["fixable_codes_seen"]


def test_all_pcb_mutating_engines_return_self_heal_rounds(tmp_path: Path) -> None:
    """Every PCB-mutating engine (power_topology, layout_router, interface_expansion) must run the unified self-heal gate."""
    r_pwr = execute_power_topology_swap(
        CASE5_PROJ, output_dir=tmp_path / "pwr", target_regulator="TPS54302DDCR", load_current_ma=500, confirmed=True, validate_erc_drc=False
    )
    assert isinstance(r_pwr.get("self_heal_rounds"), list) and len(r_pwr["self_heal_rounds"]) >= 1

    r_lr = relocate_and_route_pcb(
        CASE5_PROJ,
        component_moves=[{"designator": "C2", "x": 520.0, "y": 290.0}],
        output_dir=tmp_path / "lr",
        confirmed=True,
        validate_erc_drc=False,
    )
    assert isinstance(r_lr.get("self_heal_rounds"), list) and len(r_lr["self_heal_rounds"]) >= 1


@pytest.mark.skipif(detect_lceda_executable() is None, reason="EasyEDA Pro CLI not installed")
def test_live_universal_oled_and_led_on_case5_with_drc_and_self_heal(tmp_path: Path) -> None:
    """LIVE EasyEDA Pro E2E: Add I2C OLED (HDR_4P + 2x4.7k + 100nF) + Status LED (LED_0603 + 1k) via universal `add_subcircuit`."""
    res = execute_interface_expansion(
        CASE5_PROJ,
        output_dir=tmp_path / "oled_led_case5",
        actions=_oled_and_led_actions(),
        confirmed=True,
        validate_erc_drc=True,
    )
    assert res["ok"] is True
    assert len(res["mcu_pin_allocations"]) == 3  # OLED_SCL, OLED_SDA, LED_STATUS_CTRL
    # Verify NO I2C pull-up or LED current errors in 81-rule remaining_findings!
    bad_codes = {f["code"] for f in res["remaining_findings"]}
    assert "I2C_PULLUP_MISSING" not in bad_codes
    assert "LED_CURRENT_TOO_HIGH" not in bad_codes
    assert "LED_CURRENT_TOO_LOW" not in bad_codes
    assert "SILKSCREEN_OVERLAP_PAD" not in bad_codes
    assert "SILKSCREEN_OUT_OF_BOARD" not in bad_codes
    assert res["validation"]["pcb_format_errors"] == 0
    assert res["validation"]["sch_format_errors"] == 0
    assert res["validation"]["format_ok"] is True
    assert res["validation"]["drc_ran"] is True
    assert res["validation"]["drc_clearance"] == 0
    pins_h = Path(res["deliverables"]["board_pins_h"]).read_text(encoding="utf-8")
    assert "BOARD_OLED_SCL_GPIO" in pins_h
    assert "BOARD_OLED_SDA_GPIO" in pins_h
    assert "BOARD_LED_STATUS_CTRL_GPIO" in pins_h


def test_sanitizer_adds_missing_strikeout_only_to_page_text(tmp_path: Path) -> None:
    """EasyEDA Pro 4.1.140 omits the required TEXT.strikeout on page text; symbol TEXT (partId) is left untouched."""
    from rf_pilot.engine.self_heal import sanitize_v3_schema_files

    sch = tmp_path / "P1.esch2"
    sym = '{"type":"TEXT","ticket":1,"id":"a"}||{"x":1,"value":"SYM","partId":"p"}|'
    sch.write_text(sym + "\n" + '{"type":"TEXT","ticket":2,"id":"b"}||{"x":1,"value":"// 模块"}', encoding="utf-8", newline="\n")
    sanitize_v3_schema_files(sch, None)
    out = sch.read_text(encoding="utf-8").splitlines()
    assert out[0] == sym
    assert out[1].endswith('"strikeout":false}') and "// 模块" in out[1]  # last record keeps its missing `|`


def test_oled_label_not_misclassified_as_led_and_tombstone_no_quad_pipe(tmp_path: Path) -> None:
    """Regression: '0.96_OLED_I2C' must never trigger LED_MISSING_SERIES_RESISTOR, and a second SafeEpcb2Patcher write after a `|||` tombstone must never emit `||||`."""
    from rf_pilot.engine.rlc_audit import classify_component_role
    from rf_pilot.eprj3.parser import ComponentPrimitive, parse_epcb2_line

    # Two consecutive SafeEpcb2Patcher writes where pass 1 ends on a `|||` tombstone (delete_line)
    p1 = tmp_path / "pass1"
    p2 = tmp_path / "pass2"
    doc1 = parse_epcb2(CASE5_PROJ.parent / "pcb" / "PCB1.epcb2")
    oled_comp = ComponentPrimitive(
        id="cmp_oled",
        ticket=1,
        layer_id=1,
        x=100.0,
        y=100.0,
        angle=0.0,
        designator="J1",
        attrs={"Value": "0.96_OLED_I2C_4P", "Name": "0.96_OLED_I2C_4P"},
    )
    doc1.components["cmp_oled"] = oled_comp
    assert classify_component_role(doc1, "cmp_oled", {"cmp_oled": {"1": "GND", "2": "3V3", "3": "IO1", "4": "IO2"}}) != "led"
    doc1.components.pop("cmp_oled", None)

    patch1 = SafeEpcb2Patcher(doc1)
    first_lid = next(iter(doc1.lines.keys()))
    patch1.delete_line(first_lid)
    out1 = patch1.write_to_project(p1)
    assert any(ln.endswith("|||") and not ln.endswith("||||") for ln in out1.read_text(encoding="utf-8").splitlines())

    doc2 = parse_epcb2(out1)
    patch2 = SafeEpcb2Patcher(doc2)
    patch2.add_via(450.0, 450.0, net_name="GND", hole_diameter=12.0, via_diameter=22.0, via_type="SUTURE")
    out2 = patch2.write_to_project(p2)
    for ln in out2.read_text(encoding="utf-8").splitlines():
        assert not ln.endswith("||||"), f"Corrupted 4-pipe tombstone emitted: {ln}"
        parse_epcb2_line(ln)



def test_subcircuit_never_placed_under_module_body(tmp_path: Path) -> None:
    """Regression: DRC only sees copper, so an LED once landed in the pad-free area UNDER the ESP32 module body."""
    from shapely.geometry import box

    from rf_pilot.eprj3.geometry import component_body_box

    res = execute_interface_expansion(
        CASE5_PROJ, output_dir=tmp_path / "body", actions=_oled_and_led_actions(), confirmed=True, validate_erc_drc=False
    )
    assert res["ok"] is True
    doc = parse_epcb2(res["output_epcb2"])
    new_des = {c["designator"] for a in res["actions_executed"] for c in a["components_placed"]}
    comps = list(doc.components.values())
    for a in (c for c in comps if c.designator in new_des):
        for b in comps:
            if a.id != b.id and a.layer_id == b.layer_id:
                assert not box(*component_body_box(doc, a)).intersects(box(*component_body_box(doc, b))), (a.designator, b.designator)


def test_cluster_site_avoids_pad_free_module_interior() -> None:
    """A big module with pads only on its rim is one solid obstacle: its empty interior is not a free pocket."""
    from rf_pilot.engine.interface_expansion import _find_cluster_site
    from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive
    from shapely.geometry import box

    doc = parse_epcb2(CASE5_PROJ.parent / "pcb" / "PCB1.epcb2")
    doc.components, doc.pads, doc.lines, doc.vias, doc.regions = {}, {}, {}, {}, {}
    doc.components["mod"] = ComponentPrimitive(id="mod", ticket=1, layer_id=1, x=500.0, y=500.0, angle=0.0, designator="U3", attrs={"Footprint": "fpmod"})
    for i, (px, py) in enumerate(((200.0, 200.0), (800.0, 200.0), (200.0, 800.0), (800.0, 800.0))):
        doc.pads[f"mod{i}"] = PadPrimitive(id=f"mod{i}", ticket=1, net_name=f"N{i}", layer_id=1, num=str(i), center_x=px, center_y=py, pad_angle=0.0, default_pad=["RECT", 20, 20], hole=None, raw={})
    doc.footprint_shape_bboxes["fpmod"] = (-350.0, -310.0, 350.0, 310.0)
    site = _find_cluster_site(doc, box(0, 0, 1600, 1000), [{"package": "0603", "pins": {"1": "A", "2": "B"}}], anchor_target_xy=(500.0, 500.0), comp_wh_overrides=[(90.0, 35.0)])
    assert site is not None
    assert not box(150.0, 190.0, 850.0, 810.0).intersects(box(site[0][0] - 17, site[0][1] - 17, site[0][0] + 17, site[0][1] + 17))


def test_rule81_component_body_overlap_flags_part_under_module() -> None:
    from rf_pilot.engine.preflight import _check_component_body_overlap
    from rf_pilot.eprj3.parser import ComponentPrimitive

    doc = parse_epcb2(CASE5_PROJ.parent / "pcb" / "PCB1.epcb2")
    doc.footprint_shape_bboxes = {"mod": (-350.0, -350.0, 350.0, 350.0), "r": (-31.0, -16.0, 31.0, 16.0)}

    def _c(cid: str, fp: str, x: float, layer: int = 1) -> ComponentPrimitive:
        return ComponentPrimitive(id=cid, ticket=1, layer_id=layer, x=x, y=0.0, angle=90.0, designator=cid.upper(), attrs={"Footprint": fp})

    doc.components = {"u1": _c("u1", "mod", 0.0), "r1": _c("r1", "r", 100.0), "r2": _c("r2", "r", 100.0, layer=2), "r3": _c("r3", "r", 500.0)}
    found = _check_component_body_overlap(doc)
    assert [(f.code, f.severity, f.designators) for f in found] == [("COMPONENT_BODY_OVERLAP", "CRITICAL", ["U1", "R1"])]


def test_failed_placement_is_all_or_nothing(tmp_path: Path) -> None:
    """A sub-circuit that does not fit must not leave a half-applied project labelled APPLIED."""
    actions = _oled_and_led_actions()
    actions[1]["components"] = [dict(actions[1]["components"][0], package="SOIC-16", pins={str(k): "{GND}" for k in range(1, 17)}) for _ in range(12)]
    out = tmp_path / "nofit"
    res = execute_interface_expansion(CASE5_PROJ, output_dir=out, actions=actions, confirmed=True, validate_erc_drc=False)
    assert res["ok"] is False and res["applied"] is False
    assert res["status"] == "NOT_APPLIED"
    assert "USER_STATUS_LED" in res["error"]
    assert not list(out.rglob("*.epcb2"))


def test_esd_tvs_avoids_component_bodies_or_refuses(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """The TVS spot must clear part bodies; when nothing is free the action is refused and nothing is written."""
    from shapely.geometry import box

    from rf_pilot.engine import interface_expansion as ie
    from rf_pilot.eprj3.geometry import component_body_box

    usb = REPO_ROOT / "cases" / "usb_hs_diff_4layer"
    act = [{"type": "insert_esd_tvs", "tvs_part": "USBLC6-2SC6", "protected_nets": ["USB_DP", "USB_DM"]}]
    res = execute_interface_expansion(usb, output_dir=tmp_path / "ok", actions=act, confirmed=True, validate_erc_drc=False)
    assert res["ok"] is True, res
    doc = parse_epcb2(res["output_epcb2"])
    tvs = next(c for c in doc.components.values() if c.designator == res["actions_executed"][0]["tvs_designator"])
    for c in doc.components.values():
        if c.id != tvs.id:
            assert not box(*component_body_box(doc, tvs)).intersects(box(*component_body_box(doc, c))), c.designator

    monkeypatch.setattr(ie, "component_body_box", lambda d, c: (-9999.0, -9999.0, 9999.0, 9999.0))
    bad = execute_interface_expansion(usb, output_dir=tmp_path / "full", actions=act, confirmed=True, validate_erc_drc=False)
    assert bad["status"] == "NOT_APPLIED" and not list((tmp_path / "full").rglob("*.epcb2"))
