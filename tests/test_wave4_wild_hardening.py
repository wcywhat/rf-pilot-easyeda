"""Minimal offline regression tests distilled from real wild-board adversarial stress testing.

Locks down real bugs caught across 15 local wild boards + 5 freshly fetched GitHub/OSHWHub wild boards:
1. `gh_esp32s31`: Active USB-C PD controller (`FUSB303BTMX` on `OTG_CC1`/`OTG_CC2`) must NEVER trigger
   false `CRITICAL` `usb_typec_cc_pulldown` on either the Type-C receptacle or the PD controller IC itself,
   while genuinely shorted CC1==CC2 receptacles (like `watch_board` `USB2`) MUST still fire `CRITICAL`.
2. `gh_h610_motherboard`: Board outline polygon caching (`_rfp_outline_geom_cache`) invalidates cleanly
   when `board_outline` changes and keeps repeated calls O(1), AND bulk `decap_solid_pour_tombstoning`
   checks exact geometric pad-in-FILL containment and aggregates when > 3 passives are affected.
3. `gh_loop0_wearable` (concave non-rectangular 8-layer wearable outline): concave `POLY` outline preserves
   exact non-convex geometry (`convexity_ratio < 0.90`), exact inset, and perimeter fence via sampling.
"""

from __future__ import annotations

from pathlib import Path

from rf_pilot.engine.outline_geom import (
    build_board_outline_polygon,
    describe_outline_geometry,
    safe_inset_board_polygon,
    sample_perimeter_fence_via_points,
)
from rf_pilot.engine.pitfall_memory import audit_board_pitfalls
from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    FillPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    RawRecord,
)


def _empty_doc() -> PcbDocument:
    return PcbDocument(
        source_path=Path("wild_reg.epcb2"),
        doc_uuid="wild_reg_doc",
        client="test",
        max_ticket=100,
        pcb_block_end_line=1,
    )


def test_wild_esp32s31_fusb303_pd_controller_exempts_typec_cc_pulldown() -> None:
    """Real wild-board regression (`gh_esp32s31`): `FUSB303BTMX` managing `OTG_CC1/CC2` must emit 0 CRITICAL."""
    doc = _empty_doc()
    doc.components["c_usb"] = ComponentPrimitive(
        id="c_usb", ticket=1, layer_id=1, x=100.0, y=100.0, angle=0.0, designator="USB2",
        attrs={"DeviceName": "TYPE-C 16PIN 2MD(073)", "Supplier Footprint": "SMD"},
    )
    doc.components["c_pd"] = ComponentPrimitive(
        id="c_pd", ticket=2, layer_id=1, x=300.0, y=100.0, angle=0.0, designator="U17",
        attrs={"DeviceName": "FUSB303BTMX", "Manufacturer Part": "FUSB303BTMX", "Supplier Footprint": "X2-QFN-12"},
    )
    doc.component_pin_nets["c_usb"] = {"A5": "OTG_CC1", "B5": "OTG_CC2", "A1B12": "GND"}
    doc.component_pin_meta["c_usb"] = {
        "A5": {"name": "CC1", "net": "OTG_CC1"},
        "B5": {"name": "CC2", "net": "OTG_CC2"},
        "A1B12": {"name": "GND", "net": "GND"},
    }
    doc.component_pin_nets["c_pd"] = {"1": "OTG_CC1", "2": "OTG_CC2", "10": "GND", "12": "VCC_3V3"}
    doc.component_pin_meta["c_pd"] = {
        "1": {"name": "CC1", "net": "OTG_CC1"},
        "2": {"name": "CC2", "net": "OTG_CC2"},
        "10": {"name": "GND", "net": "GND"},
        "12": {"name": "VDD", "net": "VCC_3V3"},
    }
    findings = audit_board_pitfalls(doc, include_pinout_audit=False)
    cc_hits = [f for f in findings if (f.metrics or {}).get("pitfall_id") == "usb_typec_cc_shared_or_missing_5k1"]
    assert cc_hits == [], f"Unexpected false positive on FUSB303BTMX USB-PD controller: {cc_hits}"


def test_wild_watch_board_shorted_cc1_cc2_still_fires_critical() -> None:
    """Real wild-board regression (`local_watch_board`): CC1 & CC2 shorted to same net MUST still fire CRITICAL."""
    doc = _empty_doc()
    doc.components["c_usb"] = ComponentPrimitive(
        id="c_usb", ticket=1, layer_id=1, x=100.0, y=100.0, angle=0.0, designator="USB2",
        attrs={"DeviceName": "TYPE-C 16PIN 2MD(073)"},
    )
    doc.component_pin_nets["c_usb"] = {"A5": "$1N167", "B5": "$1N167", "A1B12": "GND"}
    doc.component_pin_meta["c_usb"] = {
        "A5": {"name": "CC1", "net": "$1N167"},
        "B5": {"name": "CC2", "net": "$1N167"},
    }
    findings = audit_board_pitfalls(doc, include_pinout_audit=False)
    cc_hits = [f for f in findings if (f.metrics or {}).get("pitfall_id") == "usb_typec_cc_shared_or_missing_5k1"]
    assert len(cc_hits) == 1 and cc_hits[0].severity == "CRITICAL"


def test_wild_h610_tombstoning_exact_fill_geometry_and_aggregation() -> None:
    """Real wild-board regression (`gh_h610_motherboard`): only pads INSIDE solid FILL fire, and >3 aggregate."""
    doc = _empty_doc()
    # Solid GND FILL only covers x in [0, 300], y in [0, 300]
    doc.fills["f_gnd"] = FillPrimitive(
        id="f_gnd", ticket=1, layer_id=1, net_name="GND", fill_style=0,
        path=[[0.0, 0.0, "L", 300.0, 0.0, 300.0, 300.0, 0.0, 300.0, 0.0, 0.0]],
    )
    # 5 capacitors with GND pad INSIDE the solid fill + 1 capacitor FAR OUTSIDE (x=1000)
    for idx in range(5):
        cid = f"c_in_{idx}"
        y = 40.0 + idx * 45.0
        doc.components[cid] = ComponentPrimitive(
            id=cid, ticket=10 + idx, layer_id=1, x=150.0, y=y, angle=0.0, designator=f"C{idx + 1}",
            attrs={"Value": "100nF", "Supplier Footprint": "0402"},
        )
        doc.pads[f"{cid}p1"] = PadPrimitive(
            id=f"{cid}p1", ticket=10, net_name="GND", layer_id=1, num="1",
            center_x=130.0, center_y=y, pad_angle=0.0, default_pad={"padType": "RECT", "width": 20, "height": 20},
        )
        doc.pads[f"{cid}p2"] = PadPrimitive(
            id=f"{cid}p2", ticket=10, net_name="3V3", layer_id=1, num="2",
            center_x=170.0, center_y=y, pad_angle=0.0, default_pad={"padType": "RECT", "width": 20, "height": 20},
        )
        doc.component_pin_nets[cid] = {"1": "GND", "2": "3V3"}

    # Capacitor outside fill must NOT be counted
    doc.components["c_out"] = ComponentPrimitive(
        id="c_out", ticket=30, layer_id=1, x=1000.0, y=1000.0, angle=0.0, designator="C99",
        attrs={"Value": "100nF", "Supplier Footprint": "0402"},
    )
    doc.pads["c_outp1"] = PadPrimitive(
        id="c_outp1", ticket=30, net_name="GND", layer_id=1, num="1",
        center_x=980.0, center_y=1000.0, pad_angle=0.0, default_pad={"padType": "RECT", "width": 20, "height": 20},
    )
    doc.pads["c_outp2"] = PadPrimitive(
        id="c_outp2", ticket=30, net_name="3V3", layer_id=1, num="2",
        center_x=1020.0, center_y=1000.0, pad_angle=0.0, default_pad={"padType": "RECT", "width": 20, "height": 20},
    )
    doc.component_pin_nets["c_out"] = {"1": "GND", "2": "3V3"}

    findings = audit_board_pitfalls(doc, include_pinout_audit=False)
    tomb = [f for f in findings if (f.metrics or {}).get("pitfall_id") == "decap_solid_pour_tombstoning"]
    assert len(tomb) == 1  # Aggregated into 1 clean finding
    assert tomb[0].metrics["affected_count"] == 5
    assert "C99" not in tomb[0].metrics["affected_designators"]


def test_wild_outline_cache_invalidation_and_concave_wearable_geometry() -> None:
    """Real wild-board regression (`gh_loop0_wearable` + `H610` cache): concave POLY + cache invalidation."""
    doc = _empty_doc()
    # Concave U-notch wearable outline
    u_path = [
        [0.0, 0.0, "L", 1000.0, 0.0, 1000.0, 800.0, 700.0, 800.0, 700.0, 350.0, 300.0, 350.0, 300.0, 800.0, 0.0, 800.0, 0.0, 0.0]
    ]
    doc.compacted_records[("POLY", "u_outline")] = RawRecord(
        doc_type="PCB", doc_uuid="wild_reg_doc", client="test", rec_type="POLY", rec_id="u_outline", ticket=1,
        data={"layerId": 11, "polyType": "BOARD_OUTLINE", "path": u_path, "width": 6.0},
        line_index=1,
    )
    p1 = build_board_outline_polygon(doc)
    p2 = build_board_outline_polygon(doc)
    assert p1 is p2  # Cache hit!
    desc = describe_outline_geometry(p1)
    assert desc["shape_class"] == "concave_polygon"
    assert desc["convexity_ratio"] < 0.85
    ins = safe_inset_board_polygon(p1, 20.0)
    assert not ins.is_empty and ins.area < p1.area
    fence = sample_perimeter_fence_via_points(p1, inset_mil=25.0, pitch_mil=120.0)
    assert len(fence) >= 20

    # Mutating board_outline must invalidate the cache cleanly
    doc.board_outline.append(
        LinePrimitive(id="new_rect_0", ticket=99, net_name="", layer_id=11, start_x=0.0, start_y=0.0, end_x=500.0, end_y=0.0, width=6.0, raw={"layerId": 11, "polyType": "BOARD_OUTLINE", "path": ["R", 0.0, 500.0, 500.0, 500.0, 0.0, 0.0]})
    )
    p3 = build_board_outline_polygon(doc)
    assert p3 is not p1
    assert describe_outline_geometry(p3)["shape_class"] == "rectangle"

    # P1-3: In-place mutation of an existing Layer-11 POLY record MUST also invalidate the cache!
    doc_ip = _empty_doc()
    doc_ip.compacted_records[("POLY", "p_ip")] = RawRecord(
        doc_type="PCB", doc_uuid="wild_reg_doc", client="test", rec_type="POLY", rec_id="p_ip", ticket=1,
        data={"layerId": 11, "polyType": "BOARD_OUTLINE", "path": ["R", 0.0, 1000.0, 1000.0, 1000.0, 0.0, 0.0], "width": 6.0},
        line_index=1,
    )
    pa = build_board_outline_polygon(doc_ip)
    assert pa is not None and abs(pa.area - 1_000_000.0) < 10.0
    doc_ip.compacted_records[("POLY", "p_ip")].data["path"] = ["R", 0.0, 2000.0, 2000.0, 2000.0, 0.0, 0.0]
    doc_ip.compacted_records[("POLY", "p_ip")].ticket = 2
    pb = build_board_outline_polygon(doc_ip)
    assert pb is not None and abs(pb.area - 4_000_000.0) < 10.0


def test_redteam_p0_and_p1_regressions(tmp_path: Path) -> None:
    """Locks down EVERY Chief Red-Team Round-1 P0/P1/P2 finding so none can ever regress."""
    import pytest
    from rf_pilot.engine.analog_dfm_audit import check_resistor_power_derating
    from rf_pilot.engine.circuit_sim import _extract_opamp_units, simulate_circuit_bode
    from rf_pilot.engine.dfm_thermal_fixer import (
        apply_smd_thermal_relief,
        apply_thermal_via_arrays,
        apply_unused_opamp_voltage_follower,
    )
    from rf_pilot.engine.lab_diagnostics import parse_scope_csv
    from rf_pilot.engine.pitfall_memory import (
        PitfallFinding,
        apply_profile_to_findings,
        audit_package_pinout_mismatches,
        dump_yaml_document,
        parse_yaml_document,
        resolve_engineer_profile,
    )
    from rf_pilot.engine.preflight import PreflightFinding
    from rf_pilot.engine.wave2_reshape_bridge import build_wave2_reshape_items
    from rf_pilot.eprj3.parser import LayerInfo, PourPrimitive, SafeEpcb2Patcher

    # P0-1: Verified LM317L SOIC-8 & CH340E/X/K pinouts -> 0 false positives on datasheet-correct wiring
    doc_pin = _empty_doc()
    doc_pin.components["c_lm"] = ComponentPrimitive("c_lm", 1, 1, 100.0, 100.0, 0.0, "U1", {"Value": "LM317LD", "FootprintName": "SOIC-8"})
    doc_pin.component_pin_nets["c_lm"] = {"1": "+12V", "2": "+5V", "3": "+5V", "4": "ADJ_N", "6": "+5V", "7": "+5V"}
    doc_pin.component_pin_meta["c_lm"] = {"1": {"name": "VIN"}, "2": {"name": "VOUT"}, "3": {"name": "VOUT"}, "4": {"name": "ADJ"}}
    doc_pin.components["c_chx"] = ComponentPrimitive("c_chx", 2, 1, 200.0, 100.0, 0.0, "U2", {"Value": "CH340X", "FootprintName": "MSOP-10"})
    doc_pin.component_pin_nets["c_chx"] = {"3": "GND", "5": "CTS_N", "7": "3V3", "10": "3V3"}
    doc_pin.component_pin_meta["c_chx"] = {"3": {"name": "GND"}, "5": {"name": "CTS#"}, "7": {"name": "VCC"}, "10": {"name": "V3"}}
    # Official WCH C968586 CH340K ESSOP-10 also uses 3=GND, 7=VCC, 8=TXD, 9=RXD, 10=V3 (verified on real wild board)
    doc_pin.components["c_chk"] = ComponentPrimitive("c_chk", 3, 1, 300.0, 100.0, 0.0, "U3", {"Value": "CH340K", "FootprintName": "ESSOP-10-150mil-1mm"})
    doc_pin.component_pin_nets["c_chk"] = {"3": "GND", "7": "3.3v", "8": "TXD_N", "9": "RXD_N", "10": "3.3v"}
    doc_pin.component_pin_meta["c_chk"] = {"3": {"name": "GND"}, "7": {"name": "VCC"}, "8": {"name": "TXD"}, "9": {"name": "RXD"}, "10": {"name": "V3"}}
    assert audit_package_pinout_mismatches(doc_pin) == []

    # P0-2: Thermal via arrays MUST inherit IC's own ground domain (PGND), NEVER shorting PGND to GND!
    doc_pgnd = _empty_doc()
    doc_pgnd.layers = {1: LayerInfo(1, "TOP", "Top", True, 0), 2: LayerInfo(2, "BOTTOM", "Bottom", True, 1)}
    doc_pgnd.compacted_records[("POLY", "o1")] = RawRecord("PCB", "wild_reg_doc", "test", "POLY", "o1", 1, {"layerId": 11, "polyType": "BOARD_OUTLINE", "path": ["R", 0.0, 1000.0, 1000.0, 1000.0, 0.0, 0.0], "width": 6.0}, 1)
    doc_pgnd.components["u_reg"] = ComponentPrimitive("u_reg", 10, 1, 400.0, 400.0, 0.0, "U1", {"DeviceName": "AMS1117-3.3", "FootprintName": "SOT-223"})
    doc_pgnd.pads["u_reg_p1"] = PadPrimitive("u_reg_p1", 11, "PGND", 1, "1", 350.0, 400.0, 0.0, {"padType": "RECT", "width": 70, "height": 70})
    doc_pgnd.pads["u_reg_p2"] = PadPrimitive("u_reg_p2", 12, "3V3", 1, "2", 400.0, 400.0, 0.0, {"padType": "RECT", "width": 40, "height": 40})
    doc_pgnd.pads["u_reg_p3"] = PadPrimitive("u_reg_p3", 13, "12V", 1, "3", 450.0, 400.0, 0.0, {"padType": "RECT", "width": 40, "height": 40})
    doc_pgnd.component_pin_nets["u_reg"] = {"1": "PGND", "2": "3V3", "3": "12V"}
    doc_pgnd.pours["pr_pgnd"] = PourPrimitive("pr_pgnd", 15, "PGND", 2, "PGND_BOT", 1, [[100.0, 100.0, "L", 700.0, 100.0, 700.0, 700.0, 100.0, 700.0, 100.0, 100.0]], [])
    patcher_pg = SafeEpcb2Patcher(doc_pgnd)
    tv_pg = apply_thermal_via_arrays(doc_pgnd, patcher_pg, target_designators=["U1"], max_vias_per_ic=6, dry_run=False)
    assert tv_pg["total_vias_added"] >= 1
    assert all(v["net_name"] == "PGND" for v in tv_pg["targets"][0]["placed_vias"])
    assert all(v.net_name == "PGND" for v in doc_pgnd.vias.values())

    # P0-3: Low-ohm shunt between VBUS and VCC (default/unverified rail voltages) -> 0 false CRITICAL!
    doc_shunt = _empty_doc()
    doc_shunt.components["r_sh"] = ComponentPrimitive("r_sh", 1, 1, 100.0, 100.0, 0.0, "R1", {"DeviceName": "RES_0805", "Value": "0.1R", "FootprintName": "0805"})
    doc_shunt.component_pin_nets["r_sh"] = {"1": "VBUS", "2": "VCC"}
    assert check_resistor_power_derating(doc_shunt) == []

    # P0-4: Op-amp supply pins VP/VN must NEVER overwrite IN+/IN-!
    doc_op = _empty_doc()
    doc_op.components["u_op"] = ComponentPrimitive("u_op", 1, 1, 100.0, 100.0, 0.0, "U4", {"DeviceName": "LM321", "Value": "LM321"})
    doc_op.component_pin_nets["u_op"] = {"1": "SIG_IN", "2": "GND", "3": "FB_NODE", "4": "SIG_OUT", "5": "+5V"}
    doc_op.component_pin_meta["u_op"] = {"1": {"name": "IN+"}, "2": {"name": "VN"}, "3": {"name": "IN-"}, "4": {"name": "OUT"}, "5": {"name": "VP"}}
    units = _extract_opamp_units(doc_op, "u_op", doc_op.component_pin_nets)
    assert len(units) == 1 and units[0]["n_pos"] == "SIG_IN" and units[0]["n_neg"] == "FB_NODE" and units[0]["n_out"] == "SIG_OUT"

    # P0-5: fast_scan keeps Wave-4 categories analog_circuit, rf_cascade, dfm_manufacturability
    f_ana = PitfallFinding("UNUSED_OPAMP_PINS_FLOATING", "WARNING", "CONFIRMED", "analog_circuit", "x", ["U1"])
    f_rf = PitfallFinding("RF_CASCADE_BUDGET_VIOLATION", "WARNING", "CONFIRMED", "rf_cascade", "x", ["U2"])
    f_dfm = PitfallFinding("INTERFACE_POLARITY_SILKSCREEN_MISSING", "WARNING", "CONFIRMED", "dfm_manufacturability", "x", ["J1"])
    assert len(apply_profile_to_findings([f_ana, f_rf, f_dfm], resolve_engineer_profile("power"), fast_scan=True)) == 1
    assert len(apply_profile_to_findings([f_ana, f_rf, f_dfm], resolve_engineer_profile("rf"), fast_scan=True)) == 1
    assert len(apply_profile_to_findings([f_ana, f_rf, f_dfm], resolve_engineer_profile("test_dfm"), fast_scan=True)) == 1

    # P1-1: wave2_reshape_bridge reads recommended_min_package & package cleanly
    from types import SimpleNamespace
    fake_pf = SimpleNamespace(
        findings=[
            PreflightFinding("PACKAGE_PINOUT_MISMATCH", "CRITICAL", "CONFIRMED", "package_pinout", "msg", ["U1"], "12V", None, {"package": "TO-220"}),
            PreflightFinding("RESISTOR_POWER_DERATING_EXCEEDED", "CRITICAL", "CONFIRMED", "rlc_power", "msg", ["R1"], "12V", None, {"package": "0402", "recommended_min_package": "2512+ / through-hole power resistor"}),
        ]
    )
    br_items, _ = build_wave2_reshape_items(doc_pin, fake_pf, set(), include_pdn_bridge=False)
    assert "TO-220" in br_items[0]["title"] and "未知封装" not in br_items[0]["title"]
    assert "2512+" in br_items[1]["title"]

    # P1-2: showcase_wave4 renders real non-None BM25 pitfall id/title and numeric Theta_JA
    from rf_pilot.report.showcase_wave4 import run_wave4_showcase_demo
    cases_r = Path(__file__).resolve().parents[1] / "cases"
    sc_w4 = run_wave4_showcase_demo(cases_r, tmp_path / "sc_w4", tmp_path / "sc_w4" / "assets")
    bm_hits = sc_w4["pitfall_and_profiles"]["top_bm25_hits"]
    assert bm_hits and all(h["id"] and h["title"] for h in bm_hits)
    assert sc_w4["dfm_thermal"]["before_theta_ja"] is not None and sc_w4["dfm_thermal"]["after_theta_ja"] is not None
    assert float(sc_w4["dfm_thermal"]["after_theta_ja"]) < float(sc_w4["dfm_thermal"]["before_theta_ja"])

    # P1-5: Multi-IC dry-run after_peak_tj_c uses max across ALL profiles (targeted + untargeted), not min
    doc_m = _empty_doc()
    doc_m.layers = {1: LayerInfo(1, "TOP", "Top", True, 0), 2: LayerInfo(2, "BOTTOM", "Bottom", True, 1)}
    doc_m.compacted_records[("POLY", "om")] = RawRecord("PCB", "wild_reg_doc", "test", "POLY", "om", 1, {"layerId": 11, "polyType": "BOARD_OUTLINE", "path": ["R", 0.0, 1200.0, 1200.0, 1200.0, 0.0, 0.0], "width": 6.0}, 1)
    doc_m.pours["pr_g"] = PourPrimitive("pr_g", 2, "GND", 2, "GND_B", 1, [[50.0, 50.0, "L", 1150.0, 50.0, 1150.0, 1150.0, 50.0, 1150.0, 50.0, 50.0]], [])
    for idx, (cid, des, cx) in enumerate((("u_hot1", "U1", 300.0), ("u_hot2", "U2", 900.0))):
        doc_m.components[cid] = ComponentPrimitive(cid, 10 + idx * 10, 1, cx, 500.0, 0.0, des, {"DeviceName": "AMS1117-3.3", "FootprintName": "SOT-223"})
        doc_m.pads[f"{cid}_1"] = PadPrimitive(f"{cid}_1", 11 + idx * 10, "GND", 1, "1", cx - 40.0, 500.0, 0.0, {"padType": "RECT", "width": 60, "height": 60})
        doc_m.pads[f"{cid}_2"] = PadPrimitive(f"{cid}_2", 12 + idx * 10, "3V3", 1, "2", cx, 500.0, 0.0, {"padType": "RECT", "width": 40, "height": 40})
        doc_m.pads[f"{cid}_3"] = PadPrimitive(f"{cid}_3", 13 + idx * 10, "12V", 1, "3", cx + 40.0, 500.0, 0.0, {"padType": "RECT", "width": 40, "height": 40})
        doc_m.component_pin_nets[cid] = {"1": "GND", "2": "3V3", "3": "12V"}
    dry_m = apply_thermal_via_arrays(doc_m, SafeEpcb2Patcher(doc_m), target_designators=["U1"], max_vias_per_ic=8, dry_run=True)
    # Untargeted U2 stays at before_peak_tj_c, so after_peak_tj_c MUST equal before_peak_tj_c (NOT U1's cooled temp)!
    assert dry_m["targets"][0]["after_tj_c"] < dry_m["before_peak_tj_c"]
    assert dry_m["after_peak_tj_c"] == pytest.approx(dry_m["before_peak_tj_c"], abs=0.1)

    # P1-4: apply_unused_opamp_voltage_follower always discloses PCB-only mutation + +IN caveat
    doc_f = _empty_doc()
    doc_f.components["u_f"] = ComponentPrimitive("u_f", 1, 1, 200.0, 200.0, 0.0, "U6", {"DeviceName": "LM358"})
    doc_f.pads["u_f_5"] = PadPrimitive("u_f_5", 2, "", 1, "5", 180.0, 200.0, 0.0, {"padType": "RECT", "width": 20, "height": 20})
    doc_f.pads["u_f_6"] = PadPrimitive("u_f_6", 3, "", 1, "6", 200.0, 200.0, 0.0, {"padType": "RECT", "width": 20, "height": 20})
    doc_f.pads["u_f_7"] = PadPrimitive("u_f_7", 4, "", 1, "7", 220.0, 200.0, 0.0, {"padType": "RECT", "width": 20, "height": 20})
    res_vf = apply_unused_opamp_voltage_follower(doc_f, SafeEpcb2Patcher(doc_f), designator="U6", out_pin="7", neg_in_pin="6", pos_in_pin="5", dry_run=True)
    assert res_vf["pcb_only_mutation"] is True and res_vf["schematic_synced"] is False
    assert any(".esch2" in w for w in res_vf["warnings"])
    assert any("+IN" in w for w in res_vf["warnings"])

    # P1-6: Scientific notation & special float strings survive YAML round-trip as strings
    rt = parse_yaml_document(dump_yaml_document({"tags": ["1e5", "1E-3", ".inf", "nan"]}))
    assert rt["tags"] == ["1e5", "1E-3", ".inf", "nan"]
    assert all(isinstance(v, str) for v in rt["tags"])

    # P2-4: SWD header J1 with floating NRST must NOT trigger floating_control_pin CRITICAL
    doc_hdr = _empty_doc()
    doc_hdr.components["j1"] = ComponentPrimitive("j1", 1, 1, 100.0, 100.0, 0.0, "J1", {"DeviceName": "SWD_HDR_5P"})
    doc_hdr.component_pin_nets["j1"] = {"1": "3V3", "2": "SWDIO", "3": "GND", "4": "SWCLK", "5": ""}
    doc_hdr.component_pin_meta["j1"] = {"5": {"name": "NRST"}}
    assert not any((f.metrics or {}).get("pitfall_id") == "floating_enable_or_boot_pin" for f in audit_board_pitfalls(doc_hdr, include_pinout_audit=False))

    # P2-5: apply_smd_thermal_relief preserves existing isOpen and inner layer entries
    doc_tr = _empty_doc()
    rid = '["RULE","COPPER","copperRegion"]'
    doc_tr.compacted_records[("RULE", rid)] = RawRecord(
        "PCB", "wild_reg_doc", "test", "RULE", rid, 1,
        {"ruleType": "COPPER", "ruleName": "copperRegion", "ruleState": True, "ruleContext": {"sglPad": {"isOpen": True, "content": [{"layerId": 1, "connType": "DIRECT"}, {"layerId": 15, "connType": "DIRECT"}]}}},
        1,
    )
    apply_smd_thermal_relief(doc_tr, SafeEpcb2Patcher(doc_tr), dry_run=False)
    sgl_ctx = doc_tr.compacted_records[("RULE", rid)].data["ruleContext"]["sglPad"]
    assert sgl_ctx.get("isOpen") is True
    assert any(e.get("layerId") == 15 for e in sgl_ctx["content"])

    # P2-6: parse_scope_csv preserves column indices when a channel cell is missing
    bad_csv = tmp_path / "gap.csv"
    bad_csv.write_text("Time(s),CH1(V),CH2(V)\n0.000,1.0,9.0\n0.001,,9.0\n0.002,1.0,9.0\n0.003,1.0,9.0\n0.004,1.0,9.0\n", encoding="utf-8")
    sc = parse_scope_csv(bad_csv, channel_index=0)
    assert sc["sample_count"] == 4 and sc["v_max"] == pytest.approx(1.0)

    # P2-7: circuit_sim rejects C<=0 and f_start_hz<=0 with clean ValueError
    with pytest.raises(ValueError):
        simulate_circuit_bode(netlist=[{"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": 1000}, {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": 0}], input_net="IN", output_net="OUT", use_spice=False)
    with pytest.raises(ValueError):
        simulate_circuit_bode(netlist=[{"type": "R", "ref": "R1", "n1": "IN", "n2": "OUT", "value": 1000}, {"type": "C", "ref": "C1", "n1": "OUT", "n2": "GND", "value": 1e-7}], input_net="IN", output_net="OUT", f_start_hz=0.0, f_stop_hz=1e6, use_spice=False)
