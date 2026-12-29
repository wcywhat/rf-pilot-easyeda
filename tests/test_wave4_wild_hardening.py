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
