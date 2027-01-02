"""Tests for Track B1: Specctra `.dsn`/`.ses` bidirectional bridge & Freerouting adapter."""

from __future__ import annotations

import hashlib
from pathlib import Path
import sys
from typing import Any

import pytest

from rf_pilot.eda.specctra_bridge import (
    detect_auto_locked_nets,
    detect_freerouting_command,
    export_epcb2_to_specctra_dsn,
    import_specctra_ses_to_patcher,
    parse_sexpr,
    parse_specctra_ses,
    parse_specctra_ses_text,
    route_nets_with_freerouting,
    tokenize_sexpr,
)
from rf_pilot.eprj3.pcb_patcher import SafeEpcb2Patcher
from rf_pilot.eprj3.pcb_reader import (
    ArcPrimitive,
    ComponentPrimitive,
    LayerInfo,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    RegionPrimitive,
    ViaPrimitive,
    parse_epcb2,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
REAL_PCB1 = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"


def _make_synthetic_pcb(tmp_path: Path) -> PcbDocument:
    """Build a deterministic 4-layer synthetic PCB with RF, diff-pair, power, GND, keepout & signal nets."""
    src_dir = tmp_path / "src_proj"
    src_dir.mkdir(parents=True, exist_ok=True)
    epcb2_stub = src_dir / "synthetic_rf.epcb2"
    epcb2_stub.write_text(
        '{"type":"DOCHEAD"}||{"docType":"PCB","client":"test","uuid":"pcb-test-uuid","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|\n',
        encoding="utf-8",
    )
    doc = PcbDocument(
        source_path=epcb2_stub,
        doc_uuid="pcb-test-uuid",
        client="test",
        max_ticket=100,
        pcb_block_end_line=1,
        layers={
            1: LayerInfo(1, "TOP", "Top Layer", True, 0),
            15: LayerInfo(15, "SIGNAL", "Inner1_GND", True, 1),
            17: LayerInfo(17, "SIGNAL", "Inner2_PWR", True, 2),
            2: LayerInfo(2, "BOTTOM", "Bottom Layer", True, 3),
        },
        board_outline=[
            LinePrimitive("bo1", 1, "", 11, 0.0, 0.0, 1000.0, 0.0, 10.0),
            LinePrimitive("bo2", 2, "", 11, 1000.0, 0.0, 1000.0, 800.0, 10.0),
            LinePrimitive("bo3", 3, "", 11, 1000.0, 800.0, 0.0, 800.0, 10.0),
            LinePrimitive("bo4", 4, "", 11, 0.0, 800.0, 0.0, 0.0, 10.0),
        ],
        components={
            "c_u1": ComponentPrimitive("c_u1", 10, 1, 200.0, 400.0, 0.0, designator="U1"),
            "c_r1": ComponentPrimitive("c_r1", 11, 1, 600.0, 400.0, 90.0, designator="R1"),
            "c_j1": ComponentPrimitive("c_j1", 12, 1, 850.0, 650.0, 0.0, designator="J1"),
        },
        pads={
            # U1 pins: SPI_CS (routable), $1N391 (routable), RF_ANT (locked RF), USB_DP/USB_DM (locked diff), +3.3V (locked power), GND (locked GND)
            "c_u1p1": PadPrimitive("c_u1p1", 20, "SPI_CS", 1, "1", 160.0, 440.0, 0.0, {"padType": "RECT", "width": 24, "height": 16}),
            "c_u1p2": PadPrimitive("c_u1p2", 21, "$1N391", 1, "2", 160.0, 360.0, 0.0, {"padType": "OVAL", "width": 28, "height": 16}),
            "c_u1p3": PadPrimitive("c_u1p3", 22, "RF_ANT", 1, "3", 240.0, 460.0, 0.0, {"padType": "RECT", "width": 22, "height": 22}),
            "c_u1p4": PadPrimitive("c_u1p4", 23, "USB_DP", 1, "4", 240.0, 420.0, 0.0, {"padType": "RECT", "width": 18, "height": 14}),
            "c_u1p5": PadPrimitive("c_u1p5", 24, "USB_DM", 1, "5", 240.0, 380.0, 0.0, {"padType": "RECT", "width": 18, "height": 14}),
            "c_u1p6": PadPrimitive("c_u1p6", 25, "+3.3V", 1, "6", 200.0, 320.0, 0.0, {"padType": "ROUND", "width": 26, "height": 26}),
            "c_u1p7": PadPrimitive("c_u1p7", 26, "GND", 12, "7", 200.0, 400.0, 0.0, {"padType": "ROUND", "width": 40, "height": 40}, hole={"width": 20, "height": 20}),
            # R1 pins (rotated 90 deg)
            "c_r1p1": PadPrimitive("c_r1p1", 27, "SPI_CS", 1, "1", 600.0, 440.0, 90.0, {"padType": "RECT", "width": 24, "height": 16}),
            "c_r1p2": PadPrimitive("c_r1p2", 28, "$1N391", 1, "2", 600.0, 360.0, 90.0, {"padType": "RECT", "width": 24, "height": 16}),
            # J1 pins (RF connector + GND + USB)
            "c_j1p1": PadPrimitive("c_j1p1", 29, "RF_ANT", 1, "1", 850.0, 650.0, 0.0, {"padType": "RECT", "width": 30, "height": 30}),
            "c_j1p2": PadPrimitive("c_j1p2", 30, "GND", 12, "2", 890.0, 650.0, 0.0, {"padType": "ROUND", "width": 44, "height": 44}, hole={"width": 22, "height": 22}),
            "c_j1p3": PadPrimitive("c_j1p3", 31, "USB_DP", 1, "3", 810.0, 610.0, 0.0, {"padType": "RECT", "width": 20, "height": 16}),
            "c_j1p4": PadPrimitive("c_j1p4", 32, "USB_DM", 1, "4", 810.0, 570.0, 0.0, {"padType": "RECT", "width": 20, "height": 16}),
            # Standalone TH test pad on +3.3V
            "standalone_tp1": PadPrimitive("standalone_tp1", 33, "+3.3V", 12, "1", 400.0, 200.0, 0.0, {"padType": "ROUND", "width": 42, "height": 42}, hole={"width": 20, "height": 20}),
        },
        lines={
            "ln_rf1": LinePrimitive("ln_rf1", 40, "RF_ANT", 1, 240.0, 460.0, 850.0, 650.0, 12.5),
            "ln_pwr1": LinePrimitive("ln_pwr1", 41, "+3.3V", 1, 200.0, 320.0, 400.0, 200.0, 20.0),
            "ln_dp1": LinePrimitive("ln_dp1", 42, "USB_DP", 1, 240.0, 420.0, 810.0, 610.0, 7.0),
            "ln_dm1": LinePrimitive("ln_dm1", 43, "USB_DM", 1, 240.0, 380.0, 810.0, 570.0, 7.0),
            "ln_spi_old": LinePrimitive("ln_spi_old", 44, "SPI_CS", 1, 160.0, 440.0, 600.0, 440.0, 8.0),
        },
        arcs={
            "arc_rf1": ArcPrimitive("arc_rf1", 45, "RF_ANT", 1, 800.0, 630.0, 850.0, 650.0, 35.0, 12.5),
        },
        vias={
            "via_gnd1": ViaPrimitive("via_gnd1", 50, "GND", 260.0, 490.0, 11.811, 23.622, "SUTURE"),
            "via_pwr1": ViaPrimitive("via_pwr1", 51, "+3.3V", 350.0, 230.0, 12.0, 26.0, "NORMAL"),
            "via_spi_old": ViaPrimitive("via_spi_old", 52, "SPI_CS", 380.0, 440.0, 11.811, 23.622, "NORMAL"),
        },
        regions={
            "rg_ant": RegionPrimitive(
                "rg_ant", 60, 12, ["TRACK", "VIA", "COPPER"],
                [[760.0, 680.0, "L", 960.0, 680.0, 960.0, 780.0, 760.0, 780.0, 760.0, 680.0]],
                region_type="PROHIBIT",
                name="RF_ANT_KEEPOUT",
            ),
        },
    )
    return doc


def _find_sub(node: list[Any], tag: str) -> list[Any] | None:
    return next((x for x in node[1:] if isinstance(x, list) and x and x[0] == tag), None)


def _iter_sub(node: list[Any], tag: str) -> list[list[Any]]:
    return [x for x in node[1:] if isinstance(x, list) and x and x[0] == tag]


# ---------------------------------------------------------------------------
# 1. Full .epcb2 -> .dsn Export Test
# ---------------------------------------------------------------------------


def test_export_dsn_balanced_keepouts_padstacks_and_protected_wiring(tmp_path: Path) -> None:
    doc = _make_synthetic_pcb(tmp_path)
    dsn_path = tmp_path / "out" / "board.dsn"

    res = export_epcb2_to_specctra_dsn(
        doc,
        dsn_path,
        locked_nets={"CUSTOM_ANALOG"},
        net_rules={"SPI_CS": {"width_mil": 10.0, "clearance_mil": 8.0}},
    )

    assert res["ok"] is True
    assert dsn_path.is_file()
    assert res["resolution_unit"] == "mil"
    assert res["layer_map"] == {"TopLayer": 1, "Inner1_GND": 15, "Inner2_PWR": 17, "BottomLayer": 2}
    assert res["component_count"] == 3
    assert res["pad_count"] == 14

    # Auto-locked RF, diff pair, power, GND + user locked net; unlocked digital signals are routable
    locked = set(res["locked_nets"])
    assert {"RF_ANT", "USB_DP", "USB_DM", "+3.3V", "GND", "CUSTOM_ANALOG"}.issubset(locked)
    assert res["routable_nets"] == ["$1N391", "SPI_CS"]
    # Protected wires: ln_rf1 + ln_pwr1 + ln_dp1 + ln_dm1 + arc_rf1 + via_gnd1 + via_pwr1 = 7
    assert res["protected_wire_count"] == 7

    # Parse generated .dsn with recursive-descent S-expr parser to verify 100% balanced syntax
    dsn_text = dsn_path.read_text(encoding="utf-8")
    tree = parse_sexpr(dsn_text)
    assert len(tree) == 1 and tree[0][0] == "pcb"
    pcb = tree[0]

    assert _find_sub(pcb, "resolution") == ["resolution", "mil", "10"]
    assert _find_sub(pcb, "unit") == ["unit", "mil"]

    structure = _find_sub(pcb, "structure")
    assert structure is not None
    boundary = _find_sub(structure, "boundary")
    assert boundary is not None and _find_sub(boundary, "path") is not None
    keepouts = _iter_sub(structure, "keepout")
    via_keepouts = _iter_sub(structure, "via_keepout")
    assert any(k[1] == "RF_ANT_KEEPOUT" for k in keepouts)
    assert any(vk[1] == "RF_ANT_KEEPOUT_VIA" for vk in via_keepouts)

    library = _find_sub(pcb, "library")
    assert library is not None
    padstacks = {ps[1]: ps for ps in _iter_sub(library, "padstack")}
    assert "via_std" in padstacks
    # Through-hole padstack must emit shapes on all 4 copper layers
    assert any(len(_iter_sub(ps, "shape")) == 4 for name, ps in padstacks.items() if name.startswith("PS_"))
    # SMD padstack emits shape on 1 layer
    assert any(len(_iter_sub(ps, "shape")) == 1 for name, ps in padstacks.items() if name.startswith("PS_"))

    network = _find_sub(pcb, "network")
    assert network is not None
    nets_by_name = {n[1]: n for n in _iter_sub(network, "net")}
    assert "$1N391" in nets_by_name
    assert "SPI_CS" in nets_by_name
    assert "U1-1" in _find_sub(nets_by_name["SPI_CS"], "pins")[1:]
    assert "R1-1" in _find_sub(nets_by_name["SPI_CS"], "pins")[1:]
    # Custom per-net rule class emitted for SPI_CS (width 10 mil -> 100, clearance 8 mil -> 80)
    classes = {c[1]: c for c in _iter_sub(network, "class")}
    assert "rf_pilot_default" in classes
    assert "rf_pilot_rule_1" in classes
    rule_node = _find_sub(classes["rf_pilot_rule_1"], "rule")
    assert _find_sub(rule_node, "width") == ["width", "100"]
    assert _find_sub(rule_node, "clearance") == ["clearance", "80"]

    wiring = _find_sub(pcb, "wiring")
    assert wiring is not None
    wires = _iter_sub(wiring, "wire")
    vias = _iter_sub(wiring, "via")
    assert len(wires) == 5  # 4 locked lines + 1 locked RF arc
    assert len(vias) == 2   # 2 locked vias (GND + +3.3V)
    for item in wires + vias:
        assert _find_sub(item, "type") == ["type", "protect"]
        net_clause = _find_sub(item, "net")
        assert net_clause is not None and net_clause[1] != "SPI_CS"


def test_detect_auto_locked_nets_explicit_unlock(tmp_path: Path) -> None:
    doc = _make_synthetic_pcb(tmp_path)
    locked = detect_auto_locked_nets(doc, unlocked_nets={"GND", "+3.3v"})
    assert "GND" not in locked
    assert "+3.3V" not in locked
    assert "RF_ANT" in locked
    assert "USB_DP" in locked and "USB_DM" in locked


# ---------------------------------------------------------------------------
# 2. .ses Parser Tests (mil / um / mm / inch, quotes, negatives, comments, vias)
# ---------------------------------------------------------------------------


def test_sexpr_tokenizer_and_unbalanced_errors() -> None:
    text = '# header comment\n(net "$1N391" ; inline comment\n  (wire (path "Top Layer" 80 -125 340.5)))\n'
    parsed = parse_sexpr(text)
    assert parsed == [["net", "$1N391", ["wire", ["path", "Top Layer", "80", "-125", "340.5"]]]]
    assert tokenize_sexpr('(parser (string_quote ") (host_cad "EasyEDA (v4.6)"))')[2:6] == ["(", "string_quote", '"', ")"]

    with pytest.raises(ValueError, match="missing closing"):
        parse_sexpr("(session (routes")
    with pytest.raises(ValueError, match="unexpected '\\)'"):
        parse_sexpr("(session))")
    with pytest.raises(ValueError, match="Unterminated quoted string"):
        parse_sexpr('(net "$1N391)')


def test_parse_ses_mil_um_mm_and_inch_resolutions(tmp_path: Path) -> None:
    # (a) mil 10 with quoted special net names, multi-vertex polyline, negative coords & via padstack
    ses_mil = """
    ; Freerouting session in mil 10
    (session "board.ses"
      (routes
        (resolution mil 10)
        (library_out
          (padstack "via_std" (shape (circle "TopLayer" 240)) (attach off))
        )
        (network_out
          (net "$1N391"
            (wire (path "TopLayer" 80 -100 200 300 200 300 500))
            (via "via_std" 300 500)
          )
          (net "+3.3V"
            (wire (path "BottomLayer" 150 0 0 1000 0))
          )
        )
      )
    )
    """
    p_mil = parse_specctra_ses_text(ses_mil, layer_map={"TopLayer": 1, "BottomLayer": 2})
    assert p_mil["resolution_unit"] == "mil"
    assert p_mil["segment_count"] == 3
    assert p_mil["via_count"] == 1
    n1 = p_mil["nets"]["$1N391"]
    assert len(n1["wires"]) == 1
    segs = n1["wires"][0]["segments"]
    assert len(segs) == 2
    assert segs[0]["start_x"] == pytest.approx(-10.0) and segs[0]["start_y"] == pytest.approx(20.0)
    assert segs[0]["end_x"] == pytest.approx(30.0) and segs[0]["end_y"] == pytest.approx(20.0)
    assert segs[0]["width_mil"] == pytest.approx(8.0) and segs[0]["layer"] == 1
    assert segs[1]["end_x"] == pytest.approx(30.0) and segs[1]["end_y"] == pytest.approx(50.0)
    assert n1["vias"][0]["x"] == pytest.approx(30.0) and n1["vias"][0]["y"] == pytest.approx(50.0)
    assert n1["vias"][0]["diameter_mil"] == pytest.approx(24.0)
    assert p_mil["nets"]["+3.3V"]["wires"][0]["segments"][0]["layer"] == 2

    # (b) um 10: 254 um = 10 mil -> raw 2540 = 10.0 mil; width 2032 = 8.0 mil
    ses_um = """
    # um 10 resolution
    (session "um_board.ses"
      (routes
        (resolution um 10)
        (network_out
          (net "SPI_CS"
            (wire (path "F.Cu" 2032 2540 5080 7620 5080))
          )
        )
      )
    )
    """
    p_um = parse_specctra_ses_text(ses_um)
    s_um = p_um["nets"]["SPI_CS"]["wires"][0]["segments"][0]
    assert s_um["layer"] == 1
    assert s_um["width_mil"] == pytest.approx(8.0, abs=1e-3)
    assert s_um["start_x"] == pytest.approx(10.0, abs=1e-3)
    assert s_um["start_y"] == pytest.approx(20.0, abs=1e-3)
    assert s_um["end_x"] == pytest.approx(30.0, abs=1e-3)

    # (c) mm 1000: 2.54 mm = 100 mil -> raw 2540 = 100.0 mil; width 254 = 10.0 mil
    ses_mm = """
    (session "mm_board.ses"
      (routes
        (resolution mm 1000)
        (network_out
          (net "3V3"
            (wire (path "B.Cu" 254 2540 -2540 5080 -2540))
          )
        )
      )
    )
    """
    ses_file = tmp_path / "mm_test.ses"
    ses_file.write_text(ses_mm, encoding="utf-8")
    p_mm = parse_specctra_ses(ses_file)
    s_mm = p_mm["nets"]["3V3"]["wires"][0]["segments"][0]
    assert s_mm["layer"] == 2
    assert s_mm["width_mil"] == pytest.approx(10.0, abs=1e-3)
    assert s_mm["start_x"] == pytest.approx(100.0, abs=1e-3)
    assert s_mm["start_y"] == pytest.approx(-100.0, abs=1e-3)
    assert s_mm["end_x"] == pytest.approx(200.0, abs=1e-3)

    # (d) inch 10000: 0.1 inch = 100 mil -> raw 1000 = 100.0 mil
    ses_in = '(session "in.ses" (routes (resolution inch 10000) (network_out (net "NET_A" (wire (path "TopLayer" 100 1000 2000 3000 2000))))))'
    p_in = parse_specctra_ses_text(ses_in)
    s_in = p_in["nets"]["NET_A"]["wires"][0]["segments"][0]
    assert s_in["width_mil"] == pytest.approx(10.0, abs=1e-3)
    assert s_in["start_x"] == pytest.approx(100.0, abs=1e-3)
    assert s_in["end_x"] == pytest.approx(300.0, abs=1e-3)


# ---------------------------------------------------------------------------
# 3. Round-Trip SafeEpcb2Patcher Import & Rogue Locked-Net Guard Test
# ---------------------------------------------------------------------------


def test_import_ses_strict_lock_guard_blocks_rogue_locked_nets(tmp_path: Path) -> None:
    doc = _make_synthetic_pcb(tmp_path)
    patcher = SafeEpcb2Patcher(doc)

    # Snapshot locked nets' copper BEFORE import
    locked_lines_before = {
        lid: (ln.net_name, ln.layer_id, ln.start_x, ln.start_y, ln.end_x, ln.end_y, ln.width)
        for lid, ln in doc.lines.items()
        if ln.net_name in {"RF_ANT", "+3.3V", "USB_DP", "USB_DM", "GND"}
    }
    locked_arcs_before = set(doc.arcs.keys())
    locked_vias_before = {
        vid: (v.net_name, v.center_x, v.center_y, v.via_diameter)
        for vid, v in doc.vias.items()
        if v.net_name in {"RF_ANT", "+3.3V", "GND"}
    }

    # Rogue .ses tries to overwrite RF_ANT, +3.3V, and GND AND routes SPI_CS & $1N391!
    rogue_ses = tmp_path / "rogue.ses"
    rogue_ses.write_text(
        """
        (session "rogue.ses"
          (routes
            (resolution mil 10)
            (library_out
              (padstack "via_std" (shape (circle "TopLayer" 236)) (attach off))
            )
            (network_out
              (net "RF_ANT"
                (wire (path "TopLayer" 50 0 0 9990 9990))
                (via "via_std" 5000 5000)
              )
              (net "+3.3V"
                (wire (path "BottomLayer" 60 100 100 2000 2000))
              )
              (net "GND"
                (via "via_std" 1000 1000)
              )
              (net "SPI_CS"
                (wire (path "TopLayer" 80 1600 4400 3200 4400 3600 4800))
                (via "via_std" 3600 4800)
                (wire (path "BottomLayer" 80 3600 4800 6000 4400))
              )
              (net "$1N391"
                (wire (path "TopLayer" 80 1600 3600 6000 3600))
              )
            )
          )
        )
        """,
        encoding="utf-8",
    )

    res = import_specctra_ses_to_patcher(
        doc,
        patcher,
        rogue_ses,
        layer_map={"TopLayer": 1, "Inner1_GND": 15, "Inner2_PWR": 17, "BottomLayer": 2},
        locked_nets={"RF_ANT", "+3.3V", "GND"},
        replace_existing_unlocked=True,
    )

    assert res["ok"] is True
    assert set(res["skipped_locked_nets"]) == {"+3.3V", "GND", "RF_ANT"}
    assert set(res["imported_nets"]) == {"SPI_CS", "$1N391"}
    assert res["added_lines"] == 4  # 2 Top + 1 Bottom on SPI_CS, 1 Top on $1N391
    assert res["added_vias"] == 1   # 1 via on SPI_CS
    assert "ln_spi_old" in res["delete_line_ids"]
    assert "ln_spi_old" not in doc.lines
    assert "via_spi_old" not in doc.vias

    # Verify ZERO mutations on any locked net!
    locked_lines_after = {
        lid: (ln.net_name, ln.layer_id, ln.start_x, ln.start_y, ln.end_x, ln.end_y, ln.width)
        for lid, ln in doc.lines.items()
        if ln.net_name in {"RF_ANT", "+3.3V", "USB_DP", "USB_DM", "GND"}
    }
    locked_vias_after = {
        vid: (v.net_name, v.center_x, v.center_y, v.via_diameter)
        for vid, v in doc.vias.items()
        if v.net_name in {"RF_ANT", "+3.3V", "GND"}
    }
    assert locked_lines_after == locked_lines_before
    assert set(doc.arcs.keys()) == locked_arcs_before
    assert locked_vias_after == locked_vias_before

    # Verify segments & vias match live-push / mutation_guard contract
    assert len(res["segments"]) == 4
    assert all({"net", "layer", "start_x", "start_y", "end_x", "end_y", "width_mil"}.issubset(s.keys()) for s in res["segments"])
    assert len(res["vias"]) == 1
    assert {"net", "x", "y", "hole_mil", "diameter_mil", "via_type"}.issubset(res["vias"][0].keys())
    assert len(res["net_results"]) == 2

    # Round-trip save via SafeEpcb2Patcher.write_to_project and re-parse with parse_epcb2
    saved_epcb2 = patcher.write_to_project(tmp_path / "patched_proj")
    reloaded = parse_epcb2(saved_epcb2)
    spi_lines = reloaded.net_lines("SPI_CS")
    assert len(spi_lines) == 3
    assert {ln.layer_id for ln in spi_lines} == {1, 2}
    assert len(reloaded.net_vias("SPI_CS")) == 1
    assert len(reloaded.net_lines("$1N391")) == 1
    assert len(reloaded.net_lines("RF_ANT")) == 0  # rogue RF_ANT wire was never appended to disk
    assert len(reloaded.net_lines("+3.3V")) == 0   # rogue +3.3V wire was never appended to disk
    assert len(reloaded.net_vias("GND")) == 0      # rogue GND via was never appended to disk


# ---------------------------------------------------------------------------
# 4. Auto-Detection & End-to-End Runner (Graceful Fallback + Mock CLI Execution)
# ---------------------------------------------------------------------------


def test_detect_freerouting_modes_and_graceful_fallback(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("FREEROUTING_BIN", raising=False)
    monkeypatch.delenv("FREEROUTING_JAR", raising=False)
    monkeypatch.setattr("rf_pilot.eda.specctra_bridge.Path.home", lambda: tmp_path / "empty_home")
    monkeypatch.setattr("rf_pilot.eda.specctra_bridge.shutil.which", lambda name: None)

    # (a) Completely unavailable -> clean dict, zero crash
    det_none = detect_freerouting_command()
    assert det_none["available"] is False
    assert det_none["mode"] == "unavailable"
    assert det_none["command"] == []

    # (b) FREEROUTING_JAR without java -> unavailable with clear reason
    fake_jar = tmp_path / "freerouting-2.1.0.jar"
    fake_jar.write_bytes(b"PK\x03\x04")
    monkeypatch.setenv("FREEROUTING_JAR", str(fake_jar))
    det_no_java = detect_freerouting_command()
    assert det_no_java["available"] is False
    assert det_no_java["mode"] == "unavailable"
    assert "java" in det_no_java["reason"].lower()

    # (c) FREEROUTING_JAR with java present -> java_jar mode
    monkeypatch.setattr("rf_pilot.eda.specctra_bridge.shutil.which", lambda name: "/usr/bin/java" if name == "java" else None)
    det_jar = detect_freerouting_command()
    assert det_jar["available"] is True
    assert det_jar["mode"] == "java_jar"
    assert det_jar["command"] == ["/usr/bin/java", "-jar", str(fake_jar)]

    # (d) ~/.rfpilot/tools/freerouting*.jar discovery
    monkeypatch.delenv("FREEROUTING_JAR", raising=False)
    tools_dir = tmp_path / "empty_home" / ".rfpilot" / "tools"
    tools_dir.mkdir(parents=True)
    local_jar = tools_dir / "freerouting-2.0.1.jar"
    local_jar.write_bytes(b"PK\x03\x04")
    det_local = detect_freerouting_command()
    assert det_local["available"] is True
    assert det_local["mode"] == "java_jar"
    assert det_local["command"][-1] == str(local_jar)

    # (e) FREEROUTING_BIN takes precedence
    fake_bin = tmp_path / "freerouting_cli.exe"
    fake_bin.write_text("stub", encoding="utf-8")
    monkeypatch.setenv("FREEROUTING_BIN", str(fake_bin))
    det_bin = detect_freerouting_command()
    assert det_bin["available"] is True
    assert det_bin["mode"] == "binary"
    assert det_bin["command"] == [str(fake_bin)]

    # (f) End-to-end graceful degradation when unavailable: .dsn still exported & pathfinder recommended!
    monkeypatch.delenv("FREEROUTING_BIN", raising=False)
    monkeypatch.setattr("rf_pilot.eda.specctra_bridge.Path.home", lambda: tmp_path / "no_tools_home")
    monkeypatch.setattr("rf_pilot.eda.specctra_bridge.shutil.which", lambda name: None)
    doc = _make_synthetic_pcb(tmp_path)
    patcher = SafeEpcb2Patcher(doc)
    fb = route_nets_with_freerouting(doc, patcher, work_dir=tmp_path / "fallback_run")
    assert fb["ok"] is False
    assert fb["available"] is False
    assert fb["fallback_recommended"] == "pathfinder"
    assert Path(fb["dsn_path"]).is_file()
    assert "SPI_CS" in fb["routable_nets"]
    assert "RF_ANT" in fb["locked_nets"]


def test_route_nets_with_mock_freerouting_cli_end_to_end(tmp_path: Path) -> None:
    doc = _make_synthetic_pcb(tmp_path)
    patcher = SafeEpcb2Patcher(doc)

    # Write a deterministic Python CLI mock that validates -de / -do / -mp and outputs a real .ses
    mock_cli = tmp_path / "mock_freerouting.py"
    mock_cli.write_text(
        """
import argparse
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("-de", required=True)
ap.add_argument("-do", required=True)
ap.add_argument("-mp", type=int, required=True)
args = ap.parse_args()

dsn_text = Path(args.de).read_text(encoding="utf-8")
assert "(type protect)" in dsn_text, "Expected protected wiring in exported DSN!"
assert args.mp == 12

# Emit routed SPI_CS (with 2 segments + 1 via) plus a rogue RF_ANT wire that lock-guard MUST reject
ses = '''(session "mock.ses"
  (routes
    (resolution mil 10)
    (library_out
      (padstack "via_std" (shape (circle "TopLayer" 236)) (attach off))
    )
    (network_out
      (net "SPI_CS"
        (wire (path "TopLayer" 80 1600 4400 3000 4400 3500 4900))
        (via "via_std" 3500 4900)
        (wire (path "BottomLayer" 80 3500 4900 6000 4400))
      )
      (net "RF_ANT"
        (wire (path "TopLayer" 40 100 100 9000 9000))
      )
    )
  )
)
'''
Path(args.do).write_text(ses, encoding="utf-8")
""",
        encoding="utf-8",
    )

    rf_before = doc.lines["ln_rf1"]
    res = route_nets_with_freerouting(
        doc,
        patcher,
        work_dir=tmp_path / "e2e_run",
        target_nets={"SPI_CS"},
        max_passes=12,
        timeout_s=30.0,
        freerouting_cmd=[sys.executable, str(mock_cli)],
    )

    assert res["ok"] is True
    assert res["available"] is True
    assert res["fallback_recommended"] is None
    assert res["returncode"] == 0
    assert Path(res["dsn_path"]).is_file()
    assert Path(res["ses_path"]).is_file()
    assert res["imported_nets"] == ["SPI_CS"]
    assert res["skipped_locked_nets"] == ["RF_ANT"]
    assert res["added_lines"] == 3
    assert res["added_vias"] == 1
    # Verify RF_ANT was completely untouched
    assert "ln_rf1" in doc.lines
    assert doc.lines["ln_rf1"].width == rf_before.width
    assert len(doc.net_lines("RF_ANT")) == 1
    # Verify SPI_CS got the 3 new segments & 1 via
    assert len(doc.net_lines("SPI_CS")) == 3
    assert len(doc.net_vias("SPI_CS")) == 1


def test_route_nets_cli_failure_returns_clean_pathfinder_fallback(tmp_path: Path) -> None:
    doc = _make_synthetic_pcb(tmp_path)
    patcher = SafeEpcb2Patcher(doc)
    failing_cli = tmp_path / "fail_freerouting.py"
    failing_cli.write_text("import sys\nsys.stderr.write('simulated crash\\n')\nsys.exit(2)\n", encoding="utf-8")

    res = route_nets_with_freerouting(
        doc,
        patcher,
        work_dir=tmp_path / "fail_run",
        freerouting_cmd=[sys.executable, str(failing_cli)],
    )
    assert res["ok"] is False
    assert res["available"] is True
    assert res["fallback_recommended"] == "pathfinder"
    assert res["returncode"] == 2
    assert Path(res["dsn_path"]).is_file()
    assert "simulated crash" in res["stderr"]


# ---------------------------------------------------------------------------
# 5. Read-Only Export Test on Real 4-Layer Case (`PCB1.epcb2`)
# ---------------------------------------------------------------------------


def test_real_4layer_pcb1_readonly_export(tmp_path: Path) -> None:
    assert REAL_PCB1.is_file(), f"Missing benchmark case: {REAL_PCB1}"
    sha_before = hashlib.sha256(REAL_PCB1.read_bytes()).hexdigest()

    doc = parse_epcb2(REAL_PCB1)
    dsn_out = tmp_path / "PCB1_export.dsn"
    res = export_epcb2_to_specctra_dsn(doc, dsn_out)

    # Strict read-only invariant: real case file byte-for-byte unchanged
    sha_after = hashlib.sha256(REAL_PCB1.read_bytes()).hexdigest()
    assert sha_after == sha_before

    assert res["ok"] is True
    assert dsn_out.is_file()
    assert res["resolution_unit"] == "mil"
    assert set(res["layer_map"].values()) == {1, 15, 17, 2}
    assert res["component_count"] == len(doc.components) == 11
    assert res["pad_count"] == len(doc.pads) == 33
    assert {"RF_ANT", "RF_CHIP", "+12V", "3V3", "GND"}.issubset(set(res["locked_nets"]))
    assert "SPI_CS" in res["routable_nets"]
    assert res["protected_wire_count"] > 0

    # Verify the exported .dsn parses cleanly with balanced S-expressions
    dsn_text = dsn_out.read_text(encoding="utf-8")
    tree = parse_sexpr(dsn_text)
    assert len(tree) == 1 and tree[0][0] == "pcb"
    wiring = _find_sub(tree[0], "wiring")
    assert wiring is not None
    all_wiring_items = _iter_sub(wiring, "wire") + _iter_sub(wiring, "via")
    assert len(all_wiring_items) == res["protected_wire_count"]
    assert all(_find_sub(w, "type") == ["type", "protect"] for w in all_wiring_items)


# ---------------------------------------------------------------------------
# 6. Red-Team Regression Tests (P1-5: Escaping, Refdes Sanitization, Power Regex)
# ---------------------------------------------------------------------------


def test_dsn_roundtrip_trailing_backslash_net_and_hyphenated_refdes(tmp_path: Path) -> None:
    """Verify net names ending in '\\' round-trip through .dsn -> parse_sexpr and hyphenated refdes sanitize cleanly."""
    doc = _make_synthetic_pcb(tmp_path)
    doc.components["c_uhyphen"] = ComponentPrimitive("c_uhyphen", 70, 1, 300.0, 250.0, 0.0, designator="U-1")
    doc.components["c_uunder"] = ComponentPrimitive("c_uunder", 71, 1, 450.0, 250.0, 0.0, designator="U_1")
    doc.pads["c_uhyphenp1"] = PadPrimitive("c_uhyphenp1", 72, "NET\\", 1, "1", 300.0, 250.0, 0.0, {"padType": "RECT", "width": 20, "height": 16})
    doc.pads["c_uhyphenp2"] = PadPrimitive("c_uhyphenp2", 73, 'SIG"Q\\1', 1, "2", 320.0, 250.0, 0.0, {"padType": "RECT", "width": 20, "height": 16})
    doc.pads["c_uunderp1"] = PadPrimitive("c_uunderp1", 74, "NET\\", 1, "1", 450.0, 250.0, 0.0, {"padType": "RECT", "width": 20, "height": 16})
    doc.pads["c_uunderp2"] = PadPrimitive("c_uunderp2", 75, 'SIG"Q\\1', 1, "2", 470.0, 250.0, 0.0, {"padType": "RECT", "width": 20, "height": 16})
    doc.lines["ln_bs"] = LinePrimitive("ln_bs", 76, "NET\\", 1, 300.0, 250.0, 450.0, 250.0, 8.0, locked=True)

    dsn_path = tmp_path / "backslash_hyphen.dsn"
    res = export_epcb2_to_specctra_dsn(doc, dsn_path)
    assert res["ok"] is True

    tree = parse_sexpr(dsn_path.read_text(encoding="utf-8"))
    assert len(tree) == 1 and tree[0][0] == "pcb"
    pcb = tree[0]

    # Trailing backslash & embedded quote/backslash nets round-trip losslessly
    network = _find_sub(pcb, "network")
    assert network is not None
    nets_by_name = {n[1]: n for n in _iter_sub(network, "net")}
    assert "NET\\" in nets_by_name
    assert 'SIG"Q\\1' in nets_by_name

    # Protected wire for NET\ also round-trips cleanly
    wiring = _find_sub(pcb, "wiring")
    assert wiring is not None
    wire_nets = {_find_sub(w, "net")[1] for w in _iter_sub(wiring, "wire") if _find_sub(w, "net")}
    assert "NET\\" in wire_nets

    # Placement refdes are sanitized (U-1 -> U_1, colliding U_1 -> U_1_1) and match network pins 100%
    placement = _find_sub(pcb, "placement")
    assert placement is not None
    placed_refs = [_find_sub(comp, "place")[1] for comp in _iter_sub(placement, "component")]
    assert "U-1" not in placed_refs
    assert "U_1" in placed_refs
    assert "U_1_1" in placed_refs
    assert all("-" not in ref for ref in placed_refs)

    net_bs_pins = _find_sub(nets_by_name["NET\\"], "pins")[1:]
    assert set(net_bs_pins) == {"U_1-1", "U_1_1-1"}
    for pinref in net_bs_pins:
        ref, pnum = pinref.split("-", 1)
        assert ref in placed_refs and pnum == "1"


def test_detect_auto_locked_nets_suffixed_power_rails(tmp_path: Path) -> None:
    """Verify suffixed power rails are auto-locked without false-locking ordinary signals."""
    doc = _make_synthetic_pcb(tmp_path)
    extra_nets = [
        ("p_3v3", "3V3_PWR"),
        ("p_5v", "5V_IN"),
        ("p_12v", "+12V_PROT"),
        ("p_1v8", "1V8_ANA"),
        ("p_vdd", "VDD_CORE"),
        ("p_sig1", "GPIO_1"),
        ("p_sig2", "NET\\"),
    ]
    for idx, (pid, net) in enumerate(extra_nets, start=90):
        doc.pads[pid] = PadPrimitive(pid, idx, net, 1, "1", 100.0 + idx, 100.0, 0.0, {"padType": "ROUND", "width": 20, "height": 20})

    locked = detect_auto_locked_nets(doc)
    assert {"3V3_PWR", "5V_IN", "+12V_PROT", "1V8_ANA", "VDD_CORE"}.issubset(locked)
    assert "SPI_CS" not in locked
    assert "GPIO_1" not in locked
    assert "NET\\" not in locked
