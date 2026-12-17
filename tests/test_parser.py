"""Tests for EasyEDA V3 .epcb2 append-only log compaction and safe patcher."""

from pathlib import Path

from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


CASE1_PCB = Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer" / "pcb" / "PCB1.epcb2"


def test_parse_compacts_tickets_deletions_and_ignores_non_pcb_dochead():
    doc = parse_epcb2(CASE1_PCB)
    # SYMBOL block line must be ignored
    assert "sym_line_ignore" not in doc.lines
    # Deleted record (ticket 51 `|||`) must not appear
    assert "rf_seg_old_deleted" not in doc.lines
    # Live RF segments parsed accurately
    rf_lines = doc.net_lines("RF_ANT")
    assert len(rf_lines) == 3
    assert all(ln.width == 6.0 for ln in rf_lines)
    # Board outline separated cleanly
    assert len(doc.board_outline) == 4
    # Stackup & POURED extracted
    assert 15 in doc.layers
    assert len(doc.poured) == 1


def test_safe_patcher_appends_monotonic_tickets_and_roundtrips(tmp_path: Path):
    doc = parse_epcb2(CASE1_PCB)
    patcher = SafeEpcb2Patcher(doc)
    seg = doc.lines["rf_seg_1"]
    patcher.update_line(seg, width=14.2)
    via_id = patcher.add_stitching_via(350.0, 310.0)
    reg_id = patcher.add_keepout_region(1, (1140.0, 540.0, 220.0, 160.0))

    out_epcb2 = patcher.write_to_project(tmp_path / "cloned_case1")
    reloaded = parse_epcb2(out_epcb2)

    assert reloaded.lines["rf_seg_1"].width == 14.2
    assert reloaded.lines["rf_seg_1"].ticket > seg.ticket
    assert via_id in reloaded.vias
    assert reloaded.vias[via_id].via_type == "SUTURE"
    assert reloaded.vias[via_id].is_stitching is True
    assert reg_id in reloaded.regions
    assert reloaded.regions[reg_id].region_type == "PROHIBIT"
    assert reloaded.regions[reg_id].prohibits_copper_or_plane is True
