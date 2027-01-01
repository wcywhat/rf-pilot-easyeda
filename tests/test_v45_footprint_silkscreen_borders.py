"""Regression tests: every synthesized PCB/SCH footprint emits a closed Layer-3 yellow silkscreen border
cleanly outside all pads and solder-mask openings (zero silk-on-mask collisions)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from rf_pilot.eprj3.pcb_patcher import SafeEpcb2Patcher  # noqa: E402
from rf_pilot.eprj3.pcb_reader import PcbDocument  # noqa: E402
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, SchematicDocument  # noqa: E402


def _make_minimal_pcb_doc() -> PcbDocument:
    return PcbDocument(
        source_path=Path("synthetic.epcb2"),
        doc_uuid="pcb_test_uuid_001",
        client="rf_pilot",
        max_ticket=100,
        pcb_block_end_line=0,
    )


def _extract_fp_layer_polys_and_pads(
    fp_lines: list[str],
) -> tuple[list[dict], list[dict]]:
    pads: list[dict] = []
    silk_polys: list[dict] = []
    for ln in fp_lines:
        if "||" not in ln:
            continue
        outer_s, rest = ln.split("||", 1)
        inner_s = rest[:-1] if rest.endswith("|") else rest
        if not inner_s:
            continue
        outer = json.loads(outer_s)
        data = json.loads(inner_s)
        if not isinstance(outer, dict) or not isinstance(data, dict):
            continue
        rtype = outer.get("type")
        if rtype == "PAD":
            pads.append(data)
        elif rtype == "POLY" and int(data.get("layerId", 0)) == 3:
            silk_polys.append(data)
    return pads, silk_polys


def _find_closed_rect(silk_polys: list[dict]) -> tuple[float, float, float, float, float] | None:
    """Return (x0, y0, x1, y1, stroke_width) of the closed rectangular border on Layer 3."""
    for p in silk_polys:
        path = p.get("path") or []
        if len(path) >= 11 and path[2] == "L":
            pts: list[tuple[float, float]] = [(float(path[0]), float(path[1]))]
            k = 3
            while k + 1 < len(path):
                pts.append((float(path[k]), float(path[k + 1])))
                k += 2
            if len(pts) >= 5 and abs(pts[0][0] - pts[-1][0]) < 1e-3 and abs(pts[0][1] - pts[-1][1]) < 1e-3:
                xs = [pt[0] for pt in pts]
                ys = [pt[1] for pt in pts]
                return (min(xs), min(ys), max(xs), max(ys), float(p.get("width", 6.0)))
    return None


def _assert_border_clears_all_pads(
    pads: list[dict],
    rect: tuple[float, float, float, float, float],
    min_mask_gap_mil: float = 4.0,
) -> None:
    x0, y0, x1, y1, sw = rect
    half_sw = sw * 0.5
    assert pads, "Expected at least one pad in footprint"
    for pad in pads:
        cx = float(pad["centerX"])
        cy = float(pad["centerY"])
        dp = pad["defaultPad"]
        pw = float(dp["width"])
        ph = float(dp["height"])
        mask_exp = float(pad.get("topSolderExpansion") or 2.0)
        # Inner ink edge of silkscreen border must clear every pad's solder-mask opening
        assert (cx - pw * 0.5 - mask_exp) - (x0 + half_sw) >= min_mask_gap_mil - 1e-6
        assert (x1 - half_sw) - (cx + pw * 0.5 + mask_exp) >= min_mask_gap_mil - 1e-6
        assert (cy - ph * 0.5 - mask_exp) - (y0 + half_sw) >= min_mask_gap_mil - 1e-6
        assert (y1 - half_sw) - (cy + ph * 0.5 + mask_exp) >= min_mask_gap_mil - 1e-6


def test_passive_footprints_always_have_closed_yellow_silkscreen_border() -> None:
    doc = _make_minimal_pcb_doc()
    patcher = SafeEpcb2Patcher(doc)

    cases = [
        ("R1", "10k", "0402", ""),
        ("C1", "100nF", "0603", ""),
        ("FB1", "600R", "0805", ""),
        ("R2", "0R", "1206", ""),
        ("D1", "LED_GRN", "0603", "led"),
        ("D2", "BZT52C10", "0805", "zener"),
    ]
    for idx, (des, val, pkg, pol) in enumerate(cases):
        res = patcher.add_passive_component_pcb(
            designator=des,
            value=val,
            package=pkg,
            lcsc_id=f"C1000{idx}",
            mpn=f"TEST_{pkg}_{idx}",
            x=200.0 + idx * 200.0,
            y=200.0,
            net_a="VIN",
            net_b="GND",
            polarity_role=pol,
        )
        fp_lines = res["footprint_lines"]
        assert fp_lines, f"{des} ({pkg}) should return generated footprint_lines"
        pads, silk_polys = _extract_fp_layer_polys_and_pads(fp_lines)
        rect = _find_closed_rect(silk_polys)
        assert rect is not None, f"{des} ({pkg}) missing closed Layer-3 yellow border"
        _assert_border_clears_all_pads(pads, rect, min_mask_gap_mil=4.0)
        if pol:
            assert len(silk_polys) >= 2, f"Polarized {des} should have closed border + cathode bar"
        fp_u = res["footprint_uuid"]
        bx0, by0, bx1, by1 = doc.footprint_body_bboxes[fp_u]
        assert bx0 <= rect[0] + 1e-6 and bx1 >= rect[2] - 1e-6
        assert by0 <= rect[1] + 1e-6 and by1 >= rect[3] - 1e-6
        # Designator ATTR must be tracked in doc.compacted_records at 0 deg for router_silkscreen
        cid = res["component_id"]
        des_recs = [
            rec for rec in doc.compacted_records.values()
            if rec.rec_type == "ATTR"
            and isinstance(rec.data, dict)
            and rec.data.get("parentId") == cid
            and rec.data.get("key") == "Designator"
        ]
        assert len(des_recs) == 1, f"{des} Designator ATTR missing from doc.compacted_records"
        assert float(des_recs[0].data.get("angle", -1.0)) == 0.0


def test_ic_footprints_always_have_closed_yellow_silkscreen_border() -> None:
    doc = _make_minimal_pcb_doc()
    patcher = SafeEpcb2Patcher(doc)

    ic_cases = [
        ("Q1", "AO3401A", "SOT-23", {"1": "G", "2": "S", "3": "D"}),
        ("U1", "TPS54302", "SOT-23-6", {str(i): f"N{i}" for i in range(1, 7)}),
        ("U2", "TL072", "SOIC-8", {str(i): f"N{i}" for i in range(1, 9)}),
        ("D3", "SS14", "SMA", {"1": "K", "2": "A"}),
        ("D4", "BZT52C10", "SOD-123", {"1": "K", "2": "A"}),
        ("L1", "10uH", "IND-5040", {"1": "SW", "2": "VOUT"}),
        ("J1", "HDR-4P", "HDR-4P", {str(i): f"P{i}" for i in range(1, 5)}),
    ]
    for idx, (des, val, pkg, pnets) in enumerate(ic_cases):
        res = patcher.add_ic_component_pcb(
            designator=des,
            value=val,
            package=pkg,
            lcsc_id=f"C2000{idx}",
            mpn=val,
            x=200.0 + idx * 400.0,
            y=600.0,
            pin_nets=pnets,
        )
        fp_lines = res["footprint_lines"]
        assert fp_lines, f"{des} ({pkg}) should return generated footprint_lines"
        pads, silk_polys = _extract_fp_layer_polys_and_pads(fp_lines)
        rect = _find_closed_rect(silk_polys)
        assert rect is not None, f"{des} ({pkg}) missing closed Layer-3 yellow border"
        _assert_border_clears_all_pads(pads, rect, min_mask_gap_mil=4.5)
        assert len(silk_polys) >= 2, f"{des} ({pkg}) should have closed border + Pin-1/cathode marker"


def test_sch_fallback_embedded_footprint_has_closed_yellow_border() -> None:
    sdoc = SchematicDocument(
        source_path=Path("synthetic.esch2"),
        doc_uuid="sch_test_001",
        client="rf_pilot",
        max_ticket=50,
        sch_block_start_line=0,
        sch_block_end_line=0,
    )
    sp = SafeEschPatcher(sdoc)
    sp.ensure_embedded_footprint("fp_fb_001", None, title="R0603_FB", package="0603", pin_nums=["1", "2"])
    assert sp._pending_lib_blocks
    _, _, blk = sp._pending_lib_blocks[-1]
    pads, silk_polys = _extract_fp_layer_polys_and_pads(blk)
    rect = _find_closed_rect(silk_polys)
    assert rect is not None, "Schematic fallback embedded footprint missing closed Layer-3 border"
    _assert_border_clears_all_pads(pads, rect, min_mask_gap_mil=4.5)
