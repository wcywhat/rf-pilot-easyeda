"""Tests for Track A4 (`mcad_keepout.py`): 3D Enclosure, Z-Height Ceiling, Panel Cutout & ICT/FCT Fixture Keepout Engine.

Covers:
1. Structured JSON dict & `.json` file loading in `mm` and `mil` units (`rect`, `polygon`, `circle`, `clearance_mm`, validation).
2. Zero-dependency pure-Python ASCII `.dxf` parsing (`LWPOLYLINE` + bulge, `POLYLINE`+`VERTEX`, `CIRCLE`,
   `LINE`+`ARC` closed loops, `$INSUNITS` 4=mm & 1=inches->mil, layer-name conventions & custom `layer_rules`).
3. Exact collision detection (`MCAD_ENCLOSURE_COLLISION`, `MCAD_ZONE_HEIGHT_EXCEEDED`,
   `MCAD_VIA_IN_KEEPOUT`, `MCAD_FIXTURE_PROBE_INTERFERENCE`, `MCAD_COPPER_IN_KEEPOUT`), global ceilings,
   `z_profiles` override, DNP exclusion, and strict top/bottom side isolation.
4. Placement & routing guards (`build_mcad_blocked_geometry` and `check_candidate_placement_against_mcad`)
   respecting height thresholds (low 0.6 mm 0603 resistor allowed under 2.0 mm ceiling; tall 6.5 mm cap rejected).
5. Real read-only audit on `cases/full_board_reshape_4layer/pcb/PCB1.epcb2` with synthetic enclosure JSON
   plus code-health line-count guard (`<= 700` lines).
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest
from shapely.geometry import box

from rf_pilot.engine.mcad_keepout import (
    McadConstraintSpec,
    McadZone,
    audit_mcad_keepout_constraints,
    build_mcad_blocked_geometry,
    check_candidate_placement_against_mcad,
    load_mcad_constraints,
)
from rf_pilot.engine.thermal_mcad import (
    ThermalMcadIssue,
    audit_z_height_limits,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, MM_TO_MIL, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_PCB = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"
MCAD_MODULE_PATH = REPO_ROOT / "src" / "rf_pilot" / "engine" / "mcad_keepout.py"


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"))
    return f"{outer}|||" if inner is None else f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _write_pcb(path: Path, recs: list[str]) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(recs) + "\n", encoding="utf-8", newline="\n")
    return path


def _base_pcb_header(board_w: float = 2000.0, board_h: float = 1500.0) -> list[str]:
    return [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "mcad-test-pcb", "client": "pytest"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerId": 11, "layerType": "BOARD_OUTLINE", "layerName": "BoardOutLine", "use": True}),
        _rec("LINE", "bo1", 5, {"layerId": 11, "startX": 0.0, "startY": 0.0, "endX": board_w, "endY": 0.0, "width": 5.0}),
        _rec("LINE", "bo2", 6, {"layerId": 11, "startX": board_w, "startY": 0.0, "endX": board_w, "endY": board_h, "width": 5.0}),
        _rec("LINE", "bo3", 7, {"layerId": 11, "startX": board_w, "startY": board_h, "endX": 0.0, "endY": board_h, "width": 5.0}),
        _rec("LINE", "bo4", 8, {"layerId": 11, "startX": 0.0, "startY": board_h, "endX": 0.0, "endY": 0.0, "width": 5.0}),
    ]


def _add_comp(
    recs: list[str],
    t: int,
    cid: str,
    des: str,
    x: float,
    y: float,
    attrs: dict[str, Any],
    pads: list[tuple[str, str, float, float, float, float]],
    *,
    layer: int = 1,
) -> int:
    recs.append(_rec("COMPONENT", cid, t, {"layerId": layer, "x": x, "y": y, "angle": 0.0, "attrs": {"Designator": des, **attrs}}))
    t += 1
    for pnum, net, dx, dy, w, h in pads:
        recs.append(_rec("PAD", f"{cid}.p{pnum}", t, {
            "layerId": layer, "num": pnum, "netName": net,
            "centerX": x + dx, "centerY": y + dy, "padAngle": 0.0,
            "defaultPad": {"padType": "RECT", "width": w, "height": h},
        }))
        t += 1
        if net:
            recs.append(_rec("PAD_NET", json.dumps(["PAD_NET", cid, pnum, f"pn_{cid}_{pnum}"], separators=(",", ":")), t, {"padNet": net}))
            t += 1
    return t


def _dxf_lwpoly(layer: str, pts: list[tuple[float, float] | tuple[float, float, float]], *, closed: bool = True) -> list[str]:
    out = ["0", "LWPOLYLINE", "8", layer, "90", str(len(pts)), "70", "1" if closed else "0"]
    for pt in pts:
        out.extend(["10", str(pt[0]), "20", str(pt[1])])
        if len(pt) == 3 and abs(pt[2]) > 1e-9:
            out.extend(["42", str(pt[2])])
    return out


def _dxf_circle(layer: str, cx: float, cy: float, r: float) -> list[str]:
    return ["0", "CIRCLE", "8", layer, "10", str(cx), "20", str(cy), "40", str(r)]


def _dxf_line(layer: str, x1: float, y1: float, x2: float, y2: float) -> list[str]:
    return ["0", "LINE", "8", layer, "10", str(x1), "20", str(y1), "11", str(x2), "21", str(y2)]


def _dxf_polyline_classic(layer: str, pts: list[tuple[float, float]], *, closed: bool = True) -> list[str]:
    out = ["0", "POLYLINE", "8", layer, "66", "1", "70", "1" if closed else "0"]
    for x, y in pts:
        out.extend(["0", "VERTEX", "8", layer, "10", str(x), "20", str(y)])
    out.extend(["0", "SEQEND"])
    return out


def _wrap_dxf(entities_lines: list[str], *, insunits: int | None = 4) -> str:
    lines: list[str] = []
    if insunits is not None:
        lines.extend(["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", str(insunits), "0", "ENDSEC"])
    lines.extend(["0", "SECTION", "2", "ENTITIES", *entities_lines, "0", "ENDSEC", "0", "EOF"])
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 1. JSON Dict & JSON File Loading (mm & mil, rect / polygon / circle)
# ---------------------------------------------------------------------------


def test_load_json_dict_and_file_units_and_geometries(tmp_path: Path) -> None:
    payload: dict[str, Any] = {
        "name": "handheld_case_v1",
        "enclosure_max_top_z_mm": 8.0,
        "enclosure_max_bottom_z_mm": 2.5,
        "zones": [
            {
                "name": "battery_pocket",
                "kind": "height_limit",
                "side": "top",
                "units": "mm",
                "rect": [10.0, 20.0, 5.0, 10.0],  # Intentionally reversed corners
                "max_z_mm": 2.0,
                "clearance_mm": 0.5,
            },
            {
                "name": "standoff_boss",
                "kind": "enclosure_wall",
                "side": "both",
                "units": "mil",
                "circle": [500.0, 400.0, 100.0],
            },
            {
                "name": "panel_cutout_poly",
                "kind": "no_component",
                "side": "bottom",
                "units": "mm",
                "polygon": [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0], [5.0, 5.0], [5.0, 10.0], [0.0, 10.0]],
            },
        ],
    }

    spec_dict = load_mcad_constraints(payload)
    assert isinstance(spec_dict, McadConstraintSpec)
    assert spec_dict.enclosure_max_top_z_mm == pytest.approx(8.0)
    assert spec_dict.enclosure_max_bottom_z_mm == pytest.approx(2.5)
    assert len(spec_dict.zones) == 3

    z_rect, z_circ, z_poly = spec_dict.zones
    assert z_rect.rect == [5.0, 10.0, 10.0, 20.0]
    assert z_rect.bounds_mil(include_clearance=False) == pytest.approx(
        (5.0 * MM_TO_MIL, 10.0 * MM_TO_MIL, 10.0 * MM_TO_MIL, 20.0 * MM_TO_MIL), rel=1e-3
    )
    assert z_rect.bounds_mil(include_clearance=True) == pytest.approx(
        (4.5 * MM_TO_MIL, 9.5 * MM_TO_MIL, 10.5 * MM_TO_MIL, 20.5 * MM_TO_MIL), rel=1e-3
    )

    assert z_circ.max_z_mm == 0.0  # Implied 0.0 for enclosure_wall
    assert z_circ.bounds_mil() == pytest.approx((400.0, 300.0, 600.0, 500.0), abs=0.5)

    assert z_poly.max_z_mm == 0.0  # Implied 0.0 for no_component
    # L-shape area: 10*10 - 5*5 = 75 mm^2
    assert z_poly.to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(75.0, rel=1e-3)

    # Round-trip via JSON file on disk
    json_file = tmp_path / "enclosure_spec.json"
    json_file.write_text(json.dumps(spec_dict.to_dict(), indent=2), encoding="utf-8")
    spec_file = load_mcad_constraints(json_file)
    assert len(spec_file.zones) == 3
    assert spec_file.zones[0].bounds_mil() == spec_dict.zones[0].bounds_mil()
    assert spec_file.zones[1].bounds_mil() == spec_dict.zones[1].bounds_mil()


def test_zone_validation_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="requires max_z_mm"):
        McadZone(name="bad_h", kind="height_limit", rect=[0, 0, 10, 10])
    with pytest.raises(ValueError, match="requires max_z_mm"):
        McadZone(name="bad_hs", kind="heatsink_envelope", rect=[0, 0, 10, 10])
    with pytest.raises(ValueError, match="Invalid MCAD zone kind"):
        McadZone(name="bad_k", kind="alien_zone", rect=[0, 0, 10, 10])
    with pytest.raises(ValueError, match="exactly one"):
        McadZone(name="bad_g", kind="no_component", rect=[0, 0, 10, 10], circle=[5, 5, 2])
    with pytest.raises(ValueError, match="radius > 0"):
        McadZone(name="bad_r", kind="no_via", circle=[5, 5, 0.0])


# ---------------------------------------------------------------------------
# 2. Pure-Python ASCII DXF Importer (Zero ezdxf Dependency)
# ---------------------------------------------------------------------------


def test_dxf_parser_lwpolyline_circle_polyline_line_loops_and_layer_rules(tmp_path: Path) -> None:
    entities: list[str] = []
    # LWPOLYLINE on HEIGHT_2.5MM_TOP (rect 10..20, 5..15 mm)
    entities.extend(_dxf_lwpoly("HEIGHT_2.5MM_TOP", [(10, 5), (20, 5), (20, 15), (10, 15)]))
    # CIRCLE on FIXTURE_BOT (cx=30, cy=12, r=2.0 mm)
    entities.extend(_dxf_circle("FIXTURE_BOT", 30.0, 12.0, 2.0))
    # Classic POLYLINE+VERTEX+SEQEND on KEEPOUT_TOP (0..4, 0..4 mm)
    entities.extend(_dxf_polyline_classic("KEEPOUT_TOP", [(0, 0), (4, 0), (4, 4), (0, 4)]))
    # Closed loop of 4 LINE segments with tiny 0.0002 mm CAD endpoint jitter on ENCLOSURE_WALL
    entities.extend(_dxf_line("ENCLOSURE_WALL", 25.0, 0.0, 35.0, 0.0))
    entities.extend(_dxf_line("ENCLOSURE_WALL", 35.0002, 0.0, 35.0, 4.0))
    entities.extend(_dxf_line("ENCLOSURE_WALL", 35.0, 4.0, 25.0, 4.0001))
    entities.extend(_dxf_line("ENCLOSURE_WALL", 25.0, 4.0, 25.0, 0.0))
    # Custom CAD layer mapped via dict AND tuple layer_rules
    entities.extend(_dxf_lwpoly("MECH_LID_RIB", [(5, 20), (15, 20), (15, 23), (5, 23)]))
    entities.extend(_dxf_circle("CUSTOM_POCKET", 18.0, 22.0, 3.0))
    # Unmapped layer should be skipped with a warning
    entities.extend(_dxf_circle("DIMENSIONS", 1.0, 1.0, 0.5))

    dxf_path = tmp_path / "enclosure.dxf"
    dxf_path.write_text(_wrap_dxf(entities, insunits=4), encoding="utf-8")

    spec = load_mcad_constraints(
        dxf_path,
        layer_rules={
            "MECH_LID_RIB": ("enclosure_wall", "top", 0.0),
            "CUSTOM_POCKET": {"kind": "height_limit", "side": "top", "max_z_mm": 1.8, "clearance_mm": 0.2},
        },
    )

    by_layer = {z.source_layer: z for z in spec.zones}
    assert set(by_layer.keys()) == {
        "HEIGHT_2.5MM_TOP", "FIXTURE_BOT", "KEEPOUT_TOP", "ENCLOSURE_WALL", "MECH_LID_RIB", "CUSTOM_POCKET"
    }
    assert by_layer["HEIGHT_2.5MM_TOP"].kind == "height_limit"
    assert by_layer["HEIGHT_2.5MM_TOP"].side == "top"
    assert by_layer["HEIGHT_2.5MM_TOP"].max_z_mm == pytest.approx(2.5)
    assert by_layer["HEIGHT_2.5MM_TOP"].to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(100.0, rel=1e-3)

    assert by_layer["FIXTURE_BOT"].kind == "fixture_probe_keepout"
    assert by_layer["FIXTURE_BOT"].side == "bottom"
    assert by_layer["FIXTURE_BOT"].circle == pytest.approx([30.0, 12.0, 2.0])

    assert by_layer["KEEPOUT_TOP"].kind == "no_component"
    assert by_layer["KEEPOUT_TOP"].side == "top"
    assert by_layer["KEEPOUT_TOP"].max_z_mm == 0.0

    assert by_layer["ENCLOSURE_WALL"].kind == "enclosure_wall"
    assert by_layer["ENCLOSURE_WALL"].side == "both"
    assert by_layer["ENCLOSURE_WALL"].to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(40.0, rel=1e-3)

    assert by_layer["MECH_LID_RIB"].kind == "enclosure_wall"
    assert by_layer["MECH_LID_RIB"].side == "top"
    assert by_layer["CUSTOM_POCKET"].kind == "height_limit"
    assert by_layer["CUSTOM_POCKET"].max_z_mm == pytest.approx(1.8)
    assert by_layer["CUSTOM_POCKET"].clearance_mm == pytest.approx(0.2)
    assert any("DIMENSIONS" in w for w in spec.warnings)


def test_dxf_insunits_inches_to_mil_and_bulge_arc(tmp_path: Path) -> None:
    # $INSUNITS = 1 (inches): 1.0 in x 0.5 in rectangle -> 1000 mil x 500 mil
    # Plus a semicircular stadium shape via LWPOLYLINE bulge=1.0
    entities = (
        _dxf_lwpoly("HEIGHT_3.5MM_TOP", [(0.0, 0.0), (1.0, 0.0), (1.0, 0.5), (0.0, 0.5)])
        + _dxf_lwpoly("KEEPOUT_BOT", [(2.0, 0.0, 0.0), (3.0, 0.0, 1.0), (3.0, 1.0, 0.0), (2.0, 1.0, 1.0)])
    )
    dxf_path = tmp_path / "imperial_enclosure.dxf"
    dxf_path.write_text(_wrap_dxf(entities, insunits=1), encoding="utf-8")

    spec = load_mcad_constraints(dxf_path)
    assert len(spec.zones) == 2
    z_top, z_bot = spec.zones[0], spec.zones[1]
    assert z_top.units == "mil"
    assert z_top.kind == "height_limit" and z_top.side == "top" and z_top.max_z_mm == pytest.approx(3.5)
    assert z_top.bounds_mil() == pytest.approx((0.0, 0.0, 1000.0, 500.0), abs=0.5)

    assert z_bot.kind == "no_component" and z_bot.side == "bottom"
    # Stadium: 1000x1000 square + two r=500 semicircles -> total area = 1e6 + pi*500^2 ≈ 1,785,398 mil^2
    assert z_bot.to_geometry_mil().area == pytest.approx(1_000_000.0 + 3.14159265 * 500.0 * 500.0, rel=0.02)


def test_dxf_malformed_coordinates_skip_entity_and_load_valid_zones(tmp_path: Path) -> None:
    entities: list[str] = [
        # Malformed LWPOLYLINE with non-numeric coordinate 'BAD'
        "0", "LWPOLYLINE", "8", "KEEPOUT_TOP", "90", "3", "70", "1",
        "10", "BAD", "20", "0.0", "10", "10.0", "20", "0.0", "10", "10.0", "20", "5.0",
        # Malformed CIRCLE with non-numeric radius 'BAD'
        "0", "CIRCLE", "8", "FIXTURE_BOT", "10", "5.0", "20", "5.0", "40", "BAD",
        # Malformed classic POLYLINE + VERTEX('BAD') + SEQEND (must stay in sync for subsequent entities)
        "0", "POLYLINE", "8", "ENCLOSURE_WALL", "66", "1", "70", "1",
        "0", "VERTEX", "8", "ENCLOSURE_WALL", "10", "0.0", "20", "0.0",
        "0", "VERTEX", "8", "ENCLOSURE_WALL", "10", "BAD", "20", "4.0",
        "0", "VERTEX", "8", "ENCLOSURE_WALL", "10", "4.0", "20", "4.0",
        "0", "SEQEND",
        # Malformed LINE & ARC
        "0", "LINE", "8", "NO_COPPER_TOP", "10", "0.0", "20", "0.0", "11", "BAD", "21", "5.0",
        "0", "ARC", "8", "NO_VIA", "10", "0.0", "20", "0.0", "40", "2.0", "50", "BAD", "51", "90.0",
        # Valid zones before/after malformed entities must still load cleanly
        *_dxf_lwpoly("HEIGHT_2.5MM_TOP", [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (0.0, 5.0)], closed=True),
        *_dxf_circle("FIXTURE_BOT", 20.0, 10.0, 2.5),
    ]
    dxf_path = tmp_path / "malformed_coords.dxf"
    dxf_path.write_text(_wrap_dxf(entities, insunits=4), encoding="utf-8")

    spec = load_mcad_constraints(dxf_path)
    by_layer = {z.source_layer: z for z in spec.zones}
    assert set(by_layer.keys()) == {"HEIGHT_2.5MM_TOP", "FIXTURE_BOT"}
    assert by_layer["HEIGHT_2.5MM_TOP"].to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(50.0, rel=1e-3)
    assert by_layer["FIXTURE_BOT"].circle == pytest.approx([20.0, 10.0, 2.5])

    for etype, layer in (
        ("LWPOLYLINE", "KEEPOUT_TOP"),
        ("CIRCLE", "FIXTURE_BOT"),
        ("POLYLINE", "ENCLOSURE_WALL"),
        ("LINE", "NO_COPPER_TOP"),
        ("ARC", "NO_VIA"),
    ):
        assert any(etype in w and layer in w and "malformed" in w.lower() for w in spec.warnings), (
            f"Expected malformed warning for {etype} on {layer}; got {spec.warnings}"
        )


def test_dxf_degenerate_collinear_lwpolyline_skips_with_warning(tmp_path: Path) -> None:
    entities = (
        # Closed 3-vertex collinear LWPOLYLINE (zero area)
        _dxf_lwpoly("KEEPOUT_TOP", [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)], closed=True)
        # Geometrically closed (first==last) collinear LWPOLYLINE
        + _dxf_lwpoly("ENCLOSURE_WALL", [(0.0, 2.0), (4.0, 2.0), (8.0, 2.0), (0.0, 2.0)], closed=False)
        # Valid rectangle on KEEPOUT_TOP must still load cleanly with base name
        + _dxf_lwpoly("KEEPOUT_TOP", [(20.0, 0.0), (30.0, 0.0), (30.0, 5.0), (20.0, 5.0)], closed=True)
    )
    dxf_path = tmp_path / "collinear_poly.dxf"
    dxf_path.write_text(_wrap_dxf(entities, insunits=4), encoding="utf-8")

    spec = load_mcad_constraints(dxf_path)
    assert len(spec.zones) == 1
    assert spec.zones[0].source_layer == "KEEPOUT_TOP"
    assert spec.zones[0].name == "KEEPOUT_TOP"
    assert spec.zones[0].to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(50.0, rel=1e-3)
    assert any("KEEPOUT_TOP" in w and ("invalid" in w.lower() or "degenerat" in w.lower()) for w in spec.warnings)
    assert any("ENCLOSURE_WALL" in w and ("invalid" in w.lower() or "degenerat" in w.lower()) for w in spec.warnings)


def test_dxf_open_lwpolyline_not_force_closed_and_halves_polygonize_cleanly(tmp_path: Path) -> None:
    entities = (
        # Single open (unflagged, unclosed) 3-vertex LWPOLYLINE -> MUST NOT force-close into a triangle!
        _dxf_lwpoly("KEEPOUT_TOP", [(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)], closed=False)
        # Two open LWPOLYLINE halves forming a closed 10x6 rectangle -> MUST polygonize cleanly via line_segs!
        + _dxf_lwpoly("ENCLOSURE_WALL", [(20.0, 0.0), (30.0, 0.0), (30.0, 6.0)], closed=False)
        + _dxf_lwpoly("ENCLOSURE_WALL", [(30.0, 6.0), (20.0, 6.0), (20.0, 0.0)], closed=False)
        # Closed rectangle from two open halves PLUS a dangling open LWPOLYLINE on the same layer
        + _dxf_lwpoly("HEIGHT_3.0MM_TOP", [(40.0, 0.0), (48.0, 0.0), (48.0, 4.0)], closed=False)
        + _dxf_lwpoly("HEIGHT_3.0MM_TOP", [(48.0, 4.0), (40.0, 4.0), (40.0, 0.0)], closed=False)
        + _dxf_lwpoly("HEIGHT_3.0MM_TOP", [(60.0, 0.0), (65.0, 0.0), (65.0, 3.0)], closed=False)
    )
    dxf_path = tmp_path / "open_lwpolylines.dxf"
    dxf_path.write_text(_wrap_dxf(entities, insunits=4), encoding="utf-8")

    spec = load_mcad_constraints(dxf_path)
    by_layer = {z.source_layer: z for z in spec.zones}

    # Open 3-vertex LWPOLYLINE on KEEPOUT_TOP must NOT produce a triangle zone
    assert "KEEPOUT_TOP" not in by_layer
    assert any("KEEPOUT_TOP" in w and "no closed polygon" in w.lower() for w in spec.warnings)

    # Two open halves on ENCLOSURE_WALL polygonize into a single 10x6 = 60 mm^2 rectangle with zero warnings
    assert "ENCLOSURE_WALL" in by_layer
    assert by_layer["ENCLOSURE_WALL"].kind == "enclosure_wall"
    assert by_layer["ENCLOSURE_WALL"].to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(60.0, rel=1e-3)
    assert not any("ENCLOSURE_WALL" in w for w in spec.warnings)

    # Closed rectangle on HEIGHT_3.0MM_TOP (8x4 = 32 mm^2) loads AND dangling open polyline emits warning
    assert "HEIGHT_3.0MM_TOP" in by_layer
    assert by_layer["HEIGHT_3.0MM_TOP"].to_geometry_mil().area * (MIL_TO_MM ** 2) == pytest.approx(32.0, rel=1e-3)
    assert any("HEIGHT_3.0MM_TOP" in w and "dangling" in w.lower() for w in spec.warnings)


# ---------------------------------------------------------------------------
# 3. Exact Collision Detection & Side Isolation on Synthetic PCB
# ---------------------------------------------------------------------------


def test_audit_all_five_mcad_issue_codes_and_side_isolation(tmp_path: Path) -> None:
    recs = _base_pcb_header(2000.0, 1500.0)
    t = 20
    # C_WALL (top, 0603) inside top-only enclosure_wall [100..300, 100..300] mil -> MCAD_ENCLOSURE_COLLISION
    t = _add_comp(recs, t, "c_wall", "C1", 200.0, 200.0, {"DeviceName": "0603_100nF", "Package": "0603"},
                  [("1", "3V3", -30.0, 0.0, 30.0, 34.0), ("2", "GND", 30.0, 0.0, 30.0, 34.0)], layer=1)
    # R_BOT_SAFE (bottom, 0603) at the EXACT SAME XY (200, 200) -> MUST NOT trigger top-only enclosure_wall!
    t = _add_comp(recs, t, "r_bot_safe", "R_BOT", 200.0, 200.0, {"DeviceName": "0603_10k", "Package": "0603"},
                  [("1", "SIG1", -30.0, 0.0, 30.0, 34.0), ("2", "GND", 30.0, 0.0, 30.0, 34.0)], layer=2)
    # C_TALL (top, 7.8 mm electrolytic) in height_limit (max_z=2.5 mm) at (600, 200) -> MCAD_ZONE_HEIGHT_EXCEEDED
    t = _add_comp(recs, t, "c_tall", "C_ELEC", 600.0, 200.0, {"DeviceName": "100uF_6.3x7.7", "Height": "6.5mm"},
                  [("1", "5V", -80.0, 0.0, 60.0, 60.0), ("2", "GND", 80.0, 0.0, 60.0, 60.0)], layer=1)
    # R_LOW (top, 0.6 mm) in same height_limit (max_z=2.5 mm) at (700, 200) -> ALLOWED (no height violation!)
    t = _add_comp(recs, t, "r_low", "R_LOW", 700.0, 200.0, {"DeviceName": "0603_1k", "Height": "0.6mm"},
                  [("1", "5V", -25.0, 0.0, 25.0, 30.0), ("2", "GND", 25.0, 0.0, 25.0, 30.0)], layer=1)
    # R_DNP (top) inside enclosure_wall, marked DNP -> MUST BE IGNORED
    t = _add_comp(recs, t, "r_dnp", "R_DNP", 250.0, 250.0, {"DeviceName": "0603_DNP", "Value": "DNP", "Add into BOM": "no"},
                  [("1", "N1", -25.0, 0.0, 25.0, 30.0), ("2", "N2", 25.0, 0.0, 25.0, 30.0)], layer=1)
    # U_FIX (bottom) inside bottom fixture_probe_keepout circle at (1100, 300) -> MCAD_FIXTURE_PROBE_INTERFERENCE (CRITICAL)
    t = _add_comp(recs, t, "u_fix", "U_BOT", 1100.0, 300.0, {"DeviceName": "SOT-23_REG", "Package": "SOT-23"},
                  [("1", "3V3", -35.0, -30.0, 25.0, 25.0), ("2", "GND", 35.0, -30.0, 25.0, 25.0), ("3", "OUT", 0.0, 35.0, 25.0, 25.0)], layer=2)
    # R_TOP_OVER_FIX (top) directly above bottom fixture circle (1100, 300) -> side-isolated, MUST NOT trigger bottom fixture!
    t = _add_comp(recs, t, "r_top_fix", "R_TOP", 1100.0, 300.0, {"DeviceName": "0402_10k", "Package": "0402"},
                  [("1", "3V3", -20.0, 0.0, 20.0, 20.0), ("2", "GND", 20.0, 0.0, 20.0, 20.0)], layer=1)

    # Vias: one in no_via zone (1500, 300), one in fixture_probe_keepout (1140, 300), one safe (1800, 1200)
    recs.append(_rec("VIA", "v_bad", t, {"netName": "GND", "centerX": 1500.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    t += 1
    recs.append(_rec("VIA", "v_fix", t, {"netName": "3V3", "centerX": 1140.0, "centerY": 300.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    t += 1
    recs.append(_rec("VIA", "v_ok", t, {"netName": "GND", "centerX": 1800.0, "centerY": 1200.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    t += 1

    # Copper tracks: top track crossing top-only no_copper [100..400, 900..1100], bottom track at same XY (MUST NOT flag!)
    recs.append(_rec("LINE", "tr_bad_top", t, {"layerId": 1, "netName": "RF_SIG", "startX": 120.0, "startY": 1000.0, "endX": 380.0, "endY": 1000.0, "width": 10.0}))
    t += 1
    recs.append(_rec("LINE", "tr_ok_bot", t, {"layerId": 2, "netName": "LOW_SIG", "startX": 120.0, "startY": 1000.0, "endX": 380.0, "endY": 1000.0, "width": 10.0}))
    t += 1
    # Top pad inside top-only no_copper zone
    t = _add_comp(recs, t, "tp_cu", "TP1", 250.0, 950.0, {"DeviceName": "TestPad", "Height": "0.1mm"},
                  [("1", "RF_SIG", 0.0, 0.0, 40.0, 40.0)], layer=1)

    pcb_path = _write_pcb(tmp_path / "synthetic_mcad.epcb2", recs)
    doc = parse_epcb2(pcb_path)

    spec = {
        "units": "mil",
        "enclosure_max_top_z_mm": 10.0,
        "enclosure_max_bottom_z_mm": 3.0,
        "zones": [
            {"name": "top_wall", "kind": "enclosure_wall", "side": "top", "rect": [100, 100, 300, 300]},
            {"name": "low_lid", "kind": "height_limit", "side": "top", "rect": [500, 100, 800, 300], "max_z_mm": 2.5},
            {"name": "ict_bot_probe", "kind": "fixture_probe_keepout", "side": "bottom", "circle": [1100, 300, 80]},
            {"name": "mech_boss_novia", "kind": "no_via", "side": "both", "circle": [1500, 300, 50]},
            {"name": "rf_slot_nocu", "kind": "no_copper", "side": "top", "rect": [100, 900, 400, 1100]},
        ],
    }

    res = audit_mcad_keepout_constraints(doc, spec)
    assert res["ok"] is True
    assert res["passed"] is False
    assert res["zones_evaluated"] == 5

    # Verify JSON serializability and ThermalMcadIssue round-trip compatibility
    json.dumps(res)
    reconstructed = [ThermalMcadIssue(**iss) for iss in res["issues"]]
    assert len(reconstructed) == len(res["issues"])

    by_code: dict[str, list[dict[str, Any]]] = {}
    for iss in res["issues"]:
        by_code.setdefault(iss["code"], []).append(iss)

    # 1. MCAD_ENCLOSURE_COLLISION: C1 flagged, R_BOT (bottom) & R_DNP (DNP) NOT flagged
    wall_des = {d for iss in by_code.get("MCAD_ENCLOSURE_COLLISION", []) for d in iss["designators"]}
    assert wall_des == {"C1"}

    # 2. MCAD_ZONE_HEIGHT_EXCEEDED: C_ELEC (6.5mm > 2.5mm) flagged, R_LOW (0.6mm <= 2.5mm) NOT flagged
    z_des = {d for iss in by_code.get("MCAD_ZONE_HEIGHT_EXCEEDED", []) for d in iss["designators"]}
    assert z_des == {"C_ELEC"}

    # 3. MCAD_FIXTURE_PROBE_INTERFERENCE: U_BOT (CRITICAL) + via v_fix (WARNING); R_TOP (top) NOT flagged!
    fix_issues = by_code.get("MCAD_FIXTURE_PROBE_INTERFERENCE", [])
    fix_comp_des = {d for iss in fix_issues for d in iss["designators"]}
    assert fix_comp_des == {"U_BOT"}
    assert any(iss["severity"] == "CRITICAL" and "U_BOT" in iss["designators"] for iss in fix_issues)
    assert any(iss["severity"] == "WARNING" and iss["metrics"].get("via_id") == "v_fix" for iss in fix_issues)

    # 4. MCAD_VIA_IN_KEEPOUT: v_bad flagged, v_ok NOT flagged
    via_ids = {iss["metrics"].get("via_id") for iss in by_code.get("MCAD_VIA_IN_KEEPOUT", [])}
    assert via_ids == {"v_bad"}

    # 5. MCAD_COPPER_IN_KEEPOUT: tr_bad_top + TP1.1 pad flagged; tr_ok_bot (bottom) NOT flagged!
    cu_prims = {iss["metrics"].get("primitive_id") for iss in by_code.get("MCAD_COPPER_IN_KEEPOUT", [])}
    assert "tr_bad_top" in cu_prims
    assert "TP1.1" in cu_prims
    assert "tr_ok_bot" not in cu_prims

    # Also test global enclosure ceiling + z_profiles override
    res_tight_global = audit_mcad_keepout_constraints(
        doc,
        {"enclosure_max_top_z_mm": 4.0, "zones": []},
        z_profiles=[{"comp_id": "r_low", "designator": "R_LOW", "z_height_mm": 5.2, "package_tag": "CustomTall"}],
    )
    assert res_tight_global["passed"] is False
    over_des = {d for iss in res_tight_global["issues"] if iss["code"] == "MCAD_ZONE_HEIGHT_EXCEEDED" for d in iss["designators"]}
    assert {"C_ELEC", "R_LOW"} <= over_des


# ---------------------------------------------------------------------------
# 4. Placement & Routing Guards (`build_mcad_blocked_geometry` & `check_candidate_placement_against_mcad`)
# ---------------------------------------------------------------------------


def test_placement_and_routing_guards_respect_height_side_and_feature_kind() -> None:
    spec = load_mcad_constraints({
        "enclosure_max_top_z_mm": 8.0,
        "enclosure_max_bottom_z_mm": 2.0,
        "zones": [
            {"name": "lid_2mm", "kind": "height_limit", "side": "top", "units": "mm", "rect": [10.0, 10.0, 20.0, 20.0], "max_z_mm": 2.0},
            {"name": "wall_edge", "kind": "enclosure_wall", "side": "top", "units": "mm", "rect": [0.0, 0.0, 3.0, 20.0]},
            {"name": "via_ko", "kind": "no_via", "side": "both", "units": "mm", "rect": [25.0, 10.0, 30.0, 15.0]},
            {"name": "cu_ko_top", "kind": "no_copper", "side": "top", "units": "mm", "rect": [32.0, 10.0, 38.0, 15.0]},
        ],
    })

    # Candidate 0603 resistor (0.6 mm) and tall electrolytic cap (6.5 mm) placed inside lid_2mm (15, 15) mm
    cx_mil, cy_mil = 15.0 * MM_TO_MIL, 15.0 * MM_TO_MIL
    cand_0603 = box(cx_mil - 32.0, cy_mil - 16.0, cx_mil + 32.0, cy_mil + 16.0)
    cand_cap = box(cx_mil - 120.0, cy_mil - 120.0, cx_mil + 120.0, cy_mil + 120.0)

    # Low 0.6 mm resistor ALLOWED under 2.0 mm ceiling
    blk_low = build_mcad_blocked_geometry(spec, side="top", for_kind="component", candidate_height_mm=0.6)
    assert not blk_low.intersects(cand_0603)
    ok_low, reasons_low = check_candidate_placement_against_mcad(cand_0603, side="top", height_mm=0.6, constraints=spec)
    assert ok_low is True and reasons_low == []

    # Tall 6.5 mm electrolytic cap REJECTED under 2.0 mm ceiling
    blk_tall = build_mcad_blocked_geometry(spec, side="top", for_kind="component", candidate_height_mm=6.5)
    assert blk_tall.intersects(cand_cap)
    ok_tall, reasons_tall = check_candidate_placement_against_mcad(cand_cap, side="top", height_mm=6.5, constraints=spec)
    assert ok_tall is False
    assert any("MCAD_ZONE_HEIGHT_EXCEEDED" in r and "lid_2mm" in r for r in reasons_tall)

    # Side isolation: top-only 2.0 mm lid does NOT block a bottom 1.5 mm part (within global bottom 2.0 mm)
    ok_bot, reasons_bot = check_candidate_placement_against_mcad(cand_cap, side="bottom", height_mm=1.5, constraints=spec)
    assert ok_bot is True and reasons_bot == []

    # Global ceiling check: 9.0 mm top part anywhere on board rejected
    far_poly = box(2000.0, 2000.0, 2050.0, 2050.0)
    ok_glob, reasons_glob = check_candidate_placement_against_mcad(far_poly, side="top", height_mm=9.0, constraints=spec)
    assert ok_glob is False and any("global top enclosure ceiling" in r for r in reasons_glob)

    # Feature-kind routing masks: via vs copper
    via_pt = box(27.0 * MM_TO_MIL, 12.0 * MM_TO_MIL, 28.0 * MM_TO_MIL, 13.0 * MM_TO_MIL)
    cu_pt = box(34.0 * MM_TO_MIL, 12.0 * MM_TO_MIL, 35.0 * MM_TO_MIL, 13.0 * MM_TO_MIL)
    blk_via = build_mcad_blocked_geometry(spec, side="top", for_kind="via")
    assert blk_via.intersects(via_pt) and blk_via.intersects(cu_pt) and not blk_via.intersects(cand_0603)

    blk_cu_top = build_mcad_blocked_geometry(spec, side="top", for_kind="copper")
    blk_cu_bot = build_mcad_blocked_geometry(spec, side="bottom", for_kind="copper")
    assert blk_cu_top.intersects(cu_pt) and not blk_cu_top.intersects(via_pt)
    assert blk_cu_bot.is_empty


# ---------------------------------------------------------------------------
# 5. Real Read-Only PCB Test (`PCB1.epcb2`) & Code-Health Line Count Guard
# ---------------------------------------------------------------------------


@pytest.mark.skipif(not CASE5_PCB.is_file(), reason="Real PCB1.epcb2 fixture not present")
def test_real_pcb1_readonly_with_synthetic_enclosure_json(tmp_path: Path) -> None:
    doc = parse_epcb2(CASE5_PCB)
    z_profiles, _ = audit_z_height_limits(doc)
    assert len(z_profiles) > 0

    # On PCB1.epcb2 (40.64 x 25.4 mm):
    # - U1 (ESP32-WROOM, Z=3.2 mm) sits around (361, 380) mil ≈ (9.17, 9.65) mm
    # - U2 (SOT-223 LDO, Z=1.8 mm) sits around (620, 120) mil ≈ (15.75, 3.05) mm
    # - DC1 sits around (120, 140) mil ≈ (3.05, 3.56) mm
    enclosure_json = tmp_path / "pcb1_enclosure.json"
    enclosure_json.write_text(
        json.dumps({
            "name": "pcb1_slim_enclosure",
            "enclosure_max_top_z_mm": 5.0,
            "zones": [
                {"name": "u1_low_roof", "kind": "height_limit", "side": "top", "units": "mm", "rect": [5.0, 6.0, 14.0, 14.0], "max_z_mm": 2.5},
                {"name": "u2_ok_roof", "kind": "height_limit", "side": "top", "units": "mm", "rect": [14.0, 1.0, 18.0, 5.0], "max_z_mm": 2.5},
                {"name": "dc_wall_clip", "kind": "enclosure_wall", "side": "top", "units": "mm", "rect": [1.0, 1.0, 5.0, 5.5]},
                {"name": "empty_corner_wall", "kind": "enclosure_wall", "side": "both", "units": "mm", "rect": [37.5, 22.5, 40.5, 25.2]},
            ],
        }),
        encoding="utf-8",
    )

    res = audit_mcad_keepout_constraints(doc, enclosure_json, z_profiles=z_profiles)
    assert res["ok"] is True
    assert res["passed"] is False
    assert res["zones_evaluated"] == 4

    height_hits = [iss for iss in res["issues"] if iss["code"] == "MCAD_ZONE_HEIGHT_EXCEEDED"]
    wall_hits = [iss for iss in res["issues"] if iss["code"] == "MCAD_ENCLOSURE_COLLISION"]

    assert any("U1" in iss["designators"] and iss["metrics"]["zone"] == "u1_low_roof" for iss in height_hits)
    assert not any("U2" in iss["designators"] for iss in height_hits)
    assert any("DC1" in iss["designators"] and iss["metrics"]["zone"] == "dc_wall_clip" for iss in wall_hits)
    assert not any(iss["metrics"]["zone"] == "empty_corner_wall" for iss in wall_hits)


def test_dxf_end_to_end_audit_heatsink_arc_clearance_and_via_keepouts(tmp_path: Path) -> None:
    recs = _base_pcb_header(2000.0, 1500.0)
    t = 20
    # Tall component inside DXF HEATSINK_3.0MM_TOP zone (x=10..20 mm, y=10..20 mm -> 393.7..787.4 mil)
    t = _add_comp(recs, t, "u_hs", "U_HS", 550.0, 550.0, {"DeviceName": "TallInductor", "Height": "4.2mm"},
                  [("1", "SW", -40.0, 0.0, 35.0, 35.0), ("2", "VOUT", 40.0, 0.0, 35.0, 35.0)], layer=1)
    # Component sitting ONLY in the clearance collar of a bottom fixture probe keepout -> WARNING
    # Probe circle at (1000, 1000) mil, r=50 mil, clearance=1.5 mm (~59 mil) -> outer r ~109 mil
    t = _add_comp(recs, t, "r_clr", "R_CLR", 1090.0, 1000.0, {"DeviceName": "0402_10k", "Package": "0402"},
                  [("1", "N1", -12.0, 0.0, 15.0, 15.0), ("2", "N2", 12.0, 0.0, 15.0, 15.0)], layer=2)
    # Via inside enclosure_wall & via inside no_copper
    recs.append(_rec("VIA", "v_wall", t, {"netName": "GND", "centerX": 100.0, "centerY": 100.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    t += 1
    # Copper ARC track crossing D-shaped no_copper zone centered at (30 mm, 20 mm) ≈ (1181, 787) mil
    recs.append(_rec("ARC", "arc_bad", t, {
        "layerId": 1, "netName": "RF_ARC", "startX": 1150.0, "startY": 720.0,
        "endX": 1240.0, "endY": 850.0, "angle": 45.0, "width": 10.0,
    }))
    doc = parse_epcb2(_write_pcb(tmp_path / "edge_cases.epcb2", recs))

    # DXF with HEATSINK_3.0MM_TOP, ENCLOSURE_WALL, and D-shaped NO_COPPER_TOP (LINE + ARC loop)
    entities = (
        _dxf_lwpoly("HEATSINK_3.0MM_TOP", [(10.0, 10.0), (20.0, 10.0), (20.0, 20.0), (10.0, 20.0)])
        + _dxf_circle("ENCLOSURE_WALL", 2.54, 2.54, 2.0)  # (100, 100) mil
        + ["0", "ARC", "8", "NO_COPPER_TOP", "10", "30.0", "20", "20.0", "40", "4.0", "50", "270.0", "51", "90.0"]
        + _dxf_line("NO_COPPER_TOP", 30.0, 24.0, 30.0, 16.0)
    )
    dxf_file = tmp_path / "heatsink_and_arc.dxf"
    dxf_file.write_text(_wrap_dxf(entities, insunits=4), encoding="utf-8")

    # End-to-end audit directly from .dxf path
    res_dxf = audit_mcad_keepout_constraints(doc, dxf_file)
    assert res_dxf["ok"] is True and res_dxf["passed"] is False
    codes = {iss["code"] for iss in res_dxf["issues"]}
    assert {"MCAD_ZONE_HEIGHT_EXCEEDED", "MCAD_VIA_IN_KEEPOUT", "MCAD_COPPER_IN_KEEPOUT"} <= codes
    assert any(iss["metrics"].get("zone_kind") == "heatsink_envelope" and "U_HS" in iss["designators"] for iss in res_dxf["issues"])
    assert any(iss["metrics"].get("feature_type") == "arc" and iss["metrics"].get("primitive_id") == "arc_bad" for iss in res_dxf["issues"])
    assert any(iss["code"] == "MCAD_VIA_IN_KEEPOUT" and iss["metrics"].get("via_id") == "v_wall" for iss in res_dxf["issues"])

    # Clearance-collar-only fixture overlap -> WARNING (passed remains True with 0 CRITICAL)
    res_clr = audit_mcad_keepout_constraints(doc, {
        "units": "mil",
        "zones": [{"name": "probe_p1", "kind": "fixture_probe_keepout", "side": "bottom", "circle": [1000, 1000, 50], "clearance_mm": 1.5}],
    })
    assert res_clr["passed"] is True
    assert res_clr["critical_count"] == 0
    assert res_clr["warning_count"] == 1
    assert res_clr["issues"][0]["code"] == "MCAD_FIXTURE_PROBE_INTERFERENCE"
    assert res_clr["issues"][0]["metrics"]["core_overlap"] is False


def test_mcad_keepout_module_line_count_under_700() -> None:
    line_count = len(MCAD_MODULE_PATH.read_text(encoding="utf-8").splitlines())
    assert line_count <= 700, f"mcad_keepout.py has {line_count} lines (strict limit <= 700)"
