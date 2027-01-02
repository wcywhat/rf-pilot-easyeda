"""Tests for PathFinder Negotiated Congestion Multi-Net Rip-up & Reroute Router (v4.6)."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, box as shapely_box

from rf_pilot.engine.router_astar import _AStarCoreRouter
from rf_pilot.engine.router_pathfinder import (
    PathFinderNetSpec,
    PathFinderRouter,
    route_congested_nets_pathfinder,
)
from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    via_to_geometry,
)
from rf_pilot.eprj3.parser import (
    LayerInfo,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    ViaPrimitive,
)


def _make_blank_2layer_doc(width_mil: float = 1000.0, height_mil: float = 600.0) -> tuple[PcbDocument, SafeEpcb2Patcher]:
    """Create a clean in-memory 2-layer EasyEDA V3 PcbDocument + SafeEpcb2Patcher."""
    doc = PcbDocument(
        source_path=Path("synthetic_pathfinder.epcb2"),
        doc_uuid="pf-test-uuid-0001",
        client="pytest",
        max_ticket=100,
        pcb_block_end_line=10,
        layers={
            1: LayerInfo(1, "TOP", "TopLayer", True, 1),
            2: LayerInfo(2, "BOTTOM", "BottomLayer", True, 2),
        },
    )
    patcher = SafeEpcb2Patcher(doc)
    patcher.set_board_outline_rect(0.0, 0.0, width_mil, height_mil, corner_radius_mil=0.0)
    return doc, patcher


def _add_pad(
    doc: PcbDocument,
    pad_id: str,
    net: str,
    x: float,
    y: float,
    layer_id: int = 1,
    w: float = 20.0,
    h: float = 20.0,
) -> PadPrimitive:
    pad = PadPrimitive(
        id=pad_id,
        ticket=10,
        net_name=net,
        layer_id=layer_id,
        num=pad_id,
        center_x=x,
        center_y=y,
        pad_angle=0.0,
        default_pad={"shape": "RECT", "width": w, "height": h},
        hole={"width": 12.0, "height": 12.0} if layer_id == 12 else None,
    )
    doc.pads[pad_id] = pad
    return pad


def _assert_zero_geometric_violations(
    doc: PcbDocument,
    net_results: list[dict[str, Any]],
    min_clearance_mil: float,
    *,
    extra_protected_nets: set[str] | None = None,
) -> None:
    """Independent Shapely geometric DRC checking pairwise net-to-net, keepout, pad, and locked copper clearance."""
    tol = 0.15
    routed_nets_u = {nr["net"].strip().upper() for nr in net_results}
    curves_by_net: dict[str, list[tuple[int, LineString, float]]] = {}
    vias_by_net: dict[str, list[tuple[Point, float]]] = {}

    for nr in net_results:
        assert nr["routed"] is True, f"Net {nr['net']} not routed"
        curves: list[tuple[int, LineString, float]] = []
        for s in nr["segments"]:
            curves.append(
                (int(s["layer"]), LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]), float(s["width_mil"]))
            )
        for a in nr.get("arcs") or []:
            from rf_pilot.eprj3.parser import ArcPrimitive

            ap = ArcPrimitive(
                "chk", 0, nr["net"], int(a["layer"]),
                float(a["start_x"]), float(a["start_y"]),
                float(a["end_x"]), float(a["end_y"]),
                float(a["angle"]), float(a["width_mil"]),
            )
            curves.append((int(a["layer"]), arc_to_linestring(ap, segments=20), float(a["width_mil"])))
        curves_by_net[nr["net"]] = curves
        vias_by_net[nr["net"]] = [(Point(v["x"], v["y"]), float(v["diameter_mil"])) for v in nr["vias"]]

    # 1. Pairwise net-to-net clearances (curves & vias)
    names = [nr["net"] for nr in net_results]
    for i in range(len(names)):
        na = names[i]
        for j in range(i + 1, len(names)):
            nb = names[j]
            for la, lsa, wa in curves_by_net[na]:
                for lb, lsb, wb in curves_by_net[nb]:
                    if la == lb:
                        gap = float(lsa.distance(lsb)) - 0.5 * (wa + wb)
                        assert gap >= min_clearance_mil - tol, (
                            f"Short/clearance violation {na} vs {nb} on L{la}: gap={gap:.3f} < {min_clearance_mil}"
                        )
            for vp, vd in vias_by_net[na]:
                for lb, lsb, wb in curves_by_net[nb]:
                    gap = float(vp.distance(lsb)) - 0.5 * (vd + wb)
                    assert gap >= min_clearance_mil - tol, (
                        f"Via-to-trace violation {na} via vs {nb} L{lb}: gap={gap:.3f} < {min_clearance_mil}"
                    )
            for vp, vd in vias_by_net[nb]:
                for la, lsa, wa in curves_by_net[na]:
                    gap = float(vp.distance(lsa)) - 0.5 * (vd + wa)
                    assert gap >= min_clearance_mil - tol, (
                        f"Via-to-trace violation {nb} via vs {na} L{la}: gap={gap:.3f} < {min_clearance_mil}"
                    )
            for vpa, vda in vias_by_net[na]:
                for vpb, vdb in vias_by_net[nb]:
                    gap = float(vpa.distance(vpb)) - 0.5 * (vda + vdb)
                    assert gap >= min_clearance_mil - tol, (
                        f"Via-to-via violation {na} vs {nb}: gap={gap:.3f} < {min_clearance_mil}"
                    )

    # 2. Clearance against PROHIBIT keepouts & foreign pads
    keepouts = [
        (rg.layer_id, parse_complex_polygon(rg.path))
        for rg in doc.regions.values()
        if rg.prohibits_tracks
    ]
    for nr in net_results:
        nu = nr["net"].strip().upper()
        for lid, ls, w in curves_by_net[nr["net"]]:
            for klid, kg in keepouts:
                if kg is not None and not kg.is_empty and klid in (lid, 0, 12):
                    gap = float(ls.distance(kg)) - 0.5 * w
                    assert gap >= min_clearance_mil - tol, (
                        f"{nr['net']} L{lid} violates PROHIBIT keepout: gap={gap:.3f} < {min_clearance_mil}"
                    )
            for pad in doc.pads.values():
                if pad.net_name.strip().upper() != nu and pad.layer_id in (lid, 12):
                    gap = float(ls.distance(pad_to_geometry(pad))) - 0.5 * w
                    assert gap >= min_clearance_mil - tol, (
                        f"{nr['net']} L{lid} violates foreign pad {pad.id} ({pad.net_name}): gap={gap:.3f}"
                    )

    # 3. Protected foreign copper (e.g. locked RF_50R tracks & vias)
    prot_u = {n.strip().upper() for n in (extra_protected_nets or set())}
    if prot_u:
        for nr in net_results:
            if nr["net"].strip().upper() in prot_u:
                continue
            for lid, ls, w in curves_by_net[nr["net"]]:
                for ln in doc.lines.values():
                    if ln.net_name.strip().upper() in prot_u and ln.layer_id == lid:
                        gap = float(ls.distance(line_to_geometry(ln))) - 0.5 * w
                        assert gap >= min_clearance_mil - tol, (
                            f"{nr['net']} violates protected {ln.net_name} line {ln.id}: gap={gap:.3f}"
                        )
                for via in doc.vias.values():
                    if via.net_name.strip().upper() in prot_u and via.net_name.strip().upper() not in routed_nets_u:
                        gap = float(ls.distance(via_to_geometry(via))) - 0.5 * w
                        assert gap >= min_clearance_mil - tol, (
                            f"{nr['net']} violates protected {via.net_name} via {via.id}: gap={gap:.3f}"
                        )
            for vp, vd in vias_by_net[nr["net"]]:
                for ln in doc.lines.values():
                    if ln.net_name.strip().upper() in prot_u:
                        gap = float(vp.distance(line_to_geometry(ln))) - 0.5 * vd
                        assert gap >= min_clearance_mil - tol, (
                            f"{nr['net']} via violates protected {ln.net_name} line {ln.id}: gap={gap:.3f}"
                        )


def _assert_net_terminals_connected(
    nr: dict[str, Any],
    terminals: list[tuple[float, float, int]],
) -> None:
    """Verify all terminals of a multi-terminal net belong to one connected copper graph."""
    if len(terminals) < 2:
        return
    nodes: list[tuple[str, Any, set[int]]] = []
    for tx, ty, tlid in terminals:
        layers = {1, 2} if tlid == 12 else {tlid}
        nodes.append(("T", Point(tx, ty).buffer(4.0), layers))
    for s in nr["segments"]:
        nodes.append(
            ("S", LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]).buffer(float(s["width_mil"]) * 0.5), {int(s["layer"])})
        )
    for a in nr.get("arcs") or []:
        from rf_pilot.eprj3.parser import ArcPrimitive

        ap = ArcPrimitive(
            "c", 0, nr["net"], int(a["layer"]),
            float(a["start_x"]), float(a["start_y"]),
            float(a["end_x"]), float(a["end_y"]),
            float(a["angle"]), float(a["width_mil"]),
        )
        nodes.append(("A", arc_to_linestring(ap, segments=16).buffer(float(a["width_mil"]) * 0.5), {int(a["layer"])}))
    for v in nr["vias"]:
        nodes.append(("V", Point(v["x"], v["y"]).buffer(float(v["diameter_mil"]) * 0.5), {1, 2}))

    parent = list(range(len(nodes)))

    def _find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            if (nodes[i][2] & nodes[j][2]) and nodes[i][1].distance(nodes[j][1]) <= 1.0:
                ri, rj = _find(i), _find(j)
                if ri != rj:
                    parent[ri] = rj

    roots = {_find(i) for i in range(len(terminals))}
    assert len(roots) == 1, f"Net {nr['net']} has {len(roots)} disconnected terminal clusters!"


def test_crossing_bus_bottleneck_pathfinder_converges_and_commits() -> None:
    """Test 1: 6 inverted crossing nets through a narrow 100-mil PROHIBIT corridor on a 2-layer board.

    Proves PathFinder negotiated congestion solves a bottleneck where BOTH naive greedy A*
    and single-pass routing (max_iterations=0) fail!
    """
    y_positions = [120.0, 190.0, 260.0, 340.0, 410.0, 480.0]
    net_names = [f"SIG{i}" for i in range(6)]

    def _build_corridor_board() -> tuple[PcbDocument, SafeEpcb2Patcher]:
        d, p = _make_blank_2layer_doc(width_mil=1000.0, height_mil=600.0)
        # Two PROHIBIT walls at x in [420..580] leaving a tight 100-mil corridor y in [250..350]
        p.add_keepout_polygon(0, [(420, 0), (580, 0), (580, 250), (420, 250)], name="WALL_BOT", prohibit_types=["TRACK", "VIA"])
        p.add_keepout_polygon(0, [(420, 350), (580, 350), (580, 600), (420, 600)], name="WALL_TOP", prohibit_types=["TRACK", "VIA"])
        for i, net in enumerate(net_names):
            _add_pad(d, f"P_L_{i}", net, 140.0, y_positions[i], layer_id=1)
            _add_pad(d, f"P_R_{i}", net, 860.0, y_positions[5 - i], layer_id=1)
        return d, p

    # Prove naive sequential greedy A* gets boxed in and fails on this exact 100-mil corridor
    greedy_doc, greedy_patcher = _build_corridor_board()
    greedy_router = _AStarCoreRouter(greedy_doc, grid_mil=10.0, routing_layers=(1, 2), min_clearance_mil=6.0)
    greedy_ok = sum(
        1 for n in net_names
        if greedy_router.route_net_steiner(n, greedy_patcher, trace_width_mil=8.0, high_speed=False, add_hs_return_gnd_vias=False)["routed"]
    )
    assert greedy_ok < len(net_names), f"Expected naive greedy A* to fail on 100-mil bottleneck, routed {greedy_ok}/6"

    doc, patcher = _build_corridor_board()
    # Prove single-pass (max_iterations=0, no rip-up) leaves initial congestion conflicts
    no_ripup = route_congested_nets_pathfinder(
        doc,
        None,
        net_names,
        grid_mil=10.0,
        min_clearance_mil=6.0,
        routing_layers=(1, 2),
        max_iterations=0,
        commit=False,
    )
    assert no_ripup["congestion_history_summary"]["initial_overused_cells"] > 0
    assert no_ripup["converged"] is False

    # Now run full PathFinder negotiated congestion rip-up & reroute with commit=True
    pending_before = len(patcher._pending_lines)
    res = route_congested_nets_pathfinder(
        doc,
        patcher,
        net_names,
        grid_mil=10.0,
        min_clearance_mil=6.0,
        routing_layers=(1, 2),
        max_iterations=25,
        corner_style="chamfer_45",
        commit=True,
    )
    assert res["ok"] is True
    assert res["converged"] is True
    assert res["committed"] is True
    assert res["routed_count"] == 6
    assert res["failed_nets"] == []
    assert res["iterations_run"] >= 2
    assert res["total_vias"] > 0
    assert res["total_segments"] >= 6
    assert res["congestion_history_summary"]["final_overused_cells"] == 0
    assert res["congestion_history_summary"]["clearance_violations"] == 0
    assert res["congestion_history_summary"]["reroutes_total"] > 0

    # Verify independent exact Shapely clearance & connectivity across all 6 nets
    _assert_zero_geometric_violations(doc, res["net_results"], min_clearance_mil=6.0)
    for i, nr in enumerate(res["net_results"]):
        _assert_net_terminals_connected(nr, [(140.0, y_positions[i], 1), (860.0, y_positions[5 - i], 1)])
        assert len(nr["line_ids"]) == len(nr["segments"])
        assert len(nr["via_ids"]) == len(nr["vias"])

    # Verify clean commit into doc & SafeEpcb2Patcher
    assert len(doc.lines) == res["total_segments"]
    assert len(doc.vias) == res["total_vias"]
    assert len(patcher._pending_lines) > pending_before


def test_multiterminal_nets_and_locked_rf_protection() -> None:
    """Test 2: 3+ pad MST Steiner routing while strictly protecting locked RF_50R copper."""
    doc, patcher = _make_blank_2layer_doc(width_mil=900.0, height_mil=600.0)

    # Add existing locked RF_50R coplanar trace on Layer 1 right across the middle + a locked RF via
    rf_l1 = LinePrimitive("rf_l1", 20, "RF_50R", 1, 200.0, 300.0, 700.0, 300.0, width=16.0, locked=True)
    rf_l2 = LinePrimitive("rf_l2", 21, "RF_50R", 1, 450.0, 180.0, 450.0, 420.0, width=16.0, locked=True)
    rf_v1 = ViaPrimitive("rf_v1", 22, "RF_50R", 700.0, 300.0, hole_diameter=11.811, via_diameter=23.622, locked=True)
    doc.lines[rf_l1.id] = rf_l1
    doc.lines[rf_l2.id] = rf_l2
    doc.vias[rf_v1.id] = rf_v1

    # 3 multi-terminal nets (3 to 4 pads each, spanning across the locked RF_50R cross!)
    clk_terms = [(120.0, 140.0, 1), (450.0, 100.0, 1), (780.0, 140.0, 1), (450.0, 500.0, 1)]
    spi_terms = [(120.0, 460.0, 1), (340.0, 220.0, 1), (780.0, 460.0, 12)]  # includes TH pad layer 12
    en_terms = [(260.0, 480.0, 1), (600.0, 220.0, 1), (640.0, 480.0, 1)]

    for idx, (x, y, lid) in enumerate(clk_terms):
        _add_pad(doc, f"CLK_P{idx}", "CLK_BUS", x, y, layer_id=lid)
    for idx, (x, y, lid) in enumerate(spi_terms):
        _add_pad(doc, f"SPI_P{idx}", "SPI_MOSI", x, y, layer_id=lid)
    for idx, (x, y, lid) in enumerate(en_terms):
        _add_pad(doc, f"EN_P{idx}", "DATA_EN", x, y, layer_id=lid)

    res = route_congested_nets_pathfinder(
        doc,
        patcher,
        [
            {"net": "CLK_BUS", "width_mil": 10.0, "priority": 1},
            {"net": "SPI_MOSI", "width_mil": 8.0, "priority": 2},
            {"net": "DATA_EN", "width_mil": 8.0, "priority": 2},
        ],
        grid_mil=10.0,
        min_clearance_mil=6.0,
        routing_layers=(1, 2),
        max_iterations=25,
        commit=True,
    )
    assert res["ok"] is True
    assert res["converged"] is True
    assert res["routed_count"] == 3
    assert res["failed_nets"] == []

    # Locked RF_50R primitives must remain untouched
    assert doc.lines["rf_l1"] is rf_l1
    assert doc.lines["rf_l2"] is rf_l2
    assert doc.vias["rf_v1"] is rf_v1

    # Verify independent exact clearance including locked RF_50R protection
    _assert_zero_geometric_violations(doc, res["net_results"], min_clearance_mil=6.0, extra_protected_nets={"RF_50R"})

    # Verify all 3+ terminals of every net are electrically connected
    by_net = {nr["net"]: nr for nr in res["net_results"]}
    _assert_net_terminals_connected(by_net["CLK_BUS"], clk_terms)
    _assert_net_terminals_connected(by_net["SPI_MOSI"], spi_terms)
    _assert_net_terminals_connected(by_net["DATA_EN"], en_terms)


def test_impossible_wall_graceful_failure_zero_corruption() -> None:
    """Test 3: Full-height PROHIBIT wall dividing board fails gracefully with ZERO partial corruption."""
    doc, patcher = _make_blank_2layer_doc(width_mil=800.0, height_mil=500.0)
    # Full-height wall across x in [360..440] on all layers (layer_id=0)
    patcher.add_keepout_polygon(0, [(360, -20), (440, -20), (440, 520), (360, 520)], name="FULL_WALL", prohibit_types=["TRACK", "VIA"])

    _add_pad(doc, "BA_1", "BLOCKED_A", 140.0, 200.0, layer_id=1)
    _add_pad(doc, "BA_2", "BLOCKED_A", 660.0, 200.0, layer_id=1)
    _add_pad(doc, "BB_1", "BLOCKED_B", 140.0, 320.0, layer_id=1)
    _add_pad(doc, "BB_2", "BLOCKED_B", 660.0, 320.0, layer_id=1)
    _add_pad(doc, "LO_1", "LOCAL_OK", 140.0, 100.0, layer_id=1)
    _add_pad(doc, "LO_2", "LOCAL_OK", 260.0, 100.0, layer_id=1)

    lines_before = dict(doc.lines)
    vias_before = dict(doc.vias)
    arcs_before = dict(doc.arcs)
    pending_before = list(patcher._pending_lines)

    for commit_flag in (False, True):
        res = route_congested_nets_pathfinder(
            doc,
            patcher,
            ["BLOCKED_A", "BLOCKED_B", "LOCAL_OK"],
            grid_mil=10.0,
            min_clearance_mil=6.0,
            routing_layers=(1, 2),
            max_iterations=15,
            commit=commit_flag,
        )
        assert res["ok"] is False
        assert res["converged"] is False
        assert res["committed"] is False
        assert set(res["failed_nets"]) == {"BLOCKED_A", "BLOCKED_B"}
        assert res["routed_count"] == 1
        # Zero partial mutation in doc or patcher
        assert doc.lines == lines_before
        assert doc.vias == vias_before
        assert doc.arcs == arcs_before
        assert patcher._pending_lines == pending_before


def test_arc_corner_style_compatibility_and_commit() -> None:
    """Test 4: corner_style='arc' emits collision-free native EasyEDA V3 ARC primitives cleanly."""
    doc, patcher = _make_blank_2layer_doc(width_mil=800.0, height_mil=500.0)
    # Central obstacle forcing smooth multi-bend detours around it
    patcher.add_keepout_polygon(0, [(340, 180), (460, 180), (460, 320), (340, 320)], name="CENTER_BLK", prohibit_types=["TRACK", "VIA"])

    _add_pad(doc, "A1", "ARC_A", 140.0, 220.0, layer_id=1)
    _add_pad(doc, "A2", "ARC_A", 660.0, 280.0, layer_id=1)
    _add_pad(doc, "B1", "ARC_B", 140.0, 280.0, layer_id=1)
    _add_pad(doc, "B2", "ARC_B", 660.0, 220.0, layer_id=1)

    res = route_congested_nets_pathfinder(
        doc,
        patcher,
        ["ARC_A", "ARC_B"],
        grid_mil=10.0,
        min_clearance_mil=6.0,
        routing_layers=(1, 2),
        max_iterations=20,
        corner_style="arc",
        commit=True,
    )
    assert res["ok"] is True
    assert res["converged"] is True
    assert res["committed"] is True
    assert res["routed_count"] == 2
    total_arcs = sum(len(nr["arcs"]) for nr in res["net_results"])
    assert total_arcs >= 2, f"Expected tangent ARC primitives when corner_style='arc', got {total_arcs}"
    assert len(doc.arcs) == total_arcs
    assert any('"type":"ARC"' in ln for ln in patcher._pending_lines)

    _assert_zero_geometric_violations(doc, res["net_results"], min_clearance_mil=6.0)
    by_net = {nr["net"]: nr for nr in res["net_results"]}
    _assert_net_terminals_connected(by_net["ARC_A"], [(140.0, 220.0, 1), (660.0, 280.0, 1)])
    _assert_net_terminals_connected(by_net["ARC_B"], [(140.0, 280.0, 1), (660.0, 220.0, 1)])


def test_determinism_and_allow_vias_false_and_mixed_widths() -> None:
    """Test 5: Deterministic output, allow_vias=False enforcement, and mixed-width clearance."""
    doc, _ = _make_blank_2layer_doc(width_mil=700.0, height_mil=450.0)
    specs = [
        PathFinderNetSpec(net="PWR_16", terminals=[(120.0, 150.0, 1), (580.0, 300.0, 1)], width_mil=16.0, priority=1, allow_vias=False),
        PathFinderNetSpec(net="SIG_X", terminals=[(120.0, 300.0, 1), (580.0, 150.0, 1)], width_mil=8.0, priority=2, allow_vias=True),
        PathFinderNetSpec(net="SIG_Y", terminals=[(120.0, 220.0, 1), (580.0, 220.0, 1)], width_mil=8.0, priority=2, allow_vias=True),
    ]
    for idx_s, sp in enumerate(specs):
        for idx_t, (tx, ty, tl) in enumerate(sp.terminals):
            _add_pad(doc, f"M_{idx_s}_{idx_t}", sp.net, tx, ty, layer_id=tl)

    router1 = PathFinderRouter(doc, grid_mil=10.0, min_clearance_mil=6.0, routing_layers=(1, 2))
    r1 = router1.route_nets(specs, max_iterations=25)
    router2 = PathFinderRouter(doc, grid_mil=10.0, min_clearance_mil=6.0, routing_layers=(1, 2))
    r2 = router2.route_nets(specs, max_iterations=25)

    assert r1["converged"] is True
    assert r2["converged"] is True
    assert r1["iterations_run"] == r2["iterations_run"]
    assert r1["net_results"] == r2["net_results"]

    pwr_res = next(nr for nr in r1["net_results"] if nr["net"] == "PWR_16")
    assert pwr_res["vias"] == []
    assert pwr_res["layers_used"] == [1]
    assert math.isfinite(pwr_res["total_length_mil"]) and pwr_res["total_length_mil"] > 400.0
    _assert_zero_geometric_violations(doc, r1["net_results"], min_clearance_mil=6.0)


def test_offgrid_pads_empty_and_single_pad_edge_cases() -> None:
    """Test 6: Off-grid pad terminals, empty task list, single-pad net, and preferred_layers."""
    doc, patcher = _make_blank_2layer_doc(width_mil=700.0, height_mil=450.0)
    # Empty list must succeed cleanly
    empty_res = route_congested_nets_pathfinder(doc, patcher, [], commit=False)
    assert empty_res["ok"] is True and empty_res["converged"] is True and empty_res["routed_count"] == 0

    # Off-grid pads + single-pad net + preferred_layers
    _add_pad(doc, "OG1", "OFFGRID_A", 123.7, 154.2, layer_id=1)
    _add_pad(doc, "OG2", "OFFGRID_A", 576.3, 303.8, layer_id=1)
    _add_pad(doc, "OG3", "OFFGRID_B", 124.1, 304.4, layer_id=1)
    _add_pad(doc, "OG4", "OFFGRID_B", 575.9, 153.6, layer_id=1)
    _add_pad(doc, "SINGLE1", "LONELY_NET", 350.0, 80.0, layer_id=1)

    res = route_congested_nets_pathfinder(
        doc,
        patcher,
        [
            PathFinderNetSpec(net="OFFGRID_A", preferred_layers=(1,)),
            PathFinderNetSpec(net="OFFGRID_B", preferred_layers=(2,)),
            "LONELY_NET",
        ],
        grid_mil=10.0,
        min_clearance_mil=6.0,
        routing_layers=(1, 2),
        commit=True,
    )
    assert res["ok"] is True
    assert res["converged"] is True
    assert res["routed_count"] == 3
    by_n = {nr["net"]: nr for nr in res["net_results"]}
    assert by_n["LONELY_NET"]["segments"] == []
    _assert_zero_geometric_violations(doc, [by_n["OFFGRID_A"], by_n["OFFGRID_B"]], min_clearance_mil=6.0)
    _assert_net_terminals_connected(by_n["OFFGRID_A"], [(123.7, 154.2, 1), (576.3, 303.8, 1)])
    _assert_net_terminals_connected(by_n["OFFGRID_B"], [(124.1, 304.4, 1), (575.9, 153.6, 1)])


def test_route_congested_nets_pathfinder_enforces_locked_zones() -> None:
    """P0-2 regression: route_congested_nets_pathfinder must forward and strictly enforce locked_zones."""
    # Part 1: Full-height locked_zone wall (no PROHIBIT region!) must block both traces & vias on all layers
    doc, patcher = _make_blank_2layer_doc(width_mil=800.0, height_mil=500.0)
    wall_poly = shapely_box(360.0, -20.0, 440.0, 520.0)
    _add_pad(doc, "LA_1", "LOCKED_A", 140.0, 200.0, layer_id=1)
    _add_pad(doc, "LA_2", "LOCKED_A", 660.0, 200.0, layer_id=1)
    _add_pad(doc, "LB_1", "LOCKED_B", 140.0, 320.0, layer_id=1)
    _add_pad(doc, "LB_2", "LOCKED_B", 660.0, 320.0, layer_id=2)
    _add_pad(doc, "LL_1", "LOCAL_OK", 140.0, 100.0, layer_id=1)
    _add_pad(doc, "LL_2", "LOCAL_OK", 260.0, 100.0, layer_id=1)

    # Sanity control: without locked_zones the same board routes & converges cleanly
    unblocked = route_congested_nets_pathfinder(
        doc, None, ["LOCKED_A", "LOCKED_B", "LOCAL_OK"],
        grid_mil=10.0, min_clearance_mil=6.0, routing_layers=(1, 2), max_iterations=15, commit=False,
    )
    assert unblocked["ok"] is True and unblocked["converged"] is True and unblocked["routed_count"] == 3

    lines_before = dict(doc.lines)
    vias_before = dict(doc.vias)
    pending_before = list(patcher._pending_lines)

    blocked = route_congested_nets_pathfinder(
        doc, patcher, ["LOCKED_A", "LOCKED_B", "LOCAL_OK"],
        grid_mil=10.0, min_clearance_mil=6.0, routing_layers=(1, 2), max_iterations=10,
        commit=True, locked_zones=[wall_poly],
    )
    assert blocked["ok"] is False
    assert blocked["converged"] is False
    assert blocked["committed"] is False
    assert set(blocked["failed_nets"]) == {"LOCKED_A", "LOCKED_B"}
    assert blocked["routed_count"] == 1
    assert doc.lines == lines_before and doc.vias == vias_before and patcher._pending_lines == pending_before

    # Part 2: Central locked_zone island must force crossing nets + vias cleanly around it with full clearance
    doc2, patcher2 = _make_blank_2layer_doc(width_mil=800.0, height_mil=500.0)
    core_poly = shapely_box(320.0, 170.0, 480.0, 330.0)
    _add_pad(doc2, "DA_1", "DETOUR_A", 140.0, 220.0, layer_id=1)
    _add_pad(doc2, "DA_2", "DETOUR_A", 660.0, 280.0, layer_id=1)
    _add_pad(doc2, "DB_1", "DETOUR_B", 140.0, 280.0, layer_id=1)
    _add_pad(doc2, "DB_2", "DETOUR_B", 660.0, 220.0, layer_id=1)

    detour = route_congested_nets_pathfinder(
        doc2, patcher2, ["DETOUR_A", "DETOUR_B"],
        grid_mil=10.0, min_clearance_mil=6.0, routing_layers=(1, 2), max_iterations=25,
        commit=True, locked_zones=[core_poly],
    )
    assert detour["ok"] is True
    assert detour["converged"] is True
    assert detour["committed"] is True
    assert detour["routed_count"] == 2
    assert detour["total_vias"] > 0

    for nr in detour["net_results"]:
        for seg in nr["segments"]:
            ls = LineString([(seg["start_x"], seg["start_y"]), (seg["end_x"], seg["end_y"])])
            assert not ls.intersects(core_poly), f"{nr['net']} segment intersects locked_zone"
            assert float(ls.distance(core_poly)) >= 0.5 * float(seg["width_mil"]) + 6.0 - 0.15
        for via in nr["vias"]:
            vp = Point(via["x"], via["y"])
            assert not core_poly.contains(vp), f"{nr['net']} via placed inside locked_zone"
            assert float(vp.distance(core_poly)) >= 0.5 * float(via["diameter_mil"]) + 6.0 - 0.15

    _assert_zero_geometric_violations(doc2, detour["net_results"], min_clearance_mil=6.0)
    by_d = {nr["net"]: nr for nr in detour["net_results"]}
    _assert_net_terminals_connected(by_d["DETOUR_A"], [(140.0, 220.0, 1), (660.0, 280.0, 1)])
    _assert_net_terminals_connected(by_d["DETOUR_B"], [(140.0, 280.0, 1), (660.0, 220.0, 1)])

    # Part 3: Thin 4-mil locked_zone wall on coarse 20-mil grid must still block tunneling
    doc3, _ = _make_blank_2layer_doc(width_mil=800.0, height_mil=500.0)
    thin_wall = shapely_box(388.0, -20.0, 392.0, 520.0)
    _add_pad(doc3, "TW_1", "THIN_BLK", 140.0, 240.0, layer_id=1)
    _add_pad(doc3, "TW_2", "THIN_BLK", 660.0, 240.0, layer_id=1)
    thin_res = route_congested_nets_pathfinder(
        doc3, None, [PathFinderNetSpec(net="THIN_BLK", width_mil=4.0)],
        grid_mil=20.0, min_clearance_mil=4.0, routing_layers=(1, 2), max_iterations=5,
        commit=False, locked_zones=[thin_wall],
    )
    assert thin_res["ok"] is False and thin_res["converged"] is False and thin_res["failed_nets"] == ["THIN_BLK"]


def test_non_converged_exit_after_shapely_rejection_rebuilds_final_net_results(monkeypatch: Any) -> None:
    """P1-7 regression: non-converged exit after an earlier Shapely-rejected iteration must not return stale geometry."""
    doc, patcher = _make_blank_2layer_doc(width_mil=600.0, height_mil=400.0)
    # Corridor y in [200..230]: NET_A starts at y=200, NET_B at y=230 (n_over == 0 on iter 0).
    # Iter-0 Shapely rejection at (300, 200) penalizes y in [190..210], forcing NET_A into y=220 (NET_B's halo -> n_over > 0 on iter 1).
    patcher.add_keepout_polygon(0, [(0, 0), (600, 0), (600, 185), (0, 185)], name="BOT_KO", prohibit_types=["TRACK", "VIA"])
    patcher.add_keepout_polygon(0, [(0, 245), (600, 245), (600, 400), (0, 400)], name="TOP_KO", prohibit_types=["TRACK", "VIA"])
    _add_pad(doc, "SA_1", "NET_A", 100.0, 200.0, layer_id=1, w=10.0, h=10.0)
    _add_pad(doc, "SA_2", "NET_A", 500.0, 200.0, layer_id=1, w=10.0, h=10.0)
    _add_pad(doc, "SB_1", "NET_B", 100.0, 230.0, layer_id=1, w=10.0, h=10.0)
    _add_pad(doc, "SB_2", "NET_B", 500.0, 230.0, layer_id=1, w=10.0, h=10.0)

    specs = [
        PathFinderNetSpec(net="NET_A", terminals=[(100.0, 200.0, 1), (500.0, 200.0, 1)], width_mil=8.0, priority=1, allow_vias=False),
        PathFinderNetSpec(net="NET_B", terminals=[(100.0, 230.0, 1), (500.0, 230.0, 1)], width_mil=8.0, priority=2, allow_vias=False),
    ]
    router = PathFinderRouter(
        doc, grid_mil=10.0, min_clearance_mil=6.0, routing_layers=(1, 2),
        h_fac=25.0, p_fac_0=0.5, p_growth=1.2,
    )

    real_route_single = router._route_single_net
    real_verify = router._verify_exact_clearance
    final_states: dict[str, Any] = {}
    iter0_segments_a: list[dict[str, Any]] = []
    verify_calls = 0

    def _spy_route_single(*args: Any, **kwargs: Any) -> Any:
        st = real_route_single(*args, **kwargs)
        if st.routed:
            final_states[st.spec.net] = st
        return st

    def _inject_iter0_rejection(
        net_results: list[dict[str, Any]],
        static_obs: dict[tuple[str, int], list[tuple[Any, str]]],
        via_ko: list[tuple[Any, str]],
    ) -> tuple[list[str], list[tuple[str, str, int, float, float]]]:
        nonlocal verify_calls
        verify_calls += 1
        if verify_calls == 1:
            nr_a = next(nr for nr in net_results if nr["net"] == "NET_A")
            iter0_segments_a.extend(nr_a["segments"])
            msg = "injected_iter0_shapely_viol"
            nr_a["clearance_violations"] = [msg]
            nr_a["clearance_ok"] = False
            return [msg], [("NET_A", "", 1, 300.0, 200.0)]
        return real_verify(net_results, static_obs, via_ko)

    monkeypatch.setattr(router, "_route_single_net", _spy_route_single)
    monkeypatch.setattr(router, "_verify_exact_clearance", _inject_iter0_rejection)

    res = router.route_nets(specs, max_iterations=1)

    assert res["ok"] is False
    assert res["converged"] is False
    over_per_iter = res["congestion_history_summary"]["overused_per_iteration"]
    assert len(over_per_iter) == 2
    assert over_per_iter[0] == 0 and over_per_iter[1] > 0
    assert res["congestion_history_summary"]["reroutes_total"] >= 1
    assert verify_calls == 2, f"Expected post-loop exact verification rebuild, got {verify_calls} calls"

    expected_a = router._build_net_geometry(final_states["NET_A"])
    returned_a = next(nr for nr in res["net_results"] if nr["net"] == "NET_A")
    assert iter0_segments_a != expected_a["segments"], "NET_A must have moved after iter 0 rejection"
    assert returned_a["segments"] == expected_a["segments"]
    assert returned_a["vias"] == expected_a["vias"]
    assert "injected_iter0_shapely_viol" not in returned_a["clearance_violations"]
    assert returned_a["clearance_violations"], "Final overlapping state must report real clearance violations"
    assert returned_a["clearance_ok"] is False
