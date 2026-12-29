"""Complex non-rectangular PCB board outline geometry engine (units: mil).

Supports arbitrary EasyEDA Pro V3 board outlines on Layer 11 (`OUTLINE` / `BOARD_OUTLINE`):
- Closed `POLY` primitives (`"CIRCLE"`, `"R"` with corner radius/rotation, coordinate streams with `"ARC"`/`"CARC"`),
- Polyline-segment-chained `LINE` + `ARC` boundaries (L-shaped, U-notched, circular, stadium, general polygons)
  with endpoint snapping (`<= 2.0 mil`) and exact `polygonize` (preserving concave notches, never inflating
  to a convex hull or bounding box unless segments are completely unclosed),
- Interior board cutout holes (nested closed rings subtracted cleanly from the outer board polygon),
- Exact negative-offset insetting (`safe_inset_board_polygon`), exact pour clipping against board outline
  and `PROHIBIT` keepouts (`clip_pour_to_board_and_keepouts`), uniform arc-length perimeter fence via
  sampling (`sample_perimeter_fence_via_points`), and shape classification (`describe_outline_geometry`).
"""

from __future__ import annotations

import logging
import math
from typing import Any

from shapely import make_valid
from shapely.errors import GEOSException
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import polygonize, unary_union

from ..eprj3.geometry import arc_to_linestring, parse_complex_polygon
from ..eprj3.parser import MIL_TO_MM, ArcPrimitive, PcbDocument

MIL2_TO_MM2 = MIL_TO_MM * MIL_TO_MM


def _extract_polygons(geom: BaseGeometry | None, *, min_area: float = 1.0) -> list[Polygon]:
    """Repair if needed and flatten any Shapely geometry into non-empty valid Polygons."""
    if geom is None or geom.is_empty:
        return []
    cur = geom
    if not cur.is_valid:
        try:
            repaired = cur.buffer(0)
            cur = make_valid(cur) if repaired.is_empty else repaired
        except (GEOSException, ValueError):
            cur = make_valid(cur)
    out: list[Polygon] = []
    if isinstance(cur, Polygon):
        if not cur.is_empty and cur.area >= min_area:
            out.append(cur)
    elif hasattr(cur, "geoms"):
        for g in cur.geoms:
            out.extend(_extract_polygons(g, min_area=min_area))
    return out


def _combine_outline_polygons(polys: list[Polygon]) -> Polygon | None:
    """Combine candidate board outline polygons, subtracting nested interior cutouts from the outer boundary."""
    valid = [p for p in polys if isinstance(p, Polygon) and not p.is_empty and p.area >= 1.0]
    if not valid:
        return None
    valid.sort(key=lambda p: p.area, reverse=True)
    main = valid[0]

    for cand in valid[1:]:
        try:
            inter_area = main.intersection(cand).area
        except (GEOSException, ValueError):
            continue
        is_interior_cutout = (
            cand.area < 0.90 * main.area
            and inter_area >= 0.85 * cand.area
            and main.contains(cand.representative_point())
        )
        if is_interior_cutout:
            diff = main.difference(cand)
            parts = _extract_polygons(diff, min_area=1.0)
            if parts:
                main = max(parts, key=lambda p: p.area)
        elif main.touches(cand) or (inter_area > 0.0 and inter_area < 0.85 * cand.area):
            merged = unary_union([main, cand])
            parts = _extract_polygons(merged, min_area=1.0)
            if parts:
                main = max(parts, key=lambda p: p.area)
        # Disjoint smaller polygons (e.g. stray panel artifacts) are ignored in favor of main board outline.

    final_parts = _extract_polygons(main, min_area=1.0)
    return max(final_parts, key=lambda p: p.area) if final_parts else None


def _snap_segment_endpoints(
    seg_coords: list[list[tuple[float, float]]],
    snap_tol_mil: float = 2.0,
) -> list[LineString]:
    """Snap nearby segment endpoints within `snap_tol_mil` so tiny CAD rounding gaps close cleanly."""
    endpoints: list[tuple[int, int, float, float]] = []
    for s_idx, pts in enumerate(seg_coords):
        if len(pts) < 2:
            continue
        endpoints.append((s_idx, 0, pts[0][0], pts[0][1]))
        endpoints.append((s_idx, len(pts) - 1, pts[-1][0], pts[-1][1]))

    n = len(endpoints)
    if n == 0:
        return []

    parent = list(range(n))

    def _find(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def _union(a: int, b: int) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            parent[rb] = ra

    tol = max(float(snap_tol_mil), 0.0)
    if tol > 0.0:
        for i in range(n):
            xi, yi = endpoints[i][2], endpoints[i][3]
            for j in range(i + 1, n):
                if math.hypot(endpoints[j][2] - xi, endpoints[j][3] - yi) <= tol:
                    _union(i, j)

    clusters: dict[int, list[int]] = {}
    for i in range(n):
        clusters.setdefault(_find(i), []).append(i)

    snapped_pts: list[list[tuple[float, float]]] = [list(pts) for pts in seg_coords]
    for members in clusters.values():
        if len(members) <= 1:
            continue
        cx = sum(endpoints[m][2] for m in members) / len(members)
        cy = sum(endpoints[m][3] for m in members) / len(members)
        rep = (round(cx, 4), round(cy, 4))
        for m in members:
            s_idx, pt_idx, _, _ = endpoints[m]
            snapped_pts[s_idx][pt_idx] = rep

    lines: list[LineString] = []
    for pts in snapped_pts:
        if len(pts) < 2:
            continue
        ls = LineString(pts)
        if ls.length > 0.05:
            lines.append(ls)
    return lines


def _extract_l11_arc_linestring(rec_id: str, ticket: int, data: dict[str, Any]) -> tuple[Polygon | None, LineString | None]:
    """Convert a Layer-11 ARC record into either a closed circle Polygon (360 deg) or a sampled LineString."""
    sx = float(data.get("startX", 0.0))
    sy = float(data.get("startY", 0.0))
    ex = float(data.get("endX", 0.0))
    ey = float(data.get("endY", 0.0))
    angle = float(data.get("angle", 0.0))

    # Full-circle ARC fallback if radius/center are explicitly provided
    if abs(angle) >= 359.5 and math.hypot(ex - sx, ey - sy) < 1e-4:
        cx_raw = data.get("centerX")
        cy_raw = data.get("centerY")
        r_raw = data.get("radius")
        if cx_raw is not None and cy_raw is not None:
            cx, cy = float(cx_raw), float(cy_raw)
            rad = float(r_raw) if r_raw is not None else math.hypot(sx - cx, sy - cy)
            if rad > 0.5:
                return Point(cx, cy).buffer(abs(rad), quad_segs=32), None
        return None, None

    arc = ArcPrimitive(
        id=rec_id,
        ticket=ticket,
        net_name="",
        layer_id=11,
        start_x=sx,
        start_y=sy,
        end_x=ex,
        end_y=ey,
        angle=angle,
        width=float(data.get("width", 6.0) or 6.0),
        raw=data,
    )
    ls = arc_to_linestring(arc, segments=24)
    return None, (ls if ls.length > 0.05 else None)


def _has_open_polyline_path(tokens: list[Any]) -> bool:
    """Return True if a POLY token list is an open 2+ point coordinate stream (not R/CIRCLE or closed ring)."""
    if not tokens:
        return False
    first = tokens[0]
    if isinstance(first, list):
        return False
    if first in ("R", "CIRCLE"):
        return False
    pts: list[tuple[float, float]] = []
    i = 0
    n = len(tokens)
    while i < n:
        tok = tokens[i]
        if isinstance(tok, str):
            mode = tok.upper()
            i += 1
            if mode in ("ARC", "CARC") and i + 2 < n:
                pts.append((float(tokens[i + 1]), float(tokens[i + 2])))
                i += 3
            continue
        if i + 1 < n and not isinstance(tokens[i + 1], str):
            pts.append((float(tok), float(tokens[i + 1])))
            i += 2
        else:
            i += 1
    if len(pts) < 2:
        return False
    if len(pts) == 2:
        return True
    return math.hypot(pts[0][0] - pts[-1][0], pts[0][1] - pts[-1][1]) > 2.5


def _poly_tokens_to_coords(tokens: list[Any]) -> list[tuple[float, float]]:
    """Sample an open coordinate-stream POLY (including ARC/CARC edges) into ordered `(x, y)` vertices."""
    from ..eprj3.geometry import _sample_arc

    coords: list[tuple[float, float]] = []
    i = 0
    n = len(tokens)
    while i < n:
        tok = tokens[i]
        if isinstance(tok, str):
            mode = tok.upper()
            i += 1
            if mode in ("ARC", "CARC") and i + 2 < n and coords:
                angle = float(tokens[i])
                ex, ey = float(tokens[i + 1]), float(tokens[i + 2])
                sx, sy = coords[-1]
                coords.extend(_sample_arc(sx, sy, ex, ey, angle, segments=20))
                i += 3
            continue
        if i + 1 < n and not isinstance(tokens[i + 1], str):
            coords.append((float(tok), float(tokens[i + 1])))
            i += 2
        else:
            i += 1
    return coords


def build_board_outline_polygon(
    doc: PcbDocument,
    *,
    snap_tol_mil: float = 2.0,
) -> Polygon | None:
    """Build exact 2D Shapely Polygon of the board outline from Layer 11 `POLY`, `ARC`, and `LINE` primitives.

    Preserves circular, rounded-rectangle, L-shaped, U-notched, and interior-cutout geometries faithfully.
    Falls back to a bounding `box(...)` ONLY when outline segments are completely unclosed/degenerate.
    """
    def _l11_rec_sig(rtype: str, rid: str, rec: Any) -> tuple[Any, ...]:
        d = rec.data
        return (rtype, rid, rec.ticket, repr(d.get("path")), d.get("startX"), d.get("startY"), d.get("endX"), d.get("endY"), d.get("angle"))

    header_key = (
        doc.max_ticket,
        len(doc.compacted_records),
        len(doc.board_outline),
        round(float(snap_tol_mil), 4),
    )
    outline_sig = tuple((ln.id, ln.ticket, ln.start_x, ln.start_y, ln.end_x, ln.end_y) for ln in doc.board_outline)
    cached = getattr(doc, "_rfp_outline_geom_cache", None)
    if (
        isinstance(cached, tuple)
        and len(cached) == 5
        and cached[0] == header_key
        and cached[1] == outline_sig
    ):
        c_refs, c_l11_sig, c_poly = cached[2], cached[3], cached[4]
        if all(
            doc.compacted_records.get((rt, ri)) is rc and isinstance(rc.data, dict)
            for rt, ri, rc in c_refs
        ) and tuple(_l11_rec_sig(rt, ri, rc) for rt, ri, rc in c_refs) == c_l11_sig:
            return c_poly

    l11_refs = [
        (rtype, rid, rec)
        for (rtype, rid), rec in doc.compacted_records.items()
        if rtype in ("POLY", "ARC", "LINE")
        and isinstance(rec.data, dict)
        and (int(rec.data.get("layerId", 0) or 0) == 11 or str(rec.data.get("polyType") or "").upper() == "BOARD_OUTLINE")
    ]
    l11_sig = tuple(_l11_rec_sig(rt, ri, rc) for rt, ri, rc in l11_refs)

    def _store_and_return(res: Polygon | None) -> Polygon | None:
        try:
            setattr(doc, "_rfp_outline_geom_cache", (header_key, outline_sig, l11_refs, l11_sig, res))
        except AttributeError:
            pass
        return res

    closed_polys: list[Polygon] = []
    open_seg_coords: list[list[tuple[float, float]]] = []
    all_xs: list[float] = []
    all_ys: list[float] = []

    # 0. Check if `doc.board_outline` carries an updated in-memory BOARD_OUTLINE POLY payload
    #    (e.g. right after `patcher.set_board_outline_rect(...)` before reloading from disk).
    in_memory_poly_paths: list[list[Any]] = []
    seen_mem_keys: set[str] = set()
    for ln in doc.board_outline:
        if (
            isinstance(ln.raw, dict)
            and ln.raw.get("path")
            and (int(ln.raw.get("layerId", 0) or 0) == 11 or str(ln.raw.get("polyType") or "").upper() == "BOARD_OUTLINE")
        ):
            key = repr(ln.raw["path"])
            if key not in seen_mem_keys:
                seen_mem_keys.add(key)
                in_memory_poly_paths.append(list(ln.raw["path"]))

    if in_memory_poly_paths:
        for path in in_memory_poly_paths:
            g = parse_complex_polygon(path)
            closed_polys.extend(_extract_polygons(g, min_area=1.0))
        combined = _combine_outline_polygons(closed_polys)
        if combined is not None:
            return _store_and_return(combined)

    # 1. Inspect compacted Layer-11 / BOARD_OUTLINE `POLY` and `ARC` records.
    poly_rec_ids: set[str] = set()
    compacted_l11_line_ids: set[str] = set()
    for (rtype, rid), rec in doc.compacted_records.items():
        if not isinstance(rec.data, dict):
            continue
        d = rec.data
        lid = int(d.get("layerId", 0) or 0)
        if rtype == "POLY" and (lid == 11 or str(d.get("polyType") or "").upper() == "BOARD_OUTLINE"):
            poly_rec_ids.add(rid)
            raw_path = list(d.get("path") or [])
            if not raw_path:
                continue
            if _has_open_polyline_path(raw_path):
                pts = _poly_tokens_to_coords(raw_path)
                if len(pts) >= 2:
                    open_seg_coords.append(pts)
                    all_xs.extend(p[0] for p in pts)
                    all_ys.extend(p[1] for p in pts)
            else:
                g = parse_complex_polygon(raw_path)
                polys_here = _extract_polygons(g, min_area=1.0)
                closed_polys.extend(polys_here)
                for pg in polys_here:
                    bx0, by0, bx1, by1 = pg.bounds
                    all_xs.extend([bx0, bx1])
                    all_ys.extend([by0, by1])
        elif rtype == "ARC" and lid == 11:
            c_poly, arc_ls = _extract_l11_arc_linestring(rid, rec.ticket, d)
            if c_poly is not None:
                closed_polys.extend(_extract_polygons(c_poly, min_area=1.0))
            elif arc_ls is not None:
                pts = [(float(x), float(y)) for x, y in arc_ls.coords]
                open_seg_coords.append(pts)
                all_xs.extend(p[0] for p in pts)
                all_ys.extend(p[1] for p in pts)
        elif rtype == "LINE" and lid == 11:
            compacted_l11_line_ids.add(rid)

    # 2. Collect open Layer-11 LINE segments from `doc.board_outline` (excluding synthetic decomposed POLY edges
    #    that we already parsed at full fidelity from `compacted_records` above).
    seen_line_ids: set[str] = set()
    for ln in doc.board_outline:
        # Skip synthetic segments generated by `pcb_reader.py` (`f"{poly_id}_p{p_idx}_{s_idx}"`) if POLY was parsed
        if poly_rec_ids and any(ln.id.startswith(f"{pid}_p") for pid in poly_rec_ids):
            continue
        if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) <= 0.05:
            continue
        seen_line_ids.add(ln.id)
        open_seg_coords.append([(float(ln.start_x), float(ln.start_y)), (float(ln.end_x), float(ln.end_y))])
        all_xs.extend([float(ln.start_x), float(ln.end_x)])
        all_ys.extend([float(ln.start_y), float(ln.end_y)])

    # Also pick up any L11 LINE records present only in `compacted_records`
    for rid in compacted_l11_line_ids:
        if rid in seen_line_ids:
            continue
        rec = doc.compacted_records.get(("LINE", rid))
        if rec is None or not isinstance(rec.data, dict):
            continue
        sx, sy = float(rec.data.get("startX", 0.0)), float(rec.data.get("startY", 0.0))
        ex, ey = float(rec.data.get("endX", 0.0)), float(rec.data.get("endY", 0.0))
        if math.hypot(ex - sx, ey - sy) <= 0.05:
            continue
        open_seg_coords.append([(sx, sy), (ex, ey)])
        all_xs.extend([sx, ex])
        all_ys.extend([sy, ey])

    # 3. Polygonize chained LINE + ARC segments (preserving exact concave L/U notches!)
    if open_seg_coords:
        snapped = _snap_segment_endpoints(open_seg_coords, snap_tol_mil=snap_tol_mil)
        if snapped:
            try:
                noded = unary_union(snapped)
                for pg in polygonize(noded):
                    closed_polys.extend(_extract_polygons(pg, min_area=1.0))
            except (GEOSException, ValueError) as exc:
                logging.getLogger(__name__).debug("Outline polygonize fallback triggered: %s", exc)

    combined = _combine_outline_polygons(closed_polys)
    if combined is not None:
        return _store_and_return(combined)

    # 4. Last-resort fallback ONLY when segments are completely unclosed / degenerate
    if all_xs and all_ys:
        min_x, max_x = min(all_xs), max(all_xs)
        min_y, max_y = min(all_ys), max(all_ys)
        if (max_x - min_x) > 1.0 and (max_y - min_y) > 1.0:
            return _store_and_return(box(min_x, min_y, max_x, max_y))
    return _store_and_return(None)


def safe_inset_board_polygon(board_poly: Polygon, inset_mil: float) -> Polygon:
    """Compute exact inward offset of `board_poly` using mitre joins with graceful neck-collapse fallback."""
    base_parts = _extract_polygons(board_poly, min_area=1e-3)
    if not base_parts:
        return board_poly
    base = max(base_parts, key=lambda p: p.area)

    d = float(inset_mil)
    if d <= 0.0:
        return base

    def _try_inset(dist: float) -> Polygon | None:
        try:
            res = base.buffer(-dist, join_style="mitre", mitre_limit=2.0)
        except (GEOSException, ValueError):
            res = base.buffer(-dist)
        if res is None or res.is_empty:
            return None
        if isinstance(res, Polygon):
            parts = _extract_polygons(res, min_area=1e-3)
            return max(parts, key=lambda p: p.area) if parts else None
        if isinstance(res, MultiPolygon) or hasattr(res, "geoms"):
            parts = _extract_polygons(res, min_area=1e-3)
            return max(parts, key=lambda p: p.area) if parts else None
        return None

    direct = _try_inset(d)
    if direct is not None:
        return direct

    # Inset completely collapsed a thin neck/board -> retry progressively smaller insets before falling back
    for scale in (0.5, 0.25, 0.1, 0.05):
        cand = _try_inset(d * scale)
        if cand is not None:
            return cand
    return base


def polygon_to_v3_path(poly: Polygon) -> list[list[Any]]:
    """Convert a Shapely Polygon (exterior + interior hole rings) into EasyEDA Pro V3 `[[x0, y0, 'L', ...], ...]`."""
    def _ring_to_v3(ring_coords: Any) -> list[Any]:
        raw_pts = [(round(float(x), 4), round(float(y), 4)) for x, y in ring_coords]
        pts: list[tuple[float, float]] = []
        for pt in raw_pts:
            if not pts or abs(pt[0] - pts[-1][0]) > 1e-4 or abs(pt[1] - pts[-1][1]) > 1e-4:
                pts.append(pt)
        if len(pts) >= 2 and (abs(pts[0][0] - pts[-1][0]) > 1e-4 or abs(pts[0][1] - pts[-1][1]) > 1e-4):
            pts.append(pts[0])
        if len(pts) < 3:
            return []
        arr: list[Any] = [pts[0][0], pts[0][1], "L"]
        for px, py in pts[1:]:
            arr.extend([px, py])
        return arr

    rings: list[list[Any]] = []
    ext = _ring_to_v3(poly.exterior.coords)
    if ext:
        rings.append(ext)
    for interior in poly.interiors:
        hole = _ring_to_v3(interior.coords)
        if hole:
            rings.append(hole)
    return rings


def clip_pour_to_board_and_keepouts(
    doc: PcbDocument,
    target_poly: Polygon | None,
    layer_id: int,
    *,
    outline_inset_mil: float = 10.0,
) -> list[list[Any]]:
    """Clip a copper pour polygon against the exact inset board outline and all `PROHIBIT` copper/plane keepouts.

    Returns an EasyEDA Pro V3 complex polygon coordinate stream `[exterior_ring, *hole_rings]`.
    """
    board_poly = build_board_outline_polygon(doc)
    working: BaseGeometry | None = None

    if target_poly is not None and not target_poly.is_empty:
        t_parts = _extract_polygons(target_poly, min_area=1e-3)
        working = unary_union(t_parts) if t_parts else None

    if board_poly is not None and not board_poly.is_empty:
        inset_board = safe_inset_board_polygon(board_poly, max(float(outline_inset_mil), 0.0))
        working = inset_board if working is None else working.intersection(inset_board)

    if working is None or working.is_empty:
        raise ValueError("Cannot clip pour: target polygon and board outline yielded empty geometry")

    for rg in doc.regions.values():
        if not rg.prohibits_copper_or_plane and str(rg.region_type).upper() != "PROHIBIT":
            continue
        if rg.layer_id not in (layer_id, 0, 12):
            continue
        kg = parse_complex_polygon(rg.path)
        if kg is not None and not kg.is_empty:
            working = working.difference(kg)

    parts = _extract_polygons(working, min_area=1.0)
    if not parts:
        raise ValueError("Pour polygon became empty after board outline inset and PROHIBIT keepout clipping")
    primary = max(parts, key=lambda p: p.area)
    v3_path = polygon_to_v3_path(primary)
    if not v3_path:
        raise ValueError("Clipped pour polygon produced empty EasyEDA V3 coordinate ring")
    return v3_path


def sample_perimeter_fence_via_points(
    board_poly: Polygon,
    *,
    inset_mil: float = 25.0,
    pitch_mil: float = 120.0,
) -> list[tuple[float, float]]:
    """Walk the exact inset board perimeter (exterior + large interior cutout rings) at uniform arc-length intervals.

    Follows every curve, rounded corner, L-shape, and concave U-notch cleanly so perimeter `SUTURE`
    GND shielding vias remain strictly inside the real PCB geometry.
    """
    if board_poly is None or board_poly.is_empty:
        return []
    eff_inset = max(float(inset_mil), 1.0)
    eff_pitch = max(float(pitch_mil), 10.0)
    inset_poly = safe_inset_board_polygon(board_poly, eff_inset)
    if inset_poly.is_empty:
        return []

    rings = [inset_poly.exterior]
    min_hole_perim = max(2.0 * eff_pitch, 120.0)
    for interior in inset_poly.interiors:
        if interior.length >= min_hole_perim:
            rings.append(interior)

    min_sep = max(eff_pitch * 0.45, 18.0)
    points: list[tuple[float, float]] = []

    for ring in rings:
        perim = float(ring.length)
        if perim < 1.0:
            continue
        n_pts = max(4 if perim >= 2.0 * eff_pitch else 1, int(math.ceil(perim / eff_pitch)))
        step = perim / float(n_pts)
        for i in range(n_pts):
            pt = ring.interpolate(i * step)
            cand = (round(float(pt.x), 2), round(float(pt.y), 2))
            if any(math.hypot(cand[0] - px, cand[1] - py) < min_sep for px, py in points):
                continue
            points.append(cand)

    return points


def describe_outline_geometry(board_poly: Polygon) -> dict[str, Any]:
    """Classify board outline geometry and return key geometric metrics (mm, mm², mil, convexity)."""
    parts = _extract_polygons(board_poly, min_area=1e-3)
    poly = max(parts, key=lambda p: p.area) if parts else board_poly
    area_mil2 = float(poly.area)
    perim_mil = float(poly.exterior.length)
    bx0, by0, bx1, by1 = (float(v) for v in poly.bounds)
    bw = max(bx1 - bx0, 1e-6)
    bh = max(by1 - by0, 1e-6)
    aspect = min(bw, bh) / max(bw, bh)

    hull = poly.convex_hull
    hull_area = max(float(hull.area), 1e-9)
    convexity_ratio = min(1.0, area_mil2 / hull_area)

    mrr = poly.minimum_rotated_rectangle
    rect_fill_ratio = min(1.0, area_mil2 / max(float(mrr.area), 1e-9))
    isoperimetric_q = (4.0 * math.pi * area_mil2) / max(perim_mil * perim_mil, 1e-9)

    simp = poly.simplify(0.5, preserve_topology=True)
    n_vertices = max(0, len(list(simp.exterior.coords)) - 1) if isinstance(simp, Polygon) else 0

    if convexity_ratio < 0.96 or len(poly.interiors) > 0:
        shape_class = "concave_polygon"
    elif isoperimetric_q >= 0.95 and aspect >= 0.92 and n_vertices >= 12:
        shape_class = "circle"
    elif rect_fill_ratio >= 0.995 and n_vertices <= 6:
        shape_class = "rectangle"
    elif rect_fill_ratio >= 0.82 and convexity_ratio >= 0.96 and n_vertices > 6:
        shape_class = "rounded_rectangle"
    else:
        shape_class = "general_polygon"

    return {
        "shape_class": shape_class,
        "area_mm2": round(area_mil2 * MIL2_TO_MM2, 2),
        "perimeter_mm": round(perim_mil * MIL_TO_MM, 2),
        "bbox_mil": [round(bx0, 2), round(by0, 2), round(bx1, 2), round(by1, 2)],
        "width_mm": round(bw * MIL_TO_MM, 2),
        "height_mm": round(bh * MIL_TO_MM, 2),
        "convexity_ratio": round(convexity_ratio, 4),
        "isoperimetric_quotient": round(isoperimetric_q, 4),
        "interior_cutout_count": len(poly.interiors),
        "vertex_count": n_vertices,
    }
