"""Convert EasyEDA V3 polygon & primitive definitions into Shapely 2D geometries (units: mil)."""

from __future__ import annotations

import logging
import math
from typing import Any

from shapely import affinity, make_valid
from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from .parser import (
    ArcPrimitive,
    ComponentPrimitive,
    FillPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    ViaPrimitive,
    pad_belongs_to_comp_id,
)


def _sample_arc(
    x1: float, y1: float, x2: float, y2: float, angle_deg: float, segments: int = 16
) -> list[tuple[float, float]]:
    """Sample an EasyEDA two-point arc into polyline vertices."""
    if abs(angle_deg) < 1e-6:
        return [(x2, y2)]
    dx, dy = x2 - x1, y2 - y1
    chord = math.hypot(dx, dy)
    if chord < 1e-9:
        return [(x2, y2)]
    theta = math.radians(angle_deg)
    half_sin = math.sin(abs(theta) / 2.0)
    if half_sin < 1e-9:
        return [(x2, y2)]
    radius = chord / (2.0 * half_sin)
    arc_len = radius * abs(theta)
    if segments >= 12:
        if arc_len <= 25.0:
            eff_segs = max(2, min(segments, int(math.ceil(abs(angle_deg) / 45.0))))
        elif arc_len <= 90.0:
            eff_segs = max(3, min(segments, int(math.ceil(abs(angle_deg) / 25.0))))
        else:
            eff_segs = segments
    else:
        eff_segs = max(1, segments)
    mx, my = (x1 + x2) / 2.0, (y1 + y2) / 2.0
    h = math.sqrt(max(radius * radius - (chord / 2.0) ** 2, 0.0))
    # Normal unit vector (CCW left of chord)
    nx, ny = -dy / chord, dx / chord
    sign = 1.0 if theta > 0 else -1.0
    if abs(angle_deg) > 180.0:
        sign = -sign
    cx, cy = mx + sign * h * nx, my + sign * h * ny
    a1 = math.atan2(y1 - cy, x1 - cx)
    pts: list[tuple[float, float]] = []
    for i in range(1, eff_segs + 1):
        a = a1 + theta * (i / eff_segs)
        pts.append((cx + radius * math.cos(a), cy + radius * math.sin(a)))
    return pts


def _parse_ring_coords(tokens: list[Any]) -> list[tuple[float, float]] | None:
    """Extract ring coordinate list directly from a coordinate-stream token list (None for R/CIRCLE specials)."""
    if not tokens:
        return None
    head = tokens[0]
    if head in ("R", "CIRCLE"):
        return None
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
                coords.extend(_sample_arc(sx, sy, ex, ey, angle))
                i += 3
            continue
        if i + 1 < n and not isinstance(tokens[i + 1], str):
            coords.append((float(tok), float(tokens[i + 1])))
            i += 2
        else:
            i += 1
    return coords if len(coords) >= 3 else None


def parse_single_polygon(tokens: list[Any]) -> Polygon | None:
    """Parse one EasyEDA V3 single polygon list into a Shapely Polygon."""
    if not tokens:
        return None
    head = tokens[0]
    if head == "R" and len(tokens) >= 5:
        x, y, w, h = float(tokens[1]), float(tokens[2]), float(tokens[3]), float(tokens[4])
        rot = float(tokens[5]) if len(tokens) >= 6 else 0.0
        corner_r = float(tokens[6]) if len(tokens) >= 7 else 0.0
        # Verified against official EasyEDA Pro PCB1.epcb2, watch_board, WIFI3 & RK3566:
        # (x, y) is top-left in Y-up PCB coordinates -> x in [x, x+w], y in [y-h, y]
        x0, x1 = min(x, x + w), max(x, x + w)
        y0, y1 = min(y, y - h), max(y, y - h)
        poly = box(x0, y0, x1, y1)
        max_r = min(abs(w), abs(h)) * 0.49
        r_eff = min(max(corner_r, 0.0), max_r)
        if r_eff > 1.0:
            rounded = poly.buffer(-r_eff, join_style="mitre").buffer(r_eff, quad_segs=10)
            if not rounded.is_empty and isinstance(rounded, Polygon):
                poly = rounded
        if abs(rot) > 1e-6:
            poly = affinity.rotate(poly, rot, origin=(x, y))
        return poly

    if head == "CIRCLE" and len(tokens) >= 4:
        cx, cy, r = float(tokens[1]), float(tokens[2]), float(tokens[3])
        return Point(cx, cy).buffer(abs(r), quad_segs=24)

    # Coordinate stream: [x0, y0, "L", x1, y1, ..., "ARC", angle, x2, y2, ...]
    coords: list[tuple[float, float]] = []
    i = 0
    n = len(tokens)
    mode = "L"
    while i < n:
        tok = tokens[i]
        if isinstance(tok, str):
            mode = tok.upper()
            i += 1
            if mode in ("ARC", "CARC") and i + 2 < n and coords:
                angle = float(tokens[i])
                ex, ey = float(tokens[i + 1]), float(tokens[i + 2])
                sx, sy = coords[-1]
                coords.extend(_sample_arc(sx, sy, ex, ey, angle))
                i += 3
                mode = "L"
            continue
        if i + 1 < n and not isinstance(tokens[i + 1], str):
            coords.append((float(tok), float(tokens[i + 1])))
            i += 2
        else:
            i += 1

    if len(coords) < 3:
        return None
    poly = Polygon(coords)
    if not poly.is_valid:
        poly = poly.buffer(0)
    return poly if not poly.is_empty else None


def parse_complex_polygon(complex_path: list[Any]) -> BaseGeometry | None:
    """Parse an EasyEDA V3 complex polygon [[outer], [hole1], ...] into a Shapely geometry."""
    if not complex_path:
        return None
    # Distinguish single polygon passed directly vs list of polygons
    if not isinstance(complex_path[0], list):
        return parse_single_polygon(complex_path)

    if len(complex_path) == 1:
        return parse_single_polygon(complex_path[0])

    # Fast single-GEOS-allocation path for multi-hole POURED polygons (avoids thousands of temporary Polygon allocations)
    outer_coords = _parse_ring_coords(complex_path[0])
    if outer_coords is not None:
        hole_rings: list[list[tuple[float, float]]] = []
        all_stream = True
        for sub in complex_path[1:]:
            if not sub:
                continue
            rc = _parse_ring_coords(sub)
            if rc is not None:
                hole_rings.append(rc)
            else:
                hp = parse_single_polygon(sub)
                if hp is not None and not hp.is_empty and isinstance(hp, Polygon):
                    hole_rings.append(list(hp.exterior.coords))
                elif hp is not None and not hp.is_empty:
                    all_stream = False
                    break
        if all_stream:
            try:
                cand = Polygon(outer_coords, hole_rings)
                if not cand.is_valid:
                    repaired = cand.buffer(0)
                    cand = make_valid(cand) if repaired.is_empty else repaired
                    if hasattr(cand, "geoms"):
                        poly_parts = [g for g in cand.geoms if isinstance(g, Polygon) and not g.is_empty]
                        cand = unary_union(poly_parts) if poly_parts else Polygon()
                if not cand.is_empty:
                    return cand
            except (GEOSException, ValueError, TypeError) as exc:
                logging.getLogger(__name__).debug("Compound pour polygon construction fell back to union: %s", exc)

    polys = [parse_single_polygon(sub) for sub in complex_path]
    polys = [p for p in polys if p is not None and not p.is_empty]
    if not polys:
        return None
    outer = polys[0]
    if len(polys) > 1:
        if isinstance(outer, Polygon) and all(isinstance(h, Polygon) for h in polys[1:]):
            cand = Polygon(outer.exterior.coords, [h.exterior.coords for h in polys[1:]])
            if cand.is_valid and not cand.is_empty:
                return cand
        holes_union = unary_union(polys[1:])
        outer = outer.difference(holes_union)
    return outer if not outer.is_empty else None


def poly_stroke_to_geometry(tokens: list[Any], width_mil: float = 6.0) -> BaseGeometry | None:
    """Convert an EasyEDA V3 `POLY` path (including 2-vertex or open multi-vertex copper polylines) into stroked copper geometry."""
    if not tokens:
        return None
    if isinstance(tokens[0], list):
        parts = [poly_stroke_to_geometry(sub, width_mil=width_mil) for sub in tokens if isinstance(sub, list)]
        valid = [p for p in parts if p is not None and not p.is_empty]
        return unary_union(valid) if valid else None

    half_w = max(float(width_mil) / 2.0, 0.5)
    head = tokens[0]
    if head in ("R", "CIRCLE"):
        base_poly = parse_single_polygon(tokens)
        if base_poly is None or base_poly.is_empty:
            return None
        return base_poly.exterior.buffer(half_w, cap_style="round", join_style="round")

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
                coords.extend(_sample_arc(sx, sy, ex, ey, angle))
                i += 3
            continue
        if i + 1 < n and not isinstance(tokens[i + 1], str):
            coords.append((float(tok), float(tokens[i + 1])))
            i += 2
        else:
            i += 1

    if len(coords) == 1:
        return Point(coords[0]).buffer(half_w)
    if len(coords) < 2:
        return None
    return LineString(coords).buffer(half_w, cap_style="round", join_style="round")


def line_to_geometry(line: LinePrimitive) -> BaseGeometry:
    seg = LineString([(line.start_x, line.start_y), (line.end_x, line.end_y)])
    return seg.buffer(max(line.width / 2.0, 0.1), cap_style="round", quad_segs=6)


def arc_to_linestring(arc: ArcPrimitive, segments: int = 12) -> LineString:
    pts = [(arc.start_x, arc.start_y)] + _sample_arc(
        arc.start_x, arc.start_y, arc.end_x, arc.end_y, arc.angle, segments=segments
    )
    return LineString(pts)


def arc_to_geometry(arc: ArcPrimitive, segments: int = 12) -> BaseGeometry:
    return arc_to_linestring(arc, segments=segments).buffer(max(arc.width / 2.0, 0.1), cap_style="round", quad_segs=6)


def via_to_geometry(via: ViaPrimitive) -> BaseGeometry:
    return Point(via.center_x, via.center_y).buffer(max(via.via_diameter / 2.0, 0.5), quad_segs=6)


def component_shape_polygon(doc: PcbDocument, comp: ComponentPrimitive) -> BaseGeometry | None:
    """World outline of the physical part from its footprint's component-shape layer (48); None when not provided."""
    shape = doc.footprint_shape_bboxes.get(str(comp.attrs.get("Footprint") or ""))
    if shape is None:
        return None
    body = box(*shape)
    if comp.layer_id == 2:
        body = affinity.scale(body, yfact=-1.0, origin=(0, 0))
    return affinity.translate(affinity.rotate(body, comp.angle, origin=(0, 0)), comp.x, comp.y)


def component_silk_body_polygon(doc: PcbDocument, comp: ComponentPrimitive) -> BaseGeometry | None:
    """World housing outline combining Layer 48 (`footprint_shape_bboxes`) and Layer 3/4/13/14 (`footprint_body_bboxes`)."""
    fp_u = str(comp.attrs.get("Footprint") or "")
    geoms: list[BaseGeometry] = []
    for bbox in (doc.footprint_shape_bboxes.get(fp_u), doc.footprint_body_bboxes.get(fp_u)):
        if bbox is None:
            continue
        body = box(*bbox)
        if comp.layer_id == 2:
            body = affinity.scale(body, yfact=-1.0, origin=(0, 0))
        geoms.append(affinity.translate(affinity.rotate(body, comp.angle, origin=(0, 0)), comp.x, comp.y))
    return unary_union(geoms) if geoms else None


def component_body_box(doc: PcbDocument, comp: ComponentPrimitive) -> tuple[float, float, float, float]:
    """World bbox of the physical part: all its pads plus the footprint's component-shape (layer 48) outline.

    DRC only checks copper, so placement must use this to avoid putting parts under a module or on another part.
    """
    pads = [pad_to_geometry(p) for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    geoms: list[BaseGeometry] = pads or [box(comp.x - 40.0, comp.y - 25.0, comp.x + 40.0, comp.y + 25.0)]
    body = component_shape_polygon(doc, comp)
    if body is not None:
        geoms = geoms + [body]
    return tuple(float(v) for v in unary_union(geoms).bounds)  # type: ignore[return-value]


def _union_oversized_hole(geom: BaseGeometry, pad: PadPrimitive) -> BaseGeometry:
    """Ensure pad obstacle envelope covers physical drill/slot when hole exceeds pad copper (e.g. broken MH / NPTH)."""
    hole = pad.hole
    if not isinstance(hole, dict):
        return geom
    hw = float(hole.get("width") or 0.0)
    hh = float(hole.get("height") or hw)
    if hw <= 0.1 and hh <= 0.1:
        return geom
    dp = pad.default_pad if isinstance(pad.default_pad, dict) else {}
    pw = float(dp.get("width") or 0.0)
    ph = float(dp.get("height") or 0.0)
    if hw <= pw + 1e-6 and hh <= ph + 1e-6:
        return geom
    cx, cy = pad.center_x, pad.center_y
    if abs(hw - hh) <= 1e-6:
        hgeom: BaseGeometry = Point(cx, cy).buffer(hw / 2.0, quad_segs=8)
    else:
        r = min(hw, hh) / 2.0
        span = abs(hw - hh) / 2.0
        seg = [(cx - span, cy), (cx + span, cy)] if hw >= hh else [(cx, cy - span), (cx, cy + span)]
        hgeom = LineString(seg).buffer(r, cap_style="round", quad_segs=8)
        if abs(pad.pad_angle) > 1e-6:
            hgeom = affinity.rotate(hgeom, pad.pad_angle, origin=(cx, cy))
    return geom.union(hgeom)


def pad_to_geometry(pad: PadPrimitive) -> BaseGeometry:
    dp = pad.default_pad
    if isinstance(dp, dict):
        w = max(float(dp.get("width", 20.0) or 20.0), 0.1)
        h = max(float(dp.get("height", 20.0) or 20.0), 0.1)
        cx, cy = pad.center_x, pad.center_y
        ptype = str(dp.get("padType", "RECT")).upper()
        if ptype == "OVAL" or (ptype == "ROUND" and abs(w - h) > 1e-6):
            r = min(w, h) / 2.0
            span = abs(w - h)
            if span <= 1e-6:
                geom: BaseGeometry = Point(cx, cy).buffer(r, quad_segs=8)
            elif w >= h:
                hs = span / 2.0
                geom = LineString([(cx - hs, cy), (cx + hs, cy)]).buffer(r, cap_style="round", quad_segs=8)
            else:
                hs = span / 2.0
                geom = LineString([(cx, cy - hs), (cx, cy + hs)]).buffer(r, cap_style="round", quad_segs=8)
            if abs(pad.pad_angle) > 1e-6 and span > 1e-6:
                geom = affinity.rotate(geom, pad.pad_angle, origin=(cx, cy))
            return _union_oversized_hole(geom, pad)
        if ptype in ("ELLIPSE", "ROUND"):
            if abs(w - h) <= 1e-6:
                return _union_oversized_hole(Point(cx, cy).buffer(w / 2.0, quad_segs=8), pad)
            unit = Point(cx, cy).buffer(1.0, quad_segs=8)
            geom = affinity.scale(unit, xfact=w / 2.0, yfact=h / 2.0, origin=(cx, cy))
            if abs(pad.pad_angle) > 1e-6:
                geom = affinity.rotate(geom, pad.pad_angle, origin=(cx, cy))
            return _union_oversized_hole(geom, pad)
        raw_r = float(dp.get("radius") or 0.0)
        if raw_r > 1e-6:
            r = min(raw_r, min(w, h) / 2.0)
            ihw = max(w / 2.0 - r, 0.0)
            ihh = max(h / 2.0 - r, 0.0)
            if ihw <= 1e-6 and ihh <= 1e-6:
                geom = Point(cx, cy).buffer(r, quad_segs=8)
            elif ihw <= 1e-6:
                geom = LineString([(cx, cy - ihh), (cx, cy + ihh)]).buffer(r, cap_style="round", quad_segs=8)
            elif ihh <= 1e-6:
                geom = LineString([(cx - ihw, cy), (cx + ihw, cy)]).buffer(r, cap_style="round", quad_segs=8)
            else:
                geom = box(cx - ihw, cy - ihh, cx + ihw, cy + ihh).buffer(r, join_style="round", quad_segs=8)
        else:
            geom = box(cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0)
        if abs(pad.pad_angle) > 1e-6:
            geom = affinity.rotate(geom, pad.pad_angle, origin=(cx, cy))
        return _union_oversized_hole(geom, pad)
    return _union_oversized_hole(Point(pad.center_x, pad.center_y).buffer(12.0), pad)


_GROUND_EXACT_NAMES = {"GND", "AGND", "DGND", "PGND", "RF_GND", "GND_RF", "VSS", "CHASSIS_GND", "SGND", "EGND", "MGND"}


def is_ground_net_name(net_name: str) -> bool:
    """Return True if net_name represents any ground domain (GND, AGND, DGND, PGND, RF_GND, etc.)."""
    u = (net_name or "").strip().upper()
    if not u:
        return False
    return u in _GROUND_EXACT_NAMES or u.endswith("_GND") or u.startswith("GND")


def fill_to_geometry(fill: FillPrimitive) -> BaseGeometry:
    """Convert a copper-layer solid/grid FILL primitive into a 2D Shapely polygon."""
    cached = getattr(fill, "_cached_geom", None)
    ckey = (fill.width, len(fill.path))
    if cached is not None and getattr(fill, "_cached_geom_key", None) == ckey:
        return cached
    g = parse_complex_polygon(fill.path)
    if g is None or g.is_empty:
        res: BaseGeometry = Polygon()
    else:
        if fill.width > 0.0:
            g = g.buffer(fill.width / 2.0, cap_style="round", join_style="round", quad_segs=4)
        if len(fill.path) > 40:
            g = g.simplify(0.5, preserve_topology=True)
        res = g
    try:
        setattr(fill, "_cached_geom", res)
        setattr(fill, "_cached_geom_key", ckey)
    except (AttributeError, TypeError) as exc:
        logging.getLogger(__name__).debug("Unable to cache geometry on fill object: %s", exc)
    return res


def build_layer_copper_geometry(doc: PcbDocument, layer_id: int, net_name: str = "GND") -> BaseGeometry:
    """Build unioned actual poured + solid FILL copper geometry on a given layer for a given net (case-insensitive)."""
    target_u = (net_name or "").strip().upper()
    cache: dict[tuple[int, str, int, int, int], BaseGeometry] | None = getattr(doc, "_layer_copper_geom_cache", None)
    if cache is None:
        cache = {}
        setattr(doc, "_layer_copper_geom_cache", cache)
    cache_key = (int(layer_id), target_u, len(doc.pours), len(doc.poured), len(doc.fills))
    cached_geom = cache.get(cache_key)
    if cached_geom is not None:
        return cached_geom

    geoms: list[BaseGeometry] = []
    matching_pour_ids = {
        pid for pid, pr in doc.pours.items() if pr.layer_id == layer_id and pr.net_name.strip().upper() == target_u
    }

    used_poured_targets: set[str] = set()
    for pd in doc.poured.values():
        if pd.target_pour_id in matching_pour_ids:
            used_poured_targets.add(pd.target_pour_id)
            parent_poly = parse_complex_polygon(doc.pours[pd.target_pour_id].path)
            raw_islands: list[tuple[BaseGeometry, bool]] = []
            for fill in pd.fills:
                if fill.get("fill") is False:
                    continue
                fpath = fill.get("path") or []
                g = parse_complex_polygon(fpath)
                if g is not None and not g.is_empty:
                    is_dense = isinstance(fpath, list) and len(fpath) > 600
                    raw_islands.append((g, is_dense))

            if not raw_islands:
                continue

            # EasyEDA Pro v4.1 stores POURED.pourFill in 10-mil (0.01 inch) units while POUR/LINE use 1-mil units.
            # Decide 10x scaling ONCE across the entire POURED record so split small islands scale uniformly!
            needs_10x = False
            if parent_poly is not None and not parent_poly.is_empty:
                px0, py0, px1, py1 = parent_poly.bounds
                parent_span = max(px1 - px0, py1 - py0)
                if parent_span > 50.0:
                    ibounds = [g.bounds for g, _ in raw_islands]
                    ox0 = min(b[0] for b in ibounds)
                    oy0 = min(b[1] for b in ibounds)
                    ox1 = max(b[2] for b in ibounds)
                    oy1 = max(b[3] for b in ibounds)
                    overall_span = max(ox1 - ox0, oy1 - oy0)
                    parent_env = box(px0 - 50.0, py0 - 50.0, px1 + 50.0, py1 + 50.0)
                    raw_box_1x = box(ox0, oy0, ox1, oy1)
                    raw_box_10x = box(ox0 * 10.0, oy0 * 10.0, ox1 * 10.0, oy1 * 10.0)
                    cov_1x = raw_box_1x.intersection(parent_env).area / max(raw_box_1x.area, 1e-6)
                    cov_10x = raw_box_10x.intersection(parent_env).area / max(raw_box_10x.area, 1e-6)
                    span_ratio_10x = overall_span > 1.0 and 6.0 <= (parent_span / overall_span) <= 15.0
                    if (span_ratio_10x and cov_10x >= 0.5) or (cov_10x >= 0.85 and cov_1x < 0.25):
                        needs_10x = True

            for g, is_dense in raw_islands:
                if needs_10x:
                    g = affinity.scale(g, xfact=10.0, yfact=10.0, origin=(0.0, 0.0))
                if is_dense:
                    g = g.simplify(0.5, preserve_topology=True)
                if not g.is_empty:
                    geoms.append(g)

    # Fallback: if a POUR exists without a cached POURED result yet, use its outline path
    for pid in matching_pour_ids - used_poured_targets:
        g = parse_complex_polygon(doc.pours[pid].path)
        if g is not None and not g.is_empty:
            geoms.append(g)

    # Also union conductive solid/grid FILL regions (e.g. LDO/DC-DC thermal heatsink copper fills)
    for fl in doc.fills.values():
        if fl.layer_id == layer_id and fl.net_name.strip().upper() == target_u and fl.fill_style in (0, 1, 2):
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                geoms.append(fg)

    if not geoms:
        res_geom: BaseGeometry = Polygon()
    elif len(geoms) == 1:
        res_geom = geoms[0]
    else:
        res_geom = unary_union(geoms)
    cache[cache_key] = res_geom
    return res_geom


def build_layer_ground_domains(doc: PcbDocument, layer_id: int) -> dict[str, BaseGeometry]:
    """Return {net_name: copper_polygon} for every ground domain (GND/AGND/DGND/PGND/...) poured/filled on layer_id."""
    gcache: dict[tuple[int, int, int, int], dict[str, BaseGeometry]] | None = getattr(doc, "_layer_gnd_domains_cache", None)
    if gcache is None:
        gcache = {}
        setattr(doc, "_layer_gnd_domains_cache", gcache)
    gkey = (int(layer_id), len(doc.pours), len(doc.poured), len(doc.fills))
    cached_doms = gcache.get(gkey)
    if cached_doms is not None:
        return dict(cached_doms)

    gnd_nets: dict[str, str] = {}
    for pr in doc.pours.values():
        if pr.layer_id == layer_id and is_ground_net_name(pr.net_name):
            gnd_nets.setdefault(pr.net_name.strip().upper(), pr.net_name.strip())
    for fl in doc.fills.values():
        if fl.layer_id == layer_id and is_ground_net_name(fl.net_name):
            gnd_nets.setdefault(fl.net_name.strip().upper(), fl.net_name.strip())
    domains: dict[str, BaseGeometry] = {}
    for _, disp_name in sorted(gnd_nets.items()):
        g = build_layer_copper_geometry(doc, layer_id, disp_name)
        if not g.is_empty:
            domains[disp_name] = g
    gcache[gkey] = dict(domains)
    return domains


def build_layer_any_ground_geometry(doc: PcbDocument, layer_id: int) -> BaseGeometry:
    """Union copper pours & solid fills across ALL ground domains (GND, AGND, DGND, PGND, RF_GND) on layer_id.

    Note: Physical split moats between separate AGND and DGND polygons remain open air gaps in the union,
    so traces crossing an AGND<->DGND moat are still caught while boards naming their plane 'DGND' or 'AGND'
    never suffer false 'missing GND plane' alarms!
    """
    acache: dict[tuple[int, int, int, int], BaseGeometry] | None = getattr(doc, "_layer_any_gnd_cache", None)
    if acache is None:
        acache = {}
        setattr(doc, "_layer_any_gnd_cache", acache)
    akey = (int(layer_id), len(doc.pours), len(doc.poured), len(doc.fills))
    cached_any = acache.get(akey)
    if cached_any is not None:
        return cached_any

    domains = build_layer_ground_domains(doc, layer_id)
    if not domains:
        res: BaseGeometry = Polygon()
    elif len(domains) == 1:
        res = next(iter(domains.values()))
    else:
        res = unary_union(list(domains.values()))
    acache[akey] = res
    return res
