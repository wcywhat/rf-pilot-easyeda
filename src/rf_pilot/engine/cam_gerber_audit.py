"""Pure-Python CAM Gerber (RS-274X) & Excellon Drill Visual & Post-Drill Audit Engine.

Clean-room Shapely + Pillow verification engine for last-mile fabrication sign-off:
1. RS-274X Gerber (`parse_gerber_layer`) & Excellon drill (`parse_excellon_drill`) parsers,
   `.zip`/directory loader (`load_cam_gerber_pack`), and explicit `.epcb2`/`.eprj3`/`.epro2`
   CAM projection fallback (`project_epcb2_to_cam_layers`, tagged `source_mode`).
2. Post-drill copper-neck erosion & PTH annular-ring audit (`audit_post_drill_copper_neck`).
3. Solder-mask opening vs silkscreen collision audit (`audit_solder_mask_vs_silkscreen`).
4. High-DPI Top assembly, Horizontally Flipped Bottom assembly (`X -> xmax + xmin - X`),
   mask-vs-silk overlay, and local zoom crops (`render_cam_assembly_views`, `render_cam_zoom_crop`).
"""

from __future__ import annotations

import math, tempfile
from pathlib import Path
from typing import Any, Callable
from PIL import Image, ImageDraw, ImageFont
from shapely.errors import GEOSException
from shapely.geometry import Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.strtree import STRtree
from .cam_gerber_parser import (
    logger,
    _SEV_RANK,
    GerberAperture,
    DrillHit,
    GerberLayerData,
    CamGerberPack,
    CamAuditFinding,
    _safe_valid,
    _extract_polygons,
    _safe_union,
    _chunked_union,
    _safe_diff,
    parse_gerber_layer,
    parse_excellon_drill,
    project_epcb2_to_cam_layers,
    load_cam_gerber_pack,
)

__all__ = [
    "logger",
    "GerberAperture",
    "DrillHit",
    "GerberLayerData",
    "CamGerberPack",
    "CamAuditFinding",
    "parse_gerber_layer",
    "parse_excellon_drill",
    "project_epcb2_to_cam_layers",
    "load_cam_gerber_pack",
    "audit_post_drill_copper_neck",
    "audit_solder_mask_vs_silkscreen",
    "render_cam_zoom_crop",
    "render_cam_assembly_views",
    "audit_cam_gerber_pack",
]


def _measure_sliver_width_mm(sliver: Polygon, upper_bound_mm: float) -> float:
    lo, hi = 0.0, max(upper_bound_mm * 0.5, 0.005)
    for _ in range(6):
        mid = 0.5 * (lo + hi)
        try:
            er = sliver.buffer(-mid, quad_segs=6)
        except (GEOSException, ValueError):
            er = Polygon()
        if not er.is_empty:
            lo = mid
        else:
            hi = mid
    return round(2.0 * lo, 4)


def audit_post_drill_copper_neck(
    cam_pack: CamGerberPack, *, min_copper_neck_mm: float = 0.10, min_annular_ring_mm: float = 0.05,
) -> dict[str, Any]:
    """Audit PTH annular rings and post-drill morphological copper-neck erosion on all copper layers."""
    copper_layers = [(n, l) for n, l in sorted(cam_pack.layers.items()) if n.endswith("_copper") and not l.geometry.is_empty]
    drills = cam_pack.drills
    findings: list[CamAuditFinding] = []
    highlights: dict[str, list[BaseGeometry]] = {}
    min_ring: float | None = None
    min_neck: float | None = None

    if not copper_layers or not drills:
        return {
            "findings": [], "highlight_geoms": {},
            "summary": {
                "layers_audited": [n for n, _ in copper_layers], "broken_annular_ring_count": 0,
                "copper_neck_erosion_count": 0, "critical_count": 0, "warning_count": 0,
                "min_observed_annular_ring_mm": None, "min_observed_neck_width_mm": None,
                "min_annular_ring_threshold_mm": min_annular_ring_mm, "min_copper_neck_threshold_mm": min_copper_neck_mm,
            },
        }

    drill_geoms = [d.to_geometry(16) for d in drills]
    cluster_polys = _extract_polygons(_chunked_union([dg.buffer(max(1.2, d.diameter_mm * 1.5), cap_style="square", join_style="mitre") for d, dg in zip(drills, drill_geoms)]))
    drill_tree = STRtree(drill_geoms)
    half_neck = 0.5 * max(min_copper_neck_mm, 0.02)

    for layer_name, lyr in copper_layers:
        is_outer = layer_name in ("top_copper", "bottom_copper")
        copper_polys = _extract_polygons(lyr.geometry)
        if not copper_polys:
            continue
        copper_tree = STRtree(copper_polys)
        layer_hl: list[BaseGeometry] = []
        healthy_pth: list[BaseGeometry] = []

        # A. PTH Annular Ring Check
        for d, dg in zip(drills, drill_geoms):
            if not d.plated:
                continue
            req = max(min_annular_ring_mm, 0.075) if (d.diameter_mm > 0.50 and min_annular_ring_mm <= 0.075) else min_annular_ring_mm
            srad = max(req * 3.0, 0.35)
            sbox = dg.buffer(srad)
            cidx = copper_tree.query(sbox)
            c_loc = _chunked_union([copper_polys[int(i)] for i in cidx]).intersection(sbox) if len(cidx) else Polygon()
            if not is_outer and (c_loc.is_empty or c_loc.distance(dg) > 0.015):
                continue
            if c_loc.is_empty:
                ring_mm, breakout = 0.0, True
            else:
                non_cu = _safe_diff(sbox, _safe_union([c_loc, dg]))
                ring_mm = float(dg.distance(non_cu)) if not non_cu.is_empty else srad
                breakout = ring_mm <= 0.002 or _safe_diff(dg, c_loc).area > 1e-4
            min_ring = ring_mm if (min_ring is None or ring_mm < min_ring) else min_ring
            if ring_mm < req - 1e-4:
                mx, my = d.midpoint_mm
                sev = "CRITICAL" if (breakout or ring_mm < 0.048) else "WARNING"
                findings.append(CamAuditFinding(
                    "CAM_POST_DRILL_BROKEN_ANNULAR_RING", sev, layer_name, (mx, my),
                    f"{layer_name} PTH drill {d.tool_code} (dia {d.diameter_mm:.2f} mm) at ({mx:.2f}, {my:.2f}) mm has {'breakout / ' if breakout else ''}{ring_mm:.3f} mm annular ring (< {req:.3f} mm).",
                    {"measured_annular_ring_mm": round(ring_mm, 4), "required_annular_ring_mm": round(req, 4), "drill_diameter_mm": round(d.diameter_mm, 4), "breakout": bool(breakout), "tool_code": d.tool_code},
                ))
                layer_hl.append(dg.buffer(0.25))
            else:
                healthy_pth.append(dg)

        # B. Spatial-Chunked Post-Drill Morphological Copper-Neck Erosion Check
        healthy_tree = STRtree(healthy_pth) if healthy_pth else None
        for roi in cluster_polys:
            roi_pad = roi.buffer(min_copper_neck_mm * 1.5)
            cidx, didx = copper_tree.query(roi_pad), drill_tree.query(roi_pad)
            if not len(cidx) or not len(didx):
                continue
            c_loc = _chunked_union([copper_polys[int(i)] for i in cidx]).intersection(roi_pad)
            if c_loc.is_empty:
                continue
            roi_drills = _chunked_union([drill_geoms[int(i)] for i in didx])
            post_drill = _safe_diff(c_loc, roi_drills)
            if post_drill.is_empty:
                continue
            try:
                eroded = _safe_valid(post_drill.buffer(-half_neck, join_style="mitre", mitre_limit=2.0, quad_segs=8))
                opened = _safe_valid(eroded.buffer(half_neck + 0.004, join_style="round", quad_segs=8)) if not eroded.is_empty else Polygon()
                # Baseline: slivers that already exist WITHOUT drills (pour corners, ROI clip edges, board-edge pour tips)
                pre_eroded = _safe_valid(c_loc.buffer(-half_neck, join_style="mitre", mitre_limit=2.0, quad_segs=8))
                pre_opened = _safe_valid(pre_eroded.buffer(half_neck + 0.004, join_style="round", quad_segs=8)) if not pre_eroded.is_empty else Polygon()
                pre_slivers = _safe_diff(c_loc, pre_opened)
            except (GEOSException, ValueError) as exc:
                logger.debug("Morphological opening failed on %s ROI: %s", layer_name, exc)
                continue
            # Only slivers genuinely CREATED by drilling (post-drill residue minus pre-existing residue), adjacent to a hole
            drill_induced = _safe_diff(_safe_diff(post_drill, opened), pre_slivers.buffer(0.01) if not pre_slivers.is_empty else Polygon())
            slivers = [
                s for s in _extract_polygons(drill_induced.intersection(roi))
                if s.distance(roi_drills) <= max(0.05, min_copper_neck_mm)
            ]
            if not slivers:
                continue
            for blob in _extract_polygons(_chunked_union([s.buffer(0.18) for s in slivers])):
                parts = [s for s in slivers if s.intersects(blob)]
                if not parts:
                    continue
                msliv = _chunked_union(parts)
                sarea = float(msliv.area)
                sx0, sy0, sx1, sy1 = msliv.bounds
                span = math.hypot(sx1 - sx0, sy1 - sy0)
                if sarea < 0.003 or span < max(0.08, min_copper_neck_mm * 0.8):
                    continue
                if healthy_tree is not None:
                    nh = healthy_tree.query(msliv.buffer(0.02))
                    if len(nh) == 1 and len(drill_tree.query(msliv.buffer(min_copper_neck_mm * 2.5))) == 1 and healthy_pth[int(nh[0])].buffer(min_copper_neck_mm + 0.015).contains(msliv):
                        continue
                rep = max(parts, key=lambda g: g.area)
                nw = _measure_sliver_width_mm(rep, min_copper_neck_mm)
                min_neck = nw if (min_neck is None or nw < min_neck) else min_neck
                orph = bool(eroded.is_empty or msliv.distance(eroded) > 0.01)
                # CRITICAL only for a genuinely shredded neck (< half the minimum); orphaned residue alone is a WARNING
                sev = "CRITICAL" if nw < 0.5 * min_copper_neck_mm else "WARNING"
                pt = rep.representative_point()
                findings.append(CamAuditFinding(
                    "CAM_POST_DRILL_COPPER_NECK_EROSION", sev, layer_name, (float(pt.x), float(pt.y)),
                    f"{layer_name} post-drill copper neck/sliver at ({pt.x:.2f}, {pt.y:.2f}) mm eroded to ~{nw:.3f} mm (< {min_copper_neck_mm:.3f} mm, area {sarea:.3f} mm²).",
                    {"measured_neck_width_mm": round(nw, 4), "min_copper_neck_mm": round(min_copper_neck_mm, 4), "sliver_area_mm2": round(sarea, 4), "sliver_span_mm": round(span, 4), "orphaned_copper_island": orph},
                ))
                layer_hl.append(msliv)
        if layer_hl:
            highlights[layer_name] = layer_hl

    findings.sort(key=lambda f: (_SEV_RANK.get(f.severity, 9), f.layer, f.location_mm[0], f.location_mm[1]))
    return {
        "findings": findings, "highlight_geoms": highlights,
        "summary": {
            "layers_audited": [n for n, _ in copper_layers],
            "broken_annular_ring_count": sum(1 for f in findings if f.code == "CAM_POST_DRILL_BROKEN_ANNULAR_RING"),
            "copper_neck_erosion_count": sum(1 for f in findings if f.code == "CAM_POST_DRILL_COPPER_NECK_EROSION"),
            "critical_count": sum(1 for f in findings if f.severity == "CRITICAL"),
            "warning_count": sum(1 for f in findings if f.severity == "WARNING"),
            "min_observed_annular_ring_mm": round(min_ring, 4) if min_ring is not None else None,
            "min_observed_neck_width_mm": round(min_neck, 4) if min_neck is not None else None,
            "min_annular_ring_threshold_mm": round(min_annular_ring_mm, 4),
            "min_copper_neck_threshold_mm": round(min_copper_neck_mm, 4),
        },
    }


def audit_solder_mask_vs_silkscreen(
    cam_pack: CamGerberPack, *, min_overlap_area_mm2: float = 0.015, cluster_radius_mm: float = 0.80,
) -> dict[str, Any]:
    """Detect Top/Bottom silkscreen ink colliding with exposed solder mask openings."""
    findings: list[CamAuditFinding] = []
    collisions: dict[str, BaseGeometry] = {}
    counts, total_area = {"Top": 0, "Bottom": 0}, 0.0

    for side, mk, sk in (("Top", "top_solder_mask", "top_silkscreen"), ("Bottom", "bottom_solder_mask", "bottom_silkscreen")):
        mlyr, slyr = cam_pack.layers.get(mk), cam_pack.layers.get(sk)
        if mlyr is None or slyr is None or mlyr.geometry.is_empty or slyr.geometry.is_empty:
            continue
        try:
            raw_ov = _safe_valid(slyr.geometry.intersection(mlyr.geometry))
        except (GEOSException, ValueError) as exc:
            logger.debug("Silk/mask intersection fallback on %s: %s", side, exc)
            raw_ov = _safe_valid(_safe_valid(slyr.geometry).intersection(_safe_valid(mlyr.geometry)))
        polys = _extract_polygons(raw_ov)
        if not polys:
            continue
        kept: list[BaseGeometry] = []
        for blob in _extract_polygons(_chunked_union([p.buffer(cluster_radius_mm * 0.5) for p in polys])):
            grp = [p for p in polys if p.intersects(blob)]
            area = sum(p.area for p in grp)
            if area < min_overlap_area_mm2:
                continue
            merged = _chunked_union(grp)
            kept.append(merged)
            c = merged.centroid
            counts[side] += 1
            total_area += area
            findings.append(CamAuditFinding(
                "CAM_SILKSCREEN_ON_SOLDER_MASK", "WARNING", side, (float(c.x), float(c.y)),
                f"{side} silkscreen overlaps solder mask opening at ({c.x:.2f}, {c.y:.2f}) mm (overlap {area:.3f} mm², {len(grp)} fragment(s)).",
                {"side": side, "overlap_area_mm2": round(area, 4), "fragment_count": len(grp), "bbox_mm": [round(float(v), 3) for v in merged.bounds]},
            ))
        if kept:
            collisions[side] = _chunked_union(kept)

    findings.sort(key=lambda f: (-float(f.metrics.get("overlap_area_mm2", 0.0)), f.layer))
    return {
        "findings": findings, "collision_geoms": collisions,
        "summary": {
            "top_collision_count": counts["Top"], "bottom_collision_count": counts["Bottom"],
            "total_collision_count": counts["Top"] + counts["Bottom"],
            "total_overlap_area_mm2": round(total_area, 4), "min_overlap_area_mm2": round(min_overlap_area_mm2, 4),
        },
    }


def _load_cam_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    px = max(10, int(size_px))
    for name in ("msyhbd.ttc", "msyh.ttc", "simhei.ttf", "consolab.ttf", "consola.ttf", "arialbd.ttf", "arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, px)
        except OSError:
            continue
    return ImageFont.load_default()


def _make_cam_transform(
    view_bounds: tuple[float, float, float, float], board_bounds: tuple[float, float, float, float],
    w_px: int, h_px: int, *, flip_x: bool = False,
) -> tuple[Callable[[float, float], tuple[float, float]], float]:
    vx0, vy0, vx1, vy1 = view_bounds
    bx0, _, bx1, _ = board_bounds
    mx0, mx1 = (bx0 + bx1 - vx1, bx0 + bx1 - vx0) if flip_x else (vx0, vx1)
    sx, sy = max(mx1 - mx0, 1.0), max(vy1 - vy0, 1.0)
    avail_w, avail_h = max(w_px - 56, 64), max(h_px - 138, 64)
    scale = min(avail_w / sx, avail_h / sy)
    ox = 28.0 + 0.5 * (avail_w - sx * scale)
    bottom_y = 72.0 + 0.5 * (avail_h - sy * scale) + sy * scale
    if flip_x:
        return (lambda x, y: (ox + ((bx0 + bx1 - x) - mx0) * scale, bottom_y - (y - vy0) * scale)), scale
    return (lambda x, y: (ox + (x - mx0) * scale, bottom_y - (y - vy0) * scale)), scale


def _composite_geom_rgba(
    img: Image.Image, geom: BaseGeometry | None, tx: Callable[[float, float], tuple[float, float]],
    fill_rgba: tuple[int, int, int, int], *, outline_rgba: tuple[int, int, int, int] | None = None,
    outline_width: int = 1, clip_box: BaseGeometry | None = None,
) -> None:
    if geom is None or geom.is_empty:
        return
    polys = _extract_polygons(geom.intersection(clip_box) if clip_box is not None else geom)
    if not polys:
        return
    polys.sort(key=lambda p: p.area, reverse=True)
    mask = Image.new("L", img.size, 0)
    mdraw = ImageDraw.Draw(mask)
    for poly in polys:
        ext = [tx(x, y) for x, y in poly.exterior.coords]
        if len(ext) >= 3:
            mdraw.polygon(ext, fill=255)
        for hole in poly.interiors:
            hpts = [tx(x, y) for x, y in hole.coords]
            if len(hpts) >= 3:
                mdraw.polygon(hpts, fill=0)
    if fill_rgba[3] < 255:
        a = fill_rgba[3]
        mask = mask.point(lambda v: (v * a) // 255)
    img.paste(Image.new("RGBA", img.size, (fill_rgba[0], fill_rgba[1], fill_rgba[2], 255)), (0, 0), mask)
    if outline_rgba is not None:
        odraw = ImageDraw.Draw(img, "RGBA")
        for poly in polys:
            ext = [tx(x, y) for x, y in poly.exterior.coords]
            if len(ext) >= 3:
                odraw.line(ext, fill=outline_rgba, width=outline_width)


def _draw_chrome_and_scalebar(
    img: Image.Image, title: str, scale_px_per_mm: float, legend_items: list[tuple[str, tuple[int, int, int]]], badge: str = "",
) -> None:
    w, h = img.size
    draw = ImageDraw.Draw(img, "RGBA")
    draw.rectangle([0, 0, w, 40], fill=(15, 23, 42, 240))
    draw.rectangle([0, h - 36, w, h], fill=(15, 23, 42, 240))
    draw.text((14, 11), title, fill=(241, 245, 249, 255), font=_load_cam_font(15))
    if badge:
        bw = max(140, len(badge) * 8 + 20)
        draw.rectangle([w - bw - 12, 7, w - 12, 33], fill=(180, 83, 9, 230), outline=(251, 191, 36, 255))
        draw.text((w - bw - 2, 12), badge, fill=(255, 251, 235, 255), font=_load_cam_font(12))
    target_mm = 110.0 / max(scale_px_per_mm, 1e-3)
    nice_mm = next((c for c in reversed((0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0)) if c <= target_mm), 0.2)
    bar_px, bx, by = max(24, int(round(nice_mm * scale_px_per_mm))), 16, h - 18
    draw.line([(bx, by), (bx + bar_px, by)], fill=(248, 250, 252, 255), width=3)
    draw.line([(bx, by - 5), (bx, by + 5)], fill=(248, 250, 252, 255), width=2)
    draw.line([(bx + bar_px, by - 5), (bx + bar_px, by + 5)], fill=(248, 250, 252, 255), width=2)
    draw.text((bx + bar_px + 8, h - 25), f"{nice_mm:g} mm", fill=(226, 232, 240, 255), font=_load_cam_font(12))
    lx, f_leg = max(bx + bar_px + 90, 210), _load_cam_font(12)
    for label, rgb in legend_items:
        if lx > w - 110:
            break
        draw.rectangle([lx, h - 23, lx + 12, h - 11], fill=(rgb[0], rgb[1], rgb[2], 255), outline=(203, 213, 225, 255))
        draw.text((lx + 17, h - 24), label, fill=(226, 232, 240, 255), font=f_leg)
        lx += 26 + len(label) * 8


def _draw_cam_scene(
    cam_pack: CamGerberPack, view_bounds: tuple[float, float, float, float], out_path: Path, *,
    side: str = "top", copper_layer_name: str | None = None, flip_x: bool = False, overlay_mode: bool = False,
    hotspots: list[CamAuditFinding] | None = None, highlight_geom: BaseGeometry | None = None,
    title: str = "", width_px: int = 1400, height_px: int = 1000,
) -> Path:
    img = Image.new("RGBA", (width_px, height_px), (11, 15, 23, 255))
    tx, scale = _make_cam_transform(view_bounds, cam_pack.board_bounds_mm, width_px, height_px, flip_x=flip_x)
    clip = box(view_bounds[0] - 0.5, view_bounds[1] - 0.5, view_bounds[2] + 0.5, view_bounds[3] + 0.5)
    draw = ImageDraw.Draw(img, "RGBA")
    span = max(view_bounds[2] - view_bounds[0], view_bounds[3] - view_bounds[1])
    step = 0.5 if span <= 12.0 else (2.0 if span <= 40.0 else 5.0)
    gx, gy = math.floor(view_bounds[0] / step) * step, math.floor(view_bounds[1] / step) * step
    while gx <= view_bounds[2]:
        draw.line([tx(gx, view_bounds[1]), tx(gx, view_bounds[3])], fill=(26, 35, 50, 255), width=1)
        gx += step
    while gy <= view_bounds[3]:
        draw.line([tx(view_bounds[0], gy), tx(view_bounds[2], gy)], fill=(26, 35, 50, 255), width=1)
        gy += step

    if cam_pack.board_outline is not None and not cam_pack.board_outline.is_empty:
        _composite_geom_rgba(img, cam_pack.board_outline, tx, (16, 26, 34, 255) if overlay_mode else (14, 52, 34, 255), outline_rgba=(217, 70, 239, 255), outline_width=2, clip_box=clip)

    is_inner = bool(copper_layer_name and "inner" in copper_layer_name.lower())
    ckey = copper_layer_name or ("bottom_copper" if side == "bottom" else "top_copper")
    c_rgb = (16, 185, 129) if is_inner else ((59, 130, 246) if side == "bottom" else (217, 119, 6))
    if not overlay_mode and (clyr := cam_pack.layers.get(ckey)) is not None:
        _composite_geom_rgba(img, clyr.geometry, tx, (c_rgb[0], c_rgb[1], c_rgb[2], 230), clip_box=clip)
    if not is_inner:
        mlyr = cam_pack.layers.get("bottom_solder_mask" if side == "bottom" else "top_solder_mask")
        slyr = cam_pack.layers.get("bottom_silkscreen" if side == "bottom" else "top_silkscreen")
        if mlyr is not None:
            _composite_geom_rgba(img, mlyr.geometry, tx, (56, 189, 248, 170) if overlay_mode else (234, 179, 8, 155), outline_rgba=(125, 211, 252, 220) if overlay_mode else (254, 240, 138, 180), clip_box=clip)
        if slyr is not None:
            _composite_geom_rgba(img, slyr.geometry, tx, (250, 204, 21, 235) if overlay_mode else (248, 250, 252, 245), clip_box=clip)

    if not overlay_mode:
        d_pth = [d.to_geometry(12) for d in cam_pack.drills if d.plated and clip.intersects(Point(d.x_mm, d.y_mm).buffer(d.diameter_mm + 2.0))]
        d_npth = [d.to_geometry(12) for d in cam_pack.drills if (not d.plated) and clip.intersects(Point(d.x_mm, d.y_mm).buffer(d.diameter_mm + 2.0))]
        if d_pth:
            _composite_geom_rgba(img, _chunked_union(d_pth), tx, (10, 14, 22, 255), outline_rgba=(203, 213, 225, 220), clip_box=clip)
        if d_npth:
            _composite_geom_rgba(img, _chunked_union(d_npth), tx, (5, 8, 14, 255), outline_rgba=(249, 115, 22, 240), outline_width=2, clip_box=clip)
    if highlight_geom is not None and not highlight_geom.is_empty:
        _composite_geom_rgba(img, highlight_geom, tx, (239, 68, 68, 245), outline_rgba=(254, 202, 202, 255), outline_width=2, clip_box=clip)
    if hotspots:
        hdraw, f_tag = ImageDraw.Draw(img, "RGBA"), _load_cam_font(11)
        for idx, h in enumerate(hotspots[:20], start=1):
            px, py = tx(h.location_mm[0], h.location_mm[1])
            rr = 14 if h.severity == "CRITICAL" else 11
            hdraw.ellipse([px - rr, py - rr, px + rr, py + rr], outline=(239, 68, 68, 255) if h.severity == "CRITICAL" else (249, 115, 22, 255), width=3)
            hdraw.text((px + rr + 3, py - 7), f"#{idx}", fill=(254, 226, 226, 255), font=f_tag)

    legend = (
        [("Mask Open", (56, 189, 248)), ("Silkscreen", (250, 204, 21)), ("Collision", (239, 68, 68))]
        if overlay_mode
        else ([(ckey, c_rgb), ("PTH/NPTH", (148, 163, 184)), ("Hotspot", (239, 68, 68))] if is_inner else [("Copper", c_rgb), ("Mask Open", (234, 179, 8)), ("Silk", (248, 250, 252)), ("PTH/NPTH", (148, 163, 184)), ("Hotspot", (239, 68, 68))])
    )
    _draw_chrome_and_scalebar(img, title, scale, legend, "MIRRORED X (BOTTOM VIEW)" if flip_x else f"MODE: {cam_pack.source_mode}")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.convert("RGB").save(out_path, format="PNG")
    return out_path


def render_cam_zoom_crop(
    cam_pack: CamGerberPack, center_mm: tuple[float, float], radius_mm: float = 4.0, out_path: str | Path = "cam_zoom.png", *,
    layer: str = "top", flip_x: bool = False, highlight_geom: BaseGeometry | None = None,
    title: str = "", width_px: int = 900, height_px: int = 900,
) -> Path:
    """Render a reusable high-DPI local CAM zoom crop around `center_mm` (±`radius_mm`)."""
    cx, cy, r = float(center_mm[0]), float(center_mm[1]), max(float(radius_mm), 0.5)
    low = layer.lower()
    side = "bottom" if "bottom" in low else "top"
    clayer = layer if layer in cam_pack.layers else ("bottom_copper" if side == "bottom" else "top_copper")
    view = (cx - r, cy - r, cx + r, cy + r)
    out = _draw_cam_scene(
        cam_pack, view, Path(out_path), side=side, copper_layer_name=clayer, flip_x=flip_x,
        highlight_geom=highlight_geom, title=title or f"CAM Zoom ({layer}) @ ({cx:.2f}, {cy:.2f}) mm ±{r:.1f} mm",
        width_px=width_px, height_px=height_px,
    )
    with Image.open(out) as im:
        rgba = im.convert("RGBA")
        tx, _ = _make_cam_transform(view, cam_pack.board_bounds_mm, width_px, height_px, flip_x=flip_x)
        px, py = tx(cx, cy)
        cd = ImageDraw.Draw(rgba, "RGBA")
        cd.line([(px - 14, py), (px + 14, py)], fill=(239, 68, 68, 220), width=2)
        cd.line([(px, py - 14), (px, py + 14)], fill=(239, 68, 68, 220), width=2)
        rgba.convert("RGB").save(out, format="PNG")
    return out


def render_cam_assembly_views(
    cam_pack: CamGerberPack, output_dir: str | Path, *, findings: list[CamAuditFinding] | None = None,
    neck_highlights: dict[str, list[BaseGeometry]] | None = None, silk_collisions: dict[str, BaseGeometry] | None = None,
    max_zoom_crops: int = 4,
) -> dict[str, Any]:
    """Render Top Assembly, Horizontally Flipped Bottom Assembly, Mask-vs-Silk Overlay, and Zoom Crops."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    bx0, by0, bx1, by1 = cam_pack.board_bounds_mm
    pad = max(1.5, 0.05 * max(bx1 - bx0, by1 - by0))
    full_view = (bx0 - pad, by0 - pad, bx1 + pad, by1 + pad)
    all_f, nh, sc = list(findings or []), (neck_highlights or {}), (silk_collisions or {})

    top_f = [f for f in all_f if f.layer in ("Top", "top_copper")]
    bot_f = [f for f in all_f if f.layer in ("Bottom", "bottom_copper")]
    top_hl = _chunked_union(list(nh.get("top_copper", [])) + ([sc["Top"]] if "Top" in sc else []))
    bot_hl = _chunked_union(list(nh.get("bottom_copper", [])) + ([sc["Bottom"]] if "Bottom" in sc else []))
    src_name = Path(cam_pack.source_path).name

    top_png = _draw_cam_scene(cam_pack, full_view, out_dir / "cam_top_assembly.png", side="top", flip_x=False, hotspots=top_f, highlight_geom=top_hl, title=f"CAM Top Assembly ({src_name})")
    bot_png = _draw_cam_scene(cam_pack, full_view, out_dir / "cam_bottom_assembly_flipped.png", side="bottom", flip_x=True, hotspots=bot_f, highlight_geom=bot_hl, title=f"CAM Bottom Assembly - Flipped ({src_name})")

    overlay_path = out_dir / "cam_mask_silk_overlay.png"
    has_bot_ms = any((l := cam_pack.layers.get(k)) is not None and not l.geometry.is_empty for k in ("bottom_silkscreen", "bottom_solder_mask"))
    top_ms_f = [f for f in top_f if f.code == "CAM_SILKSCREEN_ON_SOLDER_MASK"]
    bot_ms_f = [f for f in bot_f if f.code == "CAM_SILKSCREEN_ON_SOLDER_MASK"]
    if has_bot_ms:
        with tempfile.TemporaryDirectory(prefix="rfp_ms_ov_") as td:
            pt = _draw_cam_scene(cam_pack, full_view, Path(td) / "top.png", side="top", overlay_mode=True, hotspots=top_ms_f, highlight_geom=sc.get("Top"), title="Top Mask vs Silkscreen Overlay", width_px=900, height_px=760)
            pb = _draw_cam_scene(cam_pack, full_view, Path(td) / "bot.png", side="bottom", flip_x=True, overlay_mode=True, hotspots=bot_ms_f, highlight_geom=sc.get("Bottom"), title="Bottom Mask vs Silkscreen Overlay (Flipped)", width_px=900, height_px=760)
            with Image.open(pt) as it, Image.open(pb) as ib:
                comb = Image.new("RGB", (it.width + ib.width + 6, max(it.height, ib.height)), (51, 65, 85))
                comb.paste(it, (0, 0))
                comb.paste(ib, (it.width + 6, 0))
                comb.save(overlay_path, format="PNG")
    else:
        _draw_cam_scene(cam_pack, full_view, overlay_path, side="top", overlay_mode=True, hotspots=top_ms_f, highlight_geom=sc.get("Top"), title="Solder-Mask Opening vs Silkscreen Collision Overlay")

    ranked = sorted(
        all_f,
        key=lambda f: (_SEV_RANK.get(f.severity, 9), 0 if ("ANNULAR" in f.code or "NECK" in f.code) else 1, -float(f.metrics.get("overlap_area_mm2", 0.0)), float(f.metrics.get("measured_annular_ring_mm", 9.0)), float(f.metrics.get("measured_neck_width_mm", 9.0))),
    )
    chosen: list[CamAuditFinding] = []
    for f in ranked:
        if len(chosen) >= max(0, int(max_zoom_crops)):
            break
        if not any(math.hypot(f.location_mm[0] - c.location_mm[0], f.location_mm[1] - c.location_mm[1]) < 2.0 and f.layer == c.layer for c in chosen):
            chosen.append(f)

    zoom_paths: list[str] = []
    for idx, f in enumerate(chosen, start=1):
        is_bot = "bottom" in f.layer.lower()
        hl_list = list(nh.get(f.layer, []))
        if f.layer in sc:
            hl_list.append(sc[f.layer])
        zp = render_cam_zoom_crop(
            cam_pack, f.location_mm, 4.0, out_dir / f"cam_hotspot_zoom_{idx}.png",
            layer=f.layer, flip_x=is_bot, highlight_geom=_chunked_union(hl_list) if hl_list else None,
            title=f"Hotspot #{idx}: {f.code} ({f.layer}) @ ({f.location_mm[0]:.2f}, {f.location_mm[1]:.2f}) mm",
        )
        zoom_paths.append(str(zp))
    return {"top_assembly": str(top_png), "bottom_assembly_flipped": str(bot_png), "mask_silk_overlay": str(overlay_path), "zoom_crops": zoom_paths}


def audit_cam_gerber_pack(
    source_path: str | Path, *, output_dir: str | Path | None = None,
    min_copper_neck_mm: float = 0.10, min_annular_ring_mm: float = 0.05,
    render_images: bool = True, max_zoom_crops: int = 4,
) -> dict[str, Any]:
    """Run full CAM Gerber/Excellon post-drill copper, mask-vs-silk, and visual assembly audit."""
    cam_pack = load_cam_gerber_pack(source_path)
    neck_res = audit_post_drill_copper_neck(cam_pack, min_copper_neck_mm=min_copper_neck_mm, min_annular_ring_mm=min_annular_ring_mm)
    silk_res = audit_solder_mask_vs_silkscreen(cam_pack)
    all_findings = sorted(list(neck_res["findings"]) + list(silk_res["findings"]), key=lambda f: (_SEV_RANK.get(f.severity, 9), f.code, f.layer))
    rendered: dict[str, Any] = {"top_assembly": None, "bottom_assembly_flipped": None, "mask_silk_overlay": None, "zoom_crops": []}
    if render_images:
        target_dir = Path(output_dir) if output_dir is not None else Path(tempfile.mkdtemp(prefix="rfpilot_cam_audit_"))
        rendered = render_cam_assembly_views(
            cam_pack, target_dir, findings=all_findings,
            neck_highlights=neck_res["highlight_geoms"], silk_collisions=silk_res["collision_geoms"], max_zoom_crops=max_zoom_crops,
        )

    bx0, by0, bx1, by1 = cam_pack.board_bounds_mm
    layers_parsed = {
        n: {
            "filename": l.filename, "stroke_count": l.stroke_count, "flash_count": l.flash_count,
            "region_count": l.region_count, "clear_ops": l.clear_ops, "unit_original": l.unit_original,
            "area_mm2": round(float(l.geometry.area), 3) if not l.geometry.is_empty else 0.0,
            "bounds_mm": [round(v, 3) for v in l.bounds_mm] if l.bounds_mm else None,
        }
        for n, l in sorted(cam_pack.layers.items())
    }
    pth_cnt = sum(1 for d in cam_pack.drills if d.plated)
    npth_cnt = len(cam_pack.drills) - pth_cnt
    slot_cnt = sum(1 for d in cam_pack.drills if d.is_slot)
    crit_cnt = sum(1 for f in all_findings if f.severity == "CRITICAL")
    warn_cnt = sum(1 for f in all_findings if f.severity == "WARNING")
    return {
        "ok": True,
        "source_path": str(Path(source_path)),
        "source_mode": cam_pack.source_mode,
        "layers_parsed": layers_parsed,
        "board_bounds_mm": [round(bx0, 3), round(by0, 3), round(bx1, 3), round(by1, 3)],
        "board_size_mm": {"width_mm": round(bx1 - bx0, 3), "height_mm": round(by1 - by0, 3)},
        "drill_count": len(cam_pack.drills),
        "pth_drill_count": pth_cnt,
        "npth_drill_count": npth_cnt,
        "slot_count": slot_cnt,
        "findings": [f.to_dict() for f in all_findings],
        "copper_neck_summary": neck_res["summary"],
        "silk_mask_summary": silk_res["summary"],
        "rendered_images": rendered,
        "warnings": list(cam_pack.warnings),
        "summary": (
            f"CAM audit ({cam_pack.source_mode}): {len(layers_parsed)} layer(s), {len(cam_pack.drills)} drill(s) "
            f"({pth_cnt} PTH, {npth_cnt} NPTH, {slot_cnt} slot), {len(all_findings)} finding(s) "
            f"({crit_cnt} CRITICAL, {warn_cnt} WARNING)."
        ),
    }


def attach_cam_audit_to_pack_result(pack_res: dict[str, Any], project_path: str | Path, out_dir: Path) -> dict[str, Any]:
    """Thin `export_manufacturing_pack` hook: audit the REAL exported Gerber ZIP when present, else `.epcb2` projection."""
    import zipfile

    gz = (pack_res.get("artifacts") or {}).get("gerber_zip")
    src = Path(gz) if gz and Path(gz).is_file() else Path(project_path)
    try:
        cam = audit_cam_gerber_pack(src, output_dir=Path(out_dir) / "cam_audit", render_images=True)
    except (OSError, ValueError, RuntimeError, GEOSException, zipfile.BadZipFile) as exc:
        pack_res["cam_audit"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        return pack_res
    keep = ("ok", "source_mode", "summary", "copper_neck_summary", "silk_mask_summary", "rendered_images")
    pack_res["cam_audit"] = {**{k: cam.get(k) for k in keep}, "findings": list(cam.get("findings") or [])[:40]}
    return pack_res
