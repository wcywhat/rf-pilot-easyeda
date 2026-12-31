"""Multimodal Visual Board Review & True EasyEDA Pro High-Resolution PNG Exporter.

1. `export_project_visual_pngs`: Opens an isolated temporary copy of `.eprj3` / `.epcb2` / `.esch2`
   in `LcedaCli` (closing sessions in `finally:`), exports high-res Schematic (`getPngFile` / canvas)
   and PCB full + zoomed-region (`getCurrentRenderedAreaImage`) PNGs with live `ATTR` vector refresh,
   verified via Pillow pixel variance (`> 50`) and backed by a high-DPI Pillow true-geometry renderer.
2. `visual_board_review`: HITL-gated (`confirmed=True` literal bool) multimodal + deterministic
   geometric aesthetic inspector & 1-pass auto-refiner across human-eye defect classes missed by
   electrical DRC (`SCH_LABEL_OVERLAPS_WIRE_OR_PIN`, `PCB_SILKSCREEN_DRIFTED_TOO_FAR` /
   `AMBIGUOUS_SILKSCREEN_OWNERSHIP`, `PCB_SILKSCREEN_CHAOTIC_ORIENTATION`,
   `PCB_SILKSCREEN_OVERLAP_VIA`, and `PCB_PASSIVE_CLUSTER_MISALIGNED` / `SCH_TEXT_CROWDING`),
   emitting `before_vs_after_closeup.png` and `report_visual_review.html`.
"""

from __future__ import annotations

import base64, html, io, json, logging, math, os, re, shutil, subprocess, tempfile, time, urllib.request, zipfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from shapely import affinity
from shapely.geometry import LineString, Polygon, box
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import (
    _sample_arc, build_layer_copper_geometry, component_body_box,
    component_shape_polygon, fill_to_geometry, pad_to_geometry, via_to_geometry,
)
from ..eprj3.parser import (
    ComponentPrimitive, PcbDocument, SafeEpcb2Patcher,
    find_epcb2_files, parse_epcb2, parse_epcb2_line,
)
from ..eprj3.sch_parser import (
    SafeEschPatcher, SchComponent, SchematicDocument,
    parse_esch2, transform_pin_outward_dir, transform_symbol_pin,
)
from .fixer import _board_bounds_polygon
from .preflight import designator_text_polygon, run_preflight_audit
from .self_heal import sanitize_v3_schema_files

_PASSIVE_DES_RE = re.compile(r"^(R|C|L|FB)\d+$", re.IGNORECASE)
_VISIBLE_SCH_KEYS: tuple[str, ...] = ("Designator", "Value", "Name", "Manufacturer Part")

@dataclass
class VisualFinding:
    code: str
    severity: str
    domain: str
    designators: list[str]
    message: str
    location: tuple[float, float] | None = None
    subcode: str = ""
    auto_fixable: bool = True
    source: str = "geometric"
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if self.location is not None:
            d["location"] = [round(float(self.location[0]), 2), round(float(self.location[1]), 2)]
        return d

def _safe_slug(text: str, fallback: str = "item") -> str:
    return re.sub(r"[^\w\-]+", "_", str(text or "").strip()).strip("_") or fallback

def _load_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    px = max(9, int(size_px))
    for name in ("consolab.ttf", "consola.ttf", "arialbd.ttf", "arial.ttf", "segoeui.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, px)
        except OSError:
            continue
    try:
        return ImageFont.load_default(size=px)
    except TypeError:
        return ImageFont.load_default()

def _verify_png_bytes(png_bytes: bytes | None, *, min_width: int = 800, min_variance: float = 50.0) -> dict[str, Any]:
    if not png_bytes or len(png_bytes) < 64 or png_bytes[:4] != b"\x89PNG":
        return {"valid": False, "width": 0, "height": 0, "pixel_variance": 0.0, "byte_size": len(png_bytes or b"")}
    try:
        with Image.open(io.BytesIO(png_bytes)) as im:
            rgb = np.asarray(im.convert("RGB"), dtype=np.float32)
            h, w, _ = rgb.shape
            var = float(np.var(rgb))
            return {"valid": bool(w >= min_width and h >= 200 and var > min_variance), "width": int(w), "height": int(h), "pixel_variance": round(var, 2), "byte_size": len(png_bytes)}
    except Exception:
        return {"valid": False, "width": 0, "height": 0, "pixel_variance": 0.0, "byte_size": len(png_bytes)}

def _find_project_pcb_and_sch(path: Path) -> tuple[Path | None, list[Path]]:
    if path.is_file() and path.suffix.lower() == ".eprj3":
        path = path.parent
    sch_files = [path] if (path.is_file() and path.suffix.lower() == ".esch2") else (sorted(path.rglob("*.esch2")) if path.is_dir() else [])
    pcb_file: Path | None = None
    if path.is_file() and path.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        pcb_file = path
    elif path.is_dir():
        try:
            pcb_file = find_epcb2_files(path)[0]
        except FileNotFoundError:
            pcb_file = None
    return pcb_file, sch_files

def _clone_or_stage_project(project_path: str | Path, dest_dir: Path) -> tuple[Path, Path | None, list[Path]]:
    """Copy `project_path` into `dest_dir` (never mutating source) and synthesize `.eprj3` if standalone."""
    src = Path(project_path).resolve()
    if not src.exists():
        raise FileNotFoundError(f"Project path does not exist: {src}")
    if src.is_file() and src.suffix.lower() == ".eprj3":
        src = src.parent
    if dest_dir.exists():
        shutil.rmtree(dest_dir)
    if src.is_dir():
        shutil.copytree(src, dest_dir)
    else:
        dest_dir.mkdir(parents=True, exist_ok=True)
        sub = dest_dir / ("pcb" if src.suffix.lower() == ".epcb2" else ("sch/Schematic1" if src.suffix.lower() == ".esch2" else ""))
        sub.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, sub / src.name)

    pcb_file, sch_files = _find_project_pcb_and_sch(dest_dir)
    for sf in sch_files:
        sanitize_v3_schema_files(sf, None)
    if pcb_file is not None:
        sanitize_v3_schema_files(None, pcb_file)

    eprj3 = next(dest_dir.glob("*.eprj3"), None)
    if eprj3 is None:
        if pcb_file is not None and pcb_file.parent == dest_dir:
            (dest_dir / "pcb").mkdir(parents=True, exist_ok=True)
            moved_pcb = dest_dir / "pcb" / pcb_file.name
            shutil.move(str(pcb_file), str(moved_pcb))
            pcb_file = moved_pcb
        buuid, owner = "b900000000000001", "70fdbe422b754f5088c0a554a06ba72b"
        pcbs_p, schs_p, sheets_p = {}, {}, {}
        if pcb_file is not None:
            pu = parse_epcb2(pcb_file).doc_uuid or "4900000000000001"
            pcbs_p[pu] = {"uuid": pu, "title": pcb_file.stem, "board": buuid, "parent_uuid": "", "source": "", "version": "1", "updateTime": "1"}
        if sch_files:
            su = "e900000000000001"
            schs_p[su] = {"uuid": su, "name": "Schematic1", "board": buuid, "source": "", "version": "1", "updateTime": "1"}
            for idx, sf in enumerate(sch_files, start=1):
                pgu = parse_esch2(sf).doc_uuid or f"ea900000000000{idx:02d}"
                sheets_p[pgu] = {"uuid": pgu, "title": sf.stem, "schematic_uuid": su, "zIndex": idx, "source": "", "version": "1", "updateTime": "1"}
        eprj3 = dest_dir / f"{_safe_slug(src.stem, 'staged_project')}.eprj3"
        prof = {"boards": {buuid: {"uuid": buuid, "title": "MainBoard", "zIndex": 1}}, "schematics": schs_p, "sheets": sheets_p, "pcbs": pcbs_p, "panels": {}, "blockSymbols": {}, "owner": {"uuid": owner}, "simSchematics": {}, "simulations": {}}
        eprj3.write_text(json.dumps({"name": eprj3.stem, "owner_uuid": owner, "creator_uuid": owner, "archive": False, "cbb_project": 0, "ticket": 1, "g_ticket": 1, "boards": [], "pcb_count": len(pcbs_p), "format": "folder", "profile": prof}, indent=2), encoding="utf-8")
    return eprj3, pcb_file, sch_files

def _extract_symbol_part_bboxes(sch_path: Path) -> dict[str, tuple[float, float, float, float]]:
    bboxes: dict[str, tuple[float, float, float, float]] = {}
    files = [sch_path]
    for anc in (sch_path.parent, sch_path.parent.parent, sch_path.parent.parent.parent):
        if anc and anc.is_dir() and (any(anc.glob("*.eprj3")) or (anc / "pcb").is_dir()):
            for ext in (".elib2", ".esym2"):
                files.extend(sorted(anc.rglob(f"*{ext}")))
            break
    for fp in files:
        if not fp.is_file():
            continue
        cur_sym = ""
        for raw_ln in fp.read_text(encoding="utf-8", errors="replace").splitlines():
            parsed = parse_epcb2_line(raw_ln)
            if not parsed:
                continue
            outer, inner = parsed
            rt = str(outer.get("type") or "")
            if rt == "DOCHEAD" and isinstance(inner, dict):
                cur_sym = str(inner.get("uuid") or "") if str(inner.get("docType") or "") == "SYMBOL" else ""
            elif cur_sym and rt == "PART" and isinstance(inner, dict) and isinstance(inner.get("BBOX"), list) and len(inner["BBOX"]) >= 4:
                try:
                    x0, y0, x1, y1 = (float(inner["BBOX"][i]) for i in range(4))
                    bboxes[cur_sym] = (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
                except (TypeError, ValueError):
                    pass
    return bboxes

def _world_symbol_bbox(sch_doc: SchematicDocument, comp: SchComponent, sym_bboxes: dict[str, tuple[float, float, float, float]]) -> tuple[float, float, float, float]:
    bb = sym_bboxes.get(comp.symbol_uuid)
    if bb is not None:
        rad = math.radians(comp.rotation)
        ca, sa = math.cos(rad), math.sin(rad)
        pts = [(comp.x + (-(lx * ca - ly * sa) if comp.is_mirror else (lx * ca - ly * sa)), comp.y + (lx * sa + ly * ca)) for lx, ly in ((bb[0], bb[1]), (bb[2], bb[1]), (bb[2], bb[3]), (bb[0], bb[3]))]
        return (min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts))
    tips = list(sch_doc.get_component_pin_tips(comp.id).values())
    if tips:
        return (min(p[0] for p in tips) + 6.0, min(p[1] for p in tips) - 5.0, max(p[0] for p in tips) - 6.0, max(p[1] for p in tips) + 5.0)
    return (comp.x - 12.0, comp.y - 8.0, comp.x + 12.0, comp.y + 8.0)

def _sch_attr_polygon(comp: SchComponent, key: str, ad: dict[str, Any], world_bbox: tuple[float, float, float, float]) -> Polygon | None:
    val = str(ad.get("value") or "").strip()
    if not val or val.startswith("={"):
        return None
    fs = max(7.0, float(ad.get("fontSize") or 9.72222))
    w, h = max(fs * 0.75, len(val) * fs * 0.62), fs * 1.02
    bx0, by0, bx1, by1 = world_bbox
    if ad.get("x") is not None and ad.get("y") is not None:
        ax, ay, align, rot = float(ad["x"]), float(ad["y"]), str(ad.get("align") or "LEFT_BOTTOM").upper(), float(ad.get("rotation") or 0.0)
    else:
        rot, align = 0.0, "LEFT_BOTTOM"
        ax, ay = (0.5 * (bx0 + bx1) - 2.0, by0 - 3.0) if key == "Designator" else (bx0, by1 + h + 3.0)
    lx0, lx1 = (-0.5 * w, 0.5 * w) if ("CENTER" in align and "LEFT" not in align and "RIGHT" not in align) else ((-w, 0.0) if "RIGHT" in align else (0.0, w))
    is_y_up = bool(getattr(comp, "y_axis_up", False)) or str(ad.get("yAxisDirection") or "").strip().lower() == "up"
    if is_y_up:
        ly0, ly1 = (-h, 0.0) if "TOP" in align else ((-0.5 * h, 0.5 * h) if ("MIDDLE" in align or align == "CENTER") else (0.0, h))
        r_ang = rot
    else:
        ly0, ly1 = (0.0, h) if "TOP" in align else ((-0.5 * h, 0.5 * h) if ("MIDDLE" in align or align == "CENTER") else (-h, 0.0))
        r_ang = -rot
    poly = box(lx0, ly0, lx1, ly1)
    return affinity.translate(affinity.rotate(poly, r_ang, origin=(0.0, 0.0)) if abs(rot) > 1e-3 else poly, ax, ay)

# ---------------------------------------------------------------------------
# High-DPI Pillow Multi-Layer True-Geometry Fallback Renderers
# ---------------------------------------------------------------------------
def _make_viewport_tx(min_x: float, min_y: float, max_x: float, max_y: float, w_px: int, h_px: int, margin: float, *, y_up: bool = True):
    sx, sy = max(60.0, max_x - min_x), max(60.0, max_y - min_y)
    scale = min((w_px - 2 * margin) / sx, (h_px - 2 * margin) / sy)
    ox, oy = 0.5 * (w_px - sx * scale), 0.5 * (h_px - sy * scale)
    tx = (lambda x, y: (ox + (x - min_x) * scale, h_px - (oy + (y - min_y) * scale))) if y_up else (lambda x, y: (ox + (x - min_x) * scale, oy + (y - min_y) * scale))
    return tx, scale

def _draw_grid(draw: ImageDraw.ImageDraw, tx, min_x: float, min_y: float, max_x: float, max_y: float, step: float, col: Any) -> None:
    gx = math.floor(min_x / step) * step
    while gx <= max_x:
        draw.line([tx(gx, min_y), tx(gx, max_y)], fill=col, width=1)
        gx += step
    gy = math.floor(min_y / step) * step
    while gy <= max_y:
        draw.line([tx(min_x, gy), tx(max_x, gy)], fill=col, width=1)
        gy += step

def _draw_shapely_geom(draw: ImageDraw.ImageDraw, geom: Any, tx_fn, fill: Any, outline: Any = None, hole_fill: Any = None, width: int = 1) -> None:
    if geom is None or getattr(geom, "is_empty", True):
        return
    for poly in ([geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", []) if isinstance(g, Polygon)]):
        ext = [tx_fn(x, y) for x, y in poly.exterior.coords]
        if len(ext) >= 3:
            draw.polygon(ext, fill=fill, outline=outline, width=width)
        if hole_fill is not None:
            for hole in poly.interiors:
                hpts = [tx_fn(x, y) for x, y in hole.coords]
                if len(hpts) >= 3:
                    draw.polygon(hpts, fill=hole_fill)

def _render_pcb_geometry_png(doc: PcbDocument, out_path: Path, *, region_mil: dict[str, Any] | None = None, width_px: int = 1500, height_px: int = 1050) -> Path:
    bpoly = _board_bounds_polygon(doc)
    if region_mil is not None:
        min_x, max_x = min(float(region_mil["left"]), float(region_mil["right"])), max(float(region_mil["left"]), float(region_mil["right"]))
        min_y, max_y = min(float(region_mil["bottom"]), float(region_mil["top"])), max(float(region_mil["bottom"]), float(region_mil["top"]))
    elif bpoly is not None and not bpoly.is_empty:
        bx0, by0, bx1, by1 = bpoly.bounds
        pm = max(45.0, 0.06 * max(bx1 - bx0, by1 - by0))
        min_x, min_y, max_x, max_y = bx0 - pm, by0 - pm, bx1 + pm, by1 + pm
    else:
        xs = [p.center_x for p in doc.pads.values()] + [c.x for c in doc.components.values()] or [0.0, 1200.0]
        ys = [p.center_y for p in doc.pads.values()] + [c.y for c in doc.components.values()] or [0.0, 800.0]
        min_x, max_x, min_y, max_y = min(xs) - 80.0, max(xs) + 80.0, min(ys) - 80.0, max(ys) + 80.0

    tx, scale = _make_viewport_tx(min_x, min_y, max_x, max_y, width_px, height_px, 46.0, y_up=True)
    bg, sub_col = (11, 15, 23, 255), (16, 46, 32, 255)
    im = Image.new("RGBA", (width_px, height_px), bg)
    draw = ImageDraw.Draw(im, "RGBA")
    _draw_grid(draw, tx, min_x, min_y, max_x, max_y, 25.0 if max(max_x - min_x, max_y - min_y) <= 650.0 else 50.0, (28, 36, 52, 255))

    if bpoly is not None and not bpoly.is_empty:
        _draw_shapely_geom(draw, bpoly, tx, fill=sub_col, outline=(217, 70, 239, 255), hole_fill=bg, width=2)
    for lid, col in ((15, (120, 68, 22, 110)), (2, (30, 64, 175, 125)), (1, (153, 27, 27, 120))):
        for pnet in sorted({pr.net_name for pr in doc.pours.values() if pr.net_name} or {"GND"}):
            _draw_shapely_geom(draw, build_layer_copper_geometry(doc, lid, pnet), tx, fill=col, hole_fill=sub_col)
    for fl in doc.fills.values():
        _draw_shapely_geom(draw, fill_to_geometry(fl), tx, fill=(37, 99, 235, 150) if fl.layer_id == 2 else (220, 38, 38, 150))

    for lid, col in ((2, (59, 130, 246, 235)), (15, (180, 110, 40, 200)), (17, (16, 185, 129, 200)), (1, (239, 68, 68, 248))):
        for ln in doc.lines.values():
            if ln.layer_id == lid:
                p0, p1 = tx(ln.start_x, ln.start_y), tx(ln.end_x, ln.end_y)
                wp = max(2, int(round(ln.width * scale)))
                draw.line([p0, p1], fill=col, width=wp)
                for px, py in (p0, p1):
                    draw.ellipse([px - wp * 0.48, py - wp * 0.48, px + wp * 0.48, py + wp * 0.48], fill=col)
        for arc in doc.arcs.values():
            if arc.layer_id == lid:
                pts = [tx(px, py) for px, py in [(arc.start_x, arc.start_y)] + _sample_arc(arc.start_x, arc.start_y, arc.end_x, arc.end_y, arc.angle, 20)]
                draw.line(pts, fill=col, width=max(2, int(round(arc.width * scale))), joint="curve")

    for comp in doc.components.values():
        _draw_shapely_geom(draw, component_shape_polygon(doc, comp), tx, fill=None, outline=(148, 163, 184, 150), width=1)
    pfont = _load_font(max(9, int(round(12.0 * scale))))
    for pad in doc.pads.values():
        pg = pad_to_geometry(pad)
        pcol = (59, 130, 246, 255) if pad.layer_id == 2 else ((212, 175, 55, 255) if pad.layer_id == 12 else (239, 68, 68, 255))
        _draw_shapely_geom(draw, pg.buffer(2.0), tx, fill=(126, 34, 206, 135))
        _draw_shapely_geom(draw, pg, tx, fill=pcol, outline=(254, 202, 202, 180), width=1)
        cx_p, cy_p = tx(pad.center_x, pad.center_y)
        if isinstance(pad.hole, dict) and float(pad.hole.get("width") or 0.0) > 0.5:
            hr = max(2.0, 0.5 * float(pad.hole.get("width") or 12.0) * scale)
            draw.ellipse([cx_p - hr, cy_p - hr, cx_p + hr, cy_p + hr], fill=(15, 23, 42, 255), outline=(226, 232, 240, 220))
        elif scale >= 0.85 and pad.num:
            draw.text((cx_p, cy_p), str(pad.num), fill=(255, 255, 255, 235), font=pfont, anchor="mm")
    for via in doc.vias.values():
        cx_p, cy_p = tx(via.center_x, via.center_y)
        ro, ri = max(3.0, 0.5 * via.via_diameter * scale), max(1.5, 0.5 * via.hole_diameter * scale)
        draw.ellipse([cx_p - ro, cy_p - ro, cx_p + ro, cy_p + ro], fill=(203, 213, 225, 255))
        draw.ellipse([cx_p - ri, cy_p - ri, cx_p + ri, cy_p + ri], fill=(15, 23, 42, 255))

    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("valueVisible") is not False and rec.data.get("x") is not None and rec.data.get("y") is not None:
            ad = rec.data
            txt, tpoly = str(ad.get("value") or "").strip(), designator_text_polygon(ad)
            if not txt or tpoly is None:
                continue
            fpx = max(11, int(round(max(20.0, float(ad.get("fontSize") or 45.0)) * scale * 0.92)))
            tw_px, th_px = max(16, int(round(len(txt) * fpx * 0.75)) + 10), max(14, int(round(fpx * 1.35)) + 6)
            sub = Image.new("RGBA", (tw_px, th_px), (0, 0, 0, 0))
            scol = (250, 204, 21, 255) if int(ad.get("layerId") or 3) != 4 else (163, 230, 53, 255)
            ImageDraw.Draw(sub).text((tw_px // 2, th_px // 2), txt, fill=scol, font=_load_font(fpx), anchor="mm")
            rsub = sub.rotate(float(ad.get("angle") or 0.0), expand=True, resample=Image.Resampling.BICUBIC)
            px_c, py_c = tx(tpoly.centroid.x, tpoly.centroid.y)
            im.alpha_composite(rsub, (int(round(px_c - rsub.width / 2)), int(round(py_c - rsub.height / 2))))
        elif rec.rec_type == "STRING" and isinstance(rec.data, dict) and int(rec.data.get("layerId") or 0) in (3, 4):
            sd = rec.data
            txt = str(sd.get("text") or "").strip()
            if not txt or sd.get("x") is None or sd.get("y") is None:
                continue
            from .cad_dfm_rules import _string_text_polygon
            spoly = _string_text_polygon(sd)
            if spoly is None:
                continue
            fpx = max(11, int(round(max(18.0, float(sd.get("fontSize") or 40.0)) * scale * 0.92)))
            tw_px, th_px = max(16, int(round(len(txt) * fpx * 0.75)) + 10), max(14, int(round(fpx * 1.35)) + 6)
            sub = Image.new("RGBA", (tw_px, th_px), (0, 0, 0, 0))
            scol = (250, 204, 21, 255) if int(sd.get("layerId") or 3) != 4 else (163, 230, 53, 255)
            ImageDraw.Draw(sub).text((tw_px // 2, th_px // 2), txt, fill=scol, font=_load_font(fpx), anchor="mm")
            rsub = sub.rotate(float(sd.get("angle") or 0.0), expand=True, resample=Image.Resampling.BICUBIC)
            px_c, py_c = tx(spoly.centroid.x, spoly.centroid.y)
            im.alpha_composite(rsub, (int(round(px_c - rsub.width / 2)), int(round(py_c - rsub.height / 2))))
    for ln in doc.board_outline:
        draw.line([tx(ln.start_x, ln.start_y), tx(ln.end_x, ln.end_y)], fill=(232, 121, 249, 255), width=2)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    im.convert("RGB").save(out_path, format="PNG")
    return out_path

def _render_sch_geometry_png(sch_doc: SchematicDocument, sym_bboxes: dict[str, tuple[float, float, float, float]], out_path: Path, *, page_uuid: str | None = None, width_px: int = 1800, height_px: int = 1050) -> Path:
    comps = [c for c in sch_doc.components.values() if not c.is_drawing_frame and (not page_uuid or not c.page_uuid or c.page_uuid == page_uuid)]
    wires = [w for w in sch_doc.wires.values() if not page_uuid or not w.page_uuid or w.page_uuid == page_uuid]
    xs, ys = [], []
    for c in comps:
        bb = _world_symbol_bbox(sch_doc, c, sym_bboxes)
        xs.extend([bb[0], bb[2]])
        ys.extend([bb[1], bb[3]])
    for w in wires:
        for s in w.segments:
            xs.extend([s.start_x, s.end_x])
            ys.extend([s.start_y, s.end_y])
    xs, ys = xs or [0.0, 400.0], ys or [-250.0, 0.0]
    min_x, max_x, min_y, max_y = min(xs) - 35.0, max(xs) + 45.0, min(ys) - 35.0, max(ys) + 35.0
    tx, scale = _make_viewport_tx(min_x, min_y, max_x, max_y, width_px, height_px, 40.0, y_up=False)

    im = Image.new("RGB", (width_px, height_px), (252, 251, 247))
    draw = ImageDraw.Draw(im)
    _draw_grid(draw, tx, min_x, min_y, max_x, max_y, 10.0, (238, 236, 229))
    font_lbl, font_net = _load_font(max(11, int(round(9.5 * scale)))), _load_font(max(10, int(round(8.5 * scale))))
    for c in comps:
        bb = _world_symbol_bbox(sch_doc, c, sym_bboxes)
        p0, p1 = tx(bb[0], bb[1]), tx(bb[2], bb[3])
        draw.rectangle([min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1])], outline=(136, 0, 0), fill=(255, 253, 240), width=2)
        for pin in sch_doc.symbol_pins.get(c.symbol_uuid, {}).values():
            tip = transform_symbol_pin(pin, c.x, c.y, c.rotation, c.is_mirror)
            odx, ody = transform_pin_outward_dir(pin, c.rotation, c.is_mirror)
            draw.line([tx(tip[0] - odx * pin.length, tip[1] - ody * pin.length), tx(*tip)], fill=(136, 0, 0), width=2)
    for w in wires:
        for s in w.segments:
            draw.line([tx(s.start_x, s.start_y), tx(s.end_x, s.end_y)], fill=(0, 136, 0), width=max(2, int(round(1.2 * scale))))
        nt = (w.net_name or w.resolved_net or "").strip()
        if nt and w.segments:
            s0 = w.segments[0]
            mx = float(w.net_attr_raw["x"]) if (isinstance(w.net_attr_raw, dict) and w.net_attr_raw.get("x") is not None) else 0.5 * (s0.start_x + s0.end_x)
            my = float(w.net_attr_raw["y"]) if (isinstance(w.net_attr_raw, dict) and w.net_attr_raw.get("y") is not None) else 0.5 * (s0.start_y + s0.end_y) - 2.0
            draw.text(tx(mx, my), nt, fill=(29, 78, 216), font=font_net, anchor="mb")
    for c in comps:
        if not c.is_net_flag:
            bb = _world_symbol_bbox(sch_doc, c, sym_bboxes)
            for k in _VISIBLE_SCH_KEYS:
                ent = c.child_attrs.get(k)
                if ent and ent[2].get("valueVisible") is True:
                    poly = _sch_attr_polygon(c, k, ent[2], bb)
                    if poly is not None:
                        draw.text(tx(poly.centroid.x, poly.centroid.y), str(ent[1]), fill=(25, 25, 112), font=font_lbl, anchor="mm")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    im.save(out_path, format="PNG")
    return out_path

# ---------------------------------------------------------------------------
# 1. True High-Resolution EasyEDA Pro Schematic & PCB PNG Exporter
# ---------------------------------------------------------------------------
def _extract_visible_pcb_silk_specs(doc: PcbDocument) -> list[dict[str, Any]]:
    specs: list[dict[str, Any]] = []
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict):
            ad = rec.data
            val = str(ad.get("value") or "").strip()
            if ad.get("valueVisible") is not False and ad.get("x") is not None and ad.get("y") is not None and val and not ad.get("path"):
                comp = doc.components.get(str(ad.get("parentId") or ""))
                lid = int(ad.get("layerId") or (4 if (comp and comp.layer_id == 2) else 3))
                specs.append({"id": rec.rec_id, "value": val, "x": float(ad["x"]), "y": float(ad["y"]), "angle": float(ad.get("angle") or 0.0), "fontSize": max(20.0, float(ad.get("fontSize") or 45.0)), "strokeWidth": max(4.0, float(ad.get("strokeWidth") or 6.0)), "layerId": lid})
    return specs

def _decode_js_blob_to_pngs(payload: dict[str, Any] | None) -> list[tuple[str, bytes]]:
    if not isinstance(payload, dict) or not payload.get("b64"):
        return []
    raw = base64.b64decode(str(payload["b64"]))
    if raw[:4] == b"\x89PNG":
        return [(str(payload.get("name") or "image.png"), raw)]
    if raw[:2] == b"PK":
        with zipfile.ZipFile(io.BytesIO(raw), "r") as zf:
            return [(Path(zn).name, zf.read(zn)) for zn in sorted(zf.namelist()) if zf.read(zn)[:4] == b"\x89PNG"]
    return []

def _save_verified_png(candidates: list[bytes | None], target_path: Path, quality_metrics: dict[str, dict[str, Any]]) -> bool:
    for raw in candidates:
        q = _verify_png_bytes(raw)
        if q["valid"] and raw is not None:
            target_path.write_bytes(raw)
            quality_metrics[target_path.name] = q
            return True
    return False

def export_project_visual_pngs(
    project_path: str | Path,
    *,
    output_dir: str | Path,
    prefix: str = "",
    zoom_regions: list[dict[str, Any]] | None = None,
    sch_width_px: int = 2200,
    rebuild_pours: bool = True,
    headless: bool = True,
    prefer_lceda: bool = True,
) -> dict[str, Any]:
    """Export true high-resolution EasyEDA Pro Schematic & PCB PNGs (full + zoomed regions)."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    pfx = f"{prefix.rstrip('_')}_" if prefix else ""
    regions = list(zoom_regions or [])

    with tempfile.TemporaryDirectory(prefix="rfpilot_vis_stage_") as tmp_root:
        eprj3_path, pcb_file, sch_files = _clone_or_stage_project(project_path, Path(tmp_root) / "staged")
        pcb_doc = parse_epcb2(pcb_file) if pcb_file is not None else None
        bpoly = _board_bounds_polygon(pcb_doc) if pcb_doc is not None else None
        board_bounds = list(bpoly.bounds) if (bpoly is not None and not bpoly.is_empty) else None
        silk_specs = _extract_visible_pcb_silk_specs(pcb_doc) if pcb_doc is not None else []
        silks_for_js = silk_specs if len(silk_specs) <= 80 else []

        expected_sch_slots: list[tuple[int, Path, Any, str]] = []
        for sf in sch_files:
            sdoc_meta = parse_esch2(sf)
            for p_i, pinfo in enumerate(list(sdoc_meta.pages.values()) or [None], start=1):
                g_idx = len(expected_sch_slots)
                ptitle = pinfo.title if pinfo else sf.stem
                expected_sch_slots.append((g_idx, sf, pinfo, f"{pfx}sch_{g_idx + 1}_{_safe_slug(ptitle, f'P{p_i}')}.png"))

        sch_pngs: list[str] = []
        got_sch_by_idx: dict[int, str] = {}
        pcb_full_png: str | None = None
        pcb_zoom_pngs: dict[str, str] = {}
        quality_metrics: dict[str, dict[str, Any]] = {}
        renderer_used = "pillow_true_geometry_fallback"
        lceda_notes: list[str] = []

        if prefer_lceda and detect_lceda_executable() is not None:
            cli = LcedaCli()
            to_b64_js = """
            const toB64 = async (b) => {
              if (!b || typeof b.arrayBuffer !== 'function') return null;
              const u8 = new Uint8Array(await b.arrayBuffer()), c = [];
              for (let i = 0; i < u8.length; i += 8192) c.push(String.fromCharCode.apply(null, u8.subarray(i, i + 8192)));
              return { name: String(b.name || ''), type: String(b.type || ''), b64: btoa(c.join('')) };
            };
            """
            for h_mode in ([True, False] if headless else [False]):
                sid: str | None = None
                got_sch_by_idx.clear()
                try:
                    sid = cli.open_project(eprj3_path, headless=h_mode)
                    loaded = False
                    for _ in range(32):
                        pv = cli.invoke(sid, "const p=(await eda.dmt_Schematic?.getAllSchematicPagesInfo?.())||[];const b=(await eda.dmt_Pcb?.getAllPcbsInfo?.())||[];return {sch:p.length,pcb:b.length};", timeout=25).get("value") or {}
                        if int(pv.get("sch") or 0) > 0 or int(pv.get("pcb") or 0) > 0:
                            loaded = True
                            break
                        time.sleep(0.9)
                    if not loaded:
                        lceda_notes.append(f"headless={h_mode}: documents did not finish loading")
                        continue

                    # 1) Export PCB (pcbFull + pcbZooms) FIRST in its own dedicated invoke call so 6L/8L WebGL never times out
                    pcb_ok = pcb_doc is None
                    if pcb_doc is not None:
                        pcb_req_json = json.dumps({"repour": bool(rebuild_pours), "bounds": board_bounds, "silks": silks_for_js, "zooms": regions}, ensure_ascii=False)
                        pcb_js = f"""
                        const req = {pcb_req_json};
                        {to_b64_js}
                        const out = {{ pcbFull: null, pcbZooms: [], errors: [] }};
                        const pcbs = (await eda.dmt_Pcb?.getAllPcbsInfo?.()) || [];
                        if (pcbs.length > 0) {{
                          const tabPcb = await eda.dmt_EditorControl.openDocument(pcbs[0].uuid);
                          if (tabPcb && eda.dmt_EditorControl.activateDocument) await eda.dmt_EditorControl.activateDocument(tabPcb);
                          await new Promise(r => setTimeout(r, 900));
                          try {{ await eda.pcb_Layer?.setLayerVisible?.([1, 3, 11]); }} catch (e) {{}}
                          try {{ await eda.pcb_Layer?.selectLayer?.(1); }} catch (e) {{}}
                          if (req.repour && eda.pcb_PrimitivePour?.rebuildAllCopperRegions) {{
                            try {{ await eda.pcb_PrimitivePour.rebuildAllCopperRegions(); await new Promise(r => setTimeout(r, 1400)); }} catch (e) {{}}
                            try {{ await eda.pcb_Layer?.setLayerVisible?.([1, 3, 11]); }} catch (e) {{}}
                            try {{ await eda.pcb_Layer?.selectLayer?.(1); }} catch (e) {{}}
                            try {{ await eda.pcb_Document?.save?.(); }} catch (e) {{}}
                          }}
                          if (Array.isArray(req.silks) && req.silks.length > 0) {{
                            try {{
                              const byId = new Map(((await eda.pcb_PrimitiveAttribute?.getAll?.()) || []).map(a => [String(a.getState_PrimitiveId()), a]));
                              for (const sp of req.silks) {{
                                if (byId.has(sp.id)) await eda.pcb_PrimitiveAttribute.modify(sp.id, {{ layer: sp.layerId, value: sp.value, valueVisible: true, x: sp.x, y: sp.y, rotation: sp.angle, fontSize: sp.fontSize, lineWidth: sp.strokeWidth }});
                                else if (eda.pcb_PrimitiveString?.create) await eda.pcb_PrimitiveString.create(sp.layerId === 4 ? 4 : 3, sp.x, sp.y, sp.value, 'default', sp.fontSize, sp.strokeWidth, 6, sp.angle, false, 0, sp.layerId === 4, false);
                              }}
                            }} catch (e) {{ out.errors.push('silkRefresh:' + String(e)); }}
                          }}
                          try {{ await eda.pcb_Layer?.selectLayer?.(1); }} catch (e) {{}}
                          try {{ await eda.pcb_Document.zoomToBoardOutline(); }} catch (e) {{}}
                          try {{ await eda.dmt_EditorControl.zoomToAllPrimitives(tabPcb); }} catch (e) {{}}
                          if (Array.isArray(req.bounds) && req.bounds.length === 4) {{
                            const [bx0, by0, bx1, by1] = req.bounds, fs = Math.max(2, Math.min(180, Math.floor(Math.min(10800 / Math.max(120, (bx1 - bx0) * 1.14), 8900 / Math.max(120, (by1 - by0) * 1.16)))));
                            try {{ await eda.dmt_EditorControl.zoomTo(0.5 * (bx0 + bx1), 0.5 * (by0 + by1), fs, tabPcb); }} catch (e) {{}}
                          }}
                          await new Promise(r => setTimeout(r, 850));
                          out.pcbFull = await toB64(await eda.dmt_EditorControl.getCurrentRenderedAreaImage(tabPcb));
                          for (const zr of (req.zooms || [])) {{
                            const minX = Math.min(Number(zr.left), Number(zr.right)), maxX = Math.max(Number(zr.left), Number(zr.right)), minY = Math.min(Number(zr.bottom), Number(zr.top)), maxY = Math.max(Number(zr.bottom), Number(zr.top));
                            const rs = Math.max(3, Math.min(220, Math.floor(Math.min(10800 / Math.max(90, (maxX - minX) * 1.12), 8900 / Math.max(90, (maxY - minY) * 1.14)))));
                            try {{ await eda.dmt_EditorControl.zoomToRegion(minX, maxX, maxY, minY, tabPcb); }} catch (e) {{}}
                            try {{ await eda.pcb_Document.navigateToRegion(minX, maxX, maxY, minY); }} catch (e) {{}}
                            try {{ await eda.dmt_EditorControl.zoomTo(0.5 * (minX + maxX), 0.5 * (minY + maxY), rs, tabPcb); }} catch (e) {{}}
                            await new Promise(r => setTimeout(r, 800));
                            out.pcbZooms.push({{ name: String(zr.name || 'region'), img: await toB64(await eda.dmt_EditorControl.getCurrentRenderedAreaImage(tabPcb)) }});
                          }}
                        }}
                        return out;
                        """
                        pcb_timeout = max(90, min(180, 65 + 15 * len(regions) + len(silks_for_js)))
                        for _pcb_try in range(2):
                            try:
                                pval = cli.invoke(sid, pcb_js, timeout=pcb_timeout + _pcb_try * 30).get("value") or {}
                            except Exception as exc:
                                lceda_notes.append(f"pcbInvokeTry{_pcb_try}:{exc}")
                                pval = {}
                            lceda_notes.extend([str(e) for e in (pval.get("errors") or [])])
                            if pval.get("pcbFull"):
                                pdec = _decode_js_blob_to_pngs(pval.get("pcbFull"))
                                tp_f = out_dir / f"{pfx}pcb_full.png"
                                if _save_verified_png([pdec[0][1] if pdec else None], tp_f, quality_metrics):
                                    pcb_full_png, pcb_ok = str(tp_f), True
                                    for zi in pval.get("pcbZooms") or []:
                                        zdec = _decode_js_blob_to_pngs(zi.get("img"))
                                        zp = out_dir / f"{pfx}pcb_zoom_{_safe_slug(zi.get('name'), 'region')}.png"
                                        if _save_verified_png([zdec[0][1] if zdec else None], zp, quality_metrics):
                                            pcb_zoom_pngs[str(zi.get("name") or "region")] = str(zp)
                                    break
                            time.sleep(1.5)

                    # 2) Export Schematic pages in lightweight separate calls so multi-page schematics never stall PCB WebGL
                    if expected_sch_slots:
                        sch_w_clamped = max(1200, min(4096, int(sch_width_px)))
                        try:
                            pg_list = cli.invoke(
                                sid,
                                "return ((await eda.dmt_Schematic?.getAllSchematicPagesInfo?.()) || []).map((p, i) => ({ index: i, uuid: String(p.uuid || ''), name: String(p.name || p.title || ('P' + (i + 1))) }));",
                                timeout=25,
                            ).get("value") or []
                        except Exception as exc:
                            lceda_notes.append(f"schPageList:{exc}")
                            pg_list = []

                        if pg_list:
                            # Attempt one-shot vector PNG/ZIP export across the active schematic first
                            try:
                                first_uuid_js = json.dumps(str(pg_list[0].get("uuid") or ""))
                                zip_js = f"""
                                {to_b64_js}
                                const tab = await eda.dmt_EditorControl.openDocument({first_uuid_js});
                                if (tab && eda.dmt_EditorControl.activateDocument) await eda.dmt_EditorControl.activateDocument(tab);
                                await new Promise(r => setTimeout(r, 700));
                                try {{ return {{ pngObj: await toB64(await eda.sch_ManufactureData.getPngFile('sch_all', {{ width: {sch_w_clamped} }})) }}; }}
                                catch (e) {{ return {{ err: String(e) }}; }}
                                """
                                zval = cli.invoke(sid, zip_js, timeout=65).get("value") or {}
                                if zval.get("err"):
                                    lceda_notes.append(f"schGetPngFile:{zval['err']}")
                                zpngs = _decode_js_blob_to_pngs(zval.get("pngObj"))
                                if len(zpngs) == len(pg_list) or (len(zpngs) == 1 and len(pg_list) == 1):
                                    for idx_p, pg_meta in enumerate(pg_list):
                                        fname = expected_sch_slots[idx_p][3] if idx_p < len(expected_sch_slots) else f"{pfx}sch_{idx_p + 1}_{_safe_slug(pg_meta.get('name'), f'P{idx_p + 1}')}.png"
                                        tp = out_dir / fname
                                        if _save_verified_png([zpngs[idx_p][1]], tp, quality_metrics):
                                            got_sch_by_idx[idx_p] = str(tp)
                            except Exception as exc:
                                lceda_notes.append(f"schBulkPng:{exc}")

                            missing_pgs = [pg for pg in pg_list if int(pg.get("index") or 0) not in got_sch_by_idx]
                            for b_start in range(0, len(missing_pgs), 2):
                                batch = missing_pgs[b_start : b_start + 2]
                                batch_json = json.dumps(batch, ensure_ascii=False)
                                batch_js = f"""
                                const pages = {batch_json};
                                {to_b64_js}
                                const out = {{ schPages: [], errors: [] }};
                                for (const pg of pages) {{
                                  try {{
                                    const tab = await eda.dmt_EditorControl.openDocument(pg.uuid);
                                    if (tab && eda.dmt_EditorControl.activateDocument) await eda.dmt_EditorControl.activateDocument(tab);
                                    await new Promise(r => setTimeout(r, 750));
                                    await eda.dmt_EditorControl.zoomToAllPrimitives(tab);
                                    await new Promise(r => setTimeout(r, 700));
                                    const canvasObj = await toB64(await eda.dmt_EditorControl.getCurrentRenderedAreaImage(tab));
                                    out.schPages.push({{ index: pg.index, name: pg.name, canvasObj }});
                                  }} catch (e) {{ out.errors.push(String(e)); }}
                                }}
                                return out;
                                """
                                try:
                                    bval = cli.invoke(sid, batch_js, timeout=48).get("value") or {}
                                    lceda_notes.extend([str(e) for e in (bval.get("errors") or [])])
                                    for spg in bval.get("schPages") or []:
                                        idx_p = int(spg.get("index") or 0)
                                        fname = expected_sch_slots[idx_p][3] if idx_p < len(expected_sch_slots) else f"{pfx}sch_{idx_p + 1}_{_safe_slug(spg.get('name'), f'P{idx_p + 1}')}.png"
                                        tp = out_dir / fname
                                        cdec = _decode_js_blob_to_pngs(spg.get("canvasObj"))
                                        if _save_verified_png([cdec[0][1] if cdec else None], tp, quality_metrics):
                                            got_sch_by_idx[idx_p] = str(tp)
                                except Exception as exc:
                                    lceda_notes.append(f"schBatch[{b_start}]:{exc}")

                    if (pcb_doc is not None and pcb_ok) or (pcb_doc is None and len(got_sch_by_idx) > 0):
                        renderer_used = f"lceda_pro_native_{'headless' if h_mode else 'gui'}"
                        break
                except Exception as exc:
                    lceda_notes.append(f"headless={h_mode}: {exc}")
                finally:
                    if sid is not None:
                        try:
                            cli.close_session(sid, destroy=True)
                        except (OSError, RuntimeError, TimeoutError, ValueError, subprocess.SubprocessError) as exc:  # cleanup: best-effort session teardown
                            logging.getLogger(__name__).debug("close_session(%s) cleanup warning: %s", sid, exc)

        if expected_sch_slots:
            sdoc_cache: dict[Path, tuple[SchematicDocument, dict[str, tuple[float, float, float, float]]]] = {}
            for g_idx, sf, pinfo, fname in expected_sch_slots:
                if g_idx in got_sch_by_idx:
                    sch_pngs.append(got_sch_by_idx[g_idx])
                else:
                    if sf not in sdoc_cache:
                        sdoc_cache[sf] = (parse_esch2(sf), _extract_symbol_part_bboxes(sf))
                    sdoc, sbbs = sdoc_cache[sf]
                    tp = out_dir / fname
                    _render_sch_geometry_png(sdoc, sbbs, tp, page_uuid=pinfo.doc_uuid if pinfo else None)
                    sch_pngs.append(str(tp))
                    quality_metrics[tp.name] = _verify_png_bytes(tp.read_bytes())
            for extra_idx in sorted(k for k in got_sch_by_idx if k >= len(expected_sch_slots)):
                sch_pngs.append(got_sch_by_idx[extra_idx])

        if pcb_doc is not None and pcb_full_png is None:
            tp_f = out_dir / f"{pfx}pcb_full.png"
            _render_pcb_geometry_png(pcb_doc, tp_f)
            pcb_full_png = str(tp_f)
            quality_metrics[tp_f.name] = _verify_png_bytes(tp_f.read_bytes())

        if pcb_doc is not None:
            for zr in regions:
                rname = str(zr.get("name") or "region")
                if rname not in pcb_zoom_pngs:
                    zp = out_dir / f"{pfx}pcb_zoom_{_safe_slug(rname, 'region')}.png"
                    _render_pcb_geometry_png(pcb_doc, zp, region_mil=zr)
                    pcb_zoom_pngs[rname] = str(zp)
                    quality_metrics[zp.name] = _verify_png_bytes(zp.read_bytes())

    return {"ok": True, "renderer": renderer_used, "sch_pngs": sch_pngs, "pcb_full_png": pcb_full_png, "pcb_zoom_pngs": pcb_zoom_pngs, "quality_metrics": quality_metrics, "lceda_notes": lceda_notes}

# ---------------------------------------------------------------------------
# 2. Deterministic Geometric "Human-Eye" Aesthetic Inspector (4 Defect Classes)
# ---------------------------------------------------------------------------
def _build_sch_page_obstacles(sch_doc: SchematicDocument, sym_bboxes: dict[str, tuple[float, float, float, float]], page_uuid: str) -> tuple[list[tuple[str, Any]], list[tuple[str, Any]], list[tuple[str, Polygon]], list[Any]]:
    wire_geoms, pin_geoms, net_boxes, sym_borders = [], [], [], []
    pinfo_o = sch_doc.pages.get(page_uuid) if page_uuid else next(iter(sch_doc.pages.values()), None)
    c_rec_o = pinfo_o.compacted_records.get(("CANVAS", "CANVAS")) if pinfo_o else None
    page_y_up = bool(c_rec_o and isinstance(c_rec_o.data, dict) and str(c_rec_o.data.get("yAxisDirection") or "").strip().lower() == "up")
    for wg in sch_doc.wires.values():
        if page_uuid and wg.page_uuid and wg.page_uuid != page_uuid:
            continue
        nl = (wg.net_name or wg.resolved_net or "").strip()
        for seg in wg.segments:
            if math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y) > 0.2:
                wire_geoms.append((nl or wg.id, LineString([(seg.start_x, seg.start_y), (seg.end_x, seg.end_y)]).buffer(1.15)))
        if nl and wg.segments and wg.net_attr_raw.get("valueVisible") is not False:
            s0 = wg.segments[0]
            nx = float(wg.net_attr_raw["x"]) if wg.net_attr_raw.get("x") is not None else 0.5 * (s0.start_x + s0.end_x) - 3.0 * len(nl)
            ny = float(wg.net_attr_raw["y"]) if wg.net_attr_raw.get("y") is not None else 0.5 * (s0.start_y + s0.end_y) - 1.0
            nw = max(7.0, len(nl) * 5.6)
            net_boxes.append((f"NET:{nl}", box(nx, ny, nx + nw, ny + 8.5) if page_y_up else box(nx, ny - 8.5, nx + nw, ny)))
    for comp in sch_doc.components.values():
        if comp.is_drawing_frame or (page_uuid and comp.page_uuid and comp.page_uuid != page_uuid):
            continue
        bb = _world_symbol_bbox(sch_doc, comp, sym_bboxes)
        sym_borders.append(Polygon([(bb[0], bb[1]), (bb[2], bb[1]), (bb[2], bb[3]), (bb[0], bb[3])]).exterior.buffer(0.9))
        for pin in sch_doc.symbol_pins.get(comp.symbol_uuid, {}).values():
            tip = transform_symbol_pin(pin, comp.x, comp.y, comp.rotation, comp.is_mirror)
            odx, ody = transform_pin_outward_dir(pin, comp.rotation, comp.is_mirror)
            pin_geoms.append((f"{comp.designator or comp.id}.{pin.pin_number}", LineString([(tip[0] - odx * max(pin.length, 4.0), tip[1] - ody * max(pin.length, 4.0)), tip]).buffer(1.15)))
    return wire_geoms, pin_geoms, net_boxes, sym_borders

def _inspect_sch_aesthetics(sch_files: list[Path]) -> list[VisualFinding]:
    findings: list[VisualFinding] = []
    for sf in sch_files:
        sdoc, sbbs = parse_esch2(sf), _extract_symbol_part_bboxes(sf)
        for pid in list(sdoc.pages.keys()) or [""]:
            wire_geoms, pin_geoms, net_boxes, _ = _build_sch_page_obstacles(sdoc, sbbs, pid)
            placed_attrs: list[tuple[str, str, Polygon]] = [(n, "NET", b) for n, b in net_boxes]
            for comp in sorted([c for c in sdoc.components.values() if not c.is_drawing_frame and not c.is_net_flag and (not pid or not c.page_uuid or c.page_uuid == pid)], key=lambda c: c.designator or c.id):
                des, bb = (comp.designator or comp.id).strip(), _world_symbol_bbox(sdoc, comp, sbbs)
                sym_box = box(*bb)
                for key in _VISIBLE_SCH_KEYS:
                    ent = comp.child_attrs.get(key)
                    if not ent or ent[2].get("valueVisible") is not True:
                        continue
                    aid, aval, ad = ent
                    tpoly = _sch_attr_polygon(comp, key, ad, bb)
                    if tpoly is None:
                        continue
                    loc = (round(tpoly.centroid.x, 1), round(tpoly.centroid.y, 1))
                    hit_w = next((wn for wn, wg in wire_geoms if tpoly.intersects(wg)), None)
                    hit_p = next((pn for pn, pg in pin_geoms if tpoly.intersects(pg)), None)
                    hit_l = next((f"{od}.{ok}" for od, ok, op in placed_attrs if tpoly.intersects(op) and tpoly.intersection(op).area > 1.5), None)
                    if hit_w or hit_p or hit_l:
                        tgt = f"wire '{hit_w}'" if hit_w else (f"pin '{hit_p}'" if hit_p else f"label '{hit_l}'")
                        findings.append(VisualFinding(code="SCH_LABEL_OVERLAPS_WIRE_OR_PIN", severity="WARNING", domain="SCH", designators=[des], location=loc, message=f"Schematic {sf.name}: {des} visible {key} ({aval!r}) at ({loc[0]}, {loc[1]}) collides with {tgt}.", metrics={"file": sf.name, "attr_id": aid, "key": key, "value": str(aval), "collision_target": tgt}))
                    else:
                        crowd = next(((f"{od}.{ok}", round(float(tpoly.distance(op)), 2)) for od, ok, op in placed_attrs if f"{od}.{ok}" != f"{des}.{key}" and 0.0 <= tpoly.distance(op) < 2.2), None)
                        sdrift = float(tpoly.distance(sym_box))
                        if crowd is not None or sdrift > 65.0:
                            rsn = f"crowded {crowd[1]} units from {crowd[0]}" if crowd else f"drifted {sdrift:.1f} units from {des} symbol"
                            findings.append(VisualFinding(code="SCH_TEXT_CROWDING", severity="WARNING", domain="SCH", designators=[des], location=loc, message=f"Schematic {sf.name}: {des} {key} ({aval!r}) is visually {rsn}.", metrics={"file": sf.name, "attr_id": aid, "key": key, "value": str(aval), "sym_drift_units": round(sdrift, 2)}))
                    placed_attrs.append((des, key, tpoly))
    return findings

def _is_cardinal_silk_angle(angle_deg: float) -> bool:
    a = float(angle_deg) % 360.0
    return min(abs(a - 0.0), abs(a - 360.0)) <= 1.0 or abs(a - 90.0) <= 1.0

def _evaluate_silk_ownership(tpoly: Polygon, cid: str, doc: PcbDocument, comp_bodies: dict[str, Polygon]) -> tuple[float, float, str, float, bool]:
    """Return `(own_dist, own_centroid_dist, nearest_other_des, nearest_other_dist, is_ambiguous)`."""
    comp, own_body = doc.components[cid], comp_bodies[cid]
    own_d, own_cd = float(tpoly.distance(own_body)), float(tpoly.centroid.distance(own_body))
    near_des, near_d, near_cd = "", float("inf"), float("inf")
    for ocid, ocomp in doc.components.items():
        if ocid != cid and ocomp.layer_id == comp.layer_id:
            obody = comp_bodies[ocid]
            if obody.area > 4.0 * max(own_body.area, 100.0) and obody.contains(own_body.centroid):
                continue
            de = float(tpoly.distance(obody))
            if de < near_d:
                near_d, near_cd, near_des = de, float(tpoly.centroid.distance(obody)), (ocomp.designator or ocid).strip()
    amb = bool(near_des and own_d > 16.0 and (near_d + 8.0 < own_d or (near_d < 55.0 and near_cd + 12.0 < own_cd)))
    return own_d, own_cd, near_des, near_d, amb

def _detect_passive_array_clusters(doc: PcbDocument) -> list[list[ComponentPrimitive]]:
    passives = [c for c in doc.components.values() if _PASSIVE_DES_RE.match((c.designator or "").strip())]
    clusters, seen = [], set()
    for axis in ("row", "col"):
        ordered = sorted(passives, key=lambda c: (c.layer_id, c.y if axis == "row" else c.x, c.x if axis == "row" else c.y))
        for i, seed in enumerate(ordered):
            if seed.id in seen:
                continue
            grp = [seed]
            for cand in ordered[i + 1 :]:
                if cand.id not in seen and cand.layer_id == seed.layer_id and (int(round(cand.angle)) % 180 == int(round(seed.angle)) % 180):
                    off = abs((cand.y - seed.y) if axis == "row" else (cand.x - seed.x))
                    along = abs((cand.x - grp[-1].x) if axis == "row" else (cand.y - grp[-1].y))
                    if off <= 16.0 and 18.0 <= along <= 210.0:
                        grp.append(cand)
            if len(grp) >= 3:
                seen.update(g.id for g in grp)
                clusters.append(grp)
    return clusters

def _inspect_pcb_aesthetics(doc: PcbDocument, *, max_silk_drift_mil: float = 115.0) -> list[VisualFinding]:
    findings: list[VisualFinding] = []
    comp_bodies = {cid: box(*component_body_box(doc, c)) for cid, c in doc.components.items()}
    via_raw_u = unary_union([via_to_geometry(v) for v in doc.vias.values()]) if doc.vias else Polygon()
    vis_silk: dict[str, tuple[str, dict[str, Any], Polygon]] = {}
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and str(rec.data.get("key") or "") == "Designator" and rec.data.get("valueVisible") is not False:
            pid, tpoly = str(rec.data.get("parentId") or ""), designator_text_polygon(rec.data)
            if pid in doc.components and tpoly is not None:
                vis_silk[pid] = (rec.rec_id, rec.data, tpoly)

    for cid, (aid, ad, tpoly) in sorted(vis_silk.items(), key=lambda kv: doc.components[kv[0]].designator or kv[0]):
        des = str(ad.get("value") or doc.components[cid].designator or cid).strip()
        own_d, _, near_des, near_d, ambiguous = _evaluate_silk_ownership(tpoly, cid, doc, comp_bodies)
        loc = (round(tpoly.centroid.x, 1), round(tpoly.centroid.y, 1))
        if not via_raw_u.is_empty and tpoly.intersects(via_raw_u):
            via_ov = float(tpoly.intersection(via_raw_u).area)
            if via_ov >= 0.5:
                findings.append(VisualFinding(code="PCB_SILKSCREEN_OVERLAP_VIA", severity="WARNING", domain="PCB", subcode="SILKSCREEN_ON_VIA", designators=[des], location=loc, message=f"PCB silkscreen '{des}' at ({loc[0]}, {loc[1]}) mil overlaps via copper/drill hole (overlap area {via_ov:.1f} mil^2).", metrics={"attr_id": aid, "designator": des, "via_overlap_area_mil2": round(via_ov, 2)}))
        if own_d > float(max_silk_drift_mil) or ambiguous:
            sub = "AMBIGUOUS_SILKSCREEN_OWNERSHIP" if ambiguous else "EXCESSIVE_SILKSCREEN_DRIFT"
            amb_s = f" and sits closer to neighbor {near_des} ({near_d:.1f} vs {own_d:.1f} mil — AMBIGUOUS_SILKSCREEN_OWNERSHIP)" if ambiguous else ""
            findings.append(VisualFinding(code="PCB_SILKSCREEN_DRIFTED_TOO_FAR", severity="WARNING", domain="PCB", subcode=sub, designators=[des] + ([near_des] if ambiguous and near_des != des else []), location=loc, message=f"PCB silkscreen '{des}' at ({loc[0]}, {loc[1]}) mil is {own_d:.1f} mil from {des} body{amb_s}.", metrics={"attr_id": aid, "designator": des, "own_body_distance_mil": round(own_d, 2), "max_silk_drift_mil": float(max_silk_drift_mil), "nearest_neighbor": near_des, "nearest_neighbor_distance_mil": round(near_d, 2) if math.isfinite(near_d) else None, "ambiguous_ownership": ambiguous}))
        ang = round(float(ad.get("angle") or 0.0) % 360.0, 2)
        if not _is_cardinal_silk_angle(ang):
            kind = "upside-down/inverted" if abs(ang - 180.0) <= 15.0 or abs(ang - 270.0) <= 15.0 else "non-cardinal tilted"
            findings.append(VisualFinding(code="PCB_SILKSCREEN_CHAOTIC_ORIENTATION", severity="WARNING", domain="PCB", subcode="NON_CARDINAL_OR_INVERTED_ANGLE", designators=[des], location=loc, message=f"PCB silkscreen '{des}' at ({loc[0]}, {loc[1]}) mil is rotated at {ang:.1f}° ({kind}); standard requires 0° or 90°.", metrics={"attr_id": aid, "designator": des, "angle_deg": ang, "target_angles_deg": [0.0, 90.0]}))

    flagged_orient = {f.designators[0] for f in findings if f.code == "PCB_SILKSCREEN_CHAOTIC_ORIENTATION" and f.designators}
    flagged_cluster: set[str] = set()
    for grp in _detect_passive_array_clusters(doc):
        card_a, rel_off = [], []
        for c in grp:
            if c.id in vis_silk:
                _, ad, tp = vis_silk[c.id]
                ang = round(float(ad.get("angle") or 0.0) % 360.0, 1)
                if _is_cardinal_silk_angle(ang):
                    card_a.append((c, 90.0 if abs(ang - 90.0) <= 1.0 else 0.0))
                rel_off.append((c, tp.centroid.x - c.x, tp.centroid.y - c.y))
        if len(card_a) >= 3 and 0 < sum(1 for _, a in card_a if a == 0.0) < len(card_a):
            c0 = sum(1 for _, a in card_a if a == 0.0)
            maj = 0.0 if c0 >= (len(card_a) - c0) else 90.0
            for c, a in card_a:
                des = (c.designator or c.id).strip()
                if a != maj and des not in flagged_orient:
                    tp = vis_silk[c.id][2]
                    findings.append(VisualFinding(code="PCB_SILKSCREEN_CHAOTIC_ORIENTATION", severity="WARNING", domain="PCB", subcode="INCONSISTENT_ARRAY_SILK_ANGLE", designators=[des], location=(round(tp.centroid.x, 1), round(tp.centroid.y, 1)), message=f"Aligned passive array {[g.designator for g in grp]} mixes silkscreen angles; '{des}' is {a:.0f}° vs {maj:.0f}°.", metrics={"designator": des, "angle_deg": a, "majority_angle_deg": maj}))
                    flagged_orient.add(des)
        is_row = abs(grp[-1].x - grp[0].x) >= abs(grp[-1].y - grp[0].y)
        if len(rel_off) >= 3:
            pvals = [dy if is_row else dx for _, dx, dy in rel_off]
            if max(pvals) - min(pvals) > 26.0:
                dlist = [(c.designator or c.id).strip() for c, _, _ in rel_off]
                findings.append(VisualFinding(code="PCB_PASSIVE_CLUSTER_MISALIGNED", severity="WARNING", domain="PCB", subcode="RAGGED_CLUSTER_SILKSCREEN_BASELINE", designators=dlist, location=(round(grp[0].x, 1), round(grp[0].y, 1)), message=f"Aligned passive cluster {dlist} has ragged silkscreen baselines (spread {max(pvals) - min(pvals):.1f} mil).", metrics={"cluster": dlist, "baseline_spread_mil": round(max(pvals) - min(pvals), 2)}))
                flagged_cluster.update(dlist)
        cperp = [c.y if is_row else c.x for c in grp]
        if 3.0 < (max(cperp) - min(cperp)) <= 16.0:
            if not any(ln.layer_id == c.layer_id and LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).intersects(comp_bodies[c.id].buffer(2.0)) for c in grp for ln in doc.lines.values()):
                dlist = [(c.designator or c.id).strip() for c in grp]
                findings.append(VisualFinding(code="PCB_PASSIVE_CLUSTER_MISALIGNED", severity="WARNING", domain="PCB", subcode="UNROUTED_PASSIVE_ROW_JITTER", designators=dlist, location=(round(grp[0].x, 1), round(grp[0].y, 1)), message=f"Passive cluster {dlist} has {max(cperp) - min(cperp):.1f} mil off-axis placement jitter.", metrics={"cluster": dlist, "jitter_mil": round(max(cperp) - min(cperp), 2)}))

    s_items = list(vis_silk.items())
    for i, (cid_a, (_, ad_a, pa)) in enumerate(s_items):
        ca, da = doc.components[cid_a], str(ad_a.get("value") or doc.components[cid_a].designator or cid_a).strip()
        for cid_b, (_, ad_b, pb) in s_items[i + 1 :]:
            cb, db = doc.components[cid_b], str(ad_b.get("value") or doc.components[cid_b].designator or cid_b).strip()
            gap = float(pa.distance(pb))
            if ca.layer_id == cb.layer_id and gap < 3.5 and not ({da, db} <= flagged_cluster):
                findings.append(VisualFinding(code="PCB_PASSIVE_CLUSTER_MISALIGNED", severity="WARNING", domain="PCB", subcode="PCB_SILKSCREEN_CROWDING", designators=[da, db], location=(round(0.5 * (pa.centroid.x + pb.centroid.x), 1), round(0.5 * (pa.centroid.y + pb.centroid.y), 1)), message=f"PCB silkscreen labels '{da}' and '{db}' collide/crowd (gap {gap:.1f} mil < 3.5 mil).", metrics={"pair": [da, db], "gap_mil": round(gap, 2)}))
    return findings

def inspect_visual_aesthetics(project_path: str | Path, *, max_silk_drift_mil: float = 115.0) -> list[VisualFinding]:
    """Run deterministic human-eye aesthetic inspection across `.esch2` and `.epcb2` files."""
    pcb_file, sch_files = _find_project_pcb_and_sch(Path(project_path))
    out = _inspect_sch_aesthetics(sch_files) if sch_files else []
    if pcb_file is not None:
        out.extend(_inspect_pcb_aesthetics(parse_epcb2(pcb_file), max_silk_drift_mil=max_silk_drift_mil))
    return out

# ---------------------------------------------------------------------------
# Multimodal Vision LLM Hybrid Query (Zero extra SDK dependencies)
# ---------------------------------------------------------------------------
def _resolve_vision_config(vision_provider: str) -> dict[str, str] | None:
    prov = (vision_provider or "auto").strip().lower()
    if prov in ("offline", "none", "geometric"):
        return None
    ck, gk, ok = os.environ.get("RF_PILOT_VISION_API_KEY", "").strip(), os.environ.get("GEMINI_API_KEY", "").strip(), os.environ.get("OPENAI_API_KEY", "").strip()
    if (prov in ("auto", "custom") and ck) or (prov == "openai" and (ok or ck)):
        return {"kind": "openai_compat", "api_key": ck or ok, "base_url": os.environ.get("RF_PILOT_VISION_BASE_URL") or os.environ.get("OPENAI_BASE_URL") or "https://api.openai.com/v1", "model": os.environ.get("RF_PILOT_VISION_MODEL") or "gpt-4o-mini"}
    if prov in ("auto", "gemini") and gk:
        return {"kind": "gemini", "api_key": gk, "base_url": "https://generativelanguage.googleapis.com/v1beta", "model": os.environ.get("RF_PILOT_VISION_MODEL") or "gemini-2.5-flash"}
    if prov == "auto" and ok:
        return {"kind": "openai_compat", "api_key": ok, "base_url": os.environ.get("OPENAI_BASE_URL") or "https://api.openai.com/v1", "model": os.environ.get("RF_PILOT_VISION_MODEL") or "gpt-4o-mini"}
    return None

def _query_multimodal_vision_llm(cfg: dict[str, str], png_paths: list[str], preflight_digest: dict[str, Any]) -> tuple[list[VisualFinding], str]:
    prompt_txt = (
        "Inspect the attached EasyEDA Pro PNG image(s) with 86-rule preflight summary "
        f"{json.dumps(preflight_digest, ensure_ascii=False)}. Return ONLY valid JSON: "
        "{\"findings\": [{\"code\": \"SCH_LABEL_OVERLAPS_WIRE_OR_PIN|PCB_SILKSCREEN_DRIFTED_TOO_FAR|"
        "PCB_SILKSCREEN_CHAOTIC_ORIENTATION|PCB_SILKSCREEN_OVERLAP_VIA|PCB_PASSIVE_CLUSTER_MISALIGNED|SCH_TEXT_CROWDING\", "
        "\"severity\": \"WARNING\", \"domain\": \"PCB|SCH\", \"designators\": [\"R1\"], \"message\": \"...\"}], \"summary\": \"...\"}."
    )
    imgs_b64 = [base64.b64encode(Path(p).read_bytes()).decode("ascii") for p in png_paths[:2] if Path(p).is_file()]
    if not imgs_b64:
        return [], "no_png_for_vision"
    if cfg["kind"] == "gemini":
        url = f"{cfg['base_url'].rstrip('/')}/models/{cfg['model']}:generateContent?key={cfg['api_key']}"
        parts: list[dict[str, Any]] = [{"text": prompt_txt}] + [{"inline_data": {"mime_type": "image/png", "data": b}} for b in imgs_b64]
        body, headers = {"contents": [{"parts": parts}], "generationConfig": {"responseMimeType": "application/json"}}, {"Content-Type": "application/json"}
    else:
        url = f"{cfg['base_url'].rstrip('/')}/chat/completions"
        content: list[dict[str, Any]] = [{"type": "text", "text": prompt_txt}] + [{"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b}"}} for b in imgs_b64]
        body, headers = {"model": cfg["model"], "messages": [{"role": "user", "content": content}], "temperature": 0.1}, {"Content-Type": "application/json", "Authorization": f"Bearer {cfg['api_key']}"}
    req = urllib.request.Request(url, data=json.dumps(body).encode("utf-8"), headers=headers, method="POST")
    with urllib.request.urlopen(req, timeout=25) as resp:
        raw_json = json.loads(resp.read().decode("utf-8", errors="replace"))
    cands = raw_json.get("candidates") or []
    choices = raw_json.get("choices") or []
    txt_out = ("".join(str(p.get("text") or "") for p in ((cands[0].get("content") or {}).get("parts") or [])) if cands else "") if cfg["kind"] == "gemini" else (str(((choices[0].get("message") or {}).get("content")) or "") if choices else "")
    m = re.search(r"\{.*\}", txt_out, re.DOTALL)
    parsed = json.loads(m.group(0)) if m else {}
    vfs = [VisualFinding(code=str(it.get("code") or "VISUAL_AESTHETIC_NOTE"), severity=str(it.get("severity") or "WARNING").upper(), domain=str(it.get("domain") or "PCB").upper(), designators=[str(d) for d in (it.get("designators") or []) if str(d).strip()], message=str(it.get("message") or "Vision LLM flagged visual defect"), source="vision_llm") for it in (parsed.get("findings") or []) if isinstance(it, dict)]
    return vfs, str(parsed.get("summary") or f"Queried {cfg['kind']}:{cfg['model']}")

# ---------------------------------------------------------------------------
# 3. 1-Pass Deterministic Auto-Refinement, Close-Up Stitcher & HTML Report
# ---------------------------------------------------------------------------
def _refine_sch_label_aesthetics(sch_files: list[Path]) -> list[dict[str, Any]]:
    actions: list[dict[str, Any]] = []
    for sf in sch_files:
        sdoc, sbbs = parse_esch2(sf), _extract_symbol_part_bboxes(sf)
        sp = SafeEschPatcher(sdoc)
        for pid in list(sdoc.pages.keys()) or [""]:
            wire_geoms, pin_geoms, net_boxes, sym_borders = _build_sch_page_obstacles(sdoc, sbbs, pid)
            obs_list = [wg.buffer(0.9) for _, wg in wire_geoms] + [pg.buffer(0.9) for _, pg in pin_geoms] + list(sym_borders)
            hard_obs = unary_union(obs_list) if obs_list else Polygon()
            entries = []
            for comp in sorted([c for c in sdoc.components.values() if not c.is_drawing_frame and not c.is_net_flag and (not pid or not c.page_uuid or c.page_uuid == pid)], key=lambda c: c.designator or c.id):
                bb = _world_symbol_bbox(sdoc, comp, sbbs)
                for key in _VISIBLE_SCH_KEYS:
                    ent = comp.child_attrs.get(key)
                    if ent and ent[2].get("valueVisible") is True:
                        poly = _sch_attr_polygon(comp, key, ent[2], bb)
                        if poly is not None:
                            entries.append((comp, key, ent[0], str(ent[1]), ent[2], bb, poly))
            placed: list[Polygon] = [b for _, b in net_boxes]
            needs_fix = []
            for item in entries:
                comp, key, aid, aval, ad, bb, poly = item
                if (not hard_obs.is_empty and poly.intersects(hard_obs)) or poly.distance(box(*bb)) > 65.0 or any(poly.distance(op) < 2.3 for op in placed):
                    needs_fix.append(item)
                else:
                    placed.append(poly)
            for comp, key, aid, aval, ad, bb, old_poly in needs_fix:
                fs = max(7.0, float(ad.get("fontSize") or 9.72222))
                tw, th = max(fs * 0.75, len(aval) * fs * 0.62), fs * 1.02
                bx0, by0, bx1, by1 = bb
                cx, cy, sym_box = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1), box(*bb)
                cands: list[tuple[float, float]] = []
                for d in (4.0, 8.0, 13.0, 19.0, 26.0, 35.0, 46.0):
                    ring = [(bx0, by0 - d), (cx - 0.5 * tw, by0 - d), (bx1 - tw, by0 - d), (bx1 + d, by0 + th), (bx0 - tw - d, by0 + th), (bx1 + d, cy), (bx0 - tw - d, cy), (bx0, by1 + th + d), (bx1 + d, by0 - d), (bx0 - tw - d, by0 - d)] if key == "Designator" else [(bx0, by1 + th + d), (cx - 0.5 * tw, by1 + th + d), (bx1 - tw, by1 + th + d), (bx1 + d, by1), (bx0 - tw - d, by1), (bx0, by0 - d), (bx1 + d, by1 + th + d), (bx0 - tw - d, by1 + th + d)]
                    cands.extend((round(px, 2), round(py, 2)) for px, py in ring)
                best, best_d = None, float("inf")
                for nx, ny in cands:
                    cpoly = _sch_attr_polygon(comp, key, dict(ad, x=nx, y=ny, rotation=0, align="LEFT_BOTTOM"), bb)
                    if cpoly is not None and (hard_obs.is_empty or not cpoly.intersects(hard_obs)) and not any(cpoly.distance(op) < 2.6 for op in placed):
                        ds = float(cpoly.distance(sym_box))
                        if ds <= 60.0 and ds < best_d:
                            best_d, best = ds, (nx, ny, cpoly)
                            if ds <= 9.0:
                                break
                if best is not None:
                    nx, ny, npoly = best
                    tpid = pid or sp._default_page_uuid
                    sp._queue_line(sp._format_record("ATTR", aid, sp._alloc_ticket(tpid), dict(ad, x=nx, y=ny, rotation=0, align="LEFT_BOTTOM")), tpid)
                    placed.append(npoly)
                    actions.append({"domain": "SCH", "file": sf.name, "designator": comp.designator or comp.id, "key": key, "value": aval, "from": [round(old_poly.centroid.x, 2), round(old_poly.centroid.y, 2)], "to": [nx, ny]})
        from .sch_functional_frames import _collect_existing_frame_boxes, frame_original_core_circuit

        if not _collect_existing_frame_boxes(sdoc):
            core_fr = frame_original_core_circuit(sp)
            if core_fr:
                actions.append({"domain": "SCH", "file": sf.name, "designator": "原有核心电路", "key": "FRAME", "value": "原有核心电路", "from": None, "to": core_fr.get("bbox")})
        if sp.pending_count > 0:
            sp.write_to_file(sf)
            sanitize_v3_schema_files(sf, None)
        from .sch_label_layout import optimize_schematic_labels_file

        opt_res = optimize_schematic_labels_file(sf, deduplicate_net_attrs=True)
        for mv in opt_res.get("moved_labels") or []:
            actions.append({"domain": "SCH", "file": sf.name, "designator": mv.get("text"), "key": mv.get("key"), "value": mv.get("text"), "from": mv.get("from"), "to": mv.get("to")})
    return actions

def _refine_pcb_silkscreen_aesthetics(pcb_file: Path, *, max_silk_drift_mil: float = 115.0) -> list[dict[str, Any]]:
    doc = parse_epcb2(pcb_file)
    patcher = SafeEpcb2Patcher(doc)
    actions: list[dict[str, Any]] = []
    cb_init = {cid: box(*component_body_box(doc, c)) for cid, c in doc.components.items()}
    for grp in _detect_passive_array_clusters(doc):
        is_row = abs(grp[-1].x - grp[0].x) >= abs(grp[-1].y - grp[0].y)
        cp = [c.y if is_row else c.x for c in grp]
        if 3.0 < (max(cp) - min(cp)) <= 16.0 and not any(ln.layer_id == c.layer_id and LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).intersects(cb_init[c.id].buffer(2.0)) for c in grp for ln in doc.lines.values()):
            tv = round(float(np.median(cp)), 2)
            for c in grp:
                nx, ny = (c.x, tv) if is_row else (tv, c.y)
                if abs(nx - c.x) > 0.5 or abs(ny - c.y) > 0.5:
                    old_xy = [round(c.x, 2), round(c.y, 2)]
                    patcher.move_component(c, nx, ny, angle=c.angle)
                    actions.append({"domain": "PCB_COMPONENT_ALIGN", "designator": c.designator, "from": old_xy, "to": [nx, ny]})

    bpoly = _board_bounds_polygon(doc)
    safe_board = bpoly.buffer(-8.0) if (bpoly is not None and not bpoly.is_empty) else None
    if safe_board is not None and safe_board.is_empty:
        safe_board = bpoly
    top_p, bot_p = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (1, 12)], [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (2, 12)]
    pad_raw = {3: unary_union(top_p) if top_p else Polygon(), 4: unary_union(bot_p) if bot_p else Polygon()}
    pad_buf = {3: pad_raw[3].buffer(3.8) if not pad_raw[3].is_empty else Polygon(), 4: pad_raw[4].buffer(3.8) if not pad_raw[4].is_empty else Polygon()}
    via_raw_u = unary_union([via_to_geometry(v) for v in doc.vias.values()]) if doc.vias else Polygon()
    via_buf_u = unary_union([via_to_geometry(v).buffer(2.8) for v in doc.vias.values()]) if doc.vias else Polygon()
    comp_bodies = {cid: box(*component_body_box(doc, c)) for cid, c in doc.components.items()}

    dirty_des = {d.upper() for f in _inspect_pcb_aesthetics(doc, max_silk_drift_mil=max_silk_drift_mil) for d in f.designators}
    for pf in run_preflight_audit(doc).findings:
        if pf.code in ("SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD"):
            dirty_des.update(d.upper() for d in pf.designators)
    initial_dirty_des = set(dirty_des)

    cluster_pref: dict[str, str] = {}
    for grp in _detect_passive_array_clusters(doc):
        g_des = {(c.designator or c.id).strip().upper() for c in grp}
        if g_des & dirty_des:
            dirty_des |= g_des
            pref = "top" if abs(grp[-1].x - grp[0].x) >= abs(grp[-1].y - grp[0].y) else "right"
            for c in grp:
                cluster_pref[c.id] = pref

    placed_polys: dict[int, list[Polygon]] = {3: [], 4: []}
    for rec in doc.compacted_records.values():
        if rec.rec_type == "STRING" and isinstance(rec.data, dict):
            side_s = int(rec.data.get("layerId") or 0)
            if side_s in (3, 4) and str(rec.data.get("text") or rec.data.get("value") or "").strip():
                spoly = designator_text_polygon(
                    {
                        "x": rec.data.get("x", 0.0),
                        "y": rec.data.get("y", 0.0),
                        "value": rec.data.get("text") or rec.data.get("value") or "",
                        "fontSize": rec.data.get("fontSize") or 36.0,
                        "angle": rec.data.get("angle") or 0.0,
                        "origin": rec.data.get("origin") or "LEFT_BOTTOM",
                    }
                )
                if spoly is not None and not spoly.is_empty:
                    placed_polys[side_s].append(spoly)
    to_reloc = []
    for rec in doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and str(rec.data.get("key") or "") == "Designator" and rec.data.get("valueVisible") is not False:
            comp = doc.components.get(str(rec.data.get("parentId") or ""))
            side = int(rec.data.get("layerId") or (4 if (comp and comp.layer_id == 2) else 3)) if comp else 0
            if comp and side in (3, 4):
                cpoly = designator_text_polygon(rec.data)
                if str(rec.data.get("value") or comp.designator or comp.id).strip().upper() not in dirty_des and cpoly is not None:
                    placed_polys[side].append(cpoly)
                else:
                    to_reloc.append((comp, rec, side, cpoly))

    to_reloc.sort(key=lambda it: (0 if it[0].id in cluster_pref else 1, -comp_bodies[it[0].id].area, it[0].designator or it[0].id))
    drift_cap = min(float(max_silk_drift_mil) - 6.0, 96.0)
    for comp, arec, side, old_poly in to_reloc:
        ad = arec.data if isinstance(arec.data, dict) else {}
        des = str(ad.get("value") or comp.designator or comp.id).strip()
        own_body = comp_bodies[comp.id]
        cb = own_body.bounds
        cx, cy = 0.5 * (cb[0] + cb[2]), 0.5 * (cb[1] + cb[3])
        fs = max(20.0, float(ad.get("fontSize") or 45.0))
        tw, th = max(fs * 0.65, len(des) * fs * 0.60), fs * 0.92
        sib_u = unary_union([g.buffer(4.2) for g in placed_polys[side]]) if placed_polys[side] else Polygon()
        other_body_list = [
            comp_bodies[ocid]
            for ocid, ocomp in doc.components.items()
            if ocid != comp.id
            and ocomp.layer_id == comp.layer_id
            and not (comp_bodies[ocid].area > 4.0 * max(own_body.area, 100.0) and comp_bodies[ocid].contains(own_body.centroid))
        ]
        other_bodies_u = unary_union(other_body_list) if other_body_list else Polygon()

        orig_via_ov = float(old_poly.intersection(via_raw_u).area) if (old_poly is not None and not via_raw_u.is_empty and old_poly.intersects(via_raw_u)) else 0.0
        orig_pad_ov = float(old_poly.intersection(pad_raw[side]).area) if (old_poly is not None and not pad_raw[side].is_empty and old_poly.intersects(pad_raw[side])) else 0.0
        orig_body_ov = float(old_poly.intersection(other_bodies_u).area) if (old_poly is not None and not other_bodies_u.is_empty and old_poly.intersects(other_bodies_u)) else 0.0

        pref_d = cluster_pref.get(comp.id, "")
        # Dense multi-ring, 8-direction + 0°/90° candidate lattice (including tight 3.5-9 mil offsets for crowded crystals like X1)
        cands = [
            (round(px, 1), round(py, 1), 0.0, tag)
            for ring in (3.5, 6.0, 9.0, 13.0, 18.0, 24.0, 31.0, 39.0, 48.0, 60.0, 74.0, 88.0)
            for px, py, tag in (
                (cx - 0.5 * tw, cb[3] + ring, "top"),
                (cx - 0.5 * tw, cb[1] - ring - th, "bottom"),
                (cb[2] + ring, cy - 0.5 * th, "right"),
                (cb[0] - ring - tw, cy - 0.5 * th, "left"),
                (cb[0], cb[3] + ring, "top"),
                (cb[2] - tw, cb[3] + ring, "top"),
                (cb[0], cb[1] - ring - th, "bottom"),
                (cb[2] - tw, cb[1] - ring - th, "bottom"),
                (cb[2] + ring, cb[3] - th, "right"),
                (cb[2] + ring, cb[1], "right"),
                (cb[0] - ring - tw, cb[3] - th, "left"),
                (cb[0] - ring - tw, cb[1], "left"),
                (cb[0] - ring - tw, cb[3] + max(3.5, ring * 0.5), "top"),
                (cb[2] + ring, cb[3] + max(3.5, ring * 0.5), "top"),
                (cb[0] - ring - tw, cb[1] - th - max(3.5, ring * 0.5), "bottom"),
                (cb[2] + ring, cb[1] - th - max(3.5, ring * 0.5), "bottom"),
            )
        ]
        cands.extend(
            (round(px, 1), round(py, 1), 90.0, tag)
            for r in (3.5, 6.5, 10.0, 15.0, 22.0, 30.0, 40.0, 52.0, 66.0)
            for px, py, tag in (
                (cb[0] - r, cy - 0.5 * tw, "left90"),
                (cb[2] + r + th, cy - 0.5 * tw, "right90"),
                (cb[0] - r, cb[1], "left90"),
                (cb[0] - r, cb[3] - tw, "left90"),
                (cb[2] + r + th, cb[1], "right90"),
                (cb[2] + r + th, cb[3] - tw, "right90"),
                (cx + 0.5 * th, cb[3] + r, "top90"),
                (cx + 0.5 * th, cb[1] - r - tw, "bottom90"),
            )
        )

        chosen = None
        chosen_sc = None
        for strict_pad, strict_via in ((True, True), (True, False), (False, False)):
            best_sc, best_cand = None, None
            for px, py, ang, tag in cands:
                poly = designator_text_polygon(dict(ad, x=px, y=py, angle=ang, origin="LEFT_BOTTOM"))
                if poly is None or poly.is_empty or (safe_board is not None and not safe_board.contains(poly)):
                    continue
                if not sib_u.is_empty and poly.intersects(sib_u):
                    continue

                # Hard non-negotiable guard: NEVER move silkscreen onto a via!
                via_ov_area = float(poly.intersection(via_raw_u).area) if (not via_raw_u.is_empty and poly.intersects(via_raw_u)) else 0.0
                if (orig_via_ov == 0.0 and via_ov_area > 0.0) or via_ov_area >= 0.2:
                    continue
                via_buf_hit = bool(not via_buf_u.is_empty and poly.intersects(via_buf_u))
                if strict_via and via_buf_hit:
                    continue

                # Hard non-negotiable guard: NEVER move silkscreen onto an exposed pad!
                pad_ov_area = float(poly.intersection(pad_raw[side]).area) if (not pad_raw[side].is_empty and poly.intersects(pad_raw[side])) else 0.0
                if (orig_pad_ov == 0.0 and pad_ov_area > 0.0) or pad_ov_area >= 0.2:
                    continue
                pad_buf_hit = bool(not pad_buf[side].is_empty and poly.intersects(pad_buf[side]))
                if strict_pad and pad_buf_hit:
                    continue

                # Neighbor body ownership guard: NEVER place silkscreen onto a neighbor component body!
                body_ov_area = float(poly.intersection(other_bodies_u).area) if (not other_bodies_u.is_empty and poly.intersects(other_bodies_u)) else 0.0
                if (orig_body_ov == 0.0 and body_ov_area > 0.0) or (strict_pad and body_ov_area > 0.0):
                    continue

                own_d, own_cd, near_des, near_d, amb = _evaluate_silk_ownership(poly, comp.id, doc, comp_bodies)
                if own_d > max(drift_cap, 25.0):
                    continue
                # Strict parent dominance: prefer own_d strictly < near_d to eliminate ambiguous ownership (e.g. X1 vs C8)
                strict_neighbor_closer = bool(near_des and near_d <= own_d + 0.5)
                min_m = (near_d - own_d) if math.isfinite(near_d) else 99.0
                ideal_own = 10.0 if (math.isfinite(near_d) and near_d < 55.0) else 18.0
                sc = (
                    1 if via_ov_area > 0.0 else 0,
                    round(via_ov_area, 2),
                    1 if pad_ov_area > 0.0 else 0,
                    round(pad_ov_area, 2),
                    1 if body_ov_area > 0.0 else 0,
                    round(body_ov_area, 2),
                    1 if amb else 0,
                    1 if strict_neighbor_closer else 0,
                    1 if via_buf_hit else 0,
                    1 if pad_buf_hit else 0,
                    round(
                        abs(own_d - ideal_own)
                        + (0.0 if (not pref_d or tag == pref_d) else 18.0)
                        + ((95.0 if pref_d else 24.0) if ang != 0.0 else 0.0)
                        - min(min_m, 45.0) * 0.25,
                        2,
                    ),
                    round(own_cd, 2),
                )
                if best_sc is None or sc < best_sc:
                    best_sc, best_cand = sc, (px, py, ang, poly)
            if best_cand is not None and best_sc is not None:
                if chosen_sc is None or best_sc < chosen_sc:
                    chosen, chosen_sc = best_cand, best_sc
                if chosen_sc[:8] == (0, 0.0, 0, 0.0, 0, 0.0, 0, 0):
                    break

        if chosen is not None and des.upper() not in initial_dirty_des:
            # Clean cluster sibling pulled in only for baseline alignment: never degrade clearance/angle/ownership
            if chosen_sc is None or chosen_sc[:10] != (0, 0.0, 0, 0.0, 0, 0.0, 0, 0, 0, 0) or chosen[2] != 0.0:
                chosen = None

        if chosen is not None:
            bx, by, bang, bpoly_lbl = chosen
            ox_f = float(ad["x"]) if ad.get("x") is not None else bx
            oy_f = float(ad["y"]) if ad.get("y") is not None else by
            old_xy, old_ang = [ad.get("x"), ad.get("y")], round(float(ad.get("angle") or 0.0) % 360.0, 1)
            if ad.get("x") is None or ad.get("y") is None or math.hypot(bx - ox_f, by - oy_f) > 0.3 or abs(bang - old_ang) > 0.3:
                if isinstance(arec.data, dict) and "path" in arec.data:
                    arec.data = {k: v for k, v in arec.data.items() if k != "path"}
                patcher.set_component_designator_pos(comp, bx, by, angle=bang, origin="LEFT_BOTTOM")
                placed_polys[side].append(bpoly_lbl)
                actions.append({"domain": "PCB", "designator": des, "from": old_xy, "from_angle": old_ang, "to": [bx, by], "to_angle": bang})
            elif old_poly is not None:
                placed_polys[side].append(old_poly)
        elif old_poly is not None:
            placed_polys[side].append(old_poly)

    from .router_silkscreen import auto_place_clean_silkscreen

    glob_silk = auto_place_clean_silkscreen(doc, patcher, board_margin_mil=12.0, pad_margin_mil=5.5, label_gap_mil=8.5)
    for rel_it in glob_silk.get("relocated") or []:
        actions.append({"domain": "PCB", "designator": rel_it.get("designator"), "from": rel_it.get("from"), "to": rel_it.get("to"), "to_angle": rel_it.get("angle")})

    if patcher.pending_count > 0:
        raw_lines = pcb_file.read_text(encoding="utf-8", errors="replace").splitlines()
        ins = doc.pcb_block_end_line
        if ins > 0 and raw_lines[ins - 1].rstrip() and not raw_lines[ins - 1].rstrip().endswith("|"):
            raw_lines[ins - 1] = raw_lines[ins - 1].rstrip() + "|"
        pcb_file.write_bytes(("\n".join(raw_lines[:ins] + patcher._pending_lines + raw_lines[ins:]) + "\n").encode("utf-8"))
        sanitize_v3_schema_files(None, pcb_file)
    return actions

def _visible_designator_polys_by_upper(pcb_doc: PcbDocument) -> dict[str, Polygon]:
    out: dict[str, Polygon] = {}
    for rec in pcb_doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and str(rec.data.get("key") or "") == "Designator" and rec.data.get("valueVisible") is not False:
            pid = str(rec.data.get("parentId") or "")
            comp = pcb_doc.components.get(pid)
            des = str(rec.data.get("value") or (comp.designator if comp else "") or "").strip().upper()
            tp = designator_text_polygon(rec.data)
            if des and tp is not None and not tp.is_empty:
                out[des] = tp
    return out

def _expand_crop_for_straddling_labels(docs: list[PcbDocument], x0: float, y0: float, x1: float, y1: float) -> tuple[float, float, float, float]:
    crop = box(x0, y0, x1, y1)
    inner = box(x0 + 14.0, y0 + 14.0, max(x0 + 15.0, x1 - 14.0), max(y0 + 15.0, y1 - 14.0))
    nx0, ny0, nx1, ny1 = x0, y0, x1, y1
    for doc in docs:
        for tp in _visible_designator_polys_by_upper(doc).values():
            tb = tp.buffer(8.0)
            if tb.intersects(crop) and not inner.contains(tb):
                bx0, by0, bx1, by1 = tb.bounds
                if bx0 < nx0 and nx0 - (bx0 - 14.0) <= 55.0:
                    nx0 = bx0 - 14.0
                if bx1 > nx1 and (bx1 + 14.0) - nx1 <= 55.0:
                    nx1 = bx1 + 14.0
                if by0 < ny0 and ny0 - (by0 - 14.0) <= 55.0:
                    ny0 = by0 - 14.0
                if by1 > ny1 and (by1 + 14.0) - ny1 <= 55.0:
                    ny1 = by1 + 14.0
    return nx0, ny0, nx1, ny1

def _primary_mcu_component(pcb_doc: PcbDocument) -> ComponentPrimitive | None:
    """Return the highest-pin-count multi-pin `U*` / `IC*` component (>= 16 pads) as the MCU core anchor."""
    pad_counts: dict[str, int] = {}
    for cid in pcb_doc.components:
        pn_map = pcb_doc.component_pin_nets.get(cid)
        if pn_map:
            pad_counts[cid] = len(pn_map)
    if not pad_counts:
        for p in pcb_doc.pads.values():
            pid_l = p.id
            for cid in pcb_doc.components:
                if pid_l.startswith(cid):
                    pad_counts[cid] = pad_counts.get(cid, 0) + 1
                    break
    best_comp: ComponentPrimitive | None = None
    best_cnt = 15
    for cid, comp in pcb_doc.components.items():
        des_u = (comp.designator or "").strip().upper()
        if not (des_u.startswith("U") or des_u.startswith("IC")):
            continue
        cnt = pad_counts.get(cid, 0)
        if cnt > best_cnt:
            best_cnt = cnt
            best_comp = comp
    return best_comp


def _compute_closeup_region_from_findings(pcb_doc: PcbDocument, findings: list[VisualFinding]) -> dict[str, Any]:
    xs, ys = [], []
    des_polys = _visible_designator_polys_by_upper(pcb_doc)
    for f in [x for x in findings if x.domain == "PCB"]:
        cx, cy = ([float(f.location[0])], [float(f.location[1])]) if f.location is not None else ([], [])
        for d in f.designators:
            du = d.strip().upper()
            comp = next((c for c in pcb_doc.components.values() if (c.designator or "").strip().upper() == du), None)
            if comp is not None:
                bb = component_body_box(pcb_doc, comp)
                cx.extend([bb[0], bb[2]])
                cy.extend([bb[1], bb[3]])
            if du in des_polys:
                tb = des_polys[du].buffer(10.0).bounds
                cx.extend([tb[0], tb[2]])
                cy.extend([tb[1], tb[3]])
        if not xs or (cx and max(xs + cx) - min(xs + cx) <= 440.0 and max(ys + cy) - min(ys + cy) <= 340.0):
            xs.extend(cx)
            ys.extend(cy)
    if not xs:
        bpoly = _board_bounds_polygon(pcb_doc)
        mcu_comp = _primary_mcu_component(pcb_doc)
        if mcu_comp is not None:
            mb = component_body_box(pcb_doc, mcu_comp)
            pad_m = 185.0
            x0, y0, x1, y1 = mb[0] - pad_m, mb[1] - pad_m, mb[2] + pad_m, mb[3] + pad_m
            if bpoly is not None and not bpoly.is_empty:
                bx0, by0, bx1, by1 = bpoly.bounds
                x0, y0 = max(bx0 - 30.0, x0), max(by0 - 30.0, y0)
                x1, y1 = min(bx1 + 30.0, x1), min(by1 + 30.0, y1)
            x0, y0, x1, y1 = _expand_crop_for_straddling_labels([pcb_doc], x0, y0, x1, y1)
            return {"name": "closeup", "left": round(x0, 1), "right": round(x1, 1), "bottom": round(y0, 1), "top": round(y1, 1)}
        bx0, by0, bx1, by1 = bpoly.bounds if (bpoly is not None and not bpoly.is_empty) else (0.0, 0.0, 600.0, 450.0)
        return {"name": "closeup", "left": round(bx0, 1), "right": round(bx1, 1), "bottom": round(by0, 1), "top": round(by1, 1)}
    margin = 92.0
    x0, x1, y0, y1 = min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin
    if x1 - x0 < 320.0:
        x0, x1 = 0.5 * (x0 + x1) - 160.0, 0.5 * (x0 + x1) + 160.0
    if y1 - y0 < 240.0:
        y0, y1 = 0.5 * (y0 + y1) - 120.0, 0.5 * (y0 + y1) + 120.0
    x0, y0, x1, y1 = _expand_crop_for_straddling_labels([pcb_doc], x0, y0, x1, y1)
    return {"name": "closeup", "left": round(x0, 1), "right": round(x1, 1), "bottom": round(y0, 1), "top": round(y1, 1)}

def _compute_closeup_region_from_repairs(
    before_doc: PcbDocument,
    after_doc: PcbDocument,
    pcb_repairs: list[dict[str, Any]],
    fallback_findings: list[VisualFinding],
) -> dict[str, Any]:
    """Select the densest spatial cluster of actually repaired PCB items covering BOTH old & new text bounds + >=90 mil margin."""
    old_polys = _visible_designator_polys_by_upper(before_doc)
    new_polys = _visible_designator_polys_by_upper(after_doc)
    old_comps = {(c.designator or "").strip().upper(): c for c in before_doc.components.values() if (c.designator or "").strip()}
    new_comps = {(c.designator or "").strip().upper(): c for c in after_doc.components.values() if (c.designator or "").strip()}

    item_boxes: list[tuple[str, float, float, float, float]] = []
    seen_des: set[str] = set()
    for r in pcb_repairs:
        du = str(r.get("designator") or "").strip().upper()
        if not du or du in seen_des:
            continue
        seen_des.add(du)
        core_xs, core_ys = [], []
        if du in new_comps:
            bb = component_body_box(after_doc, new_comps[du])
            core_xs.extend([bb[0], bb[2]])
            core_ys.extend([bb[1], bb[3]])
        if du in old_comps:
            bb0 = component_body_box(before_doc, old_comps[du])
            core_xs.extend([bb0[0], bb0[2]])
            core_ys.extend([bb0[1], bb0[3]])
        if du in new_polys:
            nb = new_polys[du].buffer(10.0).bounds
            core_xs.extend([nb[0], nb[2]])
            core_ys.extend([nb[1], nb[3]])
        if not core_xs:
            continue
        ix0, ix1, iy0, iy1 = min(core_xs), max(core_xs), min(core_ys), max(core_ys)
        if du in old_polys:
            ob = old_polys[du].buffer(10.0).bounds
            ux0, ux1, uy0, uy1 = min(ix0, ob[0]), max(ix1, ob[2]), min(iy0, ob[1]), max(iy1, ob[3])
            if (ux1 - ux0) <= 460.0 and (uy1 - uy0) <= 360.0:
                ix0, ix1, iy0, iy1 = ux0, ux1, uy0, uy1
        item_boxes.append((du, ix0, iy0, ix1, iy1))

    if not item_boxes:
        return _compute_closeup_region_from_findings(after_doc, fallback_findings)

    mcu_anchor = _primary_mcu_component(after_doc)
    mcu_xy = (mcu_anchor.x, mcu_anchor.y) if mcu_anchor is not None else None
    best_cluster: tuple[int, float, float, float, float, float, float] | None = None
    for idx_s, (_, sx0, sy0, sx1, sy1) in enumerate(item_boxes):
        scx, scy = 0.5 * (sx0 + sx1), 0.5 * (sy0 + sy1)
        ux0, uy0, ux1, uy1 = sx0, sy0, sx1, sy1
        cnt = 1
        others = sorted(
            (math.hypot(0.5 * (bx0 + bx1) - scx, 0.5 * (by0 + by1) - scy), bx0, by0, bx1, by1)
            for j, (_, bx0, by0, bx1, by1) in enumerate(item_boxes)
            if j != idx_s
        )
        for _, bx0, by0, bx1, by1 in others:
            cx0, cy0, cx1, cy1 = min(ux0, bx0), min(uy0, by0), max(ux1, bx1), max(uy1, by1)
            if (cx1 - cx0) <= 430.0 and (cy1 - cy0) <= 330.0:
                ux0, uy0, ux1, uy1 = cx0, cy0, cx1, cy1
                cnt += 1
        area = max(1.0, (ux1 - ux0) * (uy1 - uy0))
        mcu_prox = -math.hypot(0.5 * (ux0 + ux1) - mcu_xy[0], 0.5 * (uy0 + uy1) - mcu_xy[1]) if mcu_xy is not None else 0.0
        cand_key = (cnt, round(mcu_prox, 1), -area, ux0, uy0, ux1, uy1)
        if best_cluster is None or cand_key[:3] > best_cluster[:3]:
            best_cluster = cand_key

    assert best_cluster is not None
    _, _, _, ux0, uy0, ux1, uy1 = best_cluster
    margin = 92.0  # >= 85 mil margin around both old_poly & new_poly text bounds
    x0, x1, y0, y1 = ux0 - margin, ux1 + margin, uy0 - margin, uy1 + margin
    if x1 - x0 < 320.0:
        x0, x1 = 0.5 * (x0 + x1) - 160.0, 0.5 * (x0 + x1) + 160.0
    if y1 - y0 < 240.0:
        y0, y1 = 0.5 * (y0 + y1) - 120.0, 0.5 * (y0 + y1) + 120.0
    x0, y0, x1, y1 = _expand_crop_for_straddling_labels([before_doc, after_doc], x0, y0, x1, y1)
    return {"name": "closeup", "left": round(x0, 1), "right": round(x1, 1), "bottom": round(y0, 1), "top": round(y1, 1)}

def _format_repair_subtitle(all_repairs: list[dict[str, Any]], *, max_items: int = 10, max_chars: int = 92) -> str:
    items = list(dict.fromkeys(str(r.get("designator")).strip() for r in all_repairs if str(r.get("designator") or "").strip()))
    if not items:
        return "Visual board verification"
    prefix = f"Repaired {len(all_repairs)} aesthetic issue(s): "
    shown: list[str] = []
    for idx, des in enumerate(items[:max_items]):
        rem = len(items) - (idx + 1)
        suffix = f" (+{rem} more)" if rem > 0 else ""
        cand_body = ", ".join(shown + [des])
        if shown and (len(prefix) + len(cand_body) + len(suffix)) > max_chars:
            return f"{prefix}{', '.join(shown)} (+{len(items) - len(shown)} more)"
        shown.append(des)
    rem_final = len(items) - len(shown)
    return f"{prefix}{', '.join(shown)}" + (f" (+{rem_final} more)" if rem_final > 0 else "")

def _clean_truncate_subtitle(text: str, max_chars: int = 94) -> str:
    s = str(text or "").strip()
    if len(s) <= max_chars:
        return s
    cut = s[: max_chars - 3]
    for sep in (", ", " "):
        pos = cut.rfind(sep)
        if pos >= max(12, len(cut) // 2):
            return cut[:pos].rstrip(", ") + "..."
    return cut.rstrip(", ") + "..."

def _stitch_before_after_closeup_png(
    before_png: Path,
    after_png: Path,
    out_path: Path,
    *,
    subtitle: str = "",
    after_issue_count: int = 0,
) -> Path:
    with Image.open(before_png) as imb0, Image.open(after_png) as ima0:
        imb, ima = imb0.convert("RGB"), ima0.convert("RGB")
        th = max(imb.height, ima.height, 640)
        bw, aw = max(500, int(round(imb.width * (th / max(1, imb.height))))), max(500, int(round(ima.width * (th / max(1, ima.height)))))
        im_b, im_a = imb.resize((bw, th), Image.Resampling.LANCZOS), ima.resize((aw, th), Image.Resampling.LANCZOS)
    hh, gap, pad = 68, 16, 16
    canvas = Image.new("RGB", (pad + bw + gap + aw + pad, hh + th + pad), (15, 23, 42))
    draw = ImageDraw.Draw(canvas)
    ft, fs = _load_font(20), _load_font(13)
    draw.rectangle([pad, 12, pad + bw, hh - 8], fill=(69, 10, 10), outline=(239, 68, 68), width=2)
    draw.text((pad + 16, 22), "BEFORE — Human-Eye Aesthetic Defects", fill=(254, 202, 202), font=ft)
    if subtitle:
        draw.text((pad + 16, 44), _clean_truncate_subtitle(subtitle, max_chars=94), fill=(252, 165, 165), font=fs)
    rx0 = pad + bw + gap
    if int(after_issue_count) == 0:
        r_fill, r_out, r_tcol, r_scol = (6, 78, 59), (16, 185, 129), (209, 250, 229), (110, 231, 183)
        r_title = "AFTER — 1-Pass Auto-Refined Clean Silkscreen"
        r_sub = "0°/90° cardinal orientation · tight parent ownership · 0 remaining issues"
    else:
        r_fill, r_out, r_tcol, r_scol = (120, 53, 15), (245, 158, 11), (254, 243, 199), (252, 211, 77)
        r_title = f"AFTER — 1-Pass Auto-Refined ({int(after_issue_count)} remaining)"
        r_sub = f"{int(after_issue_count)} residual aesthetic finding(s) remaining — manual review advised"
    draw.rectangle([rx0, 12, rx0 + aw, hh - 8], fill=r_fill, outline=r_out, width=2)
    draw.text((rx0 + 16, 22), r_title, fill=r_tcol, font=ft)
    draw.text((rx0 + 16, 44), _clean_truncate_subtitle(r_sub, max_chars=94), fill=r_scol, font=fs)
    canvas.paste(im_b, (pad, hh))
    canvas.paste(im_a, (rx0, hh))
    draw.rectangle([pad, hh, pad + bw, hh + th], outline=(239, 68, 68), width=2)
    draw.rectangle([rx0, hh, rx0 + aw, hh + th], outline=r_out, width=2)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path, format="PNG")
    return out_path

def _write_visual_review_html(out_html: Path, *, project_name: str, status: str, vision_mode: str, vision_note: str, before_findings: list[dict[str, Any]], after_findings: list[dict[str, Any]] | None, repairs: list[dict[str, Any]], preflight_summary: dict[str, Any], image_paths: dict[str, Any]) -> Path:
    def _img(pstr: str | None, cap: str) -> str:
        if not pstr or not Path(pstr).is_file():
            return ""
        return f'<figure class="shot"><img src="data:image/png;base64,{base64.b64encode(Path(pstr).read_bytes()).decode("ascii")}" alt="{html.escape(cap)}"/><figcaption>{html.escape(cap)}</figcaption></figure>'

    rf = "".join(f"<tr><td><span class='badge'>{html.escape(str(f.get('domain')))}</span></td><td><code>{html.escape(str(f.get('code')))}</code>" + (f"<br/><small>{html.escape(str(f.get('subcode')))}</small>" if f.get("subcode") else "") + f"</td><td>{html.escape(', '.join(f.get('designators') or []))}</td><td>{html.escape(str(f.get('message')))}</td></tr>" for f in before_findings) or "<tr><td colspan='4'>0 visual aesthetic defects detected.</td></tr>"
    rr = "".join(f"<tr><td>{html.escape(str(r.get('domain')))}</td><td><b>{html.escape(str(r.get('designator')))}</b></td><td>{html.escape(str(r.get('from')))} ({html.escape(str(r.get('from_angle', 0)))}°)</td><td>{html.escape(str(r.get('to')))} ({html.escape(str(r.get('to_angle', 0)))}°)</td></tr>" for r in repairs) or "<tr><td colspan='4'>No mutations applied in this pass.</td></tr>"
    ac = len(after_findings) if after_findings is not None else "N/A (Preview)"
    sch_tags = [_img(p, f"Before Schematic ({Path(p).name})") for p in (image_paths.get("before_sch") or [])] + [_img(p, f"After Schematic ({Path(p).name})") for p in (image_paths.get("after_sch") or [])]
    doc_s = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"/><title>RF-Pilot Visual Review — {html.escape(project_name)}</title>
<style>body{{background:#020617;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif;margin:0;padding:28px}}h1,h2{{color:#f8fafc;margin:0 0 12px}}.kpis{{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:14px;margin:18px 0 24px}}.card{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:14px 16px}}.card .lbl{{color:#94a3b8;font-size:12px;text-transform:uppercase}}.card .val{{font-size:22px;font-weight:700;margin-top:4px;color:#38bdf8}}.note{{background:#0f172a;border-left:4px solid #38bdf8;padding:12px 16px;border-radius:6px;margin-bottom:22px;color:#cbd5e1}}table{{width:100%;border-collapse:collapse;background:#0f172a;border-radius:10px;overflow:hidden;margin-bottom:24px}}th,td{{padding:10px 12px;border-bottom:1px solid #1e293b;text-align:left;font-size:13.5px}}th{{background:#1e293b;color:#cbd5e1}}.grid2{{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:16px;margin-bottom:24px}}.shot{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:10px;margin:0 0 18px}}.shot img{{width:100%;height:auto;border-radius:6px;display:block}}.shot figcaption{{color:#94a3b8;font-size:12.5px;margin-top:8px;text-align:center}}.badge{{background:#78350f;color:#fde68a;padding:2px 8px;border-radius:99px;font-size:11.5px}}code{{color:#fbbf24}}</style></head>
<body><h1>Multimodal Human-Eye Visual Review — {html.escape(project_name)}</h1>
<div class="kpis"><div class="card"><div class="lbl">Review Status</div><div class="val">{html.escape(status)}</div></div><div class="card"><div class="lbl">Before Visual Issues</div><div class="val">{len(before_findings)}</div></div><div class="card"><div class="lbl">After Visual Issues</div><div class="val">{html.escape(str(ac))}</div></div><div class="card"><div class="lbl">86-Rule Preflight</div><div class="val">{preflight_summary.get('critical_count', 0)}C / {preflight_summary.get('warning_count', 0)}W</div></div><div class="card"><div class="lbl">Vision Engine</div><div class="val" style="font-size:14px">{html.escape(vision_mode)}</div></div></div>
<div class="note"><b>Vision Inspection Mode:</b> {html.escape(vision_note)}</div>
{_img(image_paths.get("before_vs_after_closeup"), "Side-by-Side Zoomed Close-Up (Before vs After)")}
<div class="grid2">{_img(image_paths.get("before_pcb_full"), "Before PCB Full View")}{_img(image_paths.get("after_pcb_full"), "After PCB Full View")}</div>
<div class="grid2">{''.join(sch_tags)}</div>
<h2>Detected Human-Eye Aesthetic Findings (Before)</h2><table><thead><tr><th>Domain</th><th>Rule Code</th><th>Designators</th><th>Finding Details</th></tr></thead><tbody>{rf}</tbody></table>
<h2>Deterministic Auto-Refinement Actions</h2><table><thead><tr><th>Domain</th><th>Designator</th><th>Before Pos / Angle</th><th>After Pos / Angle</th></tr></thead><tbody>{rr}</tbody></table></body></html>"""
    out_html.parent.mkdir(parents=True, exist_ok=True)
    out_html.write_text(doc_s, encoding="utf-8")
    return out_html

def _propose_repairs_from_findings(findings: list[VisualFinding]) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for f in findings:
        if f.code in ("SCH_LABEL_OVERLAPS_WIRE_OR_PIN", "SCH_TEXT_CROWDING"):
            out.append({"domain": "SCH", "code": f.code, "designators": list(f.designators), "action": "nudge_schematic_attr_to_whitespace", "description": f"Nudge {f.designators} schematic label clear of wires, pins, and sibling texts."})
        elif f.code in ("PCB_SILKSCREEN_DRIFTED_TOO_FAR", "PCB_SILKSCREEN_CHAOTIC_ORIENTATION", "PCB_PASSIVE_CLUSTER_MISALIGNED", "PCB_SILKSCREEN_OVERLAP_VIA"):
            out.append({"domain": "PCB", "code": f.code, "subcode": f.subcode, "designators": list(f.designators), "action": "reanchor_pcb_silkscreen_cardinal", "description": f"Re-anchor {f.designators} silkscreen 14~45 mil from parent body at 0°/90° cardinal angle clear of vias, pads, and neighbor bodies."})
    return out

def visual_board_review(
    project_path: str | Path,
    *,
    output_dir: str | Path = "output/visual_review",
    auto_refine: bool = True,
    confirmed: bool = False,
    vision_provider: str = "auto",
    max_silk_drift_mil: float = 115.0,
) -> dict[str, Any]:
    """Multimodal 'Human-Eye' Visual Board Review & Confirmation-Gated 1-Pass Auto-Refinement Loop."""
    src_path = Path(project_path).resolve()
    if not src_path.exists():
        raise FileNotFoundError(f"Project path does not exist: {src_path}")
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    proj_name = src_path.stem if src_path.is_file() else src_path.name

    pcb_file, _ = _find_project_pcb_and_sch(src_path)
    preflight_summary: dict[str, Any] = {"ran": False, "critical_count": 0, "warning_count": 0, "total_findings": 0}
    before_pcb_doc: PcbDocument | None = None
    if pcb_file is not None:
        before_pcb_doc = parse_epcb2(pcb_file)
        pf_rep = run_preflight_audit(before_pcb_doc)
        pff = list(pf_rep.to_dict().get("findings") or [])
        preflight_summary = {"ran": True, "bringup_ready": bool(pf_rep.bringup_ready), "critical_count": sum(1 for x in pff if str(x.get("severity")).upper() == "CRITICAL"), "warning_count": sum(1 for x in pff if str(x.get("severity")).upper() == "WARNING"), "total_findings": len(pff)}

    geom_findings = inspect_visual_aesthetics(src_path, max_silk_drift_mil=max_silk_drift_mil)
    is_confirmed = confirmed is True

    refined_dir = out_dir / "refined_project"
    refined_pcb: Path | None = None
    refined_schs: list[Path] = []
    all_repairs: list[dict[str, Any]] = []
    zoom_list: list[dict[str, Any]] = []
    before_sch_overlap = 0
    try:
        from .sch_label_layout import compute_sch_overlap_count

        _, src_schs_cnt = _find_project_pcb_and_sch(src_path)
        before_sch_overlap = sum(compute_sch_overlap_count(parse_esch2(sf_c)) for sf_c in src_schs_cnt)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError):
        before_sch_overlap = 0

    if is_confirmed and auto_refine:
        _, refined_pcb, refined_schs = _clone_or_stage_project(src_path, refined_dir)
        sch_repairs = _refine_sch_label_aesthetics(refined_schs) if refined_schs else []
        pcb_repairs = _refine_pcb_silkscreen_aesthetics(refined_pcb, max_silk_drift_mil=max_silk_drift_mil) if refined_pcb is not None else []
        all_repairs = sch_repairs + pcb_repairs
        if before_pcb_doc is not None and refined_pcb is not None:
            zoom_list = [_compute_closeup_region_from_repairs(before_pcb_doc, parse_epcb2(refined_pcb), pcb_repairs, geom_findings)]

    before_export = export_project_visual_pngs(src_path, output_dir=out_dir, prefix="before", zoom_regions=zoom_list)

    # Pixel-domain raster visual inspection on the actual exported PNGs + distilled open-source aesthetic score!
    before_pixel_findings: list[dict[str, Any]] = []
    before_aesthetic_score: dict[str, Any] = {}
    try:
        from .open_pattern_distill import compute_board_aesthetic_score
        from .pcb_gloss_river import inspect_rendered_png_pixels

        if before_export.get("pcb_full_png") and Path(before_export["pcb_full_png"]).is_file():
            before_pixel_findings.extend(inspect_rendered_png_pixels(before_export["pcb_full_png"], domain="pcb"))
        for spng in (before_export.get("sch_pngs") or [])[:4]:
            if spng and Path(spng).is_file():
                before_pixel_findings.extend(inspect_rendered_png_pixels(spng, domain="sch"))
        _, src_schs = _find_project_pcb_and_sch(src_path)
        src_sch_doc = parse_esch2(src_schs[0]) if src_schs else None
        before_aesthetic_score = compute_board_aesthetic_score(pcb_doc=before_pcb_doc, sch_doc=src_sch_doc)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        logging.getLogger(__name__).warning("Before-review pixel/aesthetic scoring failed: %s", exc)

    merged_findings = list(geom_findings)
    vision_cfg = _resolve_vision_config(vision_provider)
    if vision_cfg is not None:
        png_list = ([before_export["pcb_full_png"]] if before_export.get("pcb_full_png") else []) + list(before_export.get("sch_pngs") or [])
        try:
            llm_f, llm_sum = _query_multimodal_vision_llm(vision_cfg, png_list, preflight_summary)
            seen_k = {(f.code, tuple(sorted(d.upper() for d in f.designators))) for f in merged_findings}
            for vf in llm_f:
                vk = (vf.code, tuple(sorted(d.upper() for d in vf.designators)))
                if vk not in seen_k:
                    merged_findings.append(vf)
                    seen_k.add(vk)
            vision_mode = f"multimodal_llm_hybrid:{vision_cfg['kind']}:{vision_cfg['model']}"
            vision_note = f"Multimodal vision LLM ({vision_cfg['kind']}:{vision_cfg['model']}) merged with geometric inspector. {llm_sum}"
        except Exception as exc:
            vision_mode, vision_note = "geometric_aesthetic_offline_fallback", f"Vision API ({vision_cfg['kind']}) fell back cleanly to deterministic geometric inspector ({type(exc).__name__}: {exc})."
    else:
        vision_mode = "geometric_aesthetic_offline_fallback"
        vision_note = "No external vision LLM API key (GEMINI_API_KEY / OPENAI_API_KEY / RF_PILOT_VISION_API_KEY) configured; executed deterministic geometric-visual aesthetic inspection across exported PNGs & V3 sources."

    before_dicts, proposed_repairs = [f.to_dict() for f in merged_findings], _propose_repairs_from_findings(merged_findings)
    if not auto_refine or not is_confirmed:
        status = "CONFIRMATION_REQUIRED" if auto_refine else "AUDIT_ONLY"
        r_html = _write_visual_review_html(out_dir / "report_visual_review.html", project_name=proj_name, status=status, vision_mode=vision_mode, vision_note=vision_note, before_findings=before_dicts, after_findings=None, repairs=[], preflight_summary=preflight_summary, image_paths={"before_pcb_full": before_export.get("pcb_full_png"), "before_sch": before_export.get("sch_pngs")})
        return {"ok": True, "status": status, "project_mutated": False, "vision_mode": vision_mode, "pixel_vision_mode": "pixel_raster_active", "vision_status_note": vision_note, "renderer": before_export["renderer"], "before_pngs": {"sch_pngs": before_export["sch_pngs"], "pcb_full_png": before_export["pcb_full_png"]}, "before_visual_issue_count": len(before_dicts), "before_visual_findings": before_dicts, "before_pixel_findings": before_pixel_findings, "before_aesthetic_score": before_aesthetic_score, "proposed_repairs": proposed_repairs, "preflight_summary": preflight_summary, "report_html_path": str(r_html)}

    validation: dict[str, Any] = {"ran": False, "format_ok": True, "sch_format_errors": 0, "pcb_format_errors": 0}
    if detect_lceda_executable() is not None:
        cli = LcedaCli()
        validation["ran"] = True
        for rsf in refined_schs:
            fvs = cli.format_validate(rsf)
            validation["sch_format_errors"] += fvs.error_count
            validation["format_ok"] = bool(validation["format_ok"] and fvs.ok)
        if refined_pcb is not None:
            fvp = cli.format_validate(refined_pcb)
            validation["pcb_format_errors"] = fvp.error_count
            validation["format_ok"] = bool(validation["format_ok"] and fvp.ok)

    after_dicts = [f.to_dict() for f in inspect_visual_aesthetics(refined_dir, max_silk_drift_mil=max_silk_drift_mil)]
    after_export = export_project_visual_pngs(refined_dir, output_dir=out_dir, prefix="after", zoom_regions=zoom_list)
    if refined_pcb is not None:
        try:
            from .rf_board_polish import retune_rf_nets_post_repour

            if retune_rf_nets_post_repour(refined_pcb):
                after_export = export_project_visual_pngs(refined_dir, output_dir=out_dir, prefix="after", zoom_regions=zoom_list)
        except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
            logging.getLogger(__name__).warning("Post-repour RF impedance check failed: %s", exc)
    before_zoom, after_zoom = before_export["pcb_zoom_pngs"].get("closeup"), after_export["pcb_zoom_pngs"].get("closeup")
    left_src = before_zoom or before_export.get("pcb_full_png") or (before_export["sch_pngs"][0] if before_export["sch_pngs"] else None)
    right_src = after_zoom or after_export.get("pcb_full_png") or (after_export["sch_pngs"][0] if after_export["sch_pngs"] else None)

    stitched_closeup: str | None = None
    if left_src and right_src and Path(left_src).is_file() and Path(right_src).is_file():
        _stitch_before_after_closeup_png(
            Path(left_src),
            Path(right_src),
            out_dir / "before_vs_after_closeup.png",
            subtitle=_format_repair_subtitle(all_repairs),
            after_issue_count=len(after_dicts),
        )
        stitched_closeup = str(out_dir / "before_vs_after_closeup.png")
    after_pixel_findings: list[dict[str, Any]] = []
    after_aesthetic_score: dict[str, Any] = {}
    try:
        from .open_pattern_distill import compute_board_aesthetic_score
        from .pcb_gloss_river import inspect_rendered_png_pixels

        if after_export.get("pcb_full_png") and Path(after_export["pcb_full_png"]).is_file():
            after_pixel_findings.extend(inspect_rendered_png_pixels(after_export["pcb_full_png"], domain="pcb"))
        for spng in (after_export.get("sch_pngs") or [])[:4]:
            if spng and Path(spng).is_file():
                after_pixel_findings.extend(inspect_rendered_png_pixels(spng, domain="sch"))
        after_pcb_doc = parse_epcb2(refined_pcb) if refined_pcb is not None else None
        after_sch_doc = parse_esch2(refined_schs[0]) if refined_schs else None
        after_aesthetic_score = compute_board_aesthetic_score(pcb_doc=after_pcb_doc, sch_doc=after_sch_doc)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        logging.getLogger(__name__).warning("After-review pixel/aesthetic scoring failed: %s", exc)
    r_html = _write_visual_review_html(out_dir / "report_visual_review.html", project_name=proj_name, status="REFINED", vision_mode=vision_mode, vision_note=vision_note, before_findings=before_dicts, after_findings=after_dicts, repairs=all_repairs, preflight_summary=preflight_summary, image_paths={"before_vs_after_closeup": stitched_closeup, "before_pcb_full": before_export.get("pcb_full_png"), "after_pcb_full": after_export.get("pcb_full_png"), "before_sch": before_export.get("sch_pngs"), "after_sch": after_export.get("sch_pngs")})

    after_sch_overlap = before_sch_overlap
    try:
        from .sch_label_layout import compute_sch_overlap_count

        after_sch_overlap = sum(compute_sch_overlap_count(parse_esch2(rsf_c)) for rsf_c in refined_schs) if refined_schs else 0
    except (OSError, ValueError, TypeError, KeyError, RuntimeError):
        after_sch_overlap = before_sch_overlap
    pcb_col_after = 0
    if refined_pcb is not None:
        _ap_doc = parse_epcb2(refined_pcb)
        from .router_silkscreen import auto_place_clean_silkscreen as _audit_silk

        _audit_p = SafeEpcb2Patcher(_ap_doc)
        _audit_r = _audit_silk(_ap_doc, _audit_p, board_margin_mil=12.0, pad_margin_mil=5.5, label_gap_mil=8.5)
        pcb_col_after = int(_audit_r.get("pcb_silkscreen_collisions_before", 0))
    return {
        "ok": True, "status": "REFINED", "project_mutated": False, "refined_project_dir": str(refined_dir),
        "vision_mode": vision_mode, "pixel_vision_mode": "pixel_raster_active", "vision_status_note": vision_note, "renderer": after_export["renderer"],
        "before_pngs": {"sch_pngs": before_export["sch_pngs"], "pcb_full_png": before_export["pcb_full_png"], "closeup_png": before_zoom},
        "after_pngs": {"sch_pngs": after_export["sch_pngs"], "pcb_full_png": after_export["pcb_full_png"], "closeup_png": after_zoom},
        "before_vs_after_closeup_png": stitched_closeup, "report_html_path": str(r_html),
        "before_visual_issue_count": len(before_dicts), "before_visual_findings": before_dicts,
        "after_visual_issue_count": len(after_dicts), "after_visual_findings": after_dicts,
        "sch_overlap_before": before_sch_overlap, "sch_overlap_after": after_sch_overlap,
        "pcb_silkscreen_collisions_after": pcb_col_after,
        "before_pixel_findings": before_pixel_findings, "after_pixel_findings": after_pixel_findings,
        "before_aesthetic_score": before_aesthetic_score, "after_aesthetic_score": after_aesthetic_score,
        "repairs_applied": all_repairs, "preflight_summary": preflight_summary, "validation": validation,
    }
