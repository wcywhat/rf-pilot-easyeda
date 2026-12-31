"""Pure-Python RS-274X Gerber / Excellon drill parsers and .epcb2 CAM-layer projection for the v4.5 CAM audit engine."""

from __future__ import annotations

import ast, logging, math, re, zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from shapely import affinity, make_valid
from shapely.errors import GEOSException
from shapely.geometry import LineString, MultiPoint, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union


logger = logging.getLogger(__name__)


_INCH_TO_MM, _CHUNK_UNION = 25.4, 256


_SEV_RANK = {"CRITICAL": 0, "WARNING": 1, "INFO": 2}


_EXT_OR_CMD_RE = re.compile(r"%([^%]*)%|([^%*]+)\*")


_FS_RE = re.compile(r"^FS([LT])?([AI])?X(\d)(\d)Y(\d)(\d)", re.IGNORECASE)


_ADD_RE = re.compile(r"^ADD(\d+)([A-Za-z_.$][A-Za-z0-9_.$]*)(?:,(.+))?$")


_GCODE_RE, _DCODE_RE = re.compile(r"G0*(\d+)"), re.compile(r"D0*(\d+)")


_COORD_RE = re.compile(r"([XYIJ])([+-]?\d+(?:\.\d+)?)")


_EXC_TDEF_RE = re.compile(r"^T0*(\d+)(?:[FS]\d+(?:\.\d+)?)*C([0-9.]+)", re.IGNORECASE)


_EXC_TSEL_RE = re.compile(r"^T0*(\d+)$", re.IGNORECASE)


_EXC_XY_RE = re.compile(r"([XY])([+-]?\d+(?:\.\d+)?)", re.IGNORECASE)


_FILE_FMT_RE = re.compile(r"FILE_FORMAT\s*=\s*(\d+)\s*:\s*(\d+)", re.IGNORECASE)


_ZERO_FMT_RE = re.compile(r"\b(0+)\.(0+)\b")


_CAM_EXTS = {
    ".gtl", ".gbl", ".gts", ".gbs", ".gto", ".gbo", ".gko", ".gm1", ".oln",
    ".g1", ".g2", ".g3", ".g4", ".gl2", ".gl3", ".gp1", ".gp2",
    ".gbr", ".ger", ".art", ".pho", ".cmp", ".sol", ".stc", ".sts", ".plc", ".pls",
    ".drl", ".xln", ".exc", ".txt",
}


@dataclass
class GerberAperture:
    code: int
    shape: str
    params: tuple[float, ...]
    hole_mm: float = 0.0
    base_geom: BaseGeometry = field(default_factory=Polygon)


@dataclass
class DrillHit:
    x_mm: float
    y_mm: float
    diameter_mm: float
    plated: bool = True
    end_x_mm: float | None = None
    end_y_mm: float | None = None
    tool_code: str = ""
    source_file: str = ""

    @property
    def is_slot(self) -> bool:
        return self.end_x_mm is not None and self.end_y_mm is not None and math.hypot(self.end_x_mm - self.x_mm, self.end_y_mm - self.y_mm) > 1e-4

    @property
    def midpoint_mm(self) -> tuple[float, float]:
        if self.is_slot and self.end_x_mm is not None and self.end_y_mm is not None:
            return (0.5 * (self.x_mm + self.end_x_mm), 0.5 * (self.y_mm + self.end_y_mm))
        return (self.x_mm, self.y_mm)

    def to_geometry(self, quad_segs: int = 16) -> BaseGeometry:
        r = max(self.diameter_mm * 0.5, 0.01)
        if self.is_slot and self.end_x_mm is not None and self.end_y_mm is not None:
            return LineString([(self.x_mm, self.y_mm), (self.end_x_mm, self.end_y_mm)]).buffer(r, cap_style="round", quad_segs=quad_segs)
        return Point(self.x_mm, self.y_mm).buffer(r, quad_segs=quad_segs)


@dataclass
class GerberLayerData:
    canonical_name: str
    filename: str
    geometry: BaseGeometry = field(default_factory=Polygon)
    stroke_count: int = 0
    flash_count: int = 0
    region_count: int = 0
    clear_ops: int = 0
    unit_original: str = "mm"
    bounds_mm: tuple[float, float, float, float] | None = None


@dataclass
class CamGerberPack:
    source_path: str
    source_mode: str  # "gerber_excellon" or "epcb2_cam_projection"
    layers: dict[str, GerberLayerData] = field(default_factory=dict)
    drills: list[DrillHit] = field(default_factory=list)
    board_bounds_mm: tuple[float, float, float, float] = (0.0, 0.0, 10.0, 10.0)
    board_outline: BaseGeometry | None = None
    files_parsed: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


@dataclass
class CamAuditFinding:
    code: str
    severity: str
    layer: str
    location_mm: tuple[float, float]
    message: str
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "code": self.code, "severity": self.severity, "layer": self.layer,
            "location_mm": [round(float(self.location_mm[0]), 4), round(float(self.location_mm[1]), 4)],
            "message": self.message, "metrics": dict(self.metrics),
        }


def _safe_valid(geom: BaseGeometry | None) -> BaseGeometry:
    if geom is None or geom.is_empty:
        return Polygon()
    if geom.is_valid:
        return geom
    try:
        fixed = geom.buffer(0)
        return fixed if (not fixed.is_empty and fixed.is_valid) else make_valid(geom)
    except (GEOSException, ValueError) as exc:
        logger.debug("Geometry validation repair failed: %s", exc)
        return Polygon()


def _extract_polygons(geom: BaseGeometry | None) -> list[Polygon]:
    if geom is None or geom.is_empty:
        return []
    if isinstance(geom, Polygon):
        return [geom] if geom.area > 1e-10 else []
    out: list[Polygon] = []
    for g in getattr(geom, "geoms", []):
        out.extend(_extract_polygons(g))
    return out


def _safe_union(geoms: list[BaseGeometry]) -> BaseGeometry:
    try:
        return _safe_valid(unary_union(geoms))
    except (GEOSException, ValueError) as exc:
        logger.debug("unary_union fallback on %d geoms: %s", len(geoms), exc)
        rep = [g for g in (_safe_valid(x) for x in geoms) if not g.is_empty]
        return unary_union(rep) if rep else Polygon()


def _chunked_union(geoms: list[BaseGeometry]) -> BaseGeometry:
    cur = [g for g in geoms if g is not None and not g.is_empty]
    if not cur:
        return Polygon()
    if len(cur) == 1:
        return _safe_valid(cur[0])
    while len(cur) > _CHUNK_UNION:
        cur = [u for i in range(0, len(cur), _CHUNK_UNION) if not (u := _safe_union(cur[i : i + _CHUNK_UNION])).is_empty]
    return _safe_union(cur) if cur else Polygon()


def _safe_diff(a: BaseGeometry, b: BaseGeometry) -> BaseGeometry:
    if a.is_empty or b.is_empty:
        return a
    try:
        return _safe_valid(a.difference(b))
    except (GEOSException, ValueError) as exc:
        logger.debug("Geometry difference fallback: %s", exc)
        return _safe_valid(_safe_valid(a).difference(_safe_valid(b)))


def _parse_fixed_coord(raw: str, int_digits: int, dec_digits: int, zero_omission: str) -> float:
    if "." in raw:
        return float(raw)
    sign = -1.0 if raw.startswith("-") else 1.0
    digits = raw.lstrip("+-")
    if not digits:
        return 0.0
    if zero_omission == "T":
        digits = digits.ljust(int_digits + dec_digits, "0")
    return sign * (int(digits) / (10.0 ** dec_digits))


def _eval_am_expr(expr: str, params: dict[int, float]) -> float:
    s = re.sub(r"[xX]", "*", re.sub(r"\$(\d+)", lambda m: f"({params.get(int(m.group(1)), 0.0)!r})", expr.strip()))

    def _ev(n: ast.AST) -> float:
        if isinstance(n, ast.Expression):
            return _ev(n.body)
        if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
            return float(n.value)
        if isinstance(n, ast.UnaryOp) and isinstance(n.op, (ast.UAdd, ast.USub)):
            return _ev(n.operand) if isinstance(n.op, ast.UAdd) else -_ev(n.operand)
        if isinstance(n, ast.BinOp) and isinstance(n.op, (ast.Add, ast.Sub, ast.Mult, ast.Div)):
            a, b = _ev(n.left), _ev(n.right)
            if isinstance(n.op, ast.Add):
                return a + b
            if isinstance(n.op, ast.Sub):
                return a - b
            return (a * b) if isinstance(n.op, ast.Mult) else ((a / b) if abs(b) > 1e-12 else 0.0)
        raise ValueError(f"Unsupported RS-274X macro expression: {expr}")

    return _ev(ast.parse(s, mode="eval"))


def _eval_aperture_macro(prim_strs: list[str], vals: list[float], unit_scale: float) -> BaseGeometry:
    """Evaluate RS-274X `%AM` primitives (`1,4,5,20,21,22`) with safe arithmetic and exposure polarity."""
    params: dict[int, float] = {idx + 1: float(v) for idx, v in enumerate(vals)}
    acc: BaseGeometry = Polygon()
    for raw in prim_strs:
        st = raw.strip()
        if not st or st.startswith("0"):
            continue
        if st.startswith("$") and "=" in st:
            lhs, rhs = st.split("=", 1)
            if (mv := re.match(r"^\$(\d+)$", lhs.strip())):
                try:
                    params[int(mv.group(1))] = _eval_am_expr(rhs, params)
                except (ValueError, SyntaxError):
                    pass
            continue
        parts = [p.strip() for p in st.split(",") if p.strip()]
        if len(parts) < 3:
            continue
        try:
            code, exp = int(round(_eval_am_expr(parts[0], params))), int(round(_eval_am_expr(parts[1], params)))
            nums = [_eval_am_expr(p, params) for p in parts[2:]]
        except (ValueError, SyntaxError):
            continue
        g: BaseGeometry = Polygon()
        rot = 0.0
        if code == 1 and len(nums) >= 3:
            g = Point(nums[1] * unit_scale, nums[2] * unit_scale).buffer(max(nums[0] * unit_scale, 0.005) * 0.5, quad_segs=12)
            rot = nums[3] if len(nums) >= 4 else 0.0
        elif code == 4 and len(nums) >= 7:
            nv = int(round(nums[0]))
            need = 1 + 2 * (nv + 1)
            if nv >= 3 and len(nums) >= need:
                g = _safe_valid(Polygon([(nums[1 + 2 * k] * unit_scale, nums[2 + 2 * k] * unit_scale) for k in range(nv + 1)]))
                rot = nums[need] if len(nums) > need else 0.0
        elif code == 5 and len(nums) >= 5:
            nv, cx, cy, r, rot = max(3, int(round(nums[0]))), nums[1] * unit_scale, nums[2] * unit_scale, max(nums[3] * unit_scale * 0.5, 0.005), nums[4]
            g = Polygon([(cx + r * math.cos(math.radians(360.0 * k / nv)), cy + r * math.sin(math.radians(360.0 * k / nv))) for k in range(nv)])
        elif code == 20 and len(nums) >= 5:
            w, sx, sy, ex, ey = max(nums[0] * unit_scale, 0.005), nums[1] * unit_scale, nums[2] * unit_scale, nums[3] * unit_scale, nums[4] * unit_scale
            rot = nums[5] if len(nums) >= 6 else 0.0
            if math.hypot(ex - sx, ey - sy) > 1e-6:
                g = LineString([(sx, sy), (ex, ey)]).buffer(w * 0.5, cap_style="flat", quad_segs=4)
        elif code == 21 and len(nums) >= 4:
            w, h, cx, cy, rot = max(nums[0] * unit_scale, 0.005), max(nums[1] * unit_scale, 0.005), nums[2] * unit_scale, nums[3] * unit_scale, (nums[4] if len(nums) >= 5 else 0.0)
            g = box(cx - w * 0.5, cy - h * 0.5, cx + w * 0.5, cy + h * 0.5)
        elif code == 22 and len(nums) >= 4:
            w, h, lx, ly, rot = max(nums[0] * unit_scale, 0.005), max(nums[1] * unit_scale, 0.005), nums[2] * unit_scale, nums[3] * unit_scale, (nums[4] if len(nums) >= 5 else 0.0)
            g = box(lx, ly, lx + w, ly + h)
        if not g.is_empty:
            if abs(rot) > 1e-6:
                g = affinity.rotate(g, rot, origin=(0.0, 0.0))
            acc = _safe_union([acc, g]) if exp == 1 else _safe_diff(acc, g)
    return _safe_valid(acc)


def _build_aperture(
    code: int, shape: str, raw_mods: str | None, unit_scale: float, macros: dict[str, list[str]] | None = None,
) -> GerberAperture:
    vals: list[float] = []
    for tok in (raw_mods or "").split("X"):
        if tok.strip():
            try:
                vals.append(float(tok.strip()))
            except ValueError:
                continue
    sh, hole_mm = shape.upper(), 0.0
    geom: BaseGeometry = Polygon()
    params_mm: tuple[float, ...] = ()
    macro_prims = (macros or {}).get(shape) or (macros or {}).get(sh)
    if macro_prims:
        geom = _eval_aperture_macro(macro_prims, vals, unit_scale)
        if not geom.is_empty:
            bx0, by0, bx1, by1 = geom.bounds
            params_mm, sh = (round(bx1 - bx0, 5), round(by1 - by0, 5)), "MACRO"
        else:
            dia = max((vals[0] * unit_scale) if vals else 0.2, 0.05)
            geom, params_mm, sh = Point(0.0, 0.0).buffer(dia * 0.5, quad_segs=12), (dia,), "MACRO"
    elif sh == "C" and vals:
        dia = max(vals[0] * unit_scale, 0.005)
        hole_mm = vals[1] * unit_scale if len(vals) >= 2 else 0.0
        geom, params_mm = Point(0.0, 0.0).buffer(dia * 0.5, quad_segs=16), (dia,)
    elif sh == "R" and len(vals) >= 2:
        w, h = max(vals[0] * unit_scale, 0.005), max(vals[1] * unit_scale, 0.005)
        hole_mm = vals[2] * unit_scale if len(vals) >= 3 else 0.0
        geom, params_mm = box(-w * 0.5, -h * 0.5, w * 0.5, h * 0.5), (w, h)
    elif sh == "O" and len(vals) >= 2:
        w, h = max(vals[0] * unit_scale, 0.005), max(vals[1] * unit_scale, 0.005)
        hole_mm = vals[2] * unit_scale if len(vals) >= 3 else 0.0
        if abs(w - h) <= 1e-6:
            geom = Point(0.0, 0.0).buffer(w * 0.5, quad_segs=16)
        elif w > h:
            s = (w - h) * 0.5
            geom = LineString([(-s, 0.0), (s, 0.0)]).buffer(h * 0.5, cap_style="round", quad_segs=12)
        else:
            s = (h - w) * 0.5
            geom = LineString([(0.0, -s), (0.0, s)]).buffer(w * 0.5, cap_style="round", quad_segs=12)
        params_mm = (w, h)
    elif sh == "P" and len(vals) >= 2:
        dia = max(vals[0] * unit_scale, 0.005)
        nv, rot = max(3, int(round(vals[1]))), (vals[2] if len(vals) >= 3 else 0.0)
        hole_mm = vals[3] * unit_scale if len(vals) >= 4 else 0.0
        r = dia * 0.5
        geom = Polygon([(r * math.cos(math.radians(rot + 360.0 * k / nv)), r * math.sin(math.radians(rot + 360.0 * k / nv))) for k in range(nv)])
        params_mm = (dia, float(nv), rot)
    else:
        dia = max((vals[0] * unit_scale) if vals else 0.2, 0.05)
        geom, params_mm, sh = Point(0.0, 0.0).buffer(dia * 0.5, quad_segs=12), (dia,), "MACRO"
    if hole_mm > 1e-4 and not geom.is_empty:
        geom = _safe_diff(geom, Point(0.0, 0.0).buffer(hole_mm * 0.5, quad_segs=12))
    return GerberAperture(code=code, shape=sh, params=params_mm, hole_mm=hole_mm, base_geom=geom)


def _sample_gerber_arc(
    x0: float, y0: float, x1: float, y1: float, i_off: float, j_off: float, cw: bool, single_quad: bool,
) -> list[tuple[float, float]]:
    if single_quad:
        ai, aj, best = abs(i_off), abs(j_off), None
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                cx, cy = x0 + sx * ai, y0 + sy * aj
                r0, r1 = math.hypot(x0 - cx, y0 - cy), math.hypot(x1 - cx, y1 - cy)
                if r0 < 1e-6:
                    continue
                a0, a1 = math.atan2(y0 - cy, x0 - cx), math.atan2(y1 - cy, x1 - cx)
                sw = a1 - a0
                if cw and sw > 1e-6:
                    sw -= 2.0 * math.pi
                elif (not cw) and sw < -1e-6:
                    sw += 2.0 * math.pi
                if 0.0 <= abs(sw) <= (0.5 * math.pi + 0.02):
                    err = abs(r0 - r1)
                    if best is None or err < best[0]:
                        best = (err, cx, cy, a0, sw)
        if best is None:
            return [(x0, y0), (x1, y1)]
        _, cx, cy, a0, sweep = best
        radius = math.hypot(x0 - cx, y0 - cy)
    else:
        cx, cy = x0 + i_off, y0 + j_off
        radius = math.hypot(x0 - cx, y0 - cy)
        if radius < 1e-6:
            return [(x0, y0), (x1, y1)]
        a0, a1 = math.atan2(y0 - cy, x0 - cx), math.atan2(y1 - cy, x1 - cx)
        if math.hypot(x1 - x0, y1 - y0) < 1e-5:
            sweep = -2.0 * math.pi if cw else 2.0 * math.pi
        else:
            sweep = a1 - a0
            if cw and sweep > 0.0:
                sweep -= 2.0 * math.pi
            elif (not cw) and sweep < 0.0:
                sweep += 2.0 * math.pi
    steps = max(4, min(48, int(math.ceil(abs(math.degrees(sweep)) / 10.0))))
    return [(x0, y0)] + [(cx + radius * math.cos(a0 + sweep * k / steps), cy + radius * math.sin(a0 + sweep * k / steps)) for k in range(1, steps)] + [(x1, y1)]


def _stroke_aperture_path(pts: list[tuple[float, float]], ap: GerberAperture) -> BaseGeometry:
    if len(pts) < 2 or all(math.hypot(p[0] - pts[0][0], p[1] - pts[0][1]) < 1e-6 for p in pts[1:]):
        return affinity.translate(ap.base_geom, pts[0][0], pts[0][1])
    if ap.shape == "R" and len(ap.params) >= 2:
        hw, hh = ap.params[0] * 0.5, ap.params[1] * 0.5
        segs = [
            MultiPoint([
                (ax - hw, ay - hh), (ax + hw, ay - hh), (ax + hw, ay + hh), (ax - hw, ay + hh),
                (bx - hw, by - hh), (bx + hw, by - hh), (bx + hw, by + hh), (bx - hw, by + hh),
            ]).convex_hull
            for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:])
        ]
        return _chunked_union(segs)
    dia = ap.params[0] if ap.params else 0.15
    return LineString(pts).buffer(max(dia * 0.5, 0.005), cap_style="round", join_style="round", quad_segs=10)


def parse_gerber_layer(text: str, *, canonical_name: str = "unknown", filename: str = "") -> GerberLayerData:
    """Parse an RS-274X Gerber layer text into polarity-resolved Shapely geometry in mm."""
    cleaned = text.replace("\r\n", "\n").replace("\r", "\n")
    zero_omission, coord_mode = "L", "A"
    x_int, x_dec, y_int, y_dec = 4, 6, 4, 6
    unit_scale, unit_orig = 1.0, "mm"
    apertures: dict[int, GerberAperture] = {}
    macros: dict[str, list[str]] = {}
    cur_x = cur_y = 0.0
    cur_ap: int | None = None
    interp_mode, single_quad, in_region, polarity, last_d = 1, False, False, "D", 2
    reg_contours: list[list[tuple[float, float]]] = []
    cur_contour: list[tuple[float, float]] = []
    batches: list[tuple[str, list[BaseGeometry]]] = [("D", [])]
    strokes = flashes = regions = clear_ops = 0

    def _emit(g: BaseGeometry) -> None:
        nonlocal clear_ops
        if g.is_empty:
            return
        if batches[-1][0] != polarity:
            batches.append((polarity, []))
        batches[-1][1].append(g)
        if polarity == "C":
            clear_ops += 1

    def _flush_region() -> None:
        nonlocal regions, cur_contour, reg_contours
        if len(cur_contour) >= 3:
            reg_contours.append(cur_contour)
        polys = [p for ring in reg_contours if len(ring) >= 3 and not (p := _safe_valid(Polygon(ring))).is_empty]
        cur_contour, reg_contours = [], []
        if polys:
            regions += 1
            _emit(_chunked_union(polys))

    for match in _EXT_OR_CMD_RE.finditer(cleaned):
        ext_block, std_cmd = match.group(1), match.group(2)
        if ext_block is not None:
            stripped_ext = ext_block.lstrip()
            if stripped_ext.startswith("AM"):
                am_parts = [p.strip() for p in stripped_ext.split("*") if p.strip()]
                if am_parts:
                    mname = am_parts[0][2:].strip()
                    if mname:
                        macros[mname] = am_parts[1:]
                        macros[mname.upper()] = am_parts[1:]
                continue
            for raw_sub in ext_block.split("*"):
                sub = "".join(raw_sub.split())
                if not sub:
                    continue
                if sub.startswith("FS"):
                    fm = _FS_RE.match(sub)
                    if fm:
                        zero_omission, coord_mode = (fm.group(1) or "L").upper(), (fm.group(2) or "A").upper()
                        x_int, x_dec, y_int, y_dec = int(fm.group(3)), int(fm.group(4)), int(fm.group(5)), int(fm.group(6))
                elif sub.startswith("MOIN"):
                    unit_scale, unit_orig = _INCH_TO_MM, "inch"
                elif sub.startswith("MOMM"):
                    unit_scale, unit_orig = 1.0, "mm"
                elif sub.startswith("LPD"):
                    polarity = "D"
                elif sub.startswith("LPC"):
                    polarity = "C"
                elif sub.startswith("ADD"):
                    am = _ADD_RE.match(sub)
                    if am:
                        code = int(am.group(1))
                        apertures[code] = _build_aperture(code, am.group(2), am.group(3), unit_scale, macros=macros)
            continue

        cmd = "".join((std_cmd or "").split())
        if not cmd or cmd.startswith("G04") or (cmd.startswith("G4") and (len(cmd) == 2 or not cmd[2].isdigit())):
            continue
        if cmd in ("M02", "M2", "M00", "M0"):
            break
        for gm in _GCODE_RE.finditer(cmd):
            gn = int(gm.group(1))
            if gn in (1, 2, 3):
                interp_mode = gn
            elif gn == 36:
                in_region, reg_contours, cur_contour, last_d = True, [], [], 2
            elif gn == 37:
                _flush_region()
                in_region, last_d = False, 2
            elif gn == 70:
                unit_scale, unit_orig = _INCH_TO_MM, "inch"
            elif gn == 71:
                unit_scale, unit_orig = 1.0, "mm"
            elif gn in (74, 75):
                single_quad = gn == 74
            elif gn in (90, 91):
                coord_mode = "A" if gn == 90 else "I"

        d_op: int | None = None
        for dm in _DCODE_RE.finditer(cmd):
            dc = int(dm.group(1))
            if dc >= 10:
                cur_ap = dc
            elif dc in (1, 2, 3):
                d_op = dc

        coords = {m.group(1): m.group(2) for m in _COORD_RE.finditer(cmd)}
        if not coords and d_op is None:
            continue
        if d_op is None and coords:
            d_op = last_d if last_d in (1, 2, 3) else 2
        if d_op in (1, 2, 3):
            last_d = d_op

        nx, ny = cur_x, cur_y
        if "X" in coords:
            xv = _parse_fixed_coord(coords["X"], x_int, x_dec, zero_omission) * unit_scale
            nx = (cur_x + xv) if coord_mode == "I" else xv
        if "Y" in coords:
            yv = _parse_fixed_coord(coords["Y"], y_int, y_dec, zero_omission) * unit_scale
            ny = (cur_y + yv) if coord_mode == "I" else yv
        iv = _parse_fixed_coord(coords["I"], x_int, x_dec, zero_omission) * unit_scale if "I" in coords else 0.0
        jv = _parse_fixed_coord(coords["J"], y_int, y_dec, zero_omission) * unit_scale if "J" in coords else 0.0

        if d_op == 2:
            if in_region:
                if len(cur_contour) >= 3:
                    reg_contours.append(cur_contour)
                cur_contour = [(nx, ny)]
        elif d_op == 1:
            pts = [(cur_x, cur_y), (nx, ny)] if interp_mode == 1 else _sample_gerber_arc(cur_x, cur_y, nx, ny, iv, jv, interp_mode == 2, single_quad)
            if in_region:
                if not cur_contour:
                    cur_contour.append((cur_x, cur_y))
                cur_contour.extend(pts[1:])
            elif (ap := apertures.get(cur_ap or -1)) is not None:
                _emit(_stroke_aperture_path(pts, ap))
                strokes += 1
        elif d_op == 3 and not in_region and (ap := apertures.get(cur_ap or -1)) is not None:
            _emit(affinity.translate(ap.base_geom, nx, ny))
            flashes += 1
        cur_x, cur_y = nx, ny

    if in_region:
        _flush_region()

    acc: BaseGeometry = Polygon()
    for pol, glist in batches:
        u = _chunked_union(glist)
        if u.is_empty:
            continue
        if pol == "D":
            acc = u if acc.is_empty else _safe_union([acc, u])
        elif not acc.is_empty:
            acc = _safe_diff(acc, u)

    bounds = tuple(float(v) for v in acc.bounds) if not acc.is_empty else None
    return GerberLayerData(canonical_name, filename, acc, strokes, flashes, regions, clear_ops, unit_orig, bounds)


def parse_excellon_drill(text: str, *, plated: bool = True, filename: str = "") -> list[DrillHit]:
    """Parse an Excellon NC drill file (METRIC/INCH, TZ/LZ, decimal/fixed, G85 slots) into mm DrillHits."""
    unit_scale, zero_mode, int_d, dec_d, fmt_exp = 1.0, "TZ", 3, 3, False
    is_plated, coord_mode = plated, "A"
    tools: dict[int, float] = {}
    cur_tool: int | None = None
    cur_x = cur_y = 0.0
    hits: list[DrillHit] = []

    def _xy(seg: str, rx: float, ry: float) -> tuple[float, float, bool]:
        vals = {m.group(1).upper(): m.group(2) for m in _EXC_XY_RE.finditer(seg)}
        if not vals:
            return rx, ry, False
        ox, oy, zeq = rx, ry, ("L" if zero_mode == "TZ" else "T")
        if "X" in vals:
            xv = _parse_fixed_coord(vals["X"], int_d, dec_d, zeq) * unit_scale
            ox = (rx + xv) if coord_mode == "I" else xv
        if "Y" in vals:
            yv = _parse_fixed_coord(vals["Y"], int_d, dec_d, zeq) * unit_scale
            oy = (ry + yv) if coord_mode == "I" else yv
        return ox, oy, True

    for raw in text.replace("\r\n", "\n").replace("\r", "\n").splitlines():
        if ";" in raw:
            code_part, cmt = raw.split(";", 1)
            if (fm := _FILE_FMT_RE.search(cmt)):
                int_d, dec_d, fmt_exp = int(fm.group(1)), int(fm.group(2)), True
            cu = cmt.upper()
            if any(k in cu for k in ("NON_PLATED", "NONPLATED", "TYPE=NPTH")):
                is_plated = False
            elif any(k in cu for k in ("TYPE=PLATED", "TYPE=PTH")):
                is_plated = True
        else:
            code_part = raw
        up = code_part.strip().upper()
        if not up or up in ("M48", "%", "M95", "G05", "FMAT,2", "FMAT,1"):
            continue
        if up in ("M30", "M00"):
            break
        if up in ("G90", "G91"):
            coord_mode = "A" if up == "G90" else "I"
            continue
        if up.startswith(("METRIC", "INCH")) or up in ("M71", "M72"):
            is_in = up.startswith("INCH") or up == "M72"
            unit_scale = _INCH_TO_MM if is_in else 1.0
            if not fmt_exp:
                int_d, dec_d = (2, 4) if is_in else (3, 3)
            if "LZ" in up:
                zero_mode = "LZ"
            elif "TZ" in up:
                zero_mode = "TZ"
            if (zm := _ZERO_FMT_RE.search(up)):
                int_d, dec_d, fmt_exp = len(zm.group(1)), len(zm.group(2)), True
            continue
        if (td := _EXC_TDEF_RE.match(up)):
            tools[int(td.group(1))] = float(td.group(2)) * unit_scale
            continue
        if (ts := _EXC_TSEL_RE.match(up)):
            tn = int(ts.group(1))
            cur_tool = None if tn == 0 else tn
            continue
        if cur_tool is None or cur_tool not in tools:
            continue
        dia, tcode = tools[cur_tool], f"T{cur_tool:02d}"
        if "G85" in up:
            p1, p2 = up.split("G85", 1)
            x1, y1, ok1 = _xy(p1, cur_x, cur_y)
            x2, y2, ok2 = _xy(p2, x1, y1)
            if ok1 or ok2:
                cur_x, cur_y = x2, y2
                hits.append(DrillHit(x1, y1, dia, is_plated, x2, y2, tcode, filename))
        else:
            nx, ny, ok = _xy(up, cur_x, cur_y)
            if ok:
                cur_x, cur_y = nx, ny
                hits.append(DrillHit(nx, ny, dia, is_plated, None, None, tcode, filename))
    return hits


def _classify_cam_file(name: str, sample_text: str = "") -> tuple[str, bool]:
    p = Path(name)
    low, ext = p.name.lower(), p.suffix.lower()
    is_npth = any(k in low for k in ("npth", "non_plated", "nonplated", "non-plated"))
    if ext in (".drl", ".xln", ".exc"):
        return ("drill", not is_npth)
    if ext == ".txt":
        head = sample_text[:600].upper()
        if any(k in low for k in ("drill", "pth", "npth")) or "M48" in head or bool(re.search(r"T0*1.*C\d", head)):
            return ("drill", not is_npth)
        return ("", True)
    ext_map = {
        ".gtl": "top_copper", ".cmp": "top_copper", ".gbl": "bottom_copper", ".sol": "bottom_copper",
        ".gts": "top_solder_mask", ".stc": "top_solder_mask", ".gbs": "bottom_solder_mask", ".sts": "bottom_solder_mask",
        ".gto": "top_silkscreen", ".plc": "top_silkscreen", ".gbo": "bottom_silkscreen", ".pls": "bottom_silkscreen",
        ".gko": "board_outline", ".gm1": "board_outline", ".oln": "board_outline",
    }
    if ext in ext_map:
        return (ext_map[ext], True)
    if (m_in := re.match(r"^\.g[lp]?(\d+)$", ext)):
        return (f"inner{int(m_in.group(1))}_copper", True)
    if ext in (".gbr", ".ger", ".art", ".pho"):
        for kws, role in (
            (("outline", "edge_cuts", "edge.cuts", "profile", "boardoutline"), "board_outline"),
            (("topsoldermask", "f_mask", "f.mask", "top_mask"), "top_solder_mask"),
            (("bottomsoldermask", "b_mask", "b.mask", "bottom_mask"), "bottom_solder_mask"),
            (("topsilkscreen", "f_silks", "f.silks", "topoverlay", "top_silk"), "top_silkscreen"),
            (("bottomsilkscreen", "b_silks", "b.silks", "bottomoverlay", "bottom_silk"), "bottom_silkscreen"),
            (("toplayer", "f_cu", "f.cu", "top_copper"), "top_copper"),
            (("bottomlayer", "b_cu", "b.cu", "bottom_copper"), "bottom_copper"),
        ):
            if any(k in low for k in kws):
                return (role, True)
        if (mi := re.search(r"(?:inner(?:layer)?|in)(\d+)", low)):
            return (f"inner{int(mi.group(1))}_copper", True)
    return ("", True)


def _compute_pack_bounds(
    layers: dict[str, GerberLayerData], drills: list[DrillHit], outline: BaseGeometry | None,
) -> tuple[float, float, float, float]:
    if outline is not None and not outline.is_empty:
        return tuple(float(v) for v in outline.bounds)  # type: ignore[return-value]
    boxes = [lyr.bounds_mm for lyr in layers.values() if lyr.bounds_mm is not None]
    for d in drills:
        r = max(d.diameter_mm * 0.5, 0.1)
        xs = [d.x_mm - r, d.x_mm + r] + ([d.end_x_mm - r, d.end_x_mm + r] if d.end_x_mm is not None else [])
        ys = [d.y_mm - r, d.y_mm + r] + ([d.end_y_mm - r, d.end_y_mm + r] if d.end_y_mm is not None else [])
        boxes.append((min(xs), min(ys), max(xs), max(ys)))
    if not boxes:
        return (0.0, 0.0, 10.0, 10.0)
    return (min(b[0] for b in boxes), min(b[1] for b in boxes), max(b[2] for b in boxes), max(b[3] for b in boxes))


def _load_gerber_entries(source_label: str, entries: list[tuple[str, str]]) -> CamGerberPack:
    layers: dict[str, GerberLayerData] = {}
    drills: list[DrillHit] = []
    parsed: list[str] = []
    for fname, content in sorted(entries, key=lambda kv: kv[0].lower()):
        role, plated = _classify_cam_file(fname, content)
        if not role:
            continue
        parsed.append(fname)
        if role == "drill":
            drills.extend(parse_excellon_drill(content, plated=plated, filename=fname))
            continue
        ld = parse_gerber_layer(content, canonical_name=role, filename=fname)
        if role in layers and not layers[role].geometry.is_empty:
            prev = layers[role]
            merged = _safe_union([prev.geometry, ld.geometry])
            layers[role] = GerberLayerData(
                role, f"{prev.filename}+{fname}", merged,
                prev.stroke_count + ld.stroke_count, prev.flash_count + ld.flash_count,
                prev.region_count + ld.region_count, prev.clear_ops + ld.clear_ops,
                ld.unit_original, tuple(float(v) for v in merged.bounds) if not merged.is_empty else None,
            )
        else:
            layers[role] = ld

    # Deduplicate overlapping drill hits (e.g. EasyEDA exports both Drill_PTH_Through.DRL & Drill_PTH_Through_Via.DRL)
    dedup_drills: dict[tuple[Any, ...], DrillHit] = {}
    for d in drills:
        if d.end_x_mm is not None and d.end_y_mm is not None:
            p0 = (round(d.x_mm, 3), round(d.y_mm, 3))
            p1 = (round(d.end_x_mm, 3), round(d.end_y_mm, 3))
            key: tuple[Any, ...] = ("SLOT", min(p0, p1), max(p0, p1), bool(d.plated))
        else:
            key = ("ROUND", round(d.x_mm, 3), round(d.y_mm, 3), bool(d.plated))
        prev_d = dedup_drills.get(key)
        if prev_d is None or d.diameter_mm > prev_d.diameter_mm:
            dedup_drills[key] = d
    drills = list(dedup_drills.values())

    outline_geom: BaseGeometry | None = None
    if "board_outline" in layers and not layers["board_outline"].geometry.is_empty:
        raw_out = layers["board_outline"].geometry
        filled = [Polygon(p.exterior.coords) for p in _extract_polygons(raw_out) if len(p.exterior.coords) >= 4]
        outline_geom = _chunked_union(filled) if filled else raw_out
    warnings = [] if layers else ["No Gerber copper/mask/silk/outline layers were parsed from source."]
    return CamGerberPack(source_label, "gerber_excellon", layers, drills, _compute_pack_bounds(layers, drills, outline_geom), outline_geom, parsed, warnings)


def project_epcb2_to_cam_layers(source_path: str | Path) -> CamGerberPack:
    """Fallback CAM projection directly from `.epcb2`/`.eprj3`/`.epro2` (tagged `epcb2_cam_projection`)."""
    from rf_pilot.eprj3.geometry import (
        arc_to_geometry, build_layer_copper_geometry, fill_to_geometry,
        line_to_geometry, pad_to_geometry, poly_stroke_to_geometry, via_to_geometry,
    )
    from rf_pilot.eprj3.parser import MIL_TO_MM, find_epcb2_files, parse_epcb2
    from .cad_dfm_rules import _string_text_polygon
    from .fixer import _board_bounds_polygon
    from .preflight import designator_text_polygon

    p = Path(source_path)
    pcb_file = find_epcb2_files(p.parent if (p.is_file() and p.suffix.lower() == ".eprj3") else p)[0]
    doc = parse_epcb2(pcb_file)

    def _mm(g: BaseGeometry | None) -> BaseGeometry:
        return Polygon() if (g is None or g.is_empty) else _safe_valid(affinity.scale(g, xfact=MIL_TO_MM, yfact=MIL_TO_MM, origin=(0.0, 0.0)))

    lid_map: dict[int, str] = {1: "top_copper", 2: "bottom_copper"}
    for idx, lid in enumerate([l for l in (doc.copper_layer_ids() or [1, 2]) if l not in (1, 2)], start=1):
        lid_map[lid] = f"inner{idx}_copper"

    layers: dict[str, GerberLayerData] = {}
    for lid, cname in lid_map.items():
        geoms: list[BaseGeometry] = (
            [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id == lid]
            + [arc_to_geometry(a) for a in doc.arcs.values() if a.layer_id == lid]
            + [pad_to_geometry(pd) for pd in doc.pads.values() if pd.layer_id in (lid, 12)]
            + [via_to_geometry(v) for v in doc.vias.values()]
            + [fill_to_geometry(fl) for fl in doc.fills.values() if fl.layer_id == lid]
        )
        p_nets = sorted({pr.net_name for pr in doc.pours.values() if pr.layer_id == lid and pr.net_name})
        p_geoms = [pg for pn in p_nets if not (pg := build_layer_copper_geometry(doc, lid, pn)).is_empty]
        g_mm = _mm(_chunked_union(geoms + p_geoms))
        layers[cname] = GerberLayerData(
            cname, f"{pcb_file.name}:L{lid}", g_mm, stroke_count=len(geoms), region_count=len(p_geoms),
            bounds_mm=tuple(float(v) for v in g_mm.bounds) if not g_mm.is_empty else None,
        )

    for cname, clid, mlid in (("top_solder_mask", 1, 5), ("bottom_solder_mask", 2, 6)):
        mgeoms = (
            [pad_to_geometry(pd).buffer(2.0, quad_segs=8) for pd in doc.pads.values() if pd.layer_id in (clid, 12)]
            + [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id == mlid]
            + [fill_to_geometry(fl) for fl in doc.fills.values() if fl.layer_id == mlid]
        )
        mg = _mm(_chunked_union(mgeoms))
        layers[cname] = GerberLayerData(cname, f"{pcb_file.name}:L{mlid}", mg, flash_count=len(mgeoms), bounds_mm=tuple(float(v) for v in mg.bounds) if not mg.is_empty else None)

    for cname, slid in (("top_silkscreen", 3), ("bottom_silkscreen", 4)):
        sgeoms = [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id == slid] + [arc_to_geometry(a) for a in doc.arcs.values() if a.layer_id == slid]
        for rec in doc.compacted_records.values():
            if not isinstance(rec.data, dict):
                continue
            if rec.rec_type == "POLY" and int(rec.data.get("layerId") or 0) == slid:
                pg = poly_stroke_to_geometry(rec.data.get("path") or [], width_mil=float(rec.data.get("width") or 6.0))
                if pg is not None and not pg.is_empty:
                    sgeoms.append(pg)
            elif rec.rec_type == "ATTR" and rec.data.get("valueVisible") is not False:
                comp = doc.components.get(str(rec.data.get("parentId") or ""))
                if int(rec.data.get("layerId") or (4 if (comp and comp.layer_id == 2) else 3)) == slid:
                    tp = designator_text_polygon(rec.data, tight=True)
                    if tp is not None and not tp.is_empty:
                        sgeoms.append(tp)
            elif rec.rec_type == "STRING" and int(rec.data.get("layerId") or 0) == slid:
                sp = _string_text_polygon(rec.data)
                if sp is not None and not sp.is_empty:
                    sgeoms.append(sp)
        sg = _mm(_chunked_union(sgeoms))
        layers[cname] = GerberLayerData(cname, f"{pcb_file.name}:L{slid}", sg, stroke_count=len(sgeoms), bounds_mm=tuple(float(v) for v in sg.bounds) if not sg.is_empty else None)

    drills = [
        DrillHit(v.center_x * MIL_TO_MM, v.center_y * MIL_TO_MM, v.hole_diameter * MIL_TO_MM, True, None, None, "VIA", pcb_file.name)
        for v in doc.vias.values() if v.hole_diameter > 0.1
    ]
    for pd in doc.pads.values():
        h = pd.hole
        if not isinstance(h, dict):
            continue
        hw, hh = float(h.get("width") or 0.0), float(h.get("height") or 0.0)
        if hw <= 0.1 and hh <= 0.1:
            continue
        hw, hh = (hw if hw > 0.1 else hh), (hh if hh > 0.1 else hw)
        dp = pd.default_pad if isinstance(pd.default_pad, dict) else {}
        pw, ph = float(dp.get("width") or 0.0), float(dp.get("height") or 0.0)
        plated = not (pd.layer_id == 47 or pd.raw.get("plated") is False or (max(pw, ph) <= max(hw, hh) + 0.5 and not pd.net_name))
        cx, cy = pd.center_x * MIL_TO_MM, pd.center_y * MIL_TO_MM
        if abs(hw - hh) > 0.5:
            span = 0.5 * abs(hw - hh) * MIL_TO_MM
            ang = math.radians(pd.pad_angle + (0.0 if hw >= hh else 90.0))
            dx, dy = span * math.cos(ang), span * math.sin(ang)
            drills.append(DrillHit(cx - dx, cy - dy, min(hw, hh) * MIL_TO_MM, plated, cx + dx, cy + dy, "SLOT", pcb_file.name))
        else:
            drills.append(DrillHit(cx, cy, hw * MIL_TO_MM, plated, None, None, "PTH" if plated else "NPTH", pcb_file.name))

    bpoly_mm = _mm(_board_bounds_polygon(doc))
    outline = bpoly_mm if not bpoly_mm.is_empty else None
    if outline is not None:
        layers["board_outline"] = GerberLayerData("board_outline", f"{pcb_file.name}:L11", outline, region_count=1, bounds_mm=tuple(float(v) for v in outline.bounds))
    return CamGerberPack(
        str(p), "epcb2_cam_projection", layers, drills, _compute_pack_bounds(layers, drills, outline), outline, [pcb_file.name],
        ["Projected from EasyEDA PCB document (epcb2_cam_projection); export real Gerber/Excellon for final fab sign-off."],
    )


def load_cam_gerber_pack(source_path: str | Path) -> CamGerberPack:
    """Load CAM layers from a Gerber/Excellon directory or `.zip`, falling back to `.epcb2`/`.epro2`/`.eprj3` projection."""
    p = Path(source_path)
    if not p.exists():
        raise FileNotFoundError(f"CAM source path does not exist: {p}")
    if p.is_file():
        suf = p.suffix.lower()
        if suf in (".epcb2", ".epru", ".epro2", ".eprj3"):
            return project_epcb2_to_cam_layers(p)
        if suf == ".zip" and zipfile.is_zipfile(p):
            entries: list[tuple[str, str]] = []
            has_pcb = False
            with zipfile.ZipFile(p, "r") as zf:
                for info in zf.infolist():
                    if info.is_dir() or "__MACOSX" in info.filename:
                        continue
                    low = info.filename.lower()
                    if low.endswith((".epcb2", ".epru")):
                        has_pcb = True
                    elif Path(info.filename).suffix.lower() in _CAM_EXTS:
                        entries.append((Path(info.filename).name, zf.read(info).decode("utf-8", errors="replace")))
            if entries:
                pack = _load_gerber_entries(str(p), entries)
                if pack.layers or pack.drills:
                    return pack
            return project_epcb2_to_cam_layers(p) if has_pcb else _load_gerber_entries(str(p), entries)
        return _load_gerber_entries(str(p), [(p.name, p.read_text(encoding="utf-8", errors="replace"))])

    raw_entries: list[tuple[str, str]] = []
    for cand in sorted(p.rglob("*")):
        if not cand.is_file() or "__MACOSX" in cand.parts or len(cand.relative_to(p).parts) > 3:
            continue
        if _classify_cam_file(cand.name)[0] or cand.suffix.lower() == ".txt":
            txt = cand.read_text(encoding="utf-8", errors="replace")
            if _classify_cam_file(cand.name, txt)[0]:
                raw_entries.append((cand.name, txt))
    if raw_entries:
        return _load_gerber_entries(str(p), raw_entries)
    for zp in sorted(z for z in p.glob("*.zip") if zipfile.is_zipfile(z)):
        pack = load_cam_gerber_pack(zp)
        if pack.source_mode == "gerber_excellon" and (pack.layers or pack.drills):
            return pack
    return project_epcb2_to_cam_layers(p)
