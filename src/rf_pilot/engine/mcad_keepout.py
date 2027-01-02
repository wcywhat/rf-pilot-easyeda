"""Deterministic 3D Mechanical Enclosure, Z-Height Ceiling, Panel Cutout & ICT/FCT Fixture Keepout Engine.

Supports structured JSON/dict (`McadConstraintSpec`, `McadZone` in `mm`/`mil`), a zero-dependency pure-Python
ASCII `.dxf` importer (`LWPOLYLINE`, `POLYLINE`+`VERTEX`, `CIRCLE`, `LINE`/`ARC` loops, `$INSUNITS`, layer-name
conventions + `layer_rules`), full PCB keepout auditing (`audit_mcad_keepout_constraints` -> `ThermalMcadIssue`
compatible findings), and placement/routing guards (`build_mcad_blocked_geometry`,
`check_candidate_placement_against_mcad`).
"""

from __future__ import annotations

import json, math, re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Literal

from shapely import make_valid
from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import polygonize_full, unary_union

from rf_pilot.eprj3.geometry import arc_to_geometry, line_to_geometry, pad_to_geometry, via_to_geometry
from rf_pilot.eprj3.parser import MIL_TO_MM, MM_TO_MIL, PcbDocument, ViaPrimitive
from .pmic_audit import _build_comp_maps, estimate_component_body_polygon
from .rf_chain import _extract_device_name
from .rlc_audit import is_component_dnp
from .thermal_mcad import MIL2_TO_MM2, ThermalMcadIssue, estimate_component_z_height_detail

__all__ = [
    "VALID_ZONE_KINDS", "VALID_SIDES", "VALID_UNITS", "McadZone", "McadConstraintSpec",
    "load_mcad_constraints", "audit_mcad_keepout_constraints",
    "build_mcad_blocked_geometry", "check_candidate_placement_against_mcad",
]

VALID_ZONE_KINDS = frozenset({
    "height_limit", "no_component", "no_via", "no_copper",
    "fixture_probe_keepout", "enclosure_wall", "heatsink_envelope",
})
VALID_SIDES = frozenset({"top", "bottom", "both"})
VALID_UNITS = frozenset({"mm", "mil"})
_COMP_ZONE_KINDS = frozenset({"enclosure_wall", "no_component", "height_limit", "heatsink_envelope", "fixture_probe_keepout"})
_VIA_ZONE_KINDS = frozenset({"no_via", "no_copper", "enclosure_wall", "fixture_probe_keepout"})
_SIDE_ALIASES = {"top": "top", "front": "top", "l1": "top", "bot": "bottom", "bottom": "bottom", "btm": "bottom", "back": "bottom", "l2": "bottom", "both": "both", "all": "both"}
_OVERLAP_EPS_MIL2, _VIA_OVERLAP_EPS_MIL2 = 0.5, 0.25

# DXF $INSUNITS -> (canonical_zone_units, scale_from_dxf_value_to_zone_units)
_DXF_INSUNITS_MAP: dict[int, tuple[str, float]] = {
    1: ("mil", 1000.0), 2: ("mil", 12000.0), 4: ("mm", 1.0),
    5: ("mm", 10.0), 6: ("mm", 1000.0), 8: ("mil", 0.001), 9: ("mil", 1.0),
}
_DXF_SIDE_RE = re.compile(r"(?:^|[^A-Z0-9])(TOP|FRONT|BOT|BOTTOM|BTM|BACK|BOTH|ALL)(?:[^A-Z0-9]|$)")
_DXF_HEIGHT_RE = re.compile(
    r"(?:^|[^A-Z0-9])(?:(?:HEIGHT|ZMAX|Z_MAX|MAX_Z|Z_LIMIT|ZLIMIT|CEILING|HEATSINK|HEAT_SINK|HS)"
    r"[-_]?(\d+(?:\.\d+)?)\s*(MM|MIL)?|H[-_]?(\d+(?:\.\d+)?)\s*(MM|MIL))(?:$|[^A-Z0-9.])",
    re.IGNORECASE,
)


# ---------------------------------------------------------------------------
# 1. Dataclasses & Geometry Normalization
# ---------------------------------------------------------------------------

def _normalize_side(raw: str, *, default: str = "top") -> str:
    if (key := (raw or default).strip().lower()) not in _SIDE_ALIASES:
        raise ValueError(f"Invalid MCAD zone side {raw!r}; expected one of {sorted(VALID_SIDES)}.")
    return _SIDE_ALIASES[key]


def _normalize_units(raw: str | None, *, default: str = "mm") -> str:
    if (key := (raw or default).strip().lower()) not in VALID_UNITS:
        raise ValueError(f"Invalid MCAD units {raw!r}; expected one of {sorted(VALID_UNITS)}.")
    return key


def _default_side_for_kind(kind: str) -> str:
    return "both" if kind in ("enclosure_wall", "no_via", "no_copper") else ("bottom" if kind == "fixture_probe_keepout" else "top")


def _clean_polygon(geom: BaseGeometry) -> BaseGeometry:
    if geom.is_empty or geom.is_valid:
        return geom if not geom.is_empty else Polygon()
    try:
        repaired = make_valid(geom)
    except (GEOSException, ValueError):
        repaired = geom.buffer(0)
    if hasattr(repaired, "geoms"):
        polys = [g for g in repaired.geoms if isinstance(g, Polygon) and not g.is_empty]
        return unary_union(polys) if polys else Polygon()
    return repaired if isinstance(repaired, Polygon) else Polygon()


@dataclass
class McadZone:
    """Single 2D/2.5D mechanical keepout, Z-height ceiling, enclosure wall, or fixture constraint zone."""

    name: str
    kind: str
    side: str = "top"
    units: str = "mm"
    rect: list[float] | tuple[float, float, float, float] | None = None
    polygon: list[list[float]] | list[tuple[float, float]] | None = None
    circle: list[float] | tuple[float, float, float] | None = None
    max_z_mm: float | None = None
    clearance_mm: float = 0.0
    source_layer: str = ""
    notes: str = ""

    def __post_init__(self) -> None:
        self.name = str(self.name or "zone").strip() or "zone"
        self.kind = str(self.kind or "").strip().lower()
        if self.kind not in VALID_ZONE_KINDS:
            raise ValueError(f"Invalid MCAD zone kind {self.kind!r}; expected one of {sorted(VALID_ZONE_KINDS)}.")
        self.side, self.units, self.clearance_mm = _normalize_side(self.side), _normalize_units(self.units), float(self.clearance_mm)
        if not math.isfinite(self.clearance_mm) or self.clearance_mm < 0.0:
            raise ValueError(f"Zone '{self.name}' clearance_mm must be finite and >= 0, got {self.clearance_mm}.")
        if self.max_z_mm is None:
            if self.kind in ("no_component", "enclosure_wall"):
                self.max_z_mm = 0.0
            elif self.kind in ("height_limit", "heatsink_envelope"):
                raise ValueError(f"Zone '{self.name}' of kind '{self.kind}' requires max_z_mm.")
        else:
            self.max_z_mm = float(self.max_z_mm)
            if not math.isfinite(self.max_z_mm) or self.max_z_mm < 0.0:
                raise ValueError(f"Zone '{self.name}' max_z_mm must be finite and >= 0, got {self.max_z_mm}.")
        if sum(g is not None for g in (self.rect, self.polygon, self.circle)) != 1:
            raise ValueError(f"Zone '{self.name}' must define exactly one of rect, polygon, or circle.")
        if self.rect is not None:
            v = [float(c) for c in self.rect]
            if len(v) != 4 or not all(math.isfinite(c) for c in v) or abs(v[2] - v[0]) <= 1e-9 or abs(v[3] - v[1]) <= 1e-9:
                raise ValueError(f"Zone '{self.name}' rect must have 4 finite non-degenerate values [x0, y0, x1, y1].")
            self.rect = [min(v[0], v[2]), min(v[1], v[3]), max(v[0], v[2]), max(v[1], v[3])]
        elif self.circle is not None:
            v = [float(c) for c in self.circle]
            if len(v) != 3 or not all(math.isfinite(c) for c in v) or v[2] <= 1e-9:
                raise ValueError(f"Zone '{self.name}' circle must have 3 finite values [cx, cy, radius > 0].")
            self.circle = v
        else:
            assert self.polygon is not None
            pts = [[float(p[0]), float(p[1])] for p in self.polygon]
            if len(pts) < 3 or not all(math.isfinite(c) for p in pts for c in p):
                raise ValueError(f"Zone '{self.name}' polygon must have >= 3 finite [x, y] vertices.")
            self.polygon = pts
            if (g := self.to_geometry_mil(include_clearance=False)).is_empty or g.area <= 1e-9:
                raise ValueError(f"Zone '{self.name}' polygon degenerated to empty geometry.")

    def to_geometry_mil(self, *, include_clearance: bool = True) -> BaseGeometry:
        """Return Shapely 2D geometry in mil, optionally expanded by `clearance_mm`."""
        s = MM_TO_MIL if self.units == "mm" else 1.0
        if self.rect is not None:
            geom: BaseGeometry = box(self.rect[0] * s, self.rect[1] * s, self.rect[2] * s, self.rect[3] * s)
        elif self.circle is not None:
            geom = Point(self.circle[0] * s, self.circle[1] * s).buffer(self.circle[2] * s, quad_segs=24)
        else:
            assert self.polygon is not None
            geom = _clean_polygon(Polygon([(p[0] * s, p[1] * s) for p in self.polygon]))
        return geom.buffer(self.clearance_mm * MM_TO_MIL, quad_segs=16) if (include_clearance and self.clearance_mm > 1e-9 and not geom.is_empty) else geom

    def bounds_mil(self, *, include_clearance: bool = True) -> tuple[float, float, float, float]:
        geom = self.to_geometry_mil(include_clearance=include_clearance)
        return (0.0, 0.0, 0.0, 0.0) if geom.is_empty else tuple(round(float(v), 3) for v in geom.bounds)  # type: ignore[return-value]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class McadConstraintSpec:
    """Complete mechanical enclosure, Z-height ceiling, and keepout specification."""

    enclosure_max_top_z_mm: float | None = None
    enclosure_max_bottom_z_mm: float | None = None
    zones: list[McadZone] = field(default_factory=list)
    name: str = ""
    source: str = ""
    warnings: list[str] = field(default_factory=list)

    def __post_init__(self) -> None:
        for attr in ("enclosure_max_top_z_mm", "enclosure_max_bottom_z_mm"):
            if (raw := getattr(self, attr)) is not None:
                val = float(raw)
                if not math.isfinite(val) or val < 0.0:
                    raise ValueError(f"{attr} must be finite and >= 0, got {val}.")
                setattr(self, attr, val)

    def to_dict(self) -> dict[str, Any]:
        return {"name": self.name, "source": self.source, "enclosure_max_top_z_mm": self.enclosure_max_top_z_mm,
                "enclosure_max_bottom_z_mm": self.enclosure_max_bottom_z_mm,
                "zones": [z.to_dict() for z in self.zones], "warnings": list(self.warnings)}


# ---------------------------------------------------------------------------
# 2. Pure-Python Lightweight 2D ASCII DXF Importer (Zero External Deps)
# ---------------------------------------------------------------------------

def _sample_dxf_bulge(p1: tuple[float, float], p2: tuple[float, float], bulge: float) -> list[tuple[float, float]]:
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    chord = math.hypot(dx, dy)
    if abs(bulge) < 1e-6 or chord < 1e-9:
        return [p2]
    theta, dist = 4.0 * math.atan(bulge), 0.25 * chord * (1.0 / bulge - bulge)
    steps = max(2, min(48, int(math.ceil(abs(theta) / (math.pi / 12.0)))))
    cx, cy = 0.5 * (p1[0] + p2[0]) + dist * (-dy / chord), 0.5 * (p1[1] + p2[1]) + dist * (dx / chord)
    radius, a0 = math.hypot(p1[0] - cx, p1[1] - cy), math.atan2(p1[1] - cy, p1[0] - cx)
    return [(cx + radius * math.cos(a0 + theta * (i / steps)), cy + radius * math.sin(a0 + theta * (i / steps))) for i in range(1, steps)] + [p2]


def _expand_dxf_vertices(verts: list[tuple[float, float, float]], *, closed: bool) -> list[tuple[float, float]]:
    if len(verts) < 2:
        return []
    out, n = [(verts[0][0], verts[0][1])], len(verts)
    for i in range(n if closed else n - 1):
        x1, y1, bulge = verts[i]
        x2, y2, _ = verts[(i + 1) % n]
        if math.hypot(x2 - x1, y2 - y1) > 1e-9:
            out.extend(_sample_dxf_bulge((x1, y1), (x2, y2), bulge))
    if len(out) >= 2 and math.hypot(out[-1][0] - out[0][0], out[-1][1] - out[0][1]) <= 1e-9:
        out.pop()
    return out


def _sample_dxf_arc_segment(cx: float, cy: float, r: float, start_deg: float, end_deg: float) -> list[tuple[float, float]]:
    sweep = (end_deg - start_deg) % 360.0 or 360.0
    steps = max(3, min(48, int(math.ceil(sweep / 15.0))))
    return [(cx + r * math.cos(math.radians(start_deg + sweep * (i / steps))),
             cy + r * math.sin(math.radians(start_deg + sweep * (i / steps)))) for i in range(steps + 1)]


def _polygonize_dxf_segments(segments: list[list[tuple[float, float]]], snap_tol: float) -> tuple[list[list[list[float]]], int]:
    anchors: list[tuple[float, float]] = []

    def _snap(pt: tuple[float, float]) -> tuple[float, float]:
        for ax, ay in anchors:
            if abs(pt[0] - ax) <= snap_tol and abs(pt[1] - ay) <= snap_tol and math.hypot(pt[0] - ax, pt[1] - ay) <= snap_tol:
                return (ax, ay)
        anchors.append(pt)
        return pt

    lines = [LineString(s) for seg in segments if len(seg) >= 2
             for s in [[_snap(seg[0])] + list(seg[1:-1]) + [_snap(seg[-1])]] if not (len(s) == 2 and s[0] == s[1])]
    if not lines:
        return [], 0
    polys, cuts, dangles, invalids = polygonize_full(unary_union(lines))
    rings = [coords for poly in polys.geoms if not poly.is_empty and poly.area > 1e-9
             if len(coords := [[round(float(x), 6), round(float(y), 6)] for x, y in list(poly.exterior.coords)[:-1]]) >= 3]
    return rings, len(dangles.geoms) + len(cuts.geoms) + len(invalids.geoms)


def _classify_dxf_layer(
    layer_name: str, layer_rules: dict[str, dict[str, Any] | tuple[Any, ...]] | None = None
) -> tuple[str, str, float | None, float] | None:
    """Resolve DXF layer name -> `(kind, side, max_z_mm, clearance_mm)` or `None` if unmapped."""
    if layer_rules:
        up_t = layer_name.strip().upper()
        rule = layer_rules.get(layer_name)
        if rule is None:
            rule = next((v for k, v in layer_rules.items() if k.strip().upper() == up_t), None)
        if rule is not None:
            if isinstance(rule, dict):
                kind = str(rule.get("kind") or "").strip().lower()
                return (kind, _normalize_side(str(rule.get("side") or _default_side_for_kind(kind))),
                        float(rule["max_z_mm"]) if rule.get("max_z_mm") is not None else None,
                        float(rule.get("clearance_mm", 0.0) or 0.0))
            if isinstance(rule, (tuple, list)) and len(rule) >= 2:
                return (str(rule[0]).strip().lower(), _normalize_side(str(rule[1])),
                        float(rule[2]) if len(rule) >= 3 and rule[2] is not None else None,
                        float(rule[3]) if len(rule) >= 4 and rule[3] is not None else 0.0)
            raise ValueError(f"Unsupported layer_rules entry for DXF layer {layer_name!r}: {rule!r}")

    if not (u := layer_name.strip().upper()):
        return None
    sm = _DXF_SIDE_RE.search(u)
    explicit_side = _SIDE_ALIASES[sm.group(1).lower()] if sm else None
    hm = _DXF_HEIGHT_RE.search(u)
    parsed_z = (round(float(hm.group(1) or hm.group(3)) * MIL_TO_MM, 4) if ((hm.group(2) or hm.group(4) or "").upper() == "MIL") else float(hm.group(1) or hm.group(3))) if hm else None

    if any(k in u for k in ("FIXTURE", "ICT", "FCT", "PROBE")):
        return ("fixture_probe_keepout", explicit_side or "bottom", None, 0.0)
    if any(k in u for k in ("HEATSINK", "HEAT_SINK")):
        return ("heatsink_envelope", explicit_side or "top", parsed_z if parsed_z is not None else 0.0, 0.0)
    if parsed_z is not None:
        return ("height_limit", explicit_side or "top", parsed_z, 0.0)
    if any(k in u for k in ("ENCLOSURE", "CHASSIS_WALL", "HOUSING_WALL", "PANEL_CUTOUT", "WALL", "CUTOUT")):
        return ("enclosure_wall", explicit_side or "both", 0.0, 0.0)
    if any(k in u for k in ("NO_COPPER", "NOCOPPER", "COPPER_KEEPOUT", "CU_KEEPOUT")):
        return ("no_copper", explicit_side or "both", None, 0.0)
    if any(k in u for k in ("NO_VIA", "NOVIA", "VIA_KEEPOUT")):
        return ("no_via", explicit_side or "both", None, 0.0)
    if any(k in u for k in ("KEEPOUT", "KEEP_OUT", "NO_COMP", "NOCOMP", "NO_PLACE", "KO_")):
        return ("no_component", explicit_side or "both", 0.0, 0.0)
    return None


def _iter_dxf_pairs(text: str) -> list[tuple[int, str]]:
    lines, pairs = text.splitlines(), []
    for idx in range(0, len(lines) - 1, 2):
        if not (code_raw := lines[idx].strip()):
            continue
        try:
            pairs.append((int(code_raw), lines[idx + 1].strip()))
        except ValueError as exc:
            raise ValueError(f"Invalid DXF group code {code_raw!r} near line {idx + 1}.") from exc
    return pairs


def _dxf_float(raw: str) -> float:
    if not math.isfinite(val := float(raw)):
        raise ValueError(f"non-finite DXF value {raw!r}")
    return val


def _parse_lwpolyline_verts(ent: list[tuple[int, str]]) -> tuple[int, list[tuple[float, float, float]]]:
    flags, verts, cx, cy, cb = 0, [], None, None, 0.0
    for c, v in ent:
        if c == 70:
            flags = int(_dxf_float(v))
        elif c == 10:
            if cx is not None and cy is not None:
                verts.append((cx, cy, cb))
            cx, cy, cb = _dxf_float(v), None, 0.0
        elif c == 20:
            cy = _dxf_float(v)
        elif c == 42:
            cb = _dxf_float(v)
    if cx is not None and cy is not None:
        verts.append((cx, cy, cb))
    return flags, verts


def _parse_dxf_constraints(text: str, *, source: str = "", layer_rules: dict[str, dict[str, Any] | tuple[Any, ...]] | None = None) -> McadConstraintSpec:
    """Parse ASCII DXF `HEADER` (`$INSUNITS`) and `ENTITIES` into an `McadConstraintSpec`."""
    pairs, insunits, section, warnings = _iter_dxf_pairs(text), 4, None, []
    raw_polys: list[tuple[str, list[list[float]]]] = []
    raw_circles: list[tuple[str, list[float]]] = []
    line_segs: dict[str, list[list[tuple[float, float]]]] = defaultdict(list)
    i, n = 0, len(pairs)

    def _take_ent(pos: int) -> tuple[list[tuple[int, str]], int]:
        start = pos
        while pos < n and pairs[pos][0] != 0:
            pos += 1
        return pairs[start:pos], pos

    while i < n:
        code, uval = pairs[i][0], pairs[i][1].upper()
        if code == 0 and uval == "EOF":
            break
        if code == 0 and uval == "SECTION" and i + 1 < n and pairs[i + 1][0] == 2:
            section, i = pairs[i + 1][1].upper(), i + 2
            continue
        if code == 0 and uval == "ENDSEC":
            section, i = None, i + 1
            continue
        if section == "HEADER" and code == 9 and uval == "$INSUNITS" and i + 1 < n and pairs[i + 1][0] == 70:
            try:
                insunits = int(_dxf_float(pairs[i + 1][1]))
            except (ValueError, TypeError):
                warnings.append(f"Invalid DXF $INSUNITS value {pairs[i + 1][1]!r}; defaulting to mm.")
            i += 2
            continue
        if section != "ENTITIES" or code != 0:
            i += 1
            continue

        ent, i = _take_ent(i + 1)
        raw_verts: list[list[tuple[int, str]]] = []
        if uval == "POLYLINE":
            while i < n and pairs[i][0] == 0 and pairs[i][1].upper() == "VERTEX":
                vent, i = _take_ent(i + 1)
                raw_verts.append(vent)
            if i < n and pairs[i][0] == 0 and pairs[i][1].upper() == "SEQEND":
                _, i = _take_ent(i + 1)
        layer = next((v for c, v in ent if c == 8), "0")
        try:
            if uval in ("LWPOLYLINE", "POLYLINE"):
                if uval == "LWPOLYLINE":
                    flags, verts = _parse_lwpolyline_verts(ent)
                else:
                    flags = next((int(_dxf_float(v)) for c, v in ent if c == 70), 0)
                    verts = [(vm[10], vm[20], vm.get(42, 0.0)) for vent in raw_verts
                             if 10 in (vm := {c: _dxf_float(v) for c, v in vent if c in (10, 20, 42)}) and 20 in vm]
                if len(verts) >= 2 and not bool(flags & 1) and math.hypot(verts[0][0] - verts[-1][0], verts[0][1] - verts[-1][1]) > 1e-3:
                    line_segs[layer].extend([(x1, y1), *_sample_dxf_bulge((x1, y1), (x2, y2), bulge)]
                                            for (x1, y1, bulge), (x2, y2, _) in zip(verts, verts[1:]) if math.hypot(x2 - x1, y2 - y1) > 1e-9)
                elif len(ring := _expand_dxf_vertices(verts, closed=True)) >= 3:
                    raw_polys.append((layer, [[p[0], p[1]] for p in ring]))
                elif verts:
                    warnings.append(f"Skipped degenerate {uval} on DXF layer '{layer}' ({len(verts)} vertices).")
            elif uval == "CIRCLE":
                v = {c: _dxf_float(x) for c, x in ent if c in (10, 20, 40)}
                if 10 in v and 20 in v and v.get(40, 0.0) > 1e-9:
                    raw_circles.append((layer, [v[10], v[20], v[40]]))
            elif uval == "LINE":
                if len(v := {c: _dxf_float(x) for c, x in ent if c in (10, 20, 11, 21)}) == 4:
                    line_segs[layer].append([(v[10], v[20]), (v[11], v[21])])
            elif uval == "ARC":
                if len(v := {c: _dxf_float(x) for c, x in ent if c in (10, 20, 40, 50, 51)}) == 5 and v[40] > 1e-9:
                    line_segs[layer].append(_sample_dxf_arc_segment(v[10], v[20], v[40], v[50], v[51]))
        except (ValueError, TypeError) as exc:
            warnings.append(f"Skipped malformed {uval} on DXF layer '{layer}': {exc}")

    zone_units, unit_scale = _DXF_INSUNITS_MAP.get(insunits, ("mm", 1.0))
    if insunits not in _DXF_INSUNITS_MAP and insunits != 0:
        warnings.append(f"Unsupported DXF $INSUNITS={insunits}; defaulting to mm.")
    snap_tol = 0.05 if zone_units == "mil" else 1e-3
    for layer, segs in sorted(line_segs.items()):
        rings, dangling_n = _polygonize_dxf_segments([[(x * unit_scale, y * unit_scale) for x, y in s] for s in segs], snap_tol)
        if not rings or dangling_n > 0:
            warnings.append(f"DXF layer '{layer}' has {len(segs)} open/LINE/ARC segment(s) forming no closed polygon." if not rings
                            else f"DXF layer '{layer}' has {dangling_n} dangling unclosed segment(s) alongside {len(rings)} closed polygon(s).")
        raw_polys.extend((layer, [[p[0] / unit_scale, p[1] / unit_scale] for p in r]) for r in rings)

    zones, layer_cnt, skipped = [], defaultdict(int), defaultdict(int)
    for geom_kind, items in (("polygon", raw_polys), ("circle", raw_circles)):
        for layer, payload in items:
            if (cls := _classify_dxf_layer(layer, layer_rules)) is None:
                skipped[layer] += 1
                continue
            kind, side, max_z_mm, clr_mm = cls
            zname = layer if layer_cnt[layer] == 0 else f"{layer}_{layer_cnt[layer] + 1}"
            kw = {"polygon": [[round(p[0] * unit_scale, 6), round(p[1] * unit_scale, 6)] for p in payload]} if geom_kind == "polygon" else {"circle": [round(c * unit_scale, 6) for c in payload]}
            try:
                zones.append(McadZone(zname, kind, side, zone_units, max_z_mm=max_z_mm, clearance_mm=clr_mm, source_layer=layer, **kw))
                layer_cnt[layer] += 1
            except ValueError as exc:
                warnings.append(f"Skipped invalid DXF {geom_kind} on layer '{layer}': {exc}")
    warnings.extend(f"Skipped unmapped DXF layer '{sl}' ({cnt} entit{'y' if cnt == 1 else 'ies'}); supply layer_rules to map." for sl, cnt in sorted(skipped.items()))
    return McadConstraintSpec(zones=zones, name=Path(source).stem if source else "dxf_constraints", source=source or "dxf_inline", warnings=warnings)


# ---------------------------------------------------------------------------
# 3. Unified Loader (Dict / JSON / DXF)
# ---------------------------------------------------------------------------

def _parse_constraint_dict(data: dict[str, Any], *, source: str = "") -> McadConstraintSpec:
    if not isinstance(data, dict):
        raise ValueError("MCAD constraint specification must be a dict.")
    default_units = _normalize_units(str(data.get("units") or "mm"))
    top_z, bot_z = data.get("enclosure_max_top_z_mm", data.get("max_top_z_mm")), data.get("enclosure_max_bottom_z_mm", data.get("max_bottom_z_mm"))
    if not isinstance(raw_zones := data.get("zones") or [], list):
        raise ValueError("MCAD constraint 'zones' must be a list.")
    zones: list[McadZone] = []
    for idx, rz in enumerate(raw_zones):
        if isinstance(rz, McadZone):
            zones.append(rz)
            continue
        if not isinstance(rz, dict):
            raise ValueError(f"Zone entry at index {idx} must be a dict or McadZone.")
        kind, rect, z_units = str(rz.get("kind") or "").strip().lower(), rz.get("rect"), rz.get("units")
        if rect is None and rz.get("bbox_mil") is not None:
            rect, z_units = rz["bbox_mil"], z_units or "mil"
        elif rect is None and rz.get("bbox") is not None:
            rect = rz["bbox"]
        zones.append(McadZone(
            name=str(rz.get("name") or f"zone_{idx + 1}"), kind=kind, side=str(rz.get("side") or _default_side_for_kind(kind)),
            units=str(z_units or default_units), rect=rect, polygon=rz.get("polygon"), circle=rz.get("circle"),
            max_z_mm=rz.get("max_z_mm"), clearance_mm=float(rz.get("clearance_mm", 0.0) or 0.0),
            source_layer=str(rz.get("source_layer") or ""), notes=str(rz.get("notes") or ""),
        ))
    return McadConstraintSpec(
        enclosure_max_top_z_mm=float(top_z) if top_z is not None else None,
        enclosure_max_bottom_z_mm=float(bot_z) if bot_z is not None else None,
        zones=zones, name=str(data.get("name") or (Path(source).stem if source else "")), source=source or "dict",
    )


def load_mcad_constraints(
    source: str | Path | dict[str, Any] | McadConstraintSpec, *,
    layer_rules: dict[str, dict[str, Any] | tuple[Any, ...]] | None = None,
) -> McadConstraintSpec:
    """Auto-load MCAD keepout & Z-height constraints from a `McadConstraintSpec`, dict, `.json`, or `.dxf`."""
    if isinstance(source, McadConstraintSpec):
        return source
    if isinstance(source, dict):
        return _parse_constraint_dict(source, source="dict")
    if not isinstance(source, (str, Path)):
        raise TypeError(f"Unsupported MCAD constraint source type: {type(source).__name__}")
    if isinstance(source, str) and source.lstrip().startswith("{"):
        return _parse_constraint_dict(json.loads(source), source="json_inline")
    path = Path(source)
    if not path.is_file():
        raise FileNotFoundError(f"MCAD constraint file not found: {path}")
    text = path.read_text(encoding="utf-8", errors="replace")
    if path.suffix.lower() == ".dxf":
        return _parse_dxf_constraints(text, source=str(path), layer_rules=layer_rules)
    if path.suffix.lower() == ".json" or text.lstrip().startswith("{"):
        return _parse_constraint_dict(json.loads(text), source=str(path))
    return _parse_dxf_constraints(text, source=str(path), layer_rules=layer_rules)


# ---------------------------------------------------------------------------
# 4. Full PCB Keepout & 3D Z-Height Audit Engine
# ---------------------------------------------------------------------------

def _bboxes_overlap(a: tuple[float, float, float, float], b: tuple[float, float, float, float]) -> bool:
    return not (a[2] < b[0] or b[2] < a[0] or a[3] < b[1] or b[3] < a[1])


def _copper_layer_matches_side(layer_id: int, zone_side: str) -> bool:
    return zone_side in ("top", "both") if layer_id == 1 else (zone_side in ("bottom", "both") if layer_id == 2 else (True if layer_id == 12 else (15 <= layer_id <= 46 and zone_side == "both")))


def _via_matches_side(via: ViaPrimitive, zone_side: str) -> bool:
    if zone_side != "both" and str(via.via_type).upper() == "BLIND" and isinstance(via.raw, dict):
        s_lid, e_lid = via.raw.get("startLayer") or via.raw.get("startLayerId"), via.raw.get("endLayer") or via.raw.get("endLayerId")
        if s_lid is not None and e_lid is not None:
            lids = {int(s_lid), int(e_lid)}
            return (1 in lids) if zone_side == "top" else (2 in lids)
    return True


def _index_z_profiles(z_profiles: list[Any] | None) -> tuple[dict[str, tuple[float, str, str]], dict[str, tuple[float, str, str]]]:
    by_cid, by_des = {}, {}
    for zp in z_profiles or []:
        is_d = isinstance(zp, dict)
        if (zh := zp.get("z_height_mm") if is_d else getattr(zp, "z_height_mm", None)) is None:
            continue
        cid = str((zp.get("comp_id") if is_d else getattr(zp, "comp_id", "")) or "")
        des = str((zp.get("designator") if is_d else getattr(zp, "designator", "")) or "").strip().upper()
        entry = (float(zh), str((zp.get("height_source") if is_d else getattr(zp, "height_source", "z_profile")) or "z_profile"), str((zp.get("package_tag") if is_d else getattr(zp, "package_tag", "")) or ""))
        if cid:
            by_cid[cid] = entry
        if des:
            by_des[des] = entry
    return by_cid, by_des


def _mk_issue(code: str, severity: str, message: str, *, designators: list[str] | None = None, net_name: str = "", location_mil: tuple[float, float] | None = None, metrics: dict[str, Any] | None = None) -> ThermalMcadIssue:
    return ThermalMcadIssue(code=code, severity=severity, confidence="CONFIRMED", category="mcad_keepout", message=message, designators=list(designators or []), net_name=net_name, location_mil=location_mil, metrics=dict(metrics or {}))


def audit_mcad_keepout_constraints(
    doc: PcbDocument,
    constraints: McadConstraintSpec | dict[str, Any] | str | Path,
    *,
    z_profiles: list[Any] | None = None,
    layer_rules: dict[str, dict[str, Any] | tuple[Any, ...]] | None = None,
) -> dict[str, Any]:
    """Audit all populated components, vias, and copper tracks/pads against 3D MCAD enclosure & fixture keepouts."""
    spec = load_mcad_constraints(constraints, layer_rules=layer_rules)
    p2c, comp_pins, _, comp_pads = _build_comp_maps(doc)
    z_by_cid, z_by_des = _index_z_profiles(z_profiles)
    compiled = [(z, z.to_geometry_mil(include_clearance=False), eg, eg.bounds) for z in spec.zones if not (eg := z.to_geometry_mil(include_clearance=True)).is_empty]
    issues: list[ThermalMcadIssue] = []
    dnp_cids = {cid for cid, c in doc.components.items() if is_component_dnp(c)}

    # 1. Components vs global enclosure Z-ceilings & matching-side zones
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0], kv[0])):
        if cid in dnp_cids:
            continue
        side = "bottom" if int(comp.layer_id) == 2 else "top"
        body_poly = estimate_component_body_polygon(doc, comp, comp_pins=comp_pins, pad_to_comp=p2c, comp_pads=comp_pads)[0]
        bb, cxy = body_poly.bounds, (round(float(body_poly.centroid.x), 2), round(float(body_poly.centroid.y), 2))
        des, part = (comp.designator or cid).strip(), _extract_device_name(comp) or (comp.designator or cid).strip()
        z_mm, h_src, pkg_tag = z_by_cid.get(cid) or z_by_des.get(des.upper()) or estimate_component_z_height_detail(comp, doc)

        global_lim = spec.enclosure_max_bottom_z_mm if side == "bottom" else spec.enclosure_max_top_z_mm
        if global_lim is not None and z_mm > global_lim + 1e-6:
            excess = round(z_mm - global_lim, 3)
            issues.append(_mk_issue(
                "MCAD_ZONE_HEIGHT_EXCEEDED", "CRITICAL",
                f"Component `{des}` (`{part}`, {pkg_tag}, {side}) height {z_mm:.2f} mm exceeds global enclosure {side} ceiling {global_lim:.2f} mm by +{excess:.2f} mm.",
                designators=[des], location_mil=cxy,
                metrics={"zone": f"enclosure_max_{side}_z", "zone_kind": "global_enclosure_ceiling", "side": side,
                         "z_height_mm": round(z_mm, 3), "max_z_mm": round(global_lim, 3), "excess_mm": excess, "package_tag": pkg_tag, "height_source": h_src},
            ))

        for zone, core_g, eff_g, zbb in compiled:
            if zone.side not in ("both", side) or zone.kind not in _COMP_ZONE_KINDS or not _bboxes_overlap(bb, zbb) or not body_poly.intersects(eff_g):
                continue
            if (inter := body_poly.intersection(eff_g)).area <= _OVERLAP_EPS_MIL2:
                continue
            ov_mm2, ixy = round(float(inter.area) * MIL2_TO_MM2, 3), (round(float(inter.centroid.x), 2), round(float(inter.centroid.y), 2))
            base_m = {"zone": zone.name, "zone_kind": zone.kind, "side": side, "z_height_mm": round(z_mm, 3),
                      "overlap_area_mm2": ov_mm2, "clearance_mm": zone.clearance_mm, "source_layer": zone.source_layer, "package_tag": pkg_tag}
            if zone.kind in ("enclosure_wall", "no_component"):
                issues.append(_mk_issue("MCAD_ENCLOSURE_COLLISION", "CRITICAL", f"Component `{des}` (`{part}`, {side}) collides with `{zone.kind}` zone `{zone.name}` (overlap {ov_mm2:.2f} mm²).", designators=[des], location_mil=ixy, metrics=base_m))
            elif zone.kind in ("height_limit", "heatsink_envelope") and zone.max_z_mm is not None and z_mm > zone.max_z_mm + 1e-6:
                excess = round(z_mm - zone.max_z_mm, 3)
                issues.append(_mk_issue("MCAD_ZONE_HEIGHT_EXCEEDED", "CRITICAL", f"Component `{des}` (`{part}`, {pkg_tag}, {side}) height {z_mm:.2f} mm exceeds `{zone.kind}` zone `{zone.name}` ceiling {zone.max_z_mm:.2f} mm by +{excess:.2f} mm.", designators=[des], location_mil=ixy, metrics={**base_m, "max_z_mm": round(zone.max_z_mm, 3), "excess_mm": excess, "height_source": h_src}))
            elif zone.kind == "fixture_probe_keepout":
                core_hit = body_poly.intersects(core_g) and body_poly.intersection(core_g).area > _OVERLAP_EPS_MIL2
                sev = ("CRITICAL" if z_mm > zone.max_z_mm + 1e-6 else "WARNING") if zone.max_z_mm is not None else ("CRITICAL" if core_hit else "WARNING")
                issues.append(_mk_issue("MCAD_FIXTURE_PROBE_INTERFERENCE", sev, f"Component `{des}` (`{part}`, {side}, Z={z_mm:.2f} mm) interferes with ICT/FCT fixture probe keepout `{zone.name}` (overlap {ov_mm2:.2f} mm²).", designators=[des], location_mil=ixy, metrics={**base_m, "feature_type": "component", "max_z_mm": zone.max_z_mm, "core_overlap": core_hit}))

    # 2. Vias vs no_via / no_copper / enclosure_wall / fixture_probe_keepout
    via_zones = [z for z in compiled if z[0].kind in _VIA_ZONE_KINDS]
    for vid, via in sorted(doc.vias.items()) if via_zones else ():
        vgeom, vxy = via_to_geometry(via), (round(float(via.center_x), 2), round(float(via.center_y), 2))
        vbb = vgeom.bounds
        for zone, _core_g, eff_g, zbb in via_zones:
            if not _via_matches_side(via, zone.side) or not _bboxes_overlap(vbb, zbb) or not vgeom.intersects(eff_g) or vgeom.intersection(eff_g).area <= _VIA_OVERLAP_EPS_MIL2:
                continue
            is_fix = zone.kind == "fixture_probe_keepout"
            issues.append(_mk_issue(
                "MCAD_FIXTURE_PROBE_INTERFERENCE" if is_fix else "MCAD_VIA_IN_KEEPOUT", "WARNING" if is_fix else "CRITICAL",
                f"Via `{vid}` (net `{via.net_name or 'UNCONNECTED'}`) at ({vxy[0]:.1f}, {vxy[1]:.1f}) mil {'overlaps ICT/FCT fixture probe keepout' if is_fix else f'violates `{zone.kind}` zone'} `{zone.name}`.",
                net_name=via.net_name, location_mil=vxy,
                metrics={"zone": zone.name, "zone_kind": zone.kind, "side": zone.side, "feature_type": "via", "via_id": vid,
                         "via_diameter_mil": round(float(via.via_diameter), 2), "hole_diameter_mil": round(float(via.hole_diameter), 2),
                         "clearance_mm": zone.clearance_mm, "source_layer": zone.source_layer},
            ))

    # 3. Copper tracks (lines + arcs) and pads vs no_copper zones
    if copper_zones := [z for z in compiled if z[0].kind == "no_copper"]:
        copper_items: list[tuple[str, str, int, str, list[str], BaseGeometry]] = [
            ("track", lid, ln.layer_id, ln.net_name, [], line_to_geometry(ln))
            for lid, ln in sorted(doc.lines.items()) if ln.layer_id in (1, 2) or 15 <= ln.layer_id <= 46
        ] + [
            ("arc", aid, arc.layer_id, arc.net_name, [], arc_to_geometry(arc))
            for aid, arc in sorted(doc.arcs.items()) if arc.layer_id in (1, 2) or 15 <= arc.layer_id <= 46
        ]
        for pid, pad in sorted(doc.pads.items()):
            owner_cid = p2c.get(pid)
            if owner_cid in dnp_cids or not (pad.layer_id in (1, 2, 12) or 15 <= pad.layer_id <= 46):
                continue
            owner_des = doc.components[owner_cid].designator if (owner_cid and owner_cid in doc.components) else ""
            copper_items.append(("pad", f"{owner_des}.{pad.num}" if (owner_des and pad.num) else (pad.num or pid), pad.layer_id, pad.net_name, [owner_des] if owner_des else [], pad_to_geometry(pad)))
        for ftype, pid, layer_id, net_name, des_list, geom in copper_items:
            gbb = geom.bounds
            for zone, _core_g, eff_g, zbb in copper_zones:
                if not _copper_layer_matches_side(layer_id, zone.side) or not _bboxes_overlap(gbb, zbb) or not geom.intersects(eff_g):
                    continue
                if (inter := geom.intersection(eff_g)).area <= _OVERLAP_EPS_MIL2:
                    continue
                issues.append(_mk_issue(
                    "MCAD_COPPER_IN_KEEPOUT", "CRITICAL",
                    f"Copper {ftype} `{pid}` (net `{net_name or 'UNCONNECTED'}`, L{layer_id}) enters `no_copper` zone `{zone.name}`.",
                    designators=des_list, net_name=net_name, location_mil=(round(float(inter.centroid.x), 2), round(float(inter.centroid.y), 2)),
                    metrics={"zone": zone.name, "zone_kind": zone.kind, "side": zone.side, "feature_type": ftype, "primitive_id": pid,
                             "layer_id": int(layer_id), "overlap_area_mm2": round(float(inter.area) * MIL2_TO_MM2, 3),
                             "clearance_mm": zone.clearance_mm, "source_layer": zone.source_layer},
                ))

    crit_n, warn_n = sum(1 for i in issues if i.severity == "CRITICAL"), sum(1 for i in issues if i.severity == "WARNING")
    passed = crit_n == 0
    return {
        "ok": True, "passed": passed, "critical_count": crit_n, "warning_count": warn_n,
        "zones_evaluated": len(compiled), "issues": [i.to_dict() for i in issues],
        "summary": f"MCAD keepout audit ({len(compiled)} zone(s)): {'PASS' if passed else 'FAIL'} — {crit_n} CRITICAL, {warn_n} WARNING.",
        "warnings": list(spec.warnings),
    }


# ---------------------------------------------------------------------------
# 5. Placement & Routing Guard Helpers
# ---------------------------------------------------------------------------

def build_mcad_blocked_geometry(
    constraints: McadConstraintSpec, *, side: str = "top",
    for_kind: Literal["component", "via", "copper"] = "component", candidate_height_mm: float = 1.5,
) -> BaseGeometry:
    """Build unioned mil-space Shapely keepout geometry blocking a candidate component, via, or copper feature."""
    spec, norm_side, kind_key, h_mm = load_mcad_constraints(constraints), _normalize_side(side), str(for_kind).strip().lower(), float(candidate_height_mm)
    if kind_key not in ("component", "via", "copper"):
        raise ValueError(f"Invalid for_kind {for_kind!r}; expected 'component', 'via', or 'copper'.")
    blocked: list[BaseGeometry] = []
    for zone in spec.zones:
        if kind_key == "component":
            applies = (norm_side == "both" or zone.side in ("both", norm_side)) and (
                zone.kind in ("enclosure_wall", "no_component")
                or (zone.kind in ("height_limit", "heatsink_envelope") and zone.max_z_mm is not None and h_mm > zone.max_z_mm + 1e-6)
                or (zone.kind == "fixture_probe_keepout" and (zone.max_z_mm is None or h_mm > zone.max_z_mm + 1e-6))
            )
        elif kind_key == "via":
            applies = zone.kind in _VIA_ZONE_KINDS
        else:
            applies = (norm_side == "both" or zone.side in ("both", norm_side)) and zone.kind == "no_copper"
        if applies and not (geom := zone.to_geometry_mil(include_clearance=True)).is_empty:
            blocked.append(geom)
    return Polygon() if not blocked else (blocked[0] if len(blocked) == 1 else unary_union(blocked))


def check_candidate_placement_against_mcad(
    candidate_poly: BaseGeometry, *, side: str, height_mm: float, constraints: McadConstraintSpec,
) -> tuple[bool, list[str]]:
    """Verify whether a candidate component polygon (mil) of `height_mm` on `side` satisfies all MCAD constraints."""
    spec, norm_side, h_mm, reasons = load_mcad_constraints(constraints), _normalize_side(side), float(height_mm), []
    if norm_side in ("top", "both") and spec.enclosure_max_top_z_mm is not None and h_mm > spec.enclosure_max_top_z_mm + 1e-6:
        reasons.append(f"MCAD_ZONE_HEIGHT_EXCEEDED: candidate height {h_mm:.2f} mm exceeds global top enclosure ceiling {spec.enclosure_max_top_z_mm:.2f} mm.")
    if norm_side in ("bottom", "both") and spec.enclosure_max_bottom_z_mm is not None and h_mm > spec.enclosure_max_bottom_z_mm + 1e-6:
        reasons.append(f"MCAD_ZONE_HEIGHT_EXCEEDED: candidate height {h_mm:.2f} mm exceeds global bottom enclosure ceiling {spec.enclosure_max_bottom_z_mm:.2f} mm.")
    if candidate_poly is None or candidate_poly.is_empty:
        return (len(reasons) == 0, reasons)

    cbb = candidate_poly.bounds
    for zone in spec.zones:
        if (norm_side != "both" and zone.side not in ("both", norm_side)) or zone.kind not in _COMP_ZONE_KINDS:
            continue
        zgeom = zone.to_geometry_mil(include_clearance=True)
        if zgeom.is_empty or not _bboxes_overlap(cbb, zgeom.bounds) or not candidate_poly.intersects(zgeom) or candidate_poly.intersection(zgeom).area <= _OVERLAP_EPS_MIL2:
            continue
        if zone.kind in ("enclosure_wall", "no_component"):
            reasons.append(f"MCAD_ENCLOSURE_COLLISION: overlaps {zone.kind} zone '{zone.name}' ({zone.side}).")
        elif zone.kind in ("height_limit", "heatsink_envelope") and zone.max_z_mm is not None and h_mm > zone.max_z_mm + 1e-6:
            reasons.append(f"MCAD_ZONE_HEIGHT_EXCEEDED: candidate height {h_mm:.2f} mm exceeds {zone.kind} zone '{zone.name}' ceiling {zone.max_z_mm:.2f} mm.")
        elif zone.kind == "fixture_probe_keepout" and (zone.max_z_mm is None or h_mm > zone.max_z_mm + 1e-6):
            reasons.append(f"MCAD_FIXTURE_PROBE_INTERFERENCE: overlaps fixture_probe_keepout zone '{zone.name}' ({zone.side}).")
    return (len(reasons) == 0, reasons)
