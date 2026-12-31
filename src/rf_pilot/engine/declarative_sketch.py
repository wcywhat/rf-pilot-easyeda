"""Dual-track Declarative Local PCB Routing Sketch Engine (physics-guarded & atomic).

Backs the optional `declarative_plan` lane on `relocate_and_route_pcb` while keeping
the existing deterministic router untouched. Enforces logical pad-net verification,
board outline / foreign-copper / keepout / non-thermal via-in-pad / fanout-gate checks,
optional ARC corner smoothing, and `mutation_guard` pad-net blast-radius rollback.
"""

from __future__ import annotations

import copy, math, os, shutil, tempfile, zipfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import nearest_points, unary_union

from ..eprj3.geometry import (
    arc_to_geometry, fill_to_geometry, is_ground_net_name,
    line_to_geometry, pad_to_geometry, parse_complex_polygon, via_to_geometry,
)
from ..eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, SafeEpcb2Patcher, pad_belongs_to_comp_id, parse_epcb2
from ..eprj3.pcb_reader import _read_pcb_source_lines
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .mutation_guard import snapshot_pad_nets, verify_pad_net_blast_radius
from .router_astar import _collect_keepouts_for_layer, _resolve_epcb2_path

__all__ = [
    "SketchSegmentSpec", "SketchViaSpec", "DeclarativeRoutingPlan",
    "coerce_declarative_plan", "resolve_sketch_point",
    "validate_declarative_plan", "apply_declarative_plan_in_doc", "execute_declarative_plan",
]

_THERMAL_PIN_TOKENS = frozenset({"EP", "EPAD", "PAD", "TAB", "THERMAL", "GND_PAD", "HEATSINK", "0"})
_VALID_CORNER_STYLES = frozenset({"straight", "miter", "arc"})
_SIBLING_PROJ_EXTS = frozenset({".esch2", ".eprj3", ".elib2", ".efoo2", ".edev2", ".esym2"})


@dataclass
class SketchSegmentSpec:
    net: str
    layer: int = 1
    width_mil: float = 8.0
    points: list[Any] = field(default_factory=list)
    corner_style: str = "straight"
    arc_radius_mil: float = 12.0
    clearance_mil: float | None = None

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SketchSegmentSpec:
        style = str(data.get("corner_style") or "straight").strip().lower()
        clr_raw, w_raw, r_raw = data.get("clearance_mil"), data.get("width_mil", 8.0), data.get("arc_radius_mil", 12.0)
        return cls(
            net=str(data.get("net") or "").strip(), layer=int(data.get("layer", 1) or 1),
            width_mil=float(8.0 if w_raw is None else w_raw), points=list(data.get("points") or []),
            corner_style=style if style in _VALID_CORNER_STYLES else "straight",
            arc_radius_mil=float(12.0 if r_raw is None else r_raw),
            clearance_mil=(float(clr_raw) if clr_raw is not None else None),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class SketchViaSpec:
    net: str
    at: Any
    hole_mil: float = 11.811
    dia_mil: float = 23.622
    midtrace_reason: str = ""
    via_type: str = "NORMAL"
    pad_ref: str = ""

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SketchViaSpec:
        at_val = data.get("at")
        if at_val is None and data.get("x") is not None and data.get("y") is not None:
            at_val = [float(data["x"]), float(data["y"])]
        hole = data.get("hole_mil", data.get("hole_diameter", 11.811))
        dia = data.get("dia_mil", data.get("diameter_mil", data.get("via_diameter", 23.622)))
        return cls(
            net=str(data.get("net") or "").strip(), at=at_val,
            hole_mil=float(11.811 if hole is None else hole), dia_mil=float(23.622 if dia is None else dia),
            midtrace_reason=str(data.get("midtrace_reason") or "").strip(),
            via_type=str(data.get("via_type") or "NORMAL").strip().upper(), pad_ref=str(data.get("pad_ref") or "").strip(),
        )

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class DeclarativeRoutingPlan:
    segments: list[SketchSegmentSpec] = field(default_factory=list)
    vias: list[SketchViaSpec] = field(default_factory=list)
    remove_nets: list[str] = field(default_factory=list)
    clearance_mil: float = 6.5
    enforce_fanout_gate: bool = True
    edge_clearance_mil: float = 10.0

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> DeclarativeRoutingPlan:
        clr_raw, edge_raw = data.get("clearance_mil", 6.5), data.get("edge_clearance_mil", 10.0)
        return cls(
            segments=[s if isinstance(s, SketchSegmentSpec) else SketchSegmentSpec.from_dict(dict(s)) for s in (data.get("segments") or [])],
            vias=[v if isinstance(v, SketchViaSpec) else SketchViaSpec.from_dict(dict(v)) for v in (data.get("vias") or [])],
            remove_nets=[str(n).strip() for n in (data.get("remove_nets") or []) if str(n).strip()],
            clearance_mil=float(6.5 if clr_raw is None else clr_raw),
            enforce_fanout_gate=bool(data.get("enforce_fanout_gate", True)),
            edge_clearance_mil=float(10.0 if edge_raw is None else edge_raw),
        )

    def to_dict(self) -> dict[str, Any]:
        return {"segments": [s.to_dict() for s in self.segments], "vias": [v.to_dict() for v in self.vias], "remove_nets": list(self.remove_nets), "clearance_mil": self.clearance_mil, "enforce_fanout_gate": self.enforce_fanout_gate, "edge_clearance_mil": self.edge_clearance_mil}


def coerce_declarative_plan(plan: DeclarativeRoutingPlan | dict[str, Any]) -> DeclarativeRoutingPlan:
    if isinstance(plan, DeclarativeRoutingPlan):
        return plan
    if not isinstance(plan, dict):
        raise TypeError(f"declarative_plan must be a dict or DeclarativeRoutingPlan, got {type(plan).__name__}")
    return DeclarativeRoutingPlan.from_dict(plan)


def _mk_conflict(
    kind: str, net: str, layer: int | None, pos_mil: list[float] | None, detail: str, **extra: Any
) -> dict[str, Any]:
    out: dict[str, Any] = {"kind": kind, "net": net, "layer": layer, "pos_mil": pos_mil, "detail": detail}
    out.update(extra)
    return out


# ---------------------------------------------------------------------------
# Logical Pad Reference Resolver
# ---------------------------------------------------------------------------


def _find_component_and_pad(
    doc: PcbDocument, designator: str, pin: str, *, layer: int | None = None
) -> tuple[ComponentPrimitive | None, PadPrimitive | None]:
    des_u, pin_s, pin_u = designator.strip().upper(), pin.strip(), pin.strip().upper()
    comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == des_u), None)
    if comp is None:
        return None, None
    cands = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and str(p.num).strip().upper() == pin_u]
    cands.sort(key=lambda p: (0 if str(p.num).strip() == pin_s else 1, 0 if (layer is not None and p.layer_id in (layer, 12)) else 1, p.id))
    return comp, (cands[0] if cands else None)


def _effective_pad_net(doc: PcbDocument, comp: ComponentPrimitive, pad: PadPrimitive) -> str:
    return (pad.net_name or "").strip() or str(doc.component_pin_nets.get(comp.id, {}).get(str(pad.num).strip(), "") or "").strip()


def resolve_sketch_point(
    doc: PcbDocument, point_spec: Any, expected_net: str | None = None, *, layer: int | None = None
) -> dict[str, Any]:
    """Resolve `[x, y]` or logical pad ref `"U1.3"` and verify pad-net ownership."""
    exp_net = str(expected_net or "").strip()
    if isinstance(point_spec, str):
        raw = point_spec.strip()
        if "." not in raw:
            err = _mk_conflict("INVALID_POINT", exp_net, layer, None, f"Invalid pad reference '{raw}': expected '<DES>.<PIN>'.")
            return {"ok": False, "xy": None, "kind": "pad_ref", "ref": raw, "error": err}
        des_s, pin_s = (part.strip() for part in raw.split(".", 1))
        if not des_s or not pin_s:
            err = _mk_conflict("INVALID_POINT", exp_net, layer, None, f"Malformed pad reference '{raw}'.")
            return {"ok": False, "xy": None, "kind": "pad_ref", "ref": raw, "error": err}
        comp, pad = _find_component_and_pad(doc, des_s, pin_s, layer=layer)
        if comp is None:
            err = _mk_conflict("COMPONENT_NOT_FOUND", exp_net, layer, None, f"Component '{des_s}' not found on PCB.", designator=des_s, pin=pin_s)
            return {"ok": False, "xy": None, "kind": "pad_ref", "ref": raw, "error": err}
        if pad is None:
            err = _mk_conflict("PAD_NOT_FOUND", exp_net, layer, [round(comp.x, 3), round(comp.y, 3)], f"Pin '{pin_s}' not found on '{comp.designator}'.", designator=comp.designator, pin=pin_s)
            return {"ok": False, "xy": None, "kind": "pad_ref", "ref": raw, "error": err}
        actual_net = _effective_pad_net(doc, comp, pad)
        xy = (round(float(pad.center_x), 4), round(float(pad.center_y), 4))
        base = {"xy": xy, "kind": "pad_ref", "ref": raw, "designator": comp.designator, "pin": pin_s, "pad_id": pad.id, "pad_layer": pad.layer_id, "pad_net": actual_net}
        if exp_net and actual_net.upper() != exp_net.upper():
            err = _mk_conflict(
                "PAD_NET_MISMATCH", exp_net, layer if layer is not None else pad.layer_id,
                [round(xy[0], 3), round(xy[1], 3)],
                f"Pad '{comp.designator}.{pin_s}' is on net '{actual_net or '<UNCONNECTED>'}', not declared net '{exp_net}'.",
                designator=comp.designator, pin=pin_s, expected_net=exp_net, actual_net=actual_net,
            )
            return {"ok": False, **base, "error": err}
        return {"ok": True, **base, "error": None}

    x_raw = y_raw = None
    if isinstance(point_spec, (list, tuple)) and len(point_spec) == 2:
        x_raw, y_raw = point_spec[0], point_spec[1]
    elif isinstance(point_spec, dict) and "x" in point_spec and "y" in point_spec:
        x_raw, y_raw = point_spec["x"], point_spec["y"]
    if x_raw is not None and y_raw is not None:
        try:
            xv, yv = float(x_raw), float(y_raw)
            if math.isfinite(xv) and math.isfinite(yv):
                return {"ok": True, "xy": (round(xv, 4), round(yv, 4)), "kind": "coordinate", "ref": None, "pad_id": None, "pad_layer": None, "pad_net": None, "error": None}
        except (TypeError, ValueError):
            pass
    err = _mk_conflict("INVALID_POINT", exp_net, layer, None, f"Unsupported point spec {point_spec!r}: expected '[x, y]' or '<DES>.<PIN>'.")
    return {"ok": False, "xy": None, "kind": "unknown", "ref": None, "error": err}


# ---------------------------------------------------------------------------
# Physics Obstacles, Thermal Pads, Fanout Gate & Conflict Crops
# ---------------------------------------------------------------------------


def _same_net_variants(doc: PcbDocument, net_name: str) -> set[str]:
    u = net_name.strip().upper()
    out = {net_name.strip()}
    for n in doc.net_types:
        if n.strip().upper() == u:
            out.add(n)
    for col in (doc.lines, doc.pads, doc.vias):
        for obj in col.values():
            if obj.net_name.strip().upper() == u:
                out.add(obj.net_name)
    return out


def _build_sketch_foreign_obstacles(
    doc: PcbDocument, net_name: str, layer_id: int, removed_nets_upper: set[str], *, is_via_check: bool = False
) -> Any:
    ignore_exact = _same_net_variants(doc, net_name)
    if not removed_nets_upper and not is_via_check:
        return _build_foreign_obstacles(doc, ignore_nets=ignore_exact, layer_id=layer_id)
    net_u = net_name.strip().upper()
    geoms: list[Any] = []
    for ln in doc.lines.values():
        lu = ln.net_name.strip().upper()
        if ln.layer_id == layer_id and lu != net_u and (ln.locked or lu not in removed_nets_upper):
            geoms.append(line_to_geometry(ln))
    for arc in doc.arcs.values():
        au = arc.net_name.strip().upper()
        if arc.layer_id == layer_id and au != net_u and (arc.locked or au not in removed_nets_upper):
            geoms.append(arc_to_geometry(arc))
    for pad in doc.pads.values():
        if (pad.layer_id == layer_id or pad.layer_id == 12) and pad.net_name.strip().upper() != net_u:
            geoms.append(pad_to_geometry(pad))
    for via in doc.vias.values():
        vu = via.net_name.strip().upper()
        if vu != net_u and (via.locked or vu not in removed_nets_upper):
            geoms.append(via_to_geometry(via))
    allowed_styles = (0, 1) if is_via_check else (0, 1, 2)
    for fl in doc.fills.values():
        if fl.layer_id == layer_id and fl.net_name and fl.net_name.strip().upper() != net_u and fl.fill_style in allowed_styles:
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                geoms.append(fg)
    return unary_union(geoms) if geoms else Polygon()


def _is_thermal_pad(pad: PadPrimitive) -> bool:
    if pad.layer_id == 12 or not is_ground_net_name(pad.net_name):
        return False
    geom = pad_to_geometry(pad)
    x0, y0, x1, y1 = geom.bounds
    min_dim = min(x1 - x0, y1 - y0)
    if str(pad.num or "").strip().upper() in _THERMAL_PIN_TOKENS and min_dim >= 35.0:
        return True
    return geom.area >= 2000.0 and min_dim >= 45.0


def _collect_via_keepouts_for_layer(doc: PcbDocument, layer_id: int) -> Any:
    geoms = [
        g for rg in doc.regions.values()
        if rg.prohibits_vias and rg.layer_id in (layer_id, 0, 12)
        and (g := parse_complex_polygon(rg.path)) is not None and not g.is_empty
    ]
    return unary_union(geoms) if geoms else Polygon()


def _shallow_doc_without_removed_nets(doc: PcbDocument, remove_upper: set[str]) -> PcbDocument:
    if not remove_upper:
        return doc
    view = copy.copy(doc)
    view.lines = {k: v for k, v in doc.lines.items() if v.locked or v.net_name.strip().upper() not in remove_upper}
    view.arcs = {k: v for k, v in doc.arcs.items() if v.locked or v.net_name.strip().upper() not in remove_upper}
    view.vias = {k: v for k, v in doc.vias.items() if v.locked or v.net_name.strip().upper() not in remove_upper}
    return view


def _run_fanout_gate_checks(
    doc: PcbDocument, planned_segments: list[dict[str, Any]], planned_vias: list[dict[str, Any]], clearance_mil: float, remove_upper: set[str] | None = None
) -> tuple[list[dict[str, Any]], list[str], str]:
    conflicts: list[dict[str, Any]] = []
    warnings: list[str] = []
    for seg in planned_segments:
        if float(seg["width_mil"]) < 3.5:
            conflicts.append(_mk_conflict("FANOUT_GATE_VIOLATION", seg["net"], seg["layer"], list(seg["coords"][0]), f"Trace width {seg['width_mil']:.2f} mil is below fab floor 3.5 mil."))
    for via in planned_vias:
        annular = 0.5 * (float(via["dia_mil"]) - float(via["hole_mil"]))
        if float(via["hole_mil"]) < 7.8 or annular < 3.5:
            conflicts.append(_mk_conflict("FANOUT_GATE_VIOLATION", via["net"], 12, [via["x"], via["y"]], f"Via drill={via['hole_mil']:.2f} mil, annular={annular:.2f} mil violates fab floor (drill>=7.8, annular>=3.5)."))
    try:
        from . import channel_fanout_gate as cfg_mod  # type: ignore[attr-defined]
    except ImportError:
        return conflicts, warnings, "builtin_fallback"

    eval_doc = _shallow_doc_without_removed_nets(doc, remove_upper or set())
    compute_budget, validate_via_gate = getattr(cfg_mod, "compute_channel_width_budget", None), getattr(cfg_mod, "validate_fanout_via_gate", None)
    if callable(compute_budget):
        for seg in planned_segments:
            coords, ign = seg["coords"], _same_net_variants(doc, seg["net"])
            for i in range(len(coords) - 1):
                p0, p1 = (float(coords[i][0]), float(coords[i][1])), (float(coords[i + 1][0]), float(coords[i + 1][1]))
                try:
                    res = compute_budget(eval_doc, p0, p1, layer_id=int(seg["layer"]), trace_width_mil=float(seg["width_mil"]), clearance_mil=float(seg["clearance_mil"]), ignore_nets=ign)
                except (TypeError, ValueError) as exc:
                    warnings.append(f"channel_fanout_gate.compute_channel_width_budget skipped: {exc}")
                    res = None
                if isinstance(res, dict) and res.get("passed") is False:
                    bns = res.get("bottlenecks") or []
                    bpos = bns[0].get("pos_mil") if (bns and isinstance(bns[0], dict)) else None
                    pos = [round(float(bpos[0]), 3), round(float(bpos[1]), 3)] if (isinstance(bpos, (list, tuple)) and len(bpos) == 2) else [round(p0[0], 3), round(p0[1], 3)]
                    conflicts.append(_mk_conflict("FANOUT_GATE_VIOLATION", seg["net"], seg["layer"], pos, str(res.get("summary") or res.get("detail") or "Channel width budget exceeded."), gate_code="CHANNEL_WIDTH_INSUFFICIENT"))
                    break
    if callable(validate_via_gate) and planned_vias:
        try:
            vres = validate_via_gate(eval_doc, planned_vias, clearance_mil=float(clearance_mil))
        except (TypeError, ValueError) as exc:
            warnings.append(f"channel_fanout_gate.validate_fanout_via_gate skipped: {exc}")
            vres = None
        if isinstance(vres, dict):
            warnings.extend(str(w["message"]) for w in (vres.get("warnings") or []) if isinstance(w, dict) and w.get("message"))
            if vres.get("passed") is False:
                for v in vres.get("violations") or []:
                    if not isinstance(v, dict):
                        continue
                    loc = v.get("location_mil")
                    pos = [round(float(loc[0]), 3), round(float(loc[1]), 3)] if (isinstance(loc, (list, tuple)) and len(loc) == 2) else None
                    extra: dict[str, Any] = {"gate_code": str(v.get("code") or "FANOUT_VIA_GATE")}
                    if isinstance(v.get("alternative_xy"), (list, tuple)) and len(v["alternative_xy"]) == 2:
                        extra["alternative_xy"] = [round(float(v["alternative_xy"][0]), 3), round(float(v["alternative_xy"][1]), 3)]
                    conflicts.append(_mk_conflict("FANOUT_GATE_VIOLATION", str(v.get("net") or ""), 12, pos, str(v.get("message") or vres.get("summary") or "Fanout via gate rejected."), **extra))
    return conflicts, warnings, "channel_fanout_gate"


def _render_conflict_zoom_crop(doc: PcbDocument, conflict: dict[str, Any], crop_dir: Path, idx: int) -> str | None:
    pos = conflict.get("pos_mil")
    if not (isinstance(pos, (list, tuple)) and len(pos) == 2):
        return None
    cx, cy = float(pos[0]), float(pos[1])
    crop_dir.mkdir(parents=True, exist_ok=True)
    out_png = crop_dir / f"conflict_{idx:02d}_{str(conflict.get('kind') or 'err').lower()}.png"
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return None

    size, half_span = 320, 150.0
    scale = size / (2.0 * half_span)
    to_px = lambda x, y: ((x - (cx - half_span)) * scale, ((cy + half_span) - y) * scale)
    img = Image.new("RGB", (size, size), (15, 23, 42))
    draw = ImageDraw.Draw(img)
    bpoly = _board_bounds_polygon(doc)
    ext = getattr(bpoly, "exterior", None) if (bpoly is not None and not bpoly.is_empty) else None
    if ext is not None:
        draw.line([to_px(px, py) for px, py in ext.coords], fill=(234, 179, 8), width=2)
    for ln in doc.lines.values():
        if max(abs(ln.start_x - cx), abs(ln.end_x - cx), abs(ln.start_y - cy), abs(ln.end_y - cy)) <= half_span * 2.5:
            color = (249, 115, 22) if ln.layer_id == 1 else (56, 189, 248)
            draw.line([to_px(ln.start_x, ln.start_y), to_px(ln.end_x, ln.end_y)], fill=color, width=max(1, int(ln.width * scale)))
    for p in doc.pads.values():
        if abs(p.center_x - cx) <= half_span * 1.5 and abs(p.center_y - cy) <= half_span * 1.5:
            x0, y0, x1, y1 = pad_to_geometry(p).bounds
            px0, py1 = to_px(x0, y0)
            px1, py0 = to_px(x1, y1)
            draw.rectangle([min(px0, px1), min(py0, py1), max(px0, px1), max(py0, py1)], fill=(148, 163, 184), outline=(226, 232, 240))
    for v in doc.vias.values():
        if abs(v.center_x - cx) <= half_span * 1.5 and abs(v.center_y - cy) <= half_span * 1.5:
            vx, vy = to_px(v.center_x, v.center_y)
            r_px = max(2.0, (v.via_diameter * 0.5) * scale)
            draw.ellipse([vx - r_px, vy - r_px, vx + r_px, vy + r_px], fill=(250, 204, 21), outline=(15, 23, 42))
    mx, my = to_px(cx, cy)
    draw.ellipse([mx - 14, my - 14, mx + 14, my + 14], outline=(239, 68, 68), width=2)
    draw.line([(mx - 20, my), (mx + 20, my)], fill=(239, 68, 68), width=2)
    draw.line([(mx, my - 20), (mx, my + 20)], fill=(239, 68, 68), width=2)
    img.save(out_png)
    return str(out_png)


# ---------------------------------------------------------------------------
# Pre-Write Physics & Collision Gate
# ---------------------------------------------------------------------------


def validate_declarative_plan(
    doc: PcbDocument,
    declarative_plan: DeclarativeRoutingPlan | dict[str, Any],
    *,
    render_conflict_crops: bool = False,
    crop_output_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Run full pre-write point resolution, outline, foreign clearance, keepout, via-in-pad & fanout checks."""
    plan = coerce_declarative_plan(declarative_plan)
    conflicts: list[dict[str, Any]] = []
    warnings: list[str] = []
    planned_segments: list[dict[str, Any]] = []
    planned_vias: list[dict[str, Any]] = []

    remove_upper = {n.strip().upper() for n in plan.remove_nets if n.strip()}
    copper_layers = doc.copper_layer_ids() or [1, 2]
    bpoly = _board_bounds_polygon(doc)
    safe_board = None
    if bpoly is not None and not bpoly.is_empty:
        inset = max(0.0, float(plan.edge_clearance_mil))
        cand = bpoly.buffer(-inset) if inset > 0 else bpoly
        safe_board = cand if not cand.is_empty else bpoly
    else:
        warnings.append("Board outline polygon unavailable; outline containment check skipped.")

    foreign_cache: dict[tuple[str, int, bool], Any] = {}
    keepout_cache: dict[int, Any] = {}
    via_keepout_cache: dict[int, Any] = {}

    def _foreign_obs(net: str, lid: int, is_via: bool = False) -> Any:
        key = (net.strip().upper(), int(lid), bool(is_via))
        if key not in foreign_cache:
            foreign_cache[key] = _build_sketch_foreign_obstacles(doc, net, lid, remove_upper, is_via_check=is_via)
        return foreign_cache[key]

    def _keepout(lid: int) -> Any:
        if lid not in keepout_cache:
            keepout_cache[lid] = _collect_keepouts_for_layer(doc, lid)
        return keepout_cache[lid]

    def _via_keepout(lid: int) -> Any:
        if lid not in via_keepout_cache:
            via_keepout_cache[lid] = _collect_via_keepouts_for_layer(doc, lid)
        return via_keepout_cache[lid]

    # 1. Segments
    planned_seg_geoms: list[tuple[str, int, float, Any]] = []
    for idx, seg in enumerate(plan.segments):
        if not seg.net or len(seg.points) < 2 or seg.width_mil <= 0.0:
            conflicts.append(_mk_conflict("INVALID_SEGMENT", seg.net, seg.layer, None, f"Segment #{idx} requires non-empty net, width_mil > 0, and >= 2 points."))
            continue
        coords: list[tuple[float, float]] = []
        pad_refs: list[str] = []
        bad_pt = False
        for pt in seg.points:
            res = resolve_sketch_point(doc, pt, expected_net=seg.net, layer=seg.layer)
            if not res["ok"]:
                conflicts.append(res["error"])
                bad_pt = True
                continue
            coords.append(res["xy"])
            if res.get("ref"):
                pad_refs.append(res["ref"])
        if bad_pt or len(coords) < 2:
            continue
        dedup = [coords[0]] + [p for i, p in enumerate(coords[1:]) if math.hypot(p[0] - coords[i][0], p[1] - coords[i][1]) > 1e-4]
        if len(dedup) < 2:
            warnings.append(f"Segment #{idx} on '{seg.net}' collapsed to zero length and was skipped.")
            continue

        eff_clr = float(plan.clearance_mil if seg.clearance_mil is None else seg.clearance_mil)
        ls = LineString(dedup)
        cu_geom = ls.buffer(max(seg.width_mil * 0.5, 0.5), cap_style="round", join_style="round", quad_segs=6)

        if safe_board is not None and not safe_board.contains(cu_geom):
            out_part = cu_geom.difference(safe_board)
            rp = out_part.representative_point() if not out_part.is_empty else Point(dedup[0])
            conflicts.append(_mk_conflict("OUTSIDE_BOARD_OUTLINE", seg.net, seg.layer, [round(rp.x, 3), round(rp.y, 3)], f"Segment #{idx} on '{seg.net}' (L{seg.layer}) violates board outline / {plan.edge_clearance_mil:.1f} mil edge clearance."))

        ko = _keepout(seg.layer)
        if not ko.is_empty and cu_geom.intersects(ko):
            hp = cu_geom.intersection(ko).representative_point()
            conflicts.append(_mk_conflict("KEEPOUT_VIOLATION", seg.net, seg.layer, [round(hp.x, 3), round(hp.y, 3)], f"Segment #{idx} on '{seg.net}' (L{seg.layer}) intersects PROHIBIT keepout."))

        foreign = _foreign_obs(seg.net, seg.layer, is_via=False)
        if not foreign.is_empty:
            dist = float(cu_geom.distance(foreign))
            if dist < eff_clr - 1e-4:
                np_a, _ = nearest_points(cu_geom, foreign)
                conflicts.append(_mk_conflict("FOREIGN_CLEARANCE_VIOLATION", seg.net, seg.layer, [round(np_a.x, 3), round(np_a.y, 3)], f"Segment #{idx} on '{seg.net}' (L{seg.layer}) clearance {dist:.2f} mil < {eff_clr:.2f} mil.", clearance_mil=round(dist, 3), required_clearance_mil=round(eff_clr, 3)))

        for p_net, p_lid, p_clr, p_geom in planned_seg_geoms:
            if p_lid == seg.layer and p_net.upper() != seg.net.upper():
                req = max(eff_clr, p_clr)
                d_in = float(cu_geom.distance(p_geom))
                if d_in < req - 1e-4:
                    np_a, _ = nearest_points(cu_geom, p_geom)
                    conflicts.append(_mk_conflict("INTRA_PLAN_COLLISION", seg.net, seg.layer, [round(np_a.x, 3), round(np_a.y, 3)], f"Planned '{seg.net}' (L{seg.layer}) conflicts with planned '{p_net}' ({d_in:.2f} < {req:.2f} mil).", clearance_mil=round(d_in, 3), required_clearance_mil=round(req, 3)))

        planned_seg_geoms.append((seg.net, seg.layer, eff_clr, cu_geom))
        planned_segments.append({
            "net": seg.net, "layer": seg.layer, "width_mil": round(seg.width_mil, 4),
            "corner_style": seg.corner_style, "arc_radius_mil": round(seg.arc_radius_mil, 4),
            "clearance_mil": round(eff_clr, 4), "coords": [[round(x, 4), round(y, 4)] for x, y in dedup],
            "length_mil": round(ls.length, 3), "pad_refs": pad_refs,
        })

    # 2. Vias
    planned_via_geoms: list[tuple[str, Any]] = []
    for idx, via in enumerate(plan.vias):
        if not via.net or via.hole_mil <= 0.0 or via.dia_mil < via.hole_mil:
            conflicts.append(_mk_conflict("INVALID_VIA", via.net, 12, None, f"Via #{idx} requires non-empty 'net', hole_mil > 0, and dia_mil >= hole_mil."))
            continue
        vres = resolve_sketch_point(doc, via.at, expected_net=via.net, layer=12)
        if not vres["ok"]:
            conflicts.append(vres["error"])
            continue
        vx, vy = vres["xy"]
        vpos = [round(vx, 3), round(vy, 3)]
        vgeom = Point(vx, vy).buffer(max(via.dia_mil * 0.5, 1.0), quad_segs=10)

        if safe_board is not None and not safe_board.contains(vgeom):
            conflicts.append(_mk_conflict("OUTSIDE_BOARD_OUTLINE", via.net, 12, vpos, f"Via #{idx} on '{via.net}' at ({vx:.1f}, {vy:.1f}) is outside board outline."))
        for lid in copper_layers:
            ko = _via_keepout(lid)
            if not ko.is_empty and vgeom.intersects(ko):
                conflicts.append(_mk_conflict("KEEPOUT_VIOLATION", via.net, lid, vpos, f"Via #{idx} on '{via.net}' intersects PROHIBIT keepout on L{lid}."))
                break
        for pad in doc.pads.values():
            if not vgeom.intersects(pad_to_geometry(pad)):
                continue
            if pad.net_name.strip().upper() == via.net.strip().upper() and _is_thermal_pad(pad):
                continue
            conflicts.append(_mk_conflict("VIA_IN_PAD_COLLISION", via.net, pad.layer_id, vpos, f"Via #{idx} on '{via.net}' collides with non-thermal pad '{pad.id}' (pin={pad.num}, net='{pad.net_name}').", pad_id=pad.id, pad_net=pad.net_name))
            break
        for lid in copper_layers:
            foreign = _foreign_obs(via.net, lid, is_via=True)
            if not foreign.is_empty:
                dist = float(vgeom.distance(foreign))
                if dist < plan.clearance_mil - 1e-4:
                    np_a, _ = nearest_points(vgeom, foreign)
                    conflicts.append(_mk_conflict("FOREIGN_CLEARANCE_VIOLATION", via.net, lid, [round(np_a.x, 3), round(np_a.y, 3)], f"Via #{idx} on '{via.net}' violates L{lid} foreign clearance ({dist:.2f} < {plan.clearance_mil:.2f} mil).", clearance_mil=round(dist, 3), required_clearance_mil=round(plan.clearance_mil, 3)))
                    break
        for s_net, s_lid, s_clr, s_geom in planned_seg_geoms:
            if s_net.upper() != via.net.upper():
                req = max(plan.clearance_mil, s_clr)
                d_sv = float(vgeom.distance(s_geom))
                if d_sv < req - 1e-4:
                    conflicts.append(_mk_conflict("INTRA_PLAN_COLLISION", via.net, s_lid, vpos, f"Planned via '{via.net}' conflicts with planned L{s_lid} segment '{s_net}' ({d_sv:.2f} < {req:.2f} mil).", clearance_mil=round(d_sv, 3), required_clearance_mil=round(req, 3)))
        for p_net, p_geom in planned_via_geoms:
            if p_net.upper() != via.net.upper():
                d_vv = float(vgeom.distance(p_geom))
                if d_vv < plan.clearance_mil - 1e-4:
                    conflicts.append(_mk_conflict("INTRA_PLAN_COLLISION", via.net, 12, vpos, f"Planned via '{via.net}' conflicts with planned via '{p_net}' ({d_vv:.2f} < {plan.clearance_mil:.2f} mil).", clearance_mil=round(d_vv, 3), required_clearance_mil=round(plan.clearance_mil, 3)))

        planned_via_geoms.append((via.net, vgeom))
        planned_vias.append({"net": via.net, "x": round(vx, 4), "y": round(vy, 4), "hole_mil": round(via.hole_mil, 4), "dia_mil": round(via.dia_mil, 4), "via_type": via.via_type, "midtrace_reason": via.midtrace_reason, "pad_ref": via.pad_ref or (vres.get("ref") or "")})

    # 3. Fanout gate & optional conflict crops
    fanout_backend = "disabled"
    if plan.enforce_fanout_gate:
        f_conflicts, f_warnings, fanout_backend = _run_fanout_gate_checks(doc, planned_segments, planned_vias, plan.clearance_mil, remove_upper)
        conflicts.extend(f_conflicts)
        warnings.extend(f_warnings)

    conflict_crops: list[str] = []
    if render_conflict_crops and conflicts:
        cdir = Path(crop_output_dir) if crop_output_dir else (Path(tempfile.gettempdir()) / "rf_pilot_sketch_conflicts")
        for idx, cf in enumerate(conflicts[:8], start=1):
            cpath = _render_conflict_zoom_crop(doc, cf, cdir, idx)
            if cpath:
                cf["crop_path"] = cpath
                conflict_crops.append(cpath)

    return {
        "ok": len(conflicts) == 0, "conflicts": conflicts, "warnings": warnings,
        "planned_segments": planned_segments, "planned_vias": planned_vias,
        "remove_nets": list(plan.remove_nets), "fanout_gate_backend": fanout_backend,
        "conflict_crops": conflict_crops,
    }


# ---------------------------------------------------------------------------
# In-Memory Commit & Atomic Staged Disk Execution
# ---------------------------------------------------------------------------


def _miter_polyline_corners(
    doc: PcbDocument, coords: list[tuple[float, float]], net: str, layer: int, width: float, chamfer_mil: float, clearance_mil: float
) -> list[tuple[float, float]]:
    if len(coords) < 3 or chamfer_mil <= 0.5:
        return coords
    foreign, bpoly, req_d = _build_sketch_foreign_obstacles(doc, net, layer, set(), is_via_check=False), _board_bounds_polygon(doc), 0.5 * width + max(0.0, clearance_mil)
    out: list[tuple[float, float]] = [coords[0]]
    for i in range(1, len(coords) - 1):
        (ax, ay), (bx, by), (cx, cy) = out[-1], coords[i], coords[i + 1]
        l1, l2 = math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by)
        if l1 < 2.0 or l2 < 2.0:
            out.append((bx, by)); continue
        u1x, u1y, u2x, u2y = (bx - ax) / l1, (by - ay) / l1, (cx - bx) / l2, (cy - by) / l2
        ang = math.degrees(math.acos(max(-1.0, min(1.0, u1x * u2x + u1y * u2y))))
        if ang < 45.0 or ang > 165.0:
            out.append((bx, by)); continue
        trim = min(chamfer_mil, 0.35 * min(l1, l2))
        p_a, p_b = (round(bx - trim * u1x, 4), round(by - trim * u1y, 4)), (round(bx + trim * u2x, 4), round(by + trim * u2y, 4))
        ch_ls = LineString([p_a, p_b])
        safe = (bpoly is None or bpoly.is_empty or bpoly.contains(ch_ls)) and (foreign.is_empty or float(ch_ls.distance(foreign)) >= req_d - 0.05)
        out.extend([p_a, p_b] if safe else [(bx, by)])
    out.append(coords[-1])
    return out


def _commit_segment_to_doc_and_patcher(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, seg: dict[str, Any], warnings: list[str]
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    coords = [(float(p[0]), float(p[1])) for p in seg["coords"]]
    net, layer, width, style = str(seg["net"]), int(seg["layer"]), float(seg["width_mil"]), str(seg.get("corner_style") or "straight").lower()
    if hasattr(patcher, "_ensure_net_record"):
        patcher._ensure_net_record(net)

    if style == "arc" and len(coords) >= 3:
        try:
            from . import router_arc_tune as arc_mod  # type: ignore[attr-defined]
        except ImportError:
            arc_mod = None
        if arc_mod is not None and callable(getattr(arc_mod, "commit_arc_smoothed_route", None)):
            try:
                arc_res = arc_mod.commit_arc_smoothed_route(
                    doc, patcher, net, layer, coords, width,
                    radius_mil=float(seg.get("arc_radius_mil", 12.0)),
                    clearance_mil=float(seg.get("clearance_mil", 6.5)),
                )
                if isinstance(arc_res, dict) and (arc_res.get("segments") or arc_res.get("lines") or arc_res.get("arcs") or arc_res.get("line_ids") or arc_res.get("arc_ids")):
                    raw_lines, line_ids = list(arc_res.get("segments") or arc_res.get("lines") or []), list(arc_res.get("line_ids") or [])
                    raw_arcs, arc_ids = list(arc_res.get("arcs") or []), list(arc_res.get("arc_ids") or [])
                    return (
                        [{**dict(ln), **({"id": line_ids[i]} if i < len(line_ids) and "id" not in ln else {})} for i, ln in enumerate(raw_lines)],
                        [{**dict(ar), **({"id": arc_ids[i]} if i < len(arc_ids) and "id" not in ar else {})} for i, ar in enumerate(raw_arcs)],
                    )
            except (TypeError, ValueError, RuntimeError) as exc:
                warnings.append(f"ARC smoothing fallback to straight segments on '{net}': {exc}")
        else:
            warnings.append(f"router_arc_tune unavailable; committed straight segments for arc-styled route '{net}'.")
    elif style == "miter" and len(coords) >= 3:
        coords = _miter_polyline_corners(doc, coords, net, layer, width, float(seg.get("arc_radius_mil", 12.0)), float(seg.get("clearance_mil", 6.5)))

    committed: list[dict[str, Any]] = []
    for (x0, y0), (x1, y1) in zip(coords, coords[1:]):
        if math.hypot(x1 - x0, y1 - y0) > 1e-4:
            lid = patcher.add_line(net, layer, x0, y0, x1, y1, width)
            committed.append({"id": lid, "net": net, "layer": layer, "start_x": round(x0, 4), "start_y": round(y0, 4), "end_x": round(x1, 4), "end_y": round(y1, 4), "width_mil": round(width, 4)})
    return committed, []


def apply_declarative_plan_in_doc(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    declarative_plan: DeclarativeRoutingPlan | dict[str, Any],
    *,
    dry_run: bool = False,
    render_conflict_crops: bool = False,
    crop_output_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Validate and optionally commit a declarative routing plan into `(doc, patcher)`."""
    plan = coerce_declarative_plan(declarative_plan)
    val = validate_declarative_plan(doc, plan, render_conflict_crops=render_conflict_crops, crop_output_dir=crop_output_dir)
    warnings, conflicts = list(val["warnings"]), list(val["conflicts"])
    if dry_run or conflicts:
        return {
            "ok": len(conflicts) == 0, "dry_run": bool(dry_run), "modified": False,
            "rolled_back": bool(conflicts and not dry_run), "conflicts": conflicts, "warnings": warnings,
            "planned_segments": val["planned_segments"], "planned_vias": val["planned_vias"],
            "committed_segments": [], "committed_arcs": [], "committed_vias": [],
            "removed_primitives": {"lines": 0, "arcs": 0, "vias": 0},
            "fanout_gate_backend": val["fanout_gate_backend"], "conflict_crops": val["conflict_crops"],
        }

    remove_upper = {n.strip().upper() for n in plan.remove_nets if n.strip()}
    rm_counts = {"lines": 0, "arcs": 0, "vias": 0}
    if remove_upper:
        for key, coll, del_fn in (("lines", doc.lines, patcher.delete_line), ("arcs", doc.arcs, patcher.delete_arc), ("vias", doc.vias, patcher.delete_via)):
            for obj in list(coll.values()):
                if (not obj.locked) and obj.net_name.strip().upper() in remove_upper:
                    del_fn(obj.id)
                    coll.pop(obj.id, None)
                    rm_counts[key] += 1

    committed_segs: list[dict[str, Any]] = []
    committed_arcs: list[dict[str, Any]] = []
    for seg in val["planned_segments"]:
        s_out, a_out = _commit_segment_to_doc_and_patcher(doc, patcher, seg, warnings)
        committed_segs.extend(s_out)
        committed_arcs.extend(a_out)

    committed_vias = [
        {"id": patcher.add_via(v["x"], v["y"], net_name=v["net"], hole_diameter=v["hole_mil"], via_diameter=v["dia_mil"], via_type=v.get("via_type", "NORMAL")), "net": v["net"], "x": v["x"], "y": v["y"], "hole_mil": v["hole_mil"], "dia_mil": v["dia_mil"], "midtrace_reason": v.get("midtrace_reason", "")}
        for v in val["planned_vias"]
    ]
    return {
        "ok": True, "dry_run": False, "modified": True, "rolled_back": False, "conflicts": [], "warnings": warnings,
        "planned_segments": val["planned_segments"], "planned_vias": val["planned_vias"],
        "committed_segments": committed_segs, "committed_arcs": committed_arcs, "committed_vias": committed_vias,
        "removed_primitives": rm_counts, "fanout_gate_backend": val["fanout_gate_backend"], "conflict_crops": [],
    }


def _atomic_replace_file(src_file: Path, dst_file: Path) -> None:
    dst_file.parent.mkdir(parents=True, exist_ok=True)
    tmp_dst = dst_file.parent / f".{dst_file.name}.rfpilot_tmp"
    shutil.copy2(src_file, tmp_dst)
    os.replace(tmp_dst, dst_file)


def execute_declarative_plan(
    project_path: str | Path,
    declarative_plan: DeclarativeRoutingPlan | dict[str, Any],
    *,
    output_dir: str | Path | None = None,
    confirmed: bool = False,
    dry_run: bool = False,
    render_conflict_crops: bool = False,
) -> dict[str, Any]:
    """Execute a declarative routing sketch atomically with HITL gate & pad-net blast-radius guard."""
    epcb2_path, _ = _resolve_epcb2_path(project_path)
    plan = coerce_declarative_plan(declarative_plan)
    src_doc = parse_epcb2(epcb2_path)

    if (not confirmed) or dry_run:
        val = validate_declarative_plan(src_doc, plan, render_conflict_crops=render_conflict_crops)
        return {
            "ok": val["ok"], "status": "DRY_RUN" if dry_run else ("CONFIRMATION_REQUIRED" if val["ok"] else "VALIDATION_FAILED"),
            "dry_run": True, "applied": False, "modified": False, "rolled_back": False,
            "needs_confirmation": (not dry_run) and val["ok"], "source_epcb2": str(epcb2_path),
            "conflicts": val["conflicts"], "warnings": val["warnings"],
            "planned_segments": val["planned_segments"], "planned_vias": val["planned_vias"],
            "removed_nets": val["remove_nets"], "fanout_gate_backend": val["fanout_gate_backend"],
            "conflict_crops": val["conflict_crops"],
            "summary": {"planned_segment_count": len(val["planned_segments"]), "planned_via_count": len(val["planned_vias"]), "conflict_count": len(val["conflicts"]), "warning_count": len(val["warnings"])},
        }

    is_zip_archive = epcb2_path.suffix.lower() == ".epro2" or (epcb2_path.is_file() and zipfile.is_zipfile(epcb2_path))
    is_archive_src = is_zip_archive or epcb2_path.suffix.lower() == ".epru"
    if is_archive_src and output_dir is None:
        raise ValueError(
            f"Refusing to overwrite binary archive '{epcb2_path.name}' in-place; pass an explicit isolated output_dir."
        )
    is_pcb_subdir = epcb2_path.parent.name.lower() == "pcb"
    src_proj_root = epcb2_path.parent.parent if is_pcb_subdir else epcb2_path.parent
    if output_dir is not None:
        dest_res = Path(output_dir).resolve()
        if epcb2_path.resolve().is_relative_to(dest_res) and (is_archive_src or dest_res != src_proj_root.resolve()):
            raise ValueError(
                f"Refusing destructive output_dir '{output_dir}' containing source '{epcb2_path.name}'; pass an isolated subdirectory."
            )

    before_snap = snapshot_pad_nets(src_doc)
    staging_root = Path(tempfile.mkdtemp(prefix="rf_pilot_sketch_stage_"))
    try:
        staged_in = staging_root / "in_proj"
        if is_zip_archive:
            staged_in.mkdir(parents=True, exist_ok=True)
            # Materialize decoded PCB text lines (plus any zip companion library/schematic entries) into staged_in
            # so SafeEpcb2Patcher patches plain-text V3 records and never writes raw binary bytes or touches source .epro2.
            pcb_lines = _read_pcb_source_lines(epcb2_path)
            staged_epcb2 = staged_in / f"{epcb2_path.stem}.epcb2"
            staged_epcb2.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
            with zipfile.ZipFile(epcb2_path, "r") as zf:
                for member in sorted(zf.namelist()):
                    mlow = member.lower()
                    if mlow.endswith((".elib2", ".efoo2", ".edev2", ".esym2", ".esch2")):
                        mname = Path(member).name
                        if mname and not (staged_in / mname).exists():
                            (staged_in / mname).write_bytes(zf.read(member))
        elif is_pcb_subdir:
            shutil.copytree(src_proj_root, staged_in)
            staged_epcb2 = staged_in / "pcb" / epcb2_path.name
        else:
            staged_in.mkdir(parents=True, exist_ok=True)
            staged_epcb2 = staged_in / epcb2_path.name
            shutil.copy2(epcb2_path, staged_epcb2)
            for sib in sorted(epcb2_path.parent.iterdir()):
                if sib.is_file() and sib.suffix.lower() in _SIBLING_PROJ_EXTS and sib.resolve() != epcb2_path.resolve():
                    shutil.copy2(sib, staged_in / sib.name)

        staged_doc = parse_epcb2(staged_epcb2)
        staged_patcher = SafeEpcb2Patcher(staged_doc)
        apply_res = apply_declarative_plan_in_doc(staged_doc, staged_patcher, plan, dry_run=False, render_conflict_crops=render_conflict_crops)
        if not apply_res["ok"]:
            return {
                "ok": False, "status": "ABORTED_CONFLICTS", "dry_run": False, "applied": False, "modified": False, "rolled_back": True,
                "source_epcb2": str(epcb2_path), "conflicts": apply_res["conflicts"], "warnings": apply_res["warnings"],
                "planned_segments": apply_res["planned_segments"], "planned_vias": apply_res["planned_vias"], "conflict_crops": apply_res["conflict_crops"],
                "summary": {"planned_segment_count": len(apply_res["planned_segments"]), "planned_via_count": len(apply_res["planned_vias"]), "conflict_count": len(apply_res["conflicts"])},
            }

        staged_out = staging_root / "out_proj"
        written_epcb2 = staged_patcher.write_to_project(staged_out)
        blast = verify_pad_net_blast_radius(before_snap, snapshot_pad_nets(parse_epcb2(written_epcb2)), allow_new_designators=False)
        if not blast["passed"]:
            return {
                "ok": False, "status": "ABORTED_BLAST_RADIUS", "dry_run": False, "applied": False, "modified": False, "rolled_back": True,
                "source_epcb2": str(epcb2_path),
                "conflicts": [_mk_conflict("BLAST_RADIUS_VIOLATION", "", None, None, blast["summary"], unauthorized_drifts=blast["unauthorized_drifts"])],
                "warnings": apply_res["warnings"], "planned_segments": apply_res["planned_segments"], "planned_vias": apply_res["planned_vias"],
                "blast_radius": blast, "summary": {"unauthorized_drift_count": blast["unauthorized_drift_count"]},
            }

        if output_dir is not None and (is_archive_src or Path(output_dir).resolve() != src_proj_root.resolve()):
            dest_root = Path(output_dir)
            tmp_dest = dest_root.parent / f"_{dest_root.name}_rfpilot_commit_tmp"
            dest_root.parent.mkdir(parents=True, exist_ok=True)
            if tmp_dest.exists():
                shutil.rmtree(tmp_dest)
            shutil.copytree(staged_out, tmp_dest)
            if dest_root.exists():
                shutil.rmtree(dest_root)
            shutil.move(str(tmp_dest), str(dest_root))
            try:
                rel_epcb = written_epcb2.relative_to(staged_out)
                final_epcb2 = dest_root / rel_epcb
            except ValueError:
                final_epcb2 = dest_root / written_epcb2.name
            final_proj_dir = dest_root
        else:
            if is_archive_src:
                raise ValueError(f"Refusing to overwrite binary archive '{epcb2_path.name}' in-place.")
            _atomic_replace_file(written_epcb2, epcb2_path)
            final_epcb2, final_proj_dir = epcb2_path, src_proj_root

        return {
            "ok": True, "status": "APPLIED", "dry_run": False, "applied": True, "modified": True, "rolled_back": False,
            "source_epcb2": str(epcb2_path), "output_epcb2": str(final_epcb2), "output_project_dir": str(final_proj_dir),
            "conflicts": [], "warnings": apply_res["warnings"],
            "planned_segments": apply_res["planned_segments"], "planned_vias": apply_res["planned_vias"],
            "committed_segments": apply_res["committed_segments"], "committed_arcs": apply_res["committed_arcs"],
            "committed_vias": apply_res["committed_vias"], "removed_primitives": apply_res["removed_primitives"],
            "blast_radius": blast, "fanout_gate_backend": apply_res["fanout_gate_backend"],
            "summary": {
                "committed_segment_count": len(apply_res["committed_segments"]),
                "committed_arc_count": len(apply_res["committed_arcs"]),
                "committed_via_count": len(apply_res["committed_vias"]),
                "removed_primitives": apply_res["removed_primitives"],
                "unauthorized_drift_count": blast["unauthorized_drift_count"],
                "warning_count": len(apply_res["warnings"]),
            },
        }
    finally:
        try:
            shutil.rmtree(staging_root)
        except OSError:  # cleanup: best-effort staging dir teardown
            pass
