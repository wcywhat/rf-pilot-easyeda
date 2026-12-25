"""Publication-grade Before/After Dual-Pane SVG Visual HTML Reports for:
1. Universal Sub-Circuit Expansion & 81-Rule Self-Healing Gate (`render_subcircuit_expansion_html`)
2. Bidirectional Power Topology Swap & Hot-Loop Verification (`render_power_swap_svg_html`)

Zero external JS/CSS dependencies, crisp vector SVG aligned 1:1 across Before/After panes,
dark-slate engineering theme (`#020617` / `#0f172a`), and zero raw JSON `<pre>` dumps.
"""

from __future__ import annotations

import html
import math
import re
from typing import Any

from shapely.geometry import Polygon

from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_any_ground_geometry,
    parse_complex_polygon,
)
from rf_pilot.eprj3.parser import ComponentPrimitive, LinePrimitive, PadPrimitive, PcbDocument, pad_belongs_to_comp_id

_SW_NET_RE = re.compile(r"^(?:.*_)?(SW|LX|PH|PHASE)\d*$", re.IGNORECASE)
_FB_NET_RE = re.compile(r"^(?:.*_)?(FB|VFB|ADJ)\d*$", re.IGNORECASE)


# ---------------------------------------------------------------------------
# Shared Geometry, Diff & SVG Rendering Primitives
# ---------------------------------------------------------------------------
def _poly_to_svg_paths(geom: object, transform) -> list[str]:
    paths: list[str] = []
    if geom is None or getattr(geom, "is_empty", True):
        return paths
    polys: list[Polygon] = []
    if isinstance(geom, Polygon):
        polys = [geom]
    elif hasattr(geom, "geoms"):
        polys = [g for g in geom.geoms if isinstance(g, Polygon)]
    for poly in polys:
        pts = [transform(x, y) for x, y in poly.exterior.coords]
        if len(pts) < 2:
            continue
        d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts) + " Z"
        for interior in poly.interiors:
            hpts = [transform(x, y) for x, y in interior.coords]
            if len(hpts) >= 2:
                d += " M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in hpts) + " Z"
        paths.append(d)
    return paths


def _make_unified_viewport(
    docs: list[PcbDocument],
    svg_w: float = 560.0,
    svg_h: float = 400.0,
    margin_mil: float = 65.0,
):
    """Compute a shared mil -> SVG transform across both Before & After PCBs for 1:1 visual alignment."""
    all_x: list[float] = []
    all_y: list[float] = []
    for doc in docs:
        for ln in list(doc.board_outline) + list(doc.lines.values()):
            all_x.extend([ln.start_x, ln.end_x])
            all_y.extend([ln.start_y, ln.end_y])
        for arc in doc.arcs.values():
            all_x.extend([arc.start_x, arc.end_x])
            all_y.extend([arc.start_y, arc.end_y])
        for pad in doc.pads.values():
            all_x.append(pad.center_x)
            all_y.append(pad.center_y)
        for v in doc.vias.values():
            all_x.append(v.center_x)
            all_y.append(v.center_y)
        for c in doc.components.values():
            all_x.append(c.x)
            all_y.append(c.y)
        for rg in doc.regions.values():
            rp = parse_complex_polygon(rg.path)
            if rp is not None and not rp.is_empty:
                rx0, ry0, rx1, ry1 = rp.bounds
                all_x.extend([rx0, rx1])
                all_y.extend([ry0, ry1])

    if not all_x:
        all_x, all_y = [0.0, 1200.0], [0.0, 800.0]

    min_x, max_x = min(all_x) - margin_mil, max(all_x) + margin_mil
    min_y, max_y = min(all_y) - margin_mil, max(all_y) + margin_mil
    w_mil = max(max_x - min_x, 120.0)
    h_mil = max(max_y - min_y, 120.0)

    scale = min((svg_w - 32.0) / w_mil, (svg_h - 32.0) / h_mil)
    pad_x = (svg_w - w_mil * scale) / 2.0
    pad_y = (svg_h - h_mil * scale) / 2.0

    def tx(x: float, y: float) -> tuple[float, float]:
        sx = pad_x + (x - min_x) * scale
        sy = svg_h - (pad_y + (y - min_y) * scale)
        return sx, sy

    return tx, scale


def _component_pad_map(doc: PcbDocument) -> dict[str, list[PadPrimitive]]:
    """Fast component -> pads grouping matching EasyEDA V3 pad ID prefix convention."""
    comp_ids_desc = sorted(doc.components.keys(), key=len, reverse=True)
    out: dict[str, list[PadPrimitive]] = {cid: [] for cid in doc.components}
    for pad in doc.pads.values():
        matched = False
        for cid in comp_ids_desc:
            if pad_belongs_to_comp_id(pad.id, cid):
                out[cid].append(pad)
                matched = True
                break
        if not matched:
            parent = str(pad.raw.get("parentId") or pad.raw.get("componentId") or "")
            if parent in out:
                out[parent].append(pad)
    return out


def _component_bbox_mil(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    pads: list[PadPrimitive],
) -> tuple[float, float, float, float]:
    """Return `(x0, y0, x1, y1)` bounding box in mil around a component's pads or body."""
    if pads:
        xs: list[float] = []
        ys: list[float] = []
        for p in pads:
            dp = p.default_pad if isinstance(p.default_pad, dict) else {}
            pw = max(12.0, float(dp.get("width", 22.0) or 22.0))
            ph = max(12.0, float(dp.get("height", 22.0) or 22.0))
            half = 0.5 * max(pw, ph) + 8.0
            xs.extend([p.center_x - half, p.center_x + half])
            ys.extend([p.center_y - half, p.center_y + half])
        return (min(xs), min(ys), max(xs), max(ys))
    return (comp.x - 28.0, comp.y - 22.0, comp.x + 28.0, comp.y + 22.0)


def _line_signature(ln: LinePrimitive) -> tuple[int, str, float, float, float, float, float]:
    p1 = (round(ln.start_x, 1), round(ln.start_y, 1))
    p2 = (round(ln.end_x, 1), round(ln.end_y, 1))
    a, b = (p1, p2) if p1 <= p2 else (p2, p1)
    return (ln.layer_id, ln.net_name.strip().upper(), a[0], a[1], b[0], b[1], round(ln.width, 1))


def _diff_new_line_ids(before_doc: PcbDocument, after_doc: PcbDocument) -> set[str]:
    before_sigs = {_line_signature(ln) for ln in before_doc.lines.values()}
    new_ids: set[str] = set()
    for lid, ln in after_doc.lines.items():
        if lid not in before_doc.lines and _line_signature(ln) not in before_sigs:
            new_ids.add(lid)
        elif lid in before_doc.lines:
            b = before_doc.lines[lid]
            if (
                abs(b.start_x - ln.start_x) > 0.5
                or abs(b.start_y - ln.start_y) > 0.5
                or abs(b.end_x - ln.end_x) > 0.5
                or abs(b.end_y - ln.end_y) > 0.5
            ):
                new_ids.add(lid)
    return new_ids


def _diff_new_via_ids(before_doc: PcbDocument, after_doc: PcbDocument) -> set[str]:
    before_pts = {(round(v.center_x, 1), round(v.center_y, 1)) for v in before_doc.vias.values()}
    return {
        vid
        for vid, v in after_doc.vias.items()
        if vid not in before_doc.vias and (round(v.center_x, 1), round(v.center_y, 1)) not in before_pts
    }


def _diff_component_designators(before_doc: PcbDocument, after_doc: PcbDocument) -> tuple[set[str], set[str]]:
    """Return `(added_designators_upper, removed_designators_upper)` between Before & After PCBs."""
    b_map = {(c.designator or c.id).strip().upper(): c for c in before_doc.components.values()}
    a_map = {(c.designator or c.id).strip().upper(): c for c in after_doc.components.values()}
    added = set(a_map.keys()) - set(b_map.keys())
    removed = set(b_map.keys()) - set(a_map.keys())
    # Also detect replaced components reusing the same designator (e.g. U2 LDO -> U2 Buck with new ID or package!)
    for des_u in set(a_map.keys()) & set(b_map.keys()):
        bc, ac = b_map[des_u], a_map[des_u]
        if bc.id != ac.id or str(bc.attrs.get("Value") or "") != str(ac.attrs.get("Value") or ""):
            if bc.id != ac.id:
                added.add(des_u)
                removed.add(des_u)
    return added, removed


def _render_pcb_pane_svg(
    doc: PcbDocument,
    *,
    pane_id: str,
    pane_title: str,
    pane_subtitle: str,
    tx,
    scale: float,
    svg_w: float = 560.0,
    svg_h: float = 400.0,
    highlight_added_des: dict[str, str] | None = None,
    highlight_removed_des: set[str] | None = None,
    highlight_new_line_ids: set[str] | None = None,
    highlight_new_via_ids: set[str] | None = None,
    highlight_sw_nets: set[str] | None = None,
    highlight_fb_nets: set[str] | None = None,
) -> str:
    """Render one crisp vector PCB SVG card inside a Before/After dual-pane canvas."""
    added_styles = {k.upper(): v for k, v in (highlight_added_des or {}).items()}
    removed_set = {k.upper() for k in (highlight_removed_des or set())}
    new_line_ids = highlight_new_line_ids or set()
    new_via_ids = highlight_new_via_ids or set()
    sw_nets_u = {n.strip().upper() for n in (highlight_sw_nets or set()) if n}
    fb_nets_u = {n.strip().upper() for n in (highlight_fb_nets or set()) if n}

    els: list[str] = []

    # 1) Reference copper pours (subtle emerald for GND, deep indigo for inner power)
    cu_layers = doc.copper_layer_ids()
    inner_layers = [l for l in cu_layers if l not in (1, 2)]
    pour_layers = inner_layers[:2] if inner_layers else cu_layers[:2]
    for idx_l, lid in enumerate(pour_layers):
        gnd_poly = build_layer_any_ground_geometry(doc, lid)
        fill_c = "#0f3d2e" if idx_l == 0 else "#172554"
        stroke_c = "#14532d" if idx_l == 0 else "#1e3a8a"
        for d in _poly_to_svg_paths(gnd_poly, tx):
            els.append(
                f'<path d="{d}" fill="{fill_c}" fill-opacity="0.38" fill-rule="evenodd" '
                f'stroke="{stroke_c}" stroke-width="0.8"/>'
            )

    # 2) Board outline
    if doc.board_outline:
        for ln in doc.board_outline:
            x1, y1 = tx(ln.start_x, ln.start_y)
            x2, y2 = tx(ln.end_x, ln.end_y)
            els.append(
                f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                f'stroke="#eab308" stroke-width="1.8" stroke-linecap="round"/>'
            )

    # 3) PROHIBIT keepout regions (crisp red diagonal hatching + dashed border)
    hatch_id = f"keepoutHatch_{pane_id}"
    for rg in doc.regions.values():
        if not (rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT"):
            continue
        rg_poly = parse_complex_polygon(rg.path)
        for d in _poly_to_svg_paths(rg_poly, tx):
            tip = html.escape(rg.name or f"PROHIBIT L{rg.layer_id}")
            els.append(
                f'<path d="{d}" fill="url(#{hatch_id})" stroke="#ef4444" stroke-width="1.5" '
                f'stroke-dasharray="5 3"><title>Keepout: {tip}</title></path>'
            )
            if rg_poly is not None and not rg_poly.is_empty:
                rc = rg_poly.centroid
                rx, ry = tx(rc.x, rc.y)
                els.append(
                    f'<text x="{rx:.1f}" y="{ry + 3:.1f}" fill="#fca5a5" font-size="8.5" font-weight="700" '
                    f'text-anchor="middle" opacity="0.9">PROHIBIT</text>'
                )

    # 4) Existing (non-highlighted) copper traces & arcs
    for arc in doc.arcs.values():
        ls = arc_to_linestring(arc)
        pts = " ".join(f"{tx(px, py)[0]:.1f},{tx(px, py)[1]:.1f}" for px, py in ls.coords)
        sw = max(min(arc.width * scale, 4.5), 1.1)
        color = "#475569" if arc.layer_id == 1 else "#334155"
        els.append(f'<polyline fill="none" stroke="{color}" stroke-width="{sw:.1f}" opacity="0.65" points="{pts}"/>')

    highlighted_lines: list[tuple[LinePrimitive, str]] = []
    for ln in doc.lines.values():
        net_u = ln.net_name.strip().upper()
        is_sw = bool(sw_nets_u and net_u in sw_nets_u)
        is_fb = bool(fb_nets_u and net_u in fb_nets_u)
        is_new = ln.id in new_line_ids
        if is_sw:
            highlighted_lines.append((ln, "sw"))
            continue
        if is_fb and is_new:
            highlighted_lines.append((ln, "fb"))
            continue
        if is_new:
            highlighted_lines.append((ln, "new"))
            continue
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        sw = max(min(ln.width * scale, 4.2), 1.0)
        color = "#64748b" if ln.layer_id == 1 else ("#3b82f6" if ln.layer_id == 2 else "#6366f1")
        els.append(
            f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
            f'stroke="{color}" stroke-width="{sw:.1f}" stroke-linecap="round" opacity="0.48">'
            f'<title>{html.escape(ln.net_name or "UNNET")} (L{ln.layer_id}, W={ln.width:.1f}mil)</title></line>'
        )

    # 5) Pads (draw before highlighted traces so new copper & SW loops pop clearly)
    for pad in doc.pads.values():
        cx, cy = tx(pad.center_x, pad.center_y)
        dp = pad.default_pad if isinstance(pad.default_pad, dict) else {}
        pw = max(3.6, min(11.0, float(dp.get("width", 22.0) or 22.0) * scale))
        ph = max(3.6, min(11.0, float(dp.get("height", 22.0) or 22.0) * scale))
        fill_p = "#eab308" if pad.layer_id in (1, 12) else "#60a5fa"
        els.append(
            f'<rect x="{cx - pw / 2:.1f}" y="{cy - ph / 2:.1f}" width="{pw:.1f}" height="{ph:.1f}" rx="1.2" '
            f'fill="{fill_p}" fill-opacity="0.72" stroke="#0f172a" stroke-width="0.4">'
            f'<title>Pad {html.escape(str(pad.num))}: {html.escape(pad.net_name or "NC")}</title></rect>'
        )

    # 6) Highlighted newly added copper tracks (amber L1 / cyan L2), FB tracks, and single-layer SW hot-node (magenta/gold!)
    glow_cyan_id = f"glowCyan_{pane_id}"
    glow_sw_id = f"glowSw_{pane_id}"
    sw_label_pt: tuple[float, float] | None = None
    # Draw regular new lines first, then FB, then SW on top
    priority_order = {"new": 0, "fb": 1, "sw": 2}
    highlighted_lines.sort(key=lambda it: (priority_order[it[1]], 0 if it[0].layer_id == 2 else 1))
    for ln, kind in highlighted_lines:
        x1, y1 = tx(ln.start_x, ln.start_y)
        x2, y2 = tx(ln.end_x, ln.end_y)
        sw = max(min(ln.width * scale, 6.5), 2.3)
        if kind == "sw":
            sw_halo = sw + 3.2
            els.append(
                f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                f'stroke="#fbbf24" stroke-width="{sw_halo:.1f}" stroke-linecap="round" opacity="0.55" '
                f'filter="url(#{glow_sw_id})"/>'
            )
            els.append(
                f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                f'stroke="#e879f9" stroke-width="{max(sw, 3.0):.1f}" stroke-linecap="round">'
                f'<title>SW Hot Node: {html.escape(ln.net_name)} (L{ln.layer_id}, W={ln.width:.1f}mil)</title></line>'
            )
            if sw_label_pt is None:
                sw_label_pt = (0.5 * (x1 + x2), 0.5 * (y1 + y2))
        elif kind == "fb":
            els.append(
                f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                f'stroke="#34d399" stroke-width="{max(sw, 2.4):.1f}" stroke-linecap="round">'
                f'<title>FB Sense: {html.escape(ln.net_name)} (L{ln.layer_id}, W={ln.width:.1f}mil)</title></line>'
            )
        else:
            stroke = "#f59e0b" if ln.layer_id == 1 else "#22d3ee"
            dash = ' stroke-dasharray="4 2"' if ln.layer_id != 1 else ""
            els.append(
                f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                f'stroke="{stroke}" stroke-width="{sw:.1f}" stroke-linecap="round"{dash} '
                f'filter="url(#{glow_cyan_id})">'
                f'<title>New Track: {html.escape(ln.net_name)} (L{ln.layer_id}, W={ln.width:.1f}mil)</title></line>'
            )

    if sw_label_pt is not None:
        sx, sy = sw_label_pt
        els.append(
            f'<rect x="{sx - 23:.1f}" y="{sy - 16:.1f}" width="46" height="13" rx="3" '
            f'fill="#701a75" stroke="#f0abfc" stroke-width="0.9"/>'
            f'<text x="{sx:.1f}" y="{sy - 6.8:.1f}" fill="#fdf4ff" font-size="8.5" font-weight="700" '
            f'text-anchor="middle">SW (L1)</text>'
        )

    # 7) Vias (new vias ringed in crisp emerald/cyan)
    for vid, v in doc.vias.items():
        cx, cy = tx(v.center_x, v.center_y)
        r_out = max(min(v.via_diameter / 2.0 * scale, 4.8), 2.4)
        r_in = max(r_out * 0.45, 1.0)
        is_new = vid in new_via_ids
        if is_new:
            els.append(
                f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_out + 2.8:.1f}" fill="none" '
                f'stroke="#34d399" stroke-width="1.3" opacity="0.9"/>'
            )
        ring = "#34d399" if is_new else ("#a3e635" if v.is_stitching else "#94a3b8")
        els.append(
            f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_out:.1f}" fill="{ring}" stroke="#0b1120" stroke-width="0.5">'
            f'<title>Via {html.escape(v.net_name or "UNNET")} ({v.via_type})</title></circle>'
            f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r_in:.1f}" fill="#0b1120"/>'
        )

    # 8) Component envelopes & designator callouts (removed dashed red, added glowing cyan/emerald/amber!)
    comp_pads = _component_pad_map(doc)
    role_palette: dict[str, tuple[str, str, str]] = {
        "cyan": ("#22d3ee", "#06b6d4", "#083344"),
        "emerald": ("#34d399", "#10b981", "#064e3b"),
        "amber": ("#fbbf24", "#f59e0b", "#451a03"),
        "magenta": ("#f472b6", "#ec4899", "#500724"),
    }

    for cid, comp in doc.components.items():
        des = (comp.designator or cid[:6]).strip()
        des_u = des.upper()
        x0, y0, x1, y1 = _component_bbox_mil(doc, comp, comp_pads.get(cid, []))
        sx0, sy_bot = tx(x0, y0)
        sx1, sy_top = tx(x1, y1)
        rx = min(sx0, sx1)
        ry = min(sy_top, sy_bot)
        rw = max(abs(sx1 - sx0), 14.0)
        rh = max(abs(sy_bot - sy_top), 12.0)
        cx, cy = rx + rw / 2.0, ry + rh / 2.0
        val_txt = str(comp.attrs.get("Value") or comp.attrs.get("Name") or "")
        pkg_txt = str(comp.attrs.get("Supplier Footprint") or comp.attrs.get("Footprint") or "")
        lcsc_txt = str(comp.attrs.get("Supplier Part") or "")
        tip = html.escape(f"{des} | {val_txt} | {pkg_txt} | {lcsc_txt}".strip(" |"))

        if des_u in removed_set:
            els.append(
                f'<rect x="{rx - 2:.1f}" y="{ry - 2:.1f}" width="{rw + 4:.1f}" height="{rh + 4:.1f}" rx="4" '
                f'fill="#7f1d1d" fill-opacity="0.32" stroke="#ef4444" stroke-width="1.8" stroke-dasharray="5 3">'
                f'<title>Removed: {tip}</title></rect>'
            )
            pill_w = max(24.0, len(des) * 6.5 + 8.0)
            els.append(
                f'<rect x="{cx - pill_w / 2:.1f}" y="{ry - 15:.1f}" width="{pill_w:.1f}" height="13" rx="3" '
                f'fill="#7f1d1d" stroke="#f87171" stroke-width="0.9"/>'
                f'<text x="{cx:.1f}" y="{ry - 5.8:.1f}" fill="#fee2e2" font-size="8.5" font-weight="700" '
                f'text-anchor="middle">{html.escape(des)}</text>'
            )
        elif des_u in added_styles:
            color_key = added_styles[des_u]
            stroke_c, fill_c, pill_bg = role_palette.get(color_key, role_palette["cyan"])
            els.append(
                f'<rect x="{rx - 2.5:.1f}" y="{ry - 2.5:.1f}" width="{rw + 5:.1f}" height="{rh + 5:.1f}" rx="4" '
                f'fill="{fill_c}" fill-opacity="0.22" stroke="{stroke_c}" stroke-width="2.0" '
                f'filter="url(#{glow_cyan_id})"><title>Added: {tip}</title></rect>'
            )
            pill_w = max(24.0, len(des) * 6.5 + 8.0)
            els.append(
                f'<rect x="{cx - pill_w / 2:.1f}" y="{ry - 16:.1f}" width="{pill_w:.1f}" height="13.5" rx="3" '
                f'fill="{pill_bg}" stroke="{stroke_c}" stroke-width="1.0"/>'
                f'<text x="{cx:.1f}" y="{ry - 6.5:.1f}" fill="#f8fafc" font-size="8.5" font-weight="700" '
                f'text-anchor="middle">{html.escape(des)}</text>'
            )
        else:
            els.append(
                f'<rect x="{rx:.1f}" y="{ry:.1f}" width="{rw:.1f}" height="{rh:.1f}" rx="2" '
                f'fill="none" stroke="#334155" stroke-width="0.8" opacity="0.75">'
                f'<title>{tip}</title></rect>'
            )
            els.append(
                f'<text x="{cx:.1f}" y="{ry - 3:.1f}" fill="#94a3b8" font-size="8.5" font-weight="600" '
                f'text-anchor="middle">{html.escape(des)}</text>'
            )

    return f"""
    <div class="svg-card">
      <div class="svg-hdr">
        <span class="svg-title">{html.escape(pane_title)}</span>
        <span class="svg-sub">{html.escape(pane_subtitle)}</span>
      </div>
      <svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" class="pcb-svg" role="img" aria-label="{html.escape(pane_title)}">
        <defs>
          <pattern id="{hatch_id}" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
            <line x1="0" y1="0" x2="0" y2="8" stroke="#ef4444" stroke-width="1.5" opacity="0.6"/>
          </pattern>
          <filter id="{glow_cyan_id}" x="-20%" y="-20%" width="140%" height="140%">
            <feGaussianBlur stdDeviation="1.4" result="blur"/>
            <feMerge><feMergeNode in="blur"/><feMergeNode in="SourceGraphic"/></feMerge>
          </filter>
          <filter id="{glow_sw_id}" x="-25%" y="-25%" width="150%" height="150%">
            <feGaussianBlur stdDeviation="2.0" result="blur"/>
            <feMerge><feMergeNode in="blur"/><feMergeNode in="SourceGraphic"/></feMerge>
          </filter>
        </defs>
        <rect width="100%" height="100%" fill="#0b1120" rx="8"/>
        {''.join(els)}
      </svg>
    </div>
    """


# ---------------------------------------------------------------------------
# Shared HTML Sections (Styles, Badges, Self-Heal Timeline, Remaining Findings)
# ---------------------------------------------------------------------------
_SHARED_CSS = """
  * { box-sizing: border-box; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif;
    background: #020617;
    color: #e2e8f0;
    margin: 0;
    padding: 24px;
    line-height: 1.5;
  }
  .container { max-width: 1260px; margin: 0 auto; }
  .hero {
    display: flex;
    justify-content: space-between;
    align-items: flex-start;
    gap: 16px;
    flex-wrap: wrap;
    margin-bottom: 14px;
  }
  h1 { margin: 0 0 6px 0; font-size: 24px; color: #38bdf8; letter-spacing: -0.01em; }
  .meta { color: #94a3b8; font-size: 13px; line-height: 1.7; }
  .meta code, td code, li code, p code {
    background: #1e293b;
    padding: 1px 6px;
    border-radius: 4px;
    color: #7dd3fc;
    font-family: Consolas, "JetBrains Mono", monospace;
    font-size: 12px;
  }
  .kpi-grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(185px, 1fr));
    gap: 12px;
    margin: 16px 0 18px 0;
  }
  .kpi {
    background: #0f172a;
    border: 1px solid #1e293b;
    border-radius: 12px;
    padding: 13px 15px;
    position: relative;
    overflow: hidden;
  }
  .kpi::before {
    content: "";
    position: absolute;
    left: 0; top: 0; bottom: 0;
    width: 3px;
    background: #38bdf8;
  }
  .kpi-ok::before { background: #22c55e; }
  .kpi-warn::before { background: #f59e0b; }
  .kpi-bad::before { background: #ef4444; }
  .kpi-magenta::before { background: #e879f9; }
  .kpi-label { color: #94a3b8; font-size: 12px; font-weight: 600; }
  .kpi-val { font-size: 21px; font-weight: 700; margin-top: 4px; color: #f8fafc; }
  .kpi-sub { font-size: 11.5px; color: #94a3b8; margin-top: 4px; }
  .grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-bottom: 16px; }
  @media (max-width: 920px) { .grid2 { grid-template-columns: 1fr; } }
  .svg-card, .card {
    background: #0f172a;
    border: 1px solid #1e293b;
    border-radius: 12px;
    padding: 15px;
    margin-bottom: 16px;
  }
  .svg-hdr { display: flex; justify-content: space-between; align-items: baseline; gap: 10px; margin-bottom: 9px; flex-wrap: wrap; }
  .svg-title, .card-title { font-weight: 700; font-size: 15px; color: #f8fafc; }
  .card-title { margin-bottom: 10px; display: flex; align-items: center; justify-content: space-between; gap: 8px; flex-wrap: wrap; }
  .svg-sub { font-size: 12px; color: #94a3b8; }
  .pcb-svg { width: 100%; height: auto; display: block; border: 1px solid #1e293b; border-radius: 8px; }
  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 14px;
    align-items: center;
    background: #0f172a;
    border: 1px solid #1e293b;
    border-radius: 10px;
    padding: 10px 14px;
    margin: -4px 0 18px 0;
    font-size: 12px;
    color: #cbd5e1;
  }
  .lg-item { display: inline-flex; align-items: center; gap: 6px; }
  .sw-box { width: 12px; height: 12px; border-radius: 3px; display: inline-block; }
  .sw-line { width: 16px; height: 3px; border-radius: 2px; display: inline-block; }
  table { width: 100%; border-collapse: collapse; font-size: 13px; }
  th, td { padding: 9px 11px; border-bottom: 1px solid #1e293b; text-align: left; vertical-align: top; }
  th { color: #94a3b8; font-weight: 600; background: #0b1120; }
  tr:last-child td { border-bottom: none; }
  .row-highlight { background: rgba(56, 189, 248, 0.08); }
  .badge { display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11.5px; font-weight: 700; white-space: nowrap; }
  .b-pass { background: #14532d; color: #86efac; border: 1px solid #166534; }
  .b-fail { background: #7f1d1d; color: #fca5a5; border: 1px solid #991b1b; }
  .b-warn { background: #451a03; color: #fde68a; border: 1px solid #92400e; }
  .b-info { background: #172554; color: #93c5fd; border: 1px solid #1e40af; }
  .b-basic { background: #064e3b; color: #6ee7b7; border: 1px solid #047857; }
  .b-ext { background: #422006; color: #fcd34d; border: 1px solid #92400e; }
  .b-na { background: #1e293b; color: #94a3b8; border: 1px solid #334155; }
  .timeline { display: flex; flex-direction: column; gap: 10px; }
  .tl-step {
    background: #0b1120;
    border: 1px solid #1e293b;
    border-left: 3px solid #38bdf8;
    border-radius: 8px;
    padding: 11px 14px;
  }
  .tl-step.tl-ok { border-left-color: #22c55e; }
  .tl-step.tl-fix { border-left-color: #f59e0b; }
  .tl-head { display: flex; justify-content: space-between; align-items: center; gap: 10px; flex-wrap: wrap; margin-bottom: 6px; }
  .tl-title { font-weight: 700; color: #f8fafc; font-size: 13.5px; }
  .tl-metrics { display: flex; flex-wrap: wrap; gap: 8px; font-size: 12px; color: #94a3b8; margin-bottom: 6px; }
  .chip { display: inline-block; background: #1e293b; color: #cbd5e1; padding: 1px 7px; border-radius: 6px; font-size: 11.5px; margin: 2px 4px 2px 0; }
  .chip-fix { background: #064e3b; color: #6ee7b7; }
  .chip-code { background: #3b0764; color: #e9d5ff; }
  .chip-del { background: #450a0a; color: #fca5a5; }
  .code-preview {
    background: #020617;
    border: 1px solid #1e293b;
    border-radius: 8px;
    padding: 12px 14px;
    font-family: Consolas, "JetBrains Mono", monospace;
    font-size: 12px;
    line-height: 1.65;
    color: #bae6fd;
    overflow-x: auto;
  }
  .code-line { display: flex; gap: 10px; white-space: pre; }
  .code-ln { color: #475569; user-select: none; min-width: 20px; text-align: right; }
  .formula-box {
    background: #0b1120;
    border: 1px solid #1e3a5f;
    border-radius: 8px;
    padding: 12px 14px;
    margin-bottom: 10px;
    font-size: 13px;
  }
  .clean-banner {
    background: rgba(20, 83, 45, 0.25);
    border: 1px solid #166534;
    border-radius: 8px;
    padding: 10px 14px;
    color: #86efac;
    font-size: 13px;
    font-weight: 600;
  }
  ul.compact { margin: 4px 0 0 18px; padding: 0; font-size: 12.5px; color: #cbd5e1; }
  ul.compact li { margin-bottom: 3px; }
"""


def _badge(text: str, cls: str) -> str:
    return f'<span class="badge {cls}">{html.escape(text)}</span>'


def _part_class_badge(part_class: str) -> str:
    pc = str(part_class or "").strip()
    if "basic" in pc.lower() or "基础" in pc:
        return _badge(pc or "Basic Part", "b-basic")
    if pc:
        return _badge(pc, "b-ext")
    return _badge("Extended Part", "b-ext")


def _format_gate_kpi(validation: dict[str, Any]) -> tuple[str, str, str]:
    """Return `(kpi_class, main_value, sub_text)` summarizing Format / ERC / DRC status."""
    fmt_ok = bool(validation.get("format_ok", True))
    drc_ran = bool(validation.get("drc_ran"))
    drc_clr = int(validation.get("drc_clearance") or 0)
    drc_tot = int(validation.get("drc_total") or 0)
    off_clr = int(validation.get("offline_clearance_count") or 0)
    erc_ran = bool(validation.get("erc_ran"))
    erc_ok = bool(validation.get("erc_passed", True))
    erc_err = int(validation.get("erc_errors") or 0)

    fmt_s = "FMT PASS" if fmt_ok else f"FMT ERR({int(validation.get('pcb_format_errors') or 0) + int(validation.get('sch_format_errors') or 0)})"
    if drc_ran:
        drc_s = f"DRC 0 clr" if drc_clr == 0 else f"DRC {drc_clr} clr / {drc_tot} tot"
    else:
        drc_s = f"Offline {off_clr} clr"
    erc_s = (f"ERC {'PASS' if erc_ok else f'ERR({erc_err})'}" if erc_ran else "ERC N/A")

    all_clean = fmt_ok and ((drc_clr == 0) if drc_ran else (off_clr == 0)) and (erc_ok if erc_ran else True)
    kpi_cls = "kpi-ok" if all_clean else ("kpi-bad" if not fmt_ok else "kpi-warn")
    main_val = "PASS" if all_clean else ("FAIL" if not fmt_ok else "WARN")
    return kpi_cls, main_val, f"{fmt_s} · {erc_s} · {drc_s}"


def _render_self_heal_and_findings_section(
    self_heal_rounds: list[dict[str, Any]],
    remaining_findings: list[dict[str, Any]],
) -> str:
    """Render shared Self-Healing Gate Timeline + Honest Remaining Findings Table."""
    steps_html: list[str] = []
    if not self_heal_rounds:
        steps_html.append(
            '<div class="tl-step tl-ok"><div class="tl-head"><span class="tl-title">Round 1 — 直接通过</span>'
            f'{_badge("CONVERGED", "b-pass")}</div><div class="tl-metrics">未记录额外返工轮次。</div></div>'
        )
    else:
        for idx, rd in enumerate(self_heal_rounds, start=1):
            r_num = int(rd.get("round") or idx)
            conv = bool(rd.get("converged"))
            crit = int(rd.get("critical_count") or 0)
            warn = int(rd.get("warning_count") or 0)
            d_clr = int(rd.get("drc_clearance") or 0)
            off_clr = int(rd.get("offline_clearance_count") or 0)
            seen_codes = [str(c) for c in (rd.get("fixable_codes_seen") or [])]
            repairs = [str(r) for r in (rd.get("repairs_applied") or [])]

            step_cls = "tl-ok" if conv else "tl-fix"
            st_badge = _badge("CONVERGED", "b-pass") if conv else _badge("SELF-HEALING", "b-warn")
            code_chips = "".join(f'<span class="chip chip-code">{html.escape(c)}</span>' for c in seen_codes)
            rep_html = (
                '<ul class="compact">'
                + "".join(f'<li>{html.escape(r)}</li>' for r in repairs)
                + "</ul>"
                if repairs
                else '<div style="font-size:12px;color:#86efac;">本轮无需新增修复动作。</div>'
            )
            steps_html.append(
                f'<div class="tl-step {step_cls}">'
                f'<div class="tl-head"><span class="tl-title">Round #{r_num} 统一自愈门禁</span>{st_badge}</div>'
                f'<div class="tl-metrics">'
                f'<span>CRITICAL: <strong>{crit}</strong></span>'
                f'<span>WARNING: <strong>{warn}</strong></span>'
                f'<span>Native DRC Clearance: <strong>{d_clr}</strong></span>'
                f'<span>Offline Clearance: <strong>{off_clr}</strong></span>'
                f'</div>'
                f'{f"<div>检出可自愈规则：{code_chips}</div>" if code_chips else ""}'
                f'{rep_html}'
                f'</div>'
            )

    if not remaining_findings:
        rem_html = '<div class="clean-banner">残余告警清零：81 项体检后无 CRITICAL / WARNING 遗留项。</div>'
    else:
        rem_rows = []
        for idx, f in enumerate(remaining_findings, start=1):
            sev = str(f.get("severity") or "WARNING").upper()
            sev_b = _badge(sev, "b-fail" if sev == "CRITICAL" else "b-warn")
            code = str(f.get("code") or "-")
            msg = str(f.get("message") or f.get("summary") or "")
            rem_rows.append(
                f"<tr><td>#{idx}</td><td>{sev_b}</td><td><code>{html.escape(code)}</code></td>"
                f"<td>{html.escape(msg)}</td></tr>"
            )
        rem_html = (
            "<table><thead><tr><th>#</th><th>级别</th><th>规则码</th><th>诚实遗留说明 (Honest Remaining Findings)</th></tr></thead>"
            f"<tbody>{''.join(rem_rows)}</tbody></table>"
        )

    return f"""
    <div class="grid2">
      <div class="card">
        <div class="card-title">
          <span>统一自愈门禁时间线 (Self-Healing Gate Timeline)</span>
          {_badge(f"{len(self_heal_rounds)} 轮", "b-info")}
        </div>
        <div class="timeline">{''.join(steps_html)}</div>
      </div>
      <div class="card">
        <div class="card-title">
          <span>诚实遗留体检表 (Remaining Findings)</span>
          {_badge(f"{len(remaining_findings)} 项", "b-pass" if not remaining_findings else "b-warn")}
        </div>
        {rem_html}
      </div>
    </div>
    """


def _render_code_preview_div(code_text: str) -> str:
    """Render C header preview using styled `<div>`/`<code>` lines (zero `<pre>` tags)."""
    lines = code_text.rstrip("\n").splitlines()
    rows = [
        f'<div class="code-line"><span class="code-ln">{i}</span><span>{html.escape(ln)}</span></div>'
        for i, ln in enumerate(lines, start=1)
    ]
    return f'<div class="code-preview">{"".join(rows)}</div>'


def _synthesize_board_pins_h(pin_allocs: list[dict[str, Any]], board_name: str) -> str:
    lines = [
        f"/* Auto-generated by RF-Pilot Universal Sub-Circuit Engine for {board_name} */",
        "#pragma once",
        "",
    ]
    for pa in pin_allocs:
        macro = re.sub(r"[^A-Z0-9]+", "_", str(pa.get("logical_net") or pa.get("actual_net") or "SIG").upper()).strip("_")
        gnum = pa.get("gpio_number")
        val = str(gnum) if gnum is not None else f'"{pa.get("pin_name", "")}"'
        note = f"  /* MCU {pa.get('mcu', 'U1')} Pin #{pa.get('pin', '?')} ({pa.get('pin_name', '')}), net={pa.get('actual_net', '')}, mode={pa.get('mode', '')} */"
        lines.append(f"#define BOARD_{macro}_GPIO  {val}{note}")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 1. Universal Sub-Circuit Expansion & 81-Rule Self-Healing Visual Report
# ---------------------------------------------------------------------------
def render_subcircuit_expansion_html(
    before_doc: PcbDocument,
    after_doc: PcbDocument,
    result: dict[str, Any],
    *,
    title: str = "RF-Pilot 通用子电路扩展与 81 项自愈验收报告",
) -> str:
    """Render publication-grade Before/After dual-pane SVG HTML report for universal sub-circuit expansion."""
    actions = list(result.get("actions_executed") or result.get("actions") or [])
    validation = dict(result.get("validation") or {})
    self_heal_rounds = list(result.get("self_heal_rounds") or [])
    remaining_findings = list(result.get("remaining_findings") or [])

    # Collect safe MCU GPIO allocations (top-level or nested inside actions)
    pin_allocs: list[dict[str, Any]] = list(result.get("mcu_pin_allocations") or [])
    if not pin_allocs:
        for a in actions:
            pin_allocs.extend(list(a.get("mcu_pin_allocations") or []))

    # Diff geometry & components between Before and After PCBs
    added_des_u, _ = _diff_component_designators(before_doc, after_doc)
    new_line_ids = _diff_new_line_ids(before_doc, after_doc)
    new_via_ids = _diff_new_via_ids(before_doc, after_doc)

    # Assemble Added BOM rows from result + actions + after_doc attributes (deduplicated by designator)
    bom_by_des: dict[str, dict[str, str]] = {}
    after_by_des = {(c.designator or c.id).strip().upper(): c for c in after_doc.components.values()}

    for row in list(result.get("added_bom") or result.get("bom_rows") or []):
        des = str(row.get("designator") or "").strip()
        if des:
            bom_by_des[des.upper()] = {
                "designator": des,
                "value": str(row.get("value") or ""),
                "package": str(row.get("package") or ""),
                "lcsc_id": str(row.get("lcsc_id") or ""),
                "part_class": str(row.get("part_class") or "Basic Part"),
                "mpn": str(row.get("mpn") or row.get("value") or ""),
                "role": str(row.get("role") or ""),
            }

    for act in actions:
        for cp in act.get("components_placed") or []:
            des = str(cp.get("designator") or "").strip()
            if not des:
                continue
            du = des.upper()
            added_des_u.add(du)
            c_obj = after_by_des.get(du)
            c_attrs = c_obj.attrs if c_obj else {}
            if du not in bom_by_des:
                bom_by_des[du] = {
                    "designator": des,
                    "value": str(cp.get("value") or c_attrs.get("Value") or ""),
                    "package": str(cp.get("package") or c_attrs.get("Supplier Footprint") or ""),
                    "lcsc_id": str(cp.get("lcsc_id") or c_attrs.get("Supplier Part") or ""),
                    "part_class": str(cp.get("part_class") or c_attrs.get("JLCPCB Part Class") or "Basic Part"),
                    "mpn": str(cp.get("mpn") or c_attrs.get("Manufacturer Part") or cp.get("value") or ""),
                    "role": str(cp.get("role") or ""),
                }
        if act.get("tvs_designator"):
            des = str(act["tvs_designator"]).strip()
            du = des.upper()
            added_des_u.add(du)
            c_obj = after_by_des.get(du)
            c_attrs = c_obj.attrs if c_obj else {}
            bom_by_des.setdefault(
                du,
                {
                    "designator": des,
                    "value": str(act.get("tvs_part") or c_attrs.get("Value") or "ESD/TVS"),
                    "package": str(c_attrs.get("Supplier Footprint") or "SOT-23-6"),
                    "lcsc_id": str(c_attrs.get("Supplier Part") or ""),
                    "part_class": str(c_attrs.get("JLCPCB Part Class") or "Basic Part"),
                    "mpn": str(act.get("tvs_part") or ""),
                    "role": "esd_tvs",
                },
            )

    for du in sorted(added_des_u):
        if du not in bom_by_des and du in after_by_des:
            c_obj = after_by_des[du]
            ca = c_obj.attrs
            bom_by_des[du] = {
                "designator": c_obj.designator or du,
                "value": str(ca.get("Value") or ca.get("Name") or ""),
                "package": str(ca.get("Supplier Footprint") or ca.get("Footprint") or ""),
                "lcsc_id": str(ca.get("Supplier Part") or ""),
                "part_class": str(ca.get("JLCPCB Part Class") or "Basic Part"),
                "mpn": str(ca.get("Manufacturer Part") or ca.get("Value") or ""),
                "role": "",
            }

    added_bom_rows = list(bom_by_des.values())

    # Highlight styles for newly added components (IC/Connector cyan, passives/LED emerald)
    added_highlight: dict[str, str] = {}
    for du in added_des_u:
        role = (bom_by_des.get(du) or {}).get("role", "").lower()
        if role in ("ic", "connector", "esd_tvs") or du.startswith(("U", "J", "H", "D")):
            added_highlight[du] = "cyan"
        else:
            added_highlight[du] = "emerald"

    # Compute KPIs
    total_nets = 0
    routed_nets_ok = 0
    for act in actions:
        rn = act.get("routed_nets") or {}
        if isinstance(rn, dict):
            total_nets += len(rn)
            routed_nets_ok += sum(1 for v in rn.values() if v)
        for dp in act.get("diff_pairs_routed") or []:
            total_nets += 1
            if dp.get("routed"):
                routed_nets_ok += 1
    if total_nets == 0 and isinstance(result.get("routed_nets"), dict):
        rn_top = result["routed_nets"]
        total_nets = len(rn_top)
        routed_nets_ok = sum(1 for v in rn_top.values() if v)
    routed_pct = (100.0 * routed_nets_ok / total_nets) if total_nets > 0 else 100.0

    crit_cnt = result.get("preflight_critical_after")
    warn_cnt = result.get("preflight_warning_after")
    if crit_cnt is None:
        crit_cnt = sum(1 for f in remaining_findings if str(f.get("severity")).upper() == "CRITICAL")
    if warn_cnt is None:
        warn_cnt = sum(1 for f in remaining_findings if str(f.get("severity")).upper() == "WARNING")
    crit_cnt = int(crit_cnt)
    warn_cnt = int(warn_cnt)

    gate_cls, gate_val, gate_sub = _format_gate_kpi(validation)
    heal_rounds_cnt = len(self_heal_rounds)
    heal_conv = bool(self_heal_rounds[-1].get("converged")) if self_heal_rounds else True

    # Build aligned Before/After dual-pane SVG
    tx, scale = _make_unified_viewport([before_doc, after_doc], svg_w=560.0, svg_h=400.0)
    svg_before = _render_pcb_pane_svg(
        before_doc,
        pane_id="sub_before",
        pane_title="Before PCB (改版前基线)",
        pane_subtitle=f"{len(before_doc.components)} 颗器件 · {len(before_doc.lines)} 条走线 · {len(before_doc.vias)} 颗过孔",
        tx=tx,
        scale=scale,
    )
    svg_after = _render_pcb_pane_svg(
        after_doc,
        pane_id="sub_after",
        pane_title="After PCB (扩展合成与自愈后)",
        pane_subtitle=f"{len(after_doc.components)} 颗器件 (+{len(added_des_u)}) · +{len(new_line_ids)} 段新铜线 · +{len(new_via_ids)} 颗新过孔",
        tx=tx,
        scale=scale,
        highlight_added_des=added_highlight,
        highlight_new_line_ids=new_line_ids,
        highlight_new_via_ids=new_via_ids,
    )

    # Safe GPIO Pinout & board_pins.h Preview Card (when mcu_pin_allocations present)
    gpio_card_html = ""
    if pin_allocs:
        board_name = after_doc.source_path.stem if after_doc.source_path else "board"
        header_code = str(result.get("board_pins_h") or "") or _synthesize_board_pins_h(pin_allocs, board_name)
        pin_rows = []
        for pa in pin_allocs:
            mode = str(pa.get("mode") or "idle_pin")
            mode_b = _badge(mode, "b-pass" if mode == "idle_pin" else "b-info")
            gnum = pa.get("gpio_number")
            g_str = f"GPIO{gnum}" if gnum is not None else "-"
            pin_rows.append(
                f"<tr><td><code>{html.escape(str(pa.get('logical_net') or ''))}</code></td>"
                f"<td><code>{html.escape(str(pa.get('actual_net') or ''))}</code></td>"
                f"<td>{html.escape(str(pa.get('mcu') or '-'))} #{html.escape(str(pa.get('pin') or '-'))}</td>"
                f"<td>{html.escape(str(pa.get('pin_name') or '-'))} ({html.escape(g_str)})</td>"
                f"<td>{mode_b}</td></tr>"
            )
        gpio_card_html = f"""
        <div class="grid2">
          <div class="card">
            <div class="card-title">
              <span>安全 MCU GPIO 引脚分配表 (已保护 Flash/PSRAM/Strapping/SWD/USB)</span>
              {_badge(f"{len(pin_allocs)} 路", "b-pass")}
            </div>
            <table>
              <thead><tr><th>逻辑网络</th><th>实际板级网络</th><th>主控引脚</th><th>引脚名</th><th>分配模式</th></tr></thead>
              <tbody>{''.join(pin_rows)}</tbody>
            </table>
          </div>
          <div class="card">
            <div class="card-title">
              <span>固件头文件预览 (<code>board_pins.h</code>)</span>
              {_badge("C / C++ Header", "b-info")}
            </div>
            {_render_code_preview_div(header_code)}
          </div>
        </div>
        """

    # Actions summary rows
    act_rows: list[str] = []
    for act in actions:
        atype = str(act.get("type") or "add_subcircuit")
        aname = str(act.get("name") or act.get("bus") or act.get("tvs_part") or act.get("designator") or "-")
        aok = bool(act.get("ok", True))
        rn_chips = "".join(
            f'<span class="chip {"chip-fix" if ok_n else "chip-del"}">{html.escape(str(n))}</span>'
            for n, ok_n in (act.get("routed_nets") or {}).items()
        )
        dp_chips = "".join(
            f'<span class="chip chip-code">{html.escape(str(d.get("pair", "")))} ({d.get("zdiff_ohm", "")}Ω)</span>'
            for d in (act.get("diff_pairs_routed") or [])
        )
        detail = rn_chips + dp_chips
        if not detail:
            if act.get("protected_nets"):
                detail = "".join(f'<span class="chip chip-fix">{html.escape(str(n))}</span>' for n in act["protected_nets"])
            elif act.get("swapped"):
                detail = html.escape(", ".join(str(x) for x in act["swapped"]))
            elif act.get("new_lcsc"):
                detail = f'Replaced -> <code>{html.escape(str(act.get("new_value", "0R")))}</code> (<code>{html.escape(str(act["new_lcsc"]))}</code>)'
            elif act.get("error"):
                detail = html.escape(str(act["error"]))
            else:
                detail = f"{len(act.get('components_placed') or [])} 颗器件已落位"
        act_rows.append(
            f"<tr><td><code>{html.escape(atype)}</code></td><td><strong>{html.escape(aname)}</strong></td>"
            f"<td>{detail}</td><td>{_badge('PASS', 'b-pass') if aok else _badge('FAIL', 'b-fail')}</td></tr>"
        )

    actions_card_html = ""
    if act_rows:
        actions_card_html = f"""
        <div class="card">
          <div class="card-title">
            <span>子电路扩展与工程改版动作明细</span>
            {_badge(f"{len(actions)} 项动作", "b-info")}
          </div>
          <table>
            <thead><tr><th>动作类型</th><th>模块/目标</th><th>布通网络与关键详情</th><th>状态</th></tr></thead>
            <tbody>{''.join(act_rows)}</tbody>
          </table>
        </div>
        """

    # Added BOM Table
    bom_rows_html: list[str] = []
    for r in added_bom_rows:
        bom_rows_html.append(
            f"<tr><td><strong>{html.escape(r['designator'])}</strong></td>"
            f"<td>{html.escape(r['value'] or '-')}</td>"
            f"<td><code>{html.escape(r['package'] or '-')}</code></td>"
            f"<td><code>{html.escape(r['lcsc_id'] or '-')}</code></td>"
            f"<td>{html.escape(r['mpn'] or '-')}</td>"
            f"<td>{_part_class_badge(r['part_class'])}</td></tr>"
        )
    if not bom_rows_html:
        bom_rows_html.append('<tr><td colspan="6" style="color:#94a3b8;">本次未新增 BOM 器件。</td></tr>')

    overall_ok = bool(result.get("ok", True)) and crit_cnt == 0 and bool(validation.get("format_ok", True))
    status_txt = str(result.get("status") or ("APPLIED" if overall_ok else "REVIEW"))
    proj_label = str(result.get("output_project_dir") or after_doc.source_path.name)

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1.0"/>
<title>{html.escape(title)}</title>
<style>{_SHARED_CSS}</style>
</head>
<body>
<div class="container">
  <div class="hero">
    <div>
      <h1>{html.escape(title)}</h1>
      <div class="meta">
        工程输出：<code>{html.escape(proj_label)}</code> ｜
        铜层数：<code>{len(after_doc.copper_layer_ids())} 层</code> ｜
        器件变化：<code>{len(before_doc.components)} → {len(after_doc.components)}</code> ｜
        ESD 顺序告警：<code>{int(result.get('esd_order_issues') or 0)} 项</code>
      </div>
    </div>
    <div>{_badge(status_txt, 'b-pass' if overall_ok else 'b-warn')}</div>
  </div>

  <div class="kpi-grid">
    <div class="kpi kpi-ok">
      <div class="kpi-label">新增器件数 (Added BOM)</div>
      <div class="kpi-val">+{len(added_bom_rows)} 颗</div>
      <div class="kpi-sub">Before {len(before_doc.components)} → After {len(after_doc.components)}</div>
    </div>
    <div class="kpi {'kpi-ok' if pin_allocs else ''}">
      <div class="kpi-label">安全分配 GPIO (Safe GPIOs)</div>
      <div class="kpi-val">{len(pin_allocs)} 路</div>
      <div class="kpi-sub">{'已生成 board_pins.h' if pin_allocs else '无需占用新 MCU 引脚'}</div>
    </div>
    <div class="kpi {'kpi-ok' if routed_pct >= 99.9 else 'kpi-warn'}">
      <div class="kpi-label">扩展网络布通率 (Routed %)</div>
      <div class="kpi-val">{routed_pct:.1f}%</div>
      <div class="kpi-sub">{routed_nets_ok} / {total_nets} 条目标网络 · +{len(new_line_ids)} 段走线</div>
    </div>
    <div class="kpi {'kpi-ok' if crit_cnt == 0 else 'kpi-bad'}">
      <div class="kpi-label">81 项体检告警 (CRIT / WARN)</div>
      <div class="kpi-val">{crit_cnt} / {warn_cnt}</div>
      <div class="kpi-sub">CRITICAL={crit_cnt} · WARNING={warn_cnt}</div>
    </div>
    <div class="kpi {gate_cls}">
      <div class="kpi-label">官方格式 / ERC / DRC 验签</div>
      <div class="kpi-val">{gate_val}</div>
      <div class="kpi-sub">{html.escape(gate_sub)}</div>
    </div>
    <div class="kpi {'kpi-ok' if heal_conv else 'kpi-warn'}">
      <div class="kpi-label">自愈闭环轮次 (Self-Heal)</div>
      <div class="kpi-val">{heal_rounds_cnt} 轮</div>
      <div class="kpi-sub">{'已收敛 CONVERGED' if heal_conv else '已达上限请核查'}</div>
    </div>
  </div>

  <div class="grid2">
    {svg_before}
    {svg_after}
  </div>

  <div class="legend">
    <span class="lg-item"><span class="sw-box" style="background:#06b6d4;border:1.5px solid #22d3ee;"></span>新增 IC / 连接器 / TVS</span>
    <span class="lg-item"><span class="sw-box" style="background:#10b981;border:1.5px solid #34d399;"></span>新增阻容 / LED 器件</span>
    <span class="lg-item"><span class="sw-line" style="background:#f59e0b;"></span>新增 Top L1 走线</span>
    <span class="lg-item"><span class="sw-line" style="background:#22d3ee;"></span>新增 Bottom/内层走线</span>
    <span class="lg-item"><span class="sw-box" style="background:#34d399;border-radius:999px;"></span>新增过孔 / 接地过孔</span>
    <span class="lg-item"><span class="sw-box" style="background:#7f1d1d;border:1.5px dashed #ef4444;"></span>PROHIBIT 天线/禁布区</span>
    <span class="lg-item"><span class="sw-line" style="background:#eab308;"></span>板框 Outline</span>
  </div>

  {gpio_card_html}

  {actions_card_html}

  <div class="card">
    <div class="card-title">
      <span>新增器件 BOM 清单 (Added JLCPCB SMT BOM)</span>
      {_badge(f"{len(added_bom_rows)} 项", "b-info")}
    </div>
    <table>
      <thead><tr><th>位号 (Designator)</th><th>参数值 (Value)</th><th>封装 (Package)</th><th>立创料号 (LCSC #)</th><th>原厂型号 (MPN)</th><th>嘉立创库别</th></tr></thead>
      <tbody>{''.join(bom_rows_html)}</tbody>
    </table>
  </div>

  {_render_self_heal_and_findings_section(self_heal_rounds, remaining_findings)}
</div>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# 2. Bidirectional Power Topology Swap & Hot-Loop Verification Visual Report
# ---------------------------------------------------------------------------
def _estimate_thermal_metrics(
    swap_plan: dict[str, Any],
    thermal: dict[str, Any],
) -> dict[str, Any]:
    """Compute or extract before/after power loss & junction ΔT reduction for Power Swap KPI."""
    vin = float(swap_plan.get("vin_v") or thermal.get("vin_v") or 12.0)
    vout = float(swap_plan.get("vout_v") or thermal.get("vout_v") or 3.3)
    i_a = float(swap_plan.get("load_current_a") or thermal.get("i_load_a") or 0.5)
    p_out = max(0.0, vout * i_a)
    src_topo = str(swap_plan.get("source_topology") or thermal.get("current_topology") or "LDO").upper()
    tgt_topo = str(swap_plan.get("target_topology") or thermal.get("recommended_topology") or "BUCK").upper()
    tgt_spec = dict(swap_plan.get("target_spec") or {})
    r_th_new = float(tgt_spec.get("r_theta_ja_c_per_w") or (115.0 if tgt_topo in ("BUCK", "BOOST") else 200.0))
    eff_new = float(tgt_spec.get("typical_efficiency") or (0.91 if tgt_topo in ("BUCK", "BOOST") else (vout / max(vin, 0.1))))
    if tgt_topo == "LDO" and vin > 0.1:
        eff_new = min(0.99, max(0.05, vout / vin))

    if src_topo == "LDO":
        p_loss_before = max(0.0, (vin - vout) * i_a)
        dt_before = float(thermal.get("ldo_temp_rise_sot223_c") or round(p_loss_before * 65.0, 1))
    else:
        eff_old = 0.88
        p_loss_before = p_out * (1.0 / eff_old - 1.0)
        dt_before = round(p_loss_before * 110.0, 1)

    p_loss_after = max(0.0, (vin - vout) * i_a) if tgt_topo == "LDO" else p_out * (1.0 / max(eff_new, 0.05) - 1.0)
    dt_after = round(p_loss_after * r_th_new, 1)
    dt_delta = round(dt_after - dt_before, 1)
    dt_red_pct = round(100.0 * (dt_before - dt_after) / dt_before, 1) if dt_before > 0.5 else 0.0
    return {
        "vin_v": vin,
        "vout_v": vout,
        "i_load_a": i_a,
        "p_loss_before_w": round(p_loss_before, 2),
        "p_loss_after_w": round(p_loss_after, 2),
        "dt_before_c": round(dt_before, 1),
        "dt_after_c": round(dt_after, 1),
        "dt_delta_c": dt_delta,
        "dt_reduction_pct": dt_red_pct,
        "eff_after_pct": round(eff_new * 100.0, 1),
    }


def render_power_swap_svg_html(
    before_doc: PcbDocument,
    after_doc: PcbDocument,
    result: dict[str, Any],
    *,
    title: str = "RF-Pilot 双向电源拓扑替换与热回路验收报告",
) -> str:
    """Render publication-grade Before/After dual-pane SVG HTML report for bidirectional LDO <-> DCDC swap."""
    sp = dict(result.get("swap_plan") or {})
    thermal = dict(result.get("thermal_evaluation") or {})
    post_checks = dict(result.get("post_checks") or {})
    validation = dict(result.get("validation") or {})
    self_heal_rounds = list(result.get("self_heal_rounds") or [])
    remaining_findings = list(result.get("remaining_findings") or [])
    routed_nets = dict(result.get("routed_nets") or {})

    direction = str(result.get("direction") or sp.get("direction") or "LDO->BUCK")
    src_reg = str(sp.get("source_regulator") or "U2")
    tgt_reg = str(sp.get("target_regulator") or "")
    src_topo = str(sp.get("source_topology") or direction.split("->")[0]).upper()
    tgt_topo = str(sp.get("target_topology") or (direction.split("->")[-1] if "->" in direction else "BUCK")).upper()
    vin_net = str(sp.get("vin_net") or "12V")
    vout_net = str(sp.get("vout_net") or "3V3")

    t_met = _estimate_thermal_metrics(sp, thermal)
    fb_div = sp.get("feedback_divider") if isinstance(sp.get("feedback_divider"), dict) else None
    inductor = sp.get("inductor") if isinstance(sp.get("inductor"), dict) else None
    added_comps = list(sp.get("added_components") or [])
    removed_comps = [str(x) for x in (sp.get("removed_components") or [])]

    # Diff geometry & components between Before and After PCBs
    added_des_u, removed_des_u = _diff_component_designators(before_doc, after_doc)
    for rdes in removed_comps:
        if rdes.strip():
            removed_des_u.add(rdes.strip().upper())

    # Assign role-specific highlight colors on After Power Island pane
    after_highlight: dict[str, str] = {}
    for row in added_comps:
        des = str(row.get("designator") or "").strip().upper()
        if not des:
            continue
        added_des_u.add(des)
        role = str(row.get("role") or "").lower()
        if role == "regulator":
            after_highlight[des] = "cyan"
        elif role == "inductor":
            after_highlight[des] = "emerald"
        elif role == "d_schottky":
            after_highlight[des] = "amber"
        elif role in ("r_fb_top", "r_fb_bot"):
            after_highlight[des] = "magenta"
        else:
            after_highlight[des] = "cyan"

    for du in added_des_u:
        if du not in after_highlight:
            if du.startswith("L"):
                after_highlight[du] = "emerald"
            elif du.startswith("D"):
                after_highlight[du] = "amber"
            elif du.startswith("R"):
                after_highlight[du] = "magenta"
            else:
                after_highlight[du] = "cyan"
    if src_reg.upper() in {(c.designator or "").upper() for c in after_doc.components.values()}:
        after_highlight[src_reg.upper()] = "cyan"
    if src_reg.upper() in {(c.designator or "").upper() for c in before_doc.components.values()}:
        removed_des_u.add(src_reg.upper())

    new_line_ids = _diff_new_line_ids(before_doc, after_doc)
    new_via_ids = _diff_new_via_ids(before_doc, after_doc)

    # Identify SW switching node & FB feedback sense nets in After PCB
    sw_nets: set[str] = set()
    fb_nets: set[str] = set()
    for n in list(routed_nets.keys()) + [ln.net_name for ln in after_doc.lines.values()]:
        if not n:
            continue
        if _SW_NET_RE.match(n.strip()):
            sw_nets.add(n.strip())
        elif _FB_NET_RE.match(n.strip()):
            fb_nets.add(n.strip())

    # Build aligned Before/After dual-pane SVG
    tx, scale = _make_unified_viewport([before_doc, after_doc], svg_w=560.0, svg_h=400.0)
    svg_before = _render_pcb_pane_svg(
        before_doc,
        pane_id="pwr_before",
        pane_title=f"Before Power Island ({src_topo}: {src_reg})",
        pane_subtitle=f"拆除旧件 {len(removed_des_u)} 颗 (红虚线标示) · {len(before_doc.components)} 颗器件",
        tx=tx,
        scale=scale,
        highlight_removed_des=removed_des_u,
    )
    svg_after = _render_pcb_pane_svg(
        after_doc,
        pane_id="pwr_after",
        pane_title=f"After Power Island ({tgt_topo}: {tgt_reg or src_reg})",
        pane_subtitle=f"新电源岛 {len(after_highlight)} 颗器件 · SW 单层高亮 ({', '.join(sorted(sw_nets)) or 'N/A'})",
        tx=tx,
        scale=scale,
        highlight_added_des=after_highlight,
        highlight_new_line_ids=new_line_ids,
        highlight_new_via_ids=new_via_ids,
        highlight_sw_nets=sw_nets,
        highlight_fb_nets=fb_nets,
    )

    # KPI Calculations
    hot_loop_issues = int(post_checks.get("dcdc_hot_loop_issues") or 0)
    gate_cls, gate_val, gate_sub = _format_gate_kpi(validation)
    heal_rounds_cnt = len(self_heal_rounds)
    heal_conv = bool(self_heal_rounds[-1].get("converged")) if self_heal_rounds else True

    if fb_div:
        fb_val_str = f"{fb_div.get('vout_actual_v', t_met['vout_v'])}V"
        fb_err_pct = float(fb_div.get("error_pct") or 0.0)
        fb_sub_str = f"目标 {fb_div.get('vout_target_v', t_met['vout_v'])}V · 误差 ±{fb_err_pct:.2f}%"
        fb_cls = "kpi-ok" if fb_err_pct <= 2.0 else "kpi-warn"
    elif post_checks.get("fb_vout_actual_v") is not None:
        v_act = float(post_checks["fb_vout_actual_v"])
        fb_err_pct = round(abs(v_act - t_met["vout_v"]) / max(t_met["vout_v"], 0.1) * 100.0, 2)
        fb_val_str = f"{v_act:.3f}V"
        fb_sub_str = f"目标 {t_met['vout_v']}V · 误差 ±{fb_err_pct:.2f}%"
        fb_cls = "kpi-ok" if fb_err_pct <= 2.0 else "kpi-warn"
    else:
        fb_val_str = f"Fixed {t_met['vout_v']}V"
        fb_sub_str = "固定输出稳压器（无需外部分压）"
        fb_cls = "kpi-ok"

    if t_met["dt_delta_c"] < 0:
        therm_val = f"ΔT {t_met['dt_delta_c']:+.1f}°C"
        therm_sub = f"损耗 {t_met['p_loss_before_w']}W → {t_met['p_loss_after_w']}W (温降 {t_met['dt_reduction_pct']}%)"
        therm_cls = "kpi-ok"
    else:
        therm_val = f"{t_met['p_loss_after_w']}W"
        therm_sub = f"温升 +{t_met['dt_after_c']}°C (原 {t_met['p_loss_before_w']}W · 低噪简化)"
        therm_cls = "kpi-ok" if t_met["p_loss_after_w"] <= 0.45 else "kpi-warn"

    # Candidate Ranking Table
    candidates = list(thermal.get("candidates") or result.get("candidates") or [])
    if not candidates and sp.get("target_spec"):
        ts = sp["target_spec"]
        candidates = [
            {
                "part_number": ts.get("part_number") or tgt_reg,
                "lcsc_id": ts.get("lcsc_id") or "",
                "package": ts.get("package") or "",
                "topology": ts.get("topology") or tgt_topo,
                "is_synchronous": bool(ts.get("is_synchronous", True)),
                "part_class": ts.get("part_class") or "Basic Part",
                "imax_a": ts.get("imax_a") or 0.0,
                "est_efficiency_pct": t_met["eff_after_pct"],
                "est_power_loss_w": t_met["p_loss_after_w"],
                "est_temp_rise_c": t_met["dt_after_c"],
            }
        ]

    cand_rows: list[str] = []
    for idx_c, c in enumerate(candidates, start=1):
        pnum = str(c.get("part_number") or "-")
        is_sel = bool(tgt_reg and pnum.upper() == tgt_reg.upper()) or (idx_c == 1 and not tgt_reg)
        sync_tag = "同步 Sync" if c.get("is_synchronous", True) else "异步 Async (+SS34)"
        sel_badge = _badge("SELECTED", "b-pass") if is_sel else _badge(f"#{idx_c}", "b-na")
        cand_rows.append(
            f'<tr class="{"row-highlight" if is_sel else ""}">'
            f"<td>{sel_badge}</td>"
            f"<td><strong>{html.escape(pnum)}</strong></td>"
            f"<td><code>{html.escape(str(c.get('lcsc_id') or '-'))}</code></td>"
            f"<td><code>{html.escape(str(c.get('package') or '-'))}</code></td>"
            f"<td>{html.escape(str(c.get('topology') or ''))} ({sync_tag})</td>"
            f"<td>{_part_class_badge(str(c.get('part_class') or ''))}</td>"
            f"<td>{c.get('est_efficiency_pct', '-')}%</td>"
            f"<td>{c.get('est_power_loss_w', '-')} W</td>"
            f"<td>+{c.get('est_temp_rise_c', '-')}°C</td></tr>"
        )
    if not cand_rows:
        cand_rows.append('<tr><td colspan="9" style="color:#94a3b8;">无候选稳压器排行数据。</td></tr>')

    # E24 Feedback Divider & Power Magnetics Summary Card
    if fb_div:
        fb_summary_html = f"""
        <div class="formula-box">
          <strong>E24 反馈分压闭环公式：</strong>
          <code>Vout = Vref × (1 + R_top / R_bot) = {fb_div.get('vref_v')}V × (1 + {html.escape(str(fb_div.get('r_top_label')))} / {html.escape(str(fb_div.get('r_bot_label')))}) = {fb_div.get('vout_actual_v')}V</code>
          （目标 <code>{fb_div.get('vout_target_v')}V</code>，偏差 <code>{fb_div.get('error_pct')}%</code>）
        </div>
        <table>
          <thead><tr><th>分压角色</th><th>E24 阻值</th><th>封装</th><th>立创料号</th><th>原厂型号</th></tr></thead>
          <tbody>
            <tr><td>上拉反馈 <code>R_top</code> (VOUT → FB)</td><td><strong>{html.escape(str(fb_div.get('r_top_label')))}</strong></td><td><code>0603</code></td><td><code>{html.escape(str(fb_div.get('r_top_lcsc')))}</code></td><td>{html.escape(str(fb_div.get('r_top_mpn')))}</td></tr>
            <tr><td>下拉反馈 <code>R_bot</code> (FB → GND)</td><td><strong>{html.escape(str(fb_div.get('r_bot_label')))}</strong></td><td><code>0603</code></td><td><code>{html.escape(str(fb_div.get('r_bot_lcsc')))}</code></td><td>{html.escape(str(fb_div.get('r_bot_mpn')))}</td></tr>
          </tbody>
        </table>
        """
    else:
        fb_summary_html = (
            '<div class="formula-box"><strong>固定输出模式：</strong>目标器件为内部固定电压输出（如 LDO），'
            '无需外部 FB 分压网络，降低开关噪声与 BOM 成本。</div>'
        )

    ind_summary_html = ""
    if inductor:
        ind_summary_html = f"""
        <div class="formula-box" style="margin-top:12px;margin-bottom:0;">
          <strong>功率屏蔽电感选型：</strong>
          理论感量 <code>{inductor.get('theoretical_uh', '-')} uH</code> → 选用标准值 <strong>{html.escape(str(inductor.get('value', '')))}</strong>
          （<code>{html.escape(str(inductor.get('package', '')))}</code> · <code>{html.escape(str(inductor.get('lcsc_id', '')))}</code> · {html.escape(str(inductor.get('mpn', '')))}）｜
          占空比 <code>D={inductor.get('duty_cycle', '-')}</code> ｜ 峰值电流 <code>I_peak={inductor.get('peak_current_a', '-')} A</code>
        </div>
        """

    # Added BOM & Removed Delta Table
    bom_rows: list[str] = []
    for p in added_comps:
        bom_rows.append(
            f"<tr><td><strong>{html.escape(str(p.get('designator') or '-'))}</strong></td>"
            f"<td><code>{html.escape(str(p.get('role') or '-'))}</code></td>"
            f"<td>{html.escape(str(p.get('value') or '-'))}</td>"
            f"<td><code>{html.escape(str(p.get('package') or '-'))}</code></td>"
            f"<td><code>{html.escape(str(p.get('lcsc_id') or '-'))}</code></td>"
            f"<td>{_part_class_badge(str(p.get('part_class') or ''))}</td></tr>"
        )
    if not bom_rows:
        bom_rows.append('<tr><td colspan="6" style="color:#94a3b8;">无新增器件。</td></tr>')

    removed_chips = "".join(f'<span class="chip chip-del">{html.escape(d)}</span>' for d in sorted(removed_des_u)) or '<span style="color:#94a3b8;">无</span>'
    reason_txt = str(thermal.get("reason") or "")
    reason_banner = f'<div class="formula-box"><strong>物理选型依据：</strong>{html.escape(reason_txt)}</div>' if reason_txt else ""

    hot_loop_details = list(post_checks.get("dcdc_hot_loop_details") or [])
    hot_loop_note = (
        '<ul class="compact">' + "".join(f"<li>{html.escape(str(d))}</li>" for d in hot_loop_details) + "</ul>"
        if hot_loop_details
        else ""
    )

    overall_ok = bool(result.get("ok", True)) and hot_loop_issues == 0 and bool(validation.get("format_ok", True))
    status_txt = str(result.get("status") or ("APPLIED" if overall_ok else "REVIEW"))

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8"/>
<meta name="viewport" content="width=device-width, initial-scale=1.0"/>
<title>{html.escape(title)}</title>
<style>{_SHARED_CSS}</style>
</head>
<body>
<div class="container">
  <div class="hero">
    <div>
      <h1>{html.escape(title)}</h1>
      <div class="meta">
        拓扑演进：<code>{html.escape(direction)}</code> ｜
        稳压器替换：<code>{html.escape(src_reg)} ({html.escape(src_topo)}) → {html.escape(tgt_reg or src_reg)} ({html.escape(tgt_topo)})</code> ｜
        输入输出：<code>{html.escape(vin_net)} ({t_met['vin_v']}V) → {html.escape(vout_net)} ({t_met['vout_v']}V) @ {t_met['i_load_a'] * 1000:.0f}mA</code>
      </div>
    </div>
    <div>{_badge(status_txt, 'b-pass' if overall_ok else 'b-warn')}</div>
  </div>

  <div class="kpi-grid">
    <div class="kpi kpi-magenta">
      <div class="kpi-label">拓扑演进方向 (Topology)</div>
      <div class="kpi-val">{html.escape(src_topo)} → {html.escape(tgt_topo)}</div>
      <div class="kpi-sub">{html.escape(tgt_reg or src_reg)} · 效率 {t_met['eff_after_pct']}%</div>
    </div>
    <div class="kpi {therm_cls}">
      <div class="kpi-label">热功耗与温升降幅 (Thermal)</div>
      <div class="kpi-val">{html.escape(therm_val)}</div>
      <div class="kpi-sub">{html.escape(therm_sub)}</div>
    </div>
    <div class="kpi {fb_cls}">
      <div class="kpi-label">反馈输出精度 (Feedback Vout)</div>
      <div class="kpi-val">{html.escape(fb_val_str)}</div>
      <div class="kpi-sub">{html.escape(fb_sub_str)}</div>
    </div>
    <div class="kpi {'kpi-ok' if hot_loop_issues == 0 else 'kpi-bad'}">
      <div class="kpi-label">DCDC 热回路检查 (Hot-Loop)</div>
      <div class="kpi-val">{'PASS (0)' if hot_loop_issues == 0 else f'FAIL ({hot_loop_issues})'}</div>
      <div class="kpi-sub">SW 单层零过孔 · CIN 紧贴 VIN/GND</div>
    </div>
    <div class="kpi {gate_cls}">
      <div class="kpi-label">官方格式 / ERC / DRC 验签</div>
      <div class="kpi-val">{gate_val}</div>
      <div class="kpi-sub">{html.escape(gate_sub)}</div>
    </div>
    <div class="kpi {'kpi-ok' if heal_conv else 'kpi-warn'}">
      <div class="kpi-label">自愈闭环轮次 (Self-Heal)</div>
      <div class="kpi-val">{heal_rounds_cnt} 轮</div>
      <div class="kpi-sub">{'已收敛 CONVERGED' if heal_conv else '已达上限请核查'}</div>
    </div>
  </div>

  {reason_banner}

  <div class="grid2">
    {svg_before}
    {svg_after}
  </div>

  <div class="legend">
    <span class="lg-item"><span class="sw-box" style="background:#7f1d1d;border:1.5px dashed #ef4444;"></span>已拆除旧电源器件 (Before)</span>
    <span class="lg-item"><span class="sw-box" style="background:#06b6d4;border:1.5px solid #22d3ee;"></span>新稳压 IC / CIN / COUT</span>
    <span class="lg-item"><span class="sw-box" style="background:#10b981;border:1.5px solid #34d399;"></span>屏蔽功率电感 (L)</span>
    <span class="lg-item"><span class="sw-box" style="background:#f59e0b;border:1.5px solid #fbbf24;"></span>续流肖特基二极管 (D)</span>
    <span class="lg-item"><span class="sw-box" style="background:#ec4899;border:1.5px solid #f472b6;"></span>反馈分压电阻 (R_FB)</span>
    <span class="lg-item"><span class="sw-line" style="background:linear-gradient(90deg,#e879f9,#fbbf24);height:4px;"></span>单层 SW 开关热节点 (0 过孔)</span>
    <span class="lg-item"><span class="sw-box" style="background:#7f1d1d;border:1.5px dashed #ef4444;"></span>PROHIBIT 禁布区</span>
  </div>

  <div class="card">
    <div class="card-title">
      <span>候选稳压器热功耗与性价比排行 (Candidate Ranking)</span>
      {_badge(f"{len(candidates)} 款候选", "b-info")}
    </div>
    <table>
      <thead><tr><th>推荐</th><th>型号 (Part Number)</th><th>立创料号</th><th>封装</th><th>架构</th><th>库别</th><th>预估效率</th><th>预估损耗</th><th>预估温升</th></tr></thead>
      <tbody>{''.join(cand_rows)}</tbody>
    </table>
  </div>

  <div class="grid2">
    <div class="card">
      <div class="card-title">
        <span>E24 反馈分压与功率电感核算 (Feedback & Magnetics)</span>
        {_badge('Vout OK', 'b-pass') if fb_cls == 'kpi-ok' else _badge('CHECK', 'b-warn')}
      </div>
      {fb_summary_html}
      {ind_summary_html}
      {hot_loop_note}
    </div>
    <div class="card">
      <div class="card-title">
        <span>电源岛 BOM 增删清单 (BOM Delta)</span>
        {_badge(f"+{len(added_comps)} / -{len(removed_des_u)}", "b-info")}
      </div>
      <div style="margin-bottom:10px;font-size:12.5px;color:#cbd5e1;">拆除旧件：{removed_chips}</div>
      <table>
        <thead><tr><th>位号</th><th>角色</th><th>参数</th><th>封装</th><th>立创料号</th><th>库别</th></tr></thead>
        <tbody>{''.join(bom_rows)}</tbody>
      </table>
    </div>
  </div>

  {_render_self_heal_and_findings_section(self_heal_rounds, remaining_findings)}
</div>
</body>
</html>
"""
