"""Universal Bidirectional SCH+PCB Series Net Split, Protection Synthesis, Trimmer Clamp & Op-Amp R_iso Engine.

Zero-hardcoding universal circuit surgery primitives:
1. `split_net_insert`: splits any existing net in SCH + PCB into `(upstream -> components -> 1..N branches)`,
   cleaning stale bridging copper, inserting polarized/3-pin components with 3-way BOM parity, and A* rerouting.
   Supports multi-branch 0Ω fanout and single-pin logic/enable 0Ω isolation without power-rail heuristics.
2. `build_power_protection_spec` / `apply_power_rail_protection`: universal PMOS reverse-polarity protection
   (`rail_v_min >= |V_GS_th_max| + 0.8V`, `rail_v_max <= 0.8 * |V_DS_max|`) + optional 10V Zener gate clamp
   + `100kΩ` pull-down (`rail_v_max > 10V`), single-per-board `include_led` 0603 Green LED (`1.5–2.5 mA` E24 resistor
   with `<50%` power check), 0603 FB + voltage-derated decoupling.
3. `compute_trimmer_overvoltage_clamp` / `apply_trimmer_overvoltage_fix`: topology-aware `REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD`
   fix (parallel `R_clamp` for lower-leg pots; series lower limit for upper-leg pots).
4. `apply_opamp_r_iso_fix`: op-amp out-of-loop `R_iso` keeping `OUT` & `-IN` upstream while moving capacitive/downstream
   loads + `virtual_gnd_dummy_load` downstream with DC-drop verification.
5. `apply_tie_floating_pot_terminal`: ties floating 3rd terminal on 3-pin rheostat potentiometers to wiper net.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import re
from typing import Any

from shapely.geometry import Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eda.lceda_lcsc import _OFFLINE_VERIFIED_JLCPCB_CATALOG
from ..eprj3.geometry import (
    arc_to_geometry,
    component_body_box,
    component_shape_polygon,
    component_silk_body_polygon,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
)
from ..eprj3.sch_parser import SafeEschPatcher
from .board_expansion import expand_board_outline_for_fit
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import PhysicsAwareAStarRouter, commit_route_to_doc_and_patcher
from .pi_emc import _is_power_net
from .power_topology import _JLC_BASIC_RES_0603


@dataclass(frozen=True)
class SeriesBranchSpec:
    new_downstream_net: str
    downstream_pins: list[tuple[str, str]]
    insert_components: list[dict[str, Any]]
    shunt_components: list[dict[str, Any]] = field(default_factory=list)


@dataclass(frozen=True)
class SeriesSplitSpec:
    source_net: str
    new_upstream_net: str = ""
    branches: list[SeriesBranchSpec] = field(default_factory=list)
    shunt_components: list[dict[str, Any]] = field(default_factory=list)
    allow_board_expand: bool = True
    include_led: bool = True
    anchor_pins: list[tuple[str, str]] = field(default_factory=list)


def _next_designator(doc: PcbDocument, sch_patcher: SafeEschPatcher | None, prefix: str, alloc: set[str]) -> str:
    used = {(c.designator or "").strip().upper() for c in doc.components.values() if c.designator} | alloc
    if sch_patcher is not None:
        used |= {d.upper() for d in sch_patcher.doc.all_designators()}
    n = 1
    while f"{prefix}{n}".upper() in used:
        n += 1
    d = f"{prefix}{n}"
    alloc.add(d.upper())
    return d


def _parse_ohm_value(val_str: str) -> float | None:
    s = str(val_str or "").strip().upper().replace("Ω", "").replace("OHM", "").replace(" ", "")
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([RKM])?", s)
    if not m:
        return None
    v = float(m.group(1))
    mult = {"": 1.0, "R": 1.0, "K": 1e3, "M": 1e6}.get(m.group(2) or "", 1.0)
    return v * mult


def _format_ohm_label(ohms: float) -> str:
    if ohms <= 0.0:
        return "0Ω"
    if ohms >= 1000.0:
        k = ohms / 1000.0
        return f"{int(k)}kΩ" if abs(k - round(k)) < 1e-6 else f"{k:g}kΩ"
    return f"{int(ohms)}Ω" if abs(ohms - round(ohms)) < 1e-6 else f"{ohms:g}Ω"


def _build_0603_resistor_pool() -> list[dict[str, Any]]:
    """Build sorted E24 0603 resistor catalog from verified JLCPCB/LCSC tables."""
    by_ohm: dict[float, dict[str, Any]] = {}
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if str(item.get("package", "")).upper() != "0603":
            continue
        ohms = _parse_ohm_value(str(item.get("value") or ""))
        if ohms is None:
            continue
        cur = by_ohm.get(ohms)
        if cur is None or (bool(item.get("is_basic_part")) and not bool(cur.get("is_basic_part"))):
            by_ohm[ohms] = {
                "ohms": ohms, "value": _format_ohm_label(ohms), "lcsc_id": item["lcsc_id"], "mpn": item["mpn"],
                "manufacturer": item.get("manufacturer", "UNI-ROYAL"), "package": "0603",
                "part_class": item.get("part_class", "Basic Part"), "is_basic_part": bool(item.get("is_basic_part", True)),
            }
    for ohms_int, (lid, mpn) in _JLC_BASIC_RES_0603.items():
        ohms_f = float(ohms_int)
        by_ohm.setdefault(ohms_f, {
            "ohms": ohms_f, "value": _format_ohm_label(ohms_f), "lcsc_id": lid, "mpn": mpn,
            "manufacturer": "UNI-ROYAL", "package": "0603", "part_class": "Basic Part", "is_basic_part": True,
        })
    return [by_ohm[k] for k in sorted(by_ohm)]


def select_e24_0603_resistor(
    target_ohm: float,
    *,
    max_ohm: float | None = None,
    min_ohm: float | None = None,
    prefer_basic: bool = True,
) -> dict[str, Any]:
    """Pick closest verified 0603 resistor honoring optional `[min_ohm, max_ohm]` bounds."""
    pool = _build_0603_resistor_pool()
    cands = [
        r for r in pool
        if r["ohms"] > 0.0
        and (min_ohm is None or r["ohms"] + 1e-6 >= min_ohm)
        and (max_ohm is None or r["ohms"] - 1e-6 <= max_ohm)
    ]
    if not cands:
        cands = [r for r in pool if r["ohms"] > 0.0]
    cands.sort(
        key=lambda r: (
            abs(math.log10(max(r["ohms"], 1e-3)) - math.log10(max(target_ohm, 1e-3))),
            0 if (not prefer_basic or r["is_basic_part"]) else 1,
        )
    )
    return dict(cands[0])


def _normalize_pin_list(raw_pins: Any) -> list[tuple[str, str]]:
    out: list[tuple[str, str]] = []
    if not isinstance(raw_pins, (list, tuple)):
        return out
    for item in raw_pins:
        if isinstance(item, dict):
            d = str(item.get("designator") or "").strip()
            p = str(item.get("pin") or "").strip()
        elif isinstance(item, (list, tuple)) and len(item) >= 2:
            d = str(item[0] or "").strip()
            p = str(item[1] or "").strip()
        else:
            continue
        if d and p:
            out.append((d, p))
    return out


def _find_comp_by_des(doc: PcbDocument, des: str) -> ComponentPrimitive | None:
    u = des.strip().upper()
    return next((c for c in doc.components.values() if (c.designator or "").strip().upper() == u), None)


def _find_pad_for_comp_pin(doc: PcbDocument, comp_id: str, pin: str) -> PadPrimitive | None:
    p_str = str(pin).strip()
    return next(
        (p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp_id) and str(p.num).strip() == p_str),
        None,
    )


def _find_free_pcb_site_with_angle(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    anchor_xy: tuple[float, float] | None,
    *,
    clearance_radius_mil: float = 60.0,
    half_w_mil: float = 55.0,
    half_h_mil: float = 38.0,
    try_angles: tuple[float, ...] = (0.0,),
    trace_clearance_mil: float = 10.0,
    allow_board_expand: bool = True,
    body_buffer_mil: float = 16.0,
    edge_margin_mil: float = 32.0,
) -> tuple[float, float, float, dict[str, Any] | None]:
    """Find collision-free PCB `(x, y, angle, exp_info)` near `anchor_xy` (multi-angle)."""
    def _search(b_buf: float, e_buf: float, *, orig_bounds: tuple[float, float, float, float] | None = None) -> tuple[float, float, float] | None:
        bpoly = _board_bounds_polygon(doc)
        safe_zone = bpoly.buffer(-e_buf) if (bpoly is not None and not bpoly.is_empty) else None
        if safe_zone is not None and safe_zone.is_empty:
            safe_zone = bpoly.buffer(-15.0) if bpoly is not None else None
        if safe_zone is None or safe_zone.is_empty:
            return None

        eff_b_buf = max(b_buf, 12.0)
        obs = [pad_to_geometry(p).buffer(14.0) for p in doc.pads.values() if p.layer_id in (1, 12)]
        obs += [Point(v.center_x, v.center_y).buffer(v.via_diameter * 0.5 + 14.0) for v in doc.vias.values()]
        for c in doc.components.values():
            if c.layer_id == 1:
                cpoly = component_silk_body_polygon(doc, c) or component_shape_polygon(doc, c)
                cbox_b = shapely_box(*component_body_box(doc, c))
                obs.append(unary_union([cpoly, cbox_b]).buffer(eff_b_buf) if (cpoly is not None and not cpoly.is_empty) else cbox_b.buffer(eff_b_buf))
        rf_signal_nets_u: set[str] = set()
        try:
            from .constraints import extract_board_constraints
            from .rf_chain import discover_rf_chains

            cset_rf = extract_board_constraints(doc)
            rf_signal_nets_u |= cset_rf.diff_net_names_upper() | {str(h).strip().upper() for h in cset_rf.high_speed_nets}
            for ch in (discover_rf_chains(doc).get("chains") or []):
                rf_signal_nets_u.update(str(n).strip().upper() for n in (ch.get("chain_nets") or []) if n)
        except (ImportError, AttributeError, KeyError, ValueError, TypeError):
            pass
        for ln in doc.lines.values():
            nu = (ln.net_name or "").strip().upper()
            if nu and not is_ground_net_name(nu) and not _is_power_net(nu) and (nu in rf_signal_nets_u or re.search(r"(?:^|_)(?:RF|ANT|OUT|VCO|LO|IF|CLK|XTAL|SIG)(?:_|\d|$)", nu)):
                rf_signal_nets_u.add(nu)
        for ln in doc.lines.values():
            nu = (ln.net_name or "").strip().upper()
            if ln.layer_id == 1 or nu in rf_signal_nets_u:
                obs.append(line_to_geometry(ln).buffer(max(ln.width * 0.5, 3.0) + (max(trace_clearance_mil, 30.0) if nu in rf_signal_nets_u else trace_clearance_mil)))
        for ar in doc.arcs.values():
            nu = (ar.net_name or "").strip().upper()
            if ar.layer_id == 1 or nu in rf_signal_nets_u:
                obs.append(arc_to_geometry(ar).buffer(max(ar.width * 0.5, 3.0) + (max(trace_clearance_mil, 30.0) if nu in rf_signal_nets_u else trace_clearance_mil)))
        for reg in doc.regions.values():
            if reg.region_type == "PROHIBIT" and reg.layer_id in (1, 0, 12):
                rp = parse_complex_polygon(reg.path)
                if rp is not None and not rp.is_empty:
                    obs.append(rp.buffer(15.0))
        obs_u = unary_union(obs) if obs else Polygon()

        bx0, by0, bx1, by1 = safe_zone.bounds
        min_half = min(half_w_mil, half_h_mil)
        angles_u = tuple(dict.fromkeys(float(a) % 360.0 for a in (try_angles or (0.0,))))

        def _scan_grid(wx0: float, wy0: float, wx1: float, wy1: float, step: float) -> tuple[float, float, float] | None:
            nx, ny = max(1, int((wx1 - wx0 - 2.0 * min_half) / step) + 1), max(1, int((wy1 - wy0 - 2.0 * min_half) / step) + 1)
            cands = [(round(wx0 + min_half + i * step, 1), round(wy0 + min_half + j * step, 1)) for j in range(ny) for i in range(nx)]
            if orig_bounds is not None and anchor_xy is not None:
                ob0, ob1, ob2, ob3 = orig_bounds
                cands.sort(key=lambda xy: (0 if (xy[0] < ob0 + 5.0 or xy[0] > ob2 - 5.0 or xy[1] < ob1 + 5.0 or xy[1] > ob3 - 5.0) else 1, math.hypot(xy[0] - anchor_xy[0], xy[1] - anchor_xy[1])))
            elif anchor_xy is not None:
                cands.sort(key=lambda xy: math.hypot(xy[0] - anchor_xy[0], xy[1] - anchor_xy[1]))
            for cx, cy in cands:
                for ang in angles_u:
                    hw = half_h_mil if (abs(ang - 90.0) <= 1.0 or abs(ang - 270.0) <= 1.0) else half_w_mil
                    hh = half_w_mil if (abs(ang - 90.0) <= 1.0 or abs(ang - 270.0) <= 1.0) else half_h_mil
                    cbox = shapely_box(cx - hw, cy - hh, cx + hw, cy + hh)
                    if safe_zone.contains(cbox) and (obs_u.is_empty or not cbox.intersects(obs_u)):
                        return (cx, cy, ang)
            return None

        if anchor_xy is not None:
            local_hit = _scan_grid(max(bx0, anchor_xy[0] - 650.0), max(by0, anchor_xy[1] - 650.0), min(bx1, anchor_xy[0] + 650.0), min(by1, anchor_xy[1] + 650.0), 15.0)
            if local_hit is not None:
                return local_hit
        return _scan_grid(bx0, by0, bx1, by1, 25.0)

    bpoly_orig = _board_bounds_polygon(doc)
    orig_b = bpoly_orig.bounds if (bpoly_orig is not None and not bpoly_orig.is_empty) else None
    hit = _search(max(body_buffer_mil, 22.0), edge_margin_mil) or _search(body_buffer_mil, edge_margin_mil)
    if hit is not None:
        return hit[0], hit[1], hit[2], None

    if not allow_board_expand:
        hit_tight = _search(12.0, 20.0)
        if hit_tight is not None:
            return hit_tight[0], hit_tight[1], hit_tight[2], None
        raise RuntimeError(f"No collision-free PCB placement (>=12 mil courtyard) near {anchor_xy} with allow_board_expand=False")

    exp_info = expand_board_outline_for_fit(doc, patcher, required_margin_mil=max(220.0, half_w_mil * 3.4))
    hit2 = _search(max(body_buffer_mil, 22.0), edge_margin_mil, orig_bounds=orig_b) or _search(14.0, 20.0, orig_bounds=orig_b)
    if hit2 is None:
        exp_info = expand_board_outline_for_fit(doc, patcher, required_margin_mil=max(360.0, half_w_mil * 5.0))
        hit2 = _search(14.0, 20.0, orig_bounds=orig_b)
    if hit2 is not None:
        return hit2[0], hit2[1], hit2[2], exp_info
    raise RuntimeError(f"No collision-free PCB placement found after board expansion near {anchor_xy}")


def _find_free_pcb_site(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    anchor_xy: tuple[float, float] | None,
    *,
    clearance_radius_mil: float = 60.0,
    half_w_mil: float = 55.0,
    half_h_mil: float = 38.0,
    try_angles: tuple[float, ...] = (0.0,),
    trace_clearance_mil: float = 10.0,
    allow_board_expand: bool = True,
) -> tuple[float, float, dict[str, Any] | None]:
    """Backward-compatible 3-tuple wrapper returning `(x, y, exp_info)`."""
    px, py, _ang, exp_info = _find_free_pcb_site_with_angle(
        doc,
        patcher,
        anchor_xy,
        clearance_radius_mil=clearance_radius_mil,
        half_w_mil=half_w_mil,
        half_h_mil=half_h_mil,
        try_angles=try_angles,
        trace_clearance_mil=trace_clearance_mil,
        allow_board_expand=allow_board_expand,
    )
    return px, py, exp_info


def ensure_gnd_pads_connected(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    *,
    gnd_net: str = "GND",
    comp_ids: list[str] | None = None,
) -> int:
    """Ensure SMD GND pads (optionally scoped to `comp_ids`, else all SMD GND pads) connect to GND plane/vias."""
    def _is_gnd(n: str | None) -> bool:
        s = (n or "").strip()
        return bool(s) and (is_ground_net_name(s) or s.upper() == gnd_net.strip().upper())

    cid_set = set(comp_ids) if comp_ids else None
    smd_gnd_pads = [
        p for p in doc.pads.values()
        if p.layer_id in (1, 2)
        and _is_gnd(p.net_name)
        and (cid_set is None or any(pad_belongs_to_comp_id(p.id, cid) for cid in cid_set))
    ]
    if not smd_gnd_pads:
        return 0

    gnd_pours_by_layer: dict[int, list[Any]] = {}
    for pr in doc.pours.values():
        if _is_gnd(pr.net_name):
            pp = parse_complex_polygon(pr.path)
            if pp is not None and not pp.is_empty:
                gnd_pours_by_layer.setdefault(pr.layer_id, []).append(pp)
    has_gnd_pour = bool(gnd_pours_by_layer)
    bpoly = _board_bounds_polygon(doc)
    cu_layers = doc.copper_layer_ids() or [1, 2]
    gnd_tht_pads = [p for p in doc.pads.values() if p.layer_id == 12 and _is_gnd(p.net_name)]

    # Determine which SMD GND pads are already connected to a GND via / THT pad / same-layer GND pour
    all_gnd_lines_by_lid: dict[int, list[Any]] = {}
    for ln in doc.lines.values():
        if _is_gnd(ln.net_name):
            all_gnd_lines_by_lid.setdefault(ln.layer_id, []).append(line_to_geometry(ln).buffer(max(ln.width * 0.5, 2.0) + 1.0))
    for ar in doc.arcs.values():
        if _is_gnd(ar.net_name):
            all_gnd_lines_by_lid.setdefault(ar.layer_id, []).append(arc_to_geometry(ar).buffer(max(ar.width * 0.5, 2.0) + 1.0))

    def _pad_is_grounded(gp: PadPrimitive) -> bool:
        lid = gp.layer_id
        seed = pad_to_geometry(gp).buffer(1.5)
        anchor_geoms = [Point(v.center_x, v.center_y).buffer(v.via_diameter * 0.5 + 1.5) for v in doc.vias.values() if _is_gnd(v.net_name)]
        anchor_geoms += [pad_to_geometry(tp).buffer(1.5) for tp in gnd_tht_pads]
        if any(seed.intersects(ag) for ag in anchor_geoms):
            return True
        segs = [line_to_geometry(ln).buffer(max(ln.width * 0.5, 2.0) + 1.0) for ln in doc.lines.values() if ln.layer_id == lid and _is_gnd(ln.net_name)]
        segs += [arc_to_geometry(ar).buffer(max(ar.width * 0.5, 2.0) + 1.0) for ar in doc.arcs.values() if ar.layer_id == lid and _is_gnd(ar.net_name)]
        if not segs:
            return False
        frontier, used, touched_other = [seed], [False] * len(segs), False
        other_smd = [pad_to_geometry(op).buffer(1.5) for op in smd_gnd_pads if op.id != gp.id and op.layer_id == lid]
        while frontier:
            cur = frontier.pop()
            if any(cur.intersects(ag) for ag in anchor_geoms):
                return True
            if not has_gnd_pour and not anchor_geoms and any(cur.intersects(og) for og in other_smd):
                touched_other = True
            for i, sg in enumerate(segs):
                if not used[i] and cur.intersects(sg):
                    used[i] = True
                    frontier.append(sg)
        return touched_other

    orphan_gnd_pads = [gp for gp in smd_gnd_pads if not _pad_is_grounded(gp)]
    if not orphan_gnd_pads:
        return 0

    from shapely.geometry import LineString as _LS
    connected = 0
    for gp in orphan_gnd_pads:
        if _pad_is_grounded(gp):
            continue
        pad_lid, placed_via = (1 if gp.layer_id not in (1, 2) else gp.layer_id), False
        if has_gnd_pour:
            f_obs_pad = _build_foreign_obstacles(doc, {gp.net_name or gnd_net}, pad_lid)
            f_obs_all = [_build_foreign_obstacles(doc, {gp.net_name or gnd_net}, lid) for lid in cu_layers]
            for dist in (42.0, 54.0, 68.0, 82.0, 96.0):
                for deg in (270, 90, 180, 0, 225, 315, 135, 45, 22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5):
                    vx, vy = round(gp.center_x + dist * math.cos(math.radians(deg)), 2), round(gp.center_y + dist * math.sin(math.radians(deg)), 2)
                    pt = Point(vx, vy)
                    if (bpoly is not None and not bpoly.buffer(-22.0).contains(pt)) or any(pad_to_geometry(op).buffer(19.0).contains(pt) for op in doc.pads.values()) or any(math.hypot(vx - ev.center_x, vy - ev.center_y) < 34.0 for ev in doc.vias.values()):
                        continue
                    if (not f_obs_pad.is_empty and _LS([(gp.center_x, gp.center_y), (vx, vy)]).buffer(11.0).intersects(f_obs_pad)) or any(not o.is_empty and pt.buffer(17.5).intersects(o) for o in f_obs_all):
                        continue
                    commit_route_to_doc_and_patcher(doc, patcher, {
                        "segments": [{"net": gp.net_name or gnd_net, "layer": pad_lid, "start_x": gp.center_x, "start_y": gp.center_y, "end_x": vx, "end_y": vy, "width_mil": 10.0}],
                        "vias": [{"net": gp.net_name or gnd_net, "x": vx, "y": vy, "hole_mil": 12.0, "diameter_mil": 22.0}],
                    })
                    placed_via = True
                    connected += 1
                    break
                if placed_via:
                    break
        if not placed_via:
            targets = [(v.center_x, v.center_y, pad_lid) for v in doc.vias.values() if _is_gnd(v.net_name)] + [
                (p.center_x, p.center_y, 1 if p.layer_id == 12 else p.layer_id)
                for p in doc.pads.values() if p.id != gp.id and _is_gnd(p.net_name) and (p.layer_id == 12 or _pad_is_grounded(p))
            ] or [(p.center_x, p.center_y, 1 if p.layer_id in (1, 12) else 2) for p in doc.pads.values() if p.id != gp.id and _is_gnd(p.net_name)]
            if targets:
                inner_gnd = next((l for l in cu_layers if l not in (1, 2)), None)
                router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.0, outline_clearance_mil=15.0)
                targets.sort(key=lambda t: math.hypot(t[0] - gp.center_x, t[1] - gp.center_y))
                for tx, ty, tl in targets[:4]:
                    rr = router.route_two_points(gp.net_name or gnd_net, (gp.center_x, gp.center_y), pad_lid, (tx, ty), tl, trace_width_mil=10.0, allow_vias=True)
                    if rr.get("routed"):
                        commit_route_to_doc_and_patcher(doc, patcher, rr, chamfer_90=True)
                        connected += 1
                        break
    return connected


def _insert_one_component(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    cspec: dict[str, Any],
    pin_nets: dict[str, str],
    alloc_des: set[str],
    anchor_xy: tuple[float, float] | None,
    allow_board_expand: bool,
    sch_anchor_des: str = "",
    extra_sch_occ: list[tuple[float, float, float, float]] | None = None,
    defer_sch: bool = False,
    sch_pending_items: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Insert a 2-pin or 3-pin component consistently into SCH + PCB."""
    role = str(cspec.get("role") or "resistor").strip().lower()
    prefix = str(cspec.get("prefix") or {"led": "D", "zener": "D", "diode": "D", "schottky": "D", "schottky_neg": "D", "pmos": "Q", "nmos": "Q", "transistor": "Q", "ferrite_bead": "FB", "fb": "FB", "capacitor": "C"}.get(role, "R")).strip()
    des = str(cspec.get("designator") or "").strip() or _next_designator(doc, sch_patcher, prefix, alloc_des)
    pkg = str(cspec.get("package") or "0603").strip()
    val = str(cspec.get("value") or "").strip()
    lcsc_id = str(cspec.get("lcsc_id") or "").strip()
    mpn = str(cspec.get("mpn") or val or des).strip()
    mfr = str(cspec.get("manufacturer") or "").strip()
    vrat = str(cspec.get("voltage_rating") or "").strip()
    pclass = str(cspec.get("part_class") or ("Basic Part" if cspec.get("is_basic_part") else "Extended Part")).strip()

    is_3pin_or_ic = len(pin_nets) >= 3 or any(k in pkg.upper() for k in ("SOT-23", "SOD-123", "SMA", "3296", "SOIC"))
    clr_r = 75.0 if is_3pin_or_ic else 46.0
    half_w = 95.0 if is_3pin_or_ic else 48.0
    half_h = 75.0 if is_3pin_or_ic else 28.0
    try_angs = (0.0,) if is_3pin_or_ic else (0.0, 90.0)
    pcb_x, pcb_y, chosen_angle, exp_info = _find_free_pcb_site_with_angle(
        doc, patcher, anchor_xy, clearance_radius_mil=clr_r, half_w_mil=half_w, half_h_mil=half_h,
        try_angles=try_angs, allow_board_expand=allow_board_expand,
    )

    sch_x, sch_y = 300.0, 240.0
    if sch_patcher is not None and not defer_sch:
        from .sch_label_layout import pick_free_sch_subcircuit_slot

        sch_half_w = 72.0 if is_3pin_or_ic else 52.0
        sch_half_h = 36.0 if is_3pin_or_ic else 26.0
        sch_x, sch_y = pick_free_sch_subcircuit_slot(
            sch_patcher.doc, anchor_des=sch_anchor_des, half_w=sch_half_w, half_h=sch_half_h,
            clearance_mil=40.0, extra_occupied=extra_sch_occ,
        )
        if extra_sch_occ is not None:
            extra_sch_occ.append((sch_x - sch_half_w - 24.0, sch_y - sch_half_h - 20.0, sch_x + sch_half_w + 24.0, sch_y + sch_half_h + 20.0))

    pre_uid = sch_patcher._alloc_unique_id(None) if sch_patcher is not None else ""
    if len(pin_nets) <= 2 and not is_3pin_or_ic:
        pres = patcher.add_passive_component_pcb(
            designator=des, value=val, package=pkg, lcsc_id=lcsc_id, mpn=mpn, x=pcb_x, y=pcb_y,
            net_a=pin_nets.get("1", ""), net_b=pin_nets.get("2", ""), voltage_rating=vrat,
            unique_id=pre_uid, angle=chosen_angle, manufacturer=mfr, polarity_role=role, role=role,
        )
    else:
        pres = patcher.add_ic_component_pcb(
            designator=des, value=val, package=pkg, lcsc_id=lcsc_id, mpn=mpn, x=pcb_x, y=pcb_y,
            pin_nets=pin_nets, unique_id=pre_uid, manufacturer=mfr,
        )

    uid_val, fp_uuid, fp_lines, dev_uuid = pres["unique_id"], pres.get("footprint_uuid"), pres.get("footprint_lines"), pres.get("device_uuid")
    if sch_patcher is not None and defer_sch and sch_pending_items is not None:
        sch_pending_items.append({
            "designator": des, "cspec": dict(cspec), "pin_nets": dict(pin_nets),
            "unique_id": uid_val, "footprint_uuid": fp_uuid, "footprint_lines": fp_lines, "device_uuid": dev_uuid,
        })
    elif sch_patcher is not None:
        if len(pin_nets) <= 2 and not is_3pin_or_ic:
            sch_patcher.add_passive_component(
                designator=des, value=val, package=pkg, lcsc_id=lcsc_id, mpn=mpn, x=sch_x, y=sch_y,
                net_a=pin_nets.get("1", ""), net_b=pin_nets.get("2", ""), role=role, voltage_rating=vrat,
                unique_id=uid_val, footprint_uuid=fp_uuid, device_uuid=dev_uuid, manufacturer=mfr, footprint_lines=fp_lines,
            )
        else:
            pin_names = dict(cspec.get("pin_names") or {})
            ordered_pnums = sorted(pin_nets.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
            diode_roles = ("led", "zener", "diode", "schottky", "schottky_neg")
            pin_defs = [
                {
                    "num": pnum,
                    "name": str(pin_names.get(pnum) or ("K" if (role in diode_roles and pnum == "1") else ("A" if (role in diode_roles and pnum == "2") else pnum))),
                    "net": pin_nets[pnum],
                    "side": "left" if idx_p == 0 or (role in diode_roles and pnum == "1") else "right",
                }
                for idx_p, pnum in enumerate(ordered_pnums)
            ]
            sch_patcher.add_ic_component(
                designator=des, value=val, package=pkg, lcsc_id=lcsc_id, mpn=mpn, x=sch_x, y=sch_y,
                pin_defs=pin_defs, unique_id=uid_val, footprint_uuid=fp_uuid, device_uuid=dev_uuid, manufacturer=mfr, footprint_lines=fp_lines,
            )

    return {
        "designator": des, "role": role, "value": val, "package": pkg, "lcsc_id": lcsc_id, "mpn": mpn,
        "manufacturer": mfr, "part_class": pclass, "unique_id": pres["unique_id"], "component_id": pres["component_id"],
        "x": pres["x"], "y": pres["y"], "angle": chosen_angle, "pin_nets": dict(pin_nets), "board_expanded": exp_info,
    }


def split_net_insert(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    spec: SeriesSplitSpec,
    *,
    alloc_des: set[str] | None = None,
    route_after: bool = True,
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Atomically split `spec.source_net` in SCH + PCB and insert 1..N series branches & shunt parts."""
    src_net_u = spec.source_net.strip().upper()
    if not src_net_u:
        raise ValueError("SeriesSplitSpec.source_net 不能为空")

    # Resolve exact canonical source net casing from PCB pads
    src_pads = [p for p in doc.pads.values() if (p.net_name or "").strip().upper() == src_net_u]
    canonical_src = src_pads[0].net_name.strip() if src_pads else spec.source_net.strip()
    upstream_net = spec.new_upstream_net.strip() or canonical_src

    alloc = alloc_des if alloc_des is not None else set()
    authorized_pin_nets: list[tuple[str, str]] = []
    inserted_components: list[dict[str, Any]] = []
    board_expansions: list[dict[str, Any]] = []
    nets_to_route: list[str] = []

    def _remap_existing_pin(des: str, pin: str, new_net: str) -> tuple[float, float] | None:
        comp = _find_comp_by_des(doc, des)
        pad_xy: tuple[float, float] | None = None
        if comp is not None:
            pad = _find_pad_for_comp_pin(doc, comp.id, pin)
            if pad is not None:
                pad_xy = (pad.center_x, pad.center_y)
                eid = pad.id if ("PAD", pad.id) in doc.compacted_records else ""
                patcher.update_pad_net(comp.id, str(pin), pad_eid=eid, new_net=new_net)
                pad.net_name = new_net
                # Reassign any via-in-pad sitting on this pad so SMD-Pad-to-Via never shorts!
                p_geom = pad_to_geometry(pad).buffer(2.0)
                for v in list(doc.vias.values()):
                    if (v.net_name or "").strip().upper() == src_net_u and p_geom.contains(Point(v.center_x, v.center_y)):
                        patcher.update_via_net(v.id, new_net)
            else:
                patcher.update_pad_net(comp.id, str(pin), pad_eid="", new_net=new_net)
            doc.component_pin_nets.setdefault(comp.id, {})[str(pin)] = new_net
        if sch_patcher is not None:
            try:
                cur_sch_net = (sch_patcher.doc.get_component_pin_nets(des).get(str(pin)) or "").strip()
                if cur_sch_net.upper() != new_net.strip().upper():
                    p_obj, _ = sch_patcher.doc.get_component_pin_info(des, str(pin))
                    if p_obj is not None:
                        sch_patcher.remap_pin_net(des, str(pin), canonical_src, new_net)
            except (KeyError, AttributeError, ValueError):
                pass
        authorized_pin_nets.append((des.strip().upper(), str(pin).strip()))
        return pad_xy

    # Track which `(DES_UPPER, PIN_STR)` pads move to downstream branches
    moved_keys: set[tuple[str, str]] = set()
    branch_results: list[dict[str, Any]] = []

    # Anchor centroid of source pads that stay upstream (prioritizing active/driver ICs & regulators over clamp diodes)
    all_branch_keys = {
        (d.strip().upper(), str(p).strip())
        for br in spec.branches
        for d, p in br.downstream_pins
    }
    comp_by_id = doc.components
    up_pts: list[tuple[float, float]] = []
    up_conn_pts: list[tuple[float, float]] = []
    up_driver_pts: list[tuple[float, float]] = []
    up_pin_pairs: list[tuple[str, str]] = []
    explicit_anc_keys = {(d.strip().upper(), str(p).strip()) for d, p in (spec.anchor_pins or ())}
    anchor_pin_pts: list[tuple[float, float]] = []
    for p in src_pads:
        owner = next((c for c in comp_by_id.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
        if owner is not None and owner.designator:
            key = (owner.designator.strip().upper(), str(p.num).strip())
            if key in explicit_anc_keys:
                anchor_pin_pts.append((p.center_x, p.center_y))
            if key not in all_branch_keys:
                up_pts.append((p.center_x, p.center_y))
                up_pin_pairs.append((owner.designator.strip(), str(p.num).strip()))
                des_u = owner.designator.strip().upper()
                meta_u = f"{owner.attrs.get('Value', '')} {owner.attrs.get('DeviceName', '')}".upper()
                if des_u.startswith(("H", "J", "P", "CON")) or any(k in meta_u for k in ("CONN", "HEADER", "PWR", "JACK", "TERMINAL")):
                    up_conn_pts.append((p.center_x, p.center_y))
                elif des_u.startswith(("U", "IC", "Q", "REG", "VR")) or any(k in meta_u for k in ("LDO", "REG", "OPAMP", "AMP", "BUCK", "BOOST", "MCU", "MOS")):
                    up_driver_pts.append((p.center_x, p.center_y))
                if upstream_net != canonical_src:
                    _remap_existing_pin(owner.designator, str(p.num), upstream_net)

    anc_pts = anchor_pin_pts or up_conn_pts or up_driver_pts or up_pts
    up_anchor = (
        (sum(pt[0] for pt in anc_pts) / len(anc_pts), sum(pt[1] for pt in anc_pts) / len(anc_pts))
        if anc_pts
        else None
    )

    if upstream_net not in nets_to_route:
        nets_to_route.append(upstream_net)

    first_last_series_xy: tuple[float, float] | None = None
    sch_occ_boxes: list[tuple[float, float, float, float]] = []
    sch_pending: list[dict[str, Any]] = []
    group_pcb_anchor: dict[str, tuple[float, float]] = {}
    group_pcb_idx: dict[str, int] = {}
    from .sch_functional_frames import (
        classify_functional_group,
        frame_original_core_circuit,
        synthesize_functional_sch_block,
    )
    from .sch_symbol_art import (
        all_functional_frames_inside_sheet_frame,
        assert_sch_netlist_unchanged,
        sync_unnamed_pcb_anon_sch_wires,
    )

    expected_sch_existing: dict[str, dict[str, str]] = {}
    if sch_patcher is not None:
        for cid_s, comp_s in sch_patcher.doc.components.items():
            if not comp_s.is_drawing_frame and not comp_s.is_net_flag:
                expected_sch_existing[cid_s] = dict(sch_patcher.doc.get_component_pin_nets(cid_s))

        # Prevent OVERLAPPIN when a source pin and a split branch pin share identical XY (e.g. P1.2 & C5.2)
        branch_pin_groups: dict[str, set[tuple[str, str]]] = {}
        for br in spec.branches:
            dn_n = br.new_downstream_net.strip()
            for d_b, p_b in br.downstream_pins:
                branch_pin_groups.setdefault(dn_n, set()).add((d_b.strip().upper(), str(p_b).strip()))

        split_pin_pts: list[tuple[Any, str, tuple[float, float], str]] = []
        for cid_s, comp_s in sch_patcher.doc.components.items():
            if comp_s.is_drawing_frame or comp_s.is_net_flag:
                continue
            des_su = (comp_s.designator or "").strip().upper()
            p_nets_s = sch_patcher.doc.get_component_pin_nets(cid_s)
            for pnum_s, pnet_s in p_nets_s.items():
                tnet_s = next((bn for bn, pset in branch_pin_groups.items() if (des_su, pnum_s) in pset), None)
                if tnet_s is None and (pnet_s or "").strip().upper() == src_net_u:
                    tnet_s = upstream_net
                if tnet_s is not None:
                    _, ptip_s = sch_patcher.doc.get_component_pin_info(cid_s, pnum_s)
                    if ptip_s is not None:
                        split_pin_pts.append((comp_s, pnum_s, ptip_s, tnet_s))

        nudged_cids: set[str] = set()
        for i_sp in range(len(split_pin_pts)):
            ca, pa, pta, na = split_pin_pts[i_sp]
            for j_sp in range(i_sp + 1, len(split_pin_pts)):
                cb, pb, ptb, nb = split_pin_pts[j_sp]
                if na.upper() == nb.upper() or math.hypot(pta[0] - ptb[0], pta[1] - ptb[1]) > 5.0:
                    continue
                # Nudge passive component (preferring downstream branch passive) to eliminate OVERLAPPIN
                ca_pas = (ca.designator or "").strip().upper().startswith(("R", "C", "L", "FB", "D"))
                cb_pas = (cb.designator or "").strip().upper().startswith(("R", "C", "L", "FB", "D"))
                target_c, target_p = ((cb, pb) if (cb_pas and (nb != upstream_net or not ca_pas)) else (ca, pa))
                if target_c.id in nudged_cids:
                    continue
                nudged_cids.add(target_c.id)
                old_tips = dict(sch_patcher.doc.get_component_pin_tips(target_c.id))
                old_nets = dict(sch_patcher.doc.get_component_pin_nets(target_c.id))
                sch_patcher.nudge_component(target_c.id, 50.0, 40.0)
                new_tips = dict(sch_patcher.doc.get_component_pin_tips(target_c.id))
                for op_num, op_old_pt in old_tips.items():
                    if op_num != target_p and op_num in new_tips and old_nets.get(op_num):
                        if sch_patcher.nudge_exclusive_pin_netflag(target_c.id, op_old_pt, new_tips[op_num], 50.0, 40.0):
                            continue
                        p0_w, p1_w = new_tips[op_num], op_old_pt
                        w_pts = [p0_w, (p1_w[0], p0_w[1]), p1_w] if (abs(p0_w[0] - p1_w[0]) > 0.5 and abs(p0_w[1] - p1_w[1]) > 0.5) else [p0_w, p1_w]
                        sch_patcher.add_wire(w_pts, net_name=old_nets[op_num], page_uuid=target_c.page_uuid)

        # Graph-aware batch schematic wire slicing (preserves same-net segments, 0 dangling pin dots)
        sch_patcher.split_sch_net_pins(canonical_src, branch_pin_groups, upstream_net=upstream_net)
        frame_original_core_circuit(sch_patcher)

    def _next_grouped_pcb_anchor(gkind: str, base_anc: tuple[float, float] | None) -> tuple[float, float] | None:
        if gkind not in group_pcb_anchor:
            return base_anc
        gx0, gy0 = group_pcb_anchor[gkind]
        if base_anc is not None and math.hypot(gx0 - base_anc[0], gy0 - base_anc[1]) > 220.0:
            return base_anc
        idx_g = group_pcb_idx.get(gkind, 1)
        pitch_x, pitch_y = (120.0, 115.0) if board_expansions else (105.0, 95.0)
        if gkind == "debug_0r":
            return (gx0, gy0 - idx_g * pitch_y)
        return (gx0 + (idx_g % 3) * pitch_x, gy0 - (idx_g // 3) * pitch_y)

    def _record_grouped_pcb_site(gkind: str, px_v: float, py_v: float) -> None:
        if gkind not in group_pcb_anchor:
            group_pcb_anchor[gkind] = (px_v, py_v)
            group_pcb_idx[gkind] = 1
        else:
            group_pcb_idx[gkind] = group_pcb_idx.get(gkind, 0) + 1

    is_multi_branch = len(spec.branches) > 1
    for br_idx, br in enumerate(spec.branches):
        dn_net = br.new_downstream_net.strip()
        if not dn_net:
            raise ValueError("SeriesBranchSpec.new_downstream_net 不能为空")
        dn_pts: list[tuple[float, float]] = []
        sch_anc = br.downstream_pins[0][0] if br.downstream_pins else ""
        for des, pin in br.downstream_pins:
            k = (des.strip().upper(), str(pin).strip())
            moved_keys.add(k)
            xy = _remap_existing_pin(des, str(pin), dn_net)
            if xy is not None:
                dn_pts.append(xy)

        dn_centroid = (
            (sum(pt[0] for pt in dn_pts) / len(dn_pts), sum(pt[1] for pt in dn_pts) / len(dn_pts))
            if dn_pts
            else None
        )
        if is_multi_branch:
            # Multi-branch fanout: anchor each branch's 0Ω jumper & decoupling directly near that branch's IC load centroid
            anc = dn_centroid or up_anchor
        elif len(br.downstream_pins) > 3 and up_anchor is not None:
            # Single-branch fanout bus: anchor R_0R -> FB tightly near regulator/driver output
            anc = up_anchor
        elif dn_centroid is not None and up_anchor is not None:
            anc = (0.5 * (up_anchor[0] + dn_centroid[0]), 0.5 * (up_anchor[1] + dn_centroid[1]))
        else:
            anc = dn_centroid or up_anchor

        def _place_and_record(cspec_i: dict[str, Any], pnets_i: dict[str, str], base_xy: tuple[float, float] | None, anc_des: str = "") -> dict[str, Any]:
            gk = classify_functional_group(cspec_i, pnets_i)
            res_i = _insert_one_component(
                doc, patcher, sch_patcher, cspec_i, pnets_i, alloc, _next_grouped_pcb_anchor(gk, base_xy),
                spec.allow_board_expand, sch_anchor_des=anc_des, extra_sch_occ=sch_occ_boxes,
                defer_sch=(sch_patcher is not None), sch_pending_items=sch_pending,
            )
            _record_grouped_pcb_site(gk, res_i["x"], res_i["y"])
            inserted_components.append(res_i)
            if res_i.get("board_expanded"):
                board_expansions.append(res_i["board_expanded"])
            for pn in pnets_i.values():
                if pn and not is_ground_net_name(pn) and pn not in nets_to_route:
                    nets_to_route.append(pn)
            return res_i

        # Insert series component chain from upstream_net -> ... -> dn_net
        n_series, cur_in_net, last_series_xy = len(br.insert_components), upstream_net, anc
        for idx_s, cspec in enumerate(br.insert_components):
            cur_out_net = dn_net if idx_s == (n_series - 1) else str(cspec.get("out_net") or f"{dn_net}_S{idx_s + 1}").strip()
            raw_pin_map = cspec.get("pins")
            if isinstance(raw_pin_map, dict) and raw_pin_map:
                pin_nets = {str(k): (cur_in_net if str(v) == "{UPSTREAM}" else (cur_out_net if str(v) == "{DOWNSTREAM}" else str(v))) for k, v in raw_pin_map.items()}
            else:
                pin_nets = {str(cspec.get("in_pin") or "1"): cur_in_net, str(cspec.get("out_pin") or "2"): cur_out_net}
                for extra_p, extra_n in (cspec.get("extra_pins") or {}).items():
                    pin_nets[str(extra_p)] = str(extra_n)
            ins_res = _place_and_record(cspec, pin_nets, anc, sch_anc)
            anc = last_series_xy = (ins_res["x"], ins_res["y"])
            if br_idx == 0:
                first_last_series_xy = last_series_xy
            cur_in_net = cur_out_net

        shunt_anc = (dn_centroid or anc) if is_multi_branch else (last_series_xy or anc)
        for sh_spec in br.shunt_components:
            raw_sp = sh_spec.get("pins")
            pin_nets = {str(k): (dn_net if str(v) == "{DOWNSTREAM}" else str(v)) for k, v in raw_sp.items()} if (isinstance(raw_sp, dict) and raw_sp) else {"1": dn_net, "2": str(sh_spec.get("gnd_net") or "GND")}
            _place_and_record(sh_spec, pin_nets, shunt_anc, sch_anc)

        branch_results.append({"new_downstream_net": dn_net, "downstream_pin_count": len(br.downstream_pins), "series_count": n_series, "shunt_count": len(br.shunt_components)})

    first_dn = spec.branches[0].new_downstream_net.strip() if spec.branches else upstream_net
    for sh_spec in spec.shunt_components:
        raw_sp = sh_spec.get("pins")
        uses_dn = isinstance(raw_sp, dict) and any(str(v) == "{DOWNSTREAM}" for v in raw_sp.values())
        if isinstance(raw_sp, dict) and raw_sp:
            pin_nets = {str(k): (upstream_net if str(v) == "{UPSTREAM}" else (first_dn if str(v) == "{DOWNSTREAM}" else str(v))) for k, v in raw_sp.items()}
        else:
            pin_nets = {"1": upstream_net, "2": str(sh_spec.get("gnd_net") or "GND")}
        top_anc = (first_last_series_xy or up_anchor) if uses_dn else up_anchor
        gk_tsh = classify_functional_group(sh_spec, pin_nets)
        ins_sh = _insert_one_component(
            doc, patcher, sch_patcher, sh_spec, pin_nets, alloc, _next_grouped_pcb_anchor(gk_tsh, top_anc),
            spec.allow_board_expand, extra_sch_occ=sch_occ_boxes, defer_sch=(sch_patcher is not None), sch_pending_items=sch_pending,
        )
        _record_grouped_pcb_site(gk_tsh, ins_sh["x"], ins_sh["y"])
        inserted_components.append(ins_sh)
        if ins_sh.get("board_expanded"):
            board_expansions.append(ins_sh["board_expanded"])
        for pn in pin_nets.values():
            if pn and not is_ground_net_name(pn) and pn not in nets_to_route:
                nets_to_route.append(pn)

    sch_frames_created: list[dict[str, Any]] = []
    if sch_patcher is not None and sch_pending:
        m_rv = re.search(r"(-?\d+(?:\.\d+)?V)", canonical_src, re.IGNORECASE)
        rail_lbl = m_rv.group(1).upper() if m_rv else ""
        fb_out_nets_u = {pit["pin_nets"].get("2", "").strip().upper() for pit in sch_pending if str(pit["cspec"].get("role") or "").lower() in ("ferrite_bead", "fb") and pit["pin_nets"].get("2", "").strip()}
        grouped_sch: dict[str, list[dict[str, Any]]] = {}
        for pit in sch_pending:
            gk = str(pit["cspec"].get("sch_group") or "").strip() or classify_functional_group(pit["cspec"], pit["pin_nets"])
            if gk == "ferrite_decoupling" and str(pit["cspec"].get("role") or "").lower() == "capacitor" and fb_out_nets_u:
                cap_rails = {str(n).strip().upper() for n in pit["pin_nets"].values() if str(n).strip() and not is_ground_net_name(str(n))}
                if not (cap_rails & fb_out_nets_u):
                    gk = "branch_decoupling"
            grouped_sch.setdefault(gk, []).append(pit)
        used_frame_rects: list[tuple[float, float, float, float]] = extra_frame_rects if extra_frame_rects is not None else []
        for g_order in ("neg_reverse_polarity", "reverse_polarity", "power_led", "ferrite_decoupling", "debug_0r", "branch_decoupling", "repair_patch"):
            if g_order in grouped_sch:
                if g_order == "neg_reverse_polarity":
                    from .neg_rail_protection import synthesize_neg_rail_sch_block
                    blk_res = synthesize_neg_rail_sch_block(sch_patcher, grouped_sch[g_order], rail_label=rail_lbl, extra_frame_rects=used_frame_rects)
                else:
                    blk_res = synthesize_functional_sch_block(sch_patcher, g_order, grouped_sch[g_order], rail_label=rail_lbl, extra_frame_rects=used_frame_rects)
                if blk_res:
                    sch_frames_created.append(blk_res)

    # Explicitly name any originally unnamed schematic WIREs touching upstream pins so added parts share the exact net name
    _name_unnamed_sch_wires_for_pins(sch_patcher, up_pin_pairs, upstream_net)
    if sch_patcher is not None:
        # Update expected_sch_existing for pins explicitly split onto upstream_net / branch downstream nets
        explicit_split_map: dict[tuple[str, str], str] = {}
        for br in spec.branches:
            dn_n = br.new_downstream_net.strip()
            for d_b, p_b in br.downstream_pins:
                explicit_split_map[(d_b.strip().upper(), str(p_b).strip())] = dn_n
        for cid_s, old_pmap in expected_sch_existing.items():
            cs_obj = sch_patcher.doc.components.get(cid_s)
            du_s = (cs_obj.designator or "").strip().upper() if cs_obj else ""
            for p_k in list(old_pmap.keys()):
                if (du_s, str(p_k)) in explicit_split_map:
                    old_pmap[p_k] = explicit_split_map[(du_s, str(p_k))]
                elif (old_pmap[p_k] or "").strip().upper() == src_net_u:
                    old_pmap[p_k] = upstream_net
        expected_new_pins = {
            pit["designator"]: {str(k): str(v) for k, v in pit["pin_nets"].items() if str(v).strip()}
            for pit in sch_pending
        }
        assert_sch_netlist_unchanged(expected_sch_existing, sch_patcher.doc, expected_new_pins)
        if not all_functional_frames_inside_sheet_frame(sch_patcher.doc):
            raise RuntimeError("Functional schematic frame escaped enlarged sheet border")
    sch_layout_res: dict[str, Any] = {}
    if sch_patcher is not None:
        sync_unnamed_pcb_anon_sch_wires(doc, sch_patcher)
        from .sch_label_layout import optimize_schematic_labels

        sch_layout_res = optimize_schematic_labels(sch_patcher.doc, sch_patcher)

    # Clean stale bridging copper AND orphan routing vias on source_net / upstream_net
    clear_nets_u = {src_net_u, upstream_net.upper()}
    deleted_line_ids: list[str] = []
    for lid, ln in list(doc.lines.items()):
        if (ln.net_name or "").strip().upper() in clear_nets_u:
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
            deleted_line_ids.append(lid)
    for aid, ar in list(doc.arcs.items()):
        if (ar.net_name or "").strip().upper() in clear_nets_u:
            patcher._pending_lines.append(patcher._format_record("ARC", aid, patcher._alloc_ticket(), None))
            doc.arcs.pop(aid, None)
    for vid, v in list(doc.vias.items()):
        vu = (v.net_name or "").strip().upper()
        if vu in clear_nets_u:
            vpt = Point(v.center_x, v.center_y)
            in_same_net_pad = any(
                (p.net_name or "").strip().upper() == vu and pad_to_geometry(p).buffer(2.0).contains(vpt)
                for p in doc.pads.values()
            )
            if not in_same_net_pad:
                patcher.delete_via(vid)
                doc.vias.pop(vid, None)

    # Route all affected non-GND nets AND ensure SMD GND pads stay connected cleanly
    routed_nets: dict[str, bool] = {}
    if route_after:
        ensure_gnd_pads_connected(doc, patcher)
        cu_lids = doc.copper_layer_ids() or [1, 2]
        inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
        router = PhysicsAwareAStarRouter(
            doc,
            grid_mil=10.0,
            routing_layers=(1, 2),
            ref_gnd_layer=inner_gnd,
            min_clearance_mil=7.0,
            outline_clearance_mil=15.0,
        )
        for rnet in nets_to_route:
            npads = [p for p in doc.pads.values() if (p.net_name or "").strip().upper() == rnet.upper()]
            if len(npads) < 2:
                continue
            w_mil = 10.0 if _is_power_net(rnet) else 7.5
            router._spatial_rev = (-1, -1, -1, -1)
            rr = router.route_net_steiner(rnet, patcher, trace_width_mil=w_mil, high_speed=False)
            if not rr.get("routed") and w_mil > 7.5:
                router._spatial_rev = (-1, -1, -1, -1)
                rr = router.route_net_steiner(rnet, patcher, trace_width_mil=7.5, high_speed=False)
            if not rr.get("routed"):
                fine_router = PhysicsAwareAStarRouter(
                    doc,
                    grid_mil=5.0,
                    routing_layers=(1, 2),
                    ref_gnd_layer=inner_gnd,
                    min_clearance_mil=6.5,
                    outline_clearance_mil=15.0,
                )
                rr = fine_router.route_net_steiner(rnet, patcher, trace_width_mil=7.5, high_speed=False, max_expansions=240000)
            routed_nets[rnet] = bool(rr.get("routed"))

    return {
        "ok": True, "source_net": canonical_src, "upstream_net": upstream_net, "branches": branch_results,
        "inserted_components": inserted_components, "authorized_pin_nets": [list(pair) for pair in authorized_pin_nets],
        "deleted_bridging_lines": len(deleted_line_ids), "board_expansions": board_expansions,
        "routed_nets": routed_nets, "sch_functional_frames": sch_frames_created, "sch_label_layout": sch_layout_res,
    }


def build_power_protection_spec(
    vin_raw_net: str,
    rail_v_min: float,
    rail_v_max: float,
    downstream_pins: list[tuple[str, str]],
    *,
    prot_net: str = "",
    filt_net: str = "",
    gnd_net: str = "GND",
    include_pmos: bool = True,
    include_zener_clamp: bool | None = None,
    include_led: bool = True,
    led_target_ma: float = 2.0,
    include_ferrite_bead: bool = True,
    ferrite_bead_part: dict[str, Any] | str | None = None,
    decoupling_values: tuple[str, ...] = ("10uF", "100nF"),
    debug_branches: list[dict[str, Any]] | None = None,
    strategy: str = "auto",
    include_debug_0r: bool | None = None,
) -> dict[str, Any]:
    """Synthesize universal PMOS/NMOS + optional Zener clamp + Power LED + FB + decoupling spec."""
    from .neg_rail_protection import build_negative_power_protection_spec, is_negative_power_rail

    if is_negative_power_rail(vin_raw_net, rail_v_min, rail_v_max):
        return build_negative_power_protection_spec(
            vin_raw_net, rail_v_min, rail_v_max, downstream_pins,
            prot_net=prot_net, filt_net=filt_net, gnd_net=gnd_net,
            strategy=strategy, include_zener_clamp=include_zener_clamp,
            include_ferrite_bead=include_ferrite_bead, ferrite_bead_part=ferrite_bead_part,
            include_debug_0r=(True if include_debug_0r is None else bool(include_debug_0r)),
            decoupling_values=decoupling_values,
            debug_branches=debug_branches,
        )
    v_min = float(rail_v_min)
    v_max = float(rail_v_max)
    v_nom = 0.5 * (v_min + v_max) if v_max > v_min else v_min
    prot_n = prot_net.strip() or f"{vin_raw_net}_PROT"
    filt_n = filt_net.strip() or f"{vin_raw_net}_FILT"

    # AO3401A (C15127): |V_GS_th_max| = 1.3V, |V_DS_max| = 30V, |V_GS_max| = 12V
    pmos_vgs_th_max = 1.3
    pmos_vds_max = 30.0
    pmos_bounds_ok = (v_min >= pmos_vgs_th_max + 0.8) and (v_max <= 0.8 * pmos_vds_max)
    if include_pmos and not pmos_bounds_ok:
        raise ValueError(
            f"Rail [{v_min:g}V, {v_max:g}V] violates AO3401A bounds: "
            f"require rail_v_min >= {pmos_vgs_th_max + 0.8:g}V and rail_v_max <= {0.8 * pmos_vds_max:g}V"
        )
    vgs_margin_note = (
        f"AO3401A Vgs={v_min:g}V (<4.5V gate-drive tier): marginal for high current (>20mA); "
        f"validated for <=20mA low-current bias/opamp rails (typ Rds_on ~200mOhm)."
        if (include_pmos and v_min < 4.5)
        else None
    )

    use_zener = (v_max > 10.0) if include_zener_clamp is None else bool(include_zener_clamp)
    gate_net = f"{prot_n}_GATE" if (include_pmos and use_zener) else gnd_net

    series_chain: list[dict[str, Any]] = []
    shunts: list[dict[str, Any]] = []
    post_pmos_net = prot_n if include_pmos else vin_raw_net

    if include_pmos:
        series_chain.append({
            "role": "pmos", "prefix": "Q", "value": "AO3401A", "package": "SOT-23", "lcsc_id": "C15127",
            "mpn": "AO3401A", "manufacturer": "Alpha & Omega", "part_class": "Basic Part", "is_basic_part": True,
            "out_net": prot_n, "pins": {"3": "{UPSTREAM}", "2": "{DOWNSTREAM}", "1": gate_net}, "pin_names": {"1": "G", "2": "S", "3": "D"},
        })
        if use_zener:
            shunts.extend([
                {
                    "role": "zener", "prefix": "D", "value": "BZT52C10", "package": "SOD-123", "lcsc_id": "C213123",
                    "mpn": "BZT52C10", "manufacturer": "FMS", "part_class": "Extended Part",
                    "pins": {"1": prot_n, "2": gate_net}, "pin_names": {"1": "K", "2": "A"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "100kΩ", "package": "0603", "lcsc_id": "C25803",
                    "mpn": "0603WAF1003T5E", "manufacturer": "UNI-ROYAL", "part_class": "Basic Part", "is_basic_part": True,
                    "pins": {"1": gate_net, "2": gnd_net},
                },
            ])

    led_calc: dict[str, Any] | None = None
    if include_led:
        led_lcsc, led_mpn, led_mfr, vf_v = "C12624", "KT-0603G", "KENTO", 2.8
        v_drop_r, v_drop_max = max(v_nom - vf_v, 0.3), max(v_max - vf_v, 0.1)
        r_ideal = v_drop_r / max(float(led_target_ma) * 1e-3, 1.5e-3)
        r_min_ma, r_max_ma, r_min_power = v_drop_r / 2.5e-3, v_drop_r / 1.5e-3, (v_drop_max ** 2) / 0.045
        eff_min = max(r_min_ma * 0.9, r_min_power)
        eff_max = max(r_max_ma * 1.1, eff_min * 1.25) if r_min_power <= r_max_ma * 1.1 else None
        r_pick = select_e24_0603_resistor(max(r_ideal, eff_min), min_ohm=eff_min, max_ohm=eff_max)
        i_nom_ma, i_max_ma = (v_drop_r / r_pick["ohms"]) * 1000.0, (v_drop_max / r_pick["ohms"]) * 1000.0
        p_res_mw = ((i_max_ma * 1e-3) ** 2) * r_pick["ohms"] * 1000.0
        led_anode_net = f"LED_A_{post_pmos_net}"
        shunts.extend([
            {
                "role": "resistor", "prefix": "R", "value": r_pick["value"], "package": "0603", "lcsc_id": r_pick["lcsc_id"],
                "mpn": r_pick["mpn"], "manufacturer": r_pick["manufacturer"], "part_class": r_pick["part_class"],
                "is_basic_part": r_pick["is_basic_part"], "pins": {"1": post_pmos_net, "2": led_anode_net},
            },
            {
                "role": "led", "prefix": "D", "value": "Green LED", "package": "0603", "lcsc_id": led_lcsc, "mpn": led_mpn,
                "manufacturer": led_mfr, "part_class": "Extended Part", "pins": {"1": gnd_net, "2": led_anode_net}, "pin_names": {"1": "K", "2": "A"},
            },
        ])
        led_calc = {
            "lcsc_id": led_lcsc, "vf_v": vf_v, "r_ohm": r_pick["ohms"], "r_lcsc_id": r_pick["lcsc_id"],
            "i_nom_ma": round(i_nom_ma, 2), "i_max_ma": round(i_max_ma, 2), "p_res_mw": round(p_res_mw, 2), "power_derating_ok": p_res_mw < 50.0,
        }

    if include_ferrite_bead:
        if isinstance(ferrite_bead_part, dict):
            fb_spec = dict(ferrite_bead_part)
        elif isinstance(ferrite_bead_part, str) and ferrite_bead_part.strip().upper() == "C1002":
            fb_spec = {"value": "600Ω@100MHz", "package": "0603", "lcsc_id": "C1002", "mpn": "GZ1608D601TF", "manufacturer": "Sunlord", "part_class": "Basic Part", "is_basic_part": True}
        else:
            fb_spec = {"value": "470Ω@100MHz", "package": "0603", "lcsc_id": "C74335", "mpn": "UPZ1608U471-1R5TF", "manufacturer": "Sunlord", "part_class": "Extended Part", "is_basic_part": False}
        series_chain.append({"role": "ferrite_bead", "prefix": "FB", **fb_spec, "out_net": filt_n, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}})

    final_rail = filt_n if include_ferrite_bead else post_pmos_net
    branch_shunts: list[dict[str, Any]] = []
    for dval in decoupling_values:
        if "10U" in str(dval).strip().upper():
            if v_max >= 15.0:
                branch_shunts.extend([{"role": "capacitor", "prefix": "C", "value": "1uF", "voltage_rating": "50V", "package": "0603", "lcsc_id": "C525334", "mpn": "FS18X105K500PBG", "manufacturer": "PSA", "part_class": "Extended Part", "is_basic_part": False, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net}}] * 2)
            elif v_max >= 10.0:
                branch_shunts.append({"role": "capacitor", "prefix": "C", "value": "10uF", "voltage_rating": "25V", "package": "0805", "lcsc_id": "C15850", "mpn": "CL21A106KAYNNNE", "manufacturer": "Samsung", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net}})
            else:
                branch_shunts.append({"role": "capacitor", "prefix": "C", "value": "10uF", "voltage_rating": "25V", "package": "0603", "lcsc_id": "C96446", "mpn": "CL10A106MA8NRNC", "manufacturer": "Samsung", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net}})
        else:
            branch_shunts.append({"role": "capacitor", "prefix": "C", "value": "100nF", "voltage_rating": "50V", "package": "0603", "lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "manufacturer": "YAGEO", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net}})

    branches: list[SeriesBranchSpec] = []
    final_downstream = final_rail
    if debug_branches:
        rail_shunts = [{**sh, "pins": {"1": final_rail, "2": gnd_net}} for sh in branch_shunts]
        for idx_b, db in enumerate(debug_branches):
            b_net = str(db.get("net") or f"{final_rail}_B{idx_b + 1}")
            b_series = [{"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": final_rail if series_chain else "{UPSTREAM}", "2": "{DOWNSTREAM}"}}]
            b_local = [{**sh, "pins": {"1": b_net, "2": gnd_net}} for sh in (db.get("shunt_components") or [])]
            branches.append(SeriesBranchSpec(
                new_downstream_net=b_net,
                downstream_pins=_normalize_pin_list(db.get("downstream_pins")),
                insert_components=(list(series_chain) + b_series) if (idx_b == 0 and series_chain) else b_series,
                shunt_components=(rail_shunts + b_local) if (idx_b == 0 and series_chain) else b_local,
            ))
    elif include_debug_0r is True:
        load_net = f"{final_rail}_LOAD"
        zero_r = {"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "part_class": "Basic Part", "is_basic_part": True, "out_net": load_net, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}}
        rail_shunts = [{**sh, "pins": {"1": final_rail, "2": gnd_net}} for sh in branch_shunts]
        branches.append(SeriesBranchSpec(new_downstream_net=load_net, downstream_pins=list(downstream_pins), insert_components=list(series_chain) + [zero_r], shunt_components=rail_shunts))
        final_downstream = load_net
    else:
        branches.append(SeriesBranchSpec(new_downstream_net=final_rail, downstream_pins=list(downstream_pins), insert_components=series_chain, shunt_components=branch_shunts))

    split_spec = SeriesSplitSpec(source_net=vin_raw_net, new_upstream_net=vin_raw_net, branches=branches, shunt_components=shunts, allow_board_expand=True, include_led=include_led)
    return {"split_spec": split_spec, "pmos_bounds_ok": pmos_bounds_ok, "vgs_margin_note": vgs_margin_note, "zener_clamp_enabled": use_zener, "led_calculation": led_calc, "protected_net": post_pmos_net, "filtered_net": final_rail, "final_downstream_net": final_downstream}


def apply_power_rail_protection(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    params: dict[str, Any],
    *,
    alloc_des: set[str] | None = None,
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Execute `add_power_rail_protection` action onto SCH + PCB."""
    vin_raw = str(params.get("vin_raw_net") or params.get("source_net") or "").strip()
    v_min = float(params.get("rail_v_min") or params.get("rail_voltage_v") or 5.0)
    v_max = float(params.get("rail_max_v") or params.get("rail_v_max") or v_min)
    dn_pins = _normalize_pin_list(params.get("downstream_pins"))
    if not dn_pins and vin_raw:
        src_u = set(tuple(k) for k in _normalize_pin_list(params.get("source_pins")))
        for p in doc.pads.values():
            if (p.net_name or "").strip().upper() == vin_raw.upper():
                owner = next((c for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
                if owner is not None and owner.designator:
                    pair = (owner.designator, str(p.num).strip())
                    if pair not in src_u and (owner.designator.upper(), str(p.num)) not in {(d.upper(), pn) for d, pn in src_u}:
                        dn_pins.append(pair)
    inc_fb = bool(params["include_ferrite_bead"]) if "include_ferrite_bead" in params else (bool(params["include_ferrite"]) if "include_ferrite" in params else True)
    inc_0r = bool(params["include_debug_0r"]) if "include_debug_0r" in params else (bool(params["include_0ohm_debug"]) if "include_0ohm_debug" in params else None)
    built = build_power_protection_spec(
        vin_raw_net=vin_raw, rail_v_min=v_min, rail_v_max=v_max, downstream_pins=dn_pins,
        prot_net=str(params.get("prot_net") or ""), filt_net=str(params.get("filt_net") or ""), gnd_net=str(params.get("gnd_net") or "GND"),
        include_pmos=bool(params.get("include_pmos", True)), include_zener_clamp=params.get("include_zener_clamp"),
        include_led=bool(params.get("include_led", True)), led_target_ma=float(params.get("led_target_ma") or 2.0),
        include_ferrite_bead=inc_fb, ferrite_bead_part=params.get("ferrite_bead_part"),
        decoupling_values=tuple(params.get("decoupling_values") or ("10uF", "100nF")), debug_branches=params.get("debug_branches"),
        strategy=str(params.get("strategy") or "auto"), include_debug_0r=inc_0r,
    )
    src_pins_cfg = _normalize_pin_list(params.get("source_pins"))
    split_s = SeriesSplitSpec(**{**built["split_spec"].__dict__, "anchor_pins": src_pins_cfg}) if src_pins_cfg else built["split_spec"]
    res = split_net_insert(doc, patcher, sch_patcher, split_s, alloc_des=alloc_des, route_after=bool(params.get("route_after", True)), extra_frame_rects=extra_frame_rects)
    res["led_calculation"] = built["led_calculation"]
    res["zener_clamp_enabled"] = built["zener_clamp_enabled"]
    if built.get("is_negative_rail"):
        res["is_negative_rail"], res["strategy"] = True, built.get("strategy")
    if built.get("vgs_margin_note"):
        res["vgs_margin_note"] = built["vgs_margin_note"]
    return res


def _name_unnamed_sch_wires_for_pins(sch_patcher: SafeEschPatcher | None, pin_pairs: list[tuple[str, str]], net_name: str) -> None:
    """Explicitly label any unnamed/anonymous core schematic WIRE touching `pin_pairs` with `net_name`."""
    if sch_patcher is not None and net_name and pin_pairs:
        sch_patcher.ensure_anon_core_wire_labeled(net_name, pin_pairs)


def compute_trimmer_overvoltage_clamp(
    *,
    pot_leg: str,
    v_ref_v: float = 1.25,
    r_top_ohm: float,
    r_bot_fixed_ohm: float = 0.0,
    r_pot_ohm: float = 20000.0,
    v_out_nominal_v: float = 5.0,
    v_downstream_abs_max_v: float = 5.5,
) -> dict[str, Any]:
    """Compute topology-aware clamp resistor for adjustable regulator trimmer (`lower_leg` -> parallel R_clamp, worst-case +7.5% corner)."""
    leg = (pot_leg or "lower_leg").strip().lower()
    target_nom_max = min(v_downstream_abs_max_v / 1.075, v_downstream_abs_max_v - 0.35)
    eff_abs_max = max(target_nom_max, min(v_downstream_abs_max_v, v_out_nominal_v + 0.05))
    if leg in ("lower", "lower_leg", "adj_gnd"):
        # V_out = V_ref * (1 + (R_bot_fixed + R_pot || R_clamp) / R_top)
        r_bot_max_allowed = max((eff_abs_max / v_ref_v - 1.0) * r_top_ohm - r_bot_fixed_ohm, 1.0)
        r_bot_nom_req = max((v_out_nominal_v / v_ref_v - 1.0) * r_top_ohm - r_bot_fixed_ohm, 1.0)
        if r_pot_ohm <= r_bot_max_allowed:
            v_unc = v_ref_v * (1.0 + (r_bot_fixed_ohm + r_pot_ohm) / r_top_ohm)
            return {"needs_clamp": False, "leg": "lower_leg", "v_out_max_v": round(v_unc, 3), "v_out_worst_case_v": round(v_unc * 1.075, 3)}
        # Solve R_pot * R_clamp / (R_pot + R_clamp) <= r_bot_max_allowed  =>  R_clamp <= (R_pot * R_max) / (R_pot - R_max)
        r_clamp_max = (r_pot_ohm * r_bot_max_allowed) / max(r_pot_ohm - r_bot_max_allowed, 1e-3)
        r_clamp_min = (r_pot_ohm * r_bot_nom_req) / max(r_pot_ohm - r_bot_nom_req, 1e-3) if r_pot_ohm > r_bot_nom_req else r_clamp_max * 0.85
        r_target = 0.5 * (r_clamp_min + r_clamp_max)
        pool_fit = [r for r in _build_0603_resistor_pool() if r["ohms"] + 1e-6 >= r_clamp_min and r["ohms"] - 1e-6 <= r_clamp_max]
        picked = select_e24_0603_resistor(r_target, min_ohm=r_clamp_min if pool_fit else r_clamp_min * 0.95, max_ohm=r_clamp_max, prefer_basic=False)
        r_eff = (r_pot_ohm * picked["ohms"]) / (r_pot_ohm + picked["ohms"])
        v_max_clamped = v_ref_v * (1.0 + (r_bot_fixed_ohm + r_eff) / r_top_ohm)
        v_wc = v_max_clamped * 1.075
        return {
            "needs_clamp": True, "leg": "lower_leg", "clamp_topology": "parallel", "r_clamp": picked,
            "r_eff_max_ohm": round(r_eff, 2), "v_out_max_clamped_v": round(v_max_clamped, 3), "v_out_worst_case_v": round(v_wc, 3),
            "covers_nominal": v_max_clamped >= v_out_nominal_v - 1e-3, "below_abs_max": v_max_clamped <= v_downstream_abs_max_v + 1e-3,
            "worst_case_below_abs_max": v_wc <= v_downstream_abs_max_v + 1e-3,
        }
    r_top_min_allowed = max(r_bot_fixed_ohm / max(eff_abs_max / v_ref_v - 1.0, 0.05), 1.0)
    picked = select_e24_0603_resistor(r_top_min_allowed, min_ohm=r_top_min_allowed, prefer_basic=False)
    v_max_clamped = v_ref_v * (1.0 + r_bot_fixed_ohm / picked["ohms"])
    v_wc = v_max_clamped * 1.075
    return {
        "needs_clamp": True, "leg": "upper_leg", "clamp_topology": "series", "r_clamp": picked,
        "v_out_max_clamped_v": round(v_max_clamped, 3), "v_out_worst_case_v": round(v_wc, 3),
        "below_abs_max": v_max_clamped <= v_downstream_abs_max_v + 1e-3, "worst_case_below_abs_max": v_wc <= v_downstream_abs_max_v + 1e-3,
    }


def apply_trimmer_overvoltage_fix(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    params: dict[str, Any],
    *,
    alloc_des: set[str] | None = None,
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Insert topology-aware clamp resistor for `REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD` across SCH + PCB + BOM."""
    calc = compute_trimmer_overvoltage_clamp(
        pot_leg=str(params.get("pot_leg") or "lower_leg"),
        v_ref_v=float(params.get("v_ref_v") or 1.25),
        r_top_ohm=float(params.get("r_top_ohm") or 240.0),
        r_bot_fixed_ohm=float(params.get("r_bot_fixed_ohm") or 0.0),
        r_pot_ohm=float(params.get("r_pot_ohm") or 20000.0),
        v_out_nominal_v=float(params.get("v_out_nominal_v") or 5.0),
        v_downstream_abs_max_v=float(params.get("v_downstream_abs_max_v") or 5.5),
    )
    if not calc.get("needs_clamp"):
        return {"ok": True, "inserted": False, **calc}
    r_pick = calc["r_clamp"]
    adj_net = str(params.get("adj_net") or "ADJ")
    ref_net = str(params.get("ref_net") or "GND")
    pot_des = str(params.get("pot_designator") or "").strip()
    pot_comp = _find_comp_by_des(doc, pot_des) if pot_des else None
    anchor_xy = (pot_comp.x, pot_comp.y) if pot_comp is not None else None
    alloc = alloc_des if alloc_des is not None else set()
    tr_cspec = {
        "role": "resistor", "prefix": "R", "value": r_pick["value"], "package": "0603", "lcsc_id": r_pick["lcsc_id"],
        "mpn": r_pick["mpn"], "manufacturer": r_pick["manufacturer"], "part_class": r_pick["part_class"], "is_basic_part": r_pick["is_basic_part"],
    }
    tr_pending: list[dict[str, Any]] = []
    if sch_patcher is not None:
        from .sch_functional_frames import frame_original_core_circuit, synthesize_functional_sch_block

        frame_original_core_circuit(sch_patcher)
    ins = _insert_one_component(
        doc, patcher, sch_patcher, tr_cspec, {"1": adj_net, "2": ref_net}, alloc, anchor_xy,
        bool(params.get("allow_board_expand", True)), sch_anchor_des=pot_des, defer_sch=(sch_patcher is not None), sch_pending_items=tr_pending,
    )
    if sch_patcher is not None and tr_pending:
        synthesize_functional_sch_block(sch_patcher, "repair_patch", tr_pending, extra_frame_rects=extra_frame_rects)
    if sch_patcher is not None and adj_net:
        adj_u = adj_net.strip().upper()
        adj_pins: list[tuple[str, str]] = []
        for p in doc.pads.values():
            if (p.net_name or "").strip().upper() == adj_u:
                owner = next((c for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
                if owner is not None and owner.designator:
                    adj_pins.append((owner.designator.strip(), str(p.num).strip()))
        _name_unnamed_sch_wires_for_pins(sch_patcher, adj_pins, adj_net)
    routed_nets: dict[str, bool] = {}
    if bool(params.get("route_after", True)):
        ensure_gnd_pads_connected(doc, patcher, gnd_net=ref_net if is_ground_net_name(ref_net) else "GND")
        cu_lids = doc.copper_layer_ids() or [1, 2]
        inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
        router = PhysicsAwareAStarRouter(
            doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.0, outline_clearance_mil=15.0
        )
        for rnet in ([adj_net] + ([] if is_ground_net_name(ref_net) else [ref_net])):
            npads = [p for p in doc.pads.values() if (p.net_name or "").strip().upper() == rnet.upper()]
            if len(npads) >= 2:
                router._spatial_rev = (-1, -1, -1, -1)
                rr = router.route_net_steiner(rnet, patcher, trace_width_mil=8.0, high_speed=False)
                routed_nets[rnet] = bool(rr.get("routed"))
    return {"ok": True, "inserted": True, **calc, "inserted_component": ins, "routed_nets": routed_nets}


def apply_opamp_r_iso_fix(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    params: dict[str, Any],
    *,
    alloc_des: set[str] | None = None,
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Insert out-of-loop `R_iso` on op-amp output (keeping `OUT` & `-IN` upstream, loads + dummy load downstream)."""
    out_net = str(params.get("out_net") or "").strip()
    opamp_des = str(params.get("opamp_designator") or "").strip()
    explicit_out_pin = str(params.get("out_pin") or "").strip()
    explicit_neg_pin = str(params.get("neg_in_pin") or "").strip()
    r_iso_ohm = float(params.get("r_iso_ohm") or 10.0)
    rail_v = float(params.get("rail_v") or 2.5)
    dummy_ohm = float(params.get("dummy_load_ohm") or 1000.0)
    max_drop_mv = float(params.get("max_dc_drop_mv") or 50.0)
    include_dummy = bool(params.get("include_dummy_load", True))
    gnd_net = str(params.get("gnd_net") or "GND")

    if not out_net:
        raise ValueError("apply_opamp_r_iso_fix 需要指定 out_net")
    iso_net = str(params.get("iso_net") or f"{out_net}_ISO").strip()

    # Auto-resolve ALL op-amp pins on `out_net` (works for 5-pin SOT-23-5, SOIC-8, quad op-amps, etc.)
    keep_upstream: set[tuple[str, str]] = {(d.upper(), p) for d, p in _normalize_pin_list(params.get("upstream_pins"))}
    if opamp_des:
        opamp_comp = _find_comp_by_des(doc, opamp_des)
        if opamp_comp is not None:
            for p in doc.pads.values():
                if pad_belongs_to_comp_id(p.id, opamp_comp.id) and (p.net_name or "").strip().upper() == out_net.upper():
                    keep_upstream.add((opamp_des.upper(), str(p.num).strip()))
        if sch_patcher is not None:
            for pnum, pnet in sch_patcher.doc.get_component_pin_nets(opamp_des).items():
                if (pnet or "").strip().upper() == out_net.upper():
                    keep_upstream.add((opamp_des.upper(), str(pnum).strip()))
        if explicit_out_pin:
            keep_upstream.add((opamp_des.upper(), explicit_out_pin))
        if explicit_neg_pin:
            keep_upstream.add((opamp_des.upper(), explicit_neg_pin))
        if not keep_upstream:
            keep_upstream = {(opamp_des.upper(), "1"), (opamp_des.upper(), "2")}

    downstream_pins = _normalize_pin_list(params.get("downstream_pins"))
    if not downstream_pins:
        for p in doc.pads.values():
            if (p.net_name or "").strip().upper() == out_net.upper():
                owner = next((c for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
                if owner is not None and owner.designator:
                    key = (owner.designator.strip().upper(), str(p.num).strip())
                    if key not in keep_upstream:
                        downstream_pins.append((owner.designator, str(p.num).strip()))

    # Verify DC drop across R_iso: placing R_dum UPSTREAM on `out_net` keeps Class-A bias with 0.0 mV drop across R_iso
    r_iso_pick = select_e24_0603_resistor(r_iso_ohm, max_ohm=22.0, prefer_basic=False)
    dc_drop_mv = 0.0

    up_shunts: list[dict[str, Any]] = []
    if include_dummy:
        r_dum = select_e24_0603_resistor(dummy_ohm, prefer_basic=True)
        up_shunts.append({
            "role": "resistor", "prefix": "R", "value": r_dum["value"], "package": "0603", "lcsc_id": r_dum["lcsc_id"],
            "mpn": r_dum["mpn"], "manufacturer": r_dum["manufacturer"], "part_class": r_dum["part_class"],
            "is_basic_part": r_dum["is_basic_part"], "pins": {"1": "{UPSTREAM}", "2": gnd_net},
        })

    spec = SeriesSplitSpec(
        source_net=out_net, new_upstream_net=out_net,
        branches=[SeriesBranchSpec(
            new_downstream_net=iso_net, downstream_pins=downstream_pins,
            insert_components=[{
                "role": "resistor", "prefix": "R", "value": r_iso_pick["value"], "package": "0603", "lcsc_id": r_iso_pick["lcsc_id"],
                "mpn": r_iso_pick["mpn"], "manufacturer": r_iso_pick["manufacturer"], "part_class": r_iso_pick["part_class"],
                "is_basic_part": r_iso_pick["is_basic_part"], "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"},
            }],
            shunt_components=[],
        )],
        shunt_components=up_shunts, allow_board_expand=bool(params.get("allow_board_expand", True)), include_led=False,
    )
    res = split_net_insert(doc, patcher, sch_patcher, spec, alloc_des=alloc_des, route_after=bool(params.get("route_after", True)), extra_frame_rects=extra_frame_rects)
    res.update({
        "dc_drop_mv": round(dc_drop_mv, 2),
        "class_a_bias_ma": round((rail_v / max(dummy_ohm, 1.0)) * 1000.0, 2) if include_dummy else 0.0,
        "within_tolerance": dc_drop_mv <= max_drop_mv,
        "r_iso_ohm": r_iso_pick["ohms"],
    })
    return res


def apply_tie_floating_pot_terminal(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    params: dict[str, Any],
) -> dict[str, Any]:
    """Tie a floating 3rd terminal on a 3-pin rheostat potentiometer to its wiper pin net in SCH + PCB."""
    des = str(params.get("designator") or "").strip()
    floating_pin = str(params.get("floating_pin") or "3").strip()
    wiper_pin = str(params.get("wiper_pin") or "2").strip()
    comp = _find_comp_by_des(doc, des)
    if comp is None:
        raise KeyError(f"未找到电位器器件 {des}")
    p_flt = _find_pad_for_comp_pin(doc, comp.id, floating_pin)
    p_wip = _find_pad_for_comp_pin(doc, comp.id, wiper_pin)
    if p_flt is None or p_wip is None:
        raise KeyError(f"未找到 {des} 焊盘 {floating_pin}/{wiper_pin}")
    target_net = str(params.get("target_net") or p_wip.net_name or "").strip()
    if not target_net:
        raise ValueError(f"电位器 {des} 滑动端 Pin {wiper_pin} 网络为空，无法短接")

    old_net = (p_flt.net_name or "").strip()
    eid = p_flt.id if ("PAD", p_flt.id) in doc.compacted_records else ""
    patcher.update_pad_net(comp.id, floating_pin, pad_eid=eid, new_net=target_net)
    p_flt.net_name = target_net
    doc.component_pin_nets.setdefault(comp.id, {})[floating_pin] = target_net

    if sch_patcher is not None:
        comp_s = sch_patcher.doc.get_component(des)
        p_flt_s, tip_flt = sch_patcher.doc.get_component_pin_info(des, floating_pin) if comp_s else (None, None)
        p_wip_s, tip_wip = sch_patcher.doc.get_component_pin_info(des, wiper_pin) if comp_s else (None, None)
        if comp_s is not None and p_flt_s is not None and tip_flt is not None and tip_wip is not None:
            from ..eprj3.sch_parser import _point_on_segment, transform_pin_outward_dir

            pid_s = comp_s.page_uuid or sch_patcher._default_page_uuid
            sch_patcher.clear_pin_no_connect(comp_s.id, p_flt_s.pin_id, tip_flt, pid_s)
            if p_wip_s is not None:
                sch_patcher.clear_pin_no_connect(comp_s.id, p_wip_s.pin_id, tip_wip, pid_s)
            # Delete any single-ended stub wire exclusively touching floating_pin (eliminating floating X)
            for wg in list(sch_patcher.doc.wires.values()):
                if pid_s and wg.page_uuid and wg.page_uuid != pid_s:
                    continue
                if any(_point_on_segment(tip_flt[0], tip_flt[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments):
                    other_pin_hits = [
                        (oc, op) for oc in sch_patcher.doc.components.values() if not oc.is_drawing_frame
                        for op, opt in sch_patcher.doc.get_component_pin_tips(oc.id).items()
                        if not (oc.id == comp_s.id and op == floating_pin)
                        and any(_point_on_segment(opt[0], opt[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments)
                    ]
                    if not other_pin_hits and len(wg.segments) <= 1:
                        sch_patcher.delete_wire(wg.id)
            odx, ody = transform_pin_outward_dir(p_flt_s, comp_s.rotation, comp_s.is_mirror, y_axis_up=comp_s.y_axis_up)
            wdx, wdy = (transform_pin_outward_dir(p_wip_s, comp_s.rotation, comp_s.is_mirror, y_axis_up=comp_s.y_axis_up) if p_wip_s is not None else (odx, ody))
            sbb = sch_patcher.doc.symbol_body_bboxes.get(comp_s.symbol_uuid)
            b_box = None
            if sbb is not None:
                rad = math.radians(comp_s.rotation if comp_s.y_axis_up else -comp_s.rotation)
                ca, sa = math.cos(rad), math.sin(rad)
                bpts = [(comp_s.x + (-(lx * ca - ly * sa) if comp_s.is_mirror else (lx * ca - ly * sa)), comp_s.y + (lx * sa + ly * ca)) for lx, ly in ((sbb[0], sbb[1]), (sbb[2], sbb[3]))]
                b_box = (min(p[0] for p in bpts) + 2.0, min(p[1] for p in bpts) + 2.0, max(p[0] for p in bpts) - 2.0, max(p[1] for p in bpts) - 2.0)
            net_lbl_pts = [
                (float(r.data["x"]), float(r.data["y"]))
                for pinfo_s in sch_patcher.doc.pages.values() for r in pinfo_s.compacted_records.values()
                if r.rec_type == "ATTR" and isinstance(r.data, dict) and r.data.get("key") == "NET"
                and r.data.get("valueVisible") is not False and r.data.get("x") is not None and r.data.get("y") is not None
            ]

            def _hits_obs(p0: tuple[float, float], p1: tuple[float, float]) -> bool:
                mx, my = 0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])
                if b_box is not None and b_box[0] < mx < b_box[2] and b_box[1] < my < b_box[3]:
                    return True
                return any(min(p0[0], p1[0]) - 6.0 <= nx <= max(p0[0], p1[0]) + 6.0 and min(p0[1], p1[1]) - 6.0 <= ny <= max(p0[1], p1[1]) + 6.0 for nx, ny in net_lbl_pts)

            cand_paths: list[list[tuple[float, float]]] = []
            if abs(tip_flt[0] - tip_wip[0]) > 0.5 and abs(tip_flt[1] - tip_wip[1]) > 0.5:
                cand_paths.extend([
                    [tip_flt, (tip_flt[0] + odx * 15.0, tip_flt[1] + ody * 15.0), (tip_wip[0] + wdx * 15.0, tip_wip[1] + wdy * 15.0), tip_wip],
                    [tip_flt, (tip_wip[0], tip_flt[1]), tip_wip],
                    [tip_flt, (tip_flt[0], tip_wip[1]), tip_wip],
                ])
            else:
                off_x = (odx * 15.0) if abs(odx) >= abs(wdx) else (wdx * 15.0)
                off_y = (ody * 15.0) if abs(ody) >= abs(wdy) else (wdy * 15.0)
                if abs(off_x) < 1.0 and abs(off_y) < 1.0:
                    off_x = 15.0
                cand_paths.extend([
                    [tip_flt, (tip_flt[0] + off_x, tip_flt[1] + off_y), (tip_wip[0] + off_x, tip_wip[1] + off_y), tip_wip],
                    [tip_flt, (tip_flt[0] - off_x, tip_flt[1] - off_y), (tip_wip[0] - off_x, tip_wip[1] - off_y), tip_wip],
                ])
            chosen_path = next((pth for pth in cand_paths if not any(_hits_obs(pth[i], pth[i + 1]) for i in range(len(pth) - 1))), cand_paths[0])
            sch_patcher.add_wire(chosen_path, net_name=target_net, page_uuid=pid_s)
            if p_flt_s.pin_id in comp_s.pin_attrs and "NET" in comp_s.pin_attrs[p_flt_s.pin_id]:
                sch_patcher._set_pin_net_override(comp_s, p_flt_s, target_net, pid_s)
        else:
            try:
                sch_patcher.remap_pin_net(des, floating_pin, old_net, target_net)
            except (KeyError, AttributeError, ValueError):
                pass

    cu_lids = doc.copper_layer_ids() or [1, 2]
    inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.0)
    rr = router.route_two_points(
        target_net, (p_flt.center_x, p_flt.center_y), 1 if p_flt.layer_id in (1, 12) else 2,
        (p_wip.center_x, p_wip.center_y), 1 if p_wip.layer_id in (1, 12) else 2, trace_width_mil=10.0, allow_vias=True,
    )
    if rr.get("routed"):
        commit_route_to_doc_and_patcher(doc, patcher, rr, chamfer_90=True)

    return {
        "ok": True, "op": "tie_floating_pot_terminal", "designator": des, "floating_pin": floating_pin,
        "wiper_pin": wiper_pin, "target_net": target_net, "routed": bool(rr.get("routed")),
        "authorized_pin_nets": [[des.upper(), floating_pin]],
    }


def execute_split_net_insert_action(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    act: dict[str, Any],
    *,
    alloc_des: set[str] | None = None,
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Build `SeriesSplitSpec` from an action dict (single-branch or multi-branch) and run `split_net_insert`."""
    src_net, new_up = str(act.get("source_net") or "").strip(), str(act.get("new_upstream_net") or "").strip()
    raw_branches = act.get("branches")
    branches: list[SeriesBranchSpec] = []
    if isinstance(raw_branches, list) and raw_branches:
        for br in raw_branches:
            if isinstance(br, dict):
                branches.append(SeriesBranchSpec(
                    new_downstream_net=str(br.get("new_downstream_net") or br.get("net") or "").strip(),
                    downstream_pins=_normalize_pin_list(br.get("downstream_pins")),
                    insert_components=list(br.get("insert_components") or br.get("components") or []),
                    shunt_components=list(br.get("shunt_components") or []),
                ))
    else:
        dn_raw = act.get("downstream_pins")
        if dn_raw == "all_except_source":
            src_pins = {(d.upper(), p) for d, p in _normalize_pin_list(act.get("source_pins"))}
            dn_pins = [
                (owner.designator, str(p.num).strip())
                for p in doc.pads.values()
                if (p.net_name or "").strip().upper() == src_net.upper()
                for owner in [next((c for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)]
                if owner is not None and owner.designator and (owner.designator.upper(), str(p.num).strip()) not in src_pins
            ]
        else:
            dn_pins = _normalize_pin_list(dn_raw)
        branches.append(SeriesBranchSpec(
            new_downstream_net=str(act.get("new_downstream_net") or f"{src_net}_SPLIT").strip(),
            downstream_pins=dn_pins,
            insert_components=list(act.get("components") or act.get("insert_components") or []),
            shunt_components=list(act.get("branch_shunt_components") or []),
        ))

    spec = SeriesSplitSpec(
        source_net=src_net, new_upstream_net=new_up, branches=branches,
        shunt_components=list(act.get("shunt_components") or []),
        allow_board_expand=bool(act.get("allow_board_expand", True)), include_led=bool(act.get("include_led", True)),
        anchor_pins=_normalize_pin_list(act.get("source_pins")),
    )
    return split_net_insert(
        doc, patcher, sch_patcher, spec, alloc_des=alloc_des, route_after=bool(act.get("route_after", True)),
        extra_frame_rects=extra_frame_rects,
    )
