"""Universal BOM MPN/LCSC Reconciliation & Multi-Layer GND Stitching Helpers (M2).

Provides 100% generic, zero-board-hardcoding synthesis for:
  1. `reconcile_bom_value_mpn_mismatch`: Resolves `BOM_VALUE_MPN_MISMATCH` by
     matching the schematic's nominal `Value` + package/series against the
     verified LCSC/JLCPCB catalogs (`_OFFLINE_VERIFIED_JLCPCB_CATALOG`,
     `_LCSC_DECAP_CATALOG`, `_DC_BIAS_SAFE_MLCC_POOL`, E24 `0603` resistors)
     and returning a 3-way SCH+PCB+BOM replacement payload.
  2. `add_collision_free_gnd_stitching_vias`: Resolves `SPARSE_GND_STITCHING_VIAS`
     by placing DRC-safe `SUTURE` GND vias near isolated SMD GND pads and across
     overlapping multi-layer GND plane regions.
"""

from __future__ import annotations

import math
import re
from typing import Any

from shapely.geometry import Point
from shapely.ops import unary_union
from shapely.strtree import STRtree

from ..eda.lceda_lcsc import _OFFLINE_VERIFIED_JLCPCB_CATALOG
from ..eprj3.geometry import (
    build_layer_copper_geometry,
    build_layer_ground_domains,
    fill_to_geometry,
    is_ground_net_name,
    pad_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import MIL_TO_MM, PcbDocument, pad_belongs_to_comp_id
from .analog_dfm_audit import _build_pad_to_comp
from .cad_dfm_rules import _pad_has_hole, _string_text_polygon, check_sparse_gnd_stitching_vias
from .fixer import _build_foreign_obstacles
from .grounding_si import audit_ground_plane_integrity
from .net_split_surgery import select_e24_0603_resistor
from .outline_geom import build_board_outline_polygon, safe_inset_board_polygon
from .pdn_impedance import _LCSC_DECAP_CATALOG
from .rlc_audit import _parse_single_text_si, classify_component_role, is_component_dnp
from .supply_chain_alt import _DC_BIAS_SAFE_MLCC_POOL

_MIL2_TO_MM2 = MIL_TO_MM * MIL_TO_MM


def _normalize_pkg_token(pkg: str) -> str:
    s = re.sub(r"[^A-Z0-9]+", "", (pkg or "").upper())
    for tok in ("0402", "0603", "0805", "1206", "1210", "3296W", "3296"):
        if tok in s:
            return tok
    return s


def _si_match(a: float | None, b: float | None, rel_tol: float = 0.05) -> bool:
    if a is None or b is None or a <= 0.0 or b <= 0.0:
        return False
    return abs(a - b) / max(a, b) <= rel_tol


def find_bom_reconciliation_candidate(
    *,
    role: str,
    target_value_si: float,
    package_hint: str = "",
    mpn_hint: str = "",
    current_lcsc_id: str = "",
    is_potentiometer: bool = False,
) -> dict[str, Any] | None:
    """Find a verified LCSC part matching nominal SI value & package/series (excluding `current_lcsc_id`)."""
    if target_value_si <= 0.0:
        return None
    pkg_norm = _normalize_pkg_token(package_hint)
    mpn_up = (mpn_hint or "").strip().upper()
    cur_id = (current_lcsc_id or "").strip().upper()
    is_trimmer = bool(is_potentiometer or "3296" in pkg_norm or "3296" in mpn_up)

    candidates: list[tuple[tuple[int, int, int, float], dict[str, Any]]] = []
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        lid = str(item.get("lcsc_id") or "").strip().upper()
        if not lid or lid == cur_id:
            continue
        item_val_s = str(item.get("value") or "").strip()
        item_mpn = str(item.get("mpn") or "").strip()
        item_pkg = str(item.get("package") or "").strip()
        item_desc = str(item.get("description") or "").strip()
        item_pkg_norm = _normalize_pkg_token(item_pkg)
        item_is_pot = bool(
            "3296" in item_pkg_norm
            or "3296" in item_mpn.upper()
            or "POT" in item_desc.upper()
            or "电位器" in item_desc
            or len(item.get("pins") or ()) == 3
        )
        if is_trimmer != item_is_pot:
            continue

        item_val_u = item_val_s.upper()
        if role == "capacitor" and "F" not in item_val_u:
            continue
        if role == "inductor" and "H" not in item_val_u:
            continue
        if role == "resistor" and ("F" in item_val_u or "H" in item_val_u):
            continue

        v_item = _parse_single_text_si(role, item_val_s, explicit_value_field=True)
        if not _si_match(target_value_si, v_item, rel_tol=0.05 if role == "resistor" else 0.12):
            continue
        pkg_rank = 0 if (pkg_norm and item_pkg_norm == pkg_norm) else (1 if not pkg_norm else 2)
        mpn_rank = 0 if (mpn_up and mpn_up in item_mpn.upper()) else 1
        basic_rank = 0 if item.get("is_basic_part") else 1
        rel_err = abs((v_item or target_value_si) - target_value_si) / target_value_si
        err_tier = 0 if rel_err <= 0.005 else (1 if rel_err <= 0.02 else 2)
        candidates.append(((pkg_rank, mpn_rank, err_tier, basic_rank, round(rel_err, 6)), dict(item)))

    if role == "capacitor":
        for cap in _LCSC_DECAP_CATALOG:
            lid = str(cap.lcsc_part).strip().upper()
            if not lid or lid == cur_id:
                continue
            v_item = _parse_single_text_si("capacitor", cap.value_label, explicit_value_field=True)
            if not _si_match(target_value_si, v_item, rel_tol=0.12):
                continue
            pkg_rank = 0 if (pkg_norm and _normalize_pkg_token(cap.package) == pkg_norm) else (1 if not pkg_norm else 2)
            rel_err = abs((v_item or target_value_si) - target_value_si) / target_value_si
            candidates.append(
                (
                    (pkg_rank, 1, 0, rel_err),
                    {
                        "lcsc_id": lid,
                        "mpn": cap.mpn,
                        "manufacturer": "Samsung/YAGEO",
                        "package": cap.package,
                        "value": cap.value_label,
                        "voltage_rating": f"{cap.rated_v:g}V",
                        "part_class": "Basic Part",
                    },
                )
            )
        for ml_id, ml_mpn, ml_mfr, ml_pkg, ml_uf, ml_vr, _diel in _DC_BIAS_SAFE_MLCC_POOL:
            lid = ml_id.strip().upper()
            if not lid or lid == cur_id:
                continue
            v_item = ml_uf * 1e-6
            if not _si_match(target_value_si, v_item, rel_tol=0.12):
                continue
            pkg_rank = 0 if (pkg_norm and _normalize_pkg_token(ml_pkg) == pkg_norm) else (1 if not pkg_norm else 2)
            rel_err = abs(v_item - target_value_si) / target_value_si
            candidates.append(
                (
                    (pkg_rank, 1, 0, rel_err),
                    {
                        "lcsc_id": lid,
                        "mpn": ml_mpn,
                        "manufacturer": ml_mfr,
                        "package": ml_pkg,
                        "value": f"{ml_uf:g}uF",
                        "voltage_rating": f"{ml_vr:g}V",
                        "part_class": "Basic Part",
                    },
                )
            )

    if candidates:
        candidates.sort(key=lambda pair: pair[0])
        return candidates[0][1]

    if role == "resistor" and not is_trimmer and pkg_norm in ("", "0603", "0402", "0805"):
        res_pick = select_e24_0603_resistor(
            target_value_si,
            min_ohm=target_value_si * 0.95,
            max_ohm=target_value_si * 1.05,
            prefer_basic=True,
        )
        if res_pick and str(res_pick.get("lcsc_id") or "").upper() != cur_id:
            return dict(res_pick)
    return None


def build_bom_reconciliation_spec(
    doc: PcbDocument,
    finding_metrics: dict[str, Any],
    designator: str,
) -> dict[str, Any] | None:
    """Build a `bom_3way_sync` reconciliation payload from a `BOM_VALUE_MPN_MISMATCH` finding."""
    des_u = (designator or "").strip().upper()
    comp = next(
        (c for c in doc.components.values() if (c.designator or c.id).strip().upper() == des_u),
        None,
    )
    if comp is None:
        return None
    role = str(finding_metrics.get("role") or "")
    if not role:
        role = classify_component_role(doc, comp.id, {}) or "resistor"
    declared_si = finding_metrics.get("declared_value_si")
    if declared_si is None:
        declared_si = _parse_single_text_si(
            role,
            str(comp.attrs.get("Value") or comp.attrs.get("Name") or ""),
            explicit_value_field=True,
        )
    if declared_si is None or float(declared_si) <= 0.0:
        return None

    comp_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    fp_hint = str(comp.attrs.get("Footprint") or comp.raw.get("footprintName") or "")
    mpn_hint = str(comp.attrs.get("Manufacturer Part") or "")
    cur_lcsc = str(finding_metrics.get("lcsc_id") or comp.attrs.get("Supplier Part") or "").strip().upper()
    cand = find_bom_reconciliation_candidate(
        role=role,
        target_value_si=float(declared_si),
        package_hint=fp_hint,
        mpn_hint=mpn_hint,
        current_lcsc_id=cur_lcsc,
        is_potentiometer=("3296" in fp_hint.upper() or "3296" in mpn_hint.upper() or len(comp_pads) == 3),
    )
    if cand is None:
        return None

    new_lcsc = str(cand.get("lcsc_id") or "").strip().upper()
    new_mpn = str(cand.get("mpn") or "").strip()
    new_mfr = str(cand.get("manufacturer") or "").strip()
    new_val = str(cand.get("value") or comp.attrs.get("Value") or "").strip()
    new_pkg = str(cand.get("package") or fp_hint).strip()
    pclass = str(cand.get("part_class") or cand.get("jlcpcb_part_class") or "Extended Part").strip()

    attr_updates = {
        "Value": new_val,
        "Supplier": "LCSC",
        "Supplier Part": new_lcsc,
        "LCSC Part Name": f"{new_val} {new_mpn}".strip() if (new_val or new_mpn) else new_lcsc,
    }
    if new_mpn:
        attr_updates["Manufacturer Part"] = new_mpn
    if new_mfr:
        attr_updates["Manufacturer"] = new_mfr
    if pclass:
        attr_updates["JLCPCB Part Class"] = pclass

    return {
        "designator": comp.designator or designator,
        "component_id": comp.id,
        "old_lcsc_id": cur_lcsc,
        "old_mpn": mpn_hint,
        "new_lcsc_id": new_lcsc,
        "new_mpn": new_mpn,
        "new_manufacturer": new_mfr,
        "new_value": new_val,
        "new_package": new_pkg,
        "jlcpcb_part_class": pclass,
        "attr_updates": attr_updates,
    }


def build_power_resistor_upgrade_spec(
    doc: PcbDocument,
    finding_metrics: dict[str, Any],
    designator: str,
) -> dict[str, Any] | None:
    """Resolve a 1206 (or recommended >=250mW) LCSC resistor matching `resistance_ohm` for `RESISTOR_POWER_DERATING_EXCEEDED`."""
    des_u = (designator or "").strip().upper()
    comp = next(
        (c for c in doc.components.values() if (c.designator or c.id).strip().upper() == des_u),
        None,
    )
    if comp is None:
        return None
    r_ohm = finding_metrics.get("resistance_ohm")
    if r_ohm is None:
        r_ohm = _parse_single_text_si("resistor", str(comp.attrs.get("Value") or comp.attrs.get("Name") or ""), explicit_value_field=True)
    if r_ohm is None or float(r_ohm) <= 0.0:
        return None
    rec_pkg = str(finding_metrics.get("recommended_min_package") or finding_metrics.get("recommended_package") or "1206").strip()
    target_pkg = "1206" if rec_pkg in ("0805", "1206") else rec_pkg
    cand = find_bom_reconciliation_candidate(
        role="resistor",
        target_value_si=float(r_ohm),
        package_hint=target_pkg,
        current_lcsc_id=str(comp.attrs.get("Supplier Part") or ""),
    )
    if cand is None or _normalize_pkg_token(str(cand.get("package") or "")) != _normalize_pkg_token(target_pkg):
        return None
    return {
        "op": "upgrade_resistor_package_and_bom",
        "designator": comp.designator or designator,
        "from_package": str(finding_metrics.get("package") or comp.attrs.get("FootprintName") or "0603"),
        "target_package": target_pkg,
        "lcsc_id": str(cand["lcsc_id"]).upper(),
        "mpn": str(cand.get("mpn") or ""),
        "manufacturer": str(cand.get("manufacturer") or "UNI-ROYAL"),
        "value": str(cand.get("value") or comp.attrs.get("Value") or ""),
        "jlcpcb_part_class": str(cand.get("part_class") or cand.get("jlcpcb_part_class") or "Extended Part"),
    }


def add_collision_free_gnd_stitching_vias(
    doc: PcbDocument,
    pcb_patcher: Any,
    *,
    pad_to_comp: dict[str, str] | None = None,
    roles: dict[str, str] | None = None,
    min_clearance_mil: float = 7.5,
    via_hole_mil: float = 11.811,
    via_dia_mil: float = 23.622,
    target_mm2_per_via: float = 200.0,
    grid_pitch_mm: float = 7.5,
    force_grid: bool = False,
) -> dict[str, Any]:
    """Place DRC-safe per-domain `SUTURE` ground stitching vias clearing sparse, zero-via, and spatial-void ground planes."""
    if pad_to_comp is None:
        pad_to_comp = _build_pad_to_comp(doc)[0]
    if roles is None:
        roles = {}
        for cid, comp in doc.components.items():
            d_u = (comp.designator or cid).strip().upper()
            if d_u.startswith("C"):
                roles[cid] = "capacitor"
            elif d_u.startswith("U"):
                roles[cid] = "ic"

    board_poly = build_board_outline_polygon(doc)
    if board_poly is None or board_poly.is_empty:
        return {"vias_added": 0, "gnd_via_coords": [], "remaining_sparse": False, "remaining_no_stitching": False}

    cu_layers = doc.copper_layer_ids() or [1, 2]
    b_area = float(board_poly.area)

    # Build strict per-ground-domain layer geometries (NEVER merge GND with isolated PGND/AGND!)
    domain_disp: dict[str, str] = {}
    domain_layers: dict[str, dict[int, Any]] = {}
    for lid in cu_layers:
        for dnet, dgeom in build_layer_ground_domains(doc, lid).items():
            du = dnet.strip().upper()
            if not du or dgeom.is_empty:
                continue
            domain_disp.setdefault(du, dnet.strip())
            domain_layers.setdefault(du, {})[lid] = dgeom

    safe_keepin = safe_inset_board_polygon(board_poly, 24.0)
    if safe_keepin is None or safe_keepin.is_empty:
        safe_keepin = safe_inset_board_polygon(board_poly, 16.0) or board_poly

    pitch_mm_clamped = max(5.0, min(10.0, float(grid_pitch_mm)))
    pitch_mil = pitch_mm_clamped / MIL_TO_MM
    void_thresh_mil = 1.35 * pitch_mil
    via_r = 0.5 * via_dia_mil + min_clearance_mil

    # Collect foreign-pour / fill obstacles per layer (distinguishing dynamic POUR vs static FILL)
    pours_by_layer_net: dict[int, list[tuple[str, Any, bool]]] = {lid: [] for lid in cu_layers}
    all_net_spellings: dict[str, set[str]] = {}
    for coll in (doc.pads.values(), doc.lines.values(), doc.arcs.values(), doc.vias.values(), doc.pours.values(), doc.fills.values()):
        for obj in coll:
            nm = (getattr(obj, "net_name", "") or "").strip()
            if nm:
                all_net_spellings.setdefault(nm.upper(), set()).add(nm)
    for pr in doc.pours.values():
        if pr.layer_id not in pours_by_layer_net:
            continue
        pu = (pr.net_name or "").strip().upper()
        pg = parse_complex_polygon(pr.path)
        if pg is not None and not pg.is_empty:
            pours_by_layer_net[pr.layer_id].append((pu, pg, False))
        if pu:
            cg = build_layer_copper_geometry(doc, pr.layer_id, pr.net_name)
            if not cg.is_empty:
                pours_by_layer_net[pr.layer_id].append((pu, cg, False))
    for fl in doc.fills.values():
        if fl.layer_id in pours_by_layer_net and fl.fill_style in (0, 1, 2) and (fl.net_name or "").strip():
            fg = fill_to_geometry(fl)
            if not fg.is_empty:
                pours_by_layer_net[fl.layer_id].append((fl.net_name.strip().upper(), fg, True))

    # Compute per-domain multi-layer overlaps & grid candidates strictly within each domain's own pours
    dom_plans: list[dict[str, Any]] = []
    any_zero_via_domain = False
    any_low_density_domain = False
    any_spatial_void = False

    for dom_u in sorted(domain_layers.keys(), key=lambda d: (0 if d == "GND" else 1, d)):
        lmap = domain_layers[dom_u]
        sub_lids: list[int] = []
        for lid in cu_layers:
            gg = lmap.get(lid)
            if gg is None or gg.is_empty:
                continue
            eff_a = float(gg.intersection(board_poly).area) if float(gg.area) > b_area else float(gg.area)
            if eff_a >= 25000.0:
                sub_lids.append(lid)
        if len(sub_lids) < 2:
            continue
        ov_parts: list[Any] = []
        for i_l in range(len(sub_lids)):
            for j_l in range(i_l + 1, len(sub_lids)):
                inter_g = lmap[sub_lids[i_l]].intersection(lmap[sub_lids[j_l]])
                if not inter_g.is_empty:
                    ov_parts.append(inter_g)
        dom_overlap = unary_union(ov_parts).intersection(safe_keepin) if ov_parts else Point(0, 0).buffer(0)
        if dom_overlap.is_empty or float(dom_overlap.area) < 15000.0:
            continue

        dom_area_mm2 = float(dom_overlap.area) * _MIL2_TO_MM2
        dom_vias = [v for v in doc.vias.values() if (v.net_name or "").strip().upper() == dom_u]
        bx0, by0, bx1, by1 = dom_overlap.bounds
        cols = max(2, int(math.ceil(max(bx1 - bx0, 1.0) / pitch_mil)))
        rows = max(2, int(math.ceil(max(by1 - by0, 1.0) / pitch_mil)))
        grid_pts: list[tuple[float, float]] = []
        for r in range(rows):
            for c in range(cols):
                gx = bx0 + (c + 0.5) * (bx1 - bx0) / cols
                gy = by0 + (r + 0.5) * (by1 - by0) / rows
                if dom_overlap.contains(Point(gx, gy)):
                    grid_pts.append((round(gx, 1), round(gy, 1)))
        void_cells = [
            pt for pt in grid_pts
            if not dom_vias or min(math.hypot(pt[0] - v.center_x, pt[1] - v.center_y) for v in dom_vias) > void_thresh_mil
        ]
        is_primary_area = float(dom_overlap.area) >= 0.15 * b_area
        if len(dom_vias) == 0 and (is_primary_area or dom_area_mm2 >= 100.0):
            any_zero_via_domain = True
        if is_primary_area and (len(dom_vias) / max(dom_area_mm2, 1.0)) < (1.0 / 250.0):
            any_low_density_domain = True
        if is_primary_area and bool(void_cells):
            any_spatial_void = True
        dom_plans.append({
            "dom_u": dom_u,
            "net_name": domain_disp[dom_u],
            "sub_layers": sub_lids,
            "overlap": dom_overlap,
            "dom_area_mm2": dom_area_mm2,
            "dom_vias": dom_vias,
            "grid_pts": grid_pts,
            "void_cells": void_cells,
        })

    pre_sparse = check_sparse_gnd_stitching_vias(doc, board_poly, pad_to_comp, roles)
    pre_no_stitch = any(iss.code == "GND_PLANES_NO_STITCHING_VIAS" for iss in audit_ground_plane_integrity(doc))
    triggered_by: list[str] = []
    if pre_sparse:
        triggered_by.append("SPARSE_GND_STITCHING_VIAS")
    if pre_no_stitch or any_zero_via_domain:
        triggered_by.append("GND_PLANES_NO_STITCHING_VIAS")
    if any_low_density_domain and not triggered_by:
        triggered_by.append("LOW_GND_STITCHING_DENSITY")
    if any_spatial_void and "SPATIAL_GND_STITCHING_VOID" not in triggered_by:
        triggered_by.append("SPATIAL_GND_STITCHING_VOID")
    if force_grid:
        triggered_by.append("FORCE_GRID")

    if not triggered_by or not dom_plans:
        return {
            "vias_added": 0,
            "gnd_via_coords": [],
            "via_specs": [],
            "vias_added_by_net": {},
            "remaining_sparse": bool(pre_sparse),
            "remaining_no_stitching": bool(pre_no_stitch),
            "triggered_by": triggered_by,
        }

    # Per-domain foreign obstacle maps: block ALL foreign ground pours (PGND/AGND), ALL foreign static FILLs,
    # ALL outer-layer (L1/L2) foreign pours, and inner-layer HV/switching pours — while allowing stitching vias to
    # pierce standard inner-layer dynamic power planes (3V3/5V/12V) where EasyEDA auto-carves antipads on rebuild.
    _inner_hv_re = re.compile(r"(?:^|_)(?:HV|BUS|SW|AC|PHASE|MAINS|LINE|NEUTRAL)(?:\d|_|$|[+-])", re.IGNORECASE)
    obs_by_domain: dict[str, list[Any]] = {}
    for dom_u in domain_layers:
        ignore_set = set(all_net_spellings.get(dom_u, set())) | {dom_u, domain_disp.get(dom_u, dom_u)}
        layer_obs: list[Any] = []
        for lid in cu_layers:
            parts: list[Any] = []
            base_o = _build_foreign_obstacles(doc, ignore_set, lid)
            if not base_o.is_empty:
                parts.append(base_o)
            for pu, pg, is_static_fill in pours_by_layer_net[lid]:
                if pu == dom_u or pg.is_empty:
                    continue
                if is_static_fill or lid in (1, 2) or is_ground_net_name(pu) or bool(_inner_hv_re.search(pu)):
                    parts.append(pg)
            layer_obs.append(unary_union(parts) if parts else Point(0, 0).buffer(0))
        obs_by_domain[dom_u] = layer_obs

    # Enforce center_dist >= pad_outer_radius + via_radius + 8.0 mil AND TH drill-hole holeClearance against ALL pads
    from .rf_board_polish import build_th_pad_via_keepout, nudge_rule_violating_gnd_vias

    nudge_rule_violating_gnd_vias(doc, pcb_patcher)
    th_hole_keep = build_th_pad_via_keepout(doc, via_dia_mil=via_dia_mil, via_hole_mil=via_hole_mil)
    all_pads_list: list[Any] = [th_hole_keep] if not th_hole_keep.is_empty else []
    for p in doc.pads.values():
        pg = pad_to_geometry(p)
        b0, b1, b2, b3 = pg.bounds
        pad_outer_r = 0.5 * math.hypot(b2 - b0, b3 - b1)
        all_pads_list.append(Point(p.center_x, p.center_y).buffer(pad_outer_r + 0.5 * via_dia_mil + 8.0))
        all_pads_list.append(pg.buffer(0.5 * via_dia_mil + 8.0))
    all_pads = unary_union(all_pads_list) if all_pads_list else Point(0, 0).buffer(0)

    from ..eprj3.parser import parse_epcb2_line
    from shapely.geometry import LineString, box as shapely_box

    keepout_geoms: list[Any] = []
    for rg in doc.regions.values():
        if rg.prohibits_vias or str(rg.region_type).upper() == "PROHIBIT":
            kp = parse_complex_polygon(rg.path)
            if kp is not None and not kp.is_empty:
                keepout_geoms.append(kp.buffer(0.5 * via_dia_mil + min_clearance_mil))
    keepout_obs = unary_union(keepout_geoms) if keepout_geoms else Point(0, 0).buffer(0)

    def _silk_prim_geom(rt_s: str, d_s: dict[str, Any], pad_r: float) -> Any | None:
        sw_h = 0.5 * float(d_s.get("strokeWidth", 5.0) or 5.0)
        buf_r = sw_h + pad_r
        if rt_s == "LINE":
            return LineString([
                (float(d_s.get("startX", 0.0) or 0.0), float(d_s.get("startY", 0.0) or 0.0)),
                (float(d_s.get("endX", 0.0) or 0.0), float(d_s.get("endY", 0.0) or 0.0)),
            ]).buffer(buf_r)
        if rt_s == "POLY" and isinstance(d_s.get("path"), list):
            ps_g = parse_complex_polygon(d_s["path"])
            return ps_g.boundary.buffer(buf_r) if (ps_g is not None and not ps_g.is_empty) else None
        if rt_s == "RECT":
            rx, ry = float(d_s.get("x", 0.0) or 0.0), float(d_s.get("y", 0.0) or 0.0)
            rw, rh = float(d_s.get("width", 0.0) or 0.0), float(d_s.get("height", 0.0) or 0.0)
            return shapely_box(rx, ry, rx + rw, ry + rh).boundary.buffer(buf_r) if (rw > 0.0 and rh > 0.0) else None
        if rt_s == "CIRCLE":
            cx = float(d_s.get("cx", d_s.get("centerX", d_s.get("x", 0.0))) or 0.0)
            cy = float(d_s.get("cy", d_s.get("centerY", d_s.get("y", 0.0))) or 0.0)
            rr = abs(float(d_s.get("r", d_s.get("radius", 0.0)) or 0.0))
            return Point(cx, cy).buffer(rr + buf_r) if rr > 0.0 else None
        if rt_s == "ARC":
            sx, sy = float(d_s.get("startX", 0.0) or 0.0), float(d_s.get("startY", 0.0) or 0.0)
            ex, ey = float(d_s.get("endX", 0.0) or 0.0), float(d_s.get("endY", 0.0) or 0.0)
            return LineString([(sx, sy), (ex, ey)]).buffer(buf_r)
        return None

    silk_pad_r = 0.5 * via_dia_mil + 5.0
    silk_geoms: list[Any] = []
    for (rt_s, _rid_s), rec_s in doc.compacted_records.items():
        if not isinstance(rec_s.data, dict) or int(rec_s.data.get("layerId", 0) or 0) not in (3, 4):
            continue
        if rt_s in ("LINE", "POLY", "RECT", "CIRCLE", "ARC"):
            g_s = _silk_prim_geom(rt_s, rec_s.data, silk_pad_r)
            if g_s is not None and not g_s.is_empty:
                silk_geoms.append(g_s)
        elif rt_s == "STRING":
            sp_g = _string_text_polygon(rec_s.data)
            if sp_g is not None and not sp_g.is_empty:
                silk_geoms.append(sp_g.buffer(silk_pad_r))
        elif rt_s == "ATTR" and rec_s.data.get("valueVisible") is not False and rec_s.data.get("x") is not None:
            txt_a = str(rec_s.data.get("value") or "").strip()
            if txt_a:
                sp_a = _string_text_polygon({**rec_s.data, "text": txt_a})
                if sp_a is not None and not sp_a.is_empty:
                    silk_geoms.append(sp_a.buffer(silk_pad_r))

    # Also parse embedded FOOTPRINT Layer 3/4 silkscreen (LINE/POLY/RECT/CIRCLE/ARC) transformed to board coords
    if doc.source_path and doc.source_path.exists():
        from shapely.affinity import rotate as sh_rotate, translate as sh_translate
        from ..eprj3.pcb_reader import _read_pcb_source_lines

        fp_silk: dict[str, list[tuple[str, dict[str, Any]]]] = {}
        cur_fp = ""
        try:
            src_lines = _read_pcb_source_lines(doc.source_path)
        except (OSError, ValueError):
            src_lines = []
        for raw_ln in src_lines:
            try:
                pr = parse_epcb2_line(raw_ln)
            except ValueError:
                continue
            if pr is None:
                continue
            ot, it = pr
            rt_f = str(ot.get("type") or "")
            if rt_f == "DOCHEAD" and isinstance(it, dict):
                cur_fp = str(it.get("uuid") or "") if it.get("docType") == "FOOTPRINT" else ""
            elif cur_fp and rt_f in ("LINE", "POLY", "RECT", "CIRCLE", "ARC") and isinstance(it, dict):
                if int(it.get("layerId", 0) or 0) in (3, 4):
                    fp_silk.setdefault(cur_fp, []).append((rt_f, it))
        for c in doc.components.values():
            fpu = str(c.attrs.get("Footprint") or "").strip()
            for rt_f, d_f in fp_silk.get(fpu, ()):
                g_loc = _silk_prim_geom(rt_f, d_f, silk_pad_r)
                if g_loc is not None and not g_loc.is_empty:
                    g_rot = sh_rotate(g_loc, float(c.angle or 0.0), origin=(0.0, 0.0)) if abs(float(c.angle or 0.0)) > 0.01 else g_loc
                    silk_geoms.append(sh_translate(g_rot, xoff=float(c.x), yoff=float(c.y)))

    silk_obs = unary_union(silk_geoms) if silk_geoms else Point(0, 0).buffer(0)
    pad_raw_obs = unary_union([pad_to_geometry(p) for p in doc.pads.values()]) if doc.pads else Point(0, 0).buffer(0)
    existing_vias = [(v.center_x, v.center_y, 0.5 * max(v.via_diameter, via_dia_mil)) for v in doc.vias.values()]
    dom_overlap_map = {dp["dom_u"]: dp["overlap"] for dp in dom_plans}

    def _is_clear_site(cx: float, cy: float, *, dom_u: str, strict_overlap: bool = True) -> bool:
        pt = Point(cx, cy)
        if not safe_keepin.contains(pt):
            return False
        ov_g = dom_overlap_map.get(dom_u)
        if strict_overlap and ov_g is not None and not ov_g.is_empty and not ov_g.contains(pt):
            return False
        if not all_pads.is_empty and all_pads.contains(pt):
            return False
        if not keepout_obs.is_empty and keepout_obs.contains(pt):
            return False
        if not silk_obs.is_empty and silk_obs.contains(pt):
            return False
        for vx, vy, vr in existing_vias:
            if math.hypot(cx - vx, cy - vy) < (vr + 0.5 * via_dia_mil + min_clearance_mil):
                return False
        disc = pt.buffer(via_r)
        if any((not obs.is_empty and obs.intersects(disc)) for obs in obs_by_domain.get(dom_u, ())):
            return False
        lmap = domain_layers.get(dom_u, {})
        g_hits = sum(1 for gg in lmap.values() if not gg.is_empty and gg.intersects(disc))
        req_hits = 2 if (strict_overlap and ov_g is not None and not ov_g.is_empty) else 1
        return g_hits >= req_hits

    # Nudge any isolated existing ground via (< 5 mil from footprint silkscreen / Pin-1 marker), preserving its exact net_name!
    nudged_vias: list[dict[str, Any]] = []
    if not silk_obs.is_empty:
        trace_pts = [
            pt
            for ln in doc.lines.values()
            for pt in ((ln.start_x, ln.start_y), (ln.end_x, ln.end_y))
        ]
        for v in list(doc.vias.values()):
            if v.locked or not is_ground_net_name(v.net_name):
                continue
            vpt = Point(v.center_x, v.center_y)
            if not silk_obs.contains(vpt):
                continue
            if not pad_raw_obs.is_empty and pad_raw_obs.contains(vpt):
                continue
            if any(math.hypot(v.center_x - tx, v.center_y - ty) <= 4.0 for tx, ty in trace_pts):
                continue
            v_net = (v.net_name or "GND").strip()
            v_u = v_net.upper()
            n_pt: tuple[float, float] | None = None
            for rad in (12.0, 18.0, 26.0, 36.0, 48.0):
                for deg in range(0, 360, 30):
                    cx = round(v.center_x + rad * math.cos(math.radians(deg)), 2)
                    cy = round(v.center_y + rad * math.sin(math.radians(deg)), 2)
                    if _is_clear_site(cx, cy, dom_u=v_u, strict_overlap=False):
                        n_pt = (cx, cy)
                        break
                if n_pt is not None:
                    break
            if n_pt is not None:
                pcb_patcher.delete_via(v.id)
                pcb_patcher.add_via(
                    center_x=n_pt[0],
                    center_y=n_pt[1],
                    net_name=v_net,
                    hole_diameter=v.hole_diameter,
                    via_diameter=v.via_diameter,
                    via_type=v.via_type or "NORMAL",
                )
                existing_vias[:] = [
                    (n_pt[0], n_pt[1], vr) if (abs(vx - v.center_x) < 1e-3 and abs(vy - v.center_y) < 1e-3) else (vx, vy, vr)
                    for vx, vy, vr in existing_vias
                ]
                v.center_x, v.center_y = n_pt
                nudged_vias.append({"via_id": v.id, "net": v_net, "to": [n_pt[0], n_pt[1]]})

    min_grid_spacing_mil = min(160.0, max(120.0, 0.65 * pitch_mil))
    added_coords: list[list[float]] = []
    added_via_specs: list[dict[str, Any]] = []
    added_by_net: dict[str, int] = {}

    for dp in dom_plans:
        dom_u = dp["dom_u"]
        dom_net = dp["net_name"]
        dom_vias = [v for v in doc.vias.values() if (v.net_name or "").strip().upper() == dom_u]
        dom_via_xy: list[tuple[float, float]] = [(v.center_x, v.center_y) for v in dom_vias]
        dom_area_mm2 = dp["dom_area_mm2"]

        # Skip secondary non-primary ground domain if it is already well-stitched and force_grid is False
        if not force_grid and dom_vias and not dp["void_cells"] and (len(dom_vias) / max(dom_area_mm2, 1.0)) >= (1.0 / 250.0):
            if not (dom_u == "GND" and pre_sparse):
                continue

        # 1) Far SMD pads belonging strictly to THIS ground domain
        pad_anchors: list[tuple[float, float]] = []
        if dom_vias:
            vpts = [Point(vx, vy) for vx, vy in dom_via_xy]
            vtree = STRtree(vpts)
            far_pads: list[tuple[float, float, float]] = []
            for p in doc.pads.values():
                if p.layer_id not in (1, 2) or _pad_has_hole(p) or (p.net_name or "").strip().upper() != dom_u:
                    continue
                cid = pad_to_comp.get(p.id, "")
                if cid in doc.components and is_component_dnp(doc.components[cid]):
                    continue
                d = float(Point(p.center_x, p.center_y).distance(vpts[int(vtree.nearest(Point(p.center_x, p.center_y)))]))
                if d > 240.0:
                    far_pads.append((d, p.center_x, p.center_y))
            far_pads.sort(reverse=True)
            pad_anchors.extend((px, py) for _d, px, py in far_pads)
        else:
            for p in doc.pads.values():
                if p.layer_id not in (1, 2) or _pad_has_hole(p) or (p.net_name or "").strip().upper() != dom_u:
                    continue
                cid = pad_to_comp.get(p.id, "")
                if cid in doc.components and is_component_dnp(doc.components[cid]):
                    continue
                pad_anchors.append((round(p.center_x, 1), round(p.center_y, 1)))

        # 2) Uncovered grid cells inside THIS domain's multi-layer overlap
        grid_candidates = dp["grid_pts"] if (force_grid or not dom_vias) else dp["void_cells"]
        candidates = [(ax, ay, False) for ax, ay in pad_anchors] + [(gx, gy, True) for gx, gy in grid_candidates]

        desired_dom = max(4, int(math.ceil(dom_area_mm2 / max(target_mm2_per_via, 80.0))) + 1)
        dom_added = 0
        for ax, ay, is_grid_pt in candidates:
            # For grid points, skip cells already covered by an existing or newly placed same-domain via
            if is_grid_pt and dom_via_xy:
                nearest_d = min(math.hypot(ax - vx, ay - vy) for vx, vy in dom_via_xy)
                skip_thresh = (0.75 * pitch_mil) if force_grid else void_thresh_mil
                if nearest_d <= skip_thresh and (len(dom_via_xy) >= desired_dom or force_grid):
                    continue
            chosen_pt: tuple[float, float] | None = None
            if _is_clear_site(ax, ay, dom_u=dom_u, strict_overlap=True):
                chosen_pt = (round(ax, 2), round(ay, 2))
            else:
                rad_list = (24.0, 44.0, 68.0, 96.0) if is_grid_pt else (28.0, 44.0, 62.0, 84.0, 110.0, 145.0)
                strict_modes = (True,) if is_grid_pt else (True, False)
                for strict_ov in strict_modes:
                    for rad in rad_list:
                        for deg in range(0, 360, 30):
                            cx = round(ax + rad * math.cos(math.radians(deg)), 2)
                            cy = round(ay + rad * math.sin(math.radians(deg)), 2)
                            if _is_clear_site(cx, cy, dom_u=dom_u, strict_overlap=strict_ov):
                                chosen_pt = (cx, cy)
                                break
                        if chosen_pt is not None:
                            break
                    if chosen_pt is not None:
                        break
            if chosen_pt is None:
                continue
            if any(math.hypot(chosen_pt[0] - x0, chosen_pt[1] - y0) < min_grid_spacing_mil for x0, y0 in dom_via_xy):
                continue
            pcb_patcher.add_via(
                center_x=chosen_pt[0],
                center_y=chosen_pt[1],
                net_name=dom_net,
                hole_diameter=via_hole_mil,
                via_diameter=via_dia_mil,
                via_type="SUTURE",
            )
            existing_vias.append((chosen_pt[0], chosen_pt[1], 0.5 * via_dia_mil))
            dom_via_xy.append(chosen_pt)
            added_coords.append([chosen_pt[0], chosen_pt[1]])
            added_via_specs.append({"net": dom_net, "x": chosen_pt[0], "y": chosen_pt[1]})
            dom_added += 1
        if dom_added:
            added_by_net[dom_net] = added_by_net.get(dom_net, 0) + dom_added

    remaining_sparse = bool(check_sparse_gnd_stitching_vias(doc, board_poly, pad_to_comp, roles))
    remaining_no_stitch = any(iss.code == "GND_PLANES_NO_STITCHING_VIAS" for iss in audit_ground_plane_integrity(doc))
    return {
        "vias_added": len(added_coords),
        "gnd_via_coords": added_coords,
        "via_specs": added_via_specs,
        "vias_added_by_net": added_by_net,
        "nudged_silkscreen_vias": nudged_vias,
        "remaining_sparse": remaining_sparse,
        "remaining_no_stitching": remaining_no_stitch,
        "triggered_by": triggered_by,
        "grid_pitch_mm": round(pitch_mm_clamped, 2),
        "force_grid": bool(force_grid),
    }
