"""DFM Beautifier, RF Antipad Cutout, Thermal Via Array & Analog Quick-Patch Engine.

Backend for HITL MCP `#42 apply_dfm_and_thermal_fix` & CLI `rf-pilot fix-dfm-thermal`:
- Item #8: L1 Analog Quick-Patch declarative sub-circuit macros & unused op-amp voltage follower.
- Item #9: L2 SMA / RF / High-Speed pad reference-layer antipad auto-cutout with capacitance physics.
- Item #10: L2 Collision-safe Thermal Via Array generator with Before/After `audit_board_thermals`.
- Item #11: L2 DFM Beautifier — SMD Thermal Relief (`DIVERGENCE`) & polarity/function silkscreen `STRING`.
- Unified HITL Gate (`apply_dfm_and_thermal_fix`) + dual-column Before-vs-After SVG HTML report.
"""

from __future__ import annotations

import html
import json
import math
import re
from pathlib import Path
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import (
    arc_to_geometry, build_layer_any_ground_geometry, build_layer_copper_geometry, component_body_box,
    is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon, via_to_geometry,
)
from ..eprj3.parser import (
    MIL_TO_MM, ComponentPrimitive, PadPrimitive, PcbDocument, RawRecord,
    SafeEpcb2Patcher, find_epcb2_files, pad_belongs_to_comp_id, parse_epcb2,
)
from ..physics.impedance import C0_MM_PER_NS, solve_width_for_impedance_mil
from ..physics.stackups import resolve_stackup
from .analyzer import _reference_layer_for
from .fixer import _build_foreign_obstacles
from .ir_drop import is_positive_power_rail
from .outline_geom import build_board_outline_polygon, describe_outline_geometry, safe_inset_board_polygon
from .pmic_audit import estimate_component_body_polygon
from .preflight import designator_text_polygon
from .rlc_audit import classify_component_role
from .self_heal import verify_and_self_heal_pcb
from .thermal_mcad import audit_board_thermals, classify_thermal_package, compute_effective_theta_ja

EPS0_PF_PER_MM = 0.008854187817
VALID_DFM_THERMAL_ACTIONS: tuple[str, ...] = (
    "antipad", "thermal_vias", "thermal_relief", "polarity_silkscreen",
    "relocate_via_in_pad", "gnd_stitching", "fix_broken_mounting_holes", "solder_mask_bridge", "floating_via",
    "custom_rule_binding", "port_silkscreen", "unused_opamp_follower", "virtual_gnd_dummy_load", "power_input_protection",
)
DEFAULT_DFM_THERMAL_ACTIONS: tuple[str, ...] = ("antipad", "thermal_vias", "thermal_relief", "polarity_silkscreen")
_RF_CONN_KEYWORDS = ("SMA", "IPEX", "U.FL", "UFL", "COAX", "RF_CONN", "BNC", "MMCX", "MCX", "ANTENNA", "CHIP_ANT")
_RF_HS_NET_RE = re.compile(
    r"(?:^|_)(?:RF|ANT|LORA|WIFI|BLE|GNSS|GPS|SMA|USB_D[PN]|DP|DM|TX[PN]|RX[PN]|PCIE|HDMI|MIPI|ETH|SGMII|QSPI|SDIO|HS_)",
    re.IGNORECASE,
)


# === Item #8: L1 Analog Quick-Patch Declarative Macros & Unused Op-Amp Follower ===

def build_analog_quick_patch_subcircuit(patch_kind: str, **kwargs: Any) -> dict[str, Any]:
    """Build declarative `add_subcircuit`-compatible specs for verified analog/power quick-patches."""
    kind = str(patch_kind or "").strip().lower()
    if kind == "virtual_gnd_dummy_load":
        target_net = str(kwargs.get("target_net") or "2.5VOUT").strip()
        gnd_net = str(kwargs.get("gnd_net") or "{GND}").strip()
        value = str(kwargs.get("resistance_value") or "1kΩ").strip()
        tag = re.sub(r"[^A-Za-z0-9_]+", "_", target_net).strip("_") or "RAIL"
        return {
            "type": "add_subcircuit", "patch_kind": "virtual_gnd_dummy_load", "name": f"VGND_DUMMY_LOAD_{tag}",
            "placement_hint": str(kwargs.get("placement_hint") or "near_target").strip(), "mcu_pin_requests": [],
            "components": [{
                "role": "resistor", "prefix": "R", "value": value, "package": "0603", "lcsc_id": "C21190",
                "mpn": "0603WAF1001T5E", "manufacturer": "UNI-ROYAL", "part_class": "Basic Part", "voltage_rating": "75V",
                "pins": {"1": target_net, "2": gnd_net}, "pin_names": {"1": "1", "2": "2"},
                "purpose": "Virtual-ground / LDO minimum-load bleed resistor for loop stability",
            }],
            "notes": [f"Parallel 1kΩ Basic Part (C21190, 0603) from `{target_net}` to `{gnd_net}`."],
        }

    if kind == "power_input_protection":
        vin_raw = str(kwargs.get("vin_raw_net") or "VIN_RAW").strip()
        vin_prot = str(kwargs.get("vin_prot_net") or "VIN_PROT").strip()
        vin_filt = str(kwargs.get("vin_filt_net") or "VIN_FILT").strip()
        gnd_net = str(kwargs.get("gnd_net") or "{GND}").strip()
        gate_net = str(kwargs.get("gate_net") or gnd_net).strip()
        cap_pkg = "0603" if str(kwargs.get("bulk_cap_package") or "0805").strip().upper() == "0603" else "0805"
        cap_lcsc, cap_mpn = ("C96446", "CL10A106MA8NRNC") if cap_pkg == "0603" else ("C15850", "CL21A106KAYNNNE")
        return {
            "type": "add_subcircuit", "patch_kind": "power_input_protection", "name": "POWER_INPUT_PROTECTION",
            "placement_hint": str(kwargs.get("placement_hint") or "board_edge").strip(), "mcu_pin_requests": [],
            "components": [
                {
                    "role": "transistor", "prefix": "Q", "value": "AO3401A", "package": "SOT-23", "lcsc_id": "C15127",
                    "mpn": "AO3401A", "manufacturer": "Alpha & Omega (AOS)", "part_class": "Basic Part",
                    "pins": {"1": gate_net, "2": vin_prot, "3": vin_raw}, "pin_names": {"1": "G", "2": "S", "3": "D"},
                    "purpose": "High-side PMOS reverse-polarity protection (Drain->VIN_RAW, Source->VIN_PROT, Gate->GND/Zener)",
                },
                {
                    "role": "ferrite_bead", "prefix": "FB", "value": "600Ω@100MHz", "package": "0603", "lcsc_id": "C1015",
                    "mpn": "GZ1608D601TF", "manufacturer": "Sunlord", "part_class": "Basic Part",
                    "pins": {"1": vin_prot, "2": vin_filt}, "pin_names": {"1": "1", "2": "2"},
                    "purpose": "EMI input power ferrite bead filter (600Ω @ 100MHz)",
                },
                {
                    "role": "capacitor", "prefix": "C", "value": "10uF 25V", "package": cap_pkg, "lcsc_id": cap_lcsc,
                    "mpn": cap_mpn, "manufacturer": "Samsung", "part_class": "Basic Part", "voltage_rating": "25V",
                    "dielectric": "X5R", "pins": {"1": vin_filt, "2": gnd_net}, "pin_names": {"1": "1", "2": "2"},
                    "purpose": "Bulk input decoupling capacitor post-ferrite filter",
                },
            ],
            "notes": ["AO3401A (C15127) V_GS(max)=±12V: direct Gate->GND for <=10V; add 10V Zener + 100kΩ clamp for 12V-24V."],
        }
    raise ValueError(f"Unsupported analog quick-patch kind {patch_kind!r}. Supported: ['virtual_gnd_dummy_load', 'power_input_protection']")


def _find_component_by_designator(doc: PcbDocument, designator: str) -> ComponentPrimitive | None:
    target = (designator or "").strip().upper()
    return next((c for c in doc.components.values() if target and (c.designator or "").strip().upper() == target), None)


def _find_comp_pad_by_pin(doc: PcbDocument, comp_id: str, pin_num: str) -> PadPrimitive | None:
    want = str(pin_num).strip()
    return next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp_id) and str(p.num).strip() == want), None)


def _try_route_short_bridge(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, net_name: str, pad_a: PadPrimitive, pad_b: PadPrimitive,
    *, width_mil: float = 8.0, min_clearance_mil: float = 6.0, dry_run: bool = False,
) -> tuple[bool, list[str], list[tuple[tuple[float, float], tuple[float, float]]]]:
    layer_id = pad_a.layer_id if pad_a.layer_id in (1, 2) else 1
    if pad_b.layer_id not in (layer_id, 12) and pad_a.layer_id != 12:
        return False, [], []
    p1, p2 = (round(pad_a.center_x, 4), round(pad_a.center_y, 4)), (round(pad_b.center_x, 4), round(pad_b.center_y, 4))
    dx, dy = p2[0] - p1[0], p2[1] - p1[1]
    dist = math.hypot(dx, dy)
    if dist < 0.5:
        return True, [], []

    obs = (
        [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id == layer_id and ln.net_name != net_name]
        + [arc_to_geometry(a) for a in doc.arcs.values() if a.layer_id == layer_id and a.net_name != net_name]
        + [pad_to_geometry(p) for p in doc.pads.values() if p.id not in (pad_a.id, pad_b.id) and p.layer_id in (layer_id, 12) and p.net_name != net_name]
        + [via_to_geometry(v) for v in doc.vias.values() if v.net_name != net_name]
    )
    foreign_obs = unary_union(obs) if obs else Polygon()
    prohib = [g for rg in doc.regions.values() if rg.prohibits_tracks and rg.layer_id in (layer_id, 0, 12) and (g := parse_complex_polygon(rg.path)) is not None and not g.is_empty]
    prohibit_u = unary_union(prohib) if prohib else Polygon()
    bpoly = build_board_outline_polygon(doc)
    safe_board = safe_inset_board_polygon(bpoly, 10.0) if (bpoly is not None and not bpoly.is_empty) else None

    nx, ny = -dy / dist, dx / dist
    cands: list[list[tuple[float, float]]] = [[p1, p2], [p1, (p1[0], p2[1]), p2], [p1, (p2[0], p1[1]), p2]] + [
        [p1, (round(p1[0] + nx * off, 3), round(p1[1] + ny * off, 3)), (round(p2[0] + nx * off, 3), round(p2[1] + ny * off, 3)), p2]
        for off in (25.0, -25.0, 45.0, -45.0, 70.0, -70.0)
    ]
    req_buf = width_mil / 2.0 + min_clearance_mil
    chosen: list[tuple[tuple[float, float], tuple[float, float]]] | None = None
    for pts in cands:
        segs, ok = [], True
        for i in range(len(pts) - 1):
            a_pt, b_pt = pts[i], pts[i + 1]
            if math.hypot(b_pt[0] - a_pt[0], b_pt[1] - a_pt[1]) < 0.2:
                continue
            ls = LineString([a_pt, b_pt])
            env = ls.buffer(req_buf, cap_style="round", quad_segs=4)
            if (safe_board is not None and not safe_board.contains(ls)) or (not foreign_obs.is_empty and env.intersects(foreign_obs)) or (not prohibit_u.is_empty and env.intersects(prohibit_u)):
                ok = False
                break
            segs.append((a_pt, b_pt))
        if ok and segs:
            chosen = segs
            break
    if chosen is None:
        return False, [], []
    added_ids = [] if dry_run else [patcher.add_line(net_name, layer_id, a[0], a[1], b[0], b[1], width_mil) for a, b in chosen]
    return True, added_ids, chosen


def apply_unused_opamp_voltage_follower(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, *,
    designator: str, out_pin: str, neg_in_pin: str, pos_in_pin: str,
    bias_net: str = "GND", dry_run: bool = False,
) -> dict[str, Any]:
    """Safely terminate an unused op-amp channel as a unity-gain voltage follower (`OUT -> -IN`, `+IN -> bias_net`)."""
    comp = _find_component_by_designator(doc, designator)
    if comp is None:
        return {"applied": False, "designator": designator, "error": f"Component `{designator}` not found", "warnings": [f"Component `{designator}` not found"]}
    des = comp.designator or designator
    out_p, neg_p, pos_p = (_find_comp_pad_by_pin(doc, comp.id, p) for p in (out_pin, neg_in_pin, pos_in_pin))
    missing = [f"pin {pn}" for pn, pad in ((out_pin, out_p), (neg_in_pin, neg_p), (pos_in_pin, pos_p)) if pad is None]
    if missing:
        msg = f"Missing pad(s) on `{des}`: {', '.join(missing)}"
        return {"applied": False, "designator": des, "error": msg, "warnings": [msg]}
    assert out_p is not None and neg_p is not None and pos_p is not None

    existing_u = {p.net_name.strip().upper() for p in doc.pads.values() if p.net_name} | {n.strip().upper() for n in doc.net_types}
    base_fb = f"OPAMP_BUF_{des}_P{str(out_pin).strip()}"
    fb_net, suffix = base_fb, 1
    while fb_net.upper() in existing_u and fb_net.upper() not in {out_p.net_name.strip().upper(), neg_p.net_name.strip().upper()}:
        fb_net, suffix = f"{base_fb}_{suffix}", suffix + 1

    pin_updates = [
        {"pin": str(out_pin), "role": "OUT", "old_net": out_p.net_name, "new_net": fb_net},
        {"pin": str(neg_in_pin), "role": "-IN", "old_net": neg_p.net_name, "new_net": fb_net},
        {"pin": str(pos_in_pin), "role": "+IN", "old_net": pos_p.net_name, "new_net": bias_net},
    ]
    if not dry_run:
        patcher.update_pad_net(comp.id, str(out_pin), new_net=fb_net)
        patcher.update_pad_net(comp.id, str(neg_in_pin), new_net=fb_net)
        patcher.update_pad_net(comp.id, str(pos_in_pin), new_net=bias_net)

    routed, added_line_ids, segs = _try_route_short_bridge(doc, patcher, fb_net, out_p, neg_p, dry_run=dry_run)
    warnings_out = [
        f"PCB-only netlist mutation on `{des}` (`{fb_net}`, `+IN -> {bias_net}`): schematic `.esch2` was NOT modified; update the schematic before running 'Update PCB from Schematic' to prevent reverting this termination.",
        f"Assigned `+IN` (pin {pos_in_pin}) on `{des}` to `{bias_net}` without auto-routing `+IN` copper/via — connect `+IN` to `{bias_net}` before fabrication (for single-supply non-RRI op-amps such as TL072/NE5532, tie `+IN` to mid-rail VREF rather than GND).",
    ]
    if not routed:
        warnings_out.append(f"Assigned `{fb_net}` on `{des}` pins {out_pin}/{neg_in_pin}, but direct bridge was blocked; route via A*.")
    return {
        "applied": not dry_run, "dry_run": dry_run, "designator": des, "component_id": comp.id,
        "pcb_only_mutation": True, "schematic_synced": False,
        "feedback_net": fb_net, "bias_net": bias_net, "pin_updates": pin_updates,
        "feedback_trace_routed": routed, "added_line_ids": added_line_ids,
        "bridge_segments_mil": [[list(a), list(b)] for a, b in segs], "warnings": warnings_out,
    }


# === Item #9: L2 SMA / High-Speed Pad Reference-Layer Antipad Auto-Cutout ===

def _pad_dimensions_mil(pad: PadPrimitive) -> tuple[float, float]:
    dp = pad.default_pad
    if isinstance(dp, dict):
        w, h = float(dp.get("width", 0.0) or 0.0), float(dp.get("height", 0.0) or 0.0)
        if w > 0.1 and h > 0.1:
            return w, h
    x0, y0, x1, y1 = pad_to_geometry(pad).bounds
    return max(x1 - x0, 1.0), max(y1 - y0, 1.0)


def _estimate_pad_capacitance_pf(w_mil: float, h_mil: float, height_mm: float, er: float) -> float:
    w_mm, l_mm, h_eff = max(w_mil * MIL_TO_MM, 0.05), max(h_mil * MIL_TO_MM, 0.05), max(height_mm, 0.03)
    c_plate = EPS0_PF_PER_MM * er * ((w_mm * l_mm) / h_eff)
    c_fringe = EPS0_PF_PER_MM * (0.5 * (er + 1.0)) * (2.0 * (w_mm + l_mm)) * (0.28 * math.log(1.0 + (2.0 * math.pi * min(w_mm, l_mm)) / h_eff) / math.pi)
    return c_plate + c_fringe


def _compute_next_ref_height_mm(doc: PcbDocument, pad_layer: int, ref_layer: int, h_before_mm: float, board_th_mm: float) -> float:
    copper = doc.copper_layer_ids() or [1, 2]
    if len(copper) <= 2:
        return max(board_th_mm * 1.8, h_before_mm * 2.5)
    if pad_layer in doc.layer_phys and ref_layer in doc.layer_phys and ref_layer in copper:
        z_pad, z_ref = doc.layer_phys[pad_layer].z_index, doc.layer_phys[ref_layer].z_index
        nxt_i = copper.index(ref_layer) + (1 if z_ref >= z_pad else -1)
        if 0 <= nxt_i < len(copper) and copper[nxt_i] in doc.layer_phys:
            z_lo, z_hi = sorted((z_pad, doc.layer_phys[copper[nxt_i]].z_index))
            sub_mil = sum(
                lp.thickness_mil for lid, lp in doc.layer_phys.items()
                if z_lo < lp.z_index < z_hi and (lid not in doc.layers or doc.layers[lid].layer_type.upper() == "SUBSTRATE") and lp.thickness_mil > 0.0
            )
            if sub_mil * MIL_TO_MM > h_before_mm * 1.25:
                return round(sub_mil * MIL_TO_MM, 4)
    return round(h_before_mm + max(board_th_mm - 2.0 * h_before_mm - 0.10, h_before_mm * 2.5), 4)


def _pad_rf_discontinuity_metrics(
    w_mil: float, h_mil: float, h_before_mm: float, h_after_mm: float, er: float, freq_ghz: float, z0_ohm: float = 50.0,
) -> dict[str, float]:
    c_b, c_a = _estimate_pad_capacitance_pf(w_mil, h_mil, h_before_mm, er), _estimate_pad_capacitance_pf(w_mil, h_mil, h_after_mm, er)
    dc = c_b - c_a

    def _shunt(c_pf: float) -> tuple[float, float]:
        xv = math.pi * freq_ghz * (c_pf * 1e-3) * z0_ohm
        rl = -20.0 * math.log10(max(xv / math.sqrt(1.0 + xv * xv), 1e-6))
        l_nh = (z0_ohm * math.sqrt(0.5 * (er + 1.0)) / C0_MM_PER_NS) * (max(w_mil, h_mil) * MIL_TO_MM)
        return round(rl, 2), round(math.sqrt(max(l_nh, 1e-6) / max(c_pf * 1e-3, 1e-9)), 2)

    rl_b, z_b = _shunt(c_b)
    rl_a, z_a = _shunt(c_a)
    dip_b, dip_a = max(0.0, z0_ohm - z_b), max(0.0, z0_ohm - z_a)
    return {
        "c_before_pf": round(c_b, 4), "c_after_pf": round(c_a, 4), "delta_c_pf": round(dc, 4),
        "cap_reduction_pct": round((dc / max(c_b, 1e-9)) * 100.0, 1),
        "z_pad_before_ohm": z_b, "z_pad_after_ohm": z_a, "z_dip_before_ohm": round(dip_b, 2),
        "z_dip_after_ohm": round(dip_a, 2), "z_dip_reduction_ohm": round(max(0.0, dip_b - dip_a), 2),
        "return_loss_before_db": rl_b, "return_loss_after_db": rl_a,
    }


def apply_antipad_cutouts(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, *,
    target_designators: list[str] | None = None, target_nets: list[str] | None = None,
    antipad_clearance_mil: float = 12.0, freq_ghz: float = 2.45,
    stackup_name: str | None = None, dry_run: bool = False,
) -> dict[str, Any]:
    """Auto-generate collision-safe reference-layer `PROHIBIT` (`COPPER`/`PLANE`) antipads under oversized RF/HS pads."""
    stackup = resolve_stackup(doc, stackup_name)
    w50_mil = solve_width_for_impedance_mil(50.0, stackup, freq_ghz=freq_ghz).width_mil
    oversize_thresh = max(1.8 * w50_mil, 24.0)
    des_filter = {d.strip().upper() for d in (target_designators or []) if d and d.strip()}
    net_filter = {n.strip().upper() for n in (target_nets or []) if n and n.strip()}
    explicit_mode = bool(des_filter or net_filter)

    comps_by_len = sorted(doc.components.values(), key=lambda c: len(c.id), reverse=True)
    pad_owner = {p.id: o for p in doc.pads.values() if (o := next((c for c in comps_by_len if pad_belongs_to_comp_id(p.id, c.id)), None)) is not None}

    candidates: list[dict[str, Any]] = []
    for pad in sorted(doc.pads.values(), key=lambda p: p.id):
        net_u = pad.net_name.strip().upper()
        if not net_u or is_ground_net_name(net_u) or is_positive_power_rail(net_u) or pad.layer_id not in (1, 2, 12):
            continue
        owner = pad_owner.get(pad.id)
        des = (owner.designator if owner else "").strip()
        ctxt = f"{des} {owner.attrs.get('DeviceName', '')} {owner.attrs.get('FootprintName', '')} {owner.attrs.get('Value', '')}".upper() if owner else ""
        from .power_isolation_audit import is_diode_not_rf_sma
        is_rf_conn = any(k in ctxt for k in _RF_CONN_KEYWORDS) and not (owner is not None and is_diode_not_rf_sma(owner, pin_nets=doc.component_pin_nets.get(owner.id)))
        pw, ph = _pad_dimensions_mil(pad)
        if explicit_mode:
            if (des_filter and des.upper() not in des_filter and not (net_filter and net_u in net_filter)) or (not des_filter and net_filter and net_u not in net_filter):
                continue
            if not is_rf_conn and max(pw, ph) < max(1.2 * w50_mil, 18.0):
                continue
        elif not (is_rf_conn or _RF_HS_NET_RE.search(net_u)) or max(pw, ph) < oversize_thresh:
            continue
        candidates.append({
            "kind": "pad", "id": pad.id, "designator": des or pad.id, "net_name": pad.net_name,
            "sig_layer": 1 if pad.layer_id == 12 else pad.layer_id, "cx": pad.center_x, "cy": pad.center_y,
            "w_mil": pw, "h_mil": ph, "angle": pad.pad_angle, "geom": pad_to_geometry(pad),
        })

    for via in sorted(doc.vias.values(), key=lambda v: v.id):
        net_u = via.net_name.strip().upper()
        if not net_u or is_ground_net_name(net_u) or is_positive_power_rail(net_u):
            continue
        if (explicit_mode and (not net_filter or net_u not in net_filter)) or (not explicit_mode and not _RF_HS_NET_RE.search(net_u)):
            continue
        if via.via_diameter >= max(1.8 * w50_mil, 22.0):
            candidates.append({
                "kind": "via", "id": via.id, "designator": f"VIA:{via.id[:8]}", "net_name": via.net_name,
                "sig_layer": 1, "cx": via.center_x, "cy": via.center_y,
                "w_mil": via.via_diameter, "h_mil": via.via_diameter, "angle": 0.0, "geom": via_to_geometry(via),
            })

    cutouts, skipped, warnings_out = [], [], []
    ref_foreign_cache: dict[int, Any] = {}
    ref_gnd_cache: dict[int, Any] = {}

    def _foreign_sig_on(layer_id: int) -> Any:
        if layer_id not in ref_foreign_cache:
            geoms = (
                [line_to_geometry(ln) for ln in doc.lines.values() if ln.layer_id == layer_id and ln.net_name and not is_ground_net_name(ln.net_name)]
                + [arc_to_geometry(a) for a in doc.arcs.values() if a.layer_id == layer_id and a.net_name and not is_ground_net_name(a.net_name)]
                + [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id == layer_id and p.net_name and not is_ground_net_name(p.net_name)]
            )
            ref_foreign_cache[layer_id] = unary_union(geoms) if geoms else Polygon()
        return ref_foreign_cache[layer_id]

    for cand in candidates:
        ref_layer = _reference_layer_for(doc, int(cand["sig_layer"]))
        ref_gnd = ref_gnd_cache.setdefault(ref_layer, build_layer_any_ground_geometry(doc, ref_layer))
        pad_geom = cand["geom"]
        if any(
            rg.layer_id in (ref_layer, 0, 12) and rg.prohibits_copper_or_plane
            and (rg_p := parse_complex_polygon(rg.path)) is not None and not rg_p.is_empty
            and rg_p.intersection(pad_geom).area >= 0.80 * max(pad_geom.area, 1.0)
            for rg in doc.regions.values()
        ):
            skipped.append({"id": cand["id"], "designator": cand["designator"], "net_name": cand["net_name"], "ref_layer": ref_layer, "reason": "already_has_antipad"})
            continue

        cx, cy, pw, ph, ang = float(cand["cx"]), float(cand["cy"]), float(cand["w_mil"]), float(cand["h_mil"]), float(cand["angle"])
        foreign_ref = _foreign_sig_on(ref_layer)
        chosen_poly: Polygon | None = None
        used_clr, shrunk = float(antipad_clearance_mil), False
        for try_clr in (float(antipad_clearance_mil), max(4.0, float(antipad_clearance_mil) * 0.5), 3.0):
            rect = shapely_box(cx - (pw / 2.0 + try_clr), cy - (ph / 2.0 + try_clr), cx + (pw / 2.0 + try_clr), cy + (ph / 2.0 + try_clr))
            if abs(ang % 180.0) > 1.0:
                rect = affinity.rotate(rect, ang, origin=(cx, cy))
            if foreign_ref.is_empty or not rect.intersects(foreign_ref.buffer(4.0)):
                chosen_poly, used_clr, shrunk = rect, try_clr, try_clr < float(antipad_clearance_mil) - 0.1
                break
            if not foreign_ref.buffer(4.0).contains(Point(cx, cy)):
                clipped = rect.difference(foreign_ref.buffer(6.0))
                if hasattr(clipped, "geoms"):
                    parts = [g for g in clipped.geoms if isinstance(g, Polygon) and not g.is_empty]
                    clipped = max(parts, key=lambda g: g.area) if parts else Polygon()
                if isinstance(clipped, Polygon) and not clipped.is_empty and clipped.intersection(pad_geom).area >= 0.65 * max(pad_geom.area, 1.0):
                    chosen_poly, used_clr, shrunk = clipped, try_clr, True
                    break

        if chosen_poly is None:
            warnings_out.append(f"Skipped antipad under `{cand['designator']}` ({cand['net_name']}) on L{ref_layer}: foreign trace crosses pad center.")
            skipped.append({"id": cand["id"], "designator": cand["designator"], "net_name": cand["net_name"], "ref_layer": ref_layer, "reason": "foreign_trace_collision_on_ref_layer"})
            continue
        if shrunk:
            warnings_out.append(f"Antipad under `{cand['designator']}` ({cand['net_name']}) on L{ref_layer} shrunk/clipped ({used_clr:.1f} mil) to clear foreign trace.")

        h_before = stackup.prepreg_h_mm
        h_after = _compute_next_ref_height_mm(doc, int(cand["sig_layer"]), ref_layer, h_before, stackup.board_thickness_mm)
        phys = _pad_rf_discontinuity_metrics(pw, ph, h_before, h_after, stackup.er, freq_ghz)
        region_id, reg_name = "", f"ANTIPAD_{cand['designator']}_{cand['net_name']}"
        if not dry_run:
            bx0, by0, bx1, by1 = chosen_poly.bounds
            if abs(chosen_poly.area - (bx1 - bx0) * (by1 - by0)) < 1.0:
                region_id = patcher.add_keepout_region(ref_layer, (bx0, by0, bx1 - bx0, by1 - by0), name=reg_name, prohibit_types=["COPPER", "PLANE"])
            else:
                region_id = patcher.add_keepout_polygon(ref_layer, [(float(x), float(y)) for x, y in chosen_poly.exterior.coords], name=reg_name, prohibit_types=["COPPER", "PLANE"])

        cutouts.append({
            "id": cand["id"], "kind": cand["kind"], "designator": cand["designator"], "net_name": cand["net_name"],
            "sig_layer": int(cand["sig_layer"]), "ref_layer": ref_layer, "region_id": region_id, "region_name": reg_name,
            "center_mil": [round(cx, 2), round(cy, 2)], "pad_size_mil": [round(pw, 2), round(ph, 2)],
            "cutout_bbox_mil": [round(float(v), 2) for v in chosen_poly.bounds],
            "cutout_vertices_mil": [[round(float(x), 2), round(float(y), 2)] for x, y in chosen_poly.exterior.coords],
            "clearance_mil": round(used_clr, 2), "shrunk_for_foreign_trace": shrunk,
            "ref_layer_had_copper": bool(not ref_gnd.is_empty and ref_gnd.intersects(pad_geom)),
            "h_before_mm": round(h_before, 4), "h_after_mm": round(h_after, 4), **phys,
        })

    return {
        "applied": (not dry_run) and bool(cutouts), "dry_run": dry_run, "stackup_name": stackup.name,
        "w50_mil": round(w50_mil, 2), "cutout_count": len(cutouts),
        "total_delta_c_pf": round(sum(c["delta_c_pf"] for c in cutouts), 4),
        "cutouts": cutouts, "skipped": skipped, "warnings": warnings_out,
    }


# === Item #10: L2 Collision-Safe Thermal Via Array Generator ===

def _invalidate_doc_geom_caches(doc: PcbDocument) -> None:
    for attr in ("_layer_copper_geom_cache", "_layer_gnd_domains_cache", "_layer_any_gnd_cache"):
        if hasattr(doc, attr):
            setattr(doc, attr, {})


def apply_thermal_via_arrays(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, *,
    target_designators: list[str] | None = None, via_pitch_mil: float = 45.0,
    via_drill_mil: float = 11.811, via_dia_mil: float = 20.0, via_type: str = "NORMAL",
    min_clearance_mil: float = 7.0, ambient_temp_c: float = 25.0,
    max_vias_per_ic: int = 16, dry_run: bool = False,
) -> dict[str, Any]:
    """Generate collision-safe GND thermal via arrays under/around hot power ICs with Before/After T_J verification."""
    before_report = audit_board_thermals(doc, ambient_temp_c=ambient_temp_c)
    before_by_des = {p.designator.upper(): p for p in before_report.profiles}
    des_filter = [d.strip().upper() for d in (target_designators or []) if d and d.strip()]
    if des_filter:
        targets = [(c, before_by_des.get(du)) for du in des_filter if (c := _find_component_by_designator(doc, du)) is not None]
    else:
        chosen = [p for p in before_report.profiles if p.severity in ("CRITICAL", "WARNING")] or [p for p in before_report.profiles if p.thermal_via_count < 6]
        targets = [(c, prof) for prof in chosen if (c := doc.components.get(prof.comp_id)) is not None]
    if not targets:
        return {"applied": False, "dry_run": dry_run, "total_vias_added": 0, "targets": [], "warnings": ["No hot or target power ICs found."]}

    bpoly = build_board_outline_polygon(doc)
    safe_board = safe_inset_board_polygon(bpoly, 20.0) if (bpoly is not None and not bpoly.is_empty) else None
    copper_layers = doc.copper_layer_ids() or [1, 2]
    vr, clr = max(float(via_dia_mil) / 2.0, 5.0), max(float(min_clearance_mil), 6.0)
    eff_pitch = max(float(via_dia_mil) + clr + 2.0, float(via_pitch_mil))
    min_via_sep = max(eff_pitch * 0.85, float(via_dia_mil) + clr)

    prohibit_u = unary_union([g for rg in doc.regions.values() if (rg.prohibits_vias or rg.prohibits_copper_or_plane) and (g := parse_complex_polygon(rg.path)) is not None and not g.is_empty] or [Polygon()])
    all_gnd_nets = sorted({
        n.strip()
        for n in (
            [p.net_name for p in doc.pads.values()]
            + [pr.net_name for pr in doc.pours.values()]
            + [fl.net_name for fl in doc.fills.values()]
        )
        if n and is_ground_net_name(n)
    })
    non_gnd_obs_cache: dict[str, Any] = {}
    gnd_sink_cache: dict[str, Any] = {}
    other_gnd_pour_cache: dict[str, Any] = {}

    def _foreign_obs_for_gnd(target_net: str) -> Any:
        key = target_net.upper()
        if key not in non_gnd_obs_cache:
            same_nets = {n for n in all_gnd_nets if n.upper() == key} | {target_net}
            non_gnd_obs_cache[key] = unary_union(
                [fg for lid in copper_layers if not (fg := _build_foreign_obstacles(doc, same_nets, lid)).is_empty] or [Polygon()]
            )
        return non_gnd_obs_cache[key]

    def _gnd_sink_for_net(target_net: str) -> Any:
        key = target_net.upper()
        if key not in gnd_sink_cache:
            inner = [ig for lid in copper_layers if lid not in (1, 2) and not (ig := build_layer_copper_geometry(doc, lid, target_net)).is_empty]
            outer = inner or [ig for lid in (2, 1) if not (ig := build_layer_copper_geometry(doc, lid, target_net)).is_empty]
            gnd_sink_cache[key] = unary_union(outer) if outer else None
        return gnd_sink_cache[key]

    def _other_gnd_pours_for(target_net: str) -> Any:
        key = target_net.upper()
        if key not in other_gnd_pour_cache:
            geoms = [
                pg
                for pr in doc.pours.values()
                if pr.net_name and is_ground_net_name(pr.net_name) and pr.net_name.strip().upper() != key
                and (pg := parse_complex_polygon(pr.path)) is not None and not pg.is_empty
            ]
            other_gnd_pour_cache[key] = unary_union(geoms) if geoms else Polygon()
        return other_gnd_pour_cache[key]

    placed_vias_xy = [(float(v.center_x), float(v.center_y), max(float(v.via_diameter) / 2.0, 5.0)) for v in doc.vias.values()]
    all_bodies = {cid: shapely_box(*component_body_box(doc, c)) for cid, c in doc.components.items()}
    target_results, all_added_coords, warnings_out = [], [], []

    for comp, prof_before in targets:
        des = comp.designator or comp.id
        body_poly = estimate_component_body_polygon(doc, comp)[0]
        comp_gnd_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and is_ground_net_name(p.net_name)]
        zone = body_poly.buffer(105.0)
        if safe_board is not None:
            zone = zone.intersection(safe_board)
        if zone.is_empty:
            warnings_out.append(f"Thermal via zone around `{des}` is empty after board outline inset.")
            continue

        # Resolve this IC's exact ground domain (never blindly short PGND/AGND/DGND to GND!)
        if comp_gnd_pads:
            net_scores: dict[str, tuple[float, int, str]] = {}
            for gp in comp_gnd_pads:
                nm = gp.net_name.strip()
                k = nm.upper()
                pw, ph = _pad_dimensions_mil(gp)
                prev_a, prev_c, prev_n = net_scores.get(k, (0.0, 0, nm))
                net_scores[k] = (prev_a + pw * ph, prev_c + 1, prev_n)
            target_gnd_net = max(net_scores.values(), key=lambda t: (t[0], t[1]))[2]
        else:
            best_area, target_gnd_net = 0.0, "GND"
            for gn in all_gnd_nets:
                sink_g = _gnd_sink_for_net(gn)
                if sink_g is not None and not sink_g.is_empty:
                    ov_area = float(sink_g.intersection(zone).area)
                    if ov_area > best_area:
                        best_area, target_gnd_net = ov_area, gn

        gnd_pads = [p for p in comp_gnd_pads if p.net_name.strip().upper() == target_gnd_net.upper()]
        non_gnd_obs = _foreign_obs_for_gnd(target_gnd_net)
        gnd_sink = _gnd_sink_for_net(target_gnd_net)
        other_gnd_pours = _other_gnd_pours_for(target_gnd_net)

        exposed_pads = [pg for gp in gnd_pads if min(_pad_dimensions_mil(gp)) >= 55.0 and isinstance((pg := pad_to_geometry(gp)), Polygon)]
        small_own = [pad_to_geometry(gp) for gp in gnd_pads if min(_pad_dimensions_mil(gp)) < 55.0]
        avoid_extra = unary_union(
            [b for cid, b in all_bodies.items() if cid != comp.id and doc.components[cid].layer_id == comp.layer_id]
            + [pad_to_geometry(p) for p in doc.pads.values() if not pad_belongs_to_comp_id(p.id, comp.id) and p.net_name.strip().upper() == target_gnd_net.upper()]
            + small_own
            + ([other_gnd_pours] if not other_gnd_pours.is_empty else [])
            or [Polygon()]
        )
        anchor = unary_union([pad_to_geometry(p) for p in gnd_pads]).centroid if gnd_pads else body_poly.centroid

        grid_cands: list[tuple[int, float, float, float]] = []
        for ep in exposed_pads:
            inner_ep = ep.buffer(-(vr + 2.0))
            if inner_ep.is_empty:
                continue
            ex0, ey0, ex1, ey1 = inner_ep.bounds
            nx_c, ny_c = max(1, int((ex1 - ex0) // eff_pitch) + 1), max(1, int((ey1 - ey0) // eff_pitch) + 1)
            ox, oy = 0.5 * (ex0 + ex1) - 0.5 * (nx_c - 1) * eff_pitch, 0.5 * (ey0 + ey1) - 0.5 * (ny_c - 1) * eff_pitch
            for ix in range(nx_c):
                for iy in range(ny_c):
                    cx, cy = round(ox + ix * eff_pitch, 2), round(oy + iy * eff_pitch, 2)
                    if inner_ep.contains(pt := Point(cx, cy)):
                        grid_cands.append((0, float(pt.distance(anchor)), cx, cy))

        zx0, zy0, zx1, zy1 = zone.bounds
        for kx in range(int(math.floor((zx0 - anchor.x) / eff_pitch)), int(math.ceil((zx1 - anchor.x) / eff_pitch)) + 1):
            for ky in range(int(math.floor((zy0 - anchor.y) / eff_pitch)), int(math.ceil((zy1 - anchor.y) / eff_pitch)) + 1):
                cx, cy = round(anchor.x + kx * eff_pitch, 2), round(anchor.y + ky * eff_pitch, 2)
                if zone.contains(pt := Point(cx, cy)) and (gnd_sink is None or gnd_sink.buffer(-(vr + 3.0)).contains(pt)):
                    grid_cands.append((1, float(pt.distance(anchor)), cx, cy))

        grid_cands.sort(key=lambda t: (t[0], t[1]))
        added_here: list[dict[str, Any]] = []
        for tier, _, cx, cy in grid_cands:
            if len(added_here) >= int(max_vias_per_ic):
                break
            pt = Point(cx, cy)
            if (safe_board is not None and not safe_board.contains(pt)) or (not non_gnd_obs.is_empty and pt.buffer(vr + clr, quad_segs=6).intersects(non_gnd_obs)):
                continue
            if (not prohibit_u.is_empty and pt.buffer(vr + 2.0, quad_segs=6).intersects(prohibit_u)) or (tier > 0 and not avoid_extra.is_empty and pt.buffer(vr + 2.0, quad_segs=6).intersects(avoid_extra)):
                continue
            if any(math.hypot(cx - vx, cy - vy) < max(min_via_sep, vr + orad + clr) for vx, vy, orad in placed_vias_xy):
                continue
            via_id = "" if dry_run else patcher.add_via(cx, cy, net_name=target_gnd_net, hole_diameter=via_drill_mil, via_diameter=via_dia_mil, via_type=via_type)
            placed_vias_xy.append((cx, cy, vr))
            all_added_coords.append((cx, cy))
            added_here.append({"via_id": via_id, "net_name": target_gnd_net, "x_mil": cx, "y_mil": cy, "tier": "via_in_pad" if tier == 0 else "adjacent_gnd_array"})

        entry: dict[str, Any] = {
            "designator": des, "comp_id": comp.id, "net_name": target_gnd_net, "vias_added": len(added_here), "via_pitch_mil": round(eff_pitch, 2),
            "via_drill_mil": round(float(via_drill_mil), 3), "via_dia_mil": round(float(via_dia_mil), 2), "via_type": via_type, "placed_vias": added_here,
        }
        if prof_before is not None:
            entry.update({"before_via_count": prof_before.thermal_via_count, "before_theta_ja": prof_before.theta_ja_eff_c_per_w, "before_tj_c": prof_before.tj_c, "p_diss_w": prof_before.p_diss_w})
            if dry_run:
                _, th_min, th_fl, _, sk = classify_thermal_package(comp, doc)
                proj_vias = prof_before.thermal_via_count + len(added_here)
                proj_in = prof_before.inner_cu_area_mm2 if prof_before.inner_cu_area_mm2 > 5.0 else (400.0 if gnd_sink is not None else 0.0)
                proj_th = compute_effective_theta_ja(th_min, th_fl, prof_before.outer_cu_area_mm2, proj_vias, proj_in, spread_factor=sk)
                proj_tj = round(ambient_temp_c + prof_before.p_diss_w * proj_th, 1)
                entry.update({"after_via_count": proj_vias, "after_theta_ja": proj_th, "after_tj_c": proj_tj, "delta_theta_ja": round(proj_th - prof_before.theta_ja_eff_c_per_w, 2), "delta_tj_c": round(proj_tj - prof_before.tj_c, 1)})
        target_results.append(entry)

    after_report = None
    if not dry_run and all_added_coords:
        _invalidate_doc_geom_caches(doc)
        after_report = audit_board_thermals(doc, ambient_temp_c=ambient_temp_c)
        after_by_des = {p.designator.upper(): p for p in after_report.profiles}
        for entry in target_results:
            if (pa := after_by_des.get(str(entry["designator"]).upper())) is not None:
                entry.update({"after_via_count": pa.thermal_via_count, "after_theta_ja": pa.theta_ja_eff_c_per_w, "after_tj_c": pa.tj_c})
                if "before_theta_ja" in entry:
                    entry["delta_theta_ja"] = round(pa.theta_ja_eff_c_per_w - float(entry["before_theta_ja"]), 2)
                if "before_tj_c" in entry:
                    entry["delta_tj_c"] = round(pa.tj_c - float(entry["before_tj_c"]), 1)

    if after_report is not None:
        after_peak_tj = after_report.peak_tj_c
    elif before_report.profiles:
        proj_by_des = {str(t["designator"]).upper(): float(t["after_tj_c"]) for t in target_results if "after_tj_c" in t}
        after_peak_tj = max(proj_by_des.get(p.designator.upper(), p.tj_c) for p in before_report.profiles)
    else:
        after_peak_tj = before_report.peak_tj_c

    return {
        "applied": (not dry_run) and bool(all_added_coords), "dry_run": dry_run, "total_vias_added": len(all_added_coords),
        "added_via_coords": [[x, y] for x, y in all_added_coords], "targets": target_results,
        "before_peak_tj_c": before_report.peak_tj_c,
        "after_peak_tj_c": after_peak_tj,
        "warnings": warnings_out,
    }


# === Item #11: L2 DFM Beautifier — Thermal Relief & Polarity/Function Silkscreen ===

def apply_smd_thermal_relief(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, *,
    spoke_width_mil: float = 10.0, spoke_space_mil: float = 10.0,
    spoke_angle_deg: int = 90, dry_run: bool = False,
) -> dict[str, Any]:
    """Enforce EasyEDA Pro V3 thermal relief (`connectMode='DIVERGENCE'`) on SMD pads and board copper pour rule."""
    sw, ss, sa = round(float(spoke_width_mil), 4), round(float(spoke_space_mil), 4), int(spoke_angle_deg)
    patched_pads, skipped_thermal = [], []

    for (rtype, pad_id), rec in sorted(doc.compacted_records.items()):
        if rtype != "PAD" or not isinstance(rec.data, dict):
            continue
        d, lid = rec.data, int(rec.data.get("layerId", 1))
        if lid not in (1, 2) or d.get("hole") is not None or str(d.get("connectMode") or "").strip().upper() != "DIRECT":
            continue
        dp = d.get("defaultPad")
        pw = float(dp.get("width", 0.0) or 0.0) if isinstance(dp, dict) else 0.0
        ph = float(dp.get("height", 0.0) or 0.0) if isinstance(dp, dict) else 0.0
        net_name = str(d.get("netName") or "")
        if min(pw, ph) >= 85.0 and is_ground_net_name(net_name):
            skipped_thermal.append(pad_id)
            continue
        patched_pads.append({"pad_id": pad_id, "net_name": net_name, "layer_id": lid, "old_connect_mode": "DIRECT", "new_connect_mode": "DIVERGENCE", "spoke_width_mil": sw, "spoke_space_mil": ss, "spoke_angle_deg": sa})
        if not dry_run:
            new_pad = {**d, "connectMode": "DIVERGENCE", "spokeSpace": ss, "spokeWidth": sw, "spokeAngle": sa}
            t_val = patcher._alloc_ticket()
            patcher._pending_lines.append(patcher._format_record("PAD", pad_id, t_val, new_pad))
            rec.data, rec.ticket = new_pad, t_val
            if pad_id in doc.pads:
                doc.pads[pad_id].raw = new_pad

    rule_id = json.dumps(["RULE", "COPPER", "copperRegion"], separators=(",", ":"))
    existing = doc.compacted_records.get(("RULE", rule_id))
    rule_payload: dict[str, Any] = dict(existing.data) if (existing and isinstance(existing.data, dict)) else {}
    rule_payload.setdefault("ruleType", "COPPER")
    rule_payload.setdefault("ruleName", "copperRegion")
    rule_payload.setdefault("ruleState", True)
    ctx = dict(rule_payload.get("ruleContext") or {}) if isinstance(rule_payload.get("ruleContext"), dict) else {}
    prev_sgl_obj = dict(ctx.get("sglPad")) if isinstance(ctx.get("sglPad"), dict) else {}
    prev_mul_obj = dict(ctx.get("mulPad")) if isinstance(ctx.get("mulPad"), dict) else {}
    prev_sgl = prev_sgl_obj.get("content") if isinstance(prev_sgl_obj.get("content"), list) else []
    prev_mul = prev_mul_obj.get("content") if isinstance(prev_mul_obj.get("content"), list) else []
    outer_ok = all(
        any(isinstance(e, dict) and int(e.get("layerId", -1)) == lid and str(e.get("connType") or "").upper() == "DIVERGENCE" for e in prev_sgl)
        for lid in (1, 2)
    )
    rule_updated = not outer_ok
    sgl_kept = [dict(e) for e in prev_sgl if isinstance(e, dict) and int(e.get("layerId", -1)) not in (1, 2)]
    sgl_new = [{"layerId": 1, "connType": "DIVERGENCE", "spoSpac": ss, "spoWidth": sw, "spoAng": sa}, {"layerId": 2, "connType": "DIVERGENCE", "spoSpac": ss, "spoWidth": sw, "spoAng": sa}, *sgl_kept]
    mul_kept = [dict(e) for e in prev_mul if isinstance(e, dict) and int(e.get("layerId", -1)) != 12]
    mul_new = [{"layerId": 12, "connType": "DIVERGENCE", "spoSpac": ss, "spoWidth": sw, "spoAng": sa}, *mul_kept]
    ctx["sglPad"] = {**prev_sgl_obj, "content": sgl_new}
    ctx["mulPad"] = {**prev_mul_obj, "content": mul_new}
    rule_payload["ruleContext"] = ctx
    if not dry_run and rule_updated:
        t_rule = patcher._alloc_ticket()
        patcher._pending_lines.append(patcher._format_record("RULE", rule_id, t_rule, rule_payload))
        doc.compacted_records[("RULE", rule_id)] = RawRecord("PCB", doc.doc_uuid, doc.client, "RULE", rule_id, t_rule, rule_payload, -1)

    return {
        "applied": (not dry_run) and (bool(patched_pads) or rule_updated), "dry_run": dry_run,
        "standalone_pads_updated": len(patched_pads), "patched_pads": patched_pads,
        "skipped_exposed_thermal_pads": skipped_thermal, "board_copper_rule_id": rule_id,
        "board_copper_rule_updated": rule_updated, "connect_mode": "DIVERGENCE",
        "spoke_width_mil": sw, "spoke_space_mil": ss, "spoke_angle_deg": sa,
    }


def _shorten_rail_tok(raw_net: str) -> str:
    s = (raw_net or "").strip()
    m = re.match(r"^[+\-]?(\d+(?:\.\d+)?\s*V\d*)", s, re.IGNORECASE)
    if m:
        vtok = re.sub(r"\s+", "", m.group(1)).upper()
        return f"-{vtok}" if s.startswith("-") else f"+{vtok}"
    if not s or s.startswith("$1N"):
        return "+"
    if is_positive_power_rail(s):
        return s if s.startswith(("+", "-")) else (f"+{s}" if re.match(r"^\d", s) else s)
    return "+"


def _derive_interface_silk_label(doc: PcbDocument, comp: ComponentPrimitive) -> str | None:
    des_u = (comp.designator or "").strip().upper()
    name_u = f"{comp.attrs.get('DeviceName', '')} {comp.attrs.get('Value', '')} {comp.attrs.get('FootprintName', '')}".upper()
    comp_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.net_name and p.net_name.strip()]
    nets = [p.net_name.strip() for p in comp_pads]
    if not nets:
        return None
    has_gnd = any(is_ground_net_name(n) for n in nets)
    non_gnd = [n for n in nets if not is_ground_net_name(n)]
    non_gnd_u = [n.upper() for n in non_gnd]

    from .power_isolation_audit import is_diode_not_rf_sma
    from .rf_chain import classify_coax_connector_domains
    if (not is_diode_not_rf_sma(comp, pad_count=len(comp_pads), pin_nets=doc.component_pin_nets.get(comp.id))) and (des_u.startswith(("ANT", "SMA")) or any(k in name_u for k in _RF_CONN_KEYWORDS) or any(re.search(r"(?:^|_)(?:RF|ANT|LORA|WIFI|BLE|LO|IF)(?:$|_|\d)", nu) for nu in non_gnd_u)):
        if (coax_lbl := (classify_coax_connector_domains(doc).get(comp.id) or {}).get("silk_label")):
            return str(coax_lbl)
        if any(re.search(r"(?:^|_)LO(?:$|_|\d)", nu) for nu in non_gnd_u):
            return "LO 50R"
        if any(re.search(r"(?:^|_)IF(?:$|_|\d)", nu) for nu in non_gnd_u):
            return "IF 50R"
        if any("TX" in nu or "OUT" in nu for nu in non_gnd_u):
            return "RF OUT"
        if any("RX" in nu or "IN" in nu for nu in non_gnd_u):
            return "RF IN"
        return "ANT" if (des_u.startswith("ANT") or "ANT" in name_u) else "RF 50R"

    if len(comp_pads) == 2 and has_gnd and len(non_gnd) == 1:
        gp = next(p for p in comp_pads if is_ground_net_name(p.net_name))
        pp = next(p for p in comp_pads if not is_ground_net_name(p.net_name))
        ptok = _shorten_rail_tok(pp.net_name)
        return f"GND / {ptok}" if gp.center_x <= pp.center_x else f"{ptok} / GND"

    pos_rails = [n for n in non_gnd if is_positive_power_rail(n)]
    rail_lbl = _shorten_rail_tok(pos_rails[0]) if pos_rails else ""
    if pos_rails and (len(set(non_gnd_u)) == 1 or des_u.startswith(("DC", "PWR", "BAT", "VIN")) or "DC_JACK" in name_u or "POWER" in name_u):
        return f"{rail_lbl} / GND" if has_gnd else rail_lbl

    joined = " ".join(non_gnd_u)
    bus_lbl = None
    for cond, lbl in (
        (("USB_DP" in joined or "D+" in joined or "USB_DM" in joined) and ("USB" in joined or "VBUS" in joined or "USB" in name_u), "USB"),
        ("CAN_H" in joined or "CANH" in joined, "CAN"),
        ("RS485" in joined or "485_A" in joined, "RS485"),
        (("TX" in joined or "TXD" in joined) and ("RX" in joined or "RXD" in joined), "UART"),
        ("SDA" in joined and "SCL" in joined, "I2C"),
        ("MOSI" in joined and ("SCK" in joined or "SCLK" in joined), "SPI"),
        ("SWDIO" in joined and "SWCLK" in joined, "SWD"),
    ):
        if cond:
            bus_lbl = lbl
            break
    if bus_lbl:
        if len(set(nets)) <= 4 and pos_rails and has_gnd:
            return f"{bus_lbl} {rail_lbl}"
        return bus_lbl
    if len(set(nets)) <= 4 and pos_rails and has_gnd:
        return f"{rail_lbl} GND"
    if len(set(nets)) == 2 and has_gnd and len(non_gnd) == 1:
        return f"{rail_lbl} / GND" if rail_lbl else "+ / GND"
    return None


def _derive_interface_pin_labels(doc: PcbDocument, comp: ComponentPrimitive) -> list[tuple[str, PadPrimitive | None]]:
    lbl = _derive_interface_silk_label(doc, comp)
    if lbl in ("ANT", "RF 50R", "RF OUT", "RF IN", "LO 50R", "IF 50R", "SIG IN", "SIG OUT", "SIG I/O", "IF IN", "IF OUT", "IF BB", "VTUNE", "DC CTRL"):
        return [(lbl, None)]
    comp_pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.net_name and p.net_name.strip()]
    if len(comp_pads) == 2:
        g_pads = [p for p in comp_pads if is_ground_net_name(p.net_name)]
        p_pads = [p for p in comp_pads if not is_ground_net_name(p.net_name)]
        if len(g_pads) == 1 and len(p_pads) == 1:
            gp, pp = g_pads[0], p_pads[0]
            if abs(pp.center_y - gp.center_y) > abs(pp.center_x - gp.center_x):
                return [(_shorten_rail_tok(pp.net_name), pp), ("GND", gp)]
    return [(lbl, None)] if lbl else []


def _string_text_polygon(x: float, y: float, text: str, font_size_mil: float, stroke_width_mil: float, angle_deg: float = 0.0) -> Polygon:
    w = max(font_size_mil * 0.80, len(text) * font_size_mil * 0.78) + stroke_width_mil
    h = font_size_mil * 1.05 + stroke_width_mil * 0.5
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    return Polygon([(x + lx * ca - ly * sa, y + lx * sa + ly * ca) for lx, ly in ((0.0, 0.0), (w, 0.0), (w, h), (0.0, h))])


def _is_interface_component(comp: ComponentPrimitive, role: str) -> bool:
    des_u = (comp.designator or "").strip().upper()
    name_u = f"{comp.attrs.get('DeviceName', '')} {comp.attrs.get('Value', '')}".upper()
    return role in ("connector", "antenna") or des_u.startswith(("DC", "J", "P", "CN", "H", "CON", "ANT", "SMA", "USB", "TB", "PWR", "VIN", "BAT")) or any(k in name_u for k in ("JACK", "SMA", "ANTENNA", "USB", "HEADER", "CONN"))


def apply_interface_polarity_silkscreen(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, *,
    target_designators: list[str] | None = None, font_size_mil: float = 42.0,
    stroke_width_mil: float = 6.0, dry_run: bool = False,
) -> dict[str, Any]:
    """Place collision-safe EasyEDA Pro V3 `STRING` polarity/function silkscreen labels near board-edge interfaces."""
    bpoly = build_board_outline_polygon(doc)
    safe_board = safe_inset_board_polygon(bpoly, 10.0) if (bpoly is not None and not bpoly.is_empty) else None
    comp_pins = {cid: dict(doc.component_pin_nets.get(cid, {})) for cid in doc.components}
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    des_filter = {d.strip().upper() for d in (target_designators or []) if d and d.strip()}

    existing_strings: dict[int, list[tuple[str, Polygon]]] = {3: [], 4: []}
    existing_silk: dict[int, list[Polygon]] = {3: [], 4: []}
    for rec in doc.compacted_records.values():
        if not isinstance(rec.data, dict):
            continue
        if rec.rec_type == "STRING":
            lid, txt = int(rec.data.get("layerId", 3) or 3), str(rec.data.get("text") or "").strip()
            if lid in (3, 4) and txt:
                sp = _string_text_polygon(float(rec.data.get("x", 0.0)), float(rec.data.get("y", 0.0)), txt, float(rec.data.get("fontSize", 40.0) or 40.0), float(rec.data.get("strokeWidth", 6.0) or 6.0), float(rec.data.get("angle", 0.0) or 0.0))
                existing_strings[lid].append((txt.upper(), sp))
                existing_silk[lid].append(sp)
        elif rec.rec_type == "ATTR" and str(rec.data.get("key") or "") == "Designator" and rec.data.get("valueVisible") is not False:
            lid = int(rec.data.get("layerId", 3) or 3)
            if lid in (3, 4) and (ap := designator_text_polygon(rec.data)) is not None and not ap.is_empty:
                existing_silk[lid].append(ap)

    pad_obs = {s: unary_union([pad_to_geometry(p).buffer(6.0) for p in doc.pads.values() if p.layer_id in (cu, 12)] or [Polygon()]) for s, cu in ((3, 1), (4, 2))}
    via_obs = unary_union([via_to_geometry(v).buffer(4.0) for v in doc.vias.values()] or [Polygon()])
    comp_bodies = {cid: shapely_box(*component_body_box(doc, c)) for cid, c in doc.components.items()}
    body_obs = {s: unary_union([comp_bodies[cid].buffer(3.0) for cid, c in doc.components.items() if c.layer_id == cu] or [Polygon()]) for s, cu in ((3, 1), (4, 2))}

    added_labels, skipped_labels, warnings_out = [], [], []
    for comp in sorted(doc.components.values(), key=lambda c: (c.designator or c.id)):
        des = (comp.designator or comp.id).strip()
        if (des_filter and des.upper() not in des_filter) or (not des_filter and not _is_interface_component(comp, roles.get(comp.id, "other"))):
            continue
        pin_labels = _derive_interface_pin_labels(doc, comp)
        if not pin_labels:
            continue
        silk_layer, cbody = (4 if comp.layer_id == 2 else 3), comp_bodies[comp.id]
        cb0, cb1, cb2, cb3 = cbody.bounds
        for label_text, anchor_pad in pin_labels:
            anchor_geom = pad_to_geometry(anchor_pad) if anchor_pad is not None else cbody
            cx, cy = (anchor_pad.center_x, anchor_pad.center_y) if anchor_pad is not None else (0.5 * (cb0 + cb2), 0.5 * (cb1 + cb3))
            ab0, ab1, ab2, ab3 = anchor_geom.bounds if anchor_pad is not None else (cb0, cb1, cb2, cb3)
            from .rf_board_polish import has_existing_port_silkscreen_label

            norm_lbl = re.sub(r"\s+", "", label_text.upper())
            if has_existing_port_silkscreen_label(existing_strings[silk_layer], anchor_geom, norm_lbl, anchor_pad is not None):
                skipped_labels.append({"designator": des, "label": label_text, "reason": "already_labeled"})
                continue

            base_fs = min(float(font_size_mil), 32.0) if (anchor_pad is not None or "/" in label_text) else float(font_size_mil)
            silk_u = unary_union([g.buffer(8.0) for g in existing_silk[silk_layer]] or [Polygon()])
            chosen: tuple[float, float, float, float, Polygon] | None = None
            for fs_try, pad_relax, strict_body in ((base_fs, False, True), (base_fs, False, False), (min(base_fs, 26.0), True, False), (min(base_fs, 22.0), True, False)):
                lw = max(fs_try * 0.80, len(label_text) * fs_try * 0.78) + stroke_width_mil
                lh = fs_try * 1.05 + stroke_width_mil * 0.5
                rings = (8.0, 14.0, 22.0, 32.0, 44.0, 62.0, 90.0, 125.0, 155.0) if (anchor_pad is not None or "/" in label_text) else (18.0, 28.0, 42.0, 60.0, 82.0, 110.0, 145.0)
                cands = [
                    pt for ring in rings for pt in (
                        (round(cx - 0.5 * lw, 2), round(ab3 + ring, 2), 0.0), (round(cx - 0.5 * lw, 2), round(ab1 - ring - lh, 2), 0.0),
                        (round(ab2 + ring, 2), round(cy - 0.5 * lh, 2), 0.0), (round(ab0 - ring - lw, 2), round(cy - 0.5 * lh, 2), 0.0),
                        (round(ab0, 2), round(ab3 + ring, 2), 0.0), (round(ab2 - lw, 2), round(ab3 + ring, 2), 0.0),
                        (round(ab0, 2), round(ab1 - ring - lh, 2), 0.0), (round(ab2 - lw, 2), round(ab1 - ring - lh, 2), 0.0),
                    )
                ] + [pt for ring in (12.0, 24.0, 40.0, 65.0) for pt in ((round(ab2 + ring + lh, 2), round(cy - 0.5 * lw, 2), 90.0), (round(ab0 - ring, 2), round(cy - 0.5 * lw, 2), 90.0))]
                pobs = pad_obs[silk_layer] if not pad_relax else unary_union([pad_to_geometry(p).buffer(3.2) for p in doc.pads.values() if p.layer_id in (1 if silk_layer == 3 else 2, 12)] or [Polygon()])
                best_cost: float | None = None
                for px, py, ang in cands:
                    poly = _string_text_polygon(px, py, label_text, fs_try, stroke_width_mil, ang)
                    if (safe_board is not None and not safe_board.contains(poly)) or (not pobs.is_empty and poly.intersects(pobs)):
                        continue
                    if (not via_obs.is_empty and poly.intersects(via_obs)) or (not silk_u.is_empty and poly.intersects(silk_u)) or (strict_body and not body_obs[silk_layer].is_empty and poly.intersects(body_obs[silk_layer])):
                        continue
                    cost = float(poly.distance(anchor_geom)) + (25.0 if ang != 0.0 else 0.0)
                    if best_cost is None or cost < best_cost:
                        best_cost, chosen = cost, (px, py, ang, fs_try, poly)
                if chosen is not None:
                    break

            if chosen is None:
                warnings_out.append(f"No collision-free silkscreen slot for `{des}` label `{label_text}`.")
                skipped_labels.append({"designator": des, "label": label_text, "reason": "no_collision_free_slot"})
                continue

            lx, ly, lang, eff_fs, lpoly = chosen
            rec_id = ""
            payload = {
                "partitionId": "", "groupId": 0, "layerId": silk_layer, "x": round(lx, 4), "y": round(ly, 4),
                "text": label_text, "fontFamily": "黑体" if any(ord(ch) > 127 for ch in label_text) else "default",
                "fontSize": round(eff_fs, 4), "strokeWidth": round(float(stroke_width_mil), 4),
                "bold": 0, "italic": 0, "origin": "LEFT_BOTTOM", "angle": round(lang, 4), "reverse": False,
                "expansion": 0, "mirror": silk_layer == 4, "locked": False, "zIndex": -1, "specialColor": None,
            }
            if not dry_run:
                rec_id, t_val = patcher._new_id(), patcher._alloc_ticket()
                patcher._pending_lines.append(patcher._format_record("STRING", rec_id, t_val, payload))
                doc.compacted_records[("STRING", rec_id)] = RawRecord("PCB", doc.doc_uuid, doc.client, "STRING", rec_id, t_val, payload, -1)

            existing_silk[silk_layer].append(lpoly)
            existing_strings[silk_layer].append((label_text.upper(), lpoly))
            added_labels.append({"record_id": rec_id, "designator": des, "text": label_text, "layer_id": silk_layer, "x_mil": round(lx, 2), "y_mil": round(ly, 2), "angle_deg": round(lang, 1), "font_size_mil": round(eff_fs, 1)})

    return {"applied": (not dry_run) and bool(added_labels), "dry_run": dry_run, "labels_added": len(added_labels), "labels": added_labels, "skipped": skipped_labels, "warnings": warnings_out}


# === Dual-Column Before-vs-After SVG HTML Visual Report ===

def _geom_to_svg_d(geom: Any, tx_fn: Any) -> list[str]:
    out: list[str] = []
    if geom is None or getattr(geom, "is_empty", True):
        return out
    for p in ([geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", ()) if isinstance(g, Polygon)]):
        pts = [tx_fn(float(x), float(y)) for x, y in p.exterior.coords]
        if len(pts) < 3:
            continue
        d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts) + " Z"
        for hole in p.interiors:
            if len(hpts := [tx_fn(float(x), float(y)) for x, y in hole.coords]) >= 3:
                d += " M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in hpts) + " Z"
        out.append(d)
    return out


def _render_board_svg_panel(
    doc: PcbDocument, thermal_report: Any, *,
    added_vias: set[tuple[float, float]] | None = None,
    antipad_cutouts: list[dict[str, Any]] | None = None,
    added_labels: list[dict[str, Any]] | None = None,
) -> str:
    added_vias, antipad_cutouts, added_labels = added_vias or set(), antipad_cutouts or [], added_labels or []
    bpoly = build_board_outline_polygon(doc)
    if bpoly is not None and not bpoly.is_empty:
        bx0, by0, bx1, by1 = bpoly.bounds
    else:
        xs, ys = [c.x for c in doc.components.values()] or [0.0, 1000.0], [c.y for c in doc.components.values()] or [0.0, 800.0]
        bx0, by0, bx1, by1 = min(xs) - 100.0, min(ys) - 100.0, max(xs) + 100.0, max(ys) + 100.0
    min_x, max_x, min_y, max_y = bx0 - 50.0, bx1 + 50.0, by0 - 50.0, by1 + 50.0
    w_mil, h_mil, svg_w, svg_h = max(max_x - min_x, 100.0), max(max_y - min_y, 100.0), 560.0, 380.0
    scale = min((svg_w - 32.0) / w_mil, (svg_h - 32.0) / h_mil)
    pad_x, pad_y = (svg_w - w_mil * scale) / 2.0, (svg_h - h_mil * scale) / 2.0

    def tx(x: float, y: float) -> tuple[float, float]:
        return pad_x + (x - min_x) * scale, svg_h - (pad_y + (y - min_y) * scale)

    els: list[str] = []
    gnd_lid = next((l for l in (doc.copper_layer_ids() or [1, 2]) if l not in (1, 2)), 2)
    els.extend(f'<path d="{d}" fill="#0f3d2e" fill-opacity="0.50" fill-rule="evenodd" stroke="#1f6f54" stroke-width="0.9"/>' for d in _geom_to_svg_d(build_layer_any_ground_geometry(doc, gnd_lid), tx))
    if bpoly is not None and not bpoly.is_empty:
        els.extend(f'<path d="{d}" fill="none" stroke="#d946ef" stroke-width="1.8"/>' for d in _geom_to_svg_d(bpoly, tx))
    for ln in doc.lines.values():
        x1, y1, x2, y2 = *tx(ln.start_x, ln.start_y), *tx(ln.end_x, ln.end_y)
        els.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{"#ef4444" if ln.layer_id==1 else "#3b82f6"}" stroke-width="{max(ln.width*scale,1.2):.1f}" stroke-linecap="round" opacity="0.72"/>')
    for comp in doc.components.values():
        bb = component_body_box(doc, comp)
        x0, y0, x1, y1 = *tx(bb[0], bb[3]), *tx(bb[2], bb[1])
        els.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{max(x1-x0,3):.1f}" height="{max(y1-y0,3):.1f}" fill="#1e293b" fill-opacity="0.55" stroke="#94a3b8" stroke-width="0.9"/>')
    for pad in doc.pads.values():
        px, py = tx(pad.center_x, pad.center_y)
        pw, ph = _pad_dimensions_mil(pad)
        rw, rh = max(pw * scale, 3.0), max(ph * scale, 3.0)
        els.append(f'<rect x="{px-rw/2:.1f}" y="{py-rh/2:.1f}" width="{rw:.1f}" height="{rh:.1f}" rx="1" fill="#eab308" opacity="0.88"/>')
    for cut in antipad_cutouts:
        if len(verts := cut.get("cutout_vertices_mil") or []) >= 3:
            d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in (tx(float(v[0]), float(v[1])) for v in verts)) + " Z"
            els.append(f'<path d="{d}" fill="#f59e0b" fill-opacity="0.28" stroke="#fbbf24" stroke-width="1.6" stroke-dasharray="4 2"/>')
    for v in doc.vias.values():
        vx, vy = tx(v.center_x, v.center_y)
        if any(math.hypot(v.center_x - ax, v.center_y - ay) < 1.5 for ax, ay in added_vias):
            els.append(f'<circle cx="{vx:.1f}" cy="{vy:.1f}" r="4.5" fill="#22d3ee" stroke="#fef08a" stroke-width="1.3"/>')
        else:
            els.append(f'<circle cx="{vx:.1f}" cy="{vy:.1f}" r="2.8" fill="#cbd5e1" stroke="#334155" stroke-width="0.8"/>')
    for lbl in added_labels:
        lx, ly = tx(float(lbl["x_mil"]), float(lbl["y_mil"]))
        els.append(f'<text x="{lx:.1f}" y="{ly:.1f}" fill="#4ade80" font-size="10" font-family="monospace" font-weight="700">{html.escape(str(lbl["text"]))}</text>')
    for prof in getattr(thermal_report, "profiles", ()):
        hx, hy = tx(float(prof.center_xy[0]), float(prof.center_xy[1]))
        bcol = "#ef4444" if prof.tj_c >= 125.0 else ("#f59e0b" if prof.tj_c >= 100.0 else "#22c55e")
        els.append(f'<circle cx="{hx:.1f}" cy="{hy:.1f}" r="14" fill="{bcol}" fill-opacity="0.22" stroke="{bcol}" stroke-width="1.5"/>')
        els.append(f'<text x="{hx:.1f}" y="{hy-16:.1f}" text-anchor="middle" fill="{bcol}" font-size="10.5" font-weight="700" font-family="sans-serif">{html.escape(prof.designator)}: {prof.tj_c:.1f}°C ({prof.theta_ja_eff_c_per_w:.1f}°C/W)</text>')
    return f'<svg viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" width="100%" style="background:#0b1220;border-radius:10px;border:1px solid #1e293b">{"".join(els)}</svg>'


def render_dfm_thermal_fix_html(
    before_doc: PcbDocument, after_doc: PcbDocument, before_thermal: Any, after_thermal: Any,
    summary: dict[str, Any], output_html_path: str | Path,
) -> Path:
    """Write a zero-dependency dual-column Before-vs-After SVG HTML report for DFM & Thermal fixes."""
    res = summary.get("results") or {}
    tv_res, ap_res, tr_res, sk_res = res.get("thermal_vias") or {}, res.get("antipad") or {}, res.get("thermal_relief") or {}, res.get("polarity_silkscreen") or {}
    outline = summary.get("outline_geometry") or {}
    added_vias = {(float(p[0]), float(p[1])) for p in (tv_res.get("added_via_coords") or [])}
    svg_b = _render_board_svg_panel(before_doc, before_thermal)
    svg_a = _render_board_svg_panel(after_doc, after_thermal, added_vias=added_vias, antipad_cutouts=ap_res.get("cutouts") or [], added_labels=sk_res.get("labels") or [])
    tj_b, tj_a = getattr(before_thermal, "peak_tj_c", 0.0), getattr(after_thermal, "peak_tj_c", 0.0)
    rows = [
        f"<tr><td>Thermal Via Array ({html.escape(str(t.get('designator')))})</td><td>+{t.get('vias_added',0)} GND vias @ {t.get('via_pitch_mil')} mil</td><td>T_J: {t.get('before_tj_c','-')}°C → <b>{t.get('after_tj_c','-')}°C</b> (Θ_JA: {t.get('before_theta_ja','-')} → {t.get('after_theta_ja','-')} °C/W)</td></tr>"
        for t in (tv_res.get("targets") or [])
    ] + [
        f"<tr><td>Antipad Cutout ({html.escape(str(c.get('designator')))}/{html.escape(str(c.get('net_name')))})</td><td>L{c.get('ref_layer')} PROHIBIT COPPER/PLANE</td><td>C_pad: {c.get('c_before_pf')} → <b>{c.get('c_after_pf')} pF</b> (ΔC=-{c.get('delta_c_pf')} pF, RL {c.get('return_loss_before_db')}→{c.get('return_loss_after_db')} dB)</td></tr>"
        for c in (ap_res.get("cutouts") or [])
    ] + (
        [f"<tr><td>SMD Thermal Relief (DIVERGENCE)</td><td>Rule={tr_res.get('board_copper_rule_updated')}, Pads={tr_res.get('standalone_pads_updated',0)}</td><td>spokeWidth={tr_res.get('spoke_width_mil')} mil, spokeSpace={tr_res.get('spoke_space_mil')} mil, 90°</td></tr>"]
        if tr_res else []
    ) + [
        f"<tr><td>Silkscreen Label ({html.escape(str(lb.get('designator')))})</td><td>L{lb.get('layer_id')} STRING `{html.escape(str(lb.get('text')))}`</td><td>@ ({lb.get('x_mil')}, {lb.get('y_mil')}) mil, {lb.get('angle_deg')}°</td></tr>"
        for lb in (sk_res.get("labels") or [])
    ] or ["<tr><td colspan='3'>No mutations were required.</td></tr>"]

    doc_html = f"""<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"/><title>RF-Pilot DFM &amp; Thermal Fix Report</title>
<style>body{{margin:0;padding:24px;background:#020617;color:#e2e8f0;font-family:system-ui,-apple-system,sans-serif}}h1{{margin:0 0 6px;font-size:22px;color:#f8fafc}}.sub{{color:#94a3b8;font-size:13px;margin-bottom:18px}}.kpis{{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:12px;margin-bottom:20px}}.kpi{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:12px 14px}}.kpi .lbl{{font-size:11px;color:#94a3b8;text-transform:uppercase}}.kpi .val{{font-size:20px;font-weight:700;margin-top:4px;color:#38bdf8}}.grid{{display:grid;grid-template-columns:1fr 1fr;gap:16px;margin-bottom:20px}}.panel{{background:#0f172a;border:1px solid #1e293b;border-radius:12px;padding:14px}}.panel h2{{margin:0 0 10px;font-size:15px}}table{{width:100%;border-collapse:collapse;background:#0f172a;border:1px solid #1e293b;font-size:13px}}th,td{{text-align:left;padding:10px 12px;border-bottom:1px solid #1e293b}}th{{background:#1e293b;color:#cbd5e1}}</style></head>
<body><h1>EasyEDA DFM, Antipad &amp; Thermal Fix Report</h1>
<div class="sub">Project: {html.escape(str(summary.get('project_name','')))} | Outline: {html.escape(str(outline.get('shape_class','unknown')))} ({outline.get('area_mm2',0)} mm²)</div>
<div class="kpis">
  <div class="kpi"><div class="lbl">Peak IC T_J</div><div class="val">{tj_b:.1f}°C → {tj_a:.1f}°C ({round(tj_a-tj_b,1):+.1f}°C)</div></div>
  <div class="kpi"><div class="lbl">Thermal Vias Added</div><div class="val">+{tv_res.get('total_vias_added',0)}</div></div>
  <div class="kpi"><div class="lbl">Antipad Cutouts</div><div class="val">{ap_res.get('cutout_count',0)} (ΔC -{ap_res.get('total_delta_c_pf',0)} pF)</div></div>
  <div class="kpi"><div class="lbl">Silkscreen Labels</div><div class="val">+{sk_res.get('labels_added',0)}</div></div>
</div>
<div class="grid"><div class="panel"><h2>Before</h2>{svg_b}</div><div class="panel"><h2>After (Cyan=Thermal Vias, Amber=Antipads, Green=Silkscreen)</h2>{svg_a}</div></div>
<table><thead><tr><th>Operation</th><th>Target / Geometry</th><th>Measured Physics &amp; DFM Delta</th></tr></thead><tbody>{"".join(rows)}</tbody></table></body></html>"""
    out_p = Path(output_html_path)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(doc_html, encoding="utf-8")
    return out_p


# === Unified HITL Entrypoint (#42 apply_dfm_and_thermal_fix) ===

def _resolve_epcb2_input(project_path: str | Path) -> Path:
    p = Path(project_path)
    return find_epcb2_files(p.parent if p.is_file() and p.suffix.lower() == ".eprj3" else p)[0]


def _run_dfm_actions(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, eff_actions: list[str], *,
    target_designators: list[str] | None, via_pitch_mil: float, via_drill_mil: float,
    via_dia_mil: float, antipad_clearance_mil: float, opamp_follower_spec: dict[str, Any] | None,
    dry_run: bool,
) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    results: dict[str, Any] = {}
    specs: list[dict[str, Any]] = []
    if "antipad" in eff_actions:
        results["antipad"] = apply_antipad_cutouts(doc, patcher, target_designators=target_designators, antipad_clearance_mil=antipad_clearance_mil, dry_run=dry_run)
    if "thermal_vias" in eff_actions:
        results["thermal_vias"] = apply_thermal_via_arrays(doc, patcher, target_designators=target_designators, via_pitch_mil=via_pitch_mil, via_drill_mil=via_drill_mil, via_dia_mil=via_dia_mil, dry_run=dry_run)
    if "thermal_relief" in eff_actions:
        results["thermal_relief"] = apply_smd_thermal_relief(doc, patcher, dry_run=dry_run)
    if "polarity_silkscreen" in eff_actions:
        silk_targets = target_designators
        if target_designators:
            comp_pins = {cid: dict(doc.component_pin_nets.get(cid, {})) for cid in doc.components}
            if not any((c := _find_component_by_designator(doc, d)) is not None and _is_interface_component(c, classify_component_role(doc, c.id, comp_pins)) for d in target_designators):
                silk_targets = None
        results["polarity_silkscreen"] = apply_interface_polarity_silkscreen(doc, patcher, target_designators=silk_targets, dry_run=dry_run)
    if "relocate_via_in_pad" in eff_actions:
        from .pour_cleanup import relocate_unplugged_vias_in_smd_pads
        results["relocate_via_in_pad"] = relocate_unplugged_vias_in_smd_pads(doc, patcher, target_designators=target_designators, dry_run=dry_run)
    if "gnd_stitching" in eff_actions and not dry_run:
        from .bom_reconcile import add_collision_free_gnd_stitching_vias
        results["gnd_stitching"] = add_collision_free_gnd_stitching_vias(doc, patcher)
    if "fix_broken_mounting_holes" in eff_actions:
        from .mounting_hole_fixer import repair_broken_mounting_holes_in_doc
        results["fix_broken_mounting_holes"] = repair_broken_mounting_holes_in_doc(doc, patcher, dry_run=dry_run)
    if any(k in eff_actions for k in ("solder_mask_bridge", "floating_via", "custom_rule_binding", "port_silkscreen")):
        from . import rf_board_polish as _rbp
        for ak, fn in (("solder_mask_bridge", _rbp.clean_bridging_solder_mask_openings), ("floating_via", _rbp.clean_or_assign_floating_vias), ("custom_rule_binding", _rbp.reconcile_asymmetric_custom_rules), ("port_silkscreen", _rbp.relocate_misplaced_port_strings)):
            if ak in eff_actions:
                results[ak] = fn(doc, patcher, dry_run=dry_run)
    if "unused_opamp_follower" in eff_actions:
        if opamp_follower_spec:
            results["unused_opamp_follower"] = apply_unused_opamp_voltage_follower(
                doc, patcher,
                designator=str(opamp_follower_spec.get("designator") or ""), out_pin=str(opamp_follower_spec.get("out_pin") or ""),
                neg_in_pin=str(opamp_follower_spec.get("neg_in_pin") or ""), pos_in_pin=str(opamp_follower_spec.get("pos_in_pin") or ""),
                bias_net=str(opamp_follower_spec.get("bias_net") or "GND"), dry_run=dry_run,
            )
        else:
            results["unused_opamp_follower"] = {"applied": False, "warnings": ["opamp_follower_spec not provided"]}
    for kind in ("virtual_gnd_dummy_load", "power_input_protection"):
        if kind in eff_actions:
            spec = build_analog_quick_patch_subcircuit(kind)
            results[kind] = spec if dry_run else {"applied": True, "mode": "declarative_subcircuit_spec", "spec": spec}
            specs.append(spec)
    return results, specs


def apply_dfm_and_thermal_fix(
    project_path: str | Path, *, actions: list[str] | None = None, target_designators: list[str] | None = None,
    via_pitch_mil: float = 45.0, via_drill_mil: float = 11.811, via_dia_mil: float = 20.0,
    antipad_clearance_mil: float = 12.0, opamp_follower_spec: dict[str, Any] | None = None,
    out_dir: str | Path | None = None, confirmed: bool = False, run_self_heal: bool = True,
    run_lceda_validation: bool = False, apply_to_live_easyeda: bool = False, live_session_id: str | None = None,
) -> dict[str, Any]:
    """Unified HITL-gated DFM, Antipad, Thermal Via Array, Mounting-Hole & Analog Quick-Patch fixer."""
    epcb2_path = _resolve_epcb2_input(project_path)
    proj_name = epcb2_path.parent.parent.name if epcb2_path.parent.name.lower() == "pcb" else epcb2_path.stem
    eff_actions = (
        list(DEFAULT_DFM_THERMAL_ACTIONS) + (["unused_opamp_follower"] if opamp_follower_spec else [])
        if actions is None else [str(a).strip().lower() for a in actions if str(a).strip()]
    )
    if unknown := [a for a in eff_actions if a not in VALID_DFM_THERMAL_ACTIONS]:
        raise ValueError(f"Unsupported action(s) {unknown}. Allowed: {list(VALID_DFM_THERMAL_ACTIONS)}")

    before_doc = parse_epcb2(epcb2_path)
    bpoly = build_board_outline_polygon(before_doc)
    outline_info = describe_outline_geometry(bpoly) if bpoly is not None else {"shape_class": "unknown"}

    if confirmed is not True:
        plan, specs = _run_dfm_actions(
            before_doc, SafeEpcb2Patcher(before_doc), eff_actions,
            target_designators=target_designators, via_pitch_mil=via_pitch_mil, via_drill_mil=via_drill_mil,
            via_dia_mil=via_dia_mil, antipad_clearance_mil=antipad_clearance_mil,
            opamp_follower_spec=opamp_follower_spec, dry_run=True,
        )
        tv_p, ap_p = plan.get("thermal_vias") or {}, plan.get("antipad") or {}
        return {
            "ok": True, "status": "CONFIRMATION_REQUIRED", "confirmed": False, "project_name": proj_name,
            "project_path": str(epcb2_path), "requested_actions": eff_actions, "outline_geometry": outline_info,
            "proposed_plan": plan, "subcircuit_specs": specs,
            "estimated_deltas": {
                "antipad_cutouts": ap_p.get("cutout_count", 0), "antipad_total_delta_c_pf": ap_p.get("total_delta_c_pf", 0.0),
                "thermal_vias_to_add": tv_p.get("total_vias_added", 0), "before_peak_tj_c": tv_p.get("before_peak_tj_c"),
                "projected_after_peak_tj_c": tv_p.get("after_peak_tj_c"),
                "thermal_relief_rule_update": bool((plan.get("thermal_relief") or {}).get("board_copper_rule_updated")),
                "silkscreen_labels_to_add": (plan.get("polarity_silkscreen") or {}).get("labels_added", 0),
            },
            "writes_performed": 0, "hint": "Set confirmed=True after engineer approval to write changes.",
        }

    from .mutation_guard import rollback_project_dir_from_backup, snapshot_pad_nets, verify_pad_net_blast_radius

    src_proj_dir = epcb2_path.parent.parent if epcb2_path.parent.name.lower() == "pcb" else epcb2_path.parent
    target_out_dir = Path(out_dir) if out_dir is not None else (src_proj_dir.parent / f"{src_proj_dir.name}_dfm_thermal_fixed")
    before_pad_snap = snapshot_pad_nets(before_doc)
    work_doc = parse_epcb2(epcb2_path)
    before_thermal = audit_board_thermals(before_doc)
    patcher = SafeEpcb2Patcher(work_doc)
    results, specs_out = _run_dfm_actions(
        work_doc, patcher, eff_actions,
        target_designators=target_designators, via_pitch_mil=via_pitch_mil, via_drill_mil=via_drill_mil,
        via_dia_mil=via_dia_mil, antipad_clearance_mil=antipad_clearance_mil,
        opamp_follower_spec=opamp_follower_spec, dry_run=False,
    )
    out_epcb2 = patcher.write_to_project(target_out_dir)
    self_heal_res = (
        verify_and_self_heal_pcb(target_out_dir, validate_erc_drc=run_lceda_validation, max_rounds=1, auto_heal_drc_clearance=False)
        if run_self_heal else None
    )
    after_doc = parse_epcb2(out_epcb2)
    auth_des = (
        {str(opamp_follower_spec.get("designator") or "").strip().upper()}
        if ("unused_opamp_follower" in eff_actions and opamp_follower_spec) else set()
    )
    mh_auth_pins = [tuple(p) for p in ((results.get("fix_broken_mounting_holes") or {}).get("authorized_pin_nets") or [])]
    blast_res = verify_pad_net_blast_radius(
        before_pad_snap, snapshot_pad_nets(after_doc),
        authorized_designators=auth_des, authorized_pin_nets=mh_auth_pins, allow_new_designators=False,
    )
    rolled_back = rollback_project_dir_from_backup(target_out_dir, src_proj_dir) if not blast_res["passed"] else False
    live_push_res: dict[str, Any] | None = None
    if apply_to_live_easyeda and blast_res["passed"]:
        from ..eda.lceda_cli import LcedaCli
        from ..eda.lceda_live_helpers import collect_dfm_results_live_ops, execute_unified_live_push
        dfm_live_ops = collect_dfm_results_live_ops(results)
        if dfm_live_ops:
            live_push_res = execute_unified_live_push(
                LcedaCli(), session_id=live_session_id, backup_dir=target_out_dir / "live_backup",
                live_pcb_ops=dfm_live_ops, rebuild_copper=True, run_drc=True, save_after=True,
            )
    after_thermal = audit_board_thermals(after_doc)

    summary: dict[str, Any] = {
        "ok": bool(blast_res["passed"]) and (live_push_res is None or bool(live_push_res.get("ok"))),
        "status": "APPLIED" if blast_res["passed"] else "ROLLED_BACK_BLAST_RADIUS",
        "confirmed": True, "project_name": proj_name,
        "source_epcb2": str(epcb2_path), "output_dir": str(target_out_dir), "output_epcb2": str(out_epcb2),
        "requested_actions": eff_actions, "outline_geometry": outline_info, "pending_records_written": patcher.pending_count,
        "before_thermal_peak_tj_c": before_thermal.peak_tj_c, "after_thermal_peak_tj_c": after_thermal.peak_tj_c,
        "delta_peak_tj_c": round(after_thermal.peak_tj_c - before_thermal.peak_tj_c, 1),
        "results": results, "subcircuit_specs": specs_out, "self_heal": self_heal_res,
        "live_easyeda": live_push_res,
        "mutation_guard": {"passed": bool(blast_res["passed"]), "rolled_back": rolled_back, "blast_radius": blast_res},
    }
    summary["report_html"] = str(render_dfm_thermal_fix_html(before_doc, after_doc, before_thermal, after_thermal, summary, target_out_dir / "report_dfm_thermal_fix.html"))
    return summary
