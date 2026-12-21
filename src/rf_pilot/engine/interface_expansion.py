"""Universal Declarative Sub-Circuit Expansion, Inline ESD/TVS & Approved Surgery Engine.

Zero-hardcoding architecture separating the AI Agent's circuit knowledge from deterministic EDA execution:
1. `add_subcircuit`: UNIVERSAL declarative sub-circuit synthesizer — accepts ANY netlist JSON
   (`components` + `mcu_pin_requests` + `placement_hint`: OLED display, LED + resistor, tactile button,
   buzzer + NPN driver, sensor, SD card, CAN, RS485, motor driver, etc.). Automatically:
   - Resolves `{PWR}`/`{3V3}`/`{5V}`/`{GND}` to actual board rails;
   - Allocates safe MCU pins (Tier 1: unoccupied safe idle GPIOs via `find_safe_idle_gpios`;
     Tier 2: safe breakout-header-only GPIO net tap for dev boards, NEVER stealing Flash/PSRAM/Strapping/SWD/USB!);
   - Computes collision-free cluster layout (auto-trying 0°/90° orientations, honoring `PROHIBIT` keepouts & board outline);
   - Inserts ALL components/pins/wires into SCH (`.esch2`) + PCB (`.epcb2`) + `bom_jlcpcb_smt.csv` + `board_pins.h`;
   - Connects GND pads to inner plane, auto-discovers any differential pairs via shared `BoardConstraintSet`,
     and routes all nets via custom 45° multi-layer A* router!
2. `expand_bus_interface`: Thin convenience wrapper lowering standard `CAN` / `RS485` specs into `add_subcircuit`;
3. `insert_esd_tvs`: Strict inline ESD array insertion (`Connector -> TVS -> IC`, zero T-stub);
4. Approved surgeries: `swap_net_pair` (`UART TX-TX` / `USB D+/D-`) and `ferrite_bead_to_0ohm`;
5. Global Delivery Gate: Every execution passes through unified `verify_and_self_heal_pcb` (79 rules + native DRC + auto self-healing)!
"""

from __future__ import annotations

import csv
import hashlib
import html
import json
import math
import re
import shutil
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import PcbDocument, SafeEpcb2Patcher, parse_epcb2
from ..eprj3.sch_parser import SafeEschPatcher, parse_esch2
from .constraints import extract_board_constraints
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .gpio_remap import (
    _classify_pin_safety,
    _comp_full_upper,
    _detect_mcu_family,
    _is_stm32f1_osc_pd01_device,
    _is_usb_used_on_board,
    _resolve_mcu_component,
    extract_gpio_number,
    find_safe_idle_gpios,
)
from .layout_router import (
    PhysicsAwareAStarRouter,
    auto_place_clean_silkscreen,
    commit_route_to_doc_and_patcher,
)
from .pi_emc import check_esd_tvs_routing_order
from .preflight import _match_pad_to_comp, run_preflight_audit
from .rf_chain import _build_comp_net_maps
from .rlc_audit import classify_component_role
from .self_heal import verify_and_self_heal_pcb


_ESD_CATALOG: dict[str, dict[str, Any]] = {
    "USBLC6-2SC6": {
        "mpn": "USBLC6-2SC6", "lcsc_id": "C7519", "package": "SOT-23-6",
        "part_class": "Basic Part", "io_pairs": [("1", "6"), ("3", "4")], "gnd_pin": "2", "vbus_pin": "5",
    },
    "SRV05-4": {
        "mpn": "SRV05-4", "lcsc_id": "C85364", "package": "SOT-23-6",
        "part_class": "Basic Part", "io_pairs": [("1", "1"), ("3", "3")], "gnd_pin": "2", "vbus_pin": "5",
    },
    "SM712": {
        "mpn": "SM712-02HTG", "lcsc_id": "C129269", "package": "SOT-23-3",
        "part_class": "Basic Part", "io_pairs": [("1", "1"), ("2", "2")], "gnd_pin": "3", "vbus_pin": "",
    },
}

_ZERO_OHM_BASIC: dict[str, tuple[str, str]] = {
    "0402": ("C17168", "0402WGF0000TCE"),
    "0603": ("C21189", "0603WAF0000T5E"),
    "0805": ("C17477", "0805W8F0000T5E"),
}


def _resolve_input_epcb2(project_path: str | Path) -> Path:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return p
    if p.is_file() and p.suffix.lower() == ".eprj3":
        p = p.parent
    if p.is_dir():
        cands = sorted(p.rglob("*.epcb2"))
        if cands:
            return cands[0]
    raise FileNotFoundError(f"未找到可用 PCB 文件: {project_path}")


def _next_des(doc: PcbDocument, prefix: str, alloc: set[str]) -> str:
    used = {(c.designator or "").strip().upper() for c in doc.components.values()} | alloc
    n = 1
    while f"{prefix}{n}".upper() in used:
        n += 1
    d = f"{prefix}{n}"
    alloc.add(d.upper())
    return d


def _resolve_board_rails(doc: PcbDocument) -> dict[str, str]:
    """Detect actual board logic power & ground net names for `{PWR}`, `{3V3}`, `{5V}`, `{GND}` substitution."""
    nets = {p.net_name.strip() for p in doc.pads.values() if p.net_name and p.net_name.strip()}
    u_map = {n.upper(): n for n in nets}
    v33 = next((u_map[k] for k in ("3V3", "+3V3", "3.3V", "+3.3V", "VCC_3V3", "VDD_3V3", "VCC3V3") if k in u_map), "")
    v5 = next((u_map[k] for k in ("5V", "+5V", "VBUS", "VCC_5V", "VCC5V", "+5.0V") if k in u_map), "")
    gnd = next((u_map[k] for k in ("GND", "DGND", "VSS") if k in u_map), "GND")
    if not v33:
        v33 = next((n for n in sorted(nets) if "3V3" in n.upper() or "3.3V" in n.upper()), "")
    if not v5:
        v5 = next((n for n in sorted(nets) if "5V" in n.upper() or "VBUS" in n.upper()), "")
    pwr = v33 or v5 or next((n for n in sorted(nets) if n.upper().startswith(("VCC", "VDD"))), "3V3")
    return {"PWR": pwr, "3V3": v33 or pwr, "5V": v5 or pwr, "GND": gnd}


def _subst_net_token(net_raw: str, rails: dict[str, str], net_alias_map: dict[str, str]) -> str:
    s = str(net_raw or "").strip()
    if not s:
        return ""
    u = s.upper()
    if u in ("{PWR}", "{VCC}", "{VDD}"):
        return rails["PWR"]
    if u in ("{3V3}", "{3.3V}"):
        return rails["3V3"]
    if u in ("{5V}", "{VBUS}"):
        return rails["5V"]
    if u == "{GND}":
        return rails["GND"]
    return net_alias_map.get(s, s)


def _find_breakout_header_tap_gpios(
    doc: PcbDocument,
    mcu_cid: str,
    *,
    excluded_pins: set[str],
    allow_uart0_pins: bool = False,
) -> list[dict[str, Any]]:
    """Tier 2 safe GPIO candidates for dev boards: safe MCU GPIOs connected ONLY to a passive breakout pin header."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    family = _detect_mcu_family(doc, mcu_cid)
    is_f1_pd01 = _is_stm32f1_osc_pd01_device(doc, mcu_cid) if family == "stm32" else False
    usb_used = _is_usb_used_on_board(doc, mcu_cid)
    pmeta = doc.component_pin_meta.get(mcu_cid, {})

    cands: list[dict[str, Any]] = []
    for pnum, info in sorted(pmeta.items(), key=lambda kv: (len(kv[0]), kv[0])):
        if pnum in excluded_pins:
            continue
        pname = str(info.get("name") or "").strip()
        net = (comp_pins.get(mcu_cid, {}).get(pnum) or str(info.get("net") or "")).strip()
        if not pname or not net:
            continue
        safe, _ = _classify_pin_safety(
            family, pname, usb_used=usb_used, allow_uart0_pins=allow_uart0_pins, is_stm32f1_osc_pd01=is_f1_pd01
        )
        if not safe:
            continue
        # Only tap if this net connects EXCLUSIVELY to MCU + breakout pin header(s) (no active IC/LED/button/R/C!)
        other_cids = [c for c in net_to_comps.get(net, set()) if c != mcu_cid]
        if not other_cids:
            continue
        if all(
            roles.get(oc) == "connector"
            or (doc.components.get(oc) and (doc.components[oc].designator or "").upper().startswith(("H", "J", "P", "HDR", "CN")))
            for oc in other_cids
        ):
            # Exclude dedicated USB/UART/SWD/EN/LED/SW named nets even if routed to a header
            nu = net.upper()
            if any(k in nu for k in ("USB", "UART", "TXD", "RXD", "SWD", "RST", "RESET", "BOOT", "LED", "SW", "BTN", "RF", "ANT")):
                continue
            pad = next((p for p in doc.pads.values() if p.id.startswith(mcu_cid) and str(p.num).strip() == pnum), None)
            cands.append(
                {
                    "pin_number": pnum,
                    "pin_name": pname,
                    "gpio_number": extract_gpio_number(pname),
                    "existing_net": net,
                    "pcb_pad_xy": (round(pad.center_x, 2), round(pad.center_y, 2)) if pad else None,
                }
            )
    cands.sort(key=lambda c: (c["gpio_number"] if c["gpio_number"] is not None else 9999, len(c["pin_number"]), c["pin_number"]))
    return cands


def _build_bus_subcircuit_spec(bus: str, tx_net: str, rx_net: str) -> dict[str, Any]:
    """Thin data-driven builder lowering standard `CAN` / `RS485` specs directly into the universal `add_subcircuit` engine."""
    b = bus.strip().upper()
    if b == "RS485":
        return {
            "type": "add_subcircuit",
            "name": "RS485_BUS",
            "placement_hint": "board_edge",
            "mcu_pin_requests": [],
            "components": [
                {
                    "role": "ic", "prefix": "U", "value": "SIT3088E", "package": "SOIC-8",
                    "lcsc_id": "C131144", "mpn": "SIT3088E", "part_class": "Basic Part",
                    "pins": {"1": rx_net, "2": "{GND}", "3": "{GND}", "4": tx_net, "5": "{GND}", "6": "RS485_A", "7": "RS485_B", "8": "{PWR}"},
                    "pin_names": {"1": "RO", "2": "RE", "3": "DE", "4": "DI", "5": "GND", "6": "A", "7": "B", "8": "VCC"},
                },
                {
                    "role": "connector", "prefix": "J", "value": "RS485_BUS", "package": "HDR_3P",
                    "lcsc_id": "C124376", "mpn": "RS485_3P", "part_class": "Extended Part",
                    "pins": {"1": "RS485_A", "2": "RS485_B", "3": "{GND}"},
                    "pin_names": {"1": "RS485_A", "2": "RS485_B", "3": "GND"},
                },
                {
                    "role": "capacitor", "prefix": "C", "value": "100nF 50V", "package": "0603",
                    "lcsc_id": "C14663", "mpn": "CL10B104KB8NNNC", "part_class": "Basic Part", "voltage_rating": "50V",
                    "pins": {"1": "{PWR}", "2": "{GND}"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "120R", "package": "0603",
                    "lcsc_id": "C22787", "mpn": "0603WAF1200T5E", "part_class": "Basic Part",
                    "pins": {"1": "RS485_A", "2": "RS485_B"},
                },
            ],
        }
    return {
        "type": "add_subcircuit",
        "name": "CAN_BUS",
        "placement_hint": "board_edge",
        "mcu_pin_requests": [],
        "components": [
            {
                "role": "ic", "prefix": "U", "value": "TJA1050T", "package": "SOIC-8",
                "lcsc_id": "C36654", "mpn": "TJA1050T", "part_class": "Basic Part",
                "pins": {"1": tx_net, "2": "{GND}", "3": "{PWR}", "4": rx_net, "5": "", "6": "CAN_L", "7": "CAN_H", "8": "{GND}"},
                "pin_names": {"1": "TXD", "2": "GND", "3": "VCC", "4": "RXD", "5": "VREF", "6": "CANL", "7": "CANH", "8": "S"},
            },
            {
                "role": "connector", "prefix": "J", "value": "CAN_BUS", "package": "HDR_3P",
                "lcsc_id": "C124376", "mpn": "CAN_3P", "part_class": "Extended Part",
                "pins": {"1": "CAN_H", "2": "CAN_L", "3": "{GND}"},
                "pin_names": {"1": "CAN_H", "2": "CAN_L", "3": "GND"},
            },
            {
                "role": "capacitor", "prefix": "C", "value": "100nF 50V", "package": "0603",
                "lcsc_id": "C14663", "mpn": "CL10B104KB8NNNC", "part_class": "Basic Part", "voltage_rating": "50V",
                "pins": {"1": "{PWR}", "2": "{GND}"},
            },
            {
                "role": "resistor", "prefix": "R", "value": "120R", "package": "0603",
                "lcsc_id": "C22787", "mpn": "0603WAF1200T5E", "part_class": "Basic Part",
                "pins": {"1": "CAN_H", "2": "CAN_L"},
            },
        ],
    }


def _normalize_comp_spec(cs: dict[str, Any]) -> dict[str, Any]:
    """Normalize LLM-friendly field aliases (`footprint`/`package`, `lcsc_part`/`lcsc_id`, `ref_prefix`/`prefix`) and infer `role`."""
    out = dict(cs)
    pkg = str(out.get("package") or out.get("footprint") or "0603").strip()
    out["package"] = pkg
    lcsc = str(out.get("lcsc_id") or out.get("lcsc_part") or "").strip()
    out["lcsc_id"] = lcsc
    raw_prefix = str(out.get("prefix") or out.get("ref_prefix") or out.get("designator_prefix") or "").strip()
    raw_role = str(out.get("role") or "").strip().lower()
    pins = out.get("pins") or {}
    pk_u = pkg.upper()
    pf_u = raw_prefix.upper()
    if not raw_role:
        if pf_u.startswith("LED") or "LED" in pk_u:
            raw_role = "led"
        elif pf_u in ("J", "H", "P", "CN", "CON") or pk_u.startswith(("HDR", "CON", "OLED", "PIN")):
            raw_role = "connector"
        elif pf_u in ("SW", "KEY", "BTN", "K") or pk_u.startswith(("SW", "TACT", "BTN", "KEY")):
            raw_role = "switch"
        elif pf_u == "C":
            raw_role = "capacitor"
        elif pf_u == "R":
            raw_role = "resistor"
        elif pf_u == "L":
            raw_role = "inductor"
        elif pf_u == "Q":
            raw_role = "transistor"
        elif pf_u == "D":
            raw_role = "diode"
        elif pf_u == "U" or len(pins) >= 3:
            raw_role = "ic"
        else:
            raw_role = "resistor"
    out["role"] = raw_role
    if not raw_prefix:
        raw_prefix = {
            "ic": "U",
            "connector": "J",
            "led": "LED",
            "capacitor": "C",
            "resistor": "R",
            "inductor": "L",
            "diode": "D",
            "transistor": "Q",
            "switch": "SW",
        }.get(raw_role, "R")
    out["prefix"] = raw_prefix
    if not out.get("voltage_rating") and raw_role == "capacitor":
        m_v = re.search(r"(\d+(?:\.\d+)?)\s*V", str(out.get("value") or ""), re.IGNORECASE)
        if m_v:
            out["voltage_rating"] = f"{m_v.group(1)}V"
    return out


def _compute_cluster_layout(
    comp_specs: list[dict[str, Any]],
    *,
    vertical_cluster: bool = False,
) -> tuple[list[tuple[float, float, float]], tuple[float, float, float, float]]:
    """Compute guaranteed-non-overlapping local `(dx, dy, angle)` offsets & `(min_x, min_y, max_x, max_y)` for ANY sub-circuit."""
    dims: list[tuple[float, float, float]] = []  # (w, h, angle)
    for cs in comp_specs:
        pkg = str(cs.get("package") or "0603")
        pins = cs.get("pins") or {}
        _, (bw, bh) = SafeEpcb2Patcher._standard_ic_pad_layout(pkg, max(2, len(pins)))
        ang = float(cs.get("angle", 90.0 if (vertical_cluster and pkg.upper().startswith(("HDR", "CON", "OLED"))) else 0.0))
        if int(round(ang)) % 180 == 90:
            bw, bh = bh, bw
        dims.append((bw, bh, ang))

    # Pack into compact non-overlapping 2-row or 2-column grid with >= 42 mil inter-component pad margin!
    gap = 46.0
    max_row_w = max(460.0, max((d[0] for d in dims), default=120.0) + 180.0)
    offsets: list[tuple[float, float, float]] = []
    cur_x = 0.0
    cur_y = 0.0
    row_h = 0.0
    for idx, (w, h, ang) in enumerate(dims):
        if idx > 0 and cur_x + w > max_row_w:
            cur_x = 0.0
            cur_y -= row_h + gap
            row_h = 0.0
        cx = cur_x + w / 2.0
        cy = cur_y - h / 2.0
        offsets.append((round(cx, 1), round(cy, 1), ang))
        cur_x += w + gap
        row_h = max(row_h, h)

    # Center cluster around (0, 0)
    xs0 = [offsets[i][0] - dims[i][0] / 2.0 for i in range(len(dims))]
    xs1 = [offsets[i][0] + dims[i][0] / 2.0 for i in range(len(dims))]
    ys0 = [offsets[i][1] - dims[i][1] / 2.0 for i in range(len(dims))]
    ys1 = [offsets[i][1] + dims[i][1] / 2.0 for i in range(len(dims))]
    mid_x = 0.5 * (min(xs0) + max(xs1))
    mid_y = 0.5 * (min(ys0) + max(ys1))
    centered = [(round(ox - mid_x, 1), round(oy - mid_y, 1), ang) for ox, oy, ang in offsets]
    env = (
        round(min(xs0) - mid_x - 24.0, 1),
        round(min(ys0) - mid_y - 24.0, 1),
        round(max(xs1) - mid_x + 24.0, 1),
        round(max(ys1) - mid_y + 24.0, 1),
    )
    return centered, env


def _find_cluster_site(
    doc: PcbDocument,
    bpoly: Polygon | None,
    comp_specs: list[dict[str, Any]],
    *,
    placement_hint: str = "auto",
    anchor_target_xy: tuple[float, float] | None = None,
) -> list[tuple[float, float, float]] | None:
    """Find guaranteed collision-free absolute `(x, y, angle)` placements for every component in ANY sub-circuit.

    Phase A tries a tidy rigid cluster block; Phase B (for dense real-world boards like ESP32 dev boards)
    places the largest anchor component first and tucks each supporting passive into the nearest open pocket!
    """
    safe_board = bpoly.buffer(-42.0) if (bpoly is not None and not bpoly.is_empty) else shapely_box(40.0, 40.0, 1560.0, 960.0)
    bx0, by0, bx1, by1 = safe_board.bounds

    # Hard obstacles: ALL existing pads, ALL vias, ALL PROHIBIT keepout regions (never put parts in antenna keepout!)
    hard_geoms = [pad_to_geometry(p).buffer(24.0) for p in doc.pads.values()]
    hard_geoms += [Point(v.center_x, v.center_y).buffer(v.via_diameter / 2.0 + 22.0) for v in doc.vias.values()]
    for reg in doc.regions.values():
        if reg.region_type == "PROHIBIT":
            rp = parse_complex_polygon(reg.path)
            if rp is not None and not rp.is_empty:
                hard_geoms.append(rp.buffer(20.0))
    hard_u = unary_union(hard_geoms) if hard_geoms else Polygon()

    # Soft obstacles: outer copper lines on L1 (preferred to avoid, fallback to hard-only if board is dense!)
    soft_geoms = [line_to_geometry(l).buffer(14.0) for l in doc.lines.values() if l.layer_id == 1]
    soft_u = unary_union([hard_u] + soft_geoms) if soft_geoms else hard_u

    hint = (placement_hint or "auto").strip().lower()

    # Phase A: Rigid cluster block
    for vertical_try in (False, True):
        offsets, (ex0, ey0, ex1, ey1) = _compute_cluster_layout(comp_specs, vertical_cluster=vertical_try)
        min_cx, max_cx = bx0 - ex0, bx1 - ex1
        min_cy, max_cy = by0 - ey0, by1 - ey1
        if min_cx > max_cx or min_cy > max_cy:
            continue
        step = 35.0
        xs = [round(min_cx + i * step, 1) for i in range(int((max_cx - min_cx) / step) + 1)]
        ys = [round(min_cy + j * step, 1) for j in range(int((max_cy - min_cy) / step) + 1)]
        if max_cx not in xs:
            xs.append(round(max_cx, 1))
        if max_cy not in ys:
            ys.append(round(max_cy, 1))

        def _score(cx: float, cy: float) -> float:
            if hint == "board_edge":
                edge_d = min(abs(cx - min_cx), abs(max_cx - cx), abs(cy - min_cy), abs(max_cy - cy))
                mcu_d = math.hypot(cx - anchor_target_xy[0], cy - anchor_target_xy[1]) if anchor_target_xy else 0.0
                return edge_d * 2.0 + mcu_d * 0.25
            if anchor_target_xy is not None:
                return math.hypot(cx - anchor_target_xy[0], cy - anchor_target_xy[1])
            return abs(cx - 0.5 * (bx0 + bx1)) + abs(cy - 0.5 * (by0 + by1))

        cands = sorted(((cx, cy) for cy in ys for cx in xs), key=lambda xy: _score(xy[0], xy[1]))
        for obs in (soft_u, hard_u):
            for cx, cy in cands:
                cbox = shapely_box(cx + ex0, cy + ey0, cx + ex1, cy + ey1)
                if not safe_board.contains(cbox):
                    continue
                if not obs.is_empty and cbox.intersects(obs):
                    continue
                return [(round(cx + dx, 1), round(cy + dy, 1), ang) for dx, dy, ang in offsets]

    # Phase B: Flexible pocket-by-pocket placement (anchor largest component first, tuck passives around it!)
    def _comp_wh(cs: dict[str, Any], ang: float) -> tuple[float, float]:
        pkg = str(cs.get("package") or "0603")
        _, (bw, bh) = SafeEpcb2Patcher._standard_ic_pad_layout(pkg, max(2, len(cs.get("pins") or {})))
        return (bh, bw) if int(round(ang)) % 180 == 90 else (bw, bh)

    order = sorted(
        range(len(comp_specs)),
        key=lambda i: -(_comp_wh(comp_specs[i], 0.0)[0] * _comp_wh(comp_specs[i], 0.0)[1]),
    )
    placed_map: dict[int, tuple[float, float, float]] = {}
    dyn_hard = hard_u
    anchor_center: tuple[float, float] | None = anchor_target_xy

    for idx_i in order:
        cs = comp_specs[idx_i]
        explicit_ang = cs.get("angle")
        ang_tries = [float(explicit_ang)] if explicit_ang is not None else [0.0, 90.0]
        found_one: tuple[float, float, float, Polygon] | None = None

        for obs_base in (soft_u, hard_u):
            cur_obs = unary_union([obs_base, dyn_hard]) if not dyn_hard.is_empty else obs_base
            for ang in ang_tries:
                bw, bh = _comp_wh(cs, ang)
                hx, hy = bw / 2.0 + 18.0, bh / 2.0 + 18.0
                x_lo, x_hi = bx0 + hx, bx1 - hx
                y_lo, y_hi = by0 + hy, by1 - hy
                if x_lo > x_hi or y_lo > y_hi:
                    continue
                step_p = 30.0
                xs_p = [round(x_lo + k * step_p, 1) for k in range(int((x_hi - x_lo) / step_p) + 1)]
                ys_p = [round(y_lo + k * step_p, 1) for k in range(int((y_hi - y_lo) / step_p) + 1)]
                cands_p = [(cx, cy) for cy in ys_p for cx in xs_p]
                if idx_i == order[0] and hint == "board_edge":
                    cands_p.sort(
                        key=lambda xy: (
                            min(abs(xy[0] - x_lo), abs(x_hi - xy[0]), abs(xy[1] - y_lo), abs(y_hi - xy[1])) * 1.8
                            + (math.hypot(xy[0] - anchor_center[0], xy[1] - anchor_center[1]) * 0.25 if anchor_center else 0.0)
                        )
                    )
                elif anchor_center is not None:
                    cands_p.sort(key=lambda xy: math.hypot(xy[0] - anchor_center[0], xy[1] - anchor_center[1]))
                for cx, cy in cands_p:
                    cbox = shapely_box(cx - hx, cy - hy, cx + hx, cy + hy)
                    if not safe_board.contains(cbox):
                        continue
                    if not cur_obs.is_empty and cbox.intersects(cur_obs):
                        continue
                    found_one = (cx, cy, ang, shapely_box(cx - bw / 2.0 - 26.0, cy - bh / 2.0 - 26.0, cx + bw / 2.0 + 26.0, cy + bh / 2.0 + 26.0))
                    break
                if found_one is not None:
                    break
            if found_one is not None:
                break

        if found_one is None:
            return None
        fx, fy, fang, fbox = found_one
        placed_map[idx_i] = (fx, fy, fang)
        dyn_hard = unary_union([dyn_hard, fbox]) if not dyn_hard.is_empty else fbox
        if idx_i == order[0]:
            anchor_center = (fx, fy)

    return [placed_map[i] for i in range(len(comp_specs))]


def _render_board_pins_h(pin_allocs: list[dict[str, Any]], project_name: str) -> str:
    lines = [
        f"/* Auto-generated by RF-Pilot Universal Sub-Circuit Engine for {project_name} */",
        "#pragma once",
        "",
    ]
    for pa in pin_allocs:
        macro = re.sub(r"[^A-Z0-9]+", "_", str(pa.get("logical_net") or pa.get("actual_net") or "SIG").upper()).strip("_")
        gnum = pa.get("gpio_number")
        val = str(gnum) if gnum is not None else f'"{pa.get("pin_name")}"'
        note = f"  /* MCU {pa.get('mcu')} Pin #{pa.get('pin')} ({pa.get('pin_name')}), net={pa.get('actual_net')}, mode={pa.get('mode')} */"
        lines.append(f"#define BOARD_{macro}_GPIO  {val}{note}")
    return "\n".join(lines) + "\n"


def plan_interface_expansion(
    project_path: str | Path,
    *,
    actions: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Strictly read-only planner for universal `add_subcircuit`, inline ESD/TVS, CAN/RS485, and approved surgeries."""
    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    cset = extract_board_constraints(doc)
    pf = run_preflight_audit(doc)
    rails = _resolve_board_rails(doc)
    mcu_cid, mcu_des = _resolve_mcu_component(doc)
    idle_cands: list[dict[str, Any]] = []
    tap_cands: list[dict[str, Any]] = []
    if mcu_cid:
        _, idle_objs, _ = find_safe_idle_gpios(doc, mcu_cid)
        idle_cands = [c.to_dict() for c in idle_objs]
        tap_cands = _find_breakout_header_tap_gpios(doc, mcu_cid, excluded_pins=set())

    suggested: list[dict[str, Any]] = list(actions or [])
    if not suggested:
        for f in pf.findings:
            if f.code in ("GROUND_SPLIT_FERRITE_BEAD_TRAP", "SPLIT_GROUND_FERRITE_BEAD") and f.designators:
                suggested.append({"type": "ferrite_bead_to_0ohm", "designator": f.designators[0], "reason": f.message})
            elif f.code in ("USB_POLARITY_SWAP", "UART_TX_TX_CONFLICT") and f.designators:
                suggested.append({"type": "swap_net_pair", "designator": f.designators[0], "reason": f.message})
        if cset.diff_pairs:
            dp0 = cset.diff_pairs[0]
            suggested.append(
                {
                    "type": "insert_esd_tvs",
                    "protected_nets": [dp0.pos_net, dp0.neg_net],
                    "tvs_part": "USBLC6-2SC6" if "USB" in dp0.pos_net.upper() else "SM712",
                    "reason": f"为高速差分接口 {dp0.pos_net}/{dp0.neg_net} 内联补齐低电容 ESD/TVS 静电防护",
                }
            )

    plan_hash = hashlib.sha256(json.dumps(suggested, sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()[:12]
    return {
        "ok": True,
        "status": "PLAN_READY",
        "applied": False,
        "plan_hash": plan_hash,
        "detected_rails": rails,
        "primary_mcu": mcu_des,
        "safe_idle_gpio_count": len(idle_cands),
        "safe_breakout_tap_gpio_count": len(tap_cands),
        "detected_diff_pairs": [d.to_dict() for d in cset.diff_pairs],
        "planned_actions": suggested,
    }


def execute_interface_expansion(
    project_path: str | Path,
    output_dir: str | Path = "output/interface_expansion",
    *,
    actions: list[dict[str, Any]],
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated executor for universal `add_subcircuit`, inline ESD/TVS, CAN/RS485,
    and approved surgeries — closed by the global 79-rule + native DRC self-healing gate."""
    plan_res = plan_interface_expansion(project_path, actions=actions)
    if confirmed is not True:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "plan_hash": plan_res["plan_hash"],
            "detected_rails": plan_res["detected_rails"],
            "primary_mcu": plan_res["primary_mcu"],
            "safe_idle_gpio_count": plan_res["safe_idle_gpio_count"],
            "safe_breakout_tap_gpio_count": plan_res["safe_breakout_tap_gpio_count"],
            "message": f"已完成 {len(actions)} 项通用子电路/接口扩展/防护规划（只读预演，未改文件），确认后请传入 confirmed=True 执行。",
            "planned_actions": actions,
        }

    epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    proj_root = epcb2.parent.parent if epcb2.parent.name.lower() == "pcb" else epcb2.parent
    esch_files = sorted(proj_root.rglob("*.esch2"))
    sch_patcher: SafeEschPatcher | None = None
    if esch_files:
        try:
            sch_patcher = SafeEschPatcher(parse_esch2(esch_files[0]))
        except Exception:
            sch_patcher = None

    bpoly = _board_bounds_polygon(doc)
    cu_lids = doc.copper_layer_ids()
    inner_gnd = next((l for l in cu_lids if l not in (1, 2)), None)
    rails = _resolve_board_rails(doc)
    alloc_des: set[str] = set()
    used_mcu_pins: set[str] = set()
    pin_allocations: list[dict[str, Any]] = []
    added_bom: list[dict[str, str]] = []
    action_logs: list[dict[str, Any]] = []
    sch_cursor_y = 580.0

    def _ground_new_pad(pad_xy: tuple[float, float]) -> None:
        if inner_gnd is None:
            return
        f_obs = _build_foreign_obstacles(doc, {rails["GND"]}, 1)
        f_obs_all = [_build_foreign_obstacles(doc, {rails["GND"]}, lid) for lid in (1, 2)]
        for dist in (42.0, 54.0, 68.0, 84.0):
            for deg in (270, 90, 180, 0, 225, 315, 135, 45):
                vx = round(pad_xy[0] + dist * math.cos(math.radians(deg)), 2)
                vy = round(pad_xy[1] + dist * math.sin(math.radians(deg)), 2)
                pt = Point(vx, vy)
                if bpoly is not None and not bpoly.buffer(-26.0).contains(pt):
                    continue
                if any(pad_to_geometry(op).buffer(21.0).contains(pt) for op in doc.pads.values()):
                    continue
                if f_obs is not None and not f_obs.is_empty and LineString([pad_xy, (vx, vy)]).buffer(14.0).intersects(f_obs):
                    continue
                if any(o is not None and not o.is_empty and pt.buffer(20.0).intersects(o) for o in f_obs_all):
                    continue
                if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                    continue
                commit_route_to_doc_and_patcher(
                    doc,
                    patcher,
                    {
                        "segments": [{"net": rails["GND"], "layer": 1, "start_x": pad_xy[0], "start_y": pad_xy[1], "end_x": vx, "end_y": vy, "width_mil": 10.0}],
                        "vias": [{"net": rails["GND"], "x": vx, "y": vy, "hole_mil": 12.0, "diameter_mil": 22.0}],
                    },
                )
                return

    for act_raw in actions:
        act = dict(act_raw)
        atype = str(act.get("type") or act.get("action") or "").strip().lower()

        # Lower legacy `expand_bus_interface` cleanly into the universal `add_subcircuit` engine!
        is_bus_shortcut = (atype == "expand_bus_interface")
        bus_name_orig = str(act.get("bus") or "CAN").strip().upper() if is_bus_shortcut else ""
        if is_bus_shortcut:
            tx_net = str(act.get("tx_net") or ("CAN_TX" if bus_name_orig == "CAN" else "UART_TX")).strip()
            rx_net = str(act.get("rx_net") or ("CAN_RX" if bus_name_orig == "CAN" else "UART_RX")).strip()
            act = _build_bus_subcircuit_spec(bus_name_orig, tx_net, rx_net)
            atype = "add_subcircuit"

        # ------------------------------------------------------------------
        # Action 1: UNIVERSAL Declarative Sub-Circuit Synthesizer (`add_subcircuit`)
        # Supports ANY peripheral/module (OLED, LED, Button, Sensor, Buzzer, SD, CAN, RS485, ...)
        # ------------------------------------------------------------------
        if atype == "add_subcircuit":
            sub_name = str(act.get("name") or "SUBCIRCUIT").strip()
            comp_specs = [_normalize_comp_spec(c) for c in (act.get("components") or [])]
            pin_reqs = list(act.get("mcu_pin_requests") or [])
            placement_hint = str(act.get("placement_hint") or "auto").strip().lower()
            mcu_hint = str(act.get("mcu_designator") or "").strip() or None

            if not comp_specs:
                action_logs.append({"type": atype, "name": sub_name, "ok": False, "error": "components 清单为空"})
                continue

            # 1) Universal 2-tier Safe MCU GPIO Allocation (Tier 1 idle pin -> Tier 2 breakout-header safe tap)
            net_alias_map: dict[str, str] = {}
            local_allocs: list[dict[str, Any]] = []
            anchor_pts: list[tuple[float, float]] = []
            gpio_error = ""

            if pin_reqs:
                mcu_cid, mcu_des = _resolve_mcu_component(doc, mcu_hint=mcu_hint)
                if not mcu_cid or not mcu_des:
                    gpio_error = "未找到板载主控芯片，无法分配 GPIO 引脚"
                else:
                    _, idle_pool, _ = find_safe_idle_gpios(doc, mcu_cid, excluded_pins=used_mcu_pins)
                    tap_pool = _find_breakout_header_tap_gpios(doc, mcu_cid, excluded_pins=used_mcu_pins)
                    existing_mcu_nets = {
                        p.net_name.strip().upper(): (p.net_name.strip(), str(p.num), (p.center_x, p.center_y))
                        for p in doc.pads.values()
                        if p.id.startswith(mcu_cid) and p.net_name and p.net_name.strip()
                    }
                    for req in pin_reqs:
                        req_net = str(req.get("net") or "").strip()
                        if not req_net:
                            continue
                        allow_tap = bool(req.get("allow_header_tap", True))
                        if req_net.upper() in existing_mcu_nets:
                            en, epn, exy = existing_mcu_nets[req_net.upper()]
                            net_alias_map[req_net] = en
                            anchor_pts.append(exy)
                            local_allocs.append({"logical_net": req_net, "actual_net": en, "mcu": mcu_des, "pin": epn, "pin_name": en, "gpio_number": extract_gpio_number(en), "mode": "existing_bus"})
                            continue
                        if idle_pool:
                            cand = idle_pool.pop(0)
                            used_mcu_pins.add(cand.pin_number)
                            patcher.update_pad_net(mcu_cid, cand.pin_number, new_net=req_net)
                            if sch_patcher is not None:
                                try:
                                    sch_comp = sch_patcher.doc.get_component(mcu_des)
                                    if sch_comp is not None:
                                        _, tip = sch_patcher.doc.get_component_pin_info(sch_comp.id, cand.pin_number)
                                        if tip is not None:
                                            sch_patcher.add_wire([tip, (round(tip[0] + 20.0, 4), tip[1])], net_name=req_net, page_uuid=sch_comp.page_uuid)
                                except Exception:
                                    pass
                            if cand.pcb_pad_xy:
                                anchor_pts.append(cand.pcb_pad_xy)
                            local_allocs.append({"logical_net": req_net, "actual_net": req_net, "mcu": mcu_des, "pin": cand.pin_number, "pin_name": cand.pin_name, "gpio_number": cand.gpio_number, "mode": "idle_pin"})
                        elif allow_tap and tap_pool:
                            tc = tap_pool.pop(0)
                            used_mcu_pins.add(tc["pin_number"])
                            net_alias_map[req_net] = tc["existing_net"]
                            if tc["pcb_pad_xy"]:
                                anchor_pts.append(tc["pcb_pad_xy"])
                            local_allocs.append({"logical_net": req_net, "actual_net": tc["existing_net"], "mcu": mcu_des, "pin": tc["pin_number"], "pin_name": tc["pin_name"], "gpio_number": tc["gpio_number"], "mode": "breakout_header_tap"})
                        else:
                            gpio_error = f"NO_SAFE_IDLE_GPIO: 主控 {mcu_des} 已无可用安全空闲引脚供 {req_net} 使用（已保护 Flash/PSRAM/Strapping/SWD/USB）"
                            break

            if gpio_error:
                action_logs.append({"type": atype, "name": sub_name, "ok": False, "status": "NO_SAFE_IDLE_GPIO", "error": gpio_error})
                continue

            # 2) Find collision-free placements (Phase A rigid cluster -> Phase B flexible pocket-by-pocket!)
            anchor_xy = (
                (sum(p[0] for p in anchor_pts) / len(anchor_pts), sum(p[1] for p in anchor_pts) / len(anchor_pts))
                if anchor_pts
                else None
            )
            placements = _find_cluster_site(doc, bpoly, comp_specs, placement_hint=placement_hint, anchor_target_xy=anchor_xy)
            if placements is None:
                action_logs.append({"type": atype, "name": sub_name, "ok": False, "status": "SPACE_EXHAUSTED", "error": f"板面无足够无障碍空位放置子电路 {sub_name}（含 {len(comp_specs)} 颗器件）"})
                continue
            pin_allocations.extend(local_allocs)

            # 3) Place ALL components into PCB + SCH + BOM!
            placed_comps: list[dict[str, Any]] = []
            new_comp_ids: list[str] = []
            new_signal_nets: list[str] = []
            seen_nets_sub: set[str] = set()
            sch_x = 460.0

            for idx_c, cs in enumerate(comp_specs):
                role = str(cs.get("role") or "passive").strip().lower()
                prefix = str(cs.get("prefix") or ("U" if role == "ic" else "J" if role == "connector" else "LED" if role == "led" else "C" if role == "capacitor" else "R")).strip()
                val = str(cs.get("value") or "").strip()
                pkg = str(cs.get("package") or "0603").strip()
                lcsc = str(cs.get("lcsc_id") or "").strip()
                mpn = str(cs.get("mpn") or val or prefix).strip()
                pclass = str(cs.get("part_class") or "Basic Part").strip()
                v_rat = str(cs.get("voltage_rating") or "").strip()
                raw_pins: dict[str, str] = {str(k): str(v) for k, v in (cs.get("pins") or {}).items()}
                pin_names: dict[str, str] = {str(k): str(v) for k, v in (cs.get("pin_names") or {}).items()}

                resolved_pins = {k: _subst_net_token(v, rails, net_alias_map) for k, v in raw_pins.items()}
                for rn in resolved_pins.values():
                    if rn and not is_ground_net_name(rn) and rn not in seen_nets_sub:
                        seen_nets_sub.add(rn)
                        new_signal_nets.append(rn)

                des = _next_des(doc, prefix, alloc_des)
                px, py, ang = placements[idx_c]

                is_simple_2p_passive = (
                    role in ("resistor", "capacitor")
                    and len(resolved_pins) == 2
                    and any(k in pkg.upper() for k in ("0402", "0603", "0805", "1206"))
                )
                if is_simple_2p_passive:
                    p_keys = sorted(resolved_pins.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
                    na, nb = resolved_pins[p_keys[0]], resolved_pins[p_keys[1]]
                    res_p = patcher.add_passive_component_pcb(
                        designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                        x=px, y=py, net_a=na, net_b=nb, voltage_rating=v_rat, angle=ang,
                    )
                    if sch_patcher is not None:
                        sch_patcher.add_passive_component(
                            designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                            x=sch_x, y=sch_cursor_y, net_a=na, net_b=nb, role=role, voltage_rating=v_rat,
                            unique_id=res_p["unique_id"],
                        )
                else:
                    res_p = patcher.add_ic_component_pcb(
                        designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                        x=px, y=py, pin_nets=resolved_pins, angle=ang,
                    )
                    if sch_patcher is not None:
                        p_keys = sorted(resolved_pins.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
                        half = (len(p_keys) + 1) // 2
                        sch_pins = [
                            {
                                "num": pk,
                                "name": pin_names.get(pk) or pk,
                                "net": resolved_pins[pk],
                                "side": "left" if i_k < half else "right",
                            }
                            for i_k, pk in enumerate(p_keys)
                        ]
                        sch_patcher.add_ic_component(
                            designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                            x=sch_x, y=sch_cursor_y, pin_defs=sch_pins,
                            unique_id=res_p["unique_id"],
                        )
                sch_x += 140.0
                new_comp_ids.append(res_p["component_id"])
                placed_comps.append({"role": role, "designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "x": px, "y": py})
                added_bom.append({"designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "part_class": pclass, "mpn": mpn})
            sch_cursor_y += 140.0

            # 4) Connect newly added SMD GND pads to inner GND plane (TH layer=12 pads auto-connect on repour!)
            for p in list(doc.pads.values()):
                if is_ground_net_name(p.net_name) and p.layer_id in (1, 2) and any(p.id.startswith(cid) for cid in new_comp_ids):
                    _ground_new_pad((p.center_x, p.center_y))

            # 5) Shared BoardConstraintSet auto-discovers ANY new diff pairs (CAN/RS485/USB/LVDS) + routes ALL new nets!
            cset_sub = extract_board_constraints(doc)
            new_nets_upper = {n.upper() for n in new_signal_nets}
            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            routed_diff_nets: set[str] = set()
            dp_results: list[dict[str, Any]] = []
            discovered_zdiff: float | None = None

            for dp in cset_sub.diff_pairs:
                if dp.pos_net.upper() in new_nets_upper or dp.neg_net.upper() in new_nets_upper:
                    discovered_zdiff = dp.target_zdiff_ohm
                    dr = router.route_diff_pair_coupled(
                        dp.pos_net, dp.neg_net, patcher,
                        target_zdiff_ohm=dp.target_zdiff_ohm, desired_gap_mil=dp.spacing_mil,
                        freq_ghz=dp.freq_ghz, layer_id=1, max_skew_mil=20.0, allow_serpentine=True,
                    )
                    if not dr.get("routed"):
                        r_p = router.route_net_steiner(dp.pos_net, patcher, trace_width_mil=7.5, high_speed=True)
                        r_n = router.route_net_steiner(dp.neg_net, patcher, trace_width_mil=7.5, high_speed=True)
                        dr = {"routed": r_p["routed"] and r_n["routed"], "fallback_steiner": True}
                    dp_results.append({"pair": f"{dp.pos_net}/{dp.neg_net}", "zdiff_ohm": dp.target_zdiff_ohm, "routed": bool(dr.get("routed"))})
                    routed_diff_nets.add(dp.pos_net.upper())
                    routed_diff_nets.add(dp.neg_net.upper())

            net_route_status: dict[str, bool] = {}
            for snet in new_signal_nets:
                if snet.upper() in routed_diff_nets:
                    continue
                net_pads = [p for p in doc.pads.values() if p.net_name.strip().upper() == snet.upper()]
                if len(net_pads) < 2:
                    continue
                # Power rail gets 10mil -> 8mil; signals get 8mil -> 6.5mil!
                is_pwr = snet.upper() in {v.upper() for k, v in rails.items() if k != "GND"}
                w_tries = (10.0, 8.0) if is_pwr else (8.0, 6.5)
                # For already-routed board power/tapped nets, route from new subcircuit pad(s) to nearest existing pad!
                new_p = [p for p in net_pads if any(p.id.startswith(cid) for cid in new_comp_ids)]
                old_p = [p for p in net_pads if p not in new_p]
                ok_n = False
                if old_p and new_p:
                    # Connect each new pad to nearest existing pad/trunk on that net (avoids re-routing whole board's 3V3!)
                    all_ok = True
                    targets = list(old_p)
                    for np_i in new_p:
                        if np_i.layer_id == 12 and is_pwr and any(pr.net_name.upper() == snet.upper() for pr in doc.pours.values()):
                            targets.append(np_i)
                            continue
                        nearest = min(targets, key=lambda op: math.hypot(op.center_x - np_i.center_x, op.center_y - np_i.center_y))
                        seg_ok = False
                        for w_t in w_tries:
                            r_seg = router.route_two_points(
                                snet,
                                (np_i.center_x, np_i.center_y),
                                1 if np_i.layer_id in (1, 12) else 2,
                                (nearest.center_x, nearest.center_y),
                                1 if nearest.layer_id in (1, 12) else 2,
                                trace_width_mil=w_t,
                                high_speed=False,
                                allow_vias=True,
                                max_expansions=90000,
                            )
                            if r_seg.get("routed"):
                                commit_route_to_doc_and_patcher(doc, patcher, r_seg)
                                seg_ok = True
                                break
                        if seg_ok:
                            targets.append(np_i)
                        else:
                            all_ok = False
                    ok_n = all_ok
                else:
                    for w_t in w_tries:
                        r_st = router.route_net_steiner(snet, patcher, trace_width_mil=w_t, high_speed=False)
                        if r_st.get("routed"):
                            ok_n = True
                            break
                net_route_status[snet] = ok_n

            entry: dict[str, Any] = {
                "type": "expand_bus_interface" if is_bus_shortcut else "add_subcircuit",
                "name": sub_name,
                "ok": (all(d["routed"] for d in dp_results) and all(net_route_status.values())) if (dp_results or net_route_status) else True,
                "components_placed": placed_comps,
                "mcu_pin_allocations": local_allocs,
                "routed_nets": net_route_status,
                "diff_pairs_routed": dp_results,
            }
            if is_bus_shortcut:
                entry["bus"] = bus_name_orig
                entry["transceiver"] = next((c["designator"] for c in placed_comps if c["role"] == "ic"), "")
                entry["termination_res"] = next((c["designator"] for c in placed_comps if c["role"] == "resistor"), "")
                entry["connector"] = next((c["designator"] for c in placed_comps if c["role"] == "connector"), "")
                entry["constraint_discovered_zdiff_ohm"] = discovered_zdiff
            action_logs.append(entry)

        # ------------------------------------------------------------------
        # Action 2: Inline ESD/TVS Insertion (strict Connector -> TVS -> IC!)
        # ------------------------------------------------------------------
        elif atype == "insert_esd_tvs":
            tvs_key = str(act.get("tvs_part") or "USBLC6-2SC6").strip().upper()
            tvs_spec = _ESD_CATALOG.get(tvs_key) or _ESD_CATALOG["USBLC6-2SC6"]
            prot_nets = [str(n).strip() for n in (act.get("protected_nets") or []) if str(n).strip()]
            if not prot_nets:
                cs = extract_board_constraints(doc)
                if cs.diff_pairs:
                    prot_nets = [cs.diff_pairs[0].pos_net, cs.diff_pairs[0].neg_net]
            if len(prot_nets) < 1:
                action_logs.append({"type": atype, "ok": False, "error": "未指定或未发现待保护接口网络"})
                continue

            pad_to_comp = _match_pad_to_comp(doc)
            conn_pads: list[Any] = []
            ic_pads: list[Any] = []
            conn_des_hint = str(act.get("connector") or "").strip().upper()
            for pn in prot_nets[:2]:
                npads = [p for p in doc.pads.values() if p.net_name.strip().upper() == pn.upper()]
                if len(npads) < 2:
                    continue

                def _is_conn(pad_obj: Any) -> bool:
                    cid = pad_to_comp.get(pad_obj.id, "")
                    c = doc.components.get(cid)
                    if c is None:
                        return False
                    du = (c.designator or "").upper()
                    if conn_des_hint and du == conn_des_hint:
                        return True
                    return du.startswith(("USB", "J", "CON", "CN", "P", "HDMI"))

                c_ps = [p for p in npads if _is_conn(p)]
                i_ps = [p for p in npads if p not in c_ps]
                if not c_ps:
                    c_ps, i_ps = [npads[0]], npads[1:]
                if c_ps and i_ps:
                    conn_pads.append(c_ps[0])
                    ic_pads.append(i_ps[0])

            if not conn_pads or not ic_pads:
                action_logs.append({"type": atype, "ok": False, "error": f"网络 {prot_nets} 缺少完整连接器-芯片两端焊盘"})
                continue

            cx_c = sum(p.center_x for p in conn_pads) / len(conn_pads)
            cy_c = sum(p.center_y for p in conn_pads) / len(conn_pads)
            cx_i = sum(p.center_x for p in ic_pads) / len(ic_pads)
            cy_i = sum(p.center_y for p in ic_pads) / len(ic_pads)
            tx = round(cx_c + 0.30 * (cx_i - cx_c), 1)
            ty = round(cy_c + 0.30 * (cy_i - cy_c), 1)

            prot_upper = {n.upper() for n in prot_nets[:2]}
            for lid, ln in list(doc.lines.items()):
                if ln.net_name.strip().upper() in prot_upper:
                    patcher.delete_line(lid)
                    doc.lines.pop(lid, None)

            tvs_des = _next_des(doc, "D", alloc_des)
            tvs_pin_nets: dict[str, str] = {}
            tvs_sch_pins: list[dict[str, str]] = []
            if tvs_spec["gnd_pin"]:
                tvs_pin_nets[tvs_spec["gnd_pin"]] = rails["GND"]
                tvs_sch_pins.append({"num": tvs_spec["gnd_pin"], "name": "GND", "net": rails["GND"], "side": "left"})
            if tvs_spec["vbus_pin"]:
                tvs_pin_nets[tvs_spec["vbus_pin"]] = rails["5V"]
                tvs_sch_pins.append({"num": tvs_spec["vbus_pin"], "name": "VBUS", "net": rails["5V"], "side": "right"})

            for idx_n, pn in enumerate(prot_nets[:2]):
                p_in, p_out = tvs_spec["io_pairs"][idx_n]
                tvs_pin_nets[p_in] = pn
                tvs_pin_nets[p_out] = pn
                tvs_sch_pins.append({"num": p_in, "name": f"IO{idx_n+1}_IN", "net": pn, "side": "left"})
                if p_out != p_in:
                    tvs_sch_pins.append({"num": p_out, "name": f"IO{idx_n+1}_OUT", "net": pn, "side": "right"})

            other_u = unary_union([pad_to_geometry(p) for p in doc.pads.values()]) if doc.pads else Polygon()
            if not other_u.is_empty and Point(tx, ty).buffer(75.0).intersects(other_u):
                for frac in (0.35, 0.25, 0.42, 0.20, 0.50):
                    cand_x = round(cx_c + frac * (cx_i - cx_c), 1)
                    cand_y = round(cy_c + frac * (cy_i - cy_c), 1)
                    if not Point(cand_x, cand_y).buffer(70.0).intersects(other_u):
                        tx, ty = cand_x, cand_y
                        break

            tvs_angle = 0.0
            if abs(cx_i - cx_c) >= abs(cy_i - cy_c):
                tvs_angle = 90.0 if cx_i < cx_c else 270.0
            elif cy_i < cy_c:
                tvs_angle = 180.0

            tvs_pcb = patcher.add_ic_component_pcb(
                designator=tvs_des, value=tvs_spec["mpn"], package=tvs_spec["package"],
                lcsc_id=tvs_spec["lcsc_id"], mpn=tvs_spec["mpn"],
                x=tx, y=ty, pin_nets=tvs_pin_nets, angle=tvs_angle,
            )
            if sch_patcher is not None:
                sch_patcher.add_ic_component(
                    designator=tvs_des, value=tvs_spec["mpn"], package=tvs_spec["package"],
                    lcsc_id=tvs_spec["lcsc_id"], mpn=tvs_spec["mpn"],
                    x=400.0, y=500.0, pin_defs=tvs_sch_pins,
                    unique_id=tvs_pcb["unique_id"],
                )
            added_bom.append({"designator": tvs_des, "value": tvs_spec["mpn"], "package": tvs_spec["package"], "lcsc_id": tvs_spec["lcsc_id"], "part_class": tvs_spec["part_class"], "mpn": tvs_spec["mpn"]})

            gnd_pad = next((p for p in doc.pads.values() if p.id.startswith(tvs_pcb["component_id"]) and p.num == tvs_spec["gnd_pin"]), None)
            if gnd_pad is not None:
                _ground_new_pad((gnd_pad.center_x, gnd_pad.center_y))

            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            routed_ok = True
            for idx_n, pn in enumerate(prot_nets[:2]):
                cp = conn_pads[idx_n]
                ip = ic_pads[idx_n]
                p_in_num, p_out_num = tvs_spec["io_pairs"][idx_n]
                tvs_in = next((p for p in doc.pads.values() if p.id.startswith(tvs_pcb["component_id"]) and p.num == p_in_num), None)
                tvs_out = next((p for p in doc.pads.values() if p.id.startswith(tvs_pcb["component_id"]) and p.num == p_out_num), None)
                if tvs_in is None or tvs_out is None:
                    routed_ok = False
                    continue
                if math.hypot(cp.center_x - tvs_out.center_x, cp.center_y - tvs_out.center_y) < math.hypot(cp.center_x - tvs_in.center_x, cp.center_y - tvs_in.center_y):
                    tvs_in, tvs_out = tvs_out, tvs_in
                r1 = router.route_two_points(pn, (cp.center_x, cp.center_y), 1, (tvs_in.center_x, tvs_in.center_y), 1, trace_width_mil=7.5, high_speed=True, allow_vias=True)
                if r1["routed"]:
                    commit_route_to_doc_and_patcher(doc, patcher, r1)
                else:
                    routed_ok = False
                if tvs_out.id != tvs_in.id:
                    bridge = LineString([(tvs_in.center_x, tvs_in.center_y), (tvs_out.center_x, tvs_out.center_y)])
                    f_obs_pn = _build_foreign_obstacles(doc, {pn}, 1)
                    if f_obs_pn is None or f_obs_pn.is_empty or not bridge.buffer(3.75 + 7.0).intersects(f_obs_pn):
                        commit_route_to_doc_and_patcher(doc, patcher, {"segments": [{"net": pn, "layer": 1, "start_x": tvs_in.center_x, "start_y": tvs_in.center_y, "end_x": tvs_out.center_x, "end_y": tvs_out.center_y, "width_mil": 7.5}], "vias": []})
                    else:
                        rb = router.route_two_points(pn, (tvs_in.center_x, tvs_in.center_y), 1, (tvs_out.center_x, tvs_out.center_y), 1, trace_width_mil=7.5, high_speed=True, allow_vias=True)
                        if rb["routed"]:
                            commit_route_to_doc_and_patcher(doc, patcher, rb)
                r2 = router.route_two_points(pn, (tvs_out.center_x, tvs_out.center_y), 1, (ip.center_x, ip.center_y), 1, trace_width_mil=7.5, high_speed=True, allow_vias=True)
                if r2["routed"]:
                    commit_route_to_doc_and_patcher(doc, patcher, r2)
                else:
                    routed_ok = False
            action_logs.append({"type": atype, "ok": routed_ok, "tvs_designator": tvs_des, "tvs_part": tvs_spec["mpn"], "protected_nets": prot_nets[:2]})

        # ------------------------------------------------------------------
        # Action 3: Approved Net-Pair Swap (UART TX-TX or USB D+/D- polarity fix)
        # ------------------------------------------------------------------
        elif atype == "swap_net_pair":
            des_t = str(act.get("designator") or "").strip().upper()
            pin_a = str(act.get("pin_a") or "").strip()
            pin_b = str(act.get("pin_b") or "").strip()
            comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == des_t), None)
            if comp is None or not pin_a or not pin_b:
                action_logs.append({"type": atype, "ok": False, "error": f"未找到器件 {des_t} 或引脚 {pin_a}/{pin_b}"})
                continue
            pad_to_comp = _match_pad_to_comp(doc)
            pad_a = next((p for p in doc.pads.values() if (p.id.startswith(comp.id) or pad_to_comp.get(p.id) == comp.id) and str(p.num) == pin_a), None)
            pad_b = next((p for p in doc.pads.values() if (p.id.startswith(comp.id) or pad_to_comp.get(p.id) == comp.id) and str(p.num) == pin_b), None)
            if pad_a is None or pad_b is None:
                action_logs.append({"type": atype, "ok": False, "error": f"未找到 {des_t} 引脚焊盘 {pin_a}/{pin_b}"})
                continue
            net_a, net_b = pad_a.net_name, pad_b.net_name
            for lid, ln in list(doc.lines.items()):
                if ln.net_name in (net_a, net_b):
                    patcher.delete_line(lid)
                    doc.lines.pop(lid, None)
            eid_a = pad_a.id if ("PAD", pad_a.id) in doc.compacted_records else ""
            eid_b = pad_b.id if ("PAD", pad_b.id) in doc.compacted_records else ""
            patcher.update_pad_net(comp.id, pin_a, pad_eid=eid_a, new_net=net_b)
            patcher.update_pad_net(comp.id, pin_b, pad_eid=eid_b, new_net=net_a)
            if sch_patcher is not None:
                try:
                    sch_patcher.remap_pin_net(comp.designator or des_t, pin_a, net_a, net_b)
                    sch_patcher.remap_pin_net(comp.designator or des_t, pin_b, net_b, net_a)
                except Exception:
                    pass
            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            ra = router.route_net_steiner(net_a, patcher, trace_width_mil=8.0, high_speed=True)
            rb = router.route_net_steiner(net_b, patcher, trace_width_mil=8.0, high_speed=True)
            action_logs.append({"type": atype, "ok": ra["routed"] and rb["routed"], "designator": comp.designator, "swapped": [f"{pin_a}:{net_a}->{net_b}", f"{pin_b}:{net_b}->{net_a}"]})

        # ------------------------------------------------------------------
        # Action 4: Approved Ferrite Bead -> 0Ω Basic Part Jumper
        # ------------------------------------------------------------------
        elif atype == "ferrite_bead_to_0ohm":
            des_fb = str(act.get("designator") or "").strip().upper()
            comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == des_fb), None)
            if comp is None:
                action_logs.append({"type": atype, "ok": False, "error": f"未找到磁珠器件 {des_fb}"})
                continue
            pkg_txt = str(comp.attrs.get("Supplier Footprint") or comp.attrs.get("Footprint") or "0603").upper()
            pkg_code = next((k for k in ("0402", "0603", "0805") if k in pkg_txt), "0603")
            z_lcsc, z_mpn = _ZERO_OHM_BASIC[pkg_code]
            updates = {
                "Value": "0R",
                "Name": "0R",
                "Supplier Part": z_lcsc,
                "Manufacturer Part": z_mpn,
                "JLCPCB Part Class": "Basic Part",
                "Description": "0Ω Star-Ground Bridge Resistor (Replaced Ferrite Bead)",
            }
            patcher.update_component_attrs(comp, updates)
            if sch_patcher is not None:
                try:
                    sch_patcher.update_component_attrs(comp.designator or des_fb, updates)
                except Exception:
                    pass
            added_bom.append({"designator": comp.designator or des_fb, "value": "0R", "package": pkg_code, "lcsc_id": z_lcsc, "part_class": "Basic Part", "mpn": z_mpn})
            action_logs.append({"type": atype, "ok": True, "designator": comp.designator or des_fb, "new_lcsc": z_lcsc, "new_value": "0R", "package": pkg_code})
        else:
            action_logs.append({"type": atype or "unknown", "ok": False, "error": f"不支持的动作类型: {atype or '<empty>'}"})

    silk_res = auto_place_clean_silkscreen(doc, patcher)

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj = out_root / "patched_project"
    if patched_proj.exists():
        shutil.rmtree(patched_proj)
    out_epcb2 = patcher.write_to_project(patched_proj, sch_patchers=sch_patcher)
    out_esch2 = next(patched_proj.rglob("*.esch2"), None)

    # Global Unified 79-Rule + Native DRC Self-Healing Delivery Gate!
    heal_res = verify_and_self_heal_pcb(
        patched_proj,
        validate_erc_drc=validate_erc_drc,
        max_rounds=2,
        inner_gnd_layer=inner_gnd,
    )
    validation = heal_res["validation"]
    final_doc = parse_epcb2(next(patched_proj.rglob("*.epcb2")))
    esd_issues = check_esd_tvs_routing_order(final_doc, _match_pad_to_comp(final_doc))

    bom_path = out_root / "bom_jlcpcb_smt.csv"
    with bom_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #", "JLCPCB Part Class", "Manufacturer Part"])
        for r in added_bom:
            w.writerow([r["value"], r["designator"], r["package"], r["lcsc_id"], r["part_class"], r["mpn"]])

    pins_h_path = out_root / "board_pins.h"
    if pin_allocations:
        pins_h_path.write_text(_render_board_pins_h(pin_allocations, proj_root.name), encoding="utf-8")

    eco_path = out_root / "ECO.md"
    eco_path.write_text(
        "# 通用子电路扩展与防护工程变更单 (ECO)\n\n"
        + "\n".join(f"- `{a.get('type')}` ({a.get('name', '')}): `{json.dumps(a, ensure_ascii=False)}`" for a in action_logs)
        + f"\n\n- ESD 顺序检查问题数: `{len(esd_issues)}` | `format_ok={validation['format_ok']}` | "
        f"`drc_clearance={validation['drc_clearance']}` | 自检返工轮次: `{len(heal_res['self_heal_rounds'])}`\n",
        encoding="utf-8",
    )

    rep_path = out_root / "report_interface_expansion.html"
    rep_path.write_text(
        f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>Universal Sub-Circuit & Interface Report</title></head>"
        f"<body style='font-family:sans-serif;background:#0f172a;color:#e2e8f0;padding:24px'>"
        f"<h1>RF-Pilot 通用子电路合成、接口扩展与 79 项自愈验收报告</h1>"
        f"<pre>{html.escape(json.dumps({'actions': action_logs, 'mcu_pin_allocations': pin_allocations, 'esd_order_issues': len(esd_issues), 'self_heal_rounds': heal_res['self_heal_rounds'], 'validation': validation}, indent=2, ensure_ascii=False))}</pre>"
        f"</body></html>",
        encoding="utf-8",
    )

    deliverables: dict[str, str] = {"bom_csv": str(bom_path), "eco_md": str(eco_path), "report_html": str(rep_path)}
    if pin_allocations:
        deliverables["board_pins_h"] = str(pins_h_path)

    return {
        "ok": all(a.get("ok") for a in action_logs) if action_logs else True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "output_project_dir": str(patched_proj),
        "output_epcb2": str(out_epcb2),
        "output_esch2": str(out_esch2) if out_esch2 else None,
        "deliverables": deliverables,
        "actions_executed": action_logs,
        "mcu_pin_allocations": pin_allocations,
        "esd_order_issues": len(esd_issues),
        "preflight_critical_after": heal_res["preflight"]["critical_count"],
        "preflight_warning_after": heal_res["preflight"]["warning_count"],
        "self_heal_rounds": heal_res["self_heal_rounds"],
        "remaining_findings": heal_res["remaining_findings"],
        "silkscreen": {k: v for k, v in silk_res.items() if k != "relocated"},
        "validation": validation,
    }
