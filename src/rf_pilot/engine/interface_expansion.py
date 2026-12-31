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
5. Global Delivery Gate: Every execution passes through unified `verify_and_self_heal_pcb` (81 rules + native DRC + auto self-healing)!
"""

from __future__ import annotations

import csv
import hashlib
import html
import json
import logging
import math
import re
import shutil
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import component_body_box, is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import ComponentPrimitive, PcbDocument, SafeEpcb2Patcher, pad_belongs_to_comp_id, parse_epcb2
from ..eprj3.sch_parser import SafeEschPatcher, parse_esch2
from .constraints import extract_board_constraints
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .gpio_remap import (
    _classify_pin_safety,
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
from .thermal_mcad import (
    detect_mechanical_anchors,
    evaluate_candidate_mating_placement,
    infer_mating_spec_from_subcircuit,
)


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
            pad = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_cid) and str(p.num).strip() == pnum), None)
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


def _comp_pad_bbox(doc: PcbDocument, comp: ComponentPrimitive) -> tuple[float, float, float, float]:
    """Compute exact real world-coordinate `(min_x, min_y, max_x, max_y)` across all pads of `comp`."""
    pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    if not pads:
        return (comp.x - 40.0, comp.y - 25.0, comp.x + 40.0, comp.y + 25.0)
    geoms = [pad_to_geometry(p) for p in pads]
    u = unary_union(geoms)
    return tuple(float(v) for v in u.bounds)  # type: ignore[return-value]


def _move_component_centered(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    comp: ComponentPrimitive,
    target_cx: float,
    target_cy: float,
    angle: float = 0.0,
) -> tuple[float, float]:
    """Move `comp` (even if its footprint origin is at Pin 1 instead of center!) so its exact pad bbox centers on `(target_cx, target_cy)`."""
    patcher.move_component(comp, round(target_cx, 2), round(target_cy, 2), new_angle=angle)
    bx0, by0, bx1, by1 = _comp_pad_bbox(doc, comp)
    dx = target_cx - 0.5 * (bx0 + bx1)
    dy = target_cy - 0.5 * (by0 + by1)
    if abs(dx) > 0.2 or abs(dy) > 0.2:
        patcher.move_component(comp, round(comp.x + dx, 2), round(comp.y + dy, 2), new_angle=angle)
    bx0, by0, bx1, by1 = _comp_pad_bbox(doc, comp)
    return (round(0.5 * (bx0 + bx1), 1), round(0.5 * (by0 + by1), 1))


def _is_safe_pushable_passive(
    doc: PcbDocument,
    comp: ComponentPrimitive,
    protected_nets_upper: set[str],
) -> bool:
    """Return True ONLY for unlocked, non-RF, non-diff, non-HS-clock, non-SW 2-pin SMD 0402/0603/0805 passives."""
    if bool((comp.raw or {}).get("locked", False)):
        return False
    des = (comp.designator or "").strip().upper()
    if not re.match(r"^[RC]\d+", des):
        return False
    pads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    if len(pads) != 2 or any(p.layer_id == 12 for p in pads):
        return False
    pkg = f"{comp.attrs.get('Supplier Footprint', '')} {comp.attrs.get('Footprint', '')}".upper()
    if not any(k in pkg for k in ("0402", "0603", "0805")):
        return False
    for p in pads:
        nu = p.net_name.strip().upper()
        if not nu or is_ground_net_name(nu):
            continue
        if nu in protected_nets_upper:
            return False
        if any(tok in nu for tok in ("RF", "ANT", "XTAL", "OSC", "SW", "CLK", "USB", "DP", "DM", "CAN", "485")):
            return False
    return True


def _try_safe_passive_push_for_box(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    safe_board: Polygon,
    needed_bw: float,
    needed_bh: float,
    *,
    exclude_comp_ids: set[str],
    protected_nets_upper: set[str],
    dyn_hard: Polygon,
    anchor_center: tuple[float, float] | None = None,
    max_pushed: int = 3,
) -> tuple[float, float, list[dict[str, Any]], set[str]] | None:
    """Phase C (Crowded Boards): If Phase A/B hit SPACE_EXHAUSTED, check if nudging 1..3 unlocked non-critical
    0402/0603/0805 passives outward by 80..180 mil unlocks a guaranteed collision-free pocket (NEVER touches
    ICs, connectors, headers, RF/diff/clock/crystal parts, vias, or PROHIBIT keepouts!)."""
    bx0, by0, bx1, by1 = safe_board.bounds
    hx, hy = needed_bw / 2.0 + 18.0, needed_bh / 2.0 + 18.0
    x_lo, x_hi = bx0 + hx, bx1 - hx
    y_lo, y_hi = by0 + hy, by1 - hy
    if x_lo > x_hi or y_lo > y_hi:
        return None

    # Build immutable hard obstacle union (ICs, connectors, locked/RF parts, vias, PROHIBIT, dyn_hard)
    safe_passives: dict[str, tuple[ComponentPrimitive, Polygon]] = {}
    immut_geoms: list[Any] = []
    if not dyn_hard.is_empty:
        immut_geoms.append(dyn_hard)
    for v in doc.vias.values():
        immut_geoms.append(Point(v.center_x, v.center_y).buffer(v.via_diameter / 2.0 + 22.0))
    for reg in doc.regions.values():
        if reg.region_type == "PROHIBIT":
            rp = parse_complex_polygon(reg.path)
            if rp is not None and not rp.is_empty:
                immut_geoms.append(rp.buffer(20.0))

    comp_pad_map: dict[str, list[Any]] = {}
    for p in doc.pads.values():
        owner = next((c.id for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), "")
        if owner in exclude_comp_ids:
            continue
        comp_pad_map.setdefault(owner, []).append(p)

    mech_locked_des = {a.designator.strip().upper() for a in detect_mechanical_anchors(doc) if a.designator}
    for cid, c in doc.components.items():
        if cid in exclude_comp_ids:
            continue
        cpads = comp_pad_map.get(cid, [])
        if not cpads:
            continue
        cgeom = unary_union([pad_to_geometry(p).buffer(24.0) for p in cpads] + [shapely_box(*component_body_box(doc, c))])
        if (c.designator or "").strip().upper() not in mech_locked_des and _is_safe_pushable_passive(doc, c, protected_nets_upper):
            safe_passives[cid] = (c, cgeom)
        else:
            immut_geoms.append(cgeom)
    # Any orphan pads not owned by components are immutable
    for p in comp_pad_map.get("", []):
        immut_geoms.append(pad_to_geometry(p).buffer(24.0))

    if not safe_passives:
        return None
    immut_u = unary_union(immut_geoms) if immut_geoms else Polygon()

    step = 40.0
    xs = [round(x_lo + i * step, 1) for i in range(int((x_hi - x_lo) / step) + 1)]
    ys = [round(y_lo + j * step, 1) for j in range(int((y_hi - y_lo) / step) + 1)]
    cands = [(cx, cy) for cy in ys for cx in xs]
    if anchor_center is not None:
        cands.sort(key=lambda xy: math.hypot(xy[0] - anchor_center[0], xy[1] - anchor_center[1]))

    for cx, cy in cands:
        cbox = shapely_box(cx - hx, cy - hy, cx + hx, cy + hy)
        if not safe_board.contains(cbox):
            continue
        if not immut_u.is_empty and cbox.intersects(immut_u):
            continue
        blockers = [cid for cid, (_, pg) in safe_passives.items() if cbox.intersects(pg)]
        if not blockers or len(blockers) > max_pushed:
            continue

        # Try relocating every blocking passive outward into a guaranteed collision-free spot!
        other_passives_u = unary_union([pg for cid, (_, pg) in safe_passives.items() if cid not in blockers]) if len(safe_passives) > len(blockers) else Polygon()
        base_block = unary_union([g for g in (immut_u, other_passives_u, cbox.buffer(8.0)) if not g.is_empty])
        planned_moves: list[tuple[ComponentPrimitive, float, float, Polygon]] = []
        ok_all = True
        for b_cid in blockers:
            bc, _ = safe_passives[b_cid]
            bb0, bb1, bb2, bb3 = _comp_pad_bbox(doc, bc)
            pbw, pbh = max(40.0, bb2 - bb0), max(25.0, bb3 - bb1)
            dir_x = bc.x - cx
            dir_y = bc.y - cy
            base_ang = math.degrees(math.atan2(dir_y, dir_x)) if math.hypot(dir_x, dir_y) > 1.0 else 0.0
            found_mv: tuple[float, float, Polygon] | None = None
            cur_blk = unary_union([base_block] + [pm[3] for pm in planned_moves]) if planned_moves else base_block
            for dist in (80.0, 110.0, 145.0, 180.0):
                for d_ang in (0.0, 35.0, -35.0, 75.0, -75.0, 120.0, -120.0, 180.0):
                    rad = math.radians(base_ang + d_ang)
                    nx = round(bc.x + dist * math.cos(rad), 1)
                    ny = round(bc.y + dist * math.sin(rad), 1)
                    pbox = shapely_box(nx - pbw / 2.0 - 22.0, ny - pbh / 2.0 - 22.0, nx + pbw / 2.0 + 22.0, ny + pbh / 2.0 + 22.0)
                    if not safe_board.contains(pbox):
                        continue
                    if not cur_blk.is_empty and pbox.intersects(cur_blk):
                        continue
                    found_mv = (nx, ny, pbox)
                    break
                if found_mv is not None:
                    break
            if found_mv is None:
                ok_all = False
                break
            planned_moves.append((bc, found_mv[0], found_mv[1], found_mv[2]))

        if ok_all and planned_moves:
            pushed_records: list[dict[str, Any]] = []
            affected_nets: set[str] = set()
            for bc, nx, ny, _ in planned_moves:
                old_xy = [round(bc.x, 1), round(bc.y, 1)]
                for p in doc.pads.values():
                    if pad_belongs_to_comp_id(p.id, bc.id) and p.net_name and not is_ground_net_name(p.net_name):
                        affected_nets.add(p.net_name)
                _move_component_centered(doc, patcher, bc, nx, ny, angle=bc.angle)
                pushed_records.append(
                    {
                        "designator": bc.designator or bc.id,
                        "from": old_xy,
                        "to": [nx, ny],
                        "reason": "crowded_board_safe_passive_push",
                    }
                )
            # Clear old tracks on affected nets so A* cleanly reroutes them after subcircuit placement
            for lid, ln in list(doc.lines.items()):
                if ln.net_name in affected_nets:
                    patcher.delete_line(lid)
                    doc.lines.pop(lid, None)
            return (cx, cy, pushed_records, affected_nets)

    return None


def _find_cluster_site(
    doc: PcbDocument,
    bpoly: Polygon | None,
    comp_specs: list[dict[str, Any]],
    *,
    placement_hint: str = "auto",
    anchor_target_xy: tuple[float, float] | None = None,
    exclude_comp_ids: set[str] | None = None,
    comp_wh_overrides: list[tuple[float, float]] | None = None,
    patcher: SafeEpcb2Patcher | None = None,
    allow_passive_push: bool = True,
    pushed_out: list[dict[str, Any]] | None = None,
    pushed_nets_out: set[str] | None = None,
    mating_spec: dict[str, Any] | None = None,
    forbid_board_overhang: bool = False,
    mating_blockers_out: list[str] | None = None,
) -> list[tuple[float, float, float]] | None:
    """Find guaranteed collision-free absolute `(x, y, angle)` placements for every component in ANY sub-circuit.

    Phase A: tidy rigid cluster block;
    Phase B: dense-board flexible pocket-by-pocket placement (anchor largest first, tuck passives nearby);
    Phase C: if still blocked ONLY by 1..3 unlocked non-RF/non-diff/non-clock 0402/0603/0805 passives,
             safely push them 80..180 mil outward and mark their nets for 45° A* rerouting!
    """
    safe_board = bpoly.buffer(-42.0) if (bpoly is not None and not bpoly.is_empty) else shapely_box(40.0, 40.0, 1560.0, 960.0)
    bx0, by0, bx1, by1 = safe_board.bounds
    excl = exclude_comp_ids or set()

    def _build_hard_soft() -> tuple[Polygon, Polygon]:
        hg = [
            pad_to_geometry(p).buffer(24.0)
            for p in doc.pads.values()
            if not any(pad_belongs_to_comp_id(p.id, eid) for eid in excl)
        ]
        hg += [Point(v.center_x, v.center_y).buffer(v.via_diameter / 2.0 + 22.0) for v in doc.vias.values()]
        hg += [shapely_box(*component_body_box(doc, c)) for c in doc.components.values() if c.id not in excl and c.layer_id != 2]
        for reg in doc.regions.values():
            if reg.region_type == "PROHIBIT":
                rp = parse_complex_polygon(reg.path)
                if rp is not None and not rp.is_empty:
                    hg.append(rp.buffer(20.0))
        hu = unary_union(hg) if hg else Polygon()
        sg = [line_to_geometry(l).buffer(14.0) for l in doc.lines.values() if l.layer_id == 1]
        su = unary_union([hu] + sg) if sg else hu
        return hu, su

    hard_u, soft_u = _build_hard_soft()
    hint = (placement_hint or "auto").strip().lower()

    # Phase A: Rigid cluster block (skipped if real LCSC footprint overrides differ wildly from parametric)
    if comp_wh_overrides is None:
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
                    placed_cand = [(round(cx + dx, 1), round(cy + dy, 1), ang) for dx, dy, ang in offsets]
                    if mating_spec is not None:
                        hdr_idx = max(range(len(comp_specs)), key=lambda k: len(comp_specs[k].get("pins") or {}))
                        hx0, hy0, hang0 = placed_cand[hdr_idx]
                        ok_3d, best_3d_ang, blk_3d, _ = evaluate_candidate_mating_placement(
                            doc, hx0, hy0, hang0, 1, mating_spec,
                            test_orientations=False, forbid_board_overhang=forbid_board_overhang, exclude_comp_ids=excl,
                        )
                        if not ok_3d:
                            if mating_blockers_out is not None and not mating_blockers_out:
                                mating_blockers_out.extend(blk_3d)
                            continue
                        placed_cand[hdr_idx] = (hx0, hy0, best_3d_ang)
                    return placed_cand

    # Phase B: Flexible pocket-by-pocket placement (anchor largest component first, tuck passives around it!)
    def _comp_wh(idx_c: int, cs: dict[str, Any], ang: float) -> tuple[float, float]:
        if comp_wh_overrides is not None and idx_c < len(comp_wh_overrides):
            bw, bh = comp_wh_overrides[idx_c]
        else:
            pkg = str(cs.get("package") or "0603")
            _, (bw, bh) = SafeEpcb2Patcher._standard_ic_pad_layout(pkg, max(2, len(cs.get("pins") or {})))
        return (bh, bw) if int(round(ang)) % 180 == 90 else (bw, bh)

    order = sorted(
        range(len(comp_specs)),
        key=lambda i: -(_comp_wh(i, comp_specs[i], 0.0)[0] * _comp_wh(i, comp_specs[i], 0.0)[1]),
    )
    placed_map: dict[int, tuple[float, float, float]] = {}
    dyn_hard = Polygon()
    anchor_center: tuple[float, float] | None = anchor_target_xy
    protected_nets_u: set[str] | None = None

    for idx_i in order:
        cs = comp_specs[idx_i]
        explicit_ang = cs.get("angle")
        is_mating_anchor = (mating_spec is not None and idx_i == order[0])
        ang_tries = [float(explicit_ang)] if explicit_ang is not None else ([0.0, 90.0, 180.0, 270.0] if is_mating_anchor else [0.0, 90.0])
        found_one: tuple[float, float, float, Polygon] | None = None

        for obs_base in (soft_u, hard_u):
            cur_obs = unary_union([obs_base, dyn_hard]) if not dyn_hard.is_empty else obs_base
            for ang in ang_tries:
                bw, bh = _comp_wh(idx_i, cs, ang)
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
                    if is_mating_anchor:
                        ok_3d, _, blk_3d, _ = evaluate_candidate_mating_placement(
                            doc, cx, cy, ang, 1, mating_spec,
                            test_orientations=False, forbid_board_overhang=forbid_board_overhang, exclude_comp_ids=excl,
                        )
                        if not ok_3d:
                            if mating_blockers_out is not None and (not mating_blockers_out or len(blk_3d) < len(mating_blockers_out)):
                                mating_blockers_out[:] = blk_3d
                            continue
                    found_one = (cx, cy, ang, shapely_box(cx - bw / 2.0 - 26.0, cy - bh / 2.0 - 26.0, cx + bw / 2.0 + 26.0, cy + bh / 2.0 + 26.0))
                    break
                if found_one is not None:
                    break
            if found_one is not None:
                break

        # Phase C: Limited safe unlocked-passive push if Phase A & B found zero open pockets!
        if found_one is None and allow_passive_push and patcher is not None:
            if protected_nets_u is None:
                cset_p = extract_board_constraints(doc)
                protected_nets_u = cset_p.diff_net_names_upper() | {h.upper() for h in cset_p.high_speed_nets}
            for ang in ang_tries:
                bw, bh = _comp_wh(idx_i, cs, ang)
                push_hit = _try_safe_passive_push_for_box(
                    doc,
                    patcher,
                    safe_board,
                    bw,
                    bh,
                    exclude_comp_ids=excl,
                    protected_nets_upper=protected_nets_u,
                    dyn_hard=dyn_hard,
                    anchor_center=anchor_center,
                )
                if push_hit is not None:
                    px_c, py_c, p_recs, p_nets = push_hit
                    if pushed_out is not None:
                        pushed_out.extend(p_recs)
                    if pushed_nets_out is not None:
                        pushed_nets_out.update(p_nets)
                    hard_u, soft_u = _build_hard_soft()
                    found_one = (px_c, py_c, ang, shapely_box(px_c - bw / 2.0 - 26.0, py_c - bh / 2.0 - 26.0, px_c + bw / 2.0 + 26.0, py_c + bh / 2.0 + 26.0))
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


def _execute_modular_fanout_actions(
    project_path: str | Path, output_dir: str | Path, actions: list[dict[str, Any]], *, confirmed: bool, validate: bool
) -> dict[str, Any]:
    """Schematic-first modular fanout lane (B5): preview when unconfirmed; otherwise write into an isolated copy."""
    from .sch_fanout_builder import build_modular_fanout_schematic

    modules = [m for a in actions for m in (a.get("modules") or []) if isinstance(m, dict)]
    n_comp = sum(len(m.get("components") or []) for m in modules)
    if confirmed is not True:
        return {
            "ok": True, "status": "CONFIRMATION_REQUIRED", "applied": False, "needs_confirmation": True,
            "mode": "modular_fanout_schematic", "planned_module_count": len(modules), "planned_component_count": n_comp,
            "message": f"已规划 {len(modules)} 个功能模块 / {n_comp} 个器件的模块化原理图建图（只读预演，未改文件），确认后请传入 confirmed=True。",
        }
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    src = Path(project_path) if str(project_path or "").strip() else None
    if src is not None and src.exists():
        sfx = src.suffix.lower() if src.is_file() else ""
        if src.is_file() and sfx in (".epro2", ".epru", ".esch2"):
            patched = out_root / "patched_project"
            if patched.exists():
                shutil.rmtree(patched)
            patched.mkdir(parents=True, exist_ok=True)
            res = build_modular_fanout_schematic(
                modules, project_path=src, output_dir=patched,
                project_name=src.stem, run_electrical_audit=True, run_lceda_format_validate=validate,
            )
            res["patched_project"] = str(patched)
        else:
            src_dir = src if src.is_dir() else (src.parent.parent if src.parent.name.lower() in ("pcb", "sch") else src.parent)
            patched = out_root / "patched_project"
            if patched.resolve().is_relative_to(src_dir.resolve()):
                raise ValueError(f"output_dir ({patched}) cannot reside inside source project directory ({src_dir}).")
            if patched.exists():
                shutil.rmtree(patched)
            shutil.copytree(src_dir, patched)
            target_esch = next(iter(sorted(patched.rglob("*.esch2"))), None)
            res = build_modular_fanout_schematic(
                modules, project_path=(target_esch if target_esch else None),
                output_dir=(target_esch.parent if target_esch else patched),
                run_electrical_audit=True, run_lceda_format_validate=validate,
            )
            res["patched_project"] = str(patched)
    else:
        res = build_modular_fanout_schematic(modules, output_dir=out_root, run_electrical_audit=True, run_lceda_format_validate=validate)
    return {"status": "APPLIED" if res.get("ok") else "NOT_APPLIED", "applied": bool(res.get("ok")),
            "needs_confirmation": False, "mode": "modular_fanout_schematic", **res}


def _is_modular_fanout_action(act: dict[str, Any]) -> bool:
    atype = str(act.get("type") or act.get("action") or "").strip().lower()
    lstyle = str(act.get("layout_style") or "").strip().lower()
    return atype == "modular_fanout_schematic" or (
        atype == "add_subcircuit" and lstyle == "modular_fanout" and isinstance(act.get("modules"), list)
    )


def execute_interface_expansion(
    project_path: str | Path,
    output_dir: str | Path = "output/interface_expansion",
    *,
    actions: list[dict[str, Any]],
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated executor for universal `add_subcircuit`, inline ESD/TVS, CAN/RS485,
    and approved surgeries — closed by the global 81-rule + native DRC self-healing gate.

    v4.5: actions of type `modular_fanout_schematic` (or `add_subcircuit` with `layout_style="modular_fanout"`)
    build a schematic-first Chinese function-frame sheet with outward pin-stub fanout and electrical sign-off.
    """
    if actions and all(_is_modular_fanout_action(a) for a in actions):
        return _execute_modular_fanout_actions(project_path, output_dir, actions, confirmed=confirmed, validate=validate_erc_drc)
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
    before_doc = parse_epcb2(epcb2)
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    proj_root = epcb2.parent.parent if epcb2.parent.name.lower() == "pcb" else epcb2.parent
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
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
    all_pushed_passives: list[dict[str, Any]] = []

    # ---- Optional Single-Source-of-Truth Live LCSC SCH -> importChanges -> PCB Sync ----
    # When EasyEDA Pro is installed and all requested actions are `add_subcircuit`/`expand_bus_interface`
    # with valid LCSC IDs on a linked `.eprj3`, pull 100% REAL LCSC symbols & footprints (QFN/SD/headers/0603)
    # via Schematic -> importChanges so native ERC=0 AND native DRC Netlist Error=0!
    live_sync_used = False
    live_erc_summary: dict[str, Any] | None = None
    imported_by_des: dict[str, ComponentPrimitive] = {}
    preplanned_live_groups: list[dict[str, Any]] = []
    src_eprj3_list = sorted(proj_root.glob("*.eprj3"))

    def _expand_actions_list(raw_acts: list[dict[str, Any]]) -> list[tuple[str, bool, str, dict[str, Any]]]:
        out_l: list[tuple[str, bool, str, dict[str, Any]]] = []
        for a_r in raw_acts:
            a_d = dict(a_r)
            at = str(a_d.get("type") or a_d.get("action") or "").strip().lower()
            is_bs = at == "expand_bus_interface"
            b_orig = str(a_d.get("bus") or "CAN").strip().upper() if is_bs else ""
            if is_bs:
                txn = str(a_d.get("tx_net") or ("CAN_TX" if b_orig == "CAN" else "UART_TX")).strip()
                rxn = str(a_d.get("rx_net") or ("CAN_RX" if b_orig == "CAN" else "UART_RX")).strip()
                a_d = _build_bus_subcircuit_spec(b_orig, txn, rxn)
                at = "add_subcircuit"
            elif at in ("virtual_gnd_dummy_load", "power_input_protection"):
                from .dfm_thermal_fixer import build_analog_quick_patch_subcircuit

                macro_kw = {k: v for k, v in a_d.items() if k not in ("type", "action")}
                a_d = build_analog_quick_patch_subcircuit(at, **macro_kw)
                at = "add_subcircuit"
            out_l.append((at, is_bs, b_orig, a_d))
        return out_l

    expanded_actions = _expand_actions_list(actions)
    can_try_live_lcsc = (
        validate_erc_drc
        and detect_lceda_executable() is not None
        and bool(src_eprj3_list)
        and bool(expanded_actions)
        and all(at == "add_subcircuit" for at, _, _, _ in expanded_actions)
    )
    if can_try_live_lcsc:
        pre_alloc_des: set[str] = set()
        pre_used_pins: set[str] = set()
        pre_sch_comps: list[dict[str, Any]] = []
        pre_attach_pins: list[dict[str, Any]] = []
        pre_ok = True
        for _, is_bs, b_orig, act_d in expanded_actions:
            sub_nm = str(act_d.get("name") or "SUBCIRCUIT").strip()
            cspecs = [_normalize_comp_spec(c) for c in (act_d.get("components") or [])]
            if not cspecs or any(not str(c.get("lcsc_id") or "").strip() for c in cspecs):
                pre_ok = False
                break
            preqs = list(act_d.get("mcu_pin_requests") or [])
            mcu_h = str(act_d.get("mcu_designator") or "").strip() or None
            nalias: dict[str, str] = {}
            lallocs: list[dict[str, Any]] = []
            apts: list[tuple[float, float]] = []
            if preqs:
                mcid, mdes = _resolve_mcu_component(doc, mcu_hint=mcu_h)
                if not mcid or not mdes:
                    pre_ok = False
                    break
                _, ipool, _ = find_safe_idle_gpios(doc, mcid, excluded_pins=pre_used_pins)
                tpool = _find_breakout_header_tap_gpios(doc, mcid, excluded_pins=pre_used_pins)
                em_nets = {
                    p.net_name.strip().upper(): (p.net_name.strip(), str(p.num), (p.center_x, p.center_y))
                    for p in doc.pads.values()
                    if pad_belongs_to_comp_id(p.id, mcid) and p.net_name and p.net_name.strip()
                }
                for req in preqs:
                    rnet = str(req.get("net") or "").strip()
                    if not rnet:
                        continue
                    allow_t = bool(req.get("allow_header_tap", True))
                    if rnet.upper() in em_nets:
                        en, epn, exy = em_nets[rnet.upper()]
                        nalias[rnet] = en
                        apts.append(exy)
                        lallocs.append({"logical_net": rnet, "actual_net": en, "mcu": mdes, "pin": epn, "pin_name": en, "gpio_number": extract_gpio_number(en), "mode": "existing_bus"})
                    elif ipool:
                        cand = ipool.pop(0)
                        pre_used_pins.add(cand.pin_number)
                        pre_attach_pins.append({"mcu_designator": mdes, "pin": cand.pin_number, "net": rnet})
                        if cand.pcb_pad_xy:
                            apts.append(cand.pcb_pad_xy)
                        lallocs.append({"logical_net": rnet, "actual_net": rnet, "mcu": mdes, "pin": cand.pin_number, "pin_name": cand.pin_name, "gpio_number": cand.gpio_number, "mode": "idle_pin"})
                    elif allow_t and tpool:
                        tc = tpool.pop(0)
                        pre_used_pins.add(tc["pin_number"])
                        nalias[rnet] = tc["existing_net"]
                        if tc["pcb_pad_xy"]:
                            apts.append(tc["pcb_pad_xy"])
                        lallocs.append({"logical_net": rnet, "actual_net": tc["existing_net"], "mcu": mdes, "pin": tc["pin_number"], "pin_name": tc["pin_name"], "gpio_number": tc["gpio_number"], "mode": "breakout_header_tap"})
                    else:
                        pre_ok = False
                        break
            if not pre_ok:
                break
            g_des_list: list[str] = []
            g_sig_nets: list[str] = []
            seen_gn: set[str] = set()
            for cs in cspecs:
                des = _next_des(doc, str(cs.get("prefix") or "R"), pre_alloc_des)
                raw_p = {str(k): str(v) for k, v in (cs.get("pins") or {}).items()}
                res_p = {k: _subst_net_token(v, rails, nalias) for k, v in raw_p.items()}
                for rn in res_p.values():
                    if rn and not is_ground_net_name(rn) and rn not in seen_gn:
                        seen_gn.add(rn)
                        g_sig_nets.append(rn)
                pre_sch_comps.append(
                    {
                        "designator": des,
                        "lcsc_id": str(cs.get("lcsc_id") or "").strip(),
                        "value": str(cs.get("value") or "").strip(),
                        "voltage_rating": str(cs.get("voltage_rating") or "").strip(),
                        "package": str(cs.get("package") or "0603").strip(),
                        "mpn": str(cs.get("mpn") or "").strip(),
                        "part_class": str(cs.get("part_class") or "Extended Part").strip(),
                        "group_name": sub_nm,
                        "pins": res_p,
                    }
                )
                g_des_list.append(des)
            preplanned_live_groups.append(
                {
                    "sub_name": sub_nm,
                    "is_bus_shortcut": is_bs,
                    "bus_name_orig": b_orig,
                    "placement_hint": str(act_d.get("placement_hint") or "auto").strip().lower(),
                    "comp_specs": cspecs,
                    "designators": g_des_list,
                    "local_allocs": lallocs,
                    "anchor_pts": apts,
                    "signal_nets": g_sig_nets,
                    "mating_spec": infer_mating_spec_from_subcircuit(act_d),
                    "forbid_board_overhang": bool(act_d.get("forbid_board_overhang", False)),
                }
            )

        if pre_ok and pre_sch_comps:
            stage_dir = out_root / "_sch_sync_stage"
            if stage_dir.exists():
                shutil.rmtree(stage_dir)
            shutil.copytree(proj_root, stage_dir)
            stage_eprj3 = next(stage_dir.glob("*.eprj3"), None)
            if stage_eprj3 is not None:
                try:
                    sync_res = LcedaCli().sync_subcircuit_via_schematic(
                        stage_eprj3,
                        add_components=pre_sch_comps,
                        attach_mcu_pins=pre_attach_pins,
                        headless=True,
                    )
                except Exception:
                    sync_res = {"ok": False}
                if sync_res.get("ok"):
                    stage_pcb = next(stage_dir.rglob("*.epcb2"), None)
                    if stage_pcb is not None:
                        doc = parse_epcb2(stage_pcb)
                        patcher = SafeEpcb2Patcher(doc)
                        sch_patcher = None  # Schematic already saved by official EasyEDA Pro API!
                        bpoly = _board_bounds_polygon(doc)
                        live_sync_used = True
                        live_erc_summary = sync_res.get("erc")
                        meta_by_des = {str(m.get("designator") or "").upper(): m for m in (sync_res.get("placed_meta") or [])}
                        for c in doc.components.values():
                            du = (c.designator or "").strip().upper()
                            if du in meta_by_des:
                                imported_by_des[du] = c
                        # Replace preplanned BOM metadata with exact live LCSC attributes
                        for pg in preplanned_live_groups:
                            pg["live_meta_by_des"] = meta_by_des
                if not live_sync_used and stage_dir.exists():
                    shutil.rmtree(stage_dir, ignore_errors=True)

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

    if live_sync_used:
        all_imported_cids = {c.id for c in imported_by_des.values()}
        placed_live_cids: set[str] = set()
        for pg in preplanned_live_groups:
            sub_name = pg["sub_name"]
            is_bus_shortcut = pg["is_bus_shortcut"]
            bus_name_orig = pg["bus_name_orig"]
            comp_specs = pg["comp_specs"]
            des_list = pg["designators"]
            local_allocs = pg["local_allocs"]
            anchor_pts = pg["anchor_pts"]
            new_signal_nets = list(pg["signal_nets"])
            meta_by_des = pg.get("live_meta_by_des") or {}

            grp_comps = [imported_by_des.get(d.upper()) for d in des_list]
            if any(c is None for c in grp_comps):
                action_logs.append({"type": "add_subcircuit", "name": sub_name, "ok": False, "error": "部分立创封装未能从原理图导入 PCB"})
                continue
            real_whs: list[tuple[float, float]] = []
            for c_imp in grp_comps:
                assert c_imp is not None
                b0, b1, b2, b3 = _comp_pad_bbox(doc, c_imp)
                # Placement centers the PAD bbox, so grow it symmetrically until it also covers the part body
                bcx, bcy = 0.5 * (b0 + b2), 0.5 * (b1 + b3)
                s0, s1, s2, s3 = component_body_box(doc, c_imp)
                real_whs.append((max(35.0, round(2 * max(bcx - s0, s2 - bcx), 1)), max(25.0, round(2 * max(bcy - s1, s3 - bcy), 1))))

            if not anchor_pts:
                sub_nets_u = {
                    str(n).strip().upper()
                    for n in new_signal_nets
                    if str(n).strip() and not is_ground_net_name(str(n))
                }
                anchor_pts = [
                    (p.center_x, p.center_y)
                    for p in doc.pads.values()
                    if (p.net_name or "").strip().upper() in sub_nets_u
                    and not any(pad_belongs_to_comp_id(p.id, cid) for cid in all_imported_cids)
                ]
            anchor_xy = (
                (sum(p[0] for p in anchor_pts) / len(anchor_pts), sum(p[1] for p in anchor_pts) / len(anchor_pts))
                if anchor_pts
                else None
            )
            grp_pushed: list[dict[str, Any]] = []
            grp_pushed_nets: set[str] = set()
            mating_blk_live: list[str] = []
            unplaced_cids = all_imported_cids - placed_live_cids
            placements = _find_cluster_site(
                doc,
                bpoly,
                comp_specs,
                placement_hint=pg["placement_hint"],
                anchor_target_xy=anchor_xy,
                exclude_comp_ids=unplaced_cids,
                comp_wh_overrides=real_whs,
                patcher=patcher,
                allow_passive_push=True,
                pushed_out=grp_pushed,
                pushed_nets_out=grp_pushed_nets,
                mating_spec=pg.get("mating_spec"),
                forbid_board_overhang=bool(pg.get("forbid_board_overhang", False)),
                mating_blockers_out=mating_blk_live,
            )
            if placements is None:
                big = max(((w, h, d, cs.get("lcsc_id")) for (w, h), d, cs in zip(real_whs, des_list, comp_specs)), key=lambda t: t[0] * t[1])
                st_code = "MCAD_3D_OVERHANG_BLOCKED" if mating_blk_live else "SPACE_EXHAUSTED"
                ov_msg = f"（3D 插接悬挑干涉阻挡: {', '.join(mating_blk_live[:6])}）" if mating_blk_live else ""
                action_logs.append({"type": "add_subcircuit", "name": sub_name, "ok": False, "status": st_code, "mating_3d_blockers": mating_blk_live, "error": f"板面无足够无障碍空位放置子电路 {sub_name}{ov_msg}（含 {len(comp_specs)} 颗真实立创封装器件，最大 {big[2]} {big[3]} 焊盘外框 {big[0]:.0f}×{big[1]:.0f} mil）"})
                continue
            pin_allocations.extend(local_allocs)
            all_pushed_passives.extend(grp_pushed)

            placed_comps: list[dict[str, Any]] = []
            new_comp_ids: list[str] = []
            for idx_c, cs in enumerate(comp_specs):
                c_imp = grp_comps[idx_c]
                assert c_imp is not None
                px, py, ang = placements[idx_c]
                cx_a, cy_a = _move_component_centered(doc, patcher, c_imp, px, py, angle=ang)
                placed_live_cids.add(c_imp.id)
                new_comp_ids.append(c_imp.id)
                des = des_list[idx_c]
                lm = meta_by_des.get(des.upper()) or {}
                role = str(cs.get("role") or "passive")
                val = str(lm.get("value") or cs.get("value") or "")
                pkg = str(lm.get("package") or cs.get("package") or "")
                lcsc = str(lm.get("lcsc_id") or cs.get("lcsc_id") or "")
                mpn = str(lm.get("mpn") or cs.get("mpn") or val)
                pclass = str(lm.get("part_class") or cs.get("part_class") or "Extended Part")
                placed_comps.append({"role": role, "designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "x": cx_a, "y": cy_a, "real_lcsc_footprint": True})
                added_bom.append({"designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "part_class": pclass, "mpn": mpn})

            for p in list(doc.pads.values()):
                if is_ground_net_name(p.net_name) and p.layer_id in (1, 2) and any(pad_belongs_to_comp_id(p.id, cid) for cid in new_comp_ids):
                    _ground_new_pad((p.center_x, p.center_y))

            # Include any nets affected by Phase C safe passive push so they are cleanly rerouted!
            for pn_p in sorted(grp_pushed_nets):
                if pn_p not in new_signal_nets:
                    new_signal_nets.append(pn_p)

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
                is_pwr = snet.upper() in {v.upper() for k, v in rails.items() if k != "GND"}
                w_tries = (10.0, 8.0) if is_pwr else (8.0, 6.5)
                new_p = [p for p in net_pads if any(pad_belongs_to_comp_id(p.id, cid) for cid in new_comp_ids)]
                old_p = [p for p in net_pads if p not in new_p]
                ok_n = False
                if old_p and new_p and snet not in grp_pushed_nets:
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
                                snet, (np_i.center_x, np_i.center_y), 1 if np_i.layer_id in (1, 12) else 2,
                                (nearest.center_x, nearest.center_y), 1 if nearest.layer_id in (1, 12) else 2,
                                trace_width_mil=w_t, high_speed=False, allow_vias=True, max_expansions=90000,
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

            entry_l: dict[str, Any] = {
                "type": "expand_bus_interface" if is_bus_shortcut else "add_subcircuit",
                "name": sub_name,
                "ok": (all(d["routed"] for d in dp_results) and all(net_route_status.values())) if (dp_results or net_route_status) else True,
                "real_lcsc_sync": True,
                "components_placed": placed_comps,
                "mcu_pin_allocations": local_allocs,
                "pushed_passives": grp_pushed,
                "routed_nets": net_route_status,
                "diff_pairs_routed": dp_results,
            }
            if is_bus_shortcut:
                entry_l["bus"] = bus_name_orig
                entry_l["transceiver"] = next((c["designator"] for c in placed_comps if c["role"] == "ic"), "")
                entry_l["termination_res"] = next((c["designator"] for c in placed_comps if c["role"] == "resistor"), "")
                entry_l["connector"] = next((c["designator"] for c in placed_comps if c["role"] == "connector"), "")
                entry_l["constraint_discovered_zdiff_ohm"] = discovered_zdiff
            action_logs.append(entry_l)

    batch_frame_rects: list[tuple[float, float, float, float]] = []
    for act_raw in ([] if live_sync_used else actions):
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
        elif atype in ("virtual_gnd_dummy_load", "power_input_protection"):
            from .dfm_thermal_fixer import build_analog_quick_patch_subcircuit

            macro_kw = {k: v for k, v in act.items() if k not in ("type", "action")}
            act = build_analog_quick_patch_subcircuit(atype, **macro_kw)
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
                        if pad_belongs_to_comp_id(p.id, mcu_cid) and p.net_name and p.net_name.strip()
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
                                except (AttributeError, KeyError, ValueError, TypeError, RuntimeError) as exc:
                                    msg_w = f"Schematic wire attach skipped on {mcu_des} pin {cand.pin_number} ({req_net}): {type(exc).__name__}: {exc}"
                                    logging.getLogger(__name__).warning("%s", msg_w)
                                    action_logs.append({"type": "sch_wire_warning", "ok": True, "warning": msg_w})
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
            if not anchor_pts:
                sub_nets_u = {
                    _subst_net_token(str(v), rails, net_alias_map).strip().upper()
                    for cs in comp_specs
                    for v in (cs.get("pins") or {}).values()
                    if str(v).strip() and not is_ground_net_name(_subst_net_token(str(v), rails, net_alias_map))
                }
                anchor_pts.extend(
                    (p.center_x, p.center_y)
                    for p in doc.pads.values()
                    if (p.net_name or "").strip().upper() in sub_nets_u
                )
            anchor_xy = (
                (sum(p[0] for p in anchor_pts) / len(anchor_pts), sum(p[1] for p in anchor_pts) / len(anchor_pts))
                if anchor_pts
                else None
            )
            grp_pushed_off: list[dict[str, Any]] = []
            grp_pushed_nets_off: set[str] = set()
            mating_spec_off = infer_mating_spec_from_subcircuit(act)
            mating_blk_off: list[str] = []
            placements = _find_cluster_site(
                doc,
                bpoly,
                comp_specs,
                placement_hint=placement_hint,
                anchor_target_xy=anchor_xy,
                patcher=patcher,
                allow_passive_push=True,
                pushed_out=grp_pushed_off,
                pushed_nets_out=grp_pushed_nets_off,
                mating_spec=mating_spec_off,
                forbid_board_overhang=bool(act.get("forbid_board_overhang", False)),
                mating_blockers_out=mating_blk_off,
            )
            if placements is None:
                st_code = "MCAD_3D_OVERHANG_BLOCKED" if mating_blk_off else "SPACE_EXHAUSTED"
                ov_msg = f"（3D 插接悬挑干涉阻挡: {', '.join(mating_blk_off[:6])}）" if mating_blk_off else ""
                action_logs.append({"type": atype, "name": sub_name, "ok": False, "status": st_code, "mating_3d_blockers": mating_blk_off, "error": f"板面无足够无障碍空位放置子电路 {sub_name}{ov_msg}（含 {len(comp_specs)} 颗器件）"})
                continue
            pin_allocations.extend(local_allocs)
            all_pushed_passives.extend(grp_pushed_off)

            # 3) Place ALL components into PCB + SCH (with footprint/device UUID + Chinese functional frame) + BOM!
            placed_comps: list[dict[str, Any]] = []
            new_comp_ids: list[str] = []
            new_signal_nets: list[str] = []
            seen_nets_sub: set[str] = set()
            sch_pending_sub: list[dict[str, Any]] = []

            for idx_c, cs in enumerate(comp_specs):
                role = str(cs.get("role") or "passive").strip().lower()
                prefix = str(cs.get("prefix") or ("U" if role == "ic" else "J" if role == "connector" else "LED" if role == "led" else "C" if role == "capacitor" else "R")).strip()
                val = str(cs.get("value") or "").strip()
                pkg = str(cs.get("package") or "0603").strip()
                lcsc = str(cs.get("lcsc_id") or "").strip()
                mpn = str(cs.get("mpn") or val or prefix).strip()
                mfr = str(cs.get("manufacturer") or "").strip()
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
                pre_uid = sch_patcher._alloc_unique_id(None) if sch_patcher is not None else ""

                is_simple_2p_passive = (
                    role in ("resistor", "capacitor", "inductor", "ferrite_bead", "fb", "led", "diode", "zener")
                    and len(resolved_pins) == 2
                    and any(k in pkg.upper() for k in ("0402", "0603", "0805", "1206"))
                )
                if is_simple_2p_passive:
                    p_keys = sorted(resolved_pins.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
                    na, nb = resolved_pins[p_keys[0]], resolved_pins[p_keys[1]]
                    res_p = patcher.add_passive_component_pcb(
                        designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                        x=px, y=py, net_a=na, net_b=nb, voltage_rating=v_rat,
                        unique_id=pre_uid, angle=ang, manufacturer=mfr, polarity_role=role, role=role,
                    )
                    sch_pin_map = {"1": na, "2": nb}
                else:
                    res_p = patcher.add_ic_component_pcb(
                        designator=des, value=val, package=pkg, lcsc_id=lcsc, mpn=mpn,
                        x=px, y=py, pin_nets=resolved_pins, unique_id=pre_uid, angle=ang, manufacturer=mfr,
                    )
                    sch_pin_map = dict(resolved_pins)
                if sch_patcher is not None:
                    sch_pending_sub.append(
                        {
                            "designator": des,
                            "cspec": {
                                **cs,
                                "role": role,
                                "value": val,
                                "package": pkg,
                                "lcsc_id": lcsc,
                                "mpn": mpn,
                                "manufacturer": mfr,
                                "voltage_rating": v_rat,
                                "pin_names": pin_names,
                            },
                            "pin_nets": sch_pin_map,
                            "unique_id": res_p["unique_id"],
                            "footprint_uuid": res_p.get("footprint_uuid"),
                            "footprint_lines": res_p.get("footprint_lines"),
                            "device_uuid": res_p.get("device_uuid"),
                        }
                    )
                new_comp_ids.append(res_p["component_id"])
                placed_comps.append({"role": role, "designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "x": px, "y": py})
                added_bom.append({"designator": des, "value": val, "package": pkg, "lcsc_id": lcsc, "part_class": pclass, "mpn": mpn})
            if sch_patcher is not None and sch_pending_sub:
                from .sch_functional_frames import frame_original_core_circuit, synthesize_functional_sch_block
                from .sch_symbol_art import sync_unnamed_pcb_anon_sch_wires

                frame_original_core_circuit(sch_patcher)
                sync_unnamed_pcb_anon_sch_wires(doc, sch_patcher)
                for rn_sub in new_signal_nets:
                    core_pairs_rn = [
                        (owner.designator.strip(), str(p_o.num).strip())
                        for p_o in doc.pads.values()
                        if (p_o.net_name or "").strip().upper() == rn_sub.strip().upper()
                        for owner in [next((c for c in doc.components.values() if pad_belongs_to_comp_id(p_o.id, c.id)), None)]
                        if owner is not None and owner.designator and owner.id not in new_comp_ids
                    ]
                    if core_pairs_rn:
                        sch_patcher.ensure_anon_core_wire_labeled(rn_sub, core_pairs_rn)
                synthesize_functional_sch_block(
                    sch_patcher,
                    "subcircuit",
                    sch_pending_sub,
                    rail_label=sub_name,
                    extra_frame_rects=batch_frame_rects,
                )
            for pn_po in sorted(grp_pushed_nets_off):
                if pn_po not in new_signal_nets:
                    new_signal_nets.append(pn_po)

            # 4) Connect newly added SMD GND pads to inner GND plane (TH layer=12 pads auto-connect on repour!)
            for p in list(doc.pads.values()):
                if is_ground_net_name(p.net_name) and p.layer_id in (1, 2) and any(pad_belongs_to_comp_id(p.id, cid) for cid in new_comp_ids):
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
                new_p = [p for p in net_pads if any(pad_belongs_to_comp_id(p.id, cid) for cid in new_comp_ids)]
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
            # Pick the spot BEFORE ripping up any trace. Prefer the connector -> IC line, then step sideways off it.
            obstacles = [pad_to_geometry(p) for p in doc.pads.values()]
            obstacles += [shapely_box(*component_body_box(doc, c)) for c in doc.components.values() if c.layer_id != 2]
            for reg in doc.regions.values():
                rp = parse_complex_polygon(reg.path) if reg.region_type == "PROHIBIT" else None
                if rp is not None and not rp.is_empty:
                    obstacles.append(rp)
            other_u = unary_union(obstacles) if obstacles else Polygon()
            span = math.hypot(cx_i - cx_c, cy_i - cy_c) or 1.0
            nx_t, ny_t = -(cy_i - cy_c) / span, (cx_i - cx_c) / span
            tvs_xy = next(
                (
                    (x, y)
                    for off in (0.0, 60.0, -60.0, 120.0, -120.0, 180.0, -180.0)
                    for frac in (0.30, 0.35, 0.25, 0.42, 0.20, 0.50)
                    for x, y in [(round(cx_c + frac * (cx_i - cx_c) + off * nx_t, 1), round(cy_c + frac * (cy_i - cy_c) + off * ny_t, 1))]
                    if not Point(x, y).buffer(70.0).intersects(other_u)
                    and (bpoly is None or bpoly.is_empty or bpoly.contains(Point(x, y).buffer(70.0)))
                ),
                None,
            )
            if tvs_xy is None:
                action_logs.append({"type": atype, "ok": False, "status": "SPACE_EXHAUSTED", "error": f"连接器与芯片之间没有放得下 {tvs_spec['mpn']} 的空位（已避开焊盘、器件本体与禁布区）"})
                continue
            tx, ty = tvs_xy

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

            tvs_angle = 0.0
            if abs(cx_i - cx_c) >= abs(cy_i - cy_c):
                tvs_angle = 90.0 if cx_i < cx_c else 270.0
            elif cy_i < cy_c:
                tvs_angle = 180.0

            tvs_uid = sch_patcher._alloc_unique_id(None) if sch_patcher is not None else ""
            tvs_pcb = patcher.add_ic_component_pcb(
                designator=tvs_des, value=tvs_spec["mpn"], package=tvs_spec["package"],
                lcsc_id=tvs_spec["lcsc_id"], mpn=tvs_spec["mpn"],
                x=tx, y=ty, pin_nets=tvs_pin_nets, unique_id=tvs_uid, angle=tvs_angle,
            )
            if sch_patcher is not None:
                sch_patcher.add_ic_component(
                    designator=tvs_des, value=tvs_spec["mpn"], package=tvs_spec["package"],
                    lcsc_id=tvs_spec["lcsc_id"], mpn=tvs_spec["mpn"],
                    x=400.0, y=500.0, pin_defs=tvs_sch_pins,
                    unique_id=tvs_pcb["unique_id"],
                    footprint_uuid=tvs_pcb.get("footprint_uuid"),
                    device_uuid=tvs_pcb.get("device_uuid"),
                    footprint_lines=tvs_pcb.get("footprint_lines"),
                )
            added_bom.append({"designator": tvs_des, "value": tvs_spec["mpn"], "package": tvs_spec["package"], "lcsc_id": tvs_spec["lcsc_id"], "part_class": tvs_spec["part_class"], "mpn": tvs_spec["mpn"]})

            gnd_pad = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, tvs_pcb["component_id"]) and p.num == tvs_spec["gnd_pin"]), None)
            if gnd_pad is not None:
                _ground_new_pad((gnd_pad.center_x, gnd_pad.center_y))

            router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=inner_gnd, min_clearance_mil=7.5)
            routed_ok = True
            for idx_n, pn in enumerate(prot_nets[:2]):
                cp = conn_pads[idx_n]
                ip = ic_pads[idx_n]
                p_in_num, p_out_num = tvs_spec["io_pairs"][idx_n]
                tvs_in = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, tvs_pcb["component_id"]) and p.num == p_in_num), None)
                tvs_out = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, tvs_pcb["component_id"]) and p.num == p_out_num), None)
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
            pad_a = next((p for p in doc.pads.values() if (pad_belongs_to_comp_id(p.id, comp.id) or pad_to_comp.get(p.id) == comp.id) and str(p.num) == pin_a), None)
            pad_b = next((p for p in doc.pads.values() if (pad_belongs_to_comp_id(p.id, comp.id) or pad_to_comp.get(p.id) == comp.id) and str(p.num) == pin_b), None)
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
                except (AttributeError, KeyError, ValueError, TypeError, RuntimeError) as exc:
                    msg_w = f"Schematic pin-net swap skipped on {comp.designator or des_t} ({pin_a}/{pin_b}): {type(exc).__name__}: {exc}"
                    logging.getLogger(__name__).warning("%s", msg_w)
                    action_logs.append({"type": "sch_remap_warning", "ok": True, "warning": msg_w})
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
                except (AttributeError, KeyError, ValueError, TypeError, RuntimeError) as exc:
                    msg_w = f"Schematic attr update skipped on {comp.designator or des_fb}: {type(exc).__name__}: {exc}"
                    logging.getLogger(__name__).warning("%s", msg_w)
                    action_logs.append({"type": "sch_attr_warning", "ok": True, "warning": msg_w})
            added_bom.append({"designator": comp.designator or des_fb, "value": "0R", "package": pkg_code, "lcsc_id": z_lcsc, "part_class": "Basic Part", "mpn": z_mpn})
            action_logs.append({"type": atype, "ok": True, "designator": comp.designator or des_fb, "new_lcsc": z_lcsc, "new_value": "0R", "package": pkg_code})
        elif atype in (
            "split_net_insert",
            "add_power_rail_protection",
            "trimmer_overvoltage_clamp",
            "opamp_r_iso",
            "tie_floating_pot_terminal",
        ):
            from .net_split_surgery import (
                apply_opamp_r_iso_fix,
                apply_power_rail_protection,
                apply_tie_floating_pot_terminal,
                apply_trimmer_overvoltage_fix,
                execute_split_net_insert_action,
            )

            if atype == "split_net_insert":
                s_res = execute_split_net_insert_action(doc, patcher, sch_patcher, act, alloc_des=alloc_des, extra_frame_rects=batch_frame_rects)
            elif atype == "add_power_rail_protection":
                s_res = apply_power_rail_protection(doc, patcher, sch_patcher, act, alloc_des=alloc_des, extra_frame_rects=batch_frame_rects)
            elif atype == "trimmer_overvoltage_clamp":
                s_res = apply_trimmer_overvoltage_fix(doc, patcher, sch_patcher, act, alloc_des=alloc_des, extra_frame_rects=batch_frame_rects)
            elif atype == "opamp_r_iso":
                s_res = apply_opamp_r_iso_fix(doc, patcher, sch_patcher, act, alloc_des=alloc_des, extra_frame_rects=batch_frame_rects)
            else:
                s_res = apply_tie_floating_pot_terminal(doc, patcher, sch_patcher, act)

            for ic in s_res.get("inserted_components") or []:
                added_bom.append(
                    {
                        "designator": ic["designator"],
                        "value": ic["value"],
                        "package": ic["package"],
                        "lcsc_id": ic["lcsc_id"],
                        "part_class": ic["part_class"],
                        "mpn": ic["mpn"],
                    }
                )
            if s_res.get("inserted_component"):
                ic = s_res["inserted_component"]
                added_bom.append(
                    {
                        "designator": ic["designator"],
                        "value": ic["value"],
                        "package": ic["package"],
                        "lcsc_id": ic["lcsc_id"],
                        "part_class": ic["part_class"],
                        "mpn": ic["mpn"],
                    }
                )
            if s_res.get("board_expansions"):
                bpoly = _board_bounds_polygon(doc)
            action_logs.append({"type": atype, **s_res})
        else:
            action_logs.append({"type": atype or "unknown", "ok": False, "error": f"不支持的动作类型: {atype or '<empty>'}"})

    # All-or-nothing: an entry with `error` was never placed, and the schematic sync has already imported its
    # parts off-board, so writing the project now would hand over a half-finished board.
    not_applied = [a for a in action_logs if a.get("error")]
    if not_applied:
        shutil.rmtree(out_root / "_sch_sync_stage", ignore_errors=True)
        return {
            "ok": False,
            "status": "NOT_APPLIED",
            "applied": False,
            "needs_confirmation": False,
            "error": "；".join(str(a["error"]) for a in not_applied),
            "message": "有动作无法完成，本次未输出任何改版工程，源工程未改动。请按 error 调整料号、外设数量或板框后重试。",
            "actions_executed": action_logs,
        }

    silk_res = auto_place_clean_silkscreen(doc, patcher)

    patched_proj = out_root / "patched_project"
    if patched_proj.exists():
        shutil.rmtree(patched_proj)
    out_epcb2 = patcher.write_to_project(patched_proj, sch_patchers=sch_patcher)
    out_esch2 = next(patched_proj.rglob("*.esch2"), None)
    from .sch_erc_cleaner import clean_schematic_erc_issues, sync_pcb_bom_device_meta
    from .sch_label_layout import optimize_schematic_labels_file
    from .self_heal import sanitize_v3_schema_files

    patched_eschs = sorted(patched_proj.rglob("*.esch2"))
    sch_layout_runs: list[dict[str, Any]] = []
    for esch_f in patched_eschs:
        sanitize_v3_schema_files(esch_f, None)
        clean_schematic_erc_issues(esch_f, pcb_doc=doc, clean_attrmatchcode=True)
        sch_layout_runs.append(optimize_schematic_labels_file(esch_f))
    sync_pcb_bom_device_meta(out_epcb2, patched_eschs)
    sanitize_v3_schema_files(None, out_epcb2)
    stage_cleanup = out_root / "_sch_sync_stage"
    if stage_cleanup.exists():
        shutil.rmtree(stage_cleanup, ignore_errors=True)

    # Global Unified 81-Rule + Native DRC Self-Healing Delivery Gate!
    heal_res = verify_and_self_heal_pcb(
        patched_proj,
        validate_erc_drc=validate_erc_drc,
        run_erc=bool(validate_erc_drc),
        max_rounds=2,
        inner_gnd_layer=inner_gnd,
    )
    validation = heal_res["validation"]
    if live_erc_summary is not None:
        validation["erc_ran"] = bool(live_erc_summary.get("ran", True))
        validation["erc_passed"] = bool(live_erc_summary.get("passed", False))
        validation["erc_errors"] = int(live_erc_summary.get("error_count", 0))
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
        + f"- **立创真实封装单源真值同步**：`{live_sync_used}` | **拥挤板安全推挤阻容数**：`{len(all_pushed_passives)}`\n"
        + "\n".join(f"- `{a.get('type')}` ({a.get('name', '')}): `{json.dumps(a, ensure_ascii=False)}`" for a in action_logs)
        + f"\n\n- ESD 顺序检查问题数: `{len(esd_issues)}` | `format_ok={validation['format_ok']}` | "
        f"`erc_errors={validation['erc_errors']}` | `drc_clearance={validation['drc_clearance']}` | `drc_total={validation['drc_total']}` | 自检返工轮次: `{len(heal_res['self_heal_rounds'])}`\n",
        encoding="utf-8",
    )

    rep_path = out_root / "report_interface_expansion.html"
    deliverables: dict[str, str] = {"bom_csv": str(bom_path), "eco_md": str(eco_path), "report_html": str(rep_path)}
    if pin_allocations:
        deliverables["board_pins_h"] = str(pins_h_path)

    result_payload: dict[str, Any] = {
        "ok": all(a.get("ok") for a in action_logs) if action_logs else True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "real_lcsc_sync": live_sync_used,
        "pushed_passives": all_pushed_passives,
        "output_project_dir": str(patched_proj),
        "output_epcb2": str(out_epcb2),
        "output_esch2": str(out_esch2) if out_esch2 else None,
        "deliverables": deliverables,
        "actions_executed": action_logs,
        "mcu_pin_allocations": pin_allocations,
        "added_bom": added_bom,
        "esd_order_issues": len(esd_issues),
        "preflight_critical_after": heal_res["preflight"]["critical_count"],
        "preflight_warning_after": heal_res["preflight"]["warning_count"],
        "self_heal_rounds": heal_res["self_heal_rounds"],
        "remaining_findings": heal_res["remaining_findings"],
        "silkscreen": {k: v for k, v in silk_res.items() if k != "relocated"},
        "sch_label_layout": sch_layout_runs,
        "validation": validation,
    }
    try:
        from ..report.subcircuit_report import render_subcircuit_expansion_html

        rep_html = render_subcircuit_expansion_html(before_doc, final_doc, result_payload)
    except Exception:
        rep_html = (
            f"<!DOCTYPE html><html><head><meta charset='utf-8'><title>Universal Sub-Circuit & Interface Report</title></head>"
            f"<body style='font-family:sans-serif;background:#0f172a;color:#e2e8f0;padding:24px'>"
            f"<h1>RF-Pilot 通用子电路合成、接口扩展与自愈验收报告</h1>"
            f"<pre>{html.escape(json.dumps(result_payload, indent=2, ensure_ascii=False))}</pre></body></html>"
        )
    rep_path.write_text(rep_html, encoding="utf-8")
    return result_payload
