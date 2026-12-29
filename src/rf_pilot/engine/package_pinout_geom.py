"""Physical spatial TAB & lead geometry verification for tabbed power packages.

Resolves library pad-numbering discrepancies on 3-terminal / 4-terminal tabbed packages
(TO-252/DPAK, TO-263/D2PAK, SOT-223, SOT-89, horizontal TO-220) where EDA footprints omit
a cropped center stub lead and number the oversized thermal TAB as pad#3 or pad#4.

EasyEDA Pro PCB coordinate & handedness conventions:
- Top-view PCB coordinates are right-handed (+X = Right, +Y = Up).
- Local package top-view frame sets +Y from leads centroid -> thermal TAB centroid:
  - Top layer (layer_id != 2): right-handed, u_x = (u_y[1], -u_y[0]).
  - Bottom layer (layer_id == 2): mirrored reflection reverses 2D orientation, so the
    component's physical Right in top-view world coordinates is u_x = (-u_y[1], u_y[0]).
- Spatial mapping:
  - 3-pad (2 leads + TAB): Left -> pin 1, TAB -> pin 2, Right -> pin 3.
  - 4-pad (3 leads + TAB): Left -> pin 1, Center -> pin 2, Right -> pin 3, TAB -> pin 4/2.
- Falls back to pin-number lookup when physical pad sizes/coordinates are absent or
  do not form an unambiguous opposing-TAB layout.
"""

from __future__ import annotations

import logging
import math
import re
import statistics
from dataclasses import dataclass
from typing import Any

from shapely.errors import GEOSException

from ..eprj3.geometry import is_ground_net_name, parse_complex_polygon
from ..eprj3.parser import ComponentPrimitive, PadPrimitive
from .ir_drop import infer_rail_nominal_voltage, is_positive_power_rail

logger = logging.getLogger(__name__)

_TABBED_PACKAGE_RE = re.compile(r"(?i)(?:TO-?252|DPAK|TO-?263|D2PAK|SOT-?223|TO-?220|SOT-?89)")
_NEG_RAIL_RE = re.compile(r"(?i)(?:^|[_-])(?:-\d|VEE|VNEG|NEG_)")

_SYM_ROLE_MAP: dict[str, str] = {
    "GND": "GND", "VSS": "GND", "COM": "GND", "GROUND": "GND", "DGND": "GND", "AGND": "GND", "PGND": "GND",
    "ADJ": "ADJ", "VADJ": "ADJ", "FB": "ADJ", "VFB": "ADJ", "ADJUST": "ADJ", "GND/ADJ": "GND_OR_ADJ", "ADJ/GND": "GND_OR_ADJ",
    "VOUT": "VOUT", "OUT": "VOUT", "VO": "VOUT", "OUTPUT": "VOUT", "VIN": "VIN", "IN": "VIN", "VI": "VIN", "INPUT": "VIN",
    "V3": "V3", "V33": "V3", "EN": "EN", "CE": "EN", "SHDN": "EN", "ON": "EN", "ENABLE": "EN",
    "UD+": "UD+", "DP": "UD+", "D+": "UD+", "USB_DP": "UD+", "UD-": "UD-", "DM": "UD-", "D-": "UD-", "USB_DM": "UD-",
    "TXD": "TXD", "TX": "TXD", "RXD": "RXD", "RX": "RXD",
}
_FET_ROLE_MAP: dict[str, str] = {
    "G": "GATE", "GATE": "GATE", "S": "SOURCE", "SRC": "SOURCE", "SOURCE": "SOURCE",
    "D": "DRAIN", "DRN": "DRAIN", "DRAIN": "DRAIN", "B": "BJT_B", "BASE": "BJT_B",
    "C": "BJT_C", "COLLECTOR": "BJT_C", "E": "BJT_E", "EMITTER": "BJT_E",
}
_SLOT_LABELS: dict[str, str] = {
    "LEFT_LEAD": "Left lead (spatial pin 1)",
    "CENTER_LEAD": "Center lead (spatial pin 2)",
    "RIGHT_LEAD": "Right lead (spatial pin 3)",
    "TAB": "Thermal TAB (spatial pin 2/TAB)",
}


@dataclass(frozen=True)
class SpatialPinEntry:
    pad_id: str
    pad_num: str
    spatial_slot: str  # "LEFT_LEAD" | "CENTER_LEAD" | "RIGHT_LEAD" | "TAB"
    spatial_pin: str  # "1" | "2" | "3" | "4"
    expected_role: str
    net_name: str
    symbol_pin_name: str
    area_mil2: float
    local_x: float
    local_y: float


@dataclass(frozen=True)
class TabbedSpatialResolution:
    package_name: str
    is_bottom_layer: bool
    tab_pad_num: str
    tab_area_mil2: float
    median_lead_area_mil2: float
    tab_area_ratio: float
    u_x: tuple[float, float]
    u_y: tuple[float, float]
    entries: tuple[SpatialPinEntry, ...]


def _safe_polygon_area(path: Any) -> float | None:
    if not path:
        return None
    try:
        geom = parse_complex_polygon(path)
    except (ValueError, TypeError, GEOSException) as exc:
        logger.debug("Ignoring malformed pad polygon path during area calc: %s", exc)
        return None
    if geom is None or geom.is_empty:
        return None
    area = float(geom.area)
    return area if (math.isfinite(area) and area > 0.0) else None


def _try_pos_float(raw: Any) -> float:
    try:
        val = float(raw)
    except (TypeError, ValueError):
        return 0.0
    return val if (math.isfinite(val) and val > 0.0) else 0.0


def compute_pad_area_mil2(pad: PadPrimitive) -> float | None:
    """Compute a pad's physical copper area in mil^2 from `default_pad` or polygon path."""
    dp = pad.default_pad
    if isinstance(dp, dict):
        ptype = str(dp.get("padType") or "RECT").strip().upper()
        if (ptype in ("POLYGON", "SHAPE", "CUSTOM") or dp.get("path")) and (pa := _safe_polygon_area(dp.get("path"))) is not None:
            return pa
        w, h = _try_pos_float(dp.get("width")), _try_pos_float(dp.get("height"))
        if w > 0.0 and h > 0.0:
            if ptype in ("ELLIPSE", "ROUND", "CIRCLE", "NGON", "REGULAR_POLYGON"):
                return (math.pi / 4.0) * w * h
            if ptype == "OVAL":
                r = min(w, h) / 2.0
                return math.pi * r * r + 2.0 * r * abs(w - h)
            area = w * h
            if (rad := _try_pos_float(dp.get("radius"))) > 0.0:
                r_eff = min(rad, w / 2.0, h / 2.0)
                area -= (4.0 - math.pi) * r_eff * r_eff
            return area
    elif isinstance(dp, list) and (pa := _safe_polygon_area(dp)) is not None:
        return pa
    if isinstance(pad.raw, dict) and pad.raw.get("path"):
        return _safe_polygon_area(pad.raw.get("path"))
    return None


def _normalize_symbol_role(sname: str, spec_kind: str) -> str | None:
    u = sname.strip().upper()
    if not u or re.fullmatch(r"\d+", u):
        return None
    if u in ("VCC", "VDD"):
        return "VCC" if spec_kind == "ch340" else "VIN"
    if spec_kind in ("nmos", "pmos") and u in _FET_ROLE_MAP:
        return _FET_ROLE_MAP[u]
    return _SYM_ROLE_MAP.get(u)


def _roles_compatible(actual: str, expected: str) -> bool:
    return (
        actual == expected
        or (expected == "GND_OR_ADJ" and actual in ("GND", "ADJ"))
        or (actual == "GND_OR_ADJ" and expected in ("GND", "ADJ"))
    )


def _resolve_pad_net(pad: PadPrimitive, all_pads: list[PadPrimitive], pin_nets: dict[str, str]) -> str:
    if direct := (pad.net_name or "").strip():
        return direct
    if not (pnum := str(pad.num or "").strip()):
        return ""
    if any(o is not pad and str(o.num or "").strip() == pnum and (o.net_name or "").strip() for o in all_pads):
        return ""
    return (pin_nets.get(pnum) or "").strip()


def resolve_tabbed_package_spatial_pins(
    comp: ComponentPrimitive,
    pads: list[PadPrimitive],
    spec: Any,
    pin_meta: dict[str, dict[str, str]],
    pin_nets: dict[str, str],
) -> TabbedSpatialResolution | None:
    """Resolve physical Left/Center/Right leads & thermal TAB for 3/4-pad tabbed packages."""
    if getattr(spec, "kind", "") not in ("pos_reg", "neg_reg"):
        return None
    if not _TABBED_PACKAGE_RE.search(f"{getattr(spec, 'package_name', '')} {getattr(spec, 'package_pattern', '')}"):
        return None
    spec_pins: dict[str, str] = dict(getattr(spec, "pins", {}) or {})
    if not all(k in spec_pins for k in ("1", "2", "3")) or len(pads) not in (3, 4):
        return None

    sized: list[tuple[PadPrimitive, float]] = []
    for p in pads:
        area = compute_pad_area_mil2(p)
        if area is None or not (math.isfinite(p.center_x) and math.isfinite(p.center_y)):
            return None
        sized.append((p, area))
    sized.sort(key=lambda it: (-it[1], str(it[0].num or ""), it[0].id))

    tab_pad, tab_area = sized[0]
    lead_items = sized[1:]
    median_lead_area = statistics.median(a for _, a in lead_items)
    if median_lead_area <= 0.0 or tab_area < 2.0 * median_lead_area or tab_area < 1.5 * lead_items[0][1]:
        return None

    leads = [p for p, _ in lead_items]
    best_pair = max(
        ((math.hypot(leads[j].center_x - leads[i].center_x, leads[j].center_y - leads[i].center_y), leads[i], leads[j])
         for i in range(len(leads)) for j in range(i + 1, len(leads))),
        key=lambda t: t[0],
    )
    lead_span, p_a, p_b = best_pair
    if lead_span < 15.0:
        return None
    ax, ay = (p_b.center_x - p_a.center_x) / lead_span, (p_b.center_y - p_a.center_y) / lead_span
    if len(leads) == 3:
        for p in leads:
            if p is not p_a and p is not p_b:
                if abs((p.center_x - p_a.center_x) * ay - (p.center_y - p_a.center_y) * ax) > 0.45 * lead_span:
                    return None

    lx = sum(p.center_x for p in leads) / len(leads)
    ly = sum(p.center_y for p in leads) / len(leads)
    vx, vy = tab_pad.center_x - lx, tab_pad.center_y - ly
    tab_dist = math.hypot(vx, vy)
    if tab_dist < 15.0:
        return None
    d_perp = abs(vx * ay - vy * ax)
    d_along = abs(vx * ax + vy * ay)
    if d_perp < 15.0 or d_perp < 0.25 * lead_span or d_perp < 0.70 * tab_dist or d_along > 0.35 * lead_span:
        return None

    u_y = (vx / tab_dist, vy / tab_dist)
    smd_layers = {p.layer_id for p in pads if p.layer_id in (1, 2)}
    is_bottom = (comp.layer_id == 2) or (smd_layers == {2})
    u_x = (-u_y[1], u_y[0]) if is_bottom else (u_y[1], -u_y[0])

    lead_proj = sorted(
        (((p.center_x - lx) * u_x[0] + (p.center_y - ly) * u_x[1],
          (p.center_x - lx) * u_y[0] + (p.center_y - ly) * u_y[1], p, area)
         for p, area in lead_items),
        key=lambda t: t[0],
    )

    def _mk(pad: PadPrimitive, area: float, slot: str, spin: str, role: str, rx: float, ry: float) -> SpatialPinEntry:
        pnum = str(pad.num or "").strip()
        return SpatialPinEntry(
            pad.id, pnum, slot, spin, role, _resolve_pad_net(pad, pads, pin_nets),
            str((pin_meta.get(pnum) or {}).get("name") or "").strip(),
            round(area, 2), round(rx, 2), round(ry, 2),
        )

    tab_role = spec_pins.get("4") or spec_pins["2"]
    if len(lead_proj) == 2:
        (rx0, ry0, p0, a0), (rx1, ry1, p1, a1) = lead_proj
        entries = (
            _mk(p0, a0, "LEFT_LEAD", "1", spec_pins["1"], rx0, ry0),
            _mk(tab_pad, tab_area, "TAB", "2", tab_role, 0.0, tab_dist),
            _mk(p1, a1, "RIGHT_LEAD", "3", spec_pins["3"], rx1, ry1),
        )
    else:
        (rx0, ry0, p0, a0), (rx1, ry1, p1, a1), (rx2, ry2, p2, a2) = lead_proj
        entries = (
            _mk(p0, a0, "LEFT_LEAD", "1", spec_pins["1"], rx0, ry0),
            _mk(p1, a1, "CENTER_LEAD", "2", spec_pins["2"], rx1, ry1),
            _mk(p2, a2, "RIGHT_LEAD", "3", spec_pins["3"], rx2, ry2),
            _mk(tab_pad, tab_area, "TAB", "4" if "4" in spec_pins else "2", tab_role, 0.0, tab_dist),
        )

    return TabbedSpatialResolution(
        str(getattr(spec, "package_name", "")), is_bottom, str(tab_pad.num or "").strip(),
        round(tab_area, 2), round(median_lead_area, 2), round(tab_area / median_lead_area, 2),
        (round(u_x[0], 6), round(u_x[1], 6)), (round(u_y[0], 6), round(u_y[1], 6)), entries,
    )


def _audit_reg_pin_entries(spec: Any, items: list[tuple[str, str, str, str]]) -> list[str]:
    reasons: list[str] = []
    vin_vs: list[tuple[str, float]] = []
    vout_vs: list[tuple[str, float]] = []
    for label, exp, sname, net in items:
        act = _normalize_symbol_role(sname, spec.kind)
        if act is not None and not _roles_compatible(act, exp):
            reasons.append(f"{label}: symbol='{sname}' ({act}) contradicts {spec.package_name} expected {exp}")
        if not net:
            continue
        if spec.kind == "pos_reg":
            if exp in ("GND", "GND_OR_ADJ") and is_positive_power_rail(net):
                reasons.append(f"{label} (expected {exp}) wired to positive power rail '{net}'")
            elif exp in ("VIN", "VOUT"):
                if is_ground_net_name(net):
                    reasons.append(f"{label} (expected {exp}) shorted to GND '{net}'")
                elif (v := infer_rail_nominal_voltage(net)) is not None:
                    (vin_vs if exp == "VIN" else vout_vs).append((net, v))
            elif exp == "ADJ" and is_positive_power_rail(net) and (va := infer_rail_nominal_voltage(net)) is not None and va >= 4.5:
                reasons.append(f"{label} (expected ADJ) wired directly to high power rail '{net}' ({va:g}V)")
        elif spec.kind == "neg_reg":
            if exp == "GND" and (is_positive_power_rail(net) or _NEG_RAIL_RE.search(net)):
                reasons.append(f"{label} (expected GND) wired to power rail '{net}'")
            elif exp in ("VIN", "VOUT") and is_ground_net_name(net):
                reasons.append(f"{label} (expected {exp}) wired to GND '{net}'")
    if spec.kind == "pos_reg" and vin_vs and vout_vs:
        in_n, in_v = max(vin_vs, key=lambda x: x[1])
        out_n, out_v = max(vout_vs, key=lambda x: x[1])
        if out_v > in_v + 0.5:
            reasons.append(f"Voltage inversion: expected VOUT '{out_n}' ({out_v:g}V) > expected VIN '{in_n}' ({in_v:g}V)")
    return reasons


def evaluate_component_pinout(
    comp: ComponentPrimitive,
    spec: Any,
    pin_meta: dict[str, dict[str, str]],
    pin_nets: dict[str, str],
    comp_pads: list[PadPrimitive],
) -> tuple[list[str], dict[str, Any]]:
    """Audit a matched component using physical spatial TAB/lead geometry when available, else pin numbers."""
    spatial = resolve_tabbed_package_spatial_pins(comp, comp_pads, spec, pin_meta, pin_nets)
    if spatial is not None:
        items = [
            (f"{_SLOT_LABELS.get(e.spatial_slot, e.spatial_slot)} [pad#{e.pad_num or '?'}]", e.expected_role, e.symbol_pin_name, e.net_name)
            for e in spatial.entries
        ]
        reasons = _audit_reg_pin_entries(spec, items)
        center_e = next((e for e in spatial.entries if e.spatial_slot == "CENTER_LEAD"), None)
        tab_e = next((e for e in spatial.entries if e.spatial_slot == "TAB"), None)
        if center_e and tab_e and center_e.net_name and tab_e.net_name and center_e.net_name.upper() != tab_e.net_name.upper():
            reasons.append(
                f"Center lead [pad#{center_e.pad_num or '?'}] net '{center_e.net_name}' conflicts with internally-shorted TAB [pad#{tab_e.pad_num or '?'}] net '{tab_e.net_name}'"
            )
        meta = {
            "verification_mode": "spatial_tab_geometry",
            "is_bottom_layer": spatial.is_bottom_layer,
            "tab_pad_num": spatial.tab_pad_num,
            "tab_area_ratio": spatial.tab_area_ratio,
            "spatial_assignments": [
                {"slot": e.spatial_slot, "spatial_pin": e.spatial_pin, "pad_num": e.pad_num, "expected_role": e.expected_role, "symbol_pin_name": e.symbol_pin_name, "net_name": e.net_name}
                for e in spatial.entries
            ],
        }
        return reasons, meta

    if spec.kind in ("pos_reg", "neg_reg"):
        items = [(f"Pin {p}", exp, str((pin_meta.get(p) or {}).get("name") or "").strip(), (pin_nets.get(p) or "").strip()) for p, exp in spec.pins.items()]
        return _audit_reg_pin_entries(spec, items), {"verification_mode": "pin_number_table"}

    reasons: list[str] = []
    for pnum, exp in spec.pins.items():
        sname = str((pin_meta.get(pnum) or {}).get("name") or "").strip()
        if (act := _normalize_symbol_role(sname, spec.kind)) is not None and not _roles_compatible(act, exp):
            reasons.append(f"Pin {pnum}: symbol='{sname}' ({act}) contradicts {spec.package_name} expected {exp}")
    if spec.kind == "ch340":
        for pnum, role in spec.pins.items():
            if not (net := (pin_nets.get(pnum) or "").strip()):
                continue
            if role == "GND" and is_positive_power_rail(net):
                reasons.append(f"Pin {pnum} (expected GND) wired to power rail '{net}'")
            elif role in ("VCC", "V3") and is_ground_net_name(net):
                reasons.append(f"Pin {pnum} (expected {role}) shorted to GND '{net}'")
        p5, p7 = (pin_nets.get("5") or "").strip(), (pin_nets.get("7") or "").strip()
        if spec.family_name == "CH340E/X/K" and is_positive_power_rail(p5) and not is_positive_power_rail(p7):
            reasons.append(f"CH340E/X/K 10-pin expects Pin 7=VCC, but Pin 5 is wired to power '{p5}' (CH340N SOP-8 pinout swap)")
        elif spec.family_name == "CH340N" and is_positive_power_rail(p7) and not is_positive_power_rail(p5):
            reasons.append(f"CH340N SOP-8 expects Pin 5=VCC, but Pin 7 is wired to power '{p7}' (CH340E/X/K 10-pin pinout swap)")
    elif spec.kind in ("nmos", "pmos"):
        gn, sn, dn = (pin_nets.get("1") or "").strip(), (pin_nets.get("2") or "").strip(), (pin_nets.get("3") or "").strip()
        if spec.kind == "nmos" and (vg := infer_rail_nominal_voltage(gn) if gn else None) is not None and vg >= 4.5 and is_ground_net_name(dn) and sn and not is_ground_net_name(sn):
            reasons.append(f"N-MOS Pin 1(G)='{gn}' ({vg:g}V) with Pin 3(D)='{dn}' (GND) & Pin 2(S)='{sn}' suggests swapped pinout")
        elif spec.kind == "pmos" and is_ground_net_name(sn) and (vd := infer_rail_nominal_voltage(dn) if dn else None) is not None and vd >= 3.0:
            reasons.append(f"P-MOS Pin 2(S) shorted to GND '{sn}' while Pin 3(D)='{dn}' ({vd:g}V) forward-biases body diode")
    return reasons, {"verification_mode": "pin_number_table"}
