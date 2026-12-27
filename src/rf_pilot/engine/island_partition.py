"""Circuit Island Partitioning, Copper Leaf-Pruning & Boundary Port Extraction.

Split cleanly from `circuit_islands.py` to keep each module focused and <= 1,350 lines:
- Dataclasses: `CircuitIsland`, `BoundaryPort`, `BoardIslandPartition`
- Helpers: rail/passive/crystal/regulator classification & `detect_primary_mcu_or_carrier`
- Geometric copper leaf-pruning (`_prune_copper_graph_for_surgery`)
- Frozen peripheral island clustering & boundary capability inference (`partition_board_islands`)
"""

from __future__ import annotations

import math
import re
from collections import defaultdict, deque
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely.geometry import LineString, Point, Polygon, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import (
    arc_to_geometry,
    component_body_box,
    is_ground_net_name,
    line_to_geometry,
    pad_to_geometry,
    parse_complex_polygon,
    via_to_geometry,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    ViaPrimitive,
    pad_belongs_to_comp_id,
)
from ..eprj3.sch_parser import SchematicDocument
from .mcu_contract import parse_value_to_ohm, parse_value_to_pf

# 1. Dataclasses
# ---------------------------------------------------------------------------
@dataclass
class CircuitIsland:
    island_id: str
    title: str
    category: str  # SURGERY_MCU | CAMERA_DVP | AUDIO_I2S | DISPLAY_SPI_I2C | ANALOG_DDS_RF | ACTUATOR_PWM | USB_POWER | USER_IO | SENSOR_PERIPHERAL
    is_frozen: bool
    component_ids: list[str] = field(default_factory=list)
    designators: list[str] = field(default_factory=list)
    internal_nets: list[str] = field(default_factory=list)
    boundary_nets: list[str] = field(default_factory=list)
    centroid_mil: tuple[float, float] = (0.0, 0.0)
    bbox_mil: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    layers: list[int] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BoundaryPort:
    net_name: str
    island_id: str
    island_category: str
    connected_designators: list[str] = field(default_factory=list)
    connected_pad_xy_mil: tuple[float, float] = (0.0, 0.0)
    old_mcu_pin: str = ""
    old_mcu_pin_name: str = ""
    required_capability: str = "GPIO"
    bus_group: str = ""
    bus_bit_index: int | None = None
    voltage_domain_v: float = 3.3
    priority: int = 4
    inferred_from: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class BoardIslandPartition:
    old_mcu_id: str
    old_mcu_designator: str
    old_mcu_part: str
    old_mcu_package: str
    old_mcu_layer_id: int
    old_mcu_bbox_mil: tuple[float, float, float, float]
    surgery_cavity_mil: tuple[float, float, float, float]
    surgery_island: CircuitIsland
    frozen_islands: list[CircuitIsland] = field(default_factory=list)
    surgery_component_ids: list[str] = field(default_factory=list)
    surgery_designators: list[str] = field(default_factory=list)
    frozen_component_ids: list[str] = field(default_factory=list)
    frozen_designators: list[str] = field(default_factory=list)
    boundary_ports: list[BoundaryPort] = field(default_factory=list)
    power_rail_nets: list[str] = field(default_factory=list)
    ground_nets: list[str] = field(default_factory=list)
    stripped_line_ids: list[str] = field(default_factory=list)
    stripped_arc_ids: list[str] = field(default_factory=list)
    stripped_via_ids: list[str] = field(default_factory=list)
    stripped_region_ids: list[str] = field(default_factory=list)
    preserved_line_ids: list[str] = field(default_factory=list)
    preserved_arc_ids: list[str] = field(default_factory=list)
    preserved_via_ids: list[str] = field(default_factory=list)
    board_rails: dict[str, str] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "old_mcu_id": self.old_mcu_id,
            "old_mcu_designator": self.old_mcu_designator,
            "old_mcu_part": self.old_mcu_part,
            "old_mcu_package": self.old_mcu_package,
            "old_mcu_layer_id": self.old_mcu_layer_id,
            "old_mcu_bbox_mil": list(self.old_mcu_bbox_mil),
            "surgery_cavity_mil": list(self.surgery_cavity_mil),
            "surgery_island": self.surgery_island.to_dict(),
            "frozen_islands": [isl.to_dict() for isl in self.frozen_islands],
            "surgery_component_ids": list(self.surgery_component_ids),
            "surgery_designators": list(self.surgery_designators),
            "frozen_component_ids": list(self.frozen_component_ids),
            "frozen_designators": list(self.frozen_designators),
            "boundary_ports": [bp.to_dict() for bp in self.boundary_ports],
            "power_rail_nets": list(self.power_rail_nets),
            "ground_nets": list(self.ground_nets),
            "stripped_line_count": len(self.stripped_line_ids),
            "stripped_arc_count": len(self.stripped_arc_ids),
            "stripped_via_count": len(self.stripped_via_ids),
            "stripped_region_ids": list(self.stripped_region_ids),
            "preserved_line_count": len(self.preserved_line_ids),
            "preserved_arc_count": len(self.preserved_arc_ids),
            "preserved_via_count": len(self.preserved_via_ids),
            "board_rails": dict(self.board_rails),
        }


# ---------------------------------------------------------------------------
# 2. Helper Semantics: Rail Detection, Component Attributes, Primary MCU Detection
# ---------------------------------------------------------------------------
_POWER_RAIL_RE = re.compile(
    r"^(?:[\+\-]?\d+(?:\.\d+)?V(?:[_\-\+][A-Z0-9\.\+\-]+)?|[\+\-]?\d+V\d+(?:[_\-][A-Z0-9]+)?|"
    r"VCC[\+\-_]?.*|VDD[\+\-_]?.*|VBUS.*|VBAT.*|VIN.*|VOUT.*|VSYS.*|AVDD.*|DVDD.*|AVCC.*|DVCC.*|PWR[_\-]?.*)$",
    re.IGNORECASE,
)

_REGULATOR_KEYWORDS: tuple[str, ...] = (
    "AMS1117", "LM1117", "TLV1117", "RT9193", "ME6211", "XC6206", "AP2112",
    "LP5907", "LP2985", "TPS54", "TPS63", "MP1584", "MP2315", "XL4015",
    "SY8089", "SGM2019", "HT7333", "MCP1700", "MIC5219", "LDO", "BUCK", "DCDC",
)

_NON_MCU_IC_KEYWORDS: tuple[str, ...] = (
    "TYPE-C", "TYPE_C", "USB-C", "CH340", "CP210", "FT232", "PL2303",
    "AD9833", "AD9834", "AD9850", "OPA2197", "OPA", "LMV331", "MCP41",
    "SN74LVC", "TLP172", "MAX98357", "INMP441", "SSD1306", "ST7735", "ST7789",
    "TFT", "OLED", "LCD", "CAM1", "OV2640", "OV5640", "BWSMA", "SMA",
    "SERVO", "HDR", "HX PZ2.54", "DS1021",
)

_MCU_SOC_KEYWORDS: tuple[str, ...] = (
    "STM32", "ESP32", "CH32", "GD32", "RP2040", "RP2350", "NRF52", "NRF53",
    "R7FA", "AT32", "APM32", "MM32", "SAMD", "LPC", "ATMEGA", "MSP430",
    "MCU", "EVK", "CORE", "2.4GHZ", "WROOM", "WROVER", "SKYSTAR", "DEVKIT",
)

_PRIVATE_MCU_CTRL_NET_RE = re.compile(
    r"^(?:EN|CHIP_PU|NRST|NRESET|RSTN|RESETN|RST_B|RESET_B|BOOT\d*|IO0|GPIO0|IO9|GPIO9|"
    r"VCAP(?:_?\d+)?|VDDCORE|VDD_CORE|RBIAS|RREF|OSC_?IN|OSC_?OUT|OSCIN|OSCOUT|XTAL[12]?|XIN|XOUT|HSE_?IN|HSE_?OUT)$",
    re.IGNORECASE,
)

_USER_FUNCTIONAL_NET_RE = re.compile(
    r"(?:^|_)(?:KEY\d*|BTN\d*|USER|CAM_|SPI_|I2C_|I2S_|USB|ADC|DAC|PWM|SERVO|MOTOR|CON\d*|CUT_|FSYNC|SCLK|SDATA|TIME_|MIC_|OLED|TFT|LCD)(?:$|_|\d)",
    re.IGNORECASE,
)


def _clean_attr_str(raw: Any) -> str:
    s = str(raw or "").strip()
    if s.startswith("{"):
        m = re.search(r'"name"\s*:\s*"([^"]+)"', s)
        if m:
            return m.group(1).strip()
    return s


def _comp_display_name(comp: ComponentPrimitive) -> str:
    for k in ("Manufacturer Part", "Value", "DeviceName", "Name", "Description"):
        v = _clean_attr_str(comp.attrs.get(k))
        if v and v not in ("-", "None"):
            return v
    return comp.designator or comp.id


def _comp_package_name(comp: ComponentPrimitive) -> str:
    for k in ("Supplier Footprint", "Package", "Footprint"):
        v = _clean_attr_str(comp.attrs.get(k))
        if v and v not in ("-", "None"):
            return v
    return "UNKNOWN"


def _comp_blob_upper(comp: ComponentPrimitive) -> str:
    parts = [comp.designator or ""]
    for k in ("Manufacturer Part", "DeviceName", "Value", "Description", "Supplier Footprint", "Package", "Name"):
        v = _clean_attr_str(comp.attrs.get(k))
        if v:
            parts.append(v)
    return " ".join(parts).upper()


def _is_power_rail_net(net_name: str) -> bool:
    s = (net_name or "").strip()
    if not s or is_ground_net_name(s):
        return False
    if s.startswith(("$", "N$")):
        return False
    u = s.upper()
    if u in ("3V3", "+3V3", "3.3V", "+3.3V", "5V", "+5V", "5.0V", "+5.0V", "12V", "+12V", "VCC", "VDD", "VBUS", "VIN", "VBAT", "VSYS"):
        return True
    if any(tok in u for tok in ("VCC+", "VCC-", "VDD_", "VCC_", "5V_", "3V3_", "3.3V_", "VBUS", "VBAT")):
        return True
    return bool(_POWER_RAIL_RE.match(u))


def _is_rail_net(net_name: str) -> bool:
    return is_ground_net_name(net_name) or _is_power_rail_net(net_name)


def _is_passive_designator(des: str) -> bool:
    return bool(re.match(r"^(?:R|C|L|FB|RN|RP|D|LED|ZD|TVS)\d*", (des or "").strip().upper()))


def _is_crystal_component(comp: ComponentPrimitive) -> bool:
    des_u = (comp.designator or "").strip().upper()
    blob = _comp_blob_upper(comp)
    if re.match(r"^(?:X|Y|XTAL)\d*", des_u):
        return True
    if any(k in blob for k in ("CRYSTAL", "XTAL", "32.768", "OSC", "MHZ", "KHZ")) and not any(k in blob for k in _MCU_SOC_KEYWORDS):
        # Avoid flagging ICs whose description merely mentions MHz clock speed
        if not re.match(r"^(?:U|IC)\d+", des_u) or any(k in blob for k in ("SMD3225", "SMD2016", "HC-49", "SX3M", "X3225", "CRYSTAL", "XTAL")):
            return True
    return False


def _is_regulator_component(comp: ComponentPrimitive) -> bool:
    blob = _comp_blob_upper(comp)
    return any(k in blob for k in _REGULATOR_KEYWORDS)


def _comp_pads_map(doc: PcbDocument) -> dict[str, list[PadPrimitive]]:
    out: dict[str, list[PadPrimitive]] = {cid: [] for cid in doc.components}
    # Fast prefix-safe ownership match
    comp_ids = list(doc.components.keys())
    for pad in doc.pads.values():
        owner = ""
        for cid in comp_ids:
            if pad_belongs_to_comp_id(pad.id, cid):
                owner = cid
                break
        if owner:
            out[owner].append(pad)
    return out


def _safe_comp_bbox(doc: PcbDocument, comp: ComponentPrimitive, cpads: list[PadPrimitive]) -> tuple[float, float, float, float]:
    bb = component_body_box(doc, comp)
    if bb is not None and len(bb) == 4 and (bb[2] - bb[0] > 1.0 or bb[3] - bb[1] > 1.0):
        return (float(bb[0]), float(bb[1]), float(bb[2]), float(bb[3]))
    if cpads:
        u = unary_union([pad_to_geometry(p) for p in cpads])
        b = u.bounds
        return (float(b[0]), float(b[1]), float(b[2]), float(b[3]))
    return (comp.x - 30.0, comp.y - 30.0, comp.x + 30.0, comp.y + 30.0)


def detect_primary_mcu_or_carrier(
    doc: PcbDocument,
    *,
    mcu_designator: str = "",
    comp_pads: dict[str, list[PadPrimitive]] | None = None,
) -> ComponentPrimitive | None:
    """Detect primary MCU IC (`U*`/`IC*`/`MCU*`) or carrier module (`EVK*`/`CORE*`/`MOD*`) with >=16 pads."""
    if mcu_designator:
        want = mcu_designator.strip().upper()
        for c in doc.components.values():
            if (c.designator or "").strip().upper() == want:
                return c

    cpads_map = comp_pads if comp_pads is not None else _comp_pads_map(doc)
    candidates: list[tuple[float, ComponentPrimitive]] = []
    for c in doc.components.values():
        des_u = (c.designator or "").strip().upper()
        if not re.match(r"^(?:U|IC|MCU|EVK|CORE|MOD|SOC)\d*", des_u):
            continue
        blob = _comp_blob_upper(c)
        if any(k in blob for k in _REGULATOR_KEYWORDS):
            continue
        has_mcu_kw = any(k in blob for k in _MCU_SOC_KEYWORDS)
        if (not has_mcu_kw) and any(k in blob for k in _NON_MCU_IC_KEYWORDS):
            continue
        pads = cpads_map.get(c.id, [])
        pcnt = len(pads)
        if pcnt < 8:
            continue
        sig_nets = {p.net_name.strip() for p in pads if p.net_name and not _is_rail_net(p.net_name)}
        score = float(len(sig_nets) * 12 + pcnt)
        if has_mcu_kw:
            score += 350.0
        if des_u.startswith(("EVK", "CORE", "MOD")) and pcnt >= 16:
            score += 450.0 if has_mcu_kw else 150.0
        if pcnt >= 16:
            score += 120.0
        candidates.append((score, c))

    if not candidates:
        return None
    candidates.sort(key=lambda item: (-item[0], item[1].designator))
    return candidates[0][1]


# ---------------------------------------------------------------------------
# 3. Copper Graph Leaf-Pruning & Keepout Stripping
# ---------------------------------------------------------------------------
def _prune_copper_graph_for_surgery(
    doc: PcbDocument,
    surgery_ids: set[str],
    frozen_ids: set[str],
    comp_pads: dict[str, list[PadPrimitive]],
    old_mcu_bbox: tuple[float, float, float, float],
    old_mcu_layer_id: int,
) -> dict[str, list[str]]:
    """Build per-net geometric copper touch graph and prune ONLY surgery-exclusive / dangling leaf branches.

    Preserves 100% of copper connecting two or more Frozen terminals and Frozen pour vias.
    """
    pad_owner: dict[str, str] = {}
    for cid, plist in comp_pads.items():
        for p in plist:
            pad_owner[p.id] = cid

    # Group elements by net name (case-preserving exact net string as stored in EasyEDA)
    pads_by_net: dict[str, list[PadPrimitive]] = defaultdict(list)
    lines_by_net: dict[str, list[LinePrimitive]] = defaultdict(list)
    arcs_by_net: dict[str, list[Any]] = defaultdict(list)
    vias_by_net: dict[str, list[ViaPrimitive]] = defaultdict(list)
    pours_by_net: dict[str, list[tuple[int, Any]]] = defaultdict(list)

    for p in doc.pads.values():
        if p.net_name:
            pads_by_net[p.net_name].append(p)
    for ln in doc.lines.values():
        if ln.net_name:
            lines_by_net[ln.net_name].append(ln)
    for arc in doc.arcs.values():
        if arc.net_name:
            arcs_by_net[arc.net_name].append(arc)
    for vv in doc.vias.values():
        if vv.net_name:
            vias_by_net[vv.net_name].append(vv)
    for pr in doc.pours.values():
        if pr.net_name:
            pg = parse_complex_polygon(pr.path)
            if pg is not None and not pg.is_empty:
                pours_by_net[pr.net_name].append((pr.layer_id, pg))

    all_nets = set(lines_by_net) | set(arcs_by_net) | set(vias_by_net)
    stripped_lines: set[str] = set()
    stripped_arcs: set[str] = set()
    stripped_vias: set[str] = set()
    preserved_lines: set[str] = set()
    preserved_arcs: set[str] = set()
    preserved_vias: set[str] = set()

    touch_tol_mil = 8.0

    for net in sorted(all_nets):
        n_lines = lines_by_net.get(net, [])
        n_arcs = arcs_by_net.get(net, [])
        n_vias = vias_by_net.get(net, [])
        n_pads = pads_by_net.get(net, [])
        n_pours = pours_by_net.get(net, [])

        frozen_pads = [p for p in n_pads if pad_owner.get(p.id, "") in frozen_ids]
        surgery_pads = [p for p in n_pads if pad_owner.get(p.id, "") in surgery_ids]

        # Pure-surgery net (zero Frozen pads & zero pours) -> strip all copper on this net
        if not frozen_pads and not n_pours:
            stripped_lines.update(ln.id for ln in n_lines)
            stripped_arcs.update(arc.id for arc in n_arcs)
            stripped_vias.update(vv.id for vv in n_vias)
            continue

        # Pure-frozen net (zero Surgery pads) -> preserve 100% of copper on this net!
        if not surgery_pads:
            preserved_lines.update(ln.id for ln in n_lines)
            preserved_arcs.update(arc.id for arc in n_arcs)
            preserved_vias.update(vv.id for vv in n_vias)
            continue

        # Shared net: build geometric touch graph
        # Node IDs: ("L", lid), ("A", aid), ("V", vid), ("FP", pid)
        adj: dict[tuple[str, str], set[tuple[str, str]]] = defaultdict(set)
        copper_nodes: set[tuple[str, str]] = set()
        pinned_nodes: set[tuple[str, str]] = set()

        line_geoms: list[tuple[LinePrimitive, Any]] = []
        for ln in n_lines:
            node = ("L", ln.id)
            copper_nodes.add(node)
            adj.setdefault(node, set())
            line_geoms.append((ln, LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])))

        arc_geoms: list[tuple[Any, Any]] = []
        for arc in n_arcs:
            node = ("A", arc.id)
            copper_nodes.add(node)
            adj.setdefault(node, set())
            arc_geoms.append((arc, arc_to_geometry(arc)))

        via_pts: list[tuple[ViaPrimitive, Point]] = []
        for vv in n_vias:
            node = ("V", vv.id)
            copper_nodes.add(node)
            adj.setdefault(node, set())
            via_pts.append((vv, Point(vv.center_x, vv.center_y)))

        fpad_geoms = [(p, pad_to_geometry(p)) for p in frozen_pads]
        spad_geoms = [(p, pad_to_geometry(p)) for p in surgery_pads]

        # Link LINE <-> LINE on same layer
        n_ln = len(line_geoms)
        for i in range(n_ln):
            l1, g1 = line_geoms[i]
            n1 = ("L", l1.id)
            b1 = g1.bounds
            for j in range(i + 1, n_ln):
                l2, g2 = line_geoms[j]
                if l1.layer_id != l2.layer_id:
                    continue
                b2 = g2.bounds
                pad_b = touch_tol_mil + 0.5 * (l1.width + l2.width)
                if b1[2] + pad_b < b2[0] or b2[2] + pad_b < b1[0] or b1[3] + pad_b < b2[1] or b2[3] + pad_b < b1[1]:
                    continue
                if g1.distance(g2) <= max(touch_tol_mil, 0.5 * (l1.width + l2.width) + 2.0):
                    n2 = ("L", l2.id)
                    adj[n1].add(n2)
                    adj[n2].add(n1)

        # Link ARC <-> LINE/ARC on same layer
        for a1, ag1 in arc_geoms:
            na1 = ("A", a1.id)
            for l1, lg1 in line_geoms:
                if a1.layer_id == l1.layer_id and ag1.distance(lg1) <= touch_tol_mil + 0.5 * l1.width:
                    nl1 = ("L", l1.id)
                    adj[na1].add(nl1)
                    adj[nl1].add(na1)
            for a2, ag2 in arc_geoms:
                if a1.id < a2.id and a1.layer_id == a2.layer_id and ag1.distance(ag2) <= touch_tol_mil:
                    na2 = ("A", a2.id)
                    adj[na1].add(na2)
                    adj[na2].add(na1)

        # Link VIA <-> LINE/ARC/VIA
        for vv, vpt in via_pts:
            nv = ("V", vv.id)
            vr = max(vv.via_diameter * 0.5, 8.0)
            for l1, lg1 in line_geoms:
                if vpt.distance(lg1) <= vr + 0.5 * l1.width + 4.0:
                    nl1 = ("L", l1.id)
                    adj[nv].add(nl1)
                    adj[nl1].add(nv)
            for a1, ag1 in arc_geoms:
                if vpt.distance(ag1) <= vr + 4.0:
                    na1 = ("A", a1.id)
                    adj[nv].add(na1)
                    adj[na1].add(nv)

        # Link Frozen PADs <-> copper
        for fp, fpg in fpad_geoms:
            nf = ("FP", fp.id)
            pinned_nodes.add(nf)
            adj.setdefault(nf, set())
            for l1, lg1 in line_geoms:
                if fp.layer_id in (12, l1.layer_id) and fpg.distance(lg1) <= max(6.0, 0.5 * l1.width + 2.0):
                    nl1 = ("L", l1.id)
                    adj[nf].add(nl1)
                    adj[nl1].add(nf)
            for a1, ag1 in arc_geoms:
                if fp.layer_id in (12, a1.layer_id) and fpg.distance(ag1) <= 6.0:
                    na1 = ("A", a1.id)
                    adj[nf].add(na1)
                    adj[na1].add(nf)
            for vv, vpt in via_pts:
                if fpg.distance(vpt) <= max(vv.via_diameter * 0.5 + 4.0, 12.0):
                    nv = ("V", vv.id)
                    adj[nf].add(nv)
                    adj[nv].add(nf)

        # Track which copper elements directly touch any removed surgery pad
        touches_surgery: set[tuple[str, str]] = set()
        for sp, spg in spad_geoms:
            for l1, lg1 in line_geoms:
                if sp.layer_id in (12, l1.layer_id) and spg.distance(lg1) <= max(6.0, 0.5 * l1.width + 2.0):
                    touches_surgery.add(("L", l1.id))
            for a1, ag1 in arc_geoms:
                if sp.layer_id in (12, a1.layer_id) and spg.distance(ag1) <= 6.0:
                    touches_surgery.add(("A", a1.id))
            for vv, vpt in via_pts:
                if spg.distance(vpt) <= max(vv.via_diameter * 0.5 + 4.0, 12.0):
                    touches_surgery.add(("V", vv.id))

        # On pour nets (e.g. GND / +3V3 / VCC+3.3V), pin pour-connected vias that are NOT exclusively feeding surgery pads!
        if n_pours:
            old_mcu_poly = shapely_box(*old_mcu_bbox)
            for vv, vpt in via_pts:
                nv = ("V", vv.id)
                in_pour = any(pg.contains(vpt) for _, pg in n_pours)
                if not in_pour:
                    continue
                # Check if this via is a surgery-only fanout/EPAD via (inside old MCU body or touching surgery pad/stub only)
                near_spad = any(spg.distance(vpt) <= 45.0 for _, spg in spad_geoms)
                near_fpad = any(fpg.distance(vpt) <= 85.0 for _, fpg in fpad_geoms)
                inside_old_mcu = old_mcu_poly.contains(vpt) and (not near_fpad)
                direct_surgery_only = (nv in touches_surgery) and (not near_fpad)
                # Also check if all line neighbors touch surgery and none touch frozen pads
                nbrs = adj.get(nv, set())
                only_surgery_stub = bool(nbrs) and all((nb in touches_surgery) for nb in nbrs) and (not near_fpad)
                if not (inside_old_mcu or direct_surgery_only or only_surgery_stub):
                    pinned_nodes.add(nv)

        # Pure point-to-point old-MCU-to-single-Frozen-pin signal wires (0 or 1 Frozen pad, non-pour)
        # carry zero Frozen-to-Frozen connectivity; strip them cleanly back to the Frozen pad so short
        # corner-jog + via K3 triangles cannot leave dangling mid-board antenna stubs!
        if spad_geoms and not n_pours and len(fpad_geoms) <= 1:
            active: set[tuple[str, str]] = set()
        else:
            # Iterative leaf pruning: remove any unpinned copper node with active degree <= 1
            # (and isolated surgery-only components disconnected from all pinned nodes!)
            active = set(copper_nodes) | set(pinned_nodes)

        # First remove any connected component of copper that has ZERO pinned nodes
        visited: set[tuple[str, str]] = set()
        for node in list(copper_nodes):
            if node in visited or node not in active:
                continue
            comp_nodes: set[tuple[str, str]] = set()
            q = deque([node])
            visited.add(node)
            has_pin = False
            while q:
                cur = q.popleft()
                comp_nodes.add(cur)
                if cur in pinned_nodes:
                    has_pin = True
                for nb in adj.get(cur, ()):
                    if nb in active and nb not in visited:
                        visited.add(nb)
                        q.append(nb)
            if not has_pin:
                active -= comp_nodes

        # Build geometry lookup for active endpoint-anchoring checks (eliminates K3 clique dangling stubs at T-junctions!)
        node_geom: dict[tuple[str, str], tuple[int, Any]] = {}
        for ln_it, lg_it in line_geoms:
            node_geom[("L", ln_it.id)] = (ln_it.layer_id, lg_it)
        for ar_it, ag_it in arc_geoms:
            node_geom[("A", ar_it.id)] = (ar_it.layer_id, ag_it)
        for vv_it, vp_it in via_pts:
            node_geom[("V", vv_it.id)] = (12, vp_it.buffer(max(vv_it.via_diameter * 0.5, 8.0)))
        for fp_it, fg_it in fpad_geoms:
            node_geom[("FP", fp_it.id)] = (fp_it.layer_id, fg_it)
        line_by_id_n = {ln_it.id: ln_it for ln_it in n_lines}

        # Next peel leaf branches & T-junction dangling stubs iteratively:
        # A line segment `(sx, sy) -> (ex, ey)` with length > 5 mil whose start OR end point touches ZERO active neighbors
        # is a physical open-ended stub (even if its other end sits at a 3-way T-junction K3 clique!) and must be peeled.
        changed = True
        while changed:
            changed = False
            for node in list(active):
                if node in pinned_nodes:
                    continue
                act_nbrs = [nb for nb in adj.get(node, ()) if nb in active]
                if len(act_nbrs) <= 1:
                    active.remove(node)
                    changed = True
                    continue
                if node[0] == "L":
                    ln_cur = line_by_id_n[node[1]]
                    if math.hypot(ln_cur.end_x - ln_cur.start_x, ln_cur.end_y - ln_cur.start_y) > 5.0:
                        tol_ep = max(6.5, 0.5 * ln_cur.width + 3.0)
                        p_start = Point(ln_cur.start_x, ln_cur.start_y)
                        p_end = Point(ln_cur.end_x, ln_cur.end_y)
                        start_anchored = any(
                            p_start.distance(node_geom[nb][1]) <= tol_ep
                            for nb in act_nbrs
                            if nb in node_geom
                        )
                        end_anchored = any(
                            p_end.distance(node_geom[nb][1]) <= tol_ep
                            for nb in act_nbrs
                            if nb in node_geom
                        )
                        if not (start_anchored and end_anchored):
                            active.remove(node)
                            changed = True

        for ln in n_lines:
            if ("L", ln.id) in active:
                preserved_lines.add(ln.id)
            else:
                stripped_lines.add(ln.id)
        for arc in n_arcs:
            if ("A", arc.id) in active:
                preserved_arcs.add(arc.id)
            else:
                stripped_arcs.add(arc.id)
        for vv in n_vias:
            if ("V", vv.id) in active:
                preserved_vias.add(vv.id)
            else:
                stripped_vias.add(vv.id)

    # Detect PROHIBIT regions overlapping old_mcu body/antenna zone (without overlapping Frozen active/inductor/RF parts)
    stripped_regions: list[str] = []
    old_mcu_poly = shapely_box(*old_mcu_bbox)
    frozen_rf_or_active_boxes: list[Any] = []
    for fid in frozen_ids:
        fc = doc.components.get(fid)
        if fc is None:
            continue
        fdes = (fc.designator or "").upper()
        if fdes.startswith(("L", "RF", "U", "H", "J", "ANT")) or len(comp_pads.get(fid, [])) >= 4:
            fb = _safe_comp_bbox(doc, fc, comp_pads.get(fid, []))
            frozen_rf_or_active_boxes.append((fc.layer_id, shapely_box(*fb)))

    for rg in doc.regions.values():
        if str(rg.region_type).upper() != "PROHIBIT":
            continue
        rg_poly = parse_complex_polygon(rg.path)
        if rg_poly is None or rg_poly.is_empty:
            continue
        # Must be on old MCU layer or all-layer (12/0)
        if rg.layer_id not in (old_mcu_layer_id, 0, 12):
            continue
        inter_mcu = rg_poly.intersection(old_mcu_poly.buffer(30.0))
        overlap_ratio = inter_mcu.area / max(rg_poly.area, 1e-3)
        is_ant_named = any(k in (rg.name or "").upper() for k in ("ANT", "WIFI", "BLE", "RF", "KEEPOUT"))
        if overlap_ratio < 0.15 and not (is_ant_named and not inter_mcu.is_empty):
            continue
        # Protect Frozen RF/filter regions (e.g. L1..L3 LC filter copper cutout on AD9833!)
        hits_frozen_rf = any(
            (rg.layer_id in (flid, 0, 12)) and rg_poly.intersects(fbox)
            for flid, fbox in frozen_rf_or_active_boxes
        )
        if not hits_frozen_rf:
            stripped_regions.append(rg.id)

    return {
        "stripped_line_ids": sorted(stripped_lines),
        "stripped_arc_ids": sorted(stripped_arcs),
        "stripped_via_ids": sorted(stripped_vias),
        "stripped_region_ids": sorted(stripped_regions),
        "preserved_line_ids": sorted(preserved_lines),
        "preserved_arc_ids": sorted(preserved_arcs),
        "preserved_via_ids": sorted(preserved_vias),
    }


# ---------------------------------------------------------------------------
# 4. Semantic Island Classification & Boundary Port Capability Inference
# ---------------------------------------------------------------------------
def _classify_island_category(
    doc: PcbDocument,
    comp_ids: list[str],
    all_nets: set[str],
) -> tuple[str, str]:
    """Return `(category, human_readable_title)` for a Frozen Peripheral Island."""
    des_list = sorted(doc.components[cid].designator or cid for cid in comp_ids if cid in doc.components)
    blobs = " ".join(_comp_blob_upper(doc.components[cid]) for cid in comp_ids if cid in doc.components)
    nets_u = " ".join(sorted(n.upper() for n in all_nets))
    combined = f"{blobs} {nets_u}"

    # Highlight primary anchor designators for title
    non_passives = [
        doc.components[cid]
        for cid in comp_ids
        if cid in doc.components and not _is_passive_designator(doc.components[cid].designator)
    ]
    non_passives.sort(key=lambda c: (-len(doc.component_pin_nets.get(c.id, {})), c.designator))
    anchor_str = ", ".join(
        f"{c.designator}({_comp_display_name(c)[:18]})" for c in non_passives[:3]
    ) or ", ".join(des_list[:4])

    if re.search(r"(?:CAM_D\d|CAM_PCLK|CAM_VSYNC|CAM_HREF|CAM1|OV2640|OV5640|OV7670|\bDVP\b)", combined):
        return ("CAMERA_DVP", f"Camera DVP Island [{anchor_str}]")
    if re.search(r"(?:AD9833|AD9834|AD9850|DDS_ADC|OPA2197|MCP410|LMV331|TLP172|BWSMA|75MHZ_OUT|SN74LVC1G3157)", combined):
        return ("ANALOG_DDS_RF", f"Analog / DDS / RF Signal Chain [{anchor_str}]")
    if re.search(r"(?:I2S_BCLK|I2S_DOUT|I2S_WS|I2S_MIC|MIC_SCK|MIC_WS|MIC_SD|INMP441|MAX98357|ES8311|PCM5102|\bAUDIO\b)", combined):
        return ("AUDIO_I2S", f"I2S Audio / Mic Island [{anchor_str}]")
    if re.search(r"(?:TFT|OLED|LCD|ST7735|ST7789|SSD1306|ILI9341|SPI_BL|SPI_DC|I2C_SCL)", combined):
        return ("DISPLAY_SPI_I2C", f"Display SPI/I2C Island [{anchor_str}]")
    if re.search(r"(?:TYPE-C|USB\+|USB-|AMS1117|LP5907|RT9193|ME6211|XC6206|AP2112|TPS54|MP1584|CH340|CP210|\bLDO\b|\bBUCK\b)", combined):
        return ("USB_POWER", f"USB & Power Regulation Island [{anchor_str}]")
    if re.search(r"(?:SERVO\d*|5V_MOTOR|\bMOTOR\b|DRV88|TB6612|\bESC\b)", combined):
        return ("ACTUATOR_PWM", f"Actuator / Servo PWM Island [{anchor_str}]")
    if all(re.match(r"^(?:SW|KEY|BTN|LED|R|C)\d*", d.upper()) for d in des_list) or re.search(r"\b(KEY\d|BTN\d)\b", nets_u):
        return ("USER_IO", f"User Buttons / Indicators [{anchor_str}]")
    return ("SENSOR_PERIPHERAL", f"Peripheral Subsystem [{anchor_str}]")


def _infer_port_capability_and_group(
    doc: PcbDocument,
    net_name: str,
    connected_frozen_cids: list[str],
    island_id: str,
    island_category: str,
    comp_pads: dict[str, list[PadPrimitive]],
    net_to_comps: dict[str, set[str]],
    sch_pin_names: dict[tuple[str, str], str],
) -> tuple[str, str, int | None, float, int, str]:
    """Infer `(required_capability, bus_group, bus_bit_index, voltage_domain_v, priority, inferred_from)`."""
    nu = net_name.strip().upper()
    reason_parts = [f"net={net_name}"]

    # 1-hop series damping passive inspection (e.g. WIFI3: IO19 -> R5(22R) -> USB-, IO20 -> R6(22R) -> USB+)
    effective_net_u = nu
    for cid in connected_frozen_cids:
        comp = doc.components.get(cid)
        if comp is None:
            continue
        des_u = (comp.designator or "").upper()
        cpads = comp_pads.get(cid, [])
        if des_u.startswith(("R", "FB", "L")) and len(cpads) == 2:
            other_nets = [p.net_name.strip() for p in cpads if p.net_name and p.net_name.strip() != net_name]
            if other_nets:
                other_n = other_nets[0]
                ohm = parse_value_to_ohm(_comp_display_name(comp))
                if not _is_rail_net(other_n) and (ohm is None or ohm <= 1000.0):
                    # Check if far side is an informative named net (USB+, USB-, etc.)
                    if re.search(r"(USB|DP|DM|D\+|D-|SCL|SDA|SCK|MOSI|MISO|TX|RX|ADC|DAC|PWM)", other_n.upper()):
                        effective_net_u = other_n.upper()
                        reason_parts.append(f"via {comp.designator}({ohm if ohm is not None else '?'}R)->{other_n}")
                        break

    # Collect connected Frozen component descriptions & pin names + infer voltage domain
    comp_blobs: list[str] = []
    pin_names: list[str] = []
    has_5v = False
    has_3v3 = False
    for cid in connected_frozen_cids:
        comp = doc.components.get(cid)
        if comp is None:
            continue
        comp_blobs.append(_comp_blob_upper(comp))
        for p in comp_pads.get(cid, []):
            pnet_u = (p.net_name or "").strip().upper()
            if "5V" in pnet_u or "VBUS" in pnet_u:
                has_5v = True
            if "3V3" in pnet_u or "3.3V" in pnet_u:
                has_3v3 = True
            if p.net_name == net_name:
                meta_name = str(doc.component_pin_meta.get(cid, {}).get(str(p.num), {}).get("name") or "").strip()
                sch_name = sch_pin_names.get(((comp.designator or "").upper(), str(p.num)), "")
                for nm in (meta_name, sch_name):
                    if nm and nm not in pin_names:
                        pin_names.append(nm.upper())

    voltage_v = 5.0 if (has_5v and not has_3v3 and "USB" not in effective_net_u) else 3.3
    comp_blob_all = " ".join(comp_blobs)
    pin_blob = " ".join(pin_names)
    sig = effective_net_u

    # 1. USB D+ / D-
    if re.search(r"(?:^|_)(?:USB_?D?P|USB\+|USB_P|D\+|DP)(?:$|\b)", sig) or sig in ("USB+", "DP", "D+"):
        return ("USB_DP", "USB", 0, 3.3, 1, "; ".join(reason_parts))
    if re.search(r"(?:^|_)(?:USB_?D?M|USB-|USB_N|D-|DM)(?:$|\b)", sig) or sig in ("USB-", "DM", "D-"):
        return ("USB_DM", "USB", 1, 3.3, 1, "; ".join(reason_parts))

    # 2. Analog DAC / ADC
    if re.search(r"(?:^|_)DAC(?:$|_|\d)", sig):
        return ("DAC", f"DAC_{island_id}", None, voltage_v, 1, "; ".join(reason_parts))
    if re.search(r"(?:^|_)ADC(?:$|_|\d)", sig):
        return ("ADC", f"ADC_{island_id}", None, voltage_v, 1, "; ".join(reason_parts))

    # 3. I2S Audio / Mic
    if re.search(r"I2S.*(?:BCLK|SCK)|MIC_SCK", sig):
        grp = "I2S_MIC" if "MIC" in sig else "I2S_AUDIO"
        return ("I2S_BCLK", grp, 0, voltage_v, 2, "; ".join(reason_parts))
    if re.search(r"I2S.*(?:WS|LRCK)|MIC_WS", sig):
        grp = "I2S_MIC" if "MIC" in sig else "I2S_AUDIO"
        return ("I2S_WS", grp, 1, voltage_v, 2, "; ".join(reason_parts))
    if re.search(r"I2S.*(?:DOUT|DIN|SD)|MIC_SD", sig):
        grp = "I2S_MIC" if "MIC" in sig else "I2S_AUDIO"
        return ("I2S_SD", grp, 2, voltage_v, 2, "; ".join(reason_parts))

    # 4. SPI (check BEFORE I2C because some TFTs name SPI lines SPI_SCL / SPI_SDA!)
    is_spi_named = bool(re.search(r"(?:^|_)(?:SPI|MCP|SCLK|SDATA|MOSI|MISO|FSYNC|SCK)(?:$|_|\d)", sig))
    if is_spi_named or "AD9834" in comp_blob_all or "MCP41" in comp_blob_all:
        spi_grp = (
            "SPI_TFT" if ("SPI_" in sig or "TFT" in comp_blob_all)
            else ("SPI_MCP" if ("MCP" in sig or "MCP41" in comp_blob_all)
            else ("SPI_DDS" if ("AD983" in comp_blob_all or sig in ("SCLK", "SDATA", "FSYNC")) else f"SPI_{island_id}"))
        )
        if re.search(r"(?:SCLK|SPI_SCL|SPI_SCK|MCP_SCK|_SCK)$", sig):
            return ("SPI_SCK", spi_grp, 0, voltage_v, 2, "; ".join(reason_parts))
        if re.search(r"(?:SDATA|SPI_SDA|SPI_MOSI|MCP_SI|MOSI)$", sig):
            return ("SPI_MOSI", spi_grp, 1, voltage_v, 2, "; ".join(reason_parts))
        if re.search(r"(?:MISO|SPI_MISO|SDO)$", sig):
            return ("SPI_MISO", spi_grp, 2, voltage_v, 2, "; ".join(reason_parts))
        if re.search(r"(?:FSYNC|SPI_CS|MCP_CS|_CS|NSS)$", sig):
            return ("SPI_CS", spi_grp, 3, voltage_v, 2, "; ".join(reason_parts))
        if sig == "SPI_BL":
            return ("PWM", spi_grp, 4, voltage_v, 2, "; ".join(reason_parts + ["backlight PWM"]))
        if sig in ("SPI_DC", "SPI_RES", "RES"):
            return ("GPIO", spi_grp, 5, voltage_v, 3, "; ".join(reason_parts))

    # 5. I2C (I2C_SCL / CAM_SCL / OLED_SCL / SCL)
    if re.search(r"(?:I2C|CAM|OLED|SIOC).*SCL$|^SCL\d*$", sig):
        grp = "I2C_CAM" if sig.startswith("CAM") else f"I2C_{island_id}"
        return ("I2C_SCL", grp, 0, voltage_v, 2, "; ".join(reason_parts))
    if re.search(r"(?:I2C|CAM|OLED|SIOD).*SDA$|^SDA\d*$", sig):
        grp = "I2C_CAM" if sig.startswith("CAM") else f"I2C_{island_id}"
        return ("I2C_SDA", grp, 1, voltage_v, 2, "; ".join(reason_parts))

    # 6. UART
    if re.search(r"(?:^|_)(?:TXD\d*|UART\d*_TX)(?:$|\b)", sig):
        return ("UART_TX", "UART", 0, voltage_v, 2, "; ".join(reason_parts))
    if re.search(r"(?:^|_)(?:RXD\d*|UART\d*_RX)(?:$|\b)", sig):
        return ("UART_RX", "UART", 1, voltage_v, 2, "; ".join(reason_parts))

    # 7. Camera DVP Parallel Bus
    m_cam_d = re.match(r"^CAM_D(\d+)$", sig)
    if m_cam_d:
        return ("CAMERA_BUS", "CAM_DATA", int(m_cam_d.group(1)), voltage_v, 3, "; ".join(reason_parts))
    if sig.startswith("CAM_"):
        ctrl_order = {"CAM_XCLK": 0, "CAM_PCLK": 1, "CAM_VSYNC": 2, "CAM_HREF": 3, "CAM_PWDN": 4, "CAM_RST": 5}
        return ("CAMERA_BUS", "CAM_CTRL", ctrl_order.get(sig, 6), voltage_v, 3, "; ".join(reason_parts))

    # 8. PWM / Servo / Timer Capture
    if re.search(r"(?:SERVO|PWM|MOTOR)", sig) or re.search(r"\b(SERVO\d*|MOTOR)\b", comp_blob_all) or "PWM" in pin_blob:
        reason_parts.append("connected servo/actuator component")
        return ("PWM", f"PWM_{island_id}", None, voltage_v, 2, "; ".join(reason_parts))
    if re.search(r"(?:^|_)(?:TIME_IN|TIM\d*|CAPTURE|FREQ_IN|ENC_[AB])(?:$|\b)", sig):
        return ("TIM", f"TIM_{island_id}", None, voltage_v, 2, "; ".join(reason_parts))

    # 9. General GPIO
    return ("GPIO", f"IO_{island_id}" if island_category == "USER_IO" else "", None, voltage_v, 4, "; ".join(reason_parts))


# ---------------------------------------------------------------------------
# 5. Source Board Island Partitioning (`partition_board_islands`)
# ---------------------------------------------------------------------------
def partition_board_islands(
    doc: PcbDocument,
    sch_docs: list[SchematicDocument] | None = None,
    *,
    mcu_designator: str = "",
    preserve_regulator: bool = True,
) -> BoardIslandPartition:
    """Partition an arbitrary EasyEDA Pro PCB into `Surgery Island` vs `Frozen Peripheral Islands`
    with copper leaf-pruning and boundary port extraction.
    """
    comp_pads = _comp_pads_map(doc)
    old_mcu = detect_primary_mcu_or_carrier(doc, mcu_designator=mcu_designator, comp_pads=comp_pads)
    if old_mcu is None:
        raise ValueError(
            f"未能在 PCB ({doc.source_path.name}) 中检测到主控 MCU 或核心板载体（显式指定={mcu_designator!r}）。"
        )

    # Optional schematic pin-name enrichment map: (DESIGNATOR_UPPER, pin_num) -> pin_name
    sch_pin_names: dict[tuple[str, str], str] = {}
    for sdoc in sch_docs or []:
        for sc in sdoc.components.values():
            if not sc.designator or sc.is_net_flag:
                continue
            des_u = sc.designator.strip().upper()
            for sp in sdoc.symbol_pins.get(sc.symbol_uuid, {}).values():
                if sp.pin_number and sp.pin_name:
                    sch_pin_names[(des_u, sp.pin_number.strip())] = sp.pin_name.strip()

    # Build net <-> component incidence maps
    comp_nets: dict[str, set[str]] = {}
    comp_sig_nets: dict[str, set[str]] = {}
    net_to_comps: dict[str, set[str]] = defaultdict(set)
    for cid, plist in comp_pads.items():
        nets = {p.net_name.strip() for p in plist if p.net_name and p.net_name.strip()}
        comp_nets[cid] = nets
        comp_sig_nets[cid] = {n for n in nets if not _is_rail_net(n)}
        for n in nets:
            net_to_comps[n].add(cid)

    surgery_ids: set[str] = {old_mcu.id}
    old_mcu_sig_nets = comp_sig_nets.get(old_mcu.id, set())
    old_mcu_pwr_nets = {n for n in comp_nets.get(old_mcu.id, set()) if _is_power_rail_net(n)}
    old_mcu_bbox = _safe_comp_bbox(doc, old_mcu, comp_pads.get(old_mcu.id, []))
    old_mcu_box_geom = shapely_box(*old_mcu_bbox)

    # --- Rule 1: Private Crystals & Load Capacitors (<= 47pF) exclusively feeding old_mcu ---
    for cid, comp in doc.components.items():
        if cid in surgery_ids or not _is_crystal_component(comp):
            continue
        x_sigs = comp_sig_nets.get(cid, set())
        if not x_sigs or not (x_sigs & old_mcu_sig_nets):
            continue
        # Every non-rail signal net on this crystal must ONLY connect to old_mcu + passives (NEVER another active IC!)
        touches_other_active = False
        load_passives: set[str] = set()
        for xn in x_sigs:
            for oc in net_to_comps.get(xn, set()):
                if oc in (cid, old_mcu.id):
                    continue
                ocomp = doc.components.get(oc)
                if ocomp is None:
                    continue
                odes_u = (ocomp.designator or "").upper()
                opads = comp_pads.get(oc, [])
                if odes_u.startswith("C") and len(opads) == 2:
                    onets = comp_nets.get(oc, set())
                    pf = parse_value_to_pf(_comp_display_name(ocomp))
                    if any(is_ground_net_name(nn) for nn in onets) and (pf is None or pf <= 47.5):
                        load_passives.add(oc)
                        continue
                if odes_u.startswith("R") and len(opads) == 2:
                    # Crystal feedback or series damping resistor purely between crystal nets / old_mcu
                    if comp_sig_nets.get(oc, set()) <= x_sigs:
                        load_passives.add(oc)
                        continue
                touches_other_active = True
                break
            if touches_other_active:
                break
        if not touches_other_active:
            surgery_ids.add(cid)
            surgery_ids.update(load_passives)

    # --- Rule 2: Private VCAP / RBIAS / BOOT / EN / NRST Passives & Private Boot/Reset Tactile Switches ---
    for net in sorted(old_mcu_sig_nets):
        nu = net.strip().upper()
        if _USER_FUNCTIONAL_NET_RE.search(nu):
            continue
        is_private_ctrl_name = bool(_PRIVATE_MCU_CTRL_NET_RE.match(nu)) or nu.startswith(("$", "N$", "NET"))
        if not is_private_ctrl_name:
            continue
        others = [oc for oc in net_to_comps.get(net, set()) if oc not in surgery_ids]
        if not others:
            continue
        # Verify ALL components on this net are private passives or private tactile switches whose other pads
        # connect ONLY to rail nets (power/GND) or old_mcu — NEVER to a business IC/connector!
        all_private = True
        for oc in others:
            ocomp = doc.components.get(oc)
            if ocomp is None:
                all_private = False
                break
            odes_u = (ocomp.designator or "").upper()
            opads = comp_pads.get(oc, [])
            osigs = comp_sig_nets.get(oc, set())
            is_small_passive = odes_u.startswith(("R", "C", "L", "FB")) and len(opads) == 2
            is_tact_switch = odes_u.startswith(("SW", "KEY", "K")) and len(opads) <= 4 and not any(
                k in _comp_blob_upper(ocomp) for k in ("SLIDE", "SS-", "TOGGLE", "POWER")
            )
            if not (is_small_passive or is_tact_switch):
                all_private = False
                break
            # Must not bridge to any OTHER signal net outside {net} (prevents absorbing R5/R6 USB series resistors!)
            if not (osigs <= {net}):
                all_private = False
                break
        if all_private:
            surgery_ids.update(others)

    # --- Rule 3: MCU-Local Same-Layer HF Decoupling Caps (<= 190 mil & closer to old_mcu than any Frozen active) ---
    # Collect Frozen active anchors (excluding surgery_ids and excluding 2-pad passives & power regulators if preserve_regulator)
    frozen_active_boxes: list[tuple[int, str, Any]] = []
    for cid, comp in doc.components.items():
        if cid in surgery_ids:
            continue
        des_u = (comp.designator or "").upper()
        cpads = comp_pads.get(cid, [])
        is_2pad_passive = _is_passive_designator(des_u) and len(cpads) <= 2
        if is_2pad_passive:
            continue
        cb = _safe_comp_bbox(doc, comp, cpads)
        frozen_active_boxes.append((comp.layer_id, cid, shapely_box(*cb)))

    for cid, comp in doc.components.items():
        if cid in surgery_ids:
            continue
        des_u = (comp.designator or "").upper()
        cpads = comp_pads.get(cid, [])
        if not des_u.startswith("C") or len(cpads) != 2:
            continue
        if comp.layer_id != old_mcu.layer_id:
            continue
        cnets = comp_nets.get(cid, set())
        has_gnd = any(is_ground_net_name(n) for n in cnets)
        pwr_nets_c = {n for n in cnets if _is_power_rail_net(n)}
        if not (has_gnd and pwr_nets_c):
            continue
        # Must decouple a power rail actually used by old_mcu (e.g. VCC+3.3V, NOT 5V_MOTOR!)
        if old_mcu_pwr_nets and not (pwr_nets_c & old_mcu_pwr_nets):
            continue
        c_box = shapely_box(*_safe_comp_bbox(doc, comp, cpads))
        d_mcu = float(old_mcu_box_geom.distance(c_box))
        if d_mcu > 190.0:
            continue
        same_layer_active_dists = [
            float(abox.distance(c_box))
            for alayer, _, abox in frozen_active_boxes
            if alayer == comp.layer_id
        ]
        d_nearest_active = min(same_layer_active_dists) if same_layer_active_dists else 9999.0
        if d_mcu < d_nearest_active:
            surgery_ids.add(cid)

    # Protect regulators if preserve_regulator=True
    if preserve_regulator:
        for cid in list(surgery_ids):
            if cid != old_mcu.id and _is_regulator_component(doc.components[cid]):
                surgery_ids.discard(cid)

    frozen_ids = {cid for cid in doc.components if cid not in surgery_ids}

    # --- Cluster Frozen Peripheral Islands ---
    # 1) Union-Find over non-rail signal nets among Frozen components
    parent: dict[str, str] = {cid: cid for cid in frozen_ids}

    def _find(x: str) -> str:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def _union(a: str, b: str) -> None:
        ra, rb = _find(a), _find(b)
        if ra != rb:
            parent[rb] = ra

    for net, cids in net_to_comps.items():
        if _is_rail_net(net):
            continue
        f_in_net = [c for c in cids if c in frozen_ids]
        for i in range(1, len(f_in_net)):
            _union(f_in_net[0], f_in_net[i])

    # 2) Attach pure rail-only decoupling capacitors to nearest Frozen active/multi-pin component sharing that rail
    comp_boxes_frozen: dict[str, Any] = {
        cid: shapely_box(*_safe_comp_bbox(doc, doc.components[cid], comp_pads.get(cid, [])))
        for cid in frozen_ids
    }
    for cid in sorted(frozen_ids):
        comp = doc.components[cid]
        des_u = (comp.designator or "").upper()
        if comp_sig_nets.get(cid):
            continue  # Already has signal nets
        cnets = comp_nets.get(cid, set())
        cpwr = {n for n in cnets if _is_power_rail_net(n)}
        if not cpwr:
            continue
        # Find nearest non-passive Frozen component on the same layer sharing at least one power rail
        best_target: tuple[float, str] | None = None
        for oc in frozen_ids:
            if oc == cid:
                continue
            ocomp = doc.components[oc]
            if _is_passive_designator(ocomp.designator) and len(comp_pads.get(oc, [])) <= 2:
                continue
            if ocomp.layer_id != comp.layer_id:
                continue
            if not (comp_nets.get(oc, set()) & cpwr):
                continue
            d = float(comp_boxes_frozen[cid].distance(comp_boxes_frozen[oc]))
            if best_target is None or d < best_target[0]:
                best_target = (d, oc)
        if best_target is not None:
            _union(cid, best_target[1])

    # 3) Merge power-stage components (regulators, power slide switch, USB power input) sharing private/secondary rails
    usb_pwr_cids = [
        cid for cid in frozen_ids
        if _is_regulator_component(doc.components[cid])
        or any(k in _comp_blob_upper(doc.components[cid]) for k in ("TYPE-C", "USB", "SLIDE", "SS-3235"))
    ]
    for i in range(len(usb_pwr_cids)):
        for j in range(i + 1, len(usb_pwr_cids)):
            a, b = usb_pwr_cids[i], usb_pwr_cids[j]
            # Merge USB + LDO + Power switch if they share a 5V/VBUS power rail and are within 900 mil
            shared_pwr = {n for n in (comp_nets.get(a, set()) & comp_nets.get(b, set())) if _is_power_rail_net(n)}
            if shared_pwr and comp_boxes_frozen[a].distance(comp_boxes_frozen[b]) <= 950.0:
                _union(a, b)

    # Group Frozen components by UF root
    raw_groups: dict[str, list[str]] = defaultdict(list)
    for cid in sorted(frozen_ids, key=lambda c: doc.components[c].designator):
        raw_groups[_find(cid)].append(cid)

    # 4) Cohesive proximity merge for sibling micro-islands of the exact same category (e.g. M1+M2 mics, SW1+SW2+SW3 buttons)
    prelim_islands: list[dict[str, Any]] = []
    for root_id, cids in raw_groups.items():
        all_n = set().union(*(comp_nets.get(c, set()) for c in cids))
        cat, title = _classify_island_category(doc, cids, all_n)
        u_box = unary_union([comp_boxes_frozen[c] for c in cids])
        prelim_islands.append({"cids": list(cids), "cat": cat, "geom": u_box})

    merged_flags = [False] * len(prelim_islands)
    final_groups: list[list[str]] = []
    for i in range(len(prelim_islands)):
        if merged_flags[i]:
            continue
        cur_cids = list(prelim_islands[i]["cids"])
        cur_cat = prelim_islands[i]["cat"]
        cur_geom = prelim_islands[i]["geom"]
        merged_flags[i] = True
        if cur_cat in ("AUDIO_I2S", "USER_IO"):
            for j in range(i + 1, len(prelim_islands)):
                if merged_flags[j] or prelim_islands[j]["cat"] != cur_cat:
                    continue
                if cur_geom.distance(prelim_islands[j]["geom"]) <= 850.0:
                    cur_cids.extend(prelim_islands[j]["cids"])
                    cur_geom = unary_union([cur_geom, prelim_islands[j]["geom"]])
                    merged_flags[j] = True
        final_groups.append(cur_cids)

    # Build CircuitIsland objects
    def _make_island(island_id: str, cids: list[str], is_frozen: bool, cat_override: str = "", title_override: str = "") -> CircuitIsland:
        all_n = set().union(*(comp_nets.get(c, set()) for c in cids)) if cids else set()
        sig_n = {n for n in all_n if not _is_rail_net(n)}
        boundary_n = sorted(sig_n & old_mcu_sig_nets) if is_frozen else sorted(
            n for n in old_mcu_sig_nets if any(oc in frozen_ids for oc in net_to_comps.get(n, set()))
        )
        internal_n = sorted(sig_n - set(boundary_n))
        cat, title = (cat_override, title_override) if cat_override else _classify_island_category(doc, cids, all_n)
        boxes = [shapely_box(*_safe_comp_bbox(doc, doc.components[c], comp_pads.get(c, []))) for c in cids if c in doc.components]
        if boxes:
            ub = unary_union(boxes).bounds
            bbox = (round(ub[0], 2), round(ub[1], 2), round(ub[2], 2), round(ub[3], 2))
            cen = (round(0.5 * (ub[0] + ub[2]), 2), round(0.5 * (ub[1] + ub[3]), 2))
        else:
            bbox = (0.0, 0.0, 0.0, 0.0)
            cen = (0.0, 0.0)
        layers = sorted({doc.components[c].layer_id for c in cids if c in doc.components})
        des_sorted = sorted(doc.components[c].designator or c for c in cids if c in doc.components)
        return CircuitIsland(
            island_id=island_id,
            title=title,
            category=cat,
            is_frozen=is_frozen,
            component_ids=sorted(cids),
            designators=des_sorted,
            internal_nets=internal_n,
            boundary_nets=boundary_n,
            centroid_mil=cen,
            bbox_mil=bbox,
            layers=layers,
        )

    surgery_island = _make_island(
        "surgery_mcu",
        sorted(surgery_ids),
        is_frozen=False,
        cat_override="SURGERY_MCU",
        title_override=f"Surgery MCU Island [{old_mcu.designator} ({_comp_display_name(old_mcu)})]",
    )

    frozen_islands: list[CircuitIsland] = []
    comp_to_island: dict[str, CircuitIsland] = {}
    final_groups.sort(key=lambda g: (-len(g), min(doc.components[c].designator for c in g)))
    for idx, cids in enumerate(final_groups, start=1):
        all_n = set().union(*(comp_nets.get(c, set()) for c in cids))
        cat, _ = _classify_island_category(doc, cids, all_n)
        isl = _make_island(f"island_{idx:02d}_{cat.lower()}", cids, is_frozen=True)
        frozen_islands.append(isl)
        for c in cids:
            comp_to_island[c] = isl

    # Compute surgery cavity on old_mcu.layer_id
    same_layer_surg_boxes = [
        shapely_box(*_safe_comp_bbox(doc, doc.components[c], comp_pads.get(c, [])))
        for c in surgery_ids
        if c in doc.components and doc.components[c].layer_id == old_mcu.layer_id
    ]
    if same_layer_surg_boxes:
        cb_u = unary_union(same_layer_surg_boxes).bounds
        surgery_cavity = (round(cb_u[0], 2), round(cb_u[1], 2), round(cb_u[2], 2), round(cb_u[3], 2))
    else:
        surgery_cavity = (round(old_mcu_bbox[0], 2), round(old_mcu_bbox[1], 2), round(old_mcu_bbox[2], 2), round(old_mcu_bbox[3], 2))

    # --- Extract Boundary Ports (signal nets crossing between old_mcu and Frozen Islands) ---
    old_mcu_pad_by_net: dict[str, PadPrimitive] = {}
    for p in comp_pads.get(old_mcu.id, []):
        if p.net_name and p.net_name not in old_mcu_pad_by_net:
            old_mcu_pad_by_net[p.net_name] = p

    cav_cx = 0.5 * (surgery_cavity[0] + surgery_cavity[2])
    cav_cy = 0.5 * (surgery_cavity[1] + surgery_cavity[3])

    boundary_ports: list[BoundaryPort] = []
    for net in sorted(old_mcu_sig_nets):
        f_cids = sorted(c for c in net_to_comps.get(net, set()) if c in frozen_ids)
        if not f_cids:
            continue
        # Primary island for this port (prefer non-passive island)
        f_cids_ranked = sorted(
            f_cids,
            key=lambda c: (1 if _is_passive_designator(doc.components[c].designator) else 0, doc.components[c].designator),
        )
        primary_isl = comp_to_island[f_cids_ranked[0]]
        f_pads = [
            p
            for cid in f_cids
            for p in comp_pads.get(cid, [])
            if p.net_name == net
        ]
        if f_pads:
            # Choose nearest Frozen pad to surgery cavity for accurate directional routing cost
            near_fp = min(f_pads, key=lambda p: math.hypot(p.center_x - cav_cx, p.center_y - cav_cy))
            pad_xy = (round(near_fp.center_x, 2), round(near_fp.center_y, 2))
        else:
            pad_xy = primary_isl.centroid_mil

        old_p = old_mcu_pad_by_net.get(net)
        old_pnum = str(old_p.num) if old_p else ""
        old_pname = (
            str(doc.component_pin_meta.get(old_mcu.id, {}).get(old_pnum, {}).get("name") or "")
            or sch_pin_names.get(((old_mcu.designator or "").upper(), old_pnum), "")
        )
        req_cap, bus_grp, bus_bit, v_dom, prio, inferred_from = _infer_port_capability_and_group(
            doc, net, f_cids, primary_isl.island_id, primary_isl.category, comp_pads, net_to_comps, sch_pin_names
        )
        boundary_ports.append(
            BoundaryPort(
                net_name=net,
                island_id=primary_isl.island_id,
                island_category=primary_isl.category,
                connected_designators=sorted(doc.components[c].designator or c for c in f_cids),
                connected_pad_xy_mil=pad_xy,
                old_mcu_pin=old_pnum,
                old_mcu_pin_name=old_pname,
                required_capability=req_cap,
                bus_group=bus_grp,
                bus_bit_index=bus_bit,
                voltage_domain_v=v_dom,
                priority=prio,
                inferred_from=inferred_from,
            )
        )

    # --- Surgical Copper Leaf-Pruning & PROHIBIT Keepout Detection ---
    copper_res = _prune_copper_graph_for_surgery(
        doc, surgery_ids, frozen_ids, comp_pads, old_mcu_bbox, old_mcu.layer_id
    )

    # --- Resolve Board Power & Ground Rails ---
    all_board_nets = {p.net_name.strip() for p in doc.pads.values() if p.net_name and p.net_name.strip()}
    power_rails = sorted(n for n in all_board_nets if _is_power_rail_net(n))
    gnd_nets = sorted(n for n in all_board_nets if is_ground_net_name(n))
    gnd_primary = next((n for n in gnd_nets if n.upper() == "GND"), gnd_nets[0] if gnd_nets else "GND")
    v33_net = next(
        (n for n in power_rails if ("3V3" in n.upper() or "3.3V" in n.upper()) and n in old_mcu_pwr_nets),
        next((n for n in power_rails if "3V3" in n.upper() or "3.3V" in n.upper()), ""),
    )
    v5_net = next(
        (n for n in power_rails if ("5V" in n.upper() or "VBUS" in n.upper()) and "MOTOR" not in n.upper()),
        next((n for n in power_rails if "5V" in n.upper()), ""),
    )
    mcu_vdd_net = v33_net or (sorted(old_mcu_pwr_nets)[0] if old_mcu_pwr_nets else "3V3")

    return BoardIslandPartition(
        old_mcu_id=old_mcu.id,
        old_mcu_designator=old_mcu.designator or old_mcu.id,
        old_mcu_part=_comp_display_name(old_mcu),
        old_mcu_package=_comp_package_name(old_mcu),
        old_mcu_layer_id=old_mcu.layer_id,
        old_mcu_bbox_mil=(round(old_mcu_bbox[0], 2), round(old_mcu_bbox[1], 2), round(old_mcu_bbox[2], 2), round(old_mcu_bbox[3], 2)),
        surgery_cavity_mil=surgery_cavity,
        surgery_island=surgery_island,
        frozen_islands=frozen_islands,
        surgery_component_ids=sorted(surgery_ids),
        surgery_designators=sorted(doc.components[c].designator or c for c in surgery_ids),
        frozen_component_ids=sorted(frozen_ids),
        frozen_designators=sorted(doc.components[c].designator or c for c in frozen_ids),
        boundary_ports=boundary_ports,
        power_rail_nets=power_rails,
        ground_nets=gnd_nets,
        stripped_line_ids=copper_res["stripped_line_ids"],
        stripped_arc_ids=copper_res["stripped_arc_ids"],
        stripped_via_ids=copper_res["stripped_via_ids"],
        stripped_region_ids=copper_res["stripped_region_ids"],
        preserved_line_ids=copper_res["preserved_line_ids"],
        preserved_arc_ids=copper_res["preserved_arc_ids"],
        preserved_via_ids=copper_res["preserved_via_ids"],
        board_rails={
            "MCU_VDD": mcu_vdd_net,
            "LOGIC_3V3": v33_net,
            "PWR_5V": v5_net,
            "GND": gnd_primary,
        },
    )


def _reheal_excised_cavity_nets(
    doc: PcbDocument,
    patcher: Any,
    cavity_reheal_nets: set[str],
    routers: list[Any],
    power_min_widths_mil: dict[str, float],
    commit_fn: Any,
) -> set[str]:
    """Bridge local copper gaps excised inside the surgery cavity before boundary nets fill the cavity."""
    healed: set[str] = set()
    for rnet in sorted(cavity_reheal_nets):
        if not rnet or is_ground_net_name(rnet):
            continue
        items: list[tuple[Any, int, list[tuple[float, float, int]]]] = []
        for p in doc.pads.values():
            if p.net_name == rnet:
                items.append((pad_to_geometry(p).buffer(1.4), p.layer_id, [(p.center_x, p.center_y, p.layer_id)]))
        for v in doc.vias.values():
            if v.net_name == rnet:
                items.append((via_to_geometry(v).buffer(1.4), 12, [(v.center_x, v.center_y, 12)]))
        for ln in doc.lines.values():
            if ln.net_name == rnet:
                items.append((line_to_geometry(ln).buffer(1.4), ln.layer_id, [(ln.start_x, ln.start_y, ln.layer_id), (ln.end_x, ln.end_y, ln.layer_id)]))
        if len(items) <= 1:
            healed.add(rnet)
            continue
        uf = list(range(len(items)))

        def _f(x: int) -> int:
            while uf[x] != x:
                uf[x] = uf[uf[x]]
                x = uf[x]
            return x

        for i in range(len(items)):
            gi, li, _ = items[i]
            for j in range(i + 1, len(items)):
                gj, lj, _ = items[j]
                if (li == 12 or lj == 12 or li == lj) and gi.intersects(gj):
                    ra, rb = _f(i), _f(j)
                    if ra != rb:
                        uf[rb] = ra
        cl_map: dict[int, list[tuple[float, float, int]]] = defaultdict(list)
        for idx, (_, _, pts) in enumerate(items):
            cl_map[_f(idx)].extend(pts)
        clusters = list(cl_map.values())
        if len(clusters) <= 1:
            healed.add(rnet)
            continue
        has_fine_r = any(p.net_name == rnet and p.layer_id in (1, 2) and min(float((p.default_pad or {}).get("width", 20.0) or 20.0), float((p.default_pad or {}).get("height", 20.0) or 20.0)) <= 13.5 for p in doc.pads.values())
        base_tw = (5.8 if has_fine_r else float(power_min_widths_mil.get(rnet, 15.0))) if _is_power_rail_net(rnet) else (5.8 if has_fine_r else 6.5)
        for _ in range(min(6, len(clusters) - 1)):
            if len(clusters) <= 1:
                break
            best_pair = min(
                (
                    (math.hypot(ax - bx, ay - by), k, (ax, ay, al), (bx, by, bl))
                    for k in range(1, len(clusters))
                    for ax, ay, al in clusters[0]
                    for bx, by, bl in clusters[k]
                ),
                key=lambda t: t[0],
            )
            _, k_hit, (ax, ay, al), (bx, by, bl) = best_pair
            bridged = False
            for rtr, tw_try in ((routers[0], base_tw), (routers[0], min(base_tw, 8.0)), (routers[-1], 5.8)):
                rtr._spatial_rev = (-1, -1, -1, -1)
                br = rtr.route_two_points(rnet, (ax, ay), al, (bx, by), bl, trace_width_mil=tw_try, allow_vias=True)
                if br.get("routed"):
                    commit_fn(doc, patcher, br)
                    clusters[0].extend(clusters.pop(k_hit))
                    bridged = True
                    break
            if not bridged:
                break
        if len(clusters) <= 1:
            healed.add(rnet)
    return healed


def _compute_drc_clearance_attribution(
    before_doc: PcbDocument, final_doc: PcbDocument, frozen_cid_set: set[str],
    locked_line_ids: set[str], validation: dict[str, Any],
    offline_violation_fn: Any,
) -> dict[str, Any]:
    """Separate pre-existing Frozen-zone clearance violations from any new surgery-introduced clearance violations."""
    baseline_hits = offline_violation_fn(before_doc, min_clearance_mil=5.8)
    final_hits = offline_violation_fn(final_doc, min_clearance_mil=5.8)
    before_via_ids, cu_lids = set(before_doc.vias.keys()), (final_doc.copper_layer_ids() or [1, 2])
    new_lines = [ln for lid, ln in final_doc.lines.items() if lid not in locked_line_ids]
    new_vias = [via_to_geometry(v) for vid, v in final_doc.vias.items() if vid not in before_via_ids]
    new_pads = [p for cid in final_doc.components if cid not in frozen_cid_set for p in final_doc.pads.values() if pad_belongs_to_comp_id(p.id, cid)]
    new_by_layer = {
        cl: unary_union([line_to_geometry(ln) for ln in new_lines if ln.layer_id == cl] + new_vias + [pad_to_geometry(p) for p in new_pads if p.layer_id in (cl, 12)])
        for cl in cu_lids
    }
    baseline_frozen_hits, new_surgery_hits = [], []
    for hx, hy, hnet in final_hits:
        pt, hnet_u = Point(hx, hy), (hnet or "").strip().upper()
        hit_lids = (
            {ln.layer_id for ln in final_doc.lines.values() if (ln.net_name or "").strip().upper() == hnet_u and line_to_geometry(ln).distance(pt) <= 8.0}
            | {cl for p in final_doc.pads.values() if (p.net_name or "").strip().upper() == hnet_u and pad_to_geometry(p).distance(pt) <= 8.0 for cl in (cu_lids if p.layer_id == 12 else [p.layer_id])}
        ) or set(cu_lids)
        in_base = any((bn or "").strip().upper() == hnet_u and math.hypot(hx - bx, hy - by) <= 3.5 for bx, by, bn in baseline_hits)
        min_new_d = min((pt.distance(new_by_layer[cl]) for cl in hit_lids if cl in new_by_layer and not new_by_layer[cl].is_empty), default=999.0)
        if (in_base and min_new_d > 6.0) or min_new_d > 12.0:
            baseline_frozen_hits.append((hx, hy, hnet))
        else:
            new_surgery_hits.append((hx, hy, hnet))

    native_clr, new_surg_clr = int(validation.get("drc_clearance") or 0), len(new_surgery_hits)
    baseline_frozen_clr = max(len(baseline_frozen_hits), max(0, native_clr - new_surg_clr)) if validation.get("drc_ran") else len(baseline_frozen_hits)
    return {
        "baseline_frozen_drc_clearance": baseline_frozen_clr,
        "new_surgery_drc_clearance": new_surg_clr,
        "drc_clearance_attribution": {
            "baseline_offline_count": len(baseline_hits), "final_offline_count": len(final_hits),
            "baseline_frozen_offline_count": len(baseline_frozen_hits), "new_surgery_offline_count": len(new_surgery_hits),
            "native_drc_clearance_total": native_clr, "new_surgery_offending_nets": sorted({h[2] for h in new_surgery_hits}),
        },
    }


def _ripup_reroute_failed_nets(
    doc: PcbDocument, patcher: Any, failed_nets: list[str],
    newly_committed: dict[str, dict[str, Any]], routed_nets: list[str], diff_locked_nets: set[str],
    route_fn: Any, rip_up_fn: Any, *, commit_fn: Any = None,
    on_net_unrouted: Any = None, on_net_routed: Any = None,
    rounds: int = 3, focus_radius_mil: float = 65.0, max_blockers: int = 4,
) -> list[str]:
    """Transactional distance-sorted & multi-order rip-up & reroute over `newly_committed` nets."""
    cur_failed = list(failed_nets)
    for _ in range(rounds):
        if not cur_failed: break
        still_failed, progressed = [], False
        for fn in list(cur_failed):
            fn_pts = [Point(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name == fn]
            if not fn_pts: continue
            pad_u = unary_union(fn_pts)
            scored_b: list[tuple[float, str]] = []
            for bn, br in list(newly_committed.items()):
                if bn == fn or bn in diff_locked_nets: continue
                geoms_b = [LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]) for s in (br.get("segments") or [])] + [Point(float(v["x"]), float(v["y"])) for v in (br.get("vias") or []) if "x" in v and "y" in v]
                d_min = min((g.distance(pad_u) for g in geoms_b), default=9999.0)
                if d_min <= focus_radius_mil: scored_b.append((d_min, bn))
            blockers = [bn for _, bn in sorted(scored_b)[:max_blockers]]
            if not blockers:
                still_failed.append(fn); continue
            saved_blockers = {bn: newly_committed.pop(bn) for bn in blockers}
            for bn, old_br in saved_blockers.items():
                rip_up_fn(doc, patcher, old_br)
                if bn in routed_nets: routed_nets.remove(bn)
                if on_net_unrouted is not None: on_net_unrouted(bn)
            cand_orders = [[*blockers[:k], fn, *blockers[k:]] for k in range(min(3, len(blockers) + 1))]
            trial_committed: dict[str, dict[str, Any]] = {}
            trial_ok = False
            for order_try in cand_orders:
                trial_committed.clear(); ok_cur = True
                for target_n in order_try:
                    if on_net_routed is not None: on_net_routed(target_n)
                    rr = route_fn(target_n)
                    if rr.get("routed"): trial_committed[target_n] = rr
                    else:
                        rip_up_fn(doc, patcher, rr)
                        if on_net_unrouted is not None: on_net_unrouted(target_n)
                        ok_cur = False; break
                if ok_cur:
                    trial_ok = True; break
                for tn, tr in list(trial_committed.items()):
                    rip_up_fn(doc, patcher, tr)
                    if on_net_unrouted is not None: on_net_unrouted(tn)
            if trial_ok:
                for tn, tr in trial_committed.items():
                    newly_committed[tn] = tr; routed_nets.append(tn)
                progressed = True
            else:
                if commit_fn is not None:
                    for bn, old_br in saved_blockers.items():
                        if on_net_routed is not None: on_net_routed(bn)
                        lids_r, vids_r = commit_fn(doc, patcher, old_br)
                        old_br["line_ids"], old_br["via_ids"] = lids_r, vids_r
                        newly_committed[bn] = old_br; routed_nets.append(bn)
                still_failed.append(fn)
        cur_failed = still_failed
        if not progressed: break
    return cur_failed
