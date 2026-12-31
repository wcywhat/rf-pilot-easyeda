"""Universal CAD, Copper-Clearance DRC, Solder-Mask, Rule-Binding & Analog/Interface DFM Engine.

12 deterministic, zero-hardcoding engineering checks (O(N log N) STRtree accelerated):
1. MISSING_BOARD_OUTLINE (UPG-004a)       2. FLOATING_UNASSIGNED_VIA (UPG-004b)
3. UNPLUGGED_VIA_IN_SMD_PAD (UPG-005b)    4. COPPER_CLEARANCE_DRC_VIOLATION (UPG-006b)
5. SOLDER_MASK_OPENING_BRIDGE_RISK (007)  6. ASYMMETRIC_CUSTOM_RULE_BINDING (UPG-008)
7. OPAMP_CAPACITIVE_LOAD_STABILITY_RISK   8. OPAMP_HIGH_DC_GAIN_OFFSET_RISK (UPG-010a)
9. OUTPUT_PORT_HIGH_SERIES_IMPEDANCE     10. DIGITAL_CONNECTOR_MISSING_GND_RETURN (UPG-010a)
11. SPARSE_GND_STITCHING_VIAS (UPG-012b) 12. PORT_LABEL_SILKSCREEN_MISPLACED & BOM_FOOTPRINT_INCONSISTENCY (013a)
"""

from __future__ import annotations

import json
import logging
import math
import re
from collections import defaultdict, deque
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely.errors import GEOSException
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import nearest_points, unary_union
from shapely.strtree import STRtree

from rf_pilot.eprj3.geometry import (
    arc_to_geometry, arc_to_linestring, build_layer_any_ground_geometry, build_layer_copper_geometry,
    fill_to_geometry, is_ground_net_name, line_to_geometry, pad_to_geometry,
    parse_complex_polygon, poly_stroke_to_geometry, via_to_geometry,
)
from rf_pilot.eprj3.parser import MIL_TO_MM, PadPrimitive, PcbDocument, ViaPrimitive
from .analog_dfm_audit import (
    _build_pad_to_comp, _classify_role, _comp_text_upper, _extract_opamp_channels,
    _find_opamp_supply_nets, _infer_signed_dc_rail_voltage, _is_dc_rail_or_vref_net,
)
from .jlcpcb_capabilities import audit_jlcpcb_via_and_pth_rules
from .outline_geom import build_board_outline_polygon
from .pi_emc import _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name, _is_rf_connector, discover_rf_chains
from .rlc_audit import (
    format_capacitance, format_resistance, is_component_dnp, parse_capacitance_farad, parse_resistance_ohm,
)

logger = logging.getLogger(__name__)
_MIL2_TO_MM2 = MIL_TO_MM * MIL_TO_MM
_DRC_MAX_SEGS_PER_LAYER = 8000
_DRC_FAB_FLOOR_MIL = 3.5

_COMPARATOR_PART_RE = re.compile(r"(?<![A-Z0-9])(?:LM393|LM339|LM311|LM2903|LM2901|TLV35\d{2}|TLV32\d{2}|MAX9\d{2,3}|ADCMP\d+|COMPARATOR|CMP\d)")
_OPAMP_KW = ("运算放大器", "OPAMP", "OP-AMP", "OPERATIONAL AMPLIFIER")
_SINGLE_OPAMP_RE = re.compile(r"(?<![A-Z0-9])(?:LM321|LMV321|OPA3\d{2}|OPA1\d{2}|TLV9001|TLV9061|TLV2371|MCP6001|MCP6021|AD8605|AD8655|SGM8551|GS8551|OP07|OP27|TL071|TL081|TL971)(?![0-9])")
_PLUGGED_VIA_RULE_RE = re.compile(r"(?:PLUG|POFV|VIPPO|VIP|CAPPED|CAP_VIA|EPOXY|RESIN|FILLED)", re.IGNORECASE)
_COAX_CONN_RE = re.compile(r"(?<![A-Z0-9])(?:SMA|SMB|SMC|BNC|TNC|MMCX|MCX|IPEX|IPX|U\.?FL|COAX|RF_CONN)(?![A-Z0-9])")
_CHIP_ANT_KW = ("CHIP_ANTENNA", "CHIP_ANT", "CERAMIC_ANT", "PCB_ANT", "ANT_2G4_CHIP", "ANT_CHIP")
_DIGITAL_BUS_TOKEN_RE = re.compile(
    r"^(?:SPI\d*[_-]?(?:SCK|CLK|SCLK|MOSI|MISO|SDI|SDO|CS|NSS)?|SCK\d*|SCLK\d*|SDI\d*|SDO\d*|MOSI\d*|MISO\d*|"
    r"CS\d*#?|NCS\d*|NSS\d*|I2C\d*[_-]?(?:SDA|SCL)?|SDA\d*|SCL\d*|UART\d*[_-]?(?:TX|RX)?|"
    r"TXD?\d*|RXD?\d*|CAN\d*[_-]?(?:TX|RX|H|L)?|SWD(?:IO|CLK)?|SWCLK|SWDIO|JTAG|TCK|TMS|TDI|TDO|"
    r"SDIO\d*[_-]?\w*|QSPI\d*[_-]?\w*|I2S\d*[_-]?\w*|USB[_-]?D[PM+-]?|CLK_?\w*)$"
)
_DIGITAL_BUS_SUBSTR = ("SPI", "I2C", "UART", "SWD", "JTAG", "MOSI", "MISO", "SCLK", "QSPI", "SDIO")
_PORT_LABEL_ALIASES: dict[str, tuple[str, ...]] = {
    "RF": ("RF", "RF_IN", "RF_OUT", "RFIN", "RFOUT", "ANT"), "RF_IN": ("RF_IN", "RFIN", "RF", "IN"),
    "RF_OUT": ("RF_OUT", "RFOUT", "RF", "OUT"), "LO": ("LO", "LO_IN", "LOIN"), "IF": ("IF", "IF_OUT", "IFOUT", "IF_IN"),
    "IN": ("IN", "INPUT", "VIN", "RF_IN", "SIG_IN"), "INPUT": ("IN", "INPUT", "VIN", "RF_IN", "SIG_IN"),
    "OUT": ("OUT", "OUTPUT", "VOUT", "RF_OUT", "SIG_OUT"), "OUTPUT": ("OUT", "OUTPUT", "VOUT", "RF_OUT", "SIG_OUT"),
    "+5V": ("5V", "+5V", "5V0", "5VOUT", "VCC_5V", "VBUS"), "5V": ("5V", "+5V", "5V0", "5VOUT", "VCC_5V", "VBUS"),
    "+3V3": ("3V3", "+3V3", "3.3V", "+3.3V", "3V3OUT"), "3V3": ("3V3", "+3V3", "3.3V", "+3.3V", "3V3OUT"),
    "3.3V": ("3V3", "+3V3", "3.3V", "+3.3V", "3V3OUT"), "+12V": ("12V", "+12V", "VIN"), "12V": ("12V", "+12V", "VIN"),
    "GND": ("GND", "AGND", "DGND", "PGND"), "VCC": ("VCC", "VDD", "5V", "3V3"),
    "VDD": ("VDD", "VCC", "5V", "3V3"), "VIN": ("VIN", "VBUS", "12V", "5V"),
    "VOUT": ("VOUT", "OUT", "5VOUT", "3V3OUT"), "ANT": ("ANT", "RF_ANT", "RF"),
}
_PORT_LABEL_RE = re.compile(
    r"^(?:RF(?:[_-]?(?:IN|OUT))?|LO(?:[_-]?IN)?|IF(?:[_-]?(?:IN|OUT))?|IN(?:PUT)?|OUT(?:PUT)?|"
    r"[+-]?(?:5V|3V3|3\.3V|12V|24V|2\.5V|2V5|1V8)|GND|VCC|VDD|VIN|VOUT|ANT|TX|RX)$"
)
_ORIGIN_INT_MAP = {
    0: "LEFT_TOP", 1: "CENTER_TOP", 2: "RIGHT_TOP", 3: "LEFT_MIDDLE", 4: "CENTER",
    5: "RIGHT_MIDDLE", 6: "LEFT_BOTTOM", 7: "CENTER_BOTTOM", 8: "RIGHT_BOTTOM",
}


@dataclass
class CadDfmIssue:
    """Universal finding dataclass matching `PreflightFinding` fields 1:1."""

    code: str
    severity: str
    confidence: str
    category: str
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _sf(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


def _pad_has_hole(pad: PadPrimitive) -> bool:
    if pad.layer_id == 12:
        return True
    h = pad.hole
    return (_sf(h.get("width")) > 0.1 or _sf(h.get("height")) > 0.1) if isinstance(h, dict) else bool(h)


def _pad_max_r(pad: PadPrimitive) -> float:
    dp = pad.default_pad
    return 0.5 * math.hypot(max(_sf(dp.get("width"), 20.0), 0.1), max(_sf(dp.get("height"), 20.0), 0.1)) if isinstance(dp, dict) else 12.5


def _get_pad_geom(pad: PadPrimitive, cache: dict[str, BaseGeometry]) -> BaseGeometry:
    if (g := cache.get(pad.id)) is None:
        cache[pad.id] = g = pad_to_geometry(pad)
    return g


def _parse_json_id(rec_id: str) -> list[Any] | None:
    if not (s := (rec_id or "").strip()).startswith("["):
        return None
    try:
        arr = json.loads(s)
        return arr if isinstance(arr, list) else None
    except json.JSONDecodeError:
        return None


def _parse_safe_rules_and_selectors(doc: PcbDocument) -> dict[str, Any]:
    rules: dict[str, dict[str, Any]] = {}
    default_rule, bindings, disp_names = "", {}, {}
    for (rtype, rid), rec in doc.compacted_records.items():
        if not isinstance(rec.data, dict):
            continue
        d = rec.data
        if rtype == "RULE":
            arr = _parse_json_id(rid)
            rclass = str(arr[1] if (arr and len(arr) >= 3) else d.get("ruleType") or "").strip().upper()
            if rclass not in ("SAFE", "SAFE CLEARANCE") or d.get("ruleState") in ("DISABLED", 2):
                continue
            rname = str(arr[2] if (arr and len(arr) >= 3) else d.get("ruleName") or rid).strip()
            is_def = d.get("ruleState") in ("DEFAULT", 1)
            rc = d.get("ruleContext") or {}
            per_layer: dict[int, dict[str, float]] = {}
            for ent in (rc.get("safeSpacing") if isinstance(rc, dict) and isinstance(rc.get("safeSpacing"), list) else ()):
                if not isinstance(ent, dict) or ent.get("isOpen") is False or not isinstance(ct := ent.get("content"), list):
                    continue
                m = {
                    k: v for k, r, c in (("track_track", 0, 0), ("track_smd_pad", 1, 0), ("track_th_pad", 2, 0), ("track_pour", 7, 0))
                    if r < len(ct) and isinstance(ct[r], list) and c < len(ct[r]) and (v := _sf(ct[r][c], -1.0)) > 0.0
                }
                if "track_th_pad" not in m and "track_smd_pad" in m:
                    m["track_th_pad"] = m["track_smd_pad"]
                if m:
                    per_layer[int(ent.get("layerId", 1) or 1)] = m
            rules[rname] = {"is_default": is_def, "per_layer": per_layer}
            if is_def and not default_rule:
                default_rule = rname
        elif rtype == "RULE_SELECTOR":
            arr = _parse_json_id(rid)
            sel = arr[1] if (arr and len(arr) >= 2 and isinstance(arr[1], list)) else d.get("ruleSelect")
            if isinstance(sel, list) and len(sel) >= 2 and str(sel[0]).upper() == "NET" and (nr := str(sel[1] or "").strip()):
                disp_names.setdefault(nr.upper(), nr)
                if isinstance(rkv := d.get("ruleKeyValue"), dict):
                    bindings[nr.upper()] = str(rkv.get("SAFE") or rkv.get("Safe Clearance") or "").strip()
    if not default_rule and rules:
        default_rule = next(iter(rules))
    return {"rules": rules, "default_rule": default_rule, "net_safe_bindings": bindings, "net_display_names": disp_names}


def _rule_sp(ri: dict[str, Any], rname: str, lid: int, key: str) -> float | None:
    if not (r := ri["rules"].get(rname)):
        return None
    pl = r["per_layer"]
    ent = pl.get(lid) or pl.get(1) or (next(iter(pl.values())) if pl else None)
    return ent.get(key) if ent else None


def _pair_clr(ri: dict[str, Any], na: str, nb: str, lid: int, key: str) -> float:
    dn = ri["default_rule"]
    dv = _rule_sp(ri, dn, lid, key) if dn else None
    if dv is None:
        return _DRC_FAB_FLOOR_MIL
    ra, rb = ri["net_safe_bindings"].get(na.upper(), ""), ri["net_safe_bindings"].get(nb.upper(), "")
    va = _rule_sp(ri, ra, lid, key) if ra else dv
    vb = _rule_sp(ri, rb, lid, key) if rb else dv
    return max(va if va is not None else dv, vb if vb is not None else dv)


def _collect_rf_signal_nets(doc: PcbDocument, comp_pins: dict[str, dict[str, str]]) -> set[str]:
    rf_nets: set[str] = set()
    try:
        for ch in discover_rf_chains(doc).get("chains", []):
            if ch.get("chain_category") == "rf_high_freq":
                rf_nets.update(nn for ni in ch.get("nets", []) if (nn := str(ni.get("net_name") or "").strip()) and not is_ground_net_name(nn) and not _is_power_net(nn))
    except (ValueError, TypeError, KeyError, GEOSException) as exc:
        logger.debug("RF chain discovery skipped in cad_dfm_rules: %s", exc)
    for cid, comp in doc.components.items():
        if not is_component_dnp(comp) and _is_rf_connector(comp, _extract_device_name(comp)):
            for nn in comp_pins.get(cid, {}).values():
                if nn and not is_ground_net_name(nn) and not _is_power_net(nn):
                    u = nn.strip().upper()
                    if u in ("RF", "LO", "IF", "OUT", "ANT") or u.startswith(("RF_", "LO_", "IF_", "ANT")):
                        rf_nets.add(nn)
    return rf_nets


# 1 (UPG-004a): MISSING_BOARD_OUTLINE
def check_missing_board_outline(doc: PcbDocument, board_poly: Polygon | None) -> list[CadDfmIssue]:
    if not (doc.components or doc.pads or doc.lines) or (board_poly is not None and not board_poly.is_empty and board_poly.area >= 1.0):
        return []
    xs = [c.x for c in doc.components.values()] or [p.center_x for p in doc.pads.values()]
    ys = [c.y for c in doc.components.values()] or [p.center_y for p in doc.pads.values()]
    loc = (round(sum(xs) / len(xs), 1), round(sum(ys) / len(ys), 1)) if xs else None
    return [CadDfmIssue(
        code="MISSING_BOARD_OUTLINE", severity="CRITICAL", confidence="CONFIRMED", category="dfm_manufacturability",
        message="缺失板框层（Layer 11 BoardOutline）闭合轮廓：无法生成合法 Gerber 外形文件 (.GKO)，板厂无法直接投产！请在第 11 层绘制闭合板框",
        location_mil=loc, metrics={"outline_segment_count": len(doc.board_outline), "component_count": len(doc.components)},
    )]


# 2 (UPG-004b): FLOATING_UNASSIGNED_VIA
def check_floating_unassigned_vias(doc: PcbDocument, rf_nets: set[str]) -> list[CadDfmIssue]:
    floating = [v for v in doc.vias.values() if not (v.net_name or "").strip()]
    if not floating:
        return []
    cu_set = set(doc.copper_layer_ids() or [1, 2])
    pours = [pg for pr in doc.pours.values() if pr.layer_id in cu_set and (pr.net_name or "").strip() and (pg := parse_complex_polygon(pr.path)) is not None and not pg.is_empty]
    pour_tree = STRtree(pours) if pours else None
    rf_geoms, rf_names = [], []
    if (rf_u := {n.upper() for n in rf_nets}):
        for ln in doc.lines.values():
            if ln.net_name and ln.net_name.strip().upper() in rf_u:
                rf_geoms.append(LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]))
                rf_names.append(ln.net_name)
        for ar in doc.arcs.values():
            if ar.net_name and ar.net_name.strip().upper() in rf_u:
                rf_geoms.append(arc_to_linestring(ar))
                rf_names.append(ar.net_name)
    rf_tree = STRtree(rf_geoms) if rf_geoms else None

    crit, warn = [], []
    for v in floating:
        pt = Point(v.center_x, v.center_y)
        punches = bool(pour_tree is not None and len(pour_tree.query(pt.buffer(max(v.via_diameter / 2.0, 12.0)), predicate="intersects")) > 0)
        cand_r = rf_tree.query(pt, predicate="dwithin", distance=80.0) if rf_tree is not None else ()
        if len(cand_r) > 0 or punches:
            crit.append((v, len(cand_r) > 0, punches, rf_names[int(cand_r[0])] if len(cand_r) > 0 else ""))
        else:
            warn.append(v)

    issues: list[CadDfmIssue] = []
    if crit:
        rf_cnt, pour_cnt = sum(1 for _, nr, _, _ in crit if nr), sum(1 for _, _, pp, _ in crit if pp)
        rf_hits = sorted({rn for _, _, _, rn in crit if rn})
        locs = [(round(v.center_x, 1), round(v.center_y, 1)) for v, _, _, _ in crit]
        reasons = ([f"{rf_cnt} 颗紧邻射频线 <=80 mil ({','.join(rf_hits[:4])})"] if rf_cnt else []) + ([f"{pour_cnt} 颗穿透覆铜区挖空反焊盘割裂地平面"] if pour_cnt else [])
        issues.append(CadDfmIssue(
            code="FLOATING_UNASSIGNED_VIA", severity="CRITICAL", confidence="CONFIRMED", category="emc_grounding",
            message=f"检测到 {len(crit)} 颗未分配网络的悬空过孔 (net='')，{'且'.join(reasons)}；请绑定为 GND 或删除（示例: {locs[:5]} mil）",
            net_name=rf_hits[0] if rf_hits else "GND", location_mil=locs[0],
            metrics={"floating_via_count": len(crit), "rf_adjacent_count": rf_cnt, "pour_punching_count": pour_cnt, "rf_nets": rf_hits, "via_locations_mil": locs[:20]},
        ))
    if warn:
        locs = [(round(v.center_x, 1), round(v.center_y, 1)) for v in warn]
        issues.append(CadDfmIssue(
            code="FLOATING_UNASSIGNED_VIA", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
            message=f"检测到 {len(warn)} 颗未分配网络的悬空过孔 (net='') @ {locs[:5]} mil，建议绑定正确网络或删除",
            location_mil=locs[0], metrics={"floating_via_count": len(warn), "via_locations_mil": locs[:20]},
        ))
    return issues


# 3 (UPG-005b): UNPLUGGED_VIA_IN_SMD_PAD
def _via_is_plugged(via: ViaPrimitive) -> bool:
    raw = via.raw or {}
    for k in ("plugged", "resinPlugged", "capVia", "viaFill", "isPlugged", "pofv"):
        val = raw.get(k)
        if val is True or (isinstance(val, (int, float)) and val > 0) or (isinstance(val, str) and val.strip().upper() in ("TRUE", "YES", "1", "RESIN", "EPOXY", "PLUGGED", "CAPPED")):
            return True
    return bool(_PLUGGED_VIA_RULE_RE.search(str(raw.get("ruleName") or "")))


def check_unplugged_via_in_smd_pad(
    doc: PcbDocument, pad_to_comp: dict[str, str], pad_geom_cache: dict[str, BaseGeometry]
) -> list[CadDfmIssue]:
    if not doc.vias or not doc.pads:
        return []
    vgrid: dict[tuple[str, int, int], list[ViaPrimitive]] = defaultdict(list)
    net_has_via: set[str] = set()
    for v in doc.vias.values():
        if (nu := (v.net_name or "").strip().upper()) and str(v.via_type).upper() != "BURIED" and v.hole_diameter >= 6.0 and not _via_is_plugged(v):
            net_has_via.add(nu)
            vgrid[(nu, int(math.floor(v.center_x / 100.0)), int(math.floor(v.center_y / 100.0)))].append(v)
    if not net_has_via:
        return []

    by_comp: dict[str, list[tuple[PadPrimitive, ViaPrimitive]]] = defaultdict(list)
    for p in doc.pads.values():
        if p.layer_id not in (1, 2) or _pad_has_hole(p) or p.raw.get("padType") in (1, 2) or (nu := (p.net_name or "").strip().upper()) not in net_has_via:
            continue
        rmax = _pad_max_r(p)
        cand = [
            v for gx in range(int(math.floor((p.center_x - rmax) / 100.0)), int(math.floor((p.center_x + rmax) / 100.0)) + 1)
            for gy in range(int(math.floor((p.center_y - rmax) / 100.0)), int(math.floor((p.center_y + rmax) / 100.0)) + 1)
            for v in vgrid.get((nu, gx, gy), ()) if abs(v.center_x - p.center_x) <= rmax and abs(v.center_y - p.center_y) <= rmax
        ]
        if not cand:
            continue
        cid = pad_to_comp.get(p.id, "")
        if cid and cid in doc.components and is_component_dnp(doc.components[cid]):
            continue
        pg = _get_pad_geom(p, pad_geom_cache)
        for v in cand:
            if pg.contains(Point(v.center_x, v.center_y)):
                by_comp[cid or f"PAD_{p.id}"].append((p, v))
    if not by_comp:
        return []

    items = sorted([((doc.components[k].designator or k) if k in doc.components else k, h) for k, h in by_comp.items()], key=lambda t: (-len(t[1]), t[0]))
    if len(items) > 15:
        all_des, v0 = [d for d, _ in items], items[0][1][0][1]
        return [CadDfmIssue(
            code="UNPLUGGED_VIA_IN_SMD_PAD", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
            message=f"全板共 {len(items)} 颗贴片器件（{sum(len(h) for _, h in items)} 颗过孔，如 {', '.join(all_des[:8])}）存在未声明树脂塞孔 (POFV) 的 SMD 盘中孔，回流焊易漏锡/气孔；请确认 VIPPO/POFV 或移孔",
            designators=all_des[:15], net_name=items[0][1][0][0].net_name, location_mil=(round(v0.center_x, 1), round(v0.center_y, 1)),
            metrics={"affected_component_count": len(items), "total_via_in_pad_count": sum(len(h) for _, h in items), "top_designators": all_des[:15]},
        )]
    return [CadDfmIssue(
        code="UNPLUGGED_VIA_IN_SMD_PAD", severity="WARNING", confidence="CONFIRMED", category="dfm_manufacturability",
        message=f"盘中孔漏锡/空洞风险：{des} 贴片焊盘 {','.join(pnums := sorted({str(p.num or p.id) for p, _ in hits}))} (网络 {','.join(nets := sorted({p.net_name for p, _ in hits}))}) 内打了 {len(hits)} 颗未声明树脂塞孔 (POFV) 的开放钻孔过孔 (孔径 {hits[0][1].hole_diameter:.1f} mil)，回流焊易漏锡/立碑；建议移出焊盘或指定 VIPPO/POFV",
        designators=[des], net_name=nets[0], location_mil=(round(hits[0][1].center_x, 1), round(hits[0][1].center_y, 1)),
        metrics={"via_count": len(hits), "pad_nums": pnums, "hole_diameter_mil": round(hits[0][1].hole_diameter, 2), "via_locations_mil": [(round(v.center_x, 1), round(v.center_y, 1)) for _, v in hits[:12]]},
    ) for des, hits in items]


# 4 (UPG-006b): COPPER_CLEARANCE_DRC_VIOLATION
def check_copper_clearance_drc(
    doc: PcbDocument, pad_to_comp: dict[str, str], pad_geom_cache: dict[str, BaseGeometry], rules_info: dict[str, Any]
) -> list[CadDfmIssue]:
    worst: dict[tuple[int, str, str], dict[str, Any]] = {}
    for lid in (1, 2):
        seg_geoms, seg_meta = [], []
        for ln in doc.lines.values():
            if ln.layer_id == lid and (net := (ln.net_name or "").strip()) and (ls := LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])).length > 1e-6:
                seg_geoms.append(ls)
                seg_meta.append((net, net.upper(), max(ln.width, 0.2) / 2.0))
        for ar in doc.arcs.values():
            if ar.layer_id == lid and (net := (ar.net_name or "").strip()) and (ls := arc_to_linestring(ar, segments=10)).length > 1e-6:
                seg_geoms.append(ls)
                seg_meta.append((net, net.upper(), max(ar.width, 0.2) / 2.0))
        if not seg_geoms or len(seg_geoms) > _DRC_MAX_SEGS_PER_LAYER:
            continue

        max_rule = max(_pair_clr(rules_info, "__A__", "__B__", lid, k) for k in ("track_track", "track_smd_pad", "track_th_pad"))
        for rinfo in rules_info["rules"].values():
            if (ent := rinfo["per_layer"].get(lid) or rinfo["per_layer"].get(1)):
                max_rule = max(max_rule, ent.get("track_track", 0.0), ent.get("track_smd_pad", 0.0), ent.get("track_th_pad", 0.0))
        max_rule = min(max_rule, 25.0)
        seg_tree = STRtree(seg_geoms)
        norm_idxs = [i for i, m in enumerate(seg_meta) if m[2] <= 20.0]
        wide_idxs = [i for i, m in enumerate(seg_meta) if m[2] > 20.0]
        max_norm_hw, max_all_hw = max((seg_meta[i][2] for i in norm_idxs), default=0.0), max(m[2] for m in seg_meta)

        def _check_tt(i: int, j: int) -> None:
            na, nau, hwa = seg_meta[i]
            nb, nbu, hwb = seg_meta[j]
            if nau == nbu:
                return
            gap = float(seg_geoms[i].distance(seg_geoms[j])) - (hwa + hwb)
            req = _pair_clr(rules_info, na, nb, lid, "track_track")
            if gap >= req - 0.15:
                return
            pk = (lid, min(nau, nbu), max(nau, nbu))
            if (prev := worst.get(pk)) is None or gap < prev["gap_mil"]:
                p1, p2 = nearest_points(seg_geoms[i], seg_geoms[j])
                worst[pk] = {"kind": "track_to_track", "layer_id": lid, "net_a": na, "net_b": nb, "gap_mil": gap, "rule_mil": req, "loc": (round(0.5 * (p1.x + p2.x), 1), round(0.5 * (p1.y + p2.y), 1)), "designators": []}

        # 4A. Track-to-Track (C++ R-tree bbox overlap with exact 2*max_norm_hw margin)
        if norm_idxs:
            pad_r = max_rule + 2.0 * max_norm_hw
            env_boxes = [box(b[0] - pad_r, b[1] - pad_r, b[2] + pad_r, b[3] + pad_r) for b in (seg_geoms[i].bounds for i in norm_idxs)]
            qa, qb = seg_tree.query(env_boxes)
            for k in range(len(qa)):
                i, j = norm_idxs[int(qa[k])], int(qb[k])
                if i < j:
                    _check_tt(i, j)
        for wi in wide_idxs:
            rw, b = max_rule + seg_meta[wi][2] + max_all_hw, seg_geoms[wi].bounds
            for j in seg_tree.query(box(b[0] - rw, b[1] - rw, b[2] + rw, b[3] + rw)):
                if (jj := int(j)) != wi:
                    _check_tt(min(wi, jj), max(wi, jj))

        # 4B. Track-to-Pad (lazy exact pad_to_geometry only for cross-net candidates)
        layer_pads = [
            p for p in doc.pads.values()
            if p.layer_id in (lid, 12) and (p.net_name or "").strip()
            and not (isinstance(p.default_pad, dict) and str(p.default_pad.get("padType", "RECT")).upper() in ("POLYGON", "POLY") and p.default_pad.get("width") is None and p.default_pad.get("height") is None)
        ]
        if not layer_pads:
            continue
        pad_r_eff = max_rule + min(max_all_hw, 30.0)
        pad_boxes = [box(p.center_x - r, p.center_y - r, p.center_x + r, p.center_y + r) for p in layer_pads for r in (_pad_max_r(p) + pad_r_eff,)]
        pa, pb = seg_tree.query(pad_boxes)
        cand_pairs = [(int(pa[k]), int(pb[k])) for k in range(len(pa))]
        if max_all_hw > 30.0 and wide_idxs:
            ptree_b = STRtree(pad_boxes)
            for wi in wide_idxs:
                rw, b = max_rule + seg_meta[wi][2], seg_geoms[wi].bounds
                cand_pairs.extend((int(pi), wi) for pi in ptree_b.query(box(b[0] - rw, b[1] - rw, b[2] + rw, b[3] + rw)))

        for p_idx, s_idx in cand_pairs:
            pad = layer_pads[p_idx]
            pnet, (snet, snet_u, shw) = pad.net_name.strip(), seg_meta[s_idx]
            if (pnet_u := pnet.upper()) == snet_u:
                continue
            pg = _get_pad_geom(pad, pad_geom_cache)
            gap = float(seg_geoms[s_idx].distance(pg)) - shw
            req = _pair_clr(rules_info, snet, pnet, lid, "track_th_pad" if _pad_has_hole(pad) else "track_smd_pad")
            if gap >= req - 0.15:
                continue
            pk = (lid, min(snet_u, pnet_u), max(snet_u, pnet_u))
            if (prev := worst.get(pk)) is None or gap < prev["gap_mil"]:
                cid = pad_to_comp.get(pad.id, "")
                des = (doc.components[cid].designator or cid) if cid in doc.components else ""
                p1, p2 = nearest_points(seg_geoms[s_idx], pg)
                worst[pk] = {
                    "kind": "track_to_pad", "layer_id": lid, "net_a": snet, "net_b": pnet, "gap_mil": gap, "rule_mil": req,
                    "loc": (round(0.5 * (p1.x + p2.x), 1), round(0.5 * (p1.y + p2.y), 1)),
                    "designators": [des] if des else [], "pad_ref": f"{des}.{pad.num}" if des and pad.num else str(pad.num or pad.id),
                }

    return [CadDfmIssue(
        code="COPPER_CLEARANCE_DRC_VIOLATION", severity="CRITICAL" if (g := max(h["gap_mil"], 0.0)) < 3.0 else "WARNING",
        confidence="CONFIRMED", category="dfm_manufacturability",
        message=f"铜皮安全间距 DRC 违规：L{h['layer_id']} 层 {('走线与焊盘 (' + h.get('pad_ref', '') + ')') if h['kind'] == 'track_to_pad' else '异网走线间'} '{h['net_a']}' ↔ '{h['net_b']}' 边到边间距仅 {g:.3f} mil ({g * MIL_TO_MM:.4f} mm)，低于设计规则 {h['rule_mil']:.3f} mil @ {h['loc']} mil",
        designators=list(h["designators"]), net_name=h["net_a"], location_mil=h["loc"],
        metrics={"layer_id": h["layer_id"], "check_kind": h["kind"], "net_a": h["net_a"], "net_b": h["net_b"], "clearance_mil": round(g, 4), "clearance_mm": round(g * MIL_TO_MM, 4), "rule_mil": round(h["rule_mil"], 4)},
    ) for h in sorted(worst.values(), key=lambda x: x["gap_mil"])[:20]]


# 5 (UPG-007): SOLDER_MASK_OPENING_BRIDGE_RISK
def check_solder_mask_opening_bridge_risk(
    doc: PcbDocument, pad_to_comp: dict[str, str], pad_geom_cache: dict[str, BaseGeometry]
) -> list[CadDfmIssue]:
    openings = [(fid, fl.layer_id, fg) for fid, fl in doc.fills.items() if fl.layer_id in (5, 6) and not (fg := fill_to_geometry(fl)).is_empty and fg.area >= 25.0]
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype == "POLY" and isinstance(rec.data, dict) and (lid := int(rec.data.get("layerId", 0) or 0)) in (5, 6):
            path = rec.data.get("path") or []
            pg = parse_complex_polygon(path)
            if pg is None or pg.is_empty or pg.area < 25.0:
                pg = poly_stroke_to_geometry(path, width_mil=_sf(rec.data.get("width"), 6.0))
            if pg is not None and not pg.is_empty and pg.area >= 25.0:
                openings.append((rid, lid, pg))
    if not openings:
        return []

    needed_cu = {1 if lid == 5 else 2 for _, lid, _ in openings}
    pour_nets: dict[int, set[str]] = defaultdict(set)
    for pr in doc.pours.values():
        if pr.layer_id in needed_cu and (pr.net_name or "").strip():
            pour_nets[pr.layer_id].add(pr.net_name.strip())
    cu_prims: dict[int, tuple[list[BaseGeometry], list[tuple[str, bool, str]], STRtree | None]] = {}
    for cu_lid in needed_cu:
        geoms, meta = [], []
        for ln in doc.lines.values():
            if ln.layer_id == cu_lid and (n := (ln.net_name or "").strip()):
                geoms.append(line_to_geometry(ln))
                meta.append((n, False, ""))
        for ar in doc.arcs.values():
            if ar.layer_id == cu_lid and (n := (ar.net_name or "").strip()):
                geoms.append(arc_to_geometry(ar))
                meta.append((n, False, ""))
        for p in doc.pads.values():
            if p.layer_id in (cu_lid, 12) and (n := (p.net_name or "").strip()):
                cid = pad_to_comp.get(p.id, "")
                geoms.append(_get_pad_geom(p, pad_geom_cache))
                meta.append((n, _pad_has_hole(p), (doc.components[cid].designator or cid) if cid in doc.components else ""))
        for v in doc.vias.values():
            if (n := (v.net_name or "").strip()) and str(v.via_type).upper() != "BURIED":
                geoms.append(via_to_geometry(v))
                meta.append((n, False, ""))
        cu_prims[cu_lid] = (geoms, meta, STRtree(geoms) if geoms else None)

    issues: list[CadDfmIssue] = []
    for oid, mask_lid, open_geom in openings:
        cu_lid = 1 if mask_lid == 5 else 2
        geoms, meta, tree = cu_prims[cu_lid]
        exposed: dict[str, dict[str, Any]] = {}

        def _add(nd: str, clipped: BaseGeometry, is_tht: bool, des: str) -> None:
            if not clipped.is_empty and (clipped.area >= 0.1 or clipped.length >= 0.5):
                ent = exposed.setdefault(nd.upper(), {"net": nd, "geoms": [], "has_tht": False, "des": set()})
                ent["geoms"].append(clipped)
                ent["has_tht"] |= is_tht
                if des:
                    ent["des"].add(des)

        if tree is not None:
            for idx in tree.query(open_geom, predicate="intersects"):
                try:
                    _add(meta[int(idx)][0], geoms[int(idx)].intersection(open_geom), meta[int(idx)][1], meta[int(idx)][2])
                except (GEOSException, ValueError):
                    continue
        for pnet in sorted(pour_nets.get(cu_lid, ())):
            if not (pg := build_layer_copper_geometry(doc, cu_lid, pnet)).is_empty and pg.intersects(open_geom):
                try:
                    _add(pnet, pg.intersection(open_geom), False, "")
                except (GEOSException, ValueError):
                    continue
        if len(exposed) < 2:
            continue

        nkeys = sorted(exposed)
        unions = {k: unary_union(exposed[k]["geoms"]) for k in nkeys}
        best_gap, best_pair, best_loc, tht_or_pwr, close_pairs = float("inf"), None, None, False, []
        for i in range(len(nkeys)):
            for j in range(i + 1, len(nkeys)):
                ka, kb = nkeys[i], nkeys[j]
                try:
                    gap = float(unions[ka].distance(unions[kb]))
                except (GEOSException, ValueError):
                    continue
                if gap < 16.0:
                    ea, eb = exposed[ka], exposed[kb]
                    close_pairs.append({"nets": [ea["net"], eb["net"]], "gap_mil": round(gap, 3)})
                    tht_or_pwr |= ea["has_tht"] or eb["has_tht"] or _is_power_net(ea["net"]) or _is_power_net(eb["net"])
                    if gap < best_gap:
                        best_gap, best_pair = gap, (ea["net"], eb["net"])
                        p1, p2 = nearest_points(unions[ka], unions[kb])
                        best_loc = (round(0.5 * (p1.x + p2.x), 1), round(0.5 * (p1.y + p2.y), 1))
        if best_pair is None or best_gap >= 16.0:
            continue
        all_nets = [exposed[k]["net"] for k in nkeys]
        issues.append(CadDfmIssue(
            code="SOLDER_MASK_OPENING_BRIDGE_RISK", severity="CRITICAL" if (best_gap < 10.0 or tht_or_pwr) else "WARNING",
            confidence="CONFIRMED", category="dfm_manufacturability",
            message=f"阻焊开窗异网连锡风险：Layer {mask_lid} 开窗 ({oid}) 共裸露 {len(all_nets)} 个异网铜皮 ({', '.join(all_nets)})，最紧间距 '{best_pair[0]}'↔'{best_pair[1]}' 仅 {best_gap:.2f} mil ({best_gap * MIL_TO_MM:.3f} mm < 16 mil) @ {best_loc} mil，无阻焊桥极易连锡短路！",
            designators=sorted({d for k in nkeys for d in exposed[k]["des"]})[:10], net_name=best_pair[0], location_mil=best_loc,
            metrics={"mask_layer_id": mask_lid, "opening_id": oid, "min_gap_mil": round(best_gap, 3), "min_gap_mm": round(best_gap * MIL_TO_MM, 4), "tightest_pair": list(best_pair), "exposed_nets": all_nets, "close_pairs": close_pairs, "tht_or_power_coexposed": tht_or_pwr},
        ))
    return issues


# 6 (UPG-008): ASYMMETRIC_CUSTOM_RULE_BINDING
def check_asymmetric_custom_rule_binding(rules_info: dict[str, Any], rf_nets: set[str]) -> list[CadDfmIssue]:
    def_name, bindings = rules_info["default_rule"], rules_info["net_safe_bindings"]
    if not def_name or not rf_nets or not bindings:
        return []
    rf_u2d, issues = {n.upper(): n for n in rf_nets}, []
    for rname, rdata in sorted(rules_info["rules"].items()):
        if rname == def_name or rdata["is_default"]:
            continue
        tighter = {k: (cv, dv) for k in ("track_pour", "track_track", "track_smd_pad") if (cv := _rule_sp(rules_info, rname, 1, k)) is not None and (dv := _rule_sp(rules_info, def_name, 1, k)) is not None and cv < dv - 0.1}
        if not tighter:
            continue
        bound = [rules_info["net_display_names"].get(nu, nu) for nu, rn in bindings.items() if rn == rname]
        b_gnd, b_non = [n for n in bound if is_ground_net_name(n)], [n for n in bound if not is_ground_net_name(n)]
        k0, (cv0, dv0) = next(iter(tighter.items()))
        if b_gnd and not b_non and (unbound_rf := sorted(disp for nu, disp in rf_u2d.items() if bindings.get(nu, "") != rname)):
            issues.append(CadDfmIssue(
                code="ASYMMETRIC_CUSTOM_RULE_BINDING", severity="WARNING", confidence="CONFIRMED", category="rf_si",
                message=f"自定义间距规则半边绑定失效：紧间距规则 '{rname}' ({k0}: {cv0:.3f} mil < 默认 '{def_name}' {dv0:.3f} mil) 仅绑定至地网 {b_gnd}，未绑定射频网络 {unbound_rf}；受 EasyEDA max(Rule_A,Rule_B) 限制该规则不会生效，请同步绑定 {unbound_rf}",
                net_name=unbound_rf[0],
                metrics={"custom_rule": rname, "default_rule": def_name, "bound_gnd_nets": b_gnd, "unbound_rf_nets": unbound_rf, "tighter_clearances_mil": {k: {"custom": round(v[0], 4), "default": round(v[1], 4)} for k, v in tighter.items()}},
            ))
        elif b_non and not b_gnd and (b_rf := [n for n in b_non if n.upper() in rf_u2d]):
            issues.append(CadDfmIssue(
                code="ASYMMETRIC_CUSTOM_RULE_BINDING", severity="WARNING", confidence="CONFIRMED", category="rf_si",
                message=f"自定义间距规则半边绑定失效：紧间距规则 '{rname}' ({k0}: {cv0:.3f} mil < 默认 {dv0:.3f} mil) 仅绑定至射频网 {b_rf}，未同步绑定 GND；CPWG 间距不会收紧，请同时绑定 GND",
                net_name=b_rf[0], metrics={"custom_rule": rname, "default_rule": def_name, "bound_rf_nets": b_rf, "unbound_gnd": True},
            ))
    return issues


# 7 & 8 (UPG-010a): Op-Amp Capacitive Load & High DC Gain
def _linear_opamp_channels(doc: PcbDocument, cid: str, comp_pins: dict[str, dict[str, str]], comp_pads: list[PadPrimitive]) -> tuple[list[dict[str, str]], bool]:
    ctext = _comp_text_upper(doc.components[cid])
    if _COMPARATOR_PART_RE.search(ctext) and not any(k in ctext for k in _OPAMP_KW):
        return [], False
    if (ch_fm := _extract_opamp_channels(doc, cid, comp_pins, comp_pads))[0]:
        return ch_fm
    if _SINGLE_OPAMP_RE.search(ctext) and max(len(comp_pads), len(comp_pins.get(cid, {}))) == 5:
        return [{"label": "CH1", "out": "4", "inm": "3", "inp": "1"}], False
    return [], False


def check_opamp_stability_and_dc_gain(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]],
    comp_pads_map: dict[str, list[PadPrimitive]], roles: dict[str, str],
) -> list[CadDfmIssue]:
    findings: list[CadDfmIssue] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp) or roles.get(cid) != "ic":
            continue
        channels, from_meta = _linear_opamp_channels(doc, cid, comp_pins, comp_pads_map.get(cid, []))
        if not channels:
            continue
        pmap, des, dev = comp_pins.get(cid, {}), comp.designator or cid, _extract_device_name(comp)
        vp, vm = _find_opamp_supply_nets(doc, cid, comp_pins, comp_pads_map.get(cid, []))
        is_single = is_ground_net_name(vm) and not (vp and (_infer_signed_dc_rail_voltage(vp)[0] or 0.0) < 0.0)

        for ch in channels:
            n_out, n_inm = pmap.get(ch["out"], ""), pmap.get(ch["inm"], "")
            if not n_out or is_ground_net_name(n_out):
                continue
            direct_caps = [
                (doc.components[oc].designator or oc, cv)
                for oc in sorted(net_to_comps.get(n_out, ()), key=lambda x: doc.components[x].designator or x)
                if oc != cid and roles.get(oc) == "capacitor" and not is_component_dnp(doc.components[oc])
                and any(is_ground_net_name(on) for on in comp_pins.get(oc, {}).values() if on and on != n_out)
                and (cv := parse_capacitance_farad(doc.components[oc])) is not None and cv > 0.0
            ]
            if (total_c := sum(c for _, c in direct_caps)) >= 10e-9:
                cap_des = [d for d, _ in direct_caps]
                findings.append(CadDfmIssue(
                    code="OPAMP_CAPACITIVE_LOAD_STABILITY_RISK", severity="CRITICAL" if total_c >= 100e-9 else "WARNING",
                    confidence="CONFIRMED" if from_meta else "NEEDS_MANUAL_CHECK", category="analog_circuit",
                    message=f"运放直驱容性负载自激风险：{des} ({dev}, {ch['label']}) 输出 Pin{ch['out']} ({n_out}) 未串隔离电阻 R_iso 直接挂接 {format_capacitance(total_c)} 对地电容 ({', '.join(cap_des)})，会吞噬相位裕度引发自激振荡！建议串联 10~47Ω R_iso",
                    designators=[des] + cap_des, net_name=n_out, location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={"device": dev, "channel": ch["label"], "total_direct_cap_nf": round(total_c * 1e9, 2), "cap_designators": cap_des, "unity_gain_follower": bool(n_inm and n_out == n_inm)},
                ))
            if not is_single or not n_inm or n_out == n_inm:
                continue
            r_fb_l, r_gnd_l = [], []
            for oc in net_to_comps.get(n_inm, ()):
                if oc != cid and roles.get(oc) == "resistor" and not is_component_dnp(doc.components[oc]) and (rv := parse_resistance_ohm(doc.components[oc])) is not None and rv > 0.0:
                    rnets, rdes = {n for n in comp_pins.get(oc, {}).values() if n}, doc.components[oc].designator or oc
                    if n_out in rnets:
                        r_fb_l.append((rdes, rv))
                    elif (dc_tgts := [n for n in rnets if n != n_inm and _is_dc_rail_or_vref_net(n)]):
                        r_gnd_l.append((rdes, rv, dc_tgts[0]))
            if r_fb_l and r_gnd_l:
                r_fb, r_gnd = 1.0 / sum(1.0 / rv for _, rv in r_fb_l), 1.0 / sum(1.0 / rv for _, rv, _ in r_gnd_l)
                if (dc_gain := 1.0 + r_fb / r_gnd) >= 20.0:
                    fb_des, gnd_des, ref_net = sorted(d for d, _ in r_fb_l), sorted(d for d, _, _ in r_gnd_l), r_gnd_l[0][2]
                    findings.append(CadDfmIssue(
                        code="OPAMP_HIGH_DC_GAIN_OFFSET_RISK", severity="WARNING",
                        confidence="CONFIRMED" if from_meta else "NEEDS_MANUAL_CHECK", category="analog_circuit",
                        message=f"单电源高直流增益失调风险：{des} ({dev}, {ch['label']}) 反馈电阻 {','.join(fb_des)} ({format_resistance(r_fb)}) 与直连 {ref_net} 的 {','.join(gnd_des)} ({format_resistance(r_gnd)}) 未串隔直电容，直流增益 {dc_gain:.1f}× (>=20×) 易将 Vos/Ib 放大至电源轨饱和！建议串联隔直电容",
                        designators=[des] + fb_des + gnd_des, net_name=n_out, location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"device": dev, "channel": ch["label"], "dc_gain": round(dc_gain, 2), "r_fb_ohm": round(r_fb, 2), "r_gnd_ohm": round(r_gnd, 2), "r_fb_designators": fb_des, "r_gnd_designators": gnd_des, "dc_ref_net": ref_net},
                    ))
    return findings


# 9 & 10 (UPG-010a): Coax High Series-R & Digital Header Missing GND
def _net_active_driver(doc: PcbDocument, net: str, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str]) -> str | None:
    for cid in sorted(net_to_comps.get(net, ()), key=lambda x: doc.components[x].designator or x):
        if is_component_dnp(comp := doc.components[cid]) or roles.get(cid) != "ic":
            continue
        pmeta, pmap = doc.component_pin_meta.get(cid, {}), comp_pins.get(cid, {})
        for pnum, pnet in pmap.items():
            if pnet == net:
                pn, pt = str(pmeta.get(pnum, {}).get("name") or "").strip().upper(), str(pmeta.get(pnum, {}).get("type") or "").strip().upper()
                if pt == "OUT" or ("OUT" in pn and "IN" not in pn) or pn in ("VO", "DAC_OUT", "AOUT"):
                    return comp.designator or cid
        if any(pmap.get(ch["out"]) == net for ch in _linear_opamp_channels(doc, cid, comp_pins, [])[0]):
            return comp.designator or cid
    return None


def check_output_port_high_series_impedance(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str]
) -> list[CadDfmIssue]:
    findings: list[CadDfmIssue] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp) or roles.get(cid) != "connector":
            continue
        ctext = _comp_text_upper(comp)
        if any(k in ctext for k in _CHIP_ANT_KW) or not (_is_rf_connector(comp, _extract_device_name(comp)) or _COAX_CONN_RE.search(ctext)):
            continue
        conn_des = comp.designator or cid
        for start_net in sorted({n for n in comp_pins.get(cid, {}).values() if n and not _is_dc_rail_or_vref_net(n)}):
            q: deque[tuple[str, list[tuple[str, str, float | None]]]] = deque([(start_net, [])])
            visited, hit = {start_net}, None
            while q and hit is None:
                cur, path = q.popleft()
                if path and (drv := _net_active_driver(doc, cur, comp_pins, net_to_comps, roles)) is not None:
                    if (hi_r := [p for p in path if p[1] == "resistor" and (p[2] or 0.0) >= 1000.0]):
                        rdes, _, rval = max(hi_r, key=lambda x: x[2] or 0.0)
                        hit = (rdes, drv, float(rval or 0.0))
                        break
                if len(path) >= 2:
                    continue
                for oc in net_to_comps.get(cur, ()):
                    if oc == cid or is_component_dnp(doc.components[oc]) or (orole := roles.get(oc, "other")) not in ("resistor", "capacitor"):
                        continue
                    onets = sorted({n for n in comp_pins.get(oc, {}).values() if n})
                    if len(onets) != 2 or any(_is_dc_rail_or_vref_net(n) for n in onets) or (nxt := onets[1] if onets[0] == cur else onets[0]) in visited:
                        continue
                    rv = parse_resistance_ohm(doc.components[oc]) if orole == "resistor" else None
                    if orole == "resistor" and (rv or 0.0) >= 1000.0 and any(
                        bc != oc and not is_component_dnp(doc.components[bc]) and {n for n in comp_pins.get(bc, {}).values() if n} == {cur, nxt}
                        and (roles.get(bc) == "capacitor" or (roles.get(bc) == "resistor" and (parse_resistance_ohm(doc.components[bc]) or 9999.0) < 100.0))
                        for bc in net_to_comps.get(cur, ())
                    ):
                        continue
                    visited.add(nxt)
                    q.append((nxt, path + [(doc.components[oc].designator or oc, orole, rv)]))
            if hit is not None:
                rdes, drv_des, r_ohm = hit
                loss_db = -20.0 * math.log10(50.0 / (50.0 + r_ohm))
                findings.append(CadDfmIssue(
                    code="OUTPUT_PORT_HIGH_SERIES_IMPEDANCE", severity="WARNING", confidence="CONFIRMED", category="analog_circuit",
                    message=f"同轴输出口高串联阻抗衰减风险：输出口 {conn_des} ({_extract_device_name(comp)}) 经高阻串联电阻 {rdes} ({format_resistance(r_ohm)} >= 1 kΩ) 由 {drv_des} 驱动，接 50Ω 仪器将产生 {loss_db:.1f} dB 衰减；建议改为 50Ω 源端匹配电阻",
                    designators=[conn_des, rdes, drv_des], net_name=start_net, location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    metrics={"connector": conn_des, "series_resistor": rdes, "series_resistance_ohm": round(r_ohm, 2), "driver_ic": drv_des, "attenuation_into_50ohm_db": round(loss_db, 2)},
                ))
    return findings


def _is_dig_tok(name: str) -> bool:
    u = re.sub(r"\s+", "", (name or "").strip().upper())
    return bool(u) and not is_ground_net_name(u) and not _is_power_net(u) and bool(
        _DIGITAL_BUS_TOKEN_RE.match(u) or any(_DIGITAL_BUS_TOKEN_RE.match(t) for t in re.split(r"[^A-Z0-9#]+", u) if t) or any(s in u for s in _DIGITAL_BUS_SUBSTR)
    )


def _describe_dig_sig(doc: PcbDocument, net: str, conn_cid: str, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str]) -> str | None:
    if not net or is_ground_net_name(net) or _is_power_net(net):
        return None
    if _is_dig_tok(net):
        return net
    nets_chk = [net] + [
        on for oc in net_to_comps.get(net, ()) if oc != conn_cid and roles.get(oc) == "resistor" and not is_component_dnp(doc.components[oc])
        and (rv := parse_resistance_ohm(doc.components[oc])) is not None and rv <= 1000.0
        for on in comp_pins.get(oc, {}).values() if on and on != net and not _is_dc_rail_or_vref_net(on)
    ]
    for cn in nets_chk:
        for ic_cid in net_to_comps.get(cn, ()):
            if ic_cid != conn_cid and roles.get(ic_cid) in ("ic", "mcu_soc") and not is_component_dnp(doc.components[ic_cid]):
                pmeta = doc.component_pin_meta.get(ic_cid, {})
                for pnum, pnet in comp_pins.get(ic_cid, {}).items():
                    if pnet == cn and _is_dig_tok(pname := str(pmeta.get(pnum, {}).get("name") or "").strip()):
                        return f"{net}({doc.components[ic_cid].designator or ic_cid}.{pname})"
    return None


def check_digital_connector_missing_gnd_return(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]],
    comp_pads_map: dict[str, list[PadPrimitive]], roles: dict[str, str],
) -> list[CadDfmIssue]:
    findings: list[CadDfmIssue] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if is_component_dnp(comp) or roles.get(cid) != "connector":
            continue
        ctext = _comp_text_upper(comp)
        if _is_rf_connector(comp, _extract_device_name(comp)) or _COAX_CONN_RE.search(ctext) or any(k in ctext for k in _CHIP_ANT_KW):
            continue
        pmap = comp_pins.get(cid, {})
        pin_cnt, nets = max(len(pmap), len(comp_pads_map.get(cid, []))), [n for n in pmap.values() if n]
        if pin_cnt < 3 or not nets or any(is_ground_net_name(n) for n in nets):
            continue
        if len(sigs := [s for n in dict.fromkeys(nets) if (s := _describe_dig_sig(doc, n, cid, comp_pins, net_to_comps, roles)) is not None]) >= 2:
            des = comp.designator or cid
            findings.append(CadDfmIssue(
                code="DIGITAL_CONNECTOR_MISSING_GND_RETURN", severity="WARNING", confidence="CONFIRMED", category="boot_interface",
                message=f"数字总线接口缺失参考地引脚：连接器 {des} ({_extract_device_name(comp)}, {pin_cnt} Pin) 引出 {len(sigs)} 根数字信号 ({', '.join(sigs[:6])}) 却无任何 GND 引脚，高速回流被迫绕行远程地线，建议增加 GND 引脚",
                designators=[des], net_name=next((n for n in nets if not _is_power_net(n)), nets[0]),
                location_mil=(round(comp.x, 1), round(comp.y, 1)), metrics={"pin_count": pin_cnt, "digital_bus_signals": sigs, "gnd_pin_count": 0},
            ))
    return findings


# 11 (UPG-012b): SPARSE_GND_STITCHING_VIAS
def check_sparse_gnd_stitching_vias(
    doc: PcbDocument, board_poly: Polygon | None, pad_to_comp: dict[str, str], roles: dict[str, str]
) -> list[CadDfmIssue]:
    cu_layers = doc.copper_layer_ids() or [1, 2]
    if board_poly is None or board_poly.is_empty or len(cu_layers) < 2 or (b_area := float(board_poly.area)) < 100000.0:
        return []
    gnd_vias = [v for v in doc.vias.values() if is_ground_net_name(v.net_name)]
    area_mm2 = b_area * _MIL2_TO_MM2
    if not gnd_vias or (len(gnd_vias) / max(area_mm2, 1.0)) >= (1.0 / 250.0):
        return []
    sub_layers = []
    for lid in cu_layers:
        if (gg := build_layer_any_ground_geometry(doc, lid)).is_empty:
            continue
        eff = float(gg.area)
        if eff > b_area:
            try:
                eff = float(gg.intersection(board_poly).area)
            except (GEOSException, ValueError):
                eff = min(eff, b_area)
        if eff >= 0.30 * b_area and eff >= 100000.0:
            sub_layers.append(lid)
    if len(sub_layers) < 2:
        return []

    vpts = [Point(v.center_x, v.center_y) for v in gnd_vias]
    vtree = STRtree(vpts)
    worst_d, worst_ref, worst_des, worst_loc = 0.0, "", "", None
    for p in doc.pads.values():
        if p.layer_id not in (1, 2) or _pad_has_hole(p) or not is_ground_net_name(p.net_name):
            continue
        cid = pad_to_comp.get(p.id, "")
        if cid in doc.components and not is_component_dnp(doc.components[cid]) and roles.get(cid) in ("ic", "ldo", "dcdc", "capacitor"):
            pt = Point(p.center_x, p.center_y)
            if (d := float(pt.distance(vpts[int(vtree.nearest(pt))]))) > worst_d:
                worst_d, worst_des = d, doc.components[cid].designator or cid
                worst_ref, worst_loc = (f"{worst_des}.{p.num}" if p.num else worst_des), (round(p.center_x, 1), round(p.center_y, 1))
    if not (len(gnd_vias) <= 3 or worst_d > 300.0):
        return []
    mm2_per_via, bc = area_mm2 / len(gnd_vias), board_poly.centroid
    pad_note = f"，最远芯片/电容地焊盘 {worst_ref} 距最近地孔 {worst_d:.1f} mil ({worst_d * MIL_TO_MM:.1f} mm)" if worst_ref else ""
    return [CadDfmIssue(
        code="SPARSE_GND_STITCHING_VIAS", severity="WARNING", confidence="CONFIRMED", category="emc_grounding",
        message=f"多层地平面缝合过孔稀疏：板面积 {area_mm2:.0f} mm² 存在 {len(sub_layers)} 层大面积地铜，但全板仅 {len(gnd_vias)} 颗 GND 过孔 ({mm2_per_via:.0f} mm²/孔，低于 1 孔/250 mm²){pad_note}；建议按 <=300~500 mil 间距补充 GND 缝合孔",
        designators=[worst_des] if worst_des else [], net_name="GND", location_mil=worst_loc or (round(bc.x, 1), round(bc.y, 1)),
        metrics={"gnd_via_count": len(gnd_vias), "board_area_mm2": round(area_mm2, 1), "mm2_per_gnd_via": round(mm2_per_via, 1), "gnd_layers": sub_layers, "worst_smd_gnd_pad": worst_ref or None, "worst_smd_gnd_pad_dist_mil": round(worst_d, 1) if worst_ref else None},
    )]


# 12 (UPG-013a): PORT_LABEL_SILKSCREEN_MISPLACED & BOM_FOOTPRINT_INCONSISTENCY
_GENERIC_RAIL_PORT_LABELS = frozenset({"GND", "AGND", "DGND", "5V", "+5V", "3V3", "+3V3", "3.3V", "VCC", "VDD", "VBUS", "2.5V", "12V", "+12V"})


def _string_text_polygon(data: dict[str, Any]) -> Polygon | None:
    txt = str(data.get("text") or "").strip()
    xv = data.get("x") if data.get("x") is not None else data.get("positionX")
    yv = data.get("y") if data.get("y") is not None else data.get("positionY")
    if not txt or xv is None or yv is None:
        return None
    x, y = _sf(xv), _sf(yv)
    fs, sw, ang = max(15.0, _sf(data.get("fontSize"), 45.0)), max(3.0, _sf(data.get("strokeWidth"), 6.0)), _sf(data.get("angle"))
    gw = sum(fs * (0.95 if ord(c) > 127 else (0.72 if c.upper() in ("W", "M") else (0.38 if c.upper() in ("I", "1", ".", "-", ":", "'") else 0.62))) for c in txt)
    w, h = max(fs * 0.60 + sw * 0.5, gw + sw * 0.5), fs * 0.96 + sw * 0.4
    ro = data.get("origin", "LEFT_BOTTOM")
    orig = _ORIGIN_INT_MAP.get(int(ro), "LEFT_BOTTOM") if isinstance(ro, int) else str(ro or "LEFT_BOTTOM").upper()
    lx0, lx1 = (-0.5 * w, 0.5 * w) if ("CENTER" in orig and "LEFT" not in orig and "RIGHT" not in orig) else ((-w, 0.0) if "RIGHT" in orig else (0.0, w))
    ly0, ly1 = (-h, 0.0) if "TOP" in orig else ((-0.5 * h, 0.5 * h) if ("MIDDLE" in orig or orig == "CENTER") else (0.0, h))
    if bool(data.get("mirror")):
        lx0, lx1 = -lx1, -lx0
    ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    poly = Polygon([(x + lx * ca - ly * sa, y + lx * sa + ly * ca) for lx, ly in ((lx0, ly0), (lx1, ly0), (lx1, ly1), (lx0, ly1))])
    return poly if (not poly.is_empty and poly.is_valid) else None


def check_port_label_silkscreen_and_bom_footprint(
    doc: PcbDocument, board_poly: Polygon | None, comp_pins: dict[str, dict[str, str]],
    comp_pads_map: dict[str, list[PadPrimitive]], pad_geom_cache: dict[str, BaseGeometry], roles: dict[str, str],
) -> list[CadDfmIssue]:
    issues: list[CadDfmIssue] = []
    strings_by_layer: dict[int, list[tuple[str, str, str, Polygon, tuple[float, float]]]] = defaultdict(list)
    port_layers: set[int] = set()
    for (rtype, rid), rec in doc.compacted_records.items():
        if rtype == "STRING" and isinstance(rec.data, dict) and (lid := int(rec.data.get("layerId", 0) or 0)) in (3, 4):
            if (txt := str(rec.data.get("text") or "").strip()) and (poly := _string_text_polygon(rec.data)) is not None:
                u_txt = re.sub(r"\s+", "", txt.upper())
                xv = rec.data.get("x") if rec.data.get("x") is not None else rec.data.get("positionX")
                yv = rec.data.get("y") if rec.data.get("y") is not None else rec.data.get("positionY")
                strings_by_layer[lid].append((rid, txt, u_txt, poly, (_sf(xv), _sf(yv))))
                if _PORT_LABEL_RE.match(u_txt):
                    port_layers.add(lid)

    if port_layers:
        conn_pts: dict[str, list[tuple[str, float, float]]] = defaultdict(list)
        for cid, comp in doc.components.items():
            if is_component_dnp(comp) or roles.get(cid) != "connector":
                continue
            des, cpads = comp.designator or cid, comp_pads_map.get(cid, [])
            for p in cpads:
                if (pn := (p.net_name or "").strip()):
                    conn_pts[pn.upper()].append((des, p.center_x, p.center_y))
            if not cpads:
                for pn in set(comp_pins.get(cid, {}).values()):
                    if pn:
                        conn_pts[pn.strip().upper()].append((des, comp.x, comp.y))
        board_inset = board_poly.buffer(-10.0) if (board_poly is not None and not board_poly.is_empty and board_poly.area > 40000.0) else None
        emitted_silk = 0
        for slid in sorted(port_layers):
            items, cu_lid = strings_by_layer[slid], (1 if slid == 3 else 2)
            pgeoms = [_get_pad_geom(p, pad_geom_cache) for p in doc.pads.values() if p.layer_id in (cu_lid, 12)]
            ptree, sgeoms = (STRtree(pgeoms) if pgeoms else None), [it[3] for it in items]
            stree = STRtree(sgeoms) if len(sgeoms) >= 2 else None
            for idx, (rid, txt, u_txt, poly, anchor) in enumerate(items):
                if emitted_silk >= 12 or not _PORT_LABEL_RE.match(u_txt):
                    continue
                reasons, metrics, matched_des = [], {"text": txt, "layer_id": slid, "string_id": rid}, []
                if ptree is not None and len(hits := ptree.query(poly, predicate="intersects")) > 0 and (ov_a := float(poly.intersection(unary_union([pgeoms[int(h)] for h in hits])).area)) >= 5.0:
                    reasons.append(f"压盖裸铜焊盘 ({ov_a:.0f} mil²)")
                    metrics["pad_overlap_mil2"] = round(ov_a, 1)
                if board_poly is not None and not board_poly.is_empty:
                    if not board_poly.contains(poly) and (out_a := float(poly.difference(board_poly).area)) >= 5.0:
                        reasons.append(f"越出板框外 ({out_a:.0f} mil²)")
                        metrics["outside_board_mil2"] = round(out_a, 1)
                    elif board_inset is not None and not board_inset.is_empty and not board_inset.contains(poly) and (edge_d := float(poly.distance(board_poly.exterior))) < 10.0:
                        reasons.append(f"距板边过近 ({edge_d:.1f} mil < 10 mil)")
                        metrics["edge_distance_mil"] = round(edge_d, 1)
                if stree is not None and (coll := [items[int(h)][1] for h in stree.query(poly, predicate="intersects") if int(h) != idx and float(poly.intersection(sgeoms[int(h)]).area) >= 10.0]):
                    reasons.append(f"与丝印 '{','.join(coll[:3])}' 重叠冲突")
                    metrics["collides_with"] = coll[:4]
                if (cands := [c for al in _PORT_LABEL_ALIASES.get(u_txt, (u_txt,)) for c in conn_pts.get(al, ())]):
                    tc = poly.centroid
                    best_c = min(cands, key=lambda c: min(math.hypot(anchor[0] - c[1], anchor[1] - c[2]), math.hypot(tc.x - c[1], tc.y - c[2])))
                    d_eff = min(math.hypot(anchor[0] - best_c[1], anchor[1] - best_c[2]), math.hypot(tc.x - best_c[1], tc.y - best_c[2]))
                    near_same_net_pad = False
                    if d_eff > 250.0 and u_txt in _GENERIC_RAIL_PORT_LABELS:
                        alias_set = set(_PORT_LABEL_ALIASES.get(u_txt, (u_txt,)))
                        near_same_net_pad = any(
                            (p.net_name or "").strip().upper() in alias_set
                            and min(math.hypot(anchor[0] - p.center_x, anchor[1] - p.center_y), math.hypot(tc.x - p.center_x, tc.y - p.center_y)) <= 160.0
                            for p in doc.pads.values()
                        )
                    if d_eff > 250.0 and not near_same_net_pad:
                        reasons.append(f"距对应接口 {best_c[0]} 过远 ({d_eff:.0f} mil > 250 mil)")
                        matched_des.append(best_c[0])
                        metrics["nearest_connector"], metrics["distance_to_connector_mil"] = best_c[0], round(d_eff, 1)
                if reasons:
                    emitted_silk += 1
                    tc = poly.centroid
                    issues.append(CadDfmIssue(
                        code="PORT_LABEL_SILKSCREEN_MISPLACED", severity="WARNING", confidence="CONFIRMED", category="layout_silkscreen",
                        message=f"端口丝印标注异常：Layer {slid} 自由丝印 '{txt}' @ ({anchor[0]:.0f}, {anchor[1]:.0f}) mil {'；'.join(reasons)}，建议调整字号并移至对应端口旁",
                        designators=matched_des, net_name=u_txt if u_txt in conn_pts else "", location_mil=(round(tc.x, 1), round(tc.y, 1)), metrics=metrics,
                    ))

    by_sp: dict[str, list[tuple[str, str, tuple[float, float]]]] = defaultdict(list)
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if not is_component_dnp(comp):
            sp, fp = str(comp.attrs.get("Supplier Part") or "").strip().upper(), str(comp.attrs.get("FootprintName") or "").strip()
            if sp and not sp.startswith("={") and sp != "-" and fp and not fp.startswith("={"):
                by_sp[sp].append((comp.designator or cid, fp, (round(comp.x, 1), round(comp.y, 1))))
    emitted_bom = 0
    for sp, entries in sorted(by_sp.items()):
        fp_groups: dict[str, list[str]] = defaultdict(list)
        for des, fp, _ in entries:
            fp_groups[fp].append(des)
        if len(fp_groups) >= 2 and emitted_bom < 15:
            emitted_bom += 1
            all_des = [des for des, _, _ in entries]
            summary = " vs ".join(f"{','.join(ds)}={fp}" for fp, ds in sorted(fp_groups.items()))
            issues.append(CadDfmIssue(
                code="BOM_FOOTPRINT_INCONSISTENCY", severity="INFO", confidence="CONFIRMED", category="dfm_manufacturability",
                message=f"同料号封装不一致：器件 {', '.join(all_des[:8])} 共用相同 LCSC 料号 {sp}，却分配了不同封装 ({summary})，建议统一封装库",
                designators=all_des[:15], location_mil=entries[0][2],
                metrics={"supplier_part": sp, "footprints": {fp: ds for fp, ds in sorted(fp_groups.items())}},
            ))
    return issues


def check_jlcpcb_via_and_pth_annular_rings(doc: PcbDocument, pad_to_comp: dict[str, str]) -> list[CadDfmIssue]:
    """Audit VIA and PTH PAD annular rings/drills separately against official JLCPCB capabilities."""
    return [CadDfmIssue(**item) for item in audit_jlcpcb_via_and_pth_rules(doc, pad_to_comp)]


def run_cad_dfm_and_analog_interface_audit(doc: PcbDocument) -> list[CadDfmIssue]:
    """Run all 13 universal deterministic CAD/DFM, clearance DRC, JLCPCB via/PTH, rule-binding & analog/interface checks."""
    board_poly = build_board_outline_polygon(doc)
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    pad_to_comp, comp_pads_map = _build_pad_to_comp(doc)
    roles = {cid: _classify_role(doc, cid, comp_pins) for cid in doc.components}
    rules_info = _parse_safe_rules_and_selectors(doc)
    pad_geom_cache: dict[str, BaseGeometry] = {}
    has_floating = any(not (v.net_name or "").strip() for v in doc.vias.values())
    has_custom = bool(rules_info["default_rule"] and any(rn and rn != rules_info["default_rule"] for rn in rules_info["net_safe_bindings"].values()))
    rf_nets = _collect_rf_signal_nets(doc, comp_pins) if (has_floating or has_custom) else set()
    return (
        check_missing_board_outline(doc, board_poly)
        + check_floating_unassigned_vias(doc, rf_nets)
        + check_unplugged_via_in_smd_pad(doc, pad_to_comp, pad_geom_cache)
        + check_copper_clearance_drc(doc, pad_to_comp, pad_geom_cache, rules_info)
        + check_solder_mask_opening_bridge_risk(doc, pad_to_comp, pad_geom_cache)
        + check_asymmetric_custom_rule_binding(rules_info, rf_nets)
        + check_opamp_stability_and_dc_gain(doc, comp_pins, net_to_comps, comp_pads_map, roles)
        + check_output_port_high_series_impedance(doc, comp_pins, net_to_comps, roles)
        + check_digital_connector_missing_gnd_return(doc, comp_pins, net_to_comps, comp_pads_map, roles)
        + check_sparse_gnd_stitching_vias(doc, board_poly, pad_to_comp, roles)
        + check_port_label_silkscreen_and_bom_footprint(doc, board_poly, comp_pins, comp_pads_map, pad_geom_cache, roles)
        + check_jlcpcb_via_and_pth_annular_rings(doc, pad_to_comp)
        + _v45_layout_quality(doc, pad_to_comp, board_poly)
    )


def _v45_layout_quality(doc: PcbDocument, pad_to_comp: dict[str, str], board_poly: Any) -> list[CadDfmIssue]:
    """v4.5 craftsmanship rules (acute copper, pad-exit/bridge, HS layer sync, Kelvin) — thin delegate."""
    from .layout_quality_rules import run_v45_layout_quality_audit

    return run_v45_layout_quality_audit(doc, pad_to_comp, board_poly)
