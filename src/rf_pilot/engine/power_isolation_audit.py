"""Universal Power, Isolation, Diode-vs-SMA, Cap Voltage Cliff, Power-Switch Thermal & Multi-Label Wire Engine.

Zero board-specific or designator-specific hardcoding — purely metadata, electrical topology,
MPN decoding, and schematic connectivity rules:
1. Galvanic isolation component & boundary detection (`is_isolated_component`, `find_isolation_boundaries`).
2. Diode `SMA`/`SMB`/`SMC` (`DO-214AC/AB/AA`) vs RF coaxial `SMA` discriminator (`is_diode_not_rf_sma`).
3. Same-bus capacitor voltage-rating cliff check (`parse_capacitor_voltage_v`, `check_same_net_cap_voltage_cliff`).
4. Discrete power MOSFET / IGBT thermal assessment helper (`classify_power_switch_thermal_devices`).
5. Multi-label same-wire schematic detection (`detect_sch_multi_label_same_wire`, `build_sch_multi_label_findings`).
"""

from __future__ import annotations

import json
import math
import re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from typing import Any

from shapely.geometry import Point

from rf_pilot.eprj3.geometry import is_ground_net_name, pad_to_geometry
from rf_pilot.eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument
from rf_pilot.eprj3.sch_parser import (
    SchematicDocument, _point_on_segment, filter_symbol_pins_for_component, transform_symbol_pin,
)
from .passive_value_parser import _decode_eia_digit_code, is_component_dnp, parse_capacitor_voltage_rating

RULE_ISOLATED_GROUND_BOUNDARY = "ISOLATED_GROUND_BOUNDARY_DETECTED"
RULE_CAP_VOLTAGE_CLIFF = "CAP_SAME_RAIL_VOLTAGE_CLIFF"
RULE_SCH_MULTI_LABEL_SAME_WIRE = "SCH_MULTI_LABEL_SAME_WIRE"
RULE_SCH_POWER_GROUND_SHORT_SAME_WIRE = "SCH_POWER_GROUND_SHORT_SAME_WIRE"


@dataclass
class PowerIsolationFinding:
    """Finding schema 1:1 compatible with `PreflightFinding`."""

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


def _unwrap_text(raw: Any) -> str:
    if raw is None:
        return ""
    s = str(raw).strip()
    if not s or s.startswith("={"):
        return ""
    if s.startswith("{"):
        try:
            obj = json.loads(s)
            if isinstance(obj, dict) and obj.get("name"):
                nm = str(obj["name"]).strip()
                return "" if nm.startswith("={") else nm
        except (json.JSONDecodeError, TypeError):
            pass
    return s


def _extract_dev_name(comp: ComponentPrimitive) -> str:
    for key in ("DeviceName", "DeviceTitle", "Manufacturer Part", "LCSC Part Name", "Name"):
        if txt := _unwrap_text(comp.attrs.get(key)):
            return txt
    return str(comp.designator or comp.id)


_META_KEYS = (
    "Manufacturer Part", "DeviceName", "DeviceTitle", "LCSC Part Name", "Value", "Name",
    "Comment", "FootprintName", "Supplier Footprint", "Package", "Description", "Manufacturer", "3D Model Title",
)


def _comp_metadata_upper(comp: ComponentPrimitive) -> str:
    parts = [_extract_dev_name(comp)] + [t for k in _META_KEYS if (t := _unwrap_text(comp.attrs.get(k)))]
    if isinstance(comp.attrs.get("DeviceTags"), list):
        parts.extend(str(t) for t in comp.attrs["DeviceTags"] if t)
    return " ".join(parts).upper()


def _natural_des_key(des: str) -> tuple[str, int, str]:
    m = re.match(r"^([A-Za-z]+)(\d+)(.*)$", des.strip())
    return (m.group(1).upper(), int(m.group(2)), m.group(3)) if m else (des.upper(), 0, "")


# ---------------------------------------------------------------------------
# 1. Galvanic Isolation Component & Boundary Detection
# ---------------------------------------------------------------------------

_ISOLATED_GATE_DRIVER_RE = re.compile(
    r"(?<![A-Z0-9])(?:UCC21[2357]\d\d|UCC53\d\d|SI82[367]\d|ISO5\d{3}|ADUM4[12]\d\d|ADUM322\d|"
    r"NSI6[68]\d\d|BTD5350|BTD21520|1EDI\d+|2ED[FS]\d+|ACPL-?(?:33\d|W34\d|P34\d)|TLP(?:250|350|575\d)|HCPL-?3120)"
    r"|隔离式?[^\s]{0,6}(?:双通道|单通道)?栅极驱动|隔离驱动|ISOLATED[\s_-]+(?:GATE[\s_-]+)?DRIVER",
    re.IGNORECASE,
)
_OPTOCOUPLER_RE = re.compile(
    r"(?<![A-Z0-9])(?:PC817|EL817|LTV-?817|EL357|PC357|KPC357|TLP(?:521|185|291|785|281|181|236\d)|"
    r"6N13[567]|HCPL-?[A-Z0-9]{2,}|MOC30\d\d|FOD\d{3,4}|PS2[58]01)(?![0-9])"
    r"|\bOPTO(?:COUPLER|ISOLATOR)?\b|光耦|光电耦合器",
    re.IGNORECASE,
)
_DIGITAL_ISOLATOR_RE = re.compile(
    r"(?<![A-Z0-9])(?:ADUM[12356]\d{2,3}|ISO[167]\d{3}|CA-?IS[23]\d{3}|NSI8[12]\d\d|SI8[46]\d\d|MAX1[24]93\d|MAX224\d\d|IL71\d)"
    r"|\bNVE\b|数字隔离|隔离器|DIGITAL[\s_-]+ISOLATOR|GALVANIC[\s_-]+ISOLATOR",
    re.IGNORECASE,
)
_ISOLATED_DCDC_RE = re.compile(
    r"(?<![A-Z0-9])(?:[BFAE](?:0503|0505|0509|0512|0515|0524|1205|1209|1212|1215|1505|1512|1515|2405|2412|2415|2424)"
    r"(?:[SLD]|LS|LD|XT|MT)(?:-?\d+(?:\.\d+)?W|(?![A-Z0-9]))|"
    r"WRB\d{4}|URB\d{4}|IB(?:05|12|24)\d{2}(?:[SLD]|LS|LD)(?:-?\d+(?:\.\d+)?W|(?![A-Z0-9]))|PWRM-TH_BXXXXS)"
    r"|MORNSUN.*(?:B\d{4}|F\d{4}|A\d{4}|E\d{4}|WRB|URB|IB\d{2}|隔离|ISOLAT)|隔离电源|隔离式?[\s_-]*DC-?DC|ISOLATED[\s_-]+(?:DC-?DC|POWER)",
    re.IGNORECASE,
)
_TRANSFORMER_DES_RE = re.compile(r"^(?:T|TR)\d+[A-Z]?$", re.IGNORECASE)
_TRANSFORMER_TEXT_RE = re.compile(
    r"(?:ISOLATION|PULSE|FLYBACK|LAN)[\s_-]+TRANSFORMER|\bTRANSFORMER\b|隔离变压器|脉冲变压器|高频变压器|网络变压器|变压器",
    re.IGNORECASE,
)


def classify_isolation_kind(comp: ComponentPrimitive, *, comp_pins: dict[str, dict[str, str]] | None = None) -> str:
    """Return galvanic isolation kind string or ``''`` if not a galvanic isolator."""
    if is_component_dnp(comp):
        return ""
    meta = _comp_metadata_upper(comp)
    if _ISOLATED_GATE_DRIVER_RE.search(meta):
        return "isolated_gate_driver"
    if _ISOLATED_DCDC_RE.search(meta):
        return "isolated_dcdc"
    if _DIGITAL_ISOLATOR_RE.search(meta):
        return "digital_isolator"
    if _OPTOCOUPLER_RE.search(meta):
        return "optocoupler"
    des_u = (comp.designator or "").strip().upper()
    is_xfmr_des = bool(_TRANSFORMER_DES_RE.match(des_u)) and not des_u.startswith(("TP", "TVS"))
    is_xfmr_txt = bool(_TRANSFORMER_TEXT_RE.search(meta))
    if is_xfmr_des or is_xfmr_txt:
        if comp_pins is not None and comp.id in comp_pins:
            pmap = comp_pins[comp.id]
            if len({n.strip().upper() for n in pmap.values() if n and is_ground_net_name(n)}) >= 2 or (is_xfmr_txt and len(pmap) >= 4):
                return "isolation_transformer"
        elif is_xfmr_txt:
            return "isolation_transformer"
    return ""


def is_isolated_component(comp: ComponentPrimitive, *, comp_pins: dict[str, dict[str, str]] | None = None) -> bool:
    """Universally detect whether `comp` provides galvanic isolation."""
    return bool(classify_isolation_kind(comp, comp_pins=comp_pins))


def find_isolation_boundaries(doc: PcbDocument, comp_pins: dict[str, dict[str, str]] | None = None) -> dict[str, Any]:
    """Identify all galvanic isolators and the distinct ground-domain pairs they bridge."""
    if comp_pins is None:
        from .rf_chain import _build_comp_net_maps

        comp_pins, net_to_comps = _build_comp_net_maps(doc)
    else:
        net_to_comps: dict[str, set[str]] = defaultdict(set)
        for cid, pmap in comp_pins.items():
            for n in pmap.values():
                if n:
                    net_to_comps[n].add(cid)

    isolator_kinds = {cid: k for cid, c in doc.components.items() if (k := classify_isolation_kind(c, comp_pins=comp_pins))}
    isolator_cids = set(isolator_kinds.keys())
    non_iso_gnds: dict[str, set[str]] = defaultdict(set)
    for cid, pmap in comp_pins.items():
        if cid not in isolator_cids:
            for n in pmap.values():
                if n and is_ground_net_name(n):
                    non_iso_gnds[cid].add(n.strip().upper())

    boundaries: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for cid in sorted(isolator_cids, key=lambda x: (doc.components[x].designator or x)):
        comp, pmap = doc.components[cid], comp_pins.get(cid, {})
        doms = {n.strip().upper() for n in pmap.values() if n and is_ground_net_name(n)}
        if len(doms) < 2:
            for n in pmap.values():
                if n and not is_ground_net_name(n):
                    for peer_cid in net_to_comps.get(n, ()):
                        if peer_cid not in isolator_cids:
                            doms.update(non_iso_gnds.get(peer_cid, ()))
        dom_list = sorted(doms)
        if len(dom_list) < 2:
            continue
        rec = {
            "comp_id": cid, "designator": comp.designator or cid, "device_name": _extract_dev_name(comp),
            "kind": isolator_kinds[cid], "location_mil": (round(comp.x, 1), round(comp.y, 1)),
        }
        for i in range(len(dom_list)):
            for j in range(i + 1, len(dom_list)):
                boundaries[(dom_list[i], dom_list[j])].append(rec)
    return {"isolator_cids": isolator_cids, "isolator_kinds": isolator_kinds, "boundaries": dict(boundaries)}


def is_purely_isolated_ground_topology(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], roles: dict[str, str],
    gnd_domains: dict[str, str], bridges: list[dict[str, Any]],
) -> tuple[bool, list[str]]:
    """Return `(True, isolator_designators)` ONLY when all ground domains are isolated with zero non-isolated coupling."""
    if bridges or len(gnd_domains) < 2:
        return False, []
    from .pi_emc import _is_power_net

    iso_info = find_isolation_boundaries(doc, comp_pins)
    iso_cids, iso_bounds = iso_info["isolator_cids"], iso_info["boundaries"]
    if not iso_bounds:
        return False, []

    comp_gnds: dict[str, set[str]] = defaultdict(set)
    net_to_comps: dict[str, set[str]] = defaultdict(set)
    for cid, pmap in comp_pins.items():
        if cid in doc.components and is_component_dnp(doc.components[cid]):
            continue
        for n in pmap.values():
            if n:
                net_to_comps[n].add(cid)
                if is_ground_net_name(n):
                    comp_gnds[cid].add(n.strip().upper())

    if any(len(gs) >= 2 and cid not in iso_cids and roles.get(cid, "other") in ("ic", "ldo", "dcdc", "transistor", "connector", "other") for cid, gs in comp_gnds.items()):
        return False, []
    if any(len({g for c in cids if c not in iso_cids for g in comp_gnds.get(c, ())}) >= 2 for net, cids in net_to_comps.items() if net and not is_ground_net_name(net) and not _is_power_net(net)):
        return False, []
    adj: dict[str, set[str]] = defaultdict(set)
    for u_a, u_b in iso_bounds:
        adj[u_a].add(u_b)
        adj[u_b].add(u_a)
    all_doms = set(gnd_domains.keys())
    if not (all_doms <= set(adj.keys())):
        return False, []
    seen, stack = {next(iter(all_doms))}, [next(iter(all_doms))]
    while stack:
        for nxt in adj.get(stack.pop(), ()):
            if nxt not in seen:
                seen.add(nxt)
                stack.append(nxt)
    if seen != all_doms:
        return False, []
    return True, sorted({r["designator"] for recs in iso_bounds.values() for r in recs}, key=_natural_des_key)


# ---------------------------------------------------------------------------
# 2. Diode SMA/SMB/SMC (DO-214AC/AB/AA) vs RF Coaxial SMA Discriminator
# ---------------------------------------------------------------------------

_RF_COAX_EXPLICIT_RE = re.compile(
    r"(?:SM[ABC][-_][KJ][A-Z0-9]*|SM[ABC]K(?:[A-Z]|$|[^A-Z0-9])|RP-?SMA|SMA[-_](?:TH|EDGE|END|RF|JACK|PLUG|CON|PCB)|"
    r"COAX|同轴|射频连接器|射频座|天线座|END[-_]?LAUNCH|RECEPTACLE|RF[-_]?CON|ANT[-_]?CON|IPEX|BWIPX|U\.?FL|MMCX|\bMCX\b|\bBNC\b)",
    re.IGNORECASE,
)
_DIODE_DES_RE = re.compile(r"^(?:D|VD|TVS|ZD|CR|BR|Z)(?:\d+[A-Z]?|_[A-Z0-9_]+)$", re.IGNORECASE)
_CONN_DES_RE = re.compile(r"^(?:J|P|CON|CN|HDR|ANT|RF|SMA|X)\d*", re.IGNORECASE)
_DIODE_ARRAY_OR_BRIDGE_RE = re.compile(
    r"(?<![A-Z0-9])(?:TVS|ESD|USBLC|SRV05|RCLAMP|TPD[24]E|PESD|PRTR|AZ10|MB\d+S|ABS\d+|DB\d{3}|BAV99|BAT54[ASC])|整流桥|二极管阵列|静电保护",
    re.IGNORECASE,
)
_DIODE_FAMILY_RE = re.compile(
    r"(?<![A-Z0-9])(?:SS[1235][2-9]|SK[1235][2-9]|B5819|1N400[1-7]|1N4148|1N58\d\d|1N54\d\d|"
    r"MBR[S0-9]\w*|US[123][A-Z]\b|ES[123][A-Z]\b|RS[123][A-Z]\b|S[123][A-M]\b|SM[ABCDF]J\d|P[46]SM[AB]|SMF\d|"
    r"BZT52|BZX84|MMBD\d|BAT54|BAS(?:16|21)|HER\d{3}|FR\d{3}|DO-?214A[ABC]|DO-?214|SOD-?\d{3})"
    r"|二极管|肖特基|整流管|快恢复|稳压管|\bDIODE\b|\bSCHOTTKY\b|\bRECTIFIER\b|\bZENER\b",
    re.IGNORECASE,
)
_DIODE_SMALL_PKG_RE = re.compile(r"(?<![A-Z0-9])(?:SM[BC][-_]L\d|SMA[-_]L\d|\bSMB\b|\bSMC\b)", re.IGNORECASE)
_DIODE_M_SERIES_RE = re.compile(r"(?<![A-Z0-9])M[1-7](?![A-Z0-9])", re.IGNORECASE)
_BARE_SMA_FP_RE = re.compile(r"^SMA(?:[-_](?:L\d.*|SMD|FD|DO-?214.*))?$", re.IGNORECASE)


def is_diode_not_rf_sma(
    comp: ComponentPrimitive,
    pad_count: int | None = None,
    role: str | None = None,
    pin_nets: dict[str, str] | None = None,
) -> bool:
    """Return True when `comp` is a diode/TVS/rectifier (e.g. DO-214AC `SMA`), NOT an RF SMA/SMB/SMC coax jack."""
    role_l = (role or "").strip().lower()
    if role_l in ("diode", "tvs", "tvs_esd", "led"):
        return True
    des_u = (comp.designator or "").strip().upper()
    meta = _comp_metadata_upper(comp)
    if _RF_COAX_EXPLICIT_RE.search(meta):
        return False
    eff_pads = pad_count if pad_count is not None else (len(pin_nets) if pin_nets is not None else None)
    has_gnd = bool(pin_nets and any(is_ground_net_name(n) for n in pin_nets.values() if n))
    is_diode_des = bool(_DIODE_DES_RE.match(des_u))
    is_diode_arr = bool(_DIODE_ARRAY_OR_BRIDGE_RE.search(meta))
    if eff_pads is not None and (eff_pads >= 5 or (eff_pads >= 4 and has_gnd)) and not (is_diode_des or is_diode_arr):
        return False
    fp_u = _unwrap_text(comp.attrs.get("FootprintName")).upper()
    sfp_u = _unwrap_text(comp.attrs.get("Supplier Footprint")).upper()
    if is_diode_des or _DIODE_FAMILY_RE.search(meta):
        return True
    if (eff_pads is None or eff_pads <= 3) and _DIODE_SMALL_PKG_RE.search(meta):
        return True
    if _DIODE_M_SERIES_RE.search(meta) and ("SMA" in fp_u or "DO-214" in sfp_u or "DO-214" in meta):
        return True
    if eff_pads == 2 and (_BARE_SMA_FP_RE.match(fp_u) or _BARE_SMA_FP_RE.match(sfp_u)):
        if not has_gnd and not any(k in meta for k in ("JACK", "PLUG", "CON", "EDGE", "RF", "ANT")) and not _CONN_DES_RE.match(des_u):
            return True
    return False


# ---------------------------------------------------------------------------
# 3. Same-Bus Capacitor Voltage-Rating Cliff Check
# ---------------------------------------------------------------------------

_YAGEO_V = {"4": 4.0, "5": 6.3, "6": 10.0, "7": 16.0, "8": 25.0, "9": 50.0, "0": 100.0, "A": 200.0, "B": 250.0, "Y": 250.0, "Z": 630.0, "C": 1000.0}
_MURATA_V = {"0E": 2.5, "0G": 4.0, "0J": 6.3, "1A": 10.0, "1C": 16.0, "1E": 25.0, "YA": 35.0, "1V": 35.0, "1H": 50.0, "1J": 63.0, "2A": 100.0, "2D": 200.0, "2E": 250.0, "2W": 450.0, "2H": 500.0, "2J": 630.0, "3A": 1000.0}
_SAMSUNG_V = {"R": 4.0, "Q": 6.3, "P": 10.0, "O": 16.0, "A": 25.0, "L": 35.0, "B": 50.0, "C": 100.0, "D": 200.0, "E": 250.0, "F": 350.0, "G": 500.0, "H": 630.0, "I": 1000.0, "J": 2000.0}
_TAIYO_V = {"A": 4.0, "J": 6.3, "L": 10.0, "E": 16.0, "T": 25.0, "G": 35.0, "U": 50.0, "H": 100.0, "Q": 250.0}
_VOLT_ATTR_KEYS = ("Voltage", "Rated Voltage", "Voltage Rating", "耐压", "额定电压", "Value", "Comment", "Name", "LCSC Part Name", "DeviceName", "Manufacturer Part", "Description")
_EXPLICIT_VOLT_RE = re.compile(r"(?<![A-Za-z0-9.])(\d+(?:\.\d+)?)\s*([kK])?[vV](?:DC|AC)?(?![A-Za-z0-9])")


def _decode_mlcc_mpn_voltage_v(raw: str) -> float | None:
    s = re.sub(r"_C\d+$", "", (raw or "").strip().upper())
    if not s:
        return None
    if m := re.match(r"^CC\d{4}[A-Z]{2}(?:NPO|NP0|C0G|X5R|X7R|X6S|Y5V)([4567890ABYZC])[A-Z]{2}(?:\d{2}[0-7]|\dR\d)?$", s):
        return _YAGEO_V.get(m.group(1))
    if m := re.match(r"^(?:GRM|GCM|GJM|GRT)\d{2}[A-Z0-9]{2,3}(0E|0G|0J|1A|1C|1E|YA|1V|1H|1J|2A|2D|2E|2W|2H|2J|3A)(?:\d{2}[0-7]|\dR\d)", s):
        return _MURATA_V.get(m.group(1))
    if m := re.match(r"^CL\d{2}[A-Z](?:\d{2}[0-7]|\dR\d)[A-Z]([RQPOALBCDEFGHIJ])[A-Z0-9]{4,8}$", s):
        return _SAMSUNG_V.get(m.group(1))
    if m := re.match(r"^(?:FCC|CGA|FH)?(?:0201|0402|0603|0805|1206|1210|1812|2220)(?:CG|NP0|NPO|C0G|X5R|X7R|X6S|Y5V|B|N|X|F|Y)(?:\d{2}[0-7]|\dR\d)[A-Z](6R3|\d{3})[A-Z][A-Z0-9]*$", s):
        vc = m.group(1)
        if vc == "6R3":
            return 6.3
        if (v_eia := _decode_eia_digit_code(vc, 1.0)) is not None and 2.5 <= v_eia <= 3000.0:
            return v_eia
    if m := re.match(r"^([AJLETGUHQ])MK\d{3}[A-Z0-9]{2,4}(?:\d{2}[0-7]|\dR\d)", s):
        return _TAIYO_V.get(m.group(1))
    return None


def parse_capacitor_voltage_v(comp: ComponentPrimitive) -> float | None:
    """Extract rated voltage (Volts) from explicit attributes or standard MLCC MPN codes."""
    texts = list(dict.fromkeys(t for k in _VOLT_ATTR_KEYS if (t := _unwrap_text(comp.attrs.get(k)))))
    for txt in texts:
        for m in _EXPLICIT_VOLT_RE.finditer(txt):
            v = float(m.group(1)) * (1000.0 if m.group(2) else 1.0)
            if 1.5 <= v <= 5000.0:
                return v
    for txt in texts:
        for tok in re.split(r"[\s,;/]+", txt):
            if (v_mpn := _decode_mlcc_mpn_voltage_v(tok)) is not None:
                return v_mpn
    return parse_capacitor_voltage_rating(comp)


def _explicit_numeric_rail_voltage(net_name: str) -> float | None:
    u = (net_name or "").strip().upper()
    if not u or is_ground_net_name(u):
        return None
    if (m := re.search(r"(?<![A-Z0-9])(\d{1,2})V(\d{1,2})(?![0-9])", u)) and 0.5 <= (v := float(f"{m.group(1)}.{m.group(2)}")) <= 60.0:
        return v
    if (m := re.search(r"(?<![A-Z0-9.])(\d{1,3}(?:\.\d+)?)\s*V(?:DC|AC|A|D|CC|DD|_|$)", u)) and 0.5 <= (v := float(m.group(1))) <= 600.0:
        return v
    return None


def check_same_net_cap_voltage_cliff(doc: PcbDocument, pad_to_comp: dict[str, str] | None = None) -> list[PowerIsolationFinding]:
    """Detect capacitors with a steep rated-voltage cliff sharing the same power bus / net pair."""
    if not doc.components:
        return []
    from .ir_drop import infer_rail_nominal_voltage
    from .rf_chain import _build_comp_net_maps
    from .rlc_audit import classify_component_role

    comp_pins, _ = _build_comp_net_maps(doc)
    if pad_to_comp and doc.pads:
        for pid, pad in doc.pads.items():
            if (cid := pad_to_comp.get(pid)) and pad.net_name:
                comp_pins.setdefault(cid, {}).setdefault(pad.num or pid, pad.net_name)

    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    groups: dict[tuple[str, ...], list[tuple[ComponentPrimitive, float]]] = defaultdict(list)
    disp_net: dict[tuple[str, ...], str] = {}
    for cid, comp in doc.components.items():
        if is_component_dnp(comp):
            continue
        role = roles.get(cid, "other")
        if role != "capacitor" and not (role == "other" and re.match(r"^C\d+", (comp.designator or "").strip(), re.IGNORECASE)):
            continue
        if (v_rated := parse_capacitor_voltage_v(comp)) is None:
            continue
        nets = sorted({n.strip() for n in comp_pins.get(cid, {}).values() if n and n.strip()})
        if len(nets) != 2 or (is_ground_net_name(nets[0]) and is_ground_net_name(nets[1])):
            continue
        g0, g1 = is_ground_net_name(nets[0]), is_ground_net_name(nets[1])
        if g0 ^ g1:
            rail = nets[1] if g0 else nets[0]
            gkey: tuple[str, ...] = ("SHUNT", rail.upper())
            disp_net.setdefault(gkey, rail)
        else:
            u0, u1 = nets[0].upper(), nets[1].upper()
            gkey = ("PAIR", min(u0, u1), max(u0, u1))
            disp_net.setdefault(gkey, f"{nets[0]} <-> {nets[1]}")
        groups[gkey].append((comp, v_rated))

    findings: list[PowerIsolationFinding] = []
    for gkey, entries in sorted(groups.items(), key=lambda kv: disp_net[kv[0]]):
        if len(entries) < 2:
            continue
        rail_disp = disp_net[gkey]
        v_nom = (_explicit_numeric_rail_voltage(rail_disp) or infer_rail_nominal_voltage(rail_disp)) if gkey[0] == "SHUNT" else None
        # Exclude caps already <= v_nom (already reported as CRITICAL CAP_VOLTAGE_OVERSTRESS) to avoid double-counting
        eff_entries = [(c, v) for c, v in entries if v_nom is None or v > v_nom]
        if len(eff_entries) < 2:
            continue
        max_v, min_v = max(v for _, v in eff_entries), min(v for _, v in eff_entries)
        if v_nom is not None and min_v >= max(2.0 * v_nom, v_nom + 5.0):
            continue
        if not ((max_v >= 80.0 and min_v <= 50.0) or (max_v >= 2.0 * min_v and (max_v >= 63.0 or (v_nom is not None and min_v < 1.5 * v_nom)))):
            continue
        weak = sorted([(c, v) for c, v in eff_entries if v <= max_v / 2.0 or (max_v >= 80.0 and v <= 50.0)], key=lambda it: _natural_des_key(it[0].designator or it[0].id))
        high = sorted([(c, v) for c, v in eff_entries if v >= max_v * 0.8], key=lambda it: _natural_des_key(it[0].designator or it[0].id))
        if not weak or not high:
            continue
        weak_txt = ", ".join(f"{c.designator or c.id}({v:g}V)" for c, v in weak)
        high_txt = ", ".join(f"{c.designator or c.id}({v:g}V)" for c, v in high)
        findings.append(PowerIsolationFinding(
            code=RULE_CAP_VOLTAGE_CLIFF, severity="WARNING", confidence="CONFIRMED", category="rlc_power",
            message=f"同母线电容耐压断崖风险：网络 '{rail_disp}' 同时挂接高耐压电容 [{high_txt}] 与低耐压短板电容 [{weak_txt}]（耐压比 {max_v / max(min_v, 1e-6):.1f}×）；低耐压短板电容存在击穿短路隐患，请统一升级至 ≥{max_v:g}V 规格！",
            designators=list(dict.fromkeys(c.designator or c.id for c, _ in weak + high)), net_name=rail_disp, location_mil=(round(weak[0][0].x, 1), round(weak[0][0].y, 1)),
            metrics={"rail": rail_disp, "max_rated_v": max_v, "min_rated_v": min_v, "voltage_ratio": round(max_v / max(min_v, 1e-6), 2), "weak_link_caps": [{"designator": c.designator or c.id, "rated_v": v} for c, v in weak], "high_voltage_caps": [{"designator": c.designator or c.id, "rated_v": v} for c, v in high]},
        ))
    return findings


# ---------------------------------------------------------------------------
# 4. Discrete Power MOSFET / IGBT Thermal Classification & Dissipation Model
# ---------------------------------------------------------------------------

_POWER_SWITCH_DES_RE = re.compile(r"^(?:Q|PQ|M|VT)\d+[A-Z]?$", re.IGNORECASE)
_POWER_SWITCH_PKG_RE = re.compile(
    r"(?:TO-?220|TO-?247|TO-?264|TO-?3P|TO-?252|D-?PAK|TO-?263|D2PAK|DDPAK|TO-?251|IPAK|"
    r"TOLL|TOLT|P?DFN5[X×*]6|DFN56|P?DFN3[X×*]3|DFN8[X×*]8|LFPAK|SO-?8FL|POWERPAK|DIRECTFET|TDSON|HSOF)",
    re.IGNORECASE,
)
_TINY_SIGNAL_PKG_RE = re.compile(r"(?:SOT-?23|SOT-?323|SOT-?523|SC-?70|SC-?89|DFN1006|SOD-?)", re.IGNORECASE)
_POWER_SWITCH_MPN_RE = re.compile(
    r"(?<![A-Z0-9])(?:IRF[BPLSZ]?\d|IRLZ\d|IRG[PB]\d|STP\d|STB\d|STD\d|STW\d|STL\d|IPP\d|IPB\d|IPW\d|IPD\d|IPA\d|"
    r"AOD\d|AON\d|AOT\d|AOB\d|NCE\d|FQP\d|FDP\d|FDB\d|FQA\d|FGH\d|FGA\d|IKW\d|IGW\d|HYG\d|HY\d{4}|CS100|BSC\d|BSZ\d|"
    r"CSD\d|NTMFS\d|NVMFS\d|SI[RS]\d|SQJ\d|TPH\d|CRST\d|RU\d{4})",
    re.IGNORECASE,
)
_IGBT_RE = re.compile(r"(?<![A-Z0-9])(?:IGBT|IKW\d|IGW\d|FGH\d|FGA\d|IRG[PB]\d)", re.IGNORECASE)
_SW_NODE_NET_RE = re.compile(r"(?:^|_)(?:SW|PH|PHASE|LX|OUT|MOT|MOTOR|U|V|W)\d*$", re.IGNORECASE)
_BUS_NET_RE = re.compile(r"(?:BUS|HV|VIN|PVIN|PVDD|VMOT|VM|VBAT|DC_?IN|PWR|\+\d+V)", re.IGNORECASE)


def _pad_drill_mil(pad: PadPrimitive) -> float:
    h = pad.hole
    return max(float(h.get("width") or 0.0), float(h.get("height") or 0.0)) if isinstance(h, dict) else (float(h) if isinstance(h, (int, float)) else 0.0)


def _footprint_looks_like_power_switch(pads: list[PadPrimitive]) -> bool:
    if len(pads) < 3:
        return False
    if max((float(pad_to_geometry(p).area) for p in pads), default=0.0) >= 18000.0:
        return True
    th = [p for p in pads if _pad_drill_mil(p) >= 35.0]
    if len(th) >= 3:
        dists = sorted(math.hypot(th[i].center_x - th[j].center_x, th[i].center_y - th[j].center_y) for i in range(len(th)) for j in range(i + 1, len(th)))
        return bool(dists and 80.0 <= dists[0] <= 230.0)
    return False


def _extract_mosfet_specs(meta: str) -> tuple[float | None, float | None, float | None]:
    v_dss = float(m.group(1)) if (m := re.search(r"(?:耐压|VDSS|VDS)\s*[:：=]?\s*(\d+(?:\.\d+)?)\s*V", meta, re.IGNORECASE)) else (
        float(m2.group(1)) if (m2 := re.search(r"(?<![A-Z0-9])(\d{2,4})\s*V\b", meta)) and 20.0 <= float(m2.group(1)) <= 1700.0 else None
    )
    i_d = float(m.group(1)) if (m := re.search(r"(?:电流|ID)\s*[:：=]?\s*(\d+(?:\.\d+)?)\s*A", meta, re.IGNORECASE)) else (
        float(m2.group(1)) if (m2 := re.search(r"(?<![A-Z0-9])(\d{2,3})\s*A\b", meta)) and 10.0 <= float(m2.group(1)) <= 500.0 else None
    )
    r_dson = float(m.group(1)) * 1e-3 if (m := re.search(r"(\d+(?:\.\d+)?)\s*M(?:Ω|OHM)", meta, re.IGNORECASE)) else None
    return v_dss, i_d, r_dson


def classify_power_switch_thermal_devices(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], roles: dict[str, str], *,
    comp_pads: dict[str, list[PadPrimitive]] | None = None, exclude_cids: set[str] | None = None,
    board_env: Any | None = None, rail_load_overrides_ma: dict[str, float] | None = None,
) -> list[dict[str, Any]]:
    """Classify discrete Power MOSFETs / IGBTs and compute conservative thermal load specs."""
    excl = exclude_cids or set()
    overrides_u = {k.strip().upper(): max(0.0, float(v)) for k, v in (rail_load_overrides_ma or {}).items() if k and k.strip()}
    bus_cap_v: dict[str, float] = {}
    for cid_c, comp_c in doc.components.items():
        if not is_component_dnp(comp_c) and roles.get(cid_c) == "capacitor" and (cv := parse_capacitor_voltage_v(comp_c)) is not None:
            for n in comp_pins.get(cid_c, {}).values():
                if n and not is_ground_net_name(n):
                    bus_cap_v[n.strip().upper()] = max(bus_cap_v.get(n.strip().upper(), 0.0), cv)

    switch_cids: list[str] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: (kv[1].designator or kv[0])):
        if cid in excl or is_component_dnp(comp) or (board_env is not None and not board_env.contains(Point(comp.x, comp.y))):
            continue
        des_u, role = (comp.designator or "").strip().upper(), roles.get(cid, "other")
        if role != "transistor" and not _POWER_SWITCH_DES_RE.match(des_u):
            continue
        pmap, pads_here = comp_pins.get(cid, {}), (comp_pads.get(cid, []) if comp_pads is not None else [])
        if max(len(pmap), len(pads_here)) < 3:
            continue
        meta = _comp_metadata_upper(comp)
        fp_txt = f"{_unwrap_text(comp.attrs.get('FootprintName'))} {_unwrap_text(comp.attrs.get('Supplier Footprint'))} {_unwrap_text(comp.attrs.get('Package'))}"
        is_tiny = bool(_TINY_SIGNAL_PKG_RE.search(fp_txt)) and not bool(_POWER_SWITCH_PKG_RE.search(fp_txt))
        _, i_d, _ = _extract_mosfet_specs(meta)
        if _POWER_SWITCH_PKG_RE.search(meta) or (_POWER_SWITCH_MPN_RE.search(meta) and not is_tiny) or _IGBT_RE.search(meta) or (i_d is not None and i_d >= 10.0 and not is_tiny) or _footprint_looks_like_power_switch(pads_here):
            switch_cids.append(cid)

    if not switch_cids:
        return []
    net_sw_cnt: dict[str, int] = defaultdict(int)
    for cid in switch_cids:
        for n in {v.strip().upper() for v in comp_pins.get(cid, {}).values() if v and not is_ground_net_name(v)}:
            net_sw_cnt[n] += 1

    results: list[dict[str, Any]] = []
    for cid in switch_cids:
        comp = doc.components[cid]
        des, meta = comp.designator or cid, _comp_metadata_upper(comp)
        pmap, pmeta = comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
        is_igbt = bool(_IGBT_RE.search(meta))
        v_dss, i_d, r_dson_spec = _extract_mosfet_specs(meta)

        gnd_nets, sw_nets, bus_nets, other_pwr = [], [], [], []
        for pnum, net in sorted(pmap.items()):
            if not net or str(pmeta.get(pnum, {}).get("name") or "").strip().upper() in ("G", "GATE", "B", "BASE"):
                continue
            if is_ground_net_name(net):
                gnd_nets.append(net)
            elif _SW_NODE_NET_RE.search(net) or net_sw_cnt.get(net.strip().upper(), 0) >= 2:
                sw_nets.append(net)
            elif _BUS_NET_RE.search(net) or _explicit_numeric_rail_voltage(net) is not None:
                bus_nets.append(net)
            elif not net.startswith(("$", "N$")):
                other_pwr.append(net)

        in_net = (bus_nets or sw_nets or other_pwr or ["VBUS"])[0]
        out_net = next((n for n in sw_nets + gnd_nets + other_pwr if n != in_net), "LOAD")
        is_bridge = bool(sw_nets) and any(net_sw_cnt.get(n.strip().upper(), 0) >= 2 for n in sw_nets)

        v_bus = next((vn for n in bus_nets + sw_nets + other_pwr if (vn := _explicit_numeric_rail_voltage(n)) is not None), None)
        if v_bus is None:
            cap_vs = [bus_cap_v[n.strip().upper()] for n in bus_nets if n.strip().upper() in bus_cap_v] or [bus_cap_v[n.strip().upper()] for n in sw_nets if n.strip().upper() in bus_cap_v]
            v_bus = min(max(cap_vs) * 0.5, 60.0) if cap_vs else (max(12.0, min(v_dss * 0.48, 60.0)) if v_dss is not None else 24.0)
            if v_dss is not None:
                v_bus = min(v_bus, max(12.0, v_dss * 0.50))
            v_bus = round(v_bus, 1)
        v_out_v = round(v_bus * 0.5, 2) if is_bridge else round(max(0.0, v_bus - 0.1), 2)

        ovr_ma = next((overrides_u[k] for k in (des.upper(), in_net.upper(), out_net.upper()) if k in overrides_u), None)
        if ovr_ma is not None:
            i_ma, load_src, bd = ovr_ma, "user_override", {"user_override": round(ovr_ma, 1)}
        else:
            i_ma = (8.0 if (is_bridge and (i_d is None or i_d >= 40.0)) else (5.0 if is_bridge else 3.0)) * 1000.0
            load_src, bd = "power_switch_assumed_nominal", {"assumed_switch_rms_ma": round(i_ma, 1)}

        i_a, duty, f_sw = i_ma / 1000.0, (0.5 if is_bridge else 1.0), (25000.0 if is_bridge else 0.0)
        if is_igbt:
            p_diss = duty * 1.7 * i_a + 0.5 * v_bus * i_a * 200e-9 * f_sw
        else:
            r_hot = (r_dson_spec * 1.45) if r_dson_spec is not None else (0.008 if (i_d is not None and i_d >= 80.0) else (0.018 if (i_d is not None and i_d >= 30.0) else 0.030))
            p_diss = duty * (i_a ** 2) * r_hot + 0.5 * v_bus * i_a * 100e-9 * f_sw
        tab_nets = list(dict.fromkeys([n for n in bus_nets + sw_nets + gnd_nets + other_pwr if n])) or ["GND"]
        results.append({
            "cid": cid, "comp": comp, "reg_kind": "power_igbt" if is_igbt else "power_mosfet",
            "vin_net": in_net, "vout_net": out_net, "vin_v": v_bus, "vout_v": v_out_v,
            "i_load_ma": i_ma, "load_source": load_src, "iq_ma": 0.0, "p_diss_w": round(max(0.01, p_diss), 3),
            "tab_nets": tab_nets, "load_breakdown_ma": bd, "vin_assumed": _explicit_numeric_rail_voltage(in_net) is None,
        })
    return results


# ---------------------------------------------------------------------------
# 5. Schematic Multi-Label Same-Wire Detection (`SCH_MULTI_LABEL_SAME_WIRE`)
# ---------------------------------------------------------------------------

_ANON_SCH_NET_RE = re.compile(r"^(?:\$\d*N\d+|\$\d+I\d+\\\$?\d*N\d+|__LOCAL_.*|__SCHPAGE_.*|N\$\d+)$", re.IGNORECASE)


def _is_named_sch_label(val: str) -> bool:
    s = (val or "").strip()
    return bool(s) and not s.startswith("={") and not _ANON_SCH_NET_RE.match(s)


def _uf_find(parent: dict[str, str], x: str) -> str:
    parent.setdefault(x, x)
    r = x
    while parent[r] != r:
        r = parent[r]
    while parent[x] != r:
        parent[x], x = r, parent[x]
    return r


def _uf_union(parent: dict[str, str], a: str, b: str) -> None:
    ra, rb = _uf_find(parent, a), _uf_find(parent, b)
    if ra != rb:
        parent[rb] = ra


def detect_sch_multi_label_same_wire(
    sch_docs: list[SchematicDocument],
) -> tuple[dict[str, set[str]], list[dict[str, Any]]]:
    """Detect schematic wires/connected islands carrying >= 2 distinct named net labels."""
    global_uf: dict[str, str] = {}
    display_by_u: dict[str, str] = {}
    ev_wires: dict[tuple[str, str], set[str]] = defaultdict(set)
    ev_pages: dict[tuple[str, str], set[str]] = defaultdict(set)
    ev_loc: dict[tuple[str, str], tuple[float, float]] = {}

    merged_sym_pins = {k: v for sd in sch_docs for k, v in sd.symbol_pins.items()}
    for doc_idx, sd in enumerate(sch_docs):
        page_ids = list(sd.pages.keys()) or [sd.doc_uuid or f"doc_{doc_idx}"]
        for p_uuid in page_ids:
            pinfo = sd.pages.get(p_uuid)
            page_lbl = f"{sd.source_path.stem}:{pinfo.title}" if (pinfo and pinfo.title and pinfo.title != sd.source_path.stem) else sd.source_path.stem
            p_wires = {w.id: w for w in sd.wires.values() if not w.page_uuid or w.page_uuid == p_uuid or len(page_ids) == 1}
            p_comps = [c for c in sd.components.values() if not c.page_uuid or c.page_uuid == p_uuid or len(page_ids) == 1]

            wire_labels: dict[str, set[str]] = defaultdict(set)
            for wid, wg in p_wires.items():
                for cand in (wg.net_name, wg.resolved_net):
                    if _is_named_sch_label(cand):
                        wire_labels[wid].add(cand.strip())
            if pinfo is not None:
                for rec in pinfo.compacted_records.values():
                    if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "NET":
                        pid, val = str(rec.data.get("parentId") or ""), str(rec.data.get("value") or "").strip()
                        if pid in p_wires and _is_named_sch_label(val):
                            wire_labels[pid].add(val)

            local_uf: dict[str, str] = {}
            node_labels: dict[str, set[str]] = defaultdict(set)
            node_wids: dict[str, set[str]] = defaultdict(set)
            node_loc: dict[str, tuple[float, float]] = {}
            point_nodes: list[tuple[str, float, float]] = []
            wire_segs: list[tuple[str, Any]] = []

            for wid, wg in p_wires.items():
                wnode = f"W:{wid}"
                local_uf[wnode] = wnode
                node_wids[wnode].add(wid)
                node_labels[wnode].update(wire_labels.get(wid, ()))
                for seg in wg.segments:
                    wire_segs.append((wnode, seg))
                    point_nodes.extend(((wnode, seg.start_x, seg.start_y), (wnode, seg.end_x, seg.end_y)))
                    node_loc.setdefault(wnode, (round(seg.start_x, 1), round(seg.start_y, 1)))

            for comp in p_comps:
                if comp.is_drawing_frame or not comp.is_net_flag:
                    continue
                nf_lbl = str(comp.global_net_name or comp.attrs.get("Global Net Name") or comp.name or comp.attrs.get("Name") or "").strip()
                if not _is_named_sch_label(nf_lbl):
                    continue
                nf_node = f"NF:{comp.id}"
                local_uf[nf_node] = nf_node
                node_labels[nf_node].add(nf_lbl)
                node_loc[nf_node] = (round(comp.x, 1), round(comp.y, 1))
                sp = filter_symbol_pins_for_component(merged_sym_pins.get(comp.symbol_uuid, {}), comp)
                pts = [transform_symbol_pin(p, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up) for p in sp.values()] if sp else [(comp.x, comp.y)]
                point_nodes.extend((nf_node, px, py) for px, py in pts)

            tol = 0.6
            pt_grid: dict[tuple[int, int], list[tuple[str, float, float]]] = defaultdict(list)
            for nid, px, py in point_nodes:
                gx, gy = int(math.floor(px / 4.0)), int(math.floor(py / 4.0))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for onid, opx, opy in pt_grid.get((gx + dx, gy + dy), ()):
                            if nid != onid and math.hypot(px - opx, py - opy) <= tol:
                                _uf_union(local_uf, nid, onid)
                pt_grid[(gx, gy)].append((nid, px, py))

            for wnode, seg in wire_segs:
                x0, x1 = int(math.floor((min(seg.start_x, seg.end_x) - tol) / 4.0)), int(math.floor((max(seg.start_x, seg.end_x) + tol) / 4.0))
                y0, y1 = int(math.floor((min(seg.start_y, seg.end_y) - tol) / 4.0)), int(math.floor((max(seg.start_y, seg.end_y) + tol) / 4.0))
                if (x1 - x0 + 1) * (y1 - y0 + 1) <= 2500:
                    for gx in range(x0, x1 + 1):
                        for gy in range(y0, y1 + 1):
                            for nid, px, py in pt_grid.get((gx, gy), ()):
                                if nid != wnode and _point_on_segment(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol):
                                    _uf_union(local_uf, wnode, nid)

            isl_labels: dict[str, dict[str, str]] = defaultdict(dict)
            isl_wids: dict[str, set[str]] = defaultdict(set)
            isl_loc: dict[str, tuple[float, float]] = {}
            for nid in local_uf:
                rt = _uf_find(local_uf, nid)
                for lbl in node_labels.get(nid, ()):
                    u = lbl.upper()
                    isl_labels[rt].setdefault(u, lbl)
                    display_by_u.setdefault(u, lbl)
                isl_wids[rt].update(node_wids.get(nid, ()))
                if rt not in isl_loc and nid in node_loc:
                    isl_loc[rt] = node_loc[nid]

            for rt, u_to_disp in isl_labels.items():
                if len(u_to_disp) < 2:
                    continue
                u_sorted = sorted(u_to_disp.keys())
                for other in u_sorted[1:]:
                    _uf_union(global_uf, u_sorted[0], other)
                    pair = (u_sorted[0], other)
                    ev_wires[pair].update(isl_wids.get(rt, ()))
                    ev_pages[pair].add(page_lbl)
                    if rt in isl_loc:
                        ev_loc.setdefault(pair, isl_loc[rt])

    clusters: dict[str, set[str]] = defaultdict(set)
    for u in list(global_uf.keys()):
        clusters[_uf_find(global_uf, u)].add(u)

    alias_map: dict[str, set[str]] = {}
    alias_groups: list[dict[str, Any]] = []
    for _, members in sorted(clusters.items(), key=lambda kv: sorted(kv[1])):
        if len(members) < 2:
            continue
        for m_u in members:
            alias_map[m_u] = set(members)
        wids = {w for (a, b), ws in ev_wires.items() if a in members and b in members for w in ws}
        pages = {p for (a, b), ps in ev_pages.items() if a in members and b in members for p in ps}
        loc = next((ev_loc[k] for k in ev_loc if k[0] in members and k[1] in members), None)
        alias_groups.append({
            "labels": sorted(display_by_u.get(u, u) for u in members),
            "labels_upper": frozenset(members), "wire_ids": sorted(wids), "pages": sorted(pages), "location_sch": loc,
        })
    return alias_map, alias_groups


_NEG_POWER_RAIL_RE = re.compile(r"^(?:-\s*\d+(?:\.\d+)?\s*V|-\s*\d+V\d|(?:A|D)?VEE(?:_|$)|VNEG|NEG_|N\d+V|VSS_NEG)", re.IGNORECASE)


def is_power_ground_short_alias_group(labels: list[str] | set[str] | frozenset[str]) -> bool:
    """Return True if a multi-label schematic wire combines a ground net and a power rail (e.g. `3V3` + `GND`)."""
    from .ir_drop import is_positive_power_rail

    return any(is_ground_net_name(s) for s in labels if s) and any(
        (not is_ground_net_name(s)) and (is_positive_power_rail(s) or bool(_NEG_POWER_RAIL_RE.match(s.strip())))
        for s in labels if s
    )


def classify_sch_multi_label_groups(
    alias_groups: list[dict[str, Any]], sch_pin_nets: dict[str, dict[str, str]], pcb_pin_nets: dict[str, dict[str, str]],
) -> tuple[set[frozenset[str]], dict[frozenset[str], dict[str, Any]]]:
    """Evaluate every schematic multi-label alias group against PCB convergence and power-ground short safety."""
    safe_groups: set[frozenset[str]] = set()
    eval_map: dict[frozenset[str], dict[str, Any]] = {}
    for grp in alias_groups:
        u_set = grp["labels_upper"]
        grp_pins: list[tuple[str, str, str, str]] = []
        pcb_disp_by_u: dict[str, str] = {}
        has_unconn = False
        for des, sm in sch_pin_nets.items():
            pm = pcb_pin_nets.get(des, {})
            for pin, snet in sm.items():
                if snet and _is_named_sch_label(snet) and snet.strip().upper() in u_set:
                    pnet = pm.get(pin, "").strip()
                    grp_pins.append((des, pin, snet.strip(), pnet))
                    if not pnet:
                        has_unconn = True
                    elif not _ANON_SCH_NET_RE.match(pnet):
                        pcb_disp_by_u.setdefault(pnet.upper(), pnet)
        distinct_u = set(pcb_disp_by_u.keys())
        is_pwr_gnd = is_power_ground_short_alias_group(grp["labels"])
        if is_pwr_gnd:
            status = "power_ground_short"
        elif len(distinct_u) > 1:
            status = "pcb_split_open"
        elif (len(distinct_u) == 1 and not has_unconn and next(iter(distinct_u)) in u_set) or not grp_pins:
            status = "merged_safe"
            safe_groups.add(u_set)
        else:
            status = "pcb_mismatch"
        eval_map[u_set] = {"status": status, "is_power_ground_short": is_pwr_gnd, "distinct_pcb_nets": sorted(pcb_disp_by_u.values()), "grp_pins": grp_pins}
    return safe_groups, eval_map


def build_sch_multi_label_findings(
    alias_groups: list[dict[str, Any]], alias_hits: dict[frozenset[str], list[tuple[str, str, str, str]]],
    sch_pin_nets: dict[str, dict[str, str]], pcb_pin_nets: dict[str, dict[str, str]],
    *, group_eval: dict[frozenset[str], dict[str, Any]] | None = None,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]], set[str]]:
    """Build multi-label findings (`INFO` for safe merged aliases, `CRITICAL` for power-GND shorts or PCB split opens)."""
    if group_eval is None:
        _, group_eval = classify_sch_multi_label_groups(alias_groups, sch_pin_nets, pcb_pin_nets)
    findings_out: list[dict[str, Any]] = []
    mismatches_out: list[dict[str, Any]] = []
    bad_comps: set[str] = set()
    for grp in alias_groups:
        u_set, labels = grp["labels_upper"], grp["labels"]
        ev = group_eval.get(u_set, {})
        status, hits, grp_pins = ev.get("status", "merged_safe"), alias_hits.get(u_set, []), ev.get("grp_pins", [])
        all_pins = sorted({f"{d}.{p}" for d, p, _, _ in grp_pins})
        affected_pins = sorted({f"{d}.{p}" for d, p, _, _ in hits}) or all_pins
        des_list = sorted({ap.split(".", 1)[0] for ap in (all_pins or affected_pins)}, key=_natural_des_key)
        pins_preview = ", ".join(affected_pins[:8]) + (f" 等共 {len(affected_pins)} 脚" if len(affected_pins) > 8 else "")
        distinct_pcb = list(ev.get("distinct_pcb_nets", []))
        if status == "power_ground_short":
            bad_comps.update(des_list)
            mismatches_out.append({"kind": "sch_power_ground_short_same_wire", "designator": des_list[0] if des_list else "", "pin": "", "sch_net": " / ".join(labels), "pcb_net": ", ".join(distinct_pcb), "labels": labels, "affected_pins": all_pins})
            findings_out.append({
                "code": RULE_SCH_POWER_GROUND_SHORT_SAME_WIRE, "severity": "CRITICAL", "confidence": "CONFIRMED", "category": "sch_pcb_parity",
                "message": f"致命电源对地短路：原理图同一导线同时标注电源与地标签 ({' / '.join(labels)})，涉及引脚 {pins_preview or '(无器件引脚)'}；PCB 侧网络为 {distinct_pcb or '无'}，请立即分离短路标签！",
                "designators": des_list[:12], "net_name": " / ".join(labels), "location_mil": None,
                "metrics": {"labels": labels, "distinct_pcb_nets": distinct_pcb, "affected_pins": all_pins, "wire_ids": grp["wire_ids"], "pages": grp["pages"]},
            })
        elif status == "pcb_split_open":
            bad_comps.update(des_list)
            mismatches_out.append({"kind": "multi_label_split_open_on_pcb", "designator": des_list[0] if des_list else "", "pin": "", "sch_net": " / ".join(labels), "pcb_net": ", ".join(distinct_pcb), "labels": labels, "affected_pins": all_pins})
            findings_out.append({
                "code": "SCH_PCB_NETLIST_MISMATCH", "severity": "CRITICAL", "confidence": "CONFIRMED", "category": "sch_pcb_parity",
                "message": f"SCH<->PCB 断路/分裂冲突：原理图同一导线短接了多重标签 ({' / '.join(labels)})，但 PCB 上分裂为 {len(distinct_pcb)} 个独立网络 ({', '.join(distinct_pcb)})，涉及引脚 {pins_preview or '(无器件引脚)'}！",
                "designators": des_list[:12], "net_name": " != ".join(distinct_pcb[:4]), "location_mil": None,
                "metrics": {"kind": "multi_label_split_open_on_pcb", "labels": labels, "distinct_pcb_nets": distinct_pcb, "affected_pins": all_pins, "wire_ids": grp["wire_ids"], "pages": grp["pages"]},
            })
        elif status == "merged_safe":
            pcb_chosen = hits[0][3] if hits else (distinct_pcb[0] if distinct_pcb else "")
            pcb_note = f"（PCB 合并采用 '{pcb_chosen}'）" if pcb_chosen else ""
            findings_out.append({
                "code": RULE_SCH_MULTI_LABEL_SAME_WIRE, "severity": "INFO", "confidence": "CONFIRMED", "category": "sch_pcb_parity",
                "message": f"原理图同一导线存在多重网络标签 ({' / '.join(labels)}) {pcb_note}，涉及引脚 {pins_preview or '(无器件引脚)'}；两网络名被短接为同一电气节点，建议确认并清理冗余标签。",
                "designators": des_list[:12], "net_name": pcb_chosen or labels[0], "location_mil": None,
                "metrics": {"labels": labels, "pcb_net_chosen": pcb_chosen, "affected_pins": affected_pins, "alias_resolved_pin_count": len(hits), "wire_ids": grp["wire_ids"], "pages": grp["pages"]},
            })
    return findings_out, mismatches_out, bad_comps
