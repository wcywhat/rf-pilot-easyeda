"""Scenario B: Power Supply Upgrade Engine (BOM + SCH Primitive + PCB Geometry + Pour Reshape).

Handles:
1. Capacitor voltage overstress / insufficient derating (`CAP_VOLTAGE_OVERSTRESS`, `CAP_VOLTAGE_DERATING_INSUFFICIENT`)
   with cross-scenario precedence exported for `cost_down.py`;
2. Missing LDO / IC decoupling & bulk capacitors (`LDO_MISSING_CAP`, `LDO_OUTPUT_BULK_CAP_MISSING`,
   `MISSING_DECOUPLING_CAP`, `DCDC_MISSING_HOT_LOOP_CAP`, `DECOUPLING_CAP_VALUE_TOO_SMALL`) via synchronized
   SCH+PCB passive insertion or BOM value upgrade;
3. Regulator feedback divider mismatch (`REGULATOR_FB_DIVIDER_MISMATCH`) — only proposes exact swaps when
   datasheet `V_ref` is explicitly known or top/bottom resistors are clearly swapped, otherwise MANUAL_REVIEW;
4. DC-DC nH inductor typo (`DCDC_INDUCTOR_VALUE_TOO_SMALL`) and power-rail series high-R (`POWER_SERIES_HIGH_RESISTANCE`);
5. Power trunk trace widening (`POWER_TRUNK_NECKDOWN`), parallel `NORMAL` power vias (`POWER_VIA_CURRENT_BOTTLENECK`),
   and power copper pour reshaping (`pcb_pour_reshape`);
6. Honest boundary for LDO (SOT-223) -> Switching Buck IC (SOT-23-6) migration requests: outputs an explicit
   MANUAL_REVIEW checklist + verified LCSC parts (`TPS54302DDCR C8598`, etc.) without fake auto-wiring.
"""

from __future__ import annotations

import math
import re
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from rf_pilot.eda.lceda_cli import _OFFLINE_VERIFIED_JLCPCB_CATALOG, search_lcsc_components
from rf_pilot.eprj3.geometry import parse_complex_polygon
from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument
from rf_pilot.eprj3.sch_parser import SchematicDocument
from .cost_down import _extract_smd_package, _parse_catalog_si
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .pi_emc import _is_gnd_net, _is_power_net
from .preflight import PreflightFinding, PreflightReport, _match_pad_to_comp
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import (
    _infer_nominal_rail_voltage,
    classify_component_role,
    format_capacitance,
    format_inductance,
    format_resistance,
    parse_capacitance_farad,
    parse_inductance_henry,
)

# Verified datasheet reference voltages (V) for explicit FB divider calculations only
_KNOWN_VREF_TABLE: tuple[tuple[str, float], ...] = (
    ("TPS54302", 0.596),
    ("TPS5430", 1.221),
    ("LM317", 1.25),
    ("LM1117", 1.25),
    ("AMS1117-ADJ", 1.25),
    ("AMS1117ADJ", 1.25),
    ("MP1584", 0.80),
    ("MP2359", 0.81),
    ("SY8088", 0.60),
    ("SY8089", 0.60),
    ("MT3608", 0.60),
    ("TPS62", 0.60),
)

_PACKAGE_ORDER = ("0402", "0603", "0805", "1206")


def _find_catalog_part(
    *,
    role: str,
    value_str: str = "",
    value_si: float | None = None,
    package: str = "",
    min_voltage_v: float | None = None,
    prefer_basic: bool = True,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> list[dict[str, Any]]:
    cands: list[dict[str, Any]] = []
    if allow_live_lookup and live_session_id:
        try:
            res = search_lcsc_components(
                value=value_str,
                package=package,
                min_voltage_v=min_voltage_v,
                prefer_basic=prefer_basic,
                limit=6,
                session_id=live_session_id,
            )
            cands.extend(res.get("candidates") or [])
        except Exception:
            pass

    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if package and package.upper() != str(item.get("package", "")).upper():
            continue
        desc_u = f"{item.get('description', '')} {item.get('value', '')}".upper()
        if role == "capacitor" and "F" not in str(item.get("value", "")).upper():
            continue
        if role == "resistor" and ("Ω" not in str(item.get("value", "")) and "OHM" not in desc_u):
            continue
        if min_voltage_v is not None:
            vv = item.get("voltage_v")
            if vv is None or float(vv) + 1e-6 < min_voltage_v:
                continue
        if value_si is not None:
            it_si = _parse_catalog_si(role, str(item.get("value") or ""))
            if it_si is None:
                continue
            if value_si == 0.0:
                if it_si != 0.0:
                    continue
            elif abs(it_si - value_si) / value_si > 0.05:
                continue
        elif value_str and value_str.strip().upper() not in str(item.get("value") or "").upper():
            continue
        if not any(c.get("lcsc_id") == item["lcsc_id"] for c in cands):
            cands.append(dict(item))

    if prefer_basic:
        cands.sort(key=lambda x: (0 if x.get("is_basic_part") else 1, float(x.get("price_usd") or 99.0), str(x.get("lcsc_id") or "")))
    return cands


def _known_regulator_vref(comp: ComponentPrimitive | None) -> float | None:
    if comp is None:
        return None
    for k in ("Vref", "Reference Voltage", "VFB"):
        raw = comp.attrs.get(k)
        if raw:
            m = re.search(r"(\d+(?:\.\d+)?)\s*V?", str(raw))
            if m:
                v = float(m.group(1))
                if 0.3 <= v <= 2.5:
                    return v
    dev_u = _extract_device_name(comp).upper()
    for token, vref in _KNOWN_VREF_TABLE:
        if token in dev_u:
            return vref
    return None


def _pick_free_sch_spot(sch_doc: SchematicDocument | None, anchor_des: str = "") -> tuple[float, float]:
    """Choose a clean schematic coordinate (0.01-inch units) avoiding existing schematic components."""
    if sch_doc is None or not sch_doc.components:
        return (260.0, -220.0)
    occupied = [(c.x, c.y) for c in sch_doc.components.values() if not c.is_drawing_frame]
    anchor = sch_doc.get_component(anchor_des) if anchor_des else None
    base_x = anchor.x + 80.0 if anchor else (max((p[0] for p in occupied), default=100.0) + 60.0)
    base_y = anchor.y - 40.0 if anchor else -160.0
    for dy in (0.0, -60.0, 60.0, -120.0, 120.0):
        for dx in (0.0, 60.0, 120.0, -60.0, 180.0):
            cx = round(base_x + dx, 2)
            cy = round(base_y + dy, 2)
            if all(math.hypot(cx - ox, cy - oy) >= 45.0 for ox, oy in occupied):
                return (cx, cy)
    return (round(max((p[0] for p in occupied), default=100.0) + 80.0, 2), round(base_y, 2))


def _pick_free_pcb_spot_near(
    doc: PcbDocument,
    anchor_x: float,
    anchor_y: float,
    *,
    clearance_radius_mil: float = 48.0,
    layer_id: int = 1,
) -> tuple[float, float] | None:
    """Try placing a decoupling cap close to an IC/LDO inside board_outline without collisions."""
    board_poly = _board_bounds_polygon(doc)
    obs: list[Any] = []
    for p in doc.pads.values():
        if p.layer_id in (layer_id, 12):
            obs.append(Point(p.center_x, p.center_y).buffer(16.0))
    for v in doc.vias.values():
        obs.append(Point(v.center_x, v.center_y).buffer(v.via_diameter / 2.0 + 6.0))
    for c in doc.components.values():
        if c.layer_id == layer_id:
            obs.append(Point(c.x, c.y).buffer(32.0))
    for rg in doc.regions.values():
        if rg.layer_id in (layer_id, 0, 12):
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                obs.append(g)
    obs_u = unary_union(obs) if obs else None

    for r in (90.0, 130.0, 170.0, 210.0):
        for deg in range(0, 360, 30):
            rad = math.radians(deg)
            cx = round(anchor_x + r * math.cos(rad), 2)
            cy = round(anchor_y + r * math.sin(rad), 2)
            pt = Point(cx, cy)
            if board_poly is not None and not board_poly.buffer(-clearance_radius_mil).contains(pt):
                continue
            if obs_u is not None and pt.buffer(clearance_radius_mil).intersects(obs_u):
                continue
            return (cx, cy)
    return None


def _find_parallel_power_via_spots(
    doc: PcbDocument,
    rail_net: str,
    center_x: float,
    center_y: float,
    *,
    count: int = 2,
    hole_mil: float = 11.811,
    dia_mil: float = 23.622,
    min_clearance_mil: float = 6.5,
) -> list[tuple[float, float]]:
    """Find collision-free nearby coordinates for parallel NORMAL power vias."""
    copper_layers = doc.copper_layer_ids() or [1, 2]
    board_poly = _board_bounds_polygon(doc)
    obs_list = [_build_foreign_obstacles(doc, {rail_net}, lid) for lid in copper_layers]
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                obs_list.append(g)
    placed: list[tuple[float, float]] = [(v.center_x, v.center_y) for v in doc.vias.values()]
    via_rad = dia_mil / 2.0
    spots: list[tuple[float, float]] = []

    for radius in (32.0, 42.0, 54.0, 66.0):
        for deg in range(0, 360, 30):
            if len(spots) >= count:
                return spots
            rad = math.radians(deg)
            cx = round(center_x + radius * math.cos(rad), 2)
            cy = round(center_y + radius * math.sin(rad), 2)
            pt = Point(cx, cy)
            disc = pt.buffer(via_rad + min_clearance_mil)
            if board_poly is not None and not board_poly.buffer(-15.0).contains(pt):
                continue
            if any(math.hypot(cx - px, cy - py) < dia_mil + min_clearance_mil for px, py in placed):
                continue
            if any((not obs.is_empty and obs.intersects(disc)) for obs in obs_list):
                continue
            placed.append((cx, cy))
            spots.append((cx, cy))
    return spots


def _compute_power_pour_coords(
    doc: PcbDocument,
    rail_net: str,
    existing_pour_poly: Any | None = None,
    expand_mil: float = 40.0,
) -> list[tuple[float, float]] | None:
    """Compute a clean rectangular/polygon boundary inside board_outline covering rail pads or expanding an existing pour."""
    board_poly = _board_bounds_polygon(doc)
    if existing_pour_poly is not None and not existing_pour_poly.is_empty:
        bx0, by0, bx1, by1 = existing_pour_poly.bounds
        x0, y0, x1, y1 = bx0 - expand_mil, by0 - expand_mil, bx1 + expand_mil, by1 + expand_mil
    else:
        rail_u = rail_net.strip().upper()
        pts = [(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name.strip().upper() == rail_u]
        if not pts:
            return None
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        x0, y0, x1, y1 = min(xs) - 80.0, min(ys) - 80.0, max(xs) + 80.0, max(ys) + 80.0

    if board_poly is not None and not board_poly.is_empty:
        ox0, oy0, ox1, oy1 = board_poly.bounds
        inset = 15.0
        x0 = max(x0, ox0 + inset)
        y0 = max(y0, oy0 + inset)
        x1 = min(x1, ox1 - inset)
        y1 = min(y1, oy1 - inset)
    if x1 - x0 < 30.0 or y1 - y0 < 30.0:
        return None
    return [
        (round(x0, 2), round(y0, 2)),
        (round(x1, 2), round(y0, 2)),
        (round(x1, 2), round(y1, 2)),
        (round(x0, 2), round(y1, 2)),
    ]


def build_power_upgrade_reshape_items(
    doc: PcbDocument,
    preflight_report: PreflightReport,
    *,
    sch_doc: SchematicDocument | None = None,
    upgrade_requests: list[dict[str, Any]] | None = None,
    target_power_width_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    allow_live_lookup: bool = False,
    live_session_id: str | None = None,
) -> tuple[list[dict[str, Any]], dict[str, float], set[str], set[str]]:
    """Build Scenario B power upgrade items + (protected_min_voltage_by_des, protected_designators, covered_finding_keys)."""
    items: list[dict[str, Any]] = []
    protected_min_voltage_by_des: dict[str, float] = {}
    protected_designators: set[str] = set()
    covered_finding_keys: set[tuple[str, str, str]] = set()

    comp_pins, _ = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    des_to_comp = {(c.designator or cid).strip().upper(): c for cid, c in doc.components.items()}
    pad_to_comp = _match_pad_to_comp(doc)
    board_poly = _board_bounds_polygon(doc)

    # Track scheduled additions so duplicate MISSING_DECOUPLING_CAP on the same rail isn't added twice
    scheduled_new_cap_rails: set[tuple[str, str]] = set()  # (rail_upper, cap_kind)
    scheduled_pour_targets: set[tuple[str, int]] = set()

    for f in preflight_report.findings:
        des = f.designators[0] if f.designators else ""
        des_u = des.strip().upper()
        comp = des_to_comp.get(des_u)
        net_u = (f.net_name or "").strip().upper()
        fkey = (f.code, des_u, net_u)

        # 1. Capacitor voltage overstress / insufficient derating
        if f.code in ("CAP_VOLTAGE_OVERSTRESS", "CAP_VOLTAGE_DERATING_INSUFFICIENT") and comp is not None:
            covered_finding_keys.add(fkey)
            rail_v = float(f.metrics.get("rail_voltage_v") or _infer_nominal_rail_voltage(f.net_name) or 12.0)
            req_v = 25.0 if rail_v >= 10.0 else (16.0 if rail_v >= 4.5 else 10.0)
            protected_min_voltage_by_des[des_u] = max(protected_min_voltage_by_des.get(des_u, 0.0), req_v)
            protected_designators.add(des_u)

            pkg = _extract_smd_package(comp) or "0603"
            cap_f = parse_capacitance_farad(comp)
            val_s = format_capacitance(cap_f) if cap_f is not None else str(comp.attrs.get("Value") or "10uF").strip()
            if not val_s or val_s.startswith("={"):
                val_s = "10uF"

            same_pkg_cands = _find_catalog_part(
                role="capacitor",
                value_str=val_s,
                value_si=cap_f,
                package=pkg,
                min_voltage_v=req_v,
                prefer_basic=True,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            )
            if same_pkg_cands:
                top = same_pkg_cands[0]
                tier = "P0_CRITICAL" if f.code == "CAP_VOLTAGE_OVERSTRESS" else "P1_RECOMMENDED"
                items.append(
                    {
                        "tier": tier,
                        "domain": "power_upgrade",
                        "title": f"升级电容耐压 {des} -> {top['voltage_rating']} ({top['lcsc_id']})",
                        "plain_summary": (
                            f"电源轨 '{f.net_name}' (~{rail_v:g}V) 上的电容 {des} 当前耐压不足，有击穿或直流偏置容值暴跌风险；"
                            f"建议保持同封装 {pkg} 不变，将原理图/PCB/BOM 同步升级为 {top['lcsc_id']} ({top['mpn']}，{top['value']} {top['voltage_rating']}，{top.get('jlcpcb_part_class', '')})。"
                        ),
                        "finding_codes": [f.code],
                        "designators": [des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "bom_3way_sync",
                        "params": {
                            "designator": des,
                            "lcsc_id": top["lcsc_id"],
                            "mpn": top.get("mpn", ""),
                            "manufacturer": top.get("manufacturer", ""),
                            "value": top.get("value", val_s),
                            "voltage_rating": top.get("voltage_rating", f"{req_v:g}V"),
                            "package": top.get("package", pkg),
                            "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                            "min_voltage_v": req_v,
                            "reason": f"电源轨 '{f.net_name}' (~{rail_v:g}V) 电容耐压升级至 ≥{req_v:g}V",
                        },
                        "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn", "manufacturer"],
                        "risk_note": "同封装三端同步换料，不改变 PCB 焊盘位置。",
                    }
                )
            else:
                # Try larger package fallback -> MANUAL_REVIEW with package warning!
                larger_cand = None
                if pkg in _PACKAGE_ORDER:
                    for alt_pkg in _PACKAGE_ORDER[_PACKAGE_ORDER.index(pkg) + 1 :]:
                        alt = _find_catalog_part(
                            role="capacitor",
                            value_str=val_s,
                            value_si=cap_f,
                            package=alt_pkg,
                            min_voltage_v=req_v,
                            prefer_basic=True,
                            allow_live_lookup=allow_live_lookup,
                            live_session_id=live_session_id,
                        )
                        if alt:
                            larger_cand = alt[0]
                            break
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"电容 {des} 耐压升规需扩封装 ({pkg} -> {larger_cand['package'] if larger_cand else '更大封装'})",
                        "plain_summary": (
                            f"电源轨 '{f.net_name}' 上的 {des} ({pkg} {val_s}) 需升级到 ≥{req_v:g}V，"
                            f"但同封装 {pkg} 下无匹配耐压料号"
                            + (
                                f"（更大封装 {larger_cand['package']} 备选：{larger_cand['lcsc_id']} {larger_cand['mpn']}），需修改 PCB 封装。"
                                if larger_cand
                                else "，请人工在商城选型并调整封装。"
                            )
                        ),
                        "finding_codes": [f.code],
                        "designators": [des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {"designator": des, "required_voltage_v": req_v, "candidate": larger_cand or {}},
                        "adjustable_fields": [],
                        "risk_note": "封装尺寸变更，不可静默仅改 BOM。",
                    }
                )
            continue

        # 2. Existing small pF decoupling cap on power rail -> upgrade value to 100nF
        if f.code == "DECOUPLING_CAP_VALUE_TOO_SMALL":
            covered_finding_keys.add(fkey)
            cap_des = next((d for d in f.designators[1:] if d.upper().startswith("C")), "")
            cap_comp = des_to_comp.get(cap_des.upper()) if cap_des else None
            if cap_comp is not None:
                protected_designators.add(cap_des.upper())
                rail_v = _infer_nominal_rail_voltage(f.net_name) or 3.3
                req_v = 25.0 if rail_v >= 10.0 else 16.0
                protected_min_voltage_by_des[cap_des.upper()] = req_v
                pkg = _extract_smd_package(cap_comp) or "0402"
                cands = _find_catalog_part(
                    role="capacitor",
                    value_str="100nF",
                    value_si=100e-9,
                    package=pkg,
                    min_voltage_v=req_v,
                    prefer_basic=True,
                    allow_live_lookup=allow_live_lookup,
                    live_session_id=live_session_id,
                )
                if cands:
                    top = cands[0]
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "power_upgrade",
                            "title": f"退耦电容容值升级 {cap_des} -> 100nF ({top['lcsc_id']})",
                            "plain_summary": (
                                f"电源轨 '{f.net_name}' 上的退耦电容 {cap_des} 当前为皮法级，无法滤除供电纹波；"
                                f"建议三端同步替换为 100nF {top['voltage_rating']} ({top['lcsc_id']} {top['mpn']})。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [cap_des],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                "designator": cap_des,
                                "lcsc_id": top["lcsc_id"],
                                "mpn": top.get("mpn", ""),
                                "manufacturer": top.get("manufacturer", ""),
                                "value": "100nF",
                                "voltage_rating": top.get("voltage_rating", "16V"),
                                "package": pkg,
                                "jlcpcb_part_class": top.get("jlcpcb_part_class", "Basic Part"),
                                "reason": "电源退耦电容从 pF 级修正为 100nF",
                            },
                            "adjustable_fields": ["lcsc_id", "value", "voltage_rating", "mpn"],
                            "risk_note": "同步修改原理图、PCB 与 BOM 容值，不改变焊盘。",
                        }
                    )
            continue

        # 3. Missing LDO / IC decoupling or bulk cap -> synchronized SCH + PCB passive insertion
        if f.code in ("LDO_MISSING_CAP", "LDO_OUTPUT_BULK_CAP_MISSING", "MISSING_DECOUPLING_CAP", "DCDC_MISSING_HOT_LOOP_CAP"):
            covered_finding_keys.add(fkey)
            rail = f.net_name or "3V3"
            is_bulk = f.code in ("LDO_MISSING_CAP", "LDO_OUTPUT_BULK_CAP_MISSING")
            cap_kind = "bulk" if is_bulk else "decoupling"
            if (rail.upper(), cap_kind) in scheduled_new_cap_rails:
                continue
            scheduled_new_cap_rails.add((rail.upper(), cap_kind))

            rail_v = _infer_nominal_rail_voltage(rail) or 3.3
            req_v = 25.0 if rail_v >= 10.0 else (16.0 if rail_v >= 4.5 else 10.0)
            target_val = "10uF" if is_bulk else "100nF"
            target_si = 10e-6 if is_bulk else 100e-9
            pref_pkg = "0603" if is_bulk else "0402"
            cands = _find_catalog_part(
                role="capacitor",
                value_str=target_val,
                value_si=target_si,
                package=pref_pkg,
                min_voltage_v=req_v,
                prefer_basic=True,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            ) or _find_catalog_part(
                role="capacitor",
                value_str=target_val,
                value_si=target_si,
                package="0805" if is_bulk else "0603",
                min_voltage_v=req_v,
                prefer_basic=True,
                allow_live_lookup=allow_live_lookup,
                live_session_id=live_session_id,
            )
            top = cands[0] if cands else {
                "lcsc_id": "C19702" if is_bulk else "C1525",
                "mpn": "CL10A106KP8NNNC" if is_bulk else "CL05B104KO5NNNC",
                "manufacturer": "Samsung",
                "package": pref_pkg,
                "value": target_val,
                "voltage_rating": "10V" if is_bulk else "16V",
            }
            sch_x, sch_y = _pick_free_sch_spot(sch_doc, anchor_des=des)
            pcb_spot = (
                _pick_free_pcb_spot_near(doc, comp.x, comp.y, layer_id=comp.layer_id)
                if comp is not None
                else None
            )
            tier = "P0_CRITICAL" if f.code == "DCDC_MISSING_HOT_LOOP_CAP" else "P1_RECOMMENDED"
            items.append(
                {
                    "tier": tier,
                    "domain": "power_upgrade",
                    "title": f"在 '{rail}' 电源轨补增{'储能稳压' if is_bulk else '高频退耦'}电容 ({top['value']} {top['package']})",
                    "plain_summary": (
                        f"{des or '电源芯片'} 的供电轨 '{rail}' 缺少{'微法级储能稳压电容' if is_bulk else '100nF 高频退耦电容'}；"
                        f"确认后将在原理图自动新增电容（接入 {rail} 与 GND），并同步在 PCB 空白安全区放置封装焊盘与 BOM 条目（{top['lcsc_id']}）。"
                    ),
                    "finding_codes": [f.code],
                    "designators": [des] if des else [],
                    "nets": [rail, "GND"],
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "sch_primitive_patch",
                    "params": {
                        "op": "add_passive_component",
                        "role": "capacitor",
                        "prefix": "C",
                        "value": top.get("value", target_val),
                        "package": top.get("package", pref_pkg),
                        "lcsc_id": top.get("lcsc_id", ""),
                        "mpn": top.get("mpn", ""),
                        "manufacturer": top.get("manufacturer", ""),
                        "voltage_rating": top.get("voltage_rating", f"{req_v:g}V"),
                        "net_a": rail,
                        "net_b": "GND",
                        "sch_x": sch_x,
                        "sch_y": sch_y,
                        "pcb_x": pcb_spot[0] if pcb_spot else None,
                        "pcb_y": pcb_spot[1] if pcb_spot else None,
                        "anchor_designator": des,
                    },
                    "adjustable_fields": ["value", "package", "lcsc_id", "voltage_rating", "net_a", "net_b"],
                    "risk_note": "新增器件在 PCB 端仅放置焊盘与网络飞线 (PAD_NET)，实板布线前需就近拉线打孔接通电源与地。",
                }
            )
            continue

        # 4. Regulator FB divider mismatch (strictly no guessing when V_ref unknown!)
        if f.code == "REGULATOR_FB_DIVIDER_MISMATCH":
            covered_finding_keys.add(fkey)
            reg_des = f.designators[0] if len(f.designators) >= 1 else ""
            rt_des = f.designators[1] if len(f.designators) >= 2 else ""
            rb_des = f.designators[2] if len(f.designators) >= 3 else ""
            r_top = float(f.metrics.get("r_top_ohm") or 0.0)
            r_bot = float(f.metrics.get("r_bot_ohm") or 0.0)
            v_target = float(f.metrics.get("target_rail_v") or 0.0)
            reg_comp = des_to_comp.get(reg_des.upper()) if reg_des else None
            known_vref = _known_regulator_vref(reg_comp)

            can_swap_top_bot = False
            if r_top > 0 and r_bot > 0 and v_target > 0:
                swapped_gain = 1.0 + (r_bot / r_top)
                orig_gain = 1.0 + (r_top / r_bot)
                if known_vref is not None:
                    v_swapped = known_vref * swapped_gain
                    if abs(v_swapped - v_target) / v_target <= 0.10:
                        can_swap_top_bot = True
                else:
                    # Unambiguous top/bottom swap check against standard regulator V_ref rails
                    for std_vref in (0.60, 0.80, 1.25):
                        v_orig = std_vref * orig_gain
                        v_swapped = std_vref * swapped_gain
                        if abs(v_swapped - v_target) / v_target <= 0.06 and abs(v_orig - v_target) / v_target >= 0.40:
                            can_swap_top_bot = True
                            break

            if can_swap_top_bot and rt_des and rb_des:
                rt_comp = des_to_comp.get(rt_des.upper())
                rb_comp = des_to_comp.get(rb_des.upper())
                rt_pkg = _extract_smd_package(rt_comp) if rt_comp else "0402"
                rb_pkg = _extract_smd_package(rb_comp) if rb_comp else "0402"
                rt_new_val = format_resistance(r_bot)
                rb_new_val = format_resistance(r_top)
                rt_cands = _find_catalog_part(role="resistor", value_str=rt_new_val, value_si=r_bot, package=rt_pkg or "0402")
                rb_cands = _find_catalog_part(role="resistor", value_str=rb_new_val, value_si=r_top, package=rb_pkg or "0402")
                protected_designators.update({rt_des.upper(), rb_des.upper()})
                for r_d, new_v, cand_list in ((rt_des, rt_new_val, rt_cands), (rb_des, rb_new_val, rb_cands)):
                    top = cand_list[0] if cand_list else {}
                    items.append(
                        {
                            "tier": "P0_CRITICAL",
                            "domain": "power_upgrade",
                            "title": f"对调 FB 反馈电阻 {r_d} -> {new_v} (修正 '{reg_des}' 分压反接)",
                            "plain_summary": (
                                f"稳压芯片 {reg_des} 的上下反馈分压电阻 {rt_des}({format_resistance(r_top)}) 与 {rb_des}({format_resistance(r_bot)}) 明显贴反，"
                                f"对调后 (1 + Rtop/Rbot) 与目标轨 {v_target:g}V 吻合。确认后三端同步修正 {r_d} 阻值为 {new_v}。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [r_d],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                "designator": r_d,
                                "lcsc_id": top.get("lcsc_id", ""),
                                "mpn": top.get("mpn", ""),
                                "manufacturer": top.get("manufacturer", ""),
                                "value": new_v,
                                "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                                "reason": f"修正 {reg_des} 上下反馈电阻反接",
                            },
                            "adjustable_fields": ["value", "lcsc_id", "mpn"],
                            "risk_note": "请核对芯片规格书确认基准电压 Vref。",
                        }
                    )
            elif known_vref is not None and r_bot > 0 and v_target > known_vref and rt_des:
                r_top_need = r_bot * (v_target / known_vref - 1.0)
                rt_comp = des_to_comp.get(rt_des.upper())
                rt_pkg = _extract_smd_package(rt_comp) if rt_comp else "0402"
                rt_cands = _find_catalog_part(role="resistor", value_si=r_top_need, package=rt_pkg or "0402")
                if rt_cands:
                    top = rt_cands[0]
                    protected_designators.add(rt_des.upper())
                    items.append(
                        {
                            "tier": "P0_CRITICAL",
                            "domain": "power_upgrade",
                            "title": f"修正 FB 上拉电阻 {rt_des} -> {top['value']} (Vref={known_vref}V)",
                            "plain_summary": (
                                f"稳压芯片 {reg_des} 已知基准电压 Vref={known_vref}V、目标输出 {v_target:g}V、"
                                f"下电阻 {rb_des}={format_resistance(r_bot)}，计算需上拉电阻约 {format_resistance(r_top_need)}；"
                                f"建议三端同步替换 {rt_des} 为 {top['value']} ({top['lcsc_id']})。"
                            ),
                            "finding_codes": [f.code],
                            "designators": [rt_des],
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "bom_3way_sync",
                            "params": {
                                "designator": rt_des,
                                "lcsc_id": top["lcsc_id"],
                                "mpn": top.get("mpn", ""),
                                "manufacturer": top.get("manufacturer", ""),
                                "value": top["value"],
                                "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                                "reason": f"按 Vref={known_vref}V 修正 {reg_des} 输出分压电阻",
                            },
                            "adjustable_fields": ["value", "lcsc_id", "mpn"],
                            "risk_note": "请核实规格书 Vref 与允许反馈电阻电流。",
                        }
                    )
                else:
                    items.append(
                        {
                            "tier": "MANUAL_REVIEW",
                            "domain": "power_upgrade",
                            "title": f"人工核定 FB 分压电阻 {reg_des} ({rt_des}/{rb_des})",
                            "plain_summary": (
                                f"稳压器 {reg_des} 反馈分压异常（Rtop={format_resistance(r_top)}, Rbot={format_resistance(r_bot)}, "
                                f"目标轨 {v_target:g}V），基础库未找到精确匹配阻值，请人工核对并选型。"
                            ),
                            "finding_codes": [f.code],
                            "designators": list(f.designators),
                            "nets": [f.net_name] if f.net_name else [],
                            "automatable": False,
                            "selected_by_default": False,
                            "execution_mode": "manual_only",
                            "params": dict(f.metrics),
                            "adjustable_fields": [],
                            "risk_note": "不得猜测未知阻值。",
                        }
                    )
            else:
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"人工核对稳压器 {reg_des} 反馈分压电阻 ({rt_des}/{rb_des})",
                        "plain_summary": (
                            f"稳压器 {reg_des} 的反馈分压比 1+Rtop/Rbot={f.metrics.get('divider_gain')} 与目标轨 {v_target:g}V 不匹配，"
                            f"但芯片基准电压 Vref 未明确且非典型上下贴反，系统拒绝猜测阻值，请对照芯片手册核对后手工修改。"
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": dict(f.metrics),
                        "adjustable_fields": [],
                        "risk_note": "未知 Vref 时禁止自动修改反馈电阻，避免输出过压烧毁后级芯片。",
                    }
                )
            continue

        # 5. DC-DC nH inductor unit typo
        if f.code == "DCDC_INDUCTOR_VALUE_TOO_SMALL":
            covered_finding_keys.add(fkey)
            ind_des = f.designators[1] if len(f.designators) >= 2 else des
            ind_u = ind_des.strip().upper()
            if ind_u in des_to_comp:
                protected_designators.add(ind_u)
                lv_h = float(f.metrics.get("inductance_h") or 4.7e-9)
                lv_nh = lv_h * 1e9
                target_uh = 4.7 if lv_nh <= 6.8 else 10.0
                target_val = f"{target_uh:g}uH"
                items.append(
                    {
                        "tier": "P0_CRITICAL",
                        "domain": "power_upgrade",
                        "title": f"修正 DC-DC 功率电感量级 {ind_des} -> {target_val}",
                        "plain_summary": (
                            f"DC-DC 开关电源电感 {ind_des} 当前感值仅 {format_inductance(lv_h)} (射频 nH 级，极易磁饱和炸管)，"
                            f"建议修改为功率电感 {target_val}（如 4.7uH~10uH 屏蔽功率电感），并核实额定饱和电流 Isat 与焊盘尺寸。"
                        ),
                        "finding_codes": [f.code],
                        "designators": [ind_des],
                        "nets": [f.net_name] if f.net_name else [],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "bom_3way_sync",
                        "params": {
                            "designator": ind_des,
                            "value": target_val,
                            "lcsc_id": "",
                            "mpn": "",
                            "reason": "修正 DC-DC 功率电感 nH 单位错用为 μH 级",
                        },
                        "adjustable_fields": ["value", "lcsc_id", "mpn"],
                        "risk_note": "请核实所选 μH 功率电感的封装尺寸与饱和电流 Isat 是否满足峰值负载电流。",
                    }
                )
            continue

        # 6. Power series high resistance -> 0R basic jumper
        if f.code == "POWER_SERIES_HIGH_RESISTANCE" and comp is not None:
            covered_finding_keys.add(fkey)
            protected_designators.add(des_u)
            pkg = _extract_smd_package(comp) or "0603"
            cands = _find_catalog_part(role="resistor", value_str="0Ω", value_si=0.0, package=pkg)
            top = cands[0] if cands else {"lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "value": "0Ω", "jlcpcb_part_class": "Basic Part"}
            items.append(
                {
                    "tier": "P0_CRITICAL",
                    "domain": "power_upgrade",
                    "title": f"电源串联高阻修正 {des} -> 0Ω ({top['lcsc_id']})",
                    "plain_summary": (
                        f"主电源轨之间串联了高阻值电阻 {des} ({format_resistance(float(f.metrics.get('resistance_ohm') or 0))}) 会导致严重压降掉电，"
                        f"建议三端同步替换为 0Ω 跨接电阻 {top['lcsc_id']} ({top['mpn']})。"
                    ),
                    "finding_codes": [f.code],
                    "designators": [des],
                    "nets": [f.net_name] if f.net_name else [],
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "bom_3way_sync",
                    "params": {
                        "designator": des,
                        "lcsc_id": top["lcsc_id"],
                        "mpn": top.get("mpn", ""),
                        "manufacturer": top.get("manufacturer", ""),
                        "value": "0Ω",
                        "jlcpcb_part_class": top.get("jlcpcb_part_class", "Basic Part"),
                        "reason": "消除电源干路串联高阻压降",
                    },
                    "adjustable_fields": ["value", "lcsc_id", "mpn"],
                    "risk_note": "若该电阻为特殊限流/采样用途，请取消勾选并改用毫欧级采样电阻。",
                }
            )
            continue

        # 7. Power trunk neckdown -> collision-safe widening
        if f.code == "POWER_TRUNK_NECKDOWN" and f.net_name:
            covered_finding_keys.add(fkey)
            rail = f.net_name
            req_w = max(float(f.metrics.get("recommended_min_width_mil") or target_power_width_mil), target_power_width_mil)
            cand_lines: list[dict[str, Any]] = []
            obs_cache: dict[int, Any] = {}
            for ln in doc.lines.values():
                if ln.net_name.upper() != rail.upper() or ln.locked or ln.width >= req_w - 0.2:
                    continue
                seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                if seg_ls.length < 18.0:
                    continue
                if ln.layer_id not in obs_cache:
                    obs_cache[ln.layer_id] = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
                f_obs = obs_cache[ln.layer_id]
                d_obs = float(seg_ls.distance(f_obs)) if not f_obs.is_empty else 999.0
                safe_w = round(min(req_w, 2.0 * (d_obs - min_clearance_mil)), 2)
                if safe_w >= ln.width + 1.5 and safe_w >= 14.0:
                    cand_lines.append({"line_id": ln.id, "old_width_mil": ln.width, "new_width_mil": safe_w})
            if cand_lines:
                items.append(
                    {
                        "tier": "P0_CRITICAL" if f.severity == "CRITICAL" else "P1_RECOMMENDED",
                        "domain": "power_upgrade",
                        "title": f"加粗电源干路 '{rail}' 细线 ({len(cand_lines)} 段 -> ≤{req_w:g} mil)",
                        "plain_summary": (
                            f"电源轨 '{rail}' 存在载流瓶颈细线，确认后将在保证异网间距 ≥{min_clearance_mil} mil 的前提下，"
                            f"自动将 {len(cand_lines)} 段细导线加粗至最高 {req_w:g} mil。"
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [rail],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "pcb_geometry_fix",
                        "params": {
                            "op": "widen_power_trunk",
                            "net": rail,
                            "target_width_mil": req_w,
                            "min_clearance_mil": min_clearance_mil,
                            "line_ids": [c["line_id"] for c in cand_lines],
                        },
                        "adjustable_fields": ["target_width_mil", "min_clearance_mil"],
                        "risk_note": "线宽已按周边异网障碍物做防撞钳位，不会引发间距 DRC 报错。",
                    }
                )
            continue

        # 8. Power via current bottleneck -> parallel NORMAL power vias
        if f.code == "POWER_VIA_CURRENT_BOTTLENECK" and f.net_name and f.location_mil is not None:
            covered_finding_keys.add(fkey)
            rail = f.net_name
            vx, vy = f.location_mil
            spots = _find_parallel_power_via_spots(
                doc, rail, vx, vy, count=2, min_clearance_mil=min_clearance_mil
            )
            if spots:
                items.append(
                    {
                        "tier": "P1_RECOMMENDED",
                        "domain": "power_upgrade",
                        "title": f"电源换层瓶颈 '{rail}' 并联补打 {len(spots)} 颗 NORMAL 电源过孔",
                        "plain_summary": (
                            f"电源轨 '{rail}' 在 ({vx:.1f}, {vy:.1f}) mil 处仅靠单颗小过孔换层，载流不足；"
                            f"确认后将在旁侧安全净空区并联补打 {len(spots)} 颗 0.3/0.6mm 标准电源过孔 (NORMAL)。"
                        ),
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [rail],
                        "automatable": True,
                        "selected_by_default": True,
                        "execution_mode": "pcb_geometry_fix",
                        "params": {
                            "op": "add_parallel_power_vias",
                            "net": rail,
                            "anchor_xy": [vx, vy],
                            "via_count": len(spots),
                            "via_coords": [[sx, sy] for sx, sy in spots],
                            "hole_diameter_mil": 11.811,
                            "via_diameter_mil": 23.622,
                            "min_clearance_mil": min_clearance_mil,
                        },
                        "adjustable_fields": ["via_count", "hole_diameter_mil", "via_diameter_mil"],
                        "risk_note": "过孔坐标经过全层异网障碍与板框 15 mil 内缩校验。",
                    }
                )
            else:
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "power_upgrade",
                        "title": f"电源过孔 '{rail}' 周围空间受限需人工腾挪补孔",
                        "plain_summary": f"电源轨 '{rail}' 在 ({vx:.1f}, {vy:.1f}) mil 处周边走线过密，无法自动放下并联电源过孔，请手动挪线后补孔。",
                        "finding_codes": [f.code],
                        "designators": list(f.designators),
                        "nets": [rail],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": dict(f.metrics),
                        "adjustable_fields": [],
                    }
                )

    # 9. Power copper pour reshaping (from existing overflowing/undersized power pours OR neckdowns OR explicit requests)
    copper_layers = doc.copper_layer_ids() or [1, 2]
    for req in upgrade_requests or []:
        if not isinstance(req, dict):
            continue
        rtype = str(req.get("type") or "").strip().lower()
        if rtype in ("reshape_power_pour", "add_power_pour"):
            net = str(req.get("net") or req.get("rail") or "3V3").strip()
            lid = int(req.get("layer_id") or (copper_layers[1] if len(copper_layers) > 2 else copper_layers[-1]))
            expand_mil = float(req.get("expand_mil") or 40.0)
            target_pour = next(
                (pr for pr in doc.pours.values() if pr.net_name.upper() == net.upper() and pr.layer_id == lid),
                None,
            )
            if target_pour is not None:
                p_poly = parse_complex_polygon(target_pour.path)
                explicit_coords = req.get("coords")
                if explicit_coords:
                    coords = [(float(x), float(y)) for x, y in explicit_coords]
                    base_coords = [[float(x), float(y)] for x, y in coords]
                    base_expand_mil = 0.0
                    eff_expand_mil = float(req.get("expand_mil") or 0.0)
                else:
                    coords = _compute_power_pour_coords(doc, net, p_poly, expand_mil=expand_mil)
                    base_coords = (
                        [[round(float(x), 2), round(float(y), 2)] for x, y in list(p_poly.exterior.coords)[:-1]]
                        if (p_poly is not None and not p_poly.is_empty)
                        else ([[float(x), float(y)] for x, y in coords] if coords else [])
                    )
                    base_expand_mil = expand_mil if (p_poly is not None and not p_poly.is_empty) else 0.0
                    eff_expand_mil = expand_mil
                if coords:
                    scheduled_pour_targets.add((net.upper(), lid))
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "power_upgrade",
                            "title": f"重塑电源铺铜 '{net}' (L{lid}, 扩边 {eff_expand_mil:g} mil)",
                            "plain_summary": (
                                f"对电源网络 '{net}' 在 L{lid} 层的铺铜区域进行整形扩展（自动按板框内缩与 PROHIBIT 禁铺区裁切，并清除旧 POURED 缓存）。"
                            ),
                            "finding_codes": ["POWER_POUR_RESHAPE"],
                            "designators": [],
                            "nets": [net],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_pour_reshape",
                            "params": {
                                "op": "reshape_pour",
                                "pour_id": target_pour.id,
                                "net": net,
                                "layer_id": lid,
                                "expand_mil": eff_expand_mil,
                                "base_expand_mil": base_expand_mil,
                                "base_coords": base_coords,
                                "coords": [[float(x), float(y)] for x, y in coords],
                            },
                            "adjustable_fields": ["expand_mil", "net", "layer_id"],
                            "risk_note": "重塑后若接入嘉立创EDA实机，会自动执行 rebuildAllCopperRegions 重铺铜。",
                        }
                    )
            else:
                coords = req.get("coords") or _compute_power_pour_coords(doc, net, None, expand_mil=expand_mil)
                if coords:
                    scheduled_pour_targets.add((net.upper(), lid))
                    items.append(
                        {
                            "tier": "P1_RECOMMENDED",
                            "domain": "power_upgrade",
                            "title": f"新增电源铺铜 '{net}' (L{lid})",
                            "plain_summary": f"在 L{lid} 层为电源轨 '{net}' 新增铺铜区域（自动避让板边与禁铺铜区），降低电源阻抗与温升。",
                            "finding_codes": ["POWER_POUR_ADD"],
                            "designators": [],
                            "nets": [net],
                            "automatable": True,
                            "selected_by_default": True,
                            "execution_mode": "pcb_pour_reshape",
                            "params": {
                                "op": "add_pour",
                                "net": net,
                                "layer_id": lid,
                                "expand_mil": expand_mil,
                                "base_expand_mil": expand_mil,
                                "base_coords": [[float(x), float(y)] for x, y in coords],
                                "coords": [[float(x), float(y)] for x, y in coords],
                            },
                            "adjustable_fields": ["expand_mil", "net", "layer_id"],
                            "risk_note": "新增铺铜仅覆盖该电源轨，请注意同层其他网络走线间距。",
                        }
                    )

        elif rtype in ("ldo_to_buck", "buck_upgrade", "replace_ldo_with_buck"):
            ldo_des = str(req.get("designator") or "U2").strip()
            vin_v = float(req.get("vin_v") or 12.0)
            vout_v = float(req.get("vout_v") or 3.3)
            items.append(
                _build_ldo_to_buck_manual_item(ldo_des=ldo_des, vin_v=vin_v, vout_v=vout_v)
            )

    # Auto-detect existing power POURs that protrude outside board_outline or collide with PROHIBIT keepouts
    keepout_geoms_by_layer: dict[int, list[Any]] = {}
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                keepout_geoms_by_layer.setdefault(rg.layer_id, []).append(g)

    for pr in doc.pours.values():
        if not _is_power_net(pr.net_name):
            continue
        key = (pr.net_name.strip().upper(), pr.layer_id)
        if key in scheduled_pour_targets:
            continue
        p_poly = parse_complex_polygon(pr.path)
        if p_poly is None or p_poly.is_empty:
            continue
        needs_clip = False
        if board_poly is not None and not board_poly.buffer(-5.0).contains(p_poly):
            needs_clip = True
        for k_lid in (pr.layer_id, 0, 12):
            for kg in keepout_geoms_by_layer.get(k_lid, []):
                if p_poly.intersection(kg).area > 10.0:
                    needs_clip = True
                    break
        if needs_clip:
            coords = [(round(float(x), 2), round(float(y), 2)) for x, y in list(p_poly.exterior.coords)[:-1]]
            scheduled_pour_targets.add(key)
            items.append(
                {
                    "tier": "P1_RECOMMENDED",
                    "domain": "power_upgrade",
                    "title": f"裁切/重塑越界电源铺铜 '{pr.net_name}' (L{pr.layer_id})",
                    "plain_summary": (
                        f"电源铺铜 '{pr.net_name}' (L{pr.layer_id}) 存在越出板框或侵入禁铺铜区的部分，"
                        f"确认后将按板框内缩与禁铺区自动裁切整形并清除旧 POURED 缓存。"
                    ),
                    "finding_codes": ["POWER_POUR_BOUNDARY_CLIP"],
                    "designators": [],
                    "nets": [pr.net_name],
                    "automatable": True,
                    "selected_by_default": True,
                    "execution_mode": "pcb_pour_reshape",
                    "params": {
                        "op": "reshape_pour",
                        "pour_id": pr.id,
                        "net": pr.net_name,
                        "layer_id": pr.layer_id,
                        "expand_mil": 0.0,
                        "coords": [[x, y] for x, y in coords],
                    },
                    "adjustable_fields": ["net", "layer_id"],
                    "risk_note": "自动裁切越界铜皮，不影响板内有效铺铜连接。",
                }
            )

    return items, protected_min_voltage_by_des, protected_designators, covered_finding_keys


def _build_ldo_to_buck_manual_item(*, ldo_des: str, vin_v: float, vout_v: float) -> dict[str, Any]:
    """Explicit honest MANUAL_REVIEW checklist for LDO (SOT-223) -> Switching Buck (SOT-23-6) migration."""
    checklist = [
        f"1. 原理图拆除原 3 引脚线性稳压器 {ldo_des} (如 AMS1117 SOT-223)，替换为 6 引脚同步降压芯片 TPS54302DDCR (LCSC: C8598, SOT-23-6, 4.5~28V 3A)。",
        "2. 补齐 Buck 外围拓扑：BOOT 自举电容 100nF 50V (C307331)、输入高压储能电容 10uF 25V (C15850) + 100nF (C307331)、功率电感 4.7uH~10uH (Isat >= 3.5A)、输出电容 22uF 25V (C45783) x2。",
        f"3. 按公式 Vout = 0.596V * (1 + R_top / R_bot) 配置反馈分压电阻（如目标 {vout_v:g}V：R_top=45.3kΩ/47kΩ, R_bot=10kΩ C25744）。",
        "4. PCB 布局重绘：输入电容 C_in 紧贴 VIN/GND 热回路 (<15 mm²)，功率电感紧贴 SW 脚同层短粗直连（禁止穿层过孔或大铜皮辐射）。",
    ]
    bom_parts = [
        {"role": "Buck IC", "lcsc_id": "C8598", "mpn": "TPS54302DDCR", "package": "SOT-23-6", "spec": "28V 3A 同步降压"},
        {"role": "输入电容", "lcsc_id": "C15850", "mpn": "CL21A106KAYNNNE", "package": "0805", "spec": "10uF 25V Basic"},
        {"role": "自举/高频退耦", "lcsc_id": "C307331", "mpn": "CL05B104KB54PNC", "package": "0402", "spec": "100nF 50V Basic"},
        {"role": "输出储能电容", "lcsc_id": "C45783", "mpn": "CL21A226MAQNNNE", "package": "0805", "spec": "22uF 25V Basic"},
        {"role": "FB 下拉电阻", "lcsc_id": "C25744", "mpn": "0402WGF1002TCE", "package": "0402", "spec": "10kΩ ±1% Basic"},
    ]
    return {
        "tier": "MANUAL_REVIEW",
        "domain": "power_upgrade",
        "title": f"LDO ({ldo_des}) 升级为开关 Buck (TPS54302) 人工重构清单",
        "plain_summary": (
            f"将 3 引脚 LDO ({ldo_des}, {vin_v:g}V->{vout_v:g}V) 升级为 6 引脚同步降压 DC-DC (SOT-23-6) 属于跨拓扑结构改版，"
            f"需新增电感、自举电容与反馈电阻并重画 SW 热回路，系统不能假装通过改 BOM 自动连线；已为您列出完整改版检查清单与已验证立创商城料号。"
        ),
        "finding_codes": ["LDO_TO_BUCK_TOPOLOGY_MIGRATION"],
        "designators": [ldo_des],
        "nets": [],
        "automatable": False,
        "selected_by_default": False,
        "execution_mode": "manual_only",
        "params": {
            "ldo_designator": ldo_des,
            "vin_v": vin_v,
            "vout_v": vout_v,
            "recommended_buck_lcsc": "C8598",
            "recommended_buck_mpn": "TPS54302DDCR",
            "checklist": checklist,
            "verified_bom_parts": bom_parts,
        },
        "adjustable_fields": [],
        "risk_note": "能力边界说明：3引脚 SOT-223 封装与 6引脚 SOT-23-6 开关电源拓扑不兼容，必须由工程师确认原理图与热回路布局。",
    }
