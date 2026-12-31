"""v4.5 Universal Auto-Surfaced `plan_board_reshape` Recommendations & Profile Advisor.

Zero-hardcoding deterministic recommendation builder surfacing v4.4/v4.5 executors directly
in `plan_board_reshape` without adding any new top-level MCP/compact tools:
1. `PTH_PAD_ANNULAR_RING_VIOLATION` -> `P0_CRITICAL` (`fix_broken_mounting_holes`).
2. `GND_PLANES_NO_STITCHING_VIAS` -> `P1_RECOMMENDED` (`gnd_stitching`, 7.5 mm grid).
3. Unprotected external positive & negative power rails -> `P1_RECOMMENDED`
   (`power_rail_protection` / `neg_power_rail_protection`, `selected_by_default=False`).
4. Op-amp capacitive load / virtual ground (`OPAMP_CAPACITIVE_LOAD_STABILITY_RISK` /
   `OPAMP_CLASSB_VIRTUAL_GND_DEADBAND`) -> `P1_RECOMMENDED` (`opamp_r_iso`).
5. Explicit authorized `rewire_component_pins` proposals gated under `mutation_guard`.
6. Fast board-profile proactive recommendations for formal 3-column audit reports.
"""

from __future__ import annotations

import re
from typing import Any

from rf_pilot.eprj3.geometry import is_ground_net_name
from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument, pad_belongs_to_comp_id
from rf_pilot.eprj3.sch_parser import SchematicDocument
from .analog_dfm_audit import _infer_signed_dc_rail_voltage
from .ir_drop import infer_rail_nominal_voltage, is_positive_power_rail
from .preflight import PreflightFinding, PreflightReport
from .rf_chain import _build_comp_net_maps, _extract_device_name, _is_rf_connector
from .rlc_audit import classify_component_role, is_component_dnp, parse_resistance_ohm

REWIRE_CONFIRMATION_HINT = (
    "如需授权定向改脚 (rewire_component_pins)，可在 `pin_rewire_ops` 或 `upgrade_requests` "
    '中显式传入 `[{"designator": "U1", "pin": "3", "from_net": "OLD_NET", "to_net": "NEW_NET"}]`，'
    "系统将在 `mutation_guard` 引脚级白名单门禁下同步更新 SCH+PCB。"
)

_POWER_CONN_DES_RE = re.compile(r"^(?:J|JP|P|H|CN|CON|DC|PWR|BAT|VIN|TB|X)\d*$", re.IGNORECASE)
_RF_CONN_TEXT_RE = re.compile(
    r"(?<![A-Z0-9])(?:SMA|SMB|SMC|BNC|TNC|MMCX|MCX|IPEX|U\.?FL|UFL|COAX|RF_?CONN|CHIP_?ANT|ANTENNA)(?![A-Z0-9])",
    re.IGNORECASE,
)
_NEG_RAIL_NAME_RE = re.compile(
    r"^(?:-\d+(?:\.\d+)?V\d*|-\s*V(?:CC|DD|IN|EE|S|OUT)?|A?D?VEE(?:_\w+)?|VNEG(?:_\w+)?|V_NEG(?:_\w+)?|NEG_?V\w*|VS-|V-|N\d+(?:\.\d+)?V\d*)$",
    re.IGNORECASE,
)
_ALREADY_SPLIT_RAIL_RE = re.compile(r"(?:_PROT|_FILT|_ISO|_RAW|_STAGE\d*|_B\d+|_DBG)$", re.IGNORECASE)
_PROT_PART_KW = (
    "AO3401", "AO3400", "SI2301", "SI2302", "SS14", "SS34", "SS54", "1N5819", "B5819", "MB6S",
    "SMBJ", "SMAJ", "PMEG", "TVS", "SCHOTTKY", "FUSE", "PTC", "PPTC", "POLY", "MOSFET", "PMOS", "NMOS", "ESDA", "PESD", "USBLC",
)
_FERRITE_KW = ("FERRITE", "BEAD", "BLM", "GZ1608", "UPZ", "MPZ", "FB0", "磁珠")
_REG_OUT_PIN_RE = re.compile(r"^(?:V?OUT\d*|VO\d*|SW\d*|LX\d*|VREG\d*)$", re.IGNORECASE)
_REG_IN_PIN_RE = re.compile(r"^(?:V?IN\d*|PVIN\d*|AVIN\d*|VCC\d*|VDD\d*)$", re.IGNORECASE)
_NON_CONN_ROLES = frozenset({
    "resistor", "capacitor", "inductor", "ferrite_bead", "diode", "tvs_esd", "led", "transistor", "crystal", "ldo", "dcdc", "ic",
})
_CONFLICT_RAIL_OPS = frozenset({
    "power_rail_protection", "add_power_rail_protection", "neg_power_rail_protection", "split_net_insert", "widen_power_trunk",
})


def _comp_blob_upper(comp: ComponentPrimitive) -> str:
    parts = [comp.designator or "", _extract_device_name(comp)]
    for k in ("Value", "FootprintName", "Supplier Footprint", "Manufacturer Part", "LCSC Part Name", "DeviceName"):
        v = comp.attrs.get(k)
        if v and not str(v).startswith("={"):
            parts.append(str(v))
    return " ".join(parts).upper()


def _finding_key(f: PreflightFinding) -> tuple[str, str, str]:
    des0 = f.designators[0] if f.designators else ""
    return (f.code, des0.upper(), (f.net_name or "").upper())


def _existing_ops_by_net(existing_items: list[dict[str, Any]] | None) -> tuple[set[str], dict[str, set[str]]]:
    all_ops: set[str] = set()
    ops_by_net: dict[str, set[str]] = {}
    for it in existing_items or ():
        params = dict(it.get("params") or {})
        op = str(params.get("op") or "").strip().lower()
        if not op:
            continue
        all_ops.add(op)
        nets = {str(n).strip().upper() for n in (it.get("nets") or []) if str(n).strip()}
        for pk in ("net", "rail_net", "vin_raw_net", "source_net", "out_net"):
            if pv := str(params.get(pk) or "").strip().upper():
                nets.add(pv)
        for nu in nets:
            ops_by_net.setdefault(nu, set()).add(op)
    return all_ops, ops_by_net


def _classify_external_rail(net_name: str) -> tuple[str | None, float | None]:
    """Classify a candidate net as `('positive'|'negative', nominal_v)` or `(None, None)`."""
    s = (net_name or "").strip()
    u = s.upper()
    if not s or s.startswith("$") or is_ground_net_name(u) or _ALREADY_SPLIT_RAIL_RE.search(u):
        return None, None
    v_signed, _ = _infer_signed_dc_rail_voltage(s)
    if v_signed is not None:
        return ("negative", round(v_signed, 3)) if v_signed < -0.5 else (("positive", round(v_signed, 3)) if v_signed > 0.5 else (None, None))
    if _NEG_RAIL_NAME_RE.match(u):
        return "negative", None
    if is_positive_power_rail(u):
        v_pos = infer_rail_nominal_voltage(u)
        return "positive", round(v_pos, 3) if v_pos is not None else None
    return None, None


def _find_internally_regulated_output_nets(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]], roles: dict[str, str],
) -> set[str]:
    """Identify rails driven as outputs by on-board LDO/DCDC regulators."""
    reg_outs: set[str] = set()
    for cid, comp in doc.components.items():
        if is_component_dnp(comp) or roles.get(cid) not in ("ldo", "dcdc"):
            continue
        pmap, pmeta = comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
        explicit_out = False
        for pnum, pnet in pmap.items():
            if not pnet or is_ground_net_name(pnet):
                continue
            pname = re.sub(r"[\s_]", "", str((pmeta.get(pnum) or {}).get("name") or "").upper())
            if pname and _REG_OUT_PIN_RE.match(pname):
                reg_outs.add(pnet.strip().upper())
                explicit_out = True
        if not explicit_out:
            pos_rails: list[tuple[float, str]] = []
            for pnum, pnet in pmap.items():
                if not pnet or is_ground_net_name(pnet):
                    continue
                pname = re.sub(r"[\s_]", "", str((pmeta.get(pnum) or {}).get("name") or "").upper())
                if pname and _REG_IN_PIN_RE.match(pname):
                    continue
                pol, v_nom = _classify_external_rail(pnet)
                if pol == "positive" and v_nom is not None:
                    pos_rails.append((v_nom, pnet.strip().upper()))
            unique_v = sorted({(v, n) for v, n in pos_rails})
            if len(unique_v) >= 2 and unique_v[0][0] < unique_v[-1][0]:
                reg_outs.add(unique_v[0][1])
    return reg_outs


def _is_power_input_connector(cid: str, comp: ComponentPrimitive, roles: dict[str, str]) -> bool:
    if is_component_dnp(comp) or roles.get(cid, "other") in _NON_CONN_ROLES:
        return False
    if _is_rf_connector(comp, _extract_device_name(comp)) or _RF_CONN_TEXT_RE.search(_comp_blob_upper(comp)):
        return False
    return roles.get(cid) == "connector" or bool(_POWER_CONN_DES_RE.match((comp.designator or "").strip()))


def _inspect_rail_protection_state(
    doc: PcbDocument, rail_net: str, comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]], roles: dict[str, str],
) -> dict[str, bool]:
    """Inspect whether `rail_net` already has reverse-polarity protection, LED, ferrite bead, or 0Ω debug split."""
    has_rev_prot = has_led = has_ferrite = has_0ohm = False
    rail_u = rail_net.strip().upper()
    direct_cids = {c for nk, cs in net_to_comps.items() if nk.strip().upper() == rail_u for c in cs}

    for cid in direct_cids:
        comp = doc.components.get(cid)
        if comp is None or is_component_dnp(comp):
            continue
        role, blob, des_u = roles.get(cid, "other"), _comp_blob_upper(comp), (comp.designator or "").strip().upper()
        non_gnd = [n.strip() for n in comp_pins.get(cid, {}).values() if n and n.strip() and not is_ground_net_name(n)]
        if role in ("diode", "tvs_esd", "transistor") or any(kw in blob for kw in _PROT_PART_KW):
            has_rev_prot = True
        if role == "led" or des_u.startswith("LED"):
            has_led = True
        if role == "ferrite_bead" or des_u.startswith("FB") or any(kw in blob for kw in _FERRITE_KW):
            has_ferrite = True
        if role == "resistor":
            rv = parse_resistance_ohm(comp)
            if rv is not None and 0.0 <= rv <= 0.25 and len(non_gnd) >= 2:
                has_0ohm = True
            for other_net in non_gnd:
                if other_net.upper() == rail_u:
                    continue
                for oc in net_to_comps.get(other_net, set()):
                    ocomp = doc.components.get(oc)
                    if oc != cid and ocomp is not None and not is_component_dnp(ocomp):
                        if roles.get(oc) == "led" or (ocomp.designator or "").strip().upper().startswith("LED"):
                            has_led = True
    return {"has_rev_prot": has_rev_prot, "has_led": has_led, "has_ferrite": has_ferrite, "has_0ohm": has_0ohm}


def _discover_external_power_rails(
    doc: PcbDocument, comp_pins: dict[str, dict[str, str]],
    net_to_comps: dict[str, set[str]], roles: dict[str, str],
) -> list[dict[str, Any]]:
    """Zero-hardcoding discovery of primary external positive & negative power rails from board connectors."""
    reg_outs = _find_internally_regulated_output_nets(doc, comp_pins, roles)
    rail_connectors: dict[str, dict[str, Any]] = {}

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if not _is_power_input_connector(cid, comp, roles):
            continue
        des = (comp.designator or cid).strip()
        for pnum, pnet in sorted(comp_pins.get(cid, {}).items()):
            pol, v_nom = _classify_external_rail(pnet)
            if pol is None or pnet.strip().upper() in reg_outs:
                continue
            net_clean = pnet.strip()
            entry = rail_connectors.setdefault(net_clean.upper(), {
                "rail_net": net_clean, "polarity": pol, "nominal_v": v_nom,
                "connector_designators": [], "source_pins": [],
            })
            if des not in entry["connector_designators"]:
                entry["connector_designators"].append(des)
            if [des, str(pnum).strip()] not in entry["source_pins"]:
                entry["source_pins"].append([des, str(pnum).strip()])

    if not rail_connectors:
        return []

    pos_vs = [abs(e["nominal_v"]) for e in rail_connectors.values() if e["polarity"] == "positive" and e["nominal_v"]]
    def_pos_v, def_neg_v = (pos_vs[0] if pos_vs else 5.0), (-pos_vs[0] if pos_vs else -12.0)

    results: list[dict[str, Any]] = []
    for net_u, entry in sorted(rail_connectors.items(), key=lambda kv: (0 if kv[1]["polarity"] == "positive" else 1, kv[0])):
        rail_net = entry["rail_net"]
        conn_des_u = {d.upper() for d in entry["connector_designators"]}
        src_keys = {(p[0].upper(), p[1]) for p in entry["source_pins"]}
        load_cids = [
            c for c in net_to_comps.get(rail_net, set())
            if c in doc.components and not is_component_dnp(doc.components[c])
            and (doc.components[c].designator or c).strip().upper() not in conn_des_u
        ]
        if not load_cids:
            continue

        dn_pins: list[list[str]] = []
        seen_dn: set[tuple[str, str]] = set()
        for p in doc.pads.values():
            if (p.net_name or "").strip().upper() != net_u:
                continue
            owner = next((c for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), None)
            if owner is None or not owner.designator:
                continue
            k = (owner.designator.strip().upper(), str(p.num).strip())
            if k not in src_keys and k not in seen_dn:
                seen_dn.add(k)
                dn_pins.append([owner.designator.strip(), str(p.num).strip()])

        v_nom = entry["nominal_v"] if entry["nominal_v"] is not None else (def_pos_v if entry["polarity"] == "positive" else def_neg_v)
        prot = _inspect_rail_protection_state(doc, rail_net, comp_pins, net_to_comps, roles)
        results.append({**entry, "nominal_v": round(float(v_nom), 3), "downstream_pins": dn_pins, "load_count": len(load_cids), **prot})
    return results


def _build_mounting_hole_item(f: PreflightFinding) -> dict[str, Any]:
    m = dict(f.metrics or {})
    viol_cnt = int(m.get("violation_count") or len(m.get("pad_refs") or []) or 1)
    worst_drill, worst_pad, worst_ring = float(m.get("worst_drill_mm") or 0.0), float(m.get("worst_pad_mm") or 0.0), float(m.get("worst_annular_ring_mm") or 0.0)
    return {
        "tier": "P0_CRITICAL", "domain": "pcb_layout",
        "title": f"自动修复破损安装孔/通孔焊盘焊环 ({viol_cnt} 处, PTH_PAD_ANNULAR_RING_VIOLATION)",
        "plain_summary": (
            f"检测到 {viol_cnt} 处通孔/安装孔焊盘钻孔破环或焊环不足"
            f"（最差孔径 {worst_drill:.2f} mm / 焊盘 {worst_pad:.2f} mm，单边焊环 {worst_ring:.3f} mm）；"
            "确认后按 mode='auto' 自动修复（非电气孔转为 NPTH 机械孔或按孔径 +1.6 mm 扩容焊盘外径）。"
        ),
        "finding_codes": [f.code], "designators": list(f.designators or []), "nets": [f.net_name] if f.net_name else [],
        "automatable": True, "selected_by_default": True, "execution_mode": "pcb_geometry_fix",
        "params": {"op": "fix_broken_mounting_holes", "mode": "auto", "enlarge_margin_mm": 1.6},
        "adjustable_fields": ["mode", "enlarge_margin_mm"],
        "risk_note": "自动修复仅修正违规通孔/安装孔焊盘外径或转为 NPTH 机械孔，并校验与邻近异网络铜皮安全间距。",
    }


def _build_zero_via_gnd_stitching_item(f: PreflightFinding) -> dict[str, Any]:
    m = dict(f.metrics or {})
    cov_map = dict(m.get("layer_coverage_pct") or {})
    cov_txt = "、".join(f"{k}({v}%)" for k, v in cov_map.items()) if cov_map else f"{len(m.get('gnd_layers') or []) or 2} 个地铜层"
    return {
        "tier": "P1_RECOMMENDED", "domain": "rf_si_emc",
        "title": "全板 0 地孔多层地平面补打防撞 GND 缝合过孔网格 (`GND_PLANES_NO_STITCHING_VIAS`)",
        "plain_summary": f"检测到 {cov_txt} 存在大面积地铜但全板 GND 缝合过孔数为 0；确认后将按 7.5 mm 网格与 >=7.5 mil 异网络净距全板均匀补打 SUTURE 防撞地过孔。",
        "finding_codes": [f.code], "designators": list(f.designators or []), "nets": [f.net_name or "GND"],
        "automatable": True, "selected_by_default": True, "execution_mode": "pcb_geometry_fix",
        "params": {"op": "gnd_stitching", "grid_pitch_mm": 7.5, "min_clearance_mil": 7.5},
        "adjustable_fields": ["grid_pitch_mm", "min_clearance_mil"],
        "risk_note": "补孔严格避让焊盘、走线、异网络铜皮及板框净距，不破坏既有布线。",
    }


def _build_opamp_r_iso_items(
    doc: PcbDocument, preflight_report: PreflightReport, sch_doc: SchematicDocument | None,
    covered_keys: set[tuple[str, str, str]], existing_items: list[dict[str, Any]] | None,
) -> list[dict[str, Any]]:
    """Surface `P1_RECOMMENDED` `opamp_r_iso` items for capacitive-load or virtual-ground op-amps."""
    existing_oa = {
        (str((it.get("params") or {}).get("opamp_designator") or "").strip().upper(), str((it.get("params") or {}).get("out_net") or "").strip().upper())
        for it in (existing_items or ()) if str((it.get("params") or {}).get("op") or "").strip().lower() == "opamp_r_iso"
    }
    grouped: dict[tuple[str, str], list[PreflightFinding]] = {}
    for f in preflight_report.findings:
        if f.code in ("OPAMP_CAPACITIVE_LOAD_STABILITY_RISK", "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND") and _finding_key(f) not in covered_keys and f.designators and f.net_name:
            grouped.setdefault((f.designators[0].strip().upper(), f.net_name.strip().upper()), []).append(f)

    items: list[dict[str, Any]] = []
    for (oa_des_u, out_net_u), flist in sorted(grouped.items()):
        for f in flist:
            covered_keys.add(_finding_key(f))
        if (oa_des_u, out_net_u) in existing_oa:
            continue
        oa_des, out_net = flist[0].designators[0], flist[0].net_name
        oa_comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == oa_des_u), None)
        oa_up: list[list[str]] = []
        oa_out_pin = oa_neg_pin = ""

        if oa_comp is not None:
            pmeta = doc.component_pin_meta.get(oa_comp.id, {})
            for p_obj in doc.pads.values():
                if pad_belongs_to_comp_id(p_obj.id, oa_comp.id) and (p_obj.net_name or "").strip().upper() == out_net_u:
                    pnum_s = str(p_obj.num).strip()
                    oa_up.append([oa_des, pnum_s])
                    pname_u = str((pmeta.get(pnum_s) or {}).get("name") or "").upper()
                    if "OUT" in pname_u and not oa_out_pin:
                        oa_out_pin = pnum_s
                    elif ("-IN" in pname_u or "IN-" in pname_u or "INV" in pname_u) and not oa_neg_pin:
                        oa_neg_pin = pnum_s
        if not oa_out_pin:
            for f in flist:
                if mpin := str((f.metrics or {}).get("out_pin") or "").strip():
                    oa_out_pin = mpin
                    if [oa_des, mpin] not in oa_up:
                        oa_up.append([oa_des, mpin])
                    break
        if sch_doc is not None and not oa_up:
            oa_up = [[oa_des, str(pn).strip()] for pn, net in sch_doc.get_component_pin_nets(oa_des).items() if (net or "").strip().upper() == out_net_u]

        codes = sorted({f.code for f in flist})
        has_deadband, has_cap = "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND" in codes, "OPAMP_CAPACITIVE_LOAD_STABILITY_RISK" in codes
        include_dummy = has_deadband or any(bool((f.metrics or {}).get("unity_gain_follower")) for f in flist)
        v_guess = infer_rail_nominal_voltage(out_net)
        rail_v = round(float(v_guess), 2) if (v_guess is not None and 0.5 <= v_guess <= 24.0) else 2.5

        oa_params: dict[str, Any] = {
            "op": "opamp_r_iso", "opamp_designator": oa_des, "out_net": out_net,
            "r_iso_ohm": 10.0, "include_dummy_load": include_dummy, "dummy_load_ohm": 1000.0, "rail_v": rail_v,
        }
        if oa_up:
            oa_params["upstream_pins"] = oa_up
        if oa_out_pin:
            oa_params["out_pin"] = oa_out_pin
        if oa_neg_pin:
            oa_params["neg_in_pin"] = oa_neg_pin

        reasons = (["直驱容性负载存在相位裕度不足/自激风险"] if has_cap else []) + (["单电源 Class-B 虚地缓冲存在交越死区"] if has_deadband else [])
        items.append({
            "tier": "P1_RECOMMENDED", "domain": "analog_circuit",
            "title": f"运放 {oa_des} 输出 '{out_net}' 插入环外隔离电阻 R_iso{'与 Class-A 偏置电阻' if include_dummy else ''}",
            "plain_summary": (
                f"运放 {oa_des} 输出 '{out_net}' {'且'.join(reasons) or '需环外隔离稳定'}；"
                "确认后将保持 OUT/-IN 反馈在环内，在输出端串入 10Ω 环外隔离电阻 R_iso"
                + ("并在环内并联 1kΩ Class-A 假负载电阻（0 mV 直流压降）。" if include_dummy else "。")
            ),
            "finding_codes": codes, "designators": sorted({d for f in flist for d in f.designators}), "nets": [out_net],
            "automatable": True, "selected_by_default": True, "execution_mode": "sch_primitive_patch",
            "params": oa_params, "adjustable_fields": ["r_iso_ohm", "include_dummy_load", "dummy_load_ohm"],
            "risk_note": "环外串入 R_iso 仅移动下游容性/负载节点，保持运放反馈引脚闭环完整。",
        })
    return items


def _build_power_protection_items(
    doc: PcbDocument, preflight_report: PreflightReport,
    existing_items: list[dict[str, Any]] | None, upgrade_requests: list[dict[str, Any]] | None,
) -> list[dict[str, Any]]:
    """Build proactive positive & negative rail protection proposals from real external power rails."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    _, ops_by_net = _existing_ops_by_net(existing_items)
    blocked_nets_u = {
        (f.net_name or "").strip().upper() for f in preflight_report.findings
        if f.code == "PACKAGE_PINOUT_MISMATCH" and str(f.severity).upper() == "CRITICAL" and f.net_name
    }
    explicit_req_u = {
        str(req.get("rail_net") or req.get("net") or req.get("vin_raw_net") or "").strip().upper()
        for req in (upgrade_requests or ())
        if isinstance(req, dict) and str(req.get("type") or "").strip().lower() in (
            "power_rail_protection", "add_power_rail_protection", "neg_power_rail_protection", "power_protection",
        )
    } - {""}

    rails = _discover_external_power_rails(doc, comp_pins, net_to_comps, roles)
    board_led_claimed = any(r["has_led"] for r in rails)
    items: list[dict[str, Any]] = []

    for r in rails:
        rail_net, net_u = r["rail_net"], r["rail_net"].upper()
        is_explicit = net_u in explicit_req_u
        if not is_explicit and (net_u in blocked_nets_u or (ops_by_net.get(net_u, set()) & _CONFLICT_RAIL_OPS)):
            continue
        missing = (
            (["防反接保护"] if not r["has_rev_prot"] else [])
            + (["电源指示LED"] if (r["polarity"] == "positive" and not r["has_led"] and not board_led_claimed) else [])
            + (["磁珠EMI滤波"] if not r["has_ferrite"] else [])
            + (["0Ω调试隔离"] if not r["has_0ohm"] else [])
        )
        if not is_explicit and r["has_rev_prot"] and len(missing) < 2:
            continue
        conns, v_nom = list(r["connector_designators"]), float(r["nominal_v"])

        if r["polarity"] == "positive":
            want_led = (not r["has_led"]) and (not board_led_claimed)
            board_led_claimed = board_led_claimed or want_led
            zener_note = "（>10V 自动配 BZT52C10 稳压管 + 100kΩ 栅极钳位）" if abs(v_nom) > 10.0 else ""
            items.append({
                "tier": "P1_RECOMMENDED", "domain": "power_upgrade",
                "title": f"为正电源入口 '{rail_net}' ({v_nom:+g}V) 增加防反接、滤波与调试隔离",
                "plain_summary": (
                    f"检测到外部正电源入口 '{rail_net}'（经 {', '.join(conns)} 接入，带载 {r['load_count']} 颗器件）"
                    f"缺少 {'/'.join(missing) or '电源入口防护'}；确认后将在 SCH+PCB 联动串入 PMOS 防反接{zener_note}、"
                    f"{'电源指示灯、' if want_led else ''}磁珠滤波与 0Ω 调试断开电阻。"
                ),
                "finding_codes": ["POWER_RAIL_PROTECTION_RECOMMENDED"], "designators": conns, "nets": [rail_net],
                "automatable": True, "selected_by_default": is_explicit, "execution_mode": "sch_primitive_patch",
                "params": {
                    "op": "power_rail_protection", "rail_net": rail_net, "vin_raw_net": rail_net, "polarity": "positive",
                    "rail_v_min": v_nom, "rail_v_max": v_nom, "include_led": want_led,
                    "include_ferrite_bead": not r["has_ferrite"], "include_debug_0r": not r["has_0ohm"],
                    "source_pins": r["source_pins"], "downstream_pins": r["downstream_pins"],
                },
                "adjustable_fields": ["include_led", "include_ferrite_bead", "include_debug_0r", "rail_v_min", "rail_v_max"],
                "risk_note": "主动工程加固提案（默认未勾选）；勾选后将拆分入口网络并在 SCH+PCB 联动布线，必要时自动外扩板框。",
            })
        else:
            items.append({
                "tier": "P1_RECOMMENDED", "domain": "power_upgrade",
                "title": f"为负电源入口 '{rail_net}' ({v_nom:+g}V) 增加负压防反接 (NMOS/肖特基) 与滤波隔离",
                "plain_summary": (
                    f"检测到外部负电源入口 '{rail_net}'（经 {', '.join(conns)} 接入，带载 {r['load_count']} 颗器件）"
                    f"缺少 {'/'.join(missing) or '负压入口防护'}；确认后将按 strategy='auto' 自动选型负压 NMOS 或肖特基二极管防反接、"
                    "磁珠滤波与 0Ω 调试断开电阻，并同步更新 SCH+PCB。"
                ),
                "finding_codes": ["NEG_POWER_RAIL_PROTECTION_RECOMMENDED"], "designators": conns, "nets": [rail_net],
                "automatable": True, "selected_by_default": is_explicit, "execution_mode": "sch_primitive_patch",
                "params": {
                    "op": "neg_power_rail_protection", "rail_net": rail_net, "vin_raw_net": rail_net, "polarity": "negative", "strategy": "auto",
                    "rail_v_min": v_nom, "rail_v_max": v_nom,
                    "include_ferrite_bead": not r["has_ferrite"], "include_debug_0r": not r["has_0ohm"],
                    "source_pins": r["source_pins"], "downstream_pins": r["downstream_pins"],
                },
                "adjustable_fields": ["strategy", "include_ferrite_bead", "include_debug_0r"],
                "risk_note": "主动工程加固提案（默认未勾选）；负压轨严禁误用正压 PMOS 拓扑，执行器自动选用负压 NMOS/肖特基方案。",
            })
    return items


def _build_authorized_pin_rewire_items(
    doc: PcbDocument, pin_rewire_ops: list[dict[str, Any]] | None, upgrade_requests: list[dict[str, Any]] | None,
) -> list[dict[str, Any]]:
    """Build explicit `mutation_guard`-authorized `rewire_component_pins` items."""
    raw_ops: list[dict[str, Any]] = [op for op in (pin_rewire_ops or ()) if isinstance(op, dict)]
    for req in upgrade_requests or ():
        if isinstance(req, dict) and str(req.get("type") or req.get("op") or "").strip().lower() == "rewire_component_pins":
            nested = req.get("rewires") or req.get("operations") or req.get("pin_rewire_ops")
            if isinstance(nested, list):
                raw_ops.extend(x for x in nested if isinstance(x, dict))
            elif req.get("designator") and req.get("pin") is not None:
                raw_ops.append(req)
    if not raw_ops:
        return []

    comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}
    existing_nets_by_u: dict[str, str] = {}
    for raw_n in (
        [p.net_name for p in doc.pads.values()]
        + [ln.net_name for ln in doc.lines.values()]
        + [ar.net_name for ar in doc.arcs.values()]
        + [v.net_name for v in doc.vias.values()]
        + [pr.net_name for pr in doc.pours.values()]
        + [fl.net_name for fl in doc.fills.values()]
        + [pn for pm in doc.component_pin_nets.values() for pn in pm.values()]
        + list(doc.net_types.keys())
    ):
        ns = str(raw_n or "").strip()
        if ns:
            existing_nets_by_u.setdefault(ns.upper(), ns)

    valid_ops: list[dict[str, str]] = []
    invalid_notes: list[str] = []
    for entry in raw_ops:
        des, pin = str(entry.get("designator") or "").strip(), str(entry.get("pin") or "").strip()
        to_net = str(entry.get("to_net") or entry.get("new_net") or "").strip()
        from_net = str(entry.get("from_net") or entry.get("old_net") or "").strip()
        allow_new_net = bool(entry.get("allow_new_net", False))
        if not des or not pin or not to_net:
            invalid_notes.append(f"缺少必填字段 designator/pin/to_net: {entry}")
            continue
        comp = comp_by_des.get(des.upper())
        if comp is None:
            invalid_notes.append(f"未在 PCB 中找到器件 {des}")
            continue
        if not allow_new_net and to_net.upper() not in existing_nets_by_u:
            invalid_notes.append(f"目标网络 '{to_net}' 在当前 PCB 中不存在（如确需新建网络请显式传 allow_new_net=True）")
            continue
        resolved_to_net = existing_nets_by_u.get(to_net.upper(), to_net)
        pad = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and str(p.num).strip() == pin), None)
        cur_net = (pad.net_name if pad is not None else doc.component_pin_nets.get(comp.id, {}).get(pin, "")) or ""
        op_rec: dict[str, str] = {"designator": comp.designator or des, "pin": pin, "from_net": from_net or cur_net.strip(), "to_net": resolved_to_net}
        for opt_k in ("new_value", "new_lcsc_id", "new_mpn"):
            if entry.get(opt_k) not in (None, ""):
                op_rec[opt_k] = str(entry[opt_k]).strip()
        valid_ops.append(op_rec)

    items: list[dict[str, Any]] = []
    if valid_ops:
        des_list = sorted({op["designator"] for op in valid_ops})
        nets_list = sorted({n for op in valid_ops for n in (op["from_net"], op["to_net"]) if n})
        pairs_txt = ", ".join(f"{op['designator']}.{op['pin']}: {op['from_net'] or 'NC'} -> {op['to_net']}" for op in valid_ops[:6])
        items.append({
            "tier": "P1_RECOMMENDED", "domain": "connectivity",
            "title": f"授权引脚定向改接 ({len(valid_ops)} 处: {', '.join(des_list[:4])})",
            "plain_summary": f"按工程师显式授权改接引脚网络：{pairs_txt}；将在 `mutation_guard` 引脚级白名单校验下联动更新 SCH+PCB 焊盘网络并重连。",
            "finding_codes": ["AUTHORIZED_PIN_REWIRE"], "designators": des_list, "nets": nets_list,
            "automatable": True, "selected_by_default": True, "execution_mode": "sch_primitive_patch",
            "params": {"op": "rewire_component_pins", "operations": valid_ops, "rewires": valid_ops, "authorized_pin_nets": [[op["designator"].upper(), op["pin"]] for op in valid_ops]},
            "adjustable_fields": [],
            "risk_note": "仅授权白名单内指定的 (designator, pin) 变更；任何越界焊盘漂移将触发 mutation_guard 自动回滚。",
        })
    if invalid_notes:
        items.append({
            "tier": "MANUAL_REVIEW", "domain": "connectivity",
            "title": f"引脚改接参数待核对 ({len(invalid_notes)} 条)",
            "plain_summary": "；".join(invalid_notes[:5]), "finding_codes": ["AUTHORIZED_PIN_REWIRE_INVALID"],
            "designators": [], "nets": [], "automatable": False, "selected_by_default": False,
            "execution_mode": "manual_only", "params": {"invalid_ops": invalid_notes}, "adjustable_fields": [],
            "risk_note": "请核对真实位号与引脚编号后重新提交 `pin_rewire_ops`。",
        })
    return items


def build_v45_auto_reshape_items(
    doc: PcbDocument,
    preflight_report: PreflightReport,
    sch_doc: SchematicDocument | None = None,
    existing_items: list[dict[str, Any]] | None = None,
    *,
    covered_keys: set[tuple[str, str, str]] | None = None,
    include_preflight: bool = True,
    include_proactive_power: bool = True,
    pin_rewire_ops: list[dict[str, Any]] | None = None,
    upgrade_requests: list[dict[str, Any]] | None = None,
) -> list[dict[str, Any]]:
    """Build v4.5 auto-surfaced reshape proposals and mark covered finding keys cleanly."""
    cov = covered_keys if covered_keys is not None else set()
    existing_ops, _ = _existing_ops_by_net(existing_items)
    items: list[dict[str, Any]] = []

    if include_preflight:
        for f in preflight_report.findings:
            fkey = _finding_key(f)
            if fkey in cov:
                continue
            if f.code == "PTH_PAD_ANNULAR_RING_VIOLATION":
                cov.add(fkey)
                if "fix_broken_mounting_holes" not in existing_ops:
                    existing_ops.add("fix_broken_mounting_holes")
                    items.append(_build_mounting_hole_item(f))
            elif f.code == "GND_PLANES_NO_STITCHING_VIAS":
                cov.add(fkey)
                if "gnd_stitching" not in existing_ops:
                    existing_ops.add("gnd_stitching")
                    items.append(_build_zero_via_gnd_stitching_item(f))
        items.extend(_build_opamp_r_iso_items(doc, preflight_report, sch_doc, cov, existing_items))

    if include_proactive_power:
        items.extend(_build_power_protection_items(doc, preflight_report, existing_items, upgrade_requests))
    items.extend(_build_authorized_pin_rewire_items(doc, pin_rewire_ops, upgrade_requests))
    return items


def build_proactive_audit_recommendations(
    doc: PcbDocument, pf_dict: dict[str, Any], eng_profile: dict[str, Any], review_packet: dict[str, Any] | None = None,
) -> list[dict[str, Any]]:
    """Fast (<5ms) tailored board-profile + v4.5 reshape recommendations for formal 3-column audit reports."""
    recs: list[dict[str, Any]] = []
    codes = {str(f.get("code") or "") for f in (pf_dict.get("findings") or [])}
    domains = list(eng_profile.get("detected_domains") or [])

    if "PTH_PAD_ANNULAR_RING_VIOLATION" in codes:
        recs.append({"priority": "P0", "category": "机械与制造修复", "title": "一键修复破损安装孔/通孔焊盘焊环",
                     "detail": "调用 `plan_board_reshape` -> `execute_board_reshape` 自动执行 `fix_broken_mounting_holes (mode='auto', enlarge_margin_mm=1.6)`。", "suggested_op": "fix_broken_mounting_holes"})
    if codes & {"GND_PLANES_NO_STITCHING_VIAS", "SPARSE_GND_STITCHING_VIAS"}:
        recs.append({"priority": "P1", "category": "地平面与 EMC", "title": "全板补打防撞 GND 缝合过孔网格",
                     "detail": "通过 `plan_board_reshape` 自动执行 `gnd_stitching (grid_pitch_mm=7.5, min_clearance_mil=7.5)`，降低多层地平面回流阻抗。", "suggested_op": "gnd_stitching"})
    if codes & {"OPAMP_CAPACITIVE_LOAD_STABILITY_RISK", "OPAMP_CLASSB_VIRTUAL_GND_DEADBAND"}:
        recs.append({"priority": "P1", "category": "模拟环路稳定性", "title": "运放输出插入环外隔离电阻 R_iso（+Class-A 偏置）",
                     "detail": "通过 `plan_board_reshape` 自动执行 `opamp_r_iso`，保持 OUT/-IN 闭环稳定并隔离下游容性负载。", "suggested_op": "opamp_r_iso"})

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    for r in _discover_external_power_rails(doc, comp_pins, net_to_comps, roles):
        if r["has_rev_prot"] and r["has_ferrite"] and r["has_0ohm"]:
            continue
        conns = ", ".join(r["connector_designators"])
        if r["polarity"] == "positive":
            recs.append({"priority": "P1", "category": "电源入口防呆与可测性", "title": f"正电源入口 '{r['rail_net']}' ({r['nominal_v']:+g}V) 增补防反接 + 滤波 + 0Ω 调试隔离",
                         "detail": f"经 {conns} 接入，可通过 `plan_board_reshape` 勾选 `power_rail_protection` 一键联动增补 PMOS 防反接、电源指示灯、磁珠与 0Ω 调试电阻。", "suggested_op": "power_rail_protection"})
        else:
            recs.append({"priority": "P1", "category": "负压电源防护", "title": f"负电源入口 '{r['rail_net']}' ({r['nominal_v']:+g}V) 增补负压 NMOS/肖特基防反接与滤波",
                         "detail": f"经 {conns} 接入，可通过 `plan_board_reshape` 勾选 `neg_power_rail_protection (strategy='auto')` 联动增补负压防反接、磁珠与 0Ω 调试电阻。", "suggested_op": "neg_power_rail_protection"})

    for chk in eng_profile.get("checklist") or []:
        if not isinstance(chk, dict):
            continue
        ik, st = str(chk.get("item") or ""), str(chk.get("status") or "")
        if ik == "test_points" and st == "missing":
            recs.append({"priority": "P2", "category": "可测性 (DFT)", "title": "关键电源轨与模拟/信号节点增补测试点与 GND 接地夹环",
                         "detail": f"当前板卡画像 ({', '.join(domains) or 'mixed'}) 未检测到专用测试点（{chk.get('detail', '')}），建议在关键输出与 GND 处增加示波器探针测试点。", "suggested_op": "plan_interface_expansion"})
        elif ik == "connector_silkscreen" and st == "missing_port_labels":
            recs.append({"priority": "P2", "category": "端口丝印防呆", "title": "补全板边连接器电源极性与功能丝印",
                         "detail": f"检测到 {chk.get('detail', '')}，可通过 `apply_dfm_and_thermal_fix(actions=['polarity_silkscreen'])` 自动补标。", "suggested_op": "polarity_silkscreen"})
        elif ik == "decoupling_proximity" and st == "far_decoupling":
            recs.append({"priority": "P2", "category": "退耦布局优化", "title": "缩短退耦电容至芯片电源脚物理距离",
                         "detail": f"{chk.get('detail', '')}，建议在改版时将 100nF 退耦电容贴近 IC 电源脚 <= 5 mm 就近打孔入地。", "suggested_op": "plan_board_reshape"})

    if "rf" in domains:
        pkt_vitals = (review_packet or {}).get("board_physical_vitals") if isinstance(review_packet, dict) else {}
        if int((pkt_vitals or {}).get("copper_layer_count") or len(doc.copper_layer_ids() or [1, 2])) >= 4:
            recs.append({"priority": "P2", "category": "射频 50Ω 匹配", "title": "核查 SMA/射频焊盘参考层 Antipad 挖空与 50Ω 微带线宽",
                         "detail": "多层射频板建议按需运行 `apply_dfm_and_thermal_fix(actions=['antipad'])` 与 `diagnose_rf_pcb` 优化回波损耗。", "suggested_op": "antipad"})
    return recs
