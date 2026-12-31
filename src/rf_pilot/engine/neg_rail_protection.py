"""Universal Negative Power Rail Reverse-Polarity & Protection Topology Engine.

Synthesizes physics-verified protection circuits for negative supply rails
(`-12V`, `-5V`, `-15V`, `-3.3V`, `VEE`, `AVEE`, `VNEG`, `N12V`, etc.) compatible
with `net_split_surgery.py:split_net_insert` across SCH + PCB + BOM:

1. `is_negative_power_rail`: detects negative rails by net name or explicit voltage
   while strictly excluding 0V ground domains (`GND`, `AGND`, `DGND`, `PGND`, `VSS`).
2. `build_negative_power_protection_spec`:
   - `strategy="nmos"` (default for `|V_min| >= 4.5V`): verified LCSC Basic Part
     `AO3400A` (`C20917`, `SOT-23`, `V_DS=30V`, `V_GS_max=±12V`, `R_DS(on)=26.5mΩ`,
     pins `1=G, 2=S, 3=D`) wired with Drain(3)->`VIN_RAW`, Source(2)->`VIN_PROT`
     (body diode `S -> D` pulls Source negative on normal polarity so `V_GS > 0` turns
     NMOS fully ON; reversed positive input blocks!). When `|V_max| > 10V`, adds `100kΩ`
     (`C25803`) Gate->GND + `10V` Zener `BZT52C10` (`C213123`, `1=K -> Gate`, `2=A -> Source`).
   - `strategy="schottky"` (default for `|V_min| < 4.5V` or minimal part count):
     series `SS34` (`C8678`, `SMA`) or `SS14` (`C2480`, `SMA`) with Cathode(1)->`VIN_RAW`,
     Anode(2)->`VIN_PROT`.
   - Downstream ferrite bead (`600Ω@100MHz`, `0603`, `C1015`), optional `0Ω` debug resistor
     (`0603`, `C21189`), and voltage-derated (`>= 1.6x |V_max|`) MLCC decoupling.
3. `synthesize_neg_rail_sch_block`: authentic IEEE/IEC N-Channel MOSFET (`S -> D` body diode,
   inward arrow) + non-crossing Zener/resistor or Schottky schematic functional block.
"""

from __future__ import annotations

import re
from typing import Any, Callable, Literal

from ..eprj3.geometry import is_ground_net_name
from ..eprj3.sch_parser import SafeEschPatcher, SchComponent, SchSymbolPin
from .sch_functional_frames import (
    _deduplicate_frame_title,
    _draw_functional_frame,
    _pin_tip,
    _place_block_part,
    _snap5,
    pick_free_sch_frame_rect,
)
from .sch_symbol_art import assert_all_group_primitives_inside_frame

__all__ = [
    "is_negative_power_rail",
    "infer_negative_rail_voltage_bounds",
    "build_negative_power_protection_spec",
    "build_nmos_symbol_body_records",
    "synthesize_neg_rail_sch_block",
]

_PURE_GROUND_NAMES = frozenset({
    "GND", "AGND", "DGND", "PGND", "SGND", "EGND", "MGND",
    "RF_GND", "GND_RF", "CHASSIS_GND", "VSS", "AVSS", "DVSS", "PVSS",
})
_NEG_LEADING_VOLT_RE = re.compile(r"^(?:-|MINUS_?|NEG_?|VNEG_?|N)(\d+(?:\.\d+)?V|\d+V\d+)(?:[^0-9A-Z]|_|$)", re.IGNORECASE)
_NEG_EMBEDDED_VOLT_RE = re.compile(r"(?:^|_)(?:-|MINUS_?|NEG_?)(\d+(?:\.\d+)?V|\d+V\d+)(?:_|$)", re.IGNORECASE)
_NEG_RAIL_KEYWORD_RE = re.compile(
    r"(?:^|_)(?:VEE|AVEE|DVEE|PVEE|VNEG|V_NEG|VMINUS|V_MINUS|VSS_NEG|VCC_NEG|VDD_NEG|NEG_PWR|NEG_RAIL)(?:_|\d|$)",
    re.IGNORECASE,
)
_VOLT_TOKEN_RE = re.compile(r"(\d+(?:\.\d+)?)V(\d+)?", re.IGNORECASE)


def _parse_voltage_magnitude_from_name(net_name: str) -> float | None:
    s = (net_name or "").strip().upper()
    m = _NEG_LEADING_VOLT_RE.search(s) or _NEG_EMBEDDED_VOLT_RE.search(s)
    tok = m.group(1) if m else (m2.group(0) if (m2 := _VOLT_TOKEN_RE.search(s)) else "")
    mv = _VOLT_TOKEN_RE.fullmatch(tok) if tok else None
    if not mv:
        return None
    return float(mv.group(1)) + (float(f"0.{mv.group(2)}") if mv.group(2) else 0.0)


def is_negative_power_rail(
    net_name: str,
    rail_v_min: float | None = None,
    rail_v_max: float | None = None,
) -> bool:
    """Return True if `(net_name, rail_v_min, rail_v_max)` designates a negative supply rail (excluding 0V grounds)."""
    if (rail_v_min is not None and float(rail_v_min) < -0.05) or (rail_v_max is not None and float(rail_v_max) < -0.05):
        return True
    s = (net_name or "").strip().upper()
    if not s:
        return False
    if _NEG_RAIL_KEYWORD_RE.search(s):
        return True
    if s in _PURE_GROUND_NAMES or is_ground_net_name(s):
        return False
    return bool(_NEG_LEADING_VOLT_RE.search(s) or _NEG_EMBEDDED_VOLT_RE.search(s))


def infer_negative_rail_voltage_bounds(
    net_name: str,
    rail_v_min: float | None = None,
    rail_v_max: float | None = None,
) -> tuple[float, float]:
    """Return positive magnitude bounds `(abs_v_min, abs_v_max)` for a negative supply rail."""
    vals = [abs(float(raw)) for raw in (rail_v_min, rail_v_max) if raw is not None and abs(float(raw)) > 1e-6]
    if not vals and (parsed := _parse_voltage_magnitude_from_name(net_name)) is not None and parsed > 0.0:
        vals.append(parsed)
    return (min(vals), max(vals)) if vals else (12.0, 12.0)


def _select_schottky_spec(part_choice: str) -> dict[str, Any]:
    tok = (part_choice or "SS34").strip().upper()
    if "SS14" in tok or tok == "C2480":
        return {
            "role": "schottky_neg", "prefix": "D", "value": "SS14 40V 1A", "package": "SMA", "lcsc_id": "C2480",
            "mpn": "SS14", "manufacturer": "MDD", "part_class": "Basic Part", "is_basic_part": True,
            "sch_group": "neg_reverse_polarity",
        }
    return {
        "role": "schottky_neg", "prefix": "D", "value": "SS34 40V 3A", "package": "SMA", "lcsc_id": "C8678",
        "mpn": "SS34", "manufacturer": "MDD", "part_class": "Basic Part", "is_basic_part": True,
        "sch_group": "neg_reverse_polarity",
    }


def _select_neg_decoupling_caps(abs_v_max: float, decoupling_values: tuple[str, ...], gnd_net: str) -> list[dict[str, Any]]:
    """Select verified MLCC decoupling capacitors meeting `rated_v >= 1.6 * |V_max|`."""
    need_50v = (1.6 * abs_v_max) > 25.0
    caps: list[dict[str, Any]] = []
    for dval in decoupling_values:
        if "10U" in str(dval or "").strip().upper():
            if need_50v:
                caps.append({
                    "role": "capacitor", "prefix": "C", "value": "10uF", "voltage_rating": "50V", "package": "0805",
                    "lcsc_id": "C440198", "mpn": "GRM21BR61H106KE43L", "manufacturer": "muRata",
                    "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net},
                })
            else:
                caps.append({
                    "role": "capacitor", "prefix": "C", "value": "10uF", "voltage_rating": "25V", "package": "0805",
                    "lcsc_id": "C15850", "mpn": "CL21A106KAYNNNE", "manufacturer": "Samsung",
                    "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net},
                })
        else:
            caps.append({
                "role": "capacitor", "prefix": "C", "value": "100nF", "voltage_rating": "50V", "package": "0603",
                "lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "manufacturer": "YAGEO",
                "part_class": "Basic Part", "is_basic_part": True, "pins": {"1": "{DOWNSTREAM}", "2": gnd_net},
            })
    return caps


def build_negative_power_protection_spec(
    vin_raw_net: str,
    rail_v_min: float | None,
    rail_v_max: float | None,
    downstream_pins: list[tuple[str, str]],
    *,
    prot_net: str = "",
    filt_net: str = "",
    gnd_net: str = "GND",
    strategy: Literal["auto", "nmos", "schottky"] = "auto",
    include_zener_clamp: bool | None = None,
    include_ferrite_bead: bool = True,
    ferrite_bead_part: dict[str, Any] | str | None = None,
    include_debug_0r: bool = True,
    decoupling_values: tuple[str, ...] = ("10uF", "100nF"),
    debug_branches: list[dict[str, Any]] | None = None,
    schottky_part: str = "SS34",
) -> dict[str, Any]:
    """Synthesize a `SeriesSplitSpec` for negative-rail reverse-polarity + EMI + decoupling protection."""
    from .net_split_surgery import SeriesBranchSpec, SeriesSplitSpec, _normalize_pin_list

    abs_min, abs_max = infer_negative_rail_voltage_bounds(vin_raw_net, rail_v_min, rail_v_max)
    raw_pfx = re.sub(r"[^A-Za-z0-9_+-]+", "_", (vin_raw_net or "VNEG").strip()).strip("_") or "VNEG"
    prot_n = prot_net.strip() or f"{raw_pfx}_PROT"
    filt_n = filt_net.strip() or f"{raw_pfx}_FILT"

    strat_in = str(strategy or "auto").strip().lower()
    if strat_in not in ("auto", "nmos", "schottky"):
        raise ValueError(f"Unsupported negative-rail protection strategy: {strategy!r} (expected auto|nmos|schottky)")
    chosen_strategy = ("nmos" if abs_min >= 4.5 else "schottky") if strat_in == "auto" else strat_in

    # AO3400A (C20917): V_DS_max=30V, V_GS_max=±12V, V_GS_th_max=1.45V, R_DS(on)=26.5mΩ @ 4.5V
    nmos_bounds_ok = (abs_min >= 2.2) and (abs_max <= 24.0)
    if chosen_strategy == "nmos" and not nmos_bounds_ok:
        if strat_in == "auto" and abs_max <= 32.0:
            chosen_strategy = "schottky"
        else:
            raise ValueError(f"Negative rail [-{abs_max:g}V, -{abs_min:g}V] violates AO3400A bounds (|V_min|>=2.2V, |V_max|<=24V)")

    vgs_margin_note = (
        f"AO3400A |V_GS|={abs_min:g}V (<4.5V full-enhancement tier): validated for low/medium current negative rails."
        if (chosen_strategy == "nmos" and abs_min < 4.5) else None
    )
    use_zener = ((abs_max > 10.0) if include_zener_clamp is None else bool(include_zener_clamp)) if chosen_strategy == "nmos" else False
    gate_net = f"{prot_n}_GATE" if (chosen_strategy == "nmos" and use_zener) else gnd_net

    series_chain: list[dict[str, Any]] = []
    shunts: list[dict[str, Any]] = []
    if chosen_strategy == "nmos":
        series_chain.append({
            "role": "nmos", "prefix": "Q", "value": "AO3400A", "package": "SOT-23", "lcsc_id": "C20917",
            "mpn": "AO3400A", "manufacturer": "Alpha & Omega", "part_class": "Basic Part", "is_basic_part": True,
            "sch_group": "neg_reverse_polarity", "out_net": prot_n,
            # Drain(3)=VIN_RAW (-12V), Source(2)=VIN_PROT (body diode S->D), Gate(1)=GND/clamped
            "pins": {"3": "{UPSTREAM}", "2": "{DOWNSTREAM}", "1": gate_net}, "pin_names": {"1": "G", "2": "S", "3": "D"},
        })
        if use_zener:
            shunts.extend([
                {
                    "role": "zener", "prefix": "D", "value": "BZT52C10", "package": "SOD-123", "lcsc_id": "C213123",
                    "mpn": "BZT52C10", "manufacturer": "FMS", "part_class": "Extended Part", "is_basic_part": False,
                    "sch_group": "neg_reverse_polarity",
                    # Gate (0V) > Source (-12V): Cathode(1)->Gate, Anode(2)->Source clamps V_GS to +10V
                    "pins": {"1": gate_net, "2": prot_n}, "pin_names": {"1": "K", "2": "A"},
                },
                {
                    "role": "resistor", "prefix": "R", "value": "100kΩ", "package": "0603", "lcsc_id": "C25803",
                    "mpn": "0603WAF1003T5E", "manufacturer": "UNI-ROYAL", "part_class": "Basic Part", "is_basic_part": True,
                    "sch_group": "neg_reverse_polarity", "pins": {"1": gate_net, "2": gnd_net},
                },
            ])
    else:
        series_chain.append({
            **_select_schottky_spec(schottky_part), "out_net": prot_n,
            # Cathode(1)->VIN_RAW (-12V input), Anode(2)->VIN_PROT (downstream load)
            "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}, "pin_names": {"1": "K", "2": "A"},
        })

    if include_ferrite_bead:
        if isinstance(ferrite_bead_part, dict):
            fb_spec = dict(ferrite_bead_part)
        else:
            fb_id = "C1002" if (isinstance(ferrite_bead_part, str) and ferrite_bead_part.strip().upper() == "C1002") else "C1015"
            fb_spec = {"value": "600Ω@100MHz", "package": "0603", "lcsc_id": fb_id, "mpn": "GZ1608D601TF", "manufacturer": "Sunlord", "part_class": "Basic Part", "is_basic_part": True}
        series_chain.append({"role": "ferrite_bead", "prefix": "FB", **fb_spec, "out_net": filt_n, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}})

    filtered_rail = filt_n if include_ferrite_bead else prot_n
    branch_shunts = _select_neg_decoupling_caps(abs_max, decoupling_values, gnd_net)
    zero_r = {"role": "resistor", "prefix": "R", "value": "0Ω", "package": "0603", "lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "part_class": "Basic Part", "is_basic_part": True}

    branches: list[SeriesBranchSpec] = []
    if debug_branches:
        rail_shunts = [{**sh, "pins": {"1": filtered_rail, "2": gnd_net}} for sh in branch_shunts]
        for idx_b, db in enumerate(debug_branches):
            b_net = str(db.get("net") or f"{filtered_rail}_B{idx_b + 1}")
            b_ser = [{**zero_r, "pins": {"1": filtered_rail if series_chain else "{UPSTREAM}", "2": "{DOWNSTREAM}"}}]
            b_loc = [{**sh, "pins": {"1": b_net, "2": gnd_net}} for sh in (db.get("shunt_components") or [])]
            branches.append(SeriesBranchSpec(
                new_downstream_net=b_net, downstream_pins=_normalize_pin_list(db.get("downstream_pins")),
                insert_components=(list(series_chain) + b_ser) if (idx_b == 0 and series_chain) else b_ser,
                shunt_components=(rail_shunts + b_loc) if (idx_b == 0 and series_chain) else b_loc,
            ))
        final_rail = filtered_rail
    elif include_debug_0r:
        load_net = f"{filtered_rail}_LOAD"
        series_chain.append({**zero_r, "out_net": load_net, "pins": {"1": "{UPSTREAM}", "2": "{DOWNSTREAM}"}})
        rail_shunts = [{**sh, "pins": {"1": filtered_rail, "2": gnd_net}} for sh in branch_shunts]
        branches.append(SeriesBranchSpec(new_downstream_net=load_net, downstream_pins=list(downstream_pins), insert_components=series_chain, shunt_components=rail_shunts))
        final_rail = load_net
    else:
        branches.append(SeriesBranchSpec(new_downstream_net=filtered_rail, downstream_pins=list(downstream_pins), insert_components=series_chain, shunt_components=branch_shunts))
        final_rail = filtered_rail

    split_spec = SeriesSplitSpec(source_net=vin_raw_net, new_upstream_net=vin_raw_net, branches=branches, shunt_components=shunts, allow_board_expand=True, include_led=False)
    return {
        "split_spec": split_spec, "is_negative_rail": True, "strategy": chosen_strategy,
        "rail_abs_v_min": round(abs_min, 3), "rail_abs_v_max": round(abs_max, 3),
        "nmos_bounds_ok": nmos_bounds_ok if chosen_strategy == "nmos" else None, "pmos_bounds_ok": False,
        "vgs_margin_note": vgs_margin_note, "zener_clamp_enabled": use_zener, "led_calculation": None,
        "protected_net": prot_n, "filtered_net": filtered_rail, "final_downstream_net": final_rail,
        "reverse_polarity_device": "AO3400A (C20917)" if chosen_strategy == "nmos" else f"{series_chain[0]['mpn']} ({series_chain[0]['lcsc_id']})",
    }


def build_nmos_symbol_body_records(
    part_id: str,
    fmt_rec: Callable[[str, str, int, dict[str, Any] | None], str],
    start_ticket: int = 3,
) -> tuple[list[str], tuple[float, float, float, float]]:
    """Build IEEE/IEC N-Channel MOSFET graphic primitives with `S -> D` body diode & inward arrow."""
    tk = start_ticket
    recs: list[str] = []

    def _poly(eid: str, pts: list[tuple[float, float]], *, closed: bool = False) -> None:
        nonlocal tk
        recs.append(fmt_rec("POLY", eid, tk, {
            "partId": part_id, "groupId": "", "locked": False, "zIndex": tk,
            "points": [{"x": round(px, 3), "y": round(py, 3)} for px, py in pts], "closed": closed,
            "strokeColor": None, "strokeStyle": "SOLID", "fillColor": None, "strokeWidth": 1,
            "fillStyle": "NONE", "startShape": None, "endShape": None,
        }))
        tk += 1

    for eid, pts, cls in (
        ("e_g_lead", [(-25.0, 10.0), (-15.0, 10.0)], False),
        ("e_g_plate", [(-15.0, -12.0), (-15.0, 12.0)], False),
        ("e_ch_d", [(-10.0, -14.0), (-10.0, -6.0)], False),
        ("e_ch_b", [(-10.0, -3.0), (-10.0, 3.0)], False),
        ("e_ch_s", [(-10.0, 6.0), (-10.0, 14.0)], False),
        ("e_d_lead", [(-25.0, -10.0), (-10.0, -10.0)], False),
        ("e_s_lead", [(-10.0, 10.0), (25.0, 10.0)], False),
        ("e_bulk", [(-10.0, 0.0), (3.0, 0.0), (3.0, 10.0)], False),
        ("e_narrow", [(-10.0, 0.0), (-4.0, -3.0), (-4.0, 3.0)], True),
        ("e_bd_top", [(-10.0, -10.0), (14.0, -10.0), (14.0, -4.0)], False),
        ("e_bd_bar", [(10.0, -4.0), (18.0, -4.0)], False),
        ("e_bd_tri", [(10.0, 4.0), (18.0, 4.0), (14.0, -4.0)], True),
        ("e_bd_bot", [(14.0, 4.0), (14.0, 10.0)], False),
    ):
        _poly(eid, pts, closed=cls)
    return recs, (-25.0, -16.0, 25.0, 16.0)


def _add_nmos_sch_component(
    sch_patcher: SafeEschPatcher, item: dict[str, Any], x: float, y: float, *, y_axis_up: bool = False
) -> dict[str, Any]:
    """Place an authentic N-Channel MOSFET (`AO3400A`) schematic component with `S -> D` body diode."""
    cspec, pin_nets = item["cspec"], item["pin_nets"]
    pid = sch_patcher._default_page_uuid
    uid_val = sch_patcher._alloc_unique_id(item.get("unique_id"))
    sym_uuid, part_id = sch_patcher._new_id(), "pid8a0e77bacb214e"
    title_str = str(cspec.get("mpn") or cspec.get("value") or item["designator"])
    pkg = str(cspec.get("package") or "SOT-23")

    body_recs, (bx0, by0, bx1, by1) = build_nmos_symbol_body_records(part_id, sch_patcher._format_record, start_ticket=3)
    half_w, half_h = max(abs(bx0), abs(bx1)), max(abs(by0), abs(by1))
    sym_lines = [
        sch_patcher._format_dochead("SYMBOL", sym_uuid, sch_patcher.doc.client or "rf_pilot"),
        sch_patcher._format_record("META", "META", 1, {"title": title_str, "description": f"{title_str} {pkg}", "tags": [pkg, "NMOS"], "docType": 2, "source": ""}),
        sch_patcher._format_record("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        sch_patcher._format_record("PART", part_id, 2, {"BBOX": [bx0, by0, bx1, by1], "title": ""}),
        *body_recs,
    ]
    tk = 3 + len(body_recs)

    def _s_attr(aid: str, tk_a: int, parent_pin: str, key: str, val: str, align: str, *, vis: bool = False) -> str:
        return sch_patcher._format_record("ATTR", aid, tk_a, {
            "partId": part_id, "groupId": "", "locked": False, "zIndex": tk_a, "parentId": parent_pin,
            "key": key, "value": val, "keyVisible": False, "valueVisible": vis, "x": None, "y": None,
            "rotation": 0, "color": None, "fillColor": None, "fontFamily": None, "fontSize": 9.72222,
            "strikeout": False, "underline": False, "italic": False, "fontWeight": False, "align": align,
        })

    pins_map: dict[str, SchSymbolPin] = {}
    for peid, pnum, pname, px_l, py_l, rot_l in (
        ("p1", "3", "D", -half_w - 15.0, -10.0, 0.0),
        ("p2", "1", "G", -half_w - 15.0, 10.0, 0.0),
        ("p3", "2", "S", half_w + 15.0, 10.0, 180.0),
    ):
        p_raw = {"partId": part_id, "groupId": "", "locked": False, "zIndex": tk, "display": True, "x": px_l, "y": py_l, "length": 15.0, "rotation": rot_l, "color": None, "pinShape": "NONE"}
        sym_lines.append(sch_patcher._format_record("PIN", peid, tk, p_raw))
        sym_lines.append(_s_attr(f"{peid}_name", tk + 1, peid, "Pin Name", pname, "LEFT_BOTTOM" if rot_l == 0.0 else "RIGHT_BOTTOM", vis=True))
        sym_lines.append(_s_attr(f"{peid}_num", tk + 2, peid, "Pin Number", pnum, "RIGHT_BOTTOM" if rot_l == 0.0 else "LEFT_BOTTOM", vis=True))
        sym_lines.append(_s_attr(f"{peid}_type", tk + 3, peid, "Pin Type", "Undefined", "LEFT_BOTTOM"))
        pins_map[peid] = SchSymbolPin(peid, px_l, py_l, 15.0, rot_l, pnum, pname, "Undefined", raw=p_raw, part_id=part_id)
        tk += 4

    sym_lines.extend([_s_attr("e_sym_name", tk, "", "Name", title_str, "LEFT_BOTTOM"), _s_attr("e_sym_des", tk + 1, "", "Designator", "Q?", "LEFT_BOTTOM")])
    sch_patcher._pending_lib_blocks.append(("SYMBOL", sym_uuid, sym_lines))
    sch_patcher._added_lib_uuids.add(("SYMBOL", sym_uuid))
    sch_patcher.doc.symbol_pins[sym_uuid] = pins_map
    sch_patcher.doc.symbol_meta[sym_uuid] = {"title": title_str, "docType": 2}
    sch_patcher.doc.symbol_body_bboxes[sym_uuid] = (-half_w - 15.0, -half_h, half_w + 15.0, half_h)

    embedded_fp = sch_patcher.ensure_embedded_footprint(item.get("footprint_uuid"), item.get("footprint_lines"), title=f"FP_{pkg}", package=pkg, pin_nums=["1", "2", "3"])
    dev_uuid = sch_patcher._ensure_device_block(
        device_uuid=item.get("device_uuid") or sch_patcher._new_id(), title=title_str, role="ic",
        value=str(cspec.get("value") or "AO3400A"), package=pkg, lcsc_id=str(cspec.get("lcsc_id") or "C20917"),
        mpn=title_str, voltage_rating="30V", symbol_uuid=sym_uuid, footprint_uuid=embedded_fp,
        manufacturer=str(cspec.get("manufacturer") or "Alpha & Omega"),
    )

    sx0, sy0 = _snap5(x), _snap5(y)
    comp_id, comp_tk = sch_patcher._new_id(), sch_patcher._alloc_ticket(pid)
    comp_inner = {
        "partId": part_id, "x": sx0, "y": sy0, "rotation": 0.0, "isMirror": False,
        "attrs": {"Footprints": "[]", "Devices": "[]", "DeviceName": f'{{"name":"{title_str}","uuid":"{dev_uuid}","source":""}}', "FootprintName": None, "pinClass": {}, "differentialPairClass": {}, "Symbols": "[]"},
        "zIndex": 10,
    }
    sch_patcher._queue_line(sch_patcher._format_record("COMPONENT", comp_id, comp_tk, comp_inner), pid)

    attr_pairs = [
        ("Symbol", sym_uuid, None, None, False), ("Device", dev_uuid, None, None, False), ("Unique ID", uid_val, None, None, False),
        ("Designator", item["designator"], round(sx0 - 15.0, 4), round(sy0 + half_h + 15.0, 4), True),
        ("Name", title_str, round(sx0 - 15.0, 4), round(sy0 - half_h - 15.0, 4), True),
        ("Value", str(cspec.get("value") or "AO3400A"), None, None, False), ("Footprint", embedded_fp, None, None, False),
        ("Supplier Part", str(cspec.get("lcsc_id") or "C20917"), None, None, False), ("Supplier", "LCSC", None, None, False),
        ("Manufacturer Part", title_str, None, None, False), ("Supplier Footprint", pkg, None, None, False),
    ]
    child_attrs: dict[str, tuple[str, Any, dict[str, Any]]] = {}
    merged_attrs: dict[str, Any] = dict(comp_inner["attrs"])
    for z_off, (akey, aval, ax, ay, vis) in enumerate(attr_pairs, start=10):
        aid = sch_patcher._new_id()
        ainner = sch_patcher._make_attr_dict(comp_id, akey, str(aval), z_index=z_off, x=ax, y=ay, value_visible=vis)
        sch_patcher._queue_line(sch_patcher._format_record("ATTR", aid, sch_patcher._alloc_ticket(pid), ainner), pid)
        child_attrs[akey], merged_attrs[akey] = (aid, str(aval), ainner), str(aval)

    sch_patcher._allocated_designators.add(item["designator"].strip().upper())
    sch_patcher.doc.components[comp_id] = SchComponent(
        id=comp_id, ticket=comp_tk, part_id=part_id, x=sx0, y=sy0, rotation=0.0, is_mirror=False,
        attrs=merged_attrs, child_attrs=child_attrs, designator=item["designator"], name=title_str,
        value=str(cspec.get("value") or "AO3400A"), unique_id=uid_val, symbol_uuid=sym_uuid,
        device_uuid=dev_uuid, page_uuid=pid, raw=comp_inner, y_axis_up=y_axis_up,
    )
    return {"component_id": comp_id, "designator": item["designator"], "pin_nets": dict(pin_nets)}


def synthesize_neg_rail_sch_block(
    sch_patcher: SafeEschPatcher,
    items: list[dict[str, Any]],
    *,
    rail_label: str = "",
    extra_frame_rects: list[tuple[float, float, float, float]] | None = None,
) -> dict[str, Any]:
    """Synthesize a crisp negative-rail reverse-polarity schematic block (NMOS+Zener+100k or Schottky)."""
    if not items:
        return {}
    pinfo_pg = sch_patcher.doc.pages.get(sch_patcher._default_page_uuid)
    c_rec = pinfo_pg.compacted_records.get(("CANVAS", "CANVAS")) if pinfo_pg else None
    page_y_up = bool(c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up")

    r_pfx = f"{rail_label.strip()} " if rail_label.strip() else ""
    nmos_it = next((it for it in items if str(it["cspec"].get("role") or "").lower() == "nmos"), None)
    shunts = [it for it in items if it is not nmos_it]
    fw, fh = (320.0, (275.0 if shunts else 215.0)) if nmos_it is not None else (300.0, 175.0)

    title = _deduplicate_frame_title(sch_patcher.doc, f"{r_pfx}负电源防反接保护电路", items, page_uuid=sch_patcher._default_page_uuid)
    fx, fy = pick_free_sch_frame_rect(sch_patcher.doc, fw, fh, extra_rects=extra_frame_rects, sch_patcher=sch_patcher)
    eff_y_down = (not page_y_up) and (fy <= 0.0)
    if extra_frame_rects is not None:
        extra_frame_rects.append((fx, fy, fx + fw, fy + fh))

    placed_comp_ids: list[str] = []
    if nmos_it is not None:
        qx, qy = _snap5(fx + 0.5 * fw), (round(fy + 70.0, 2) if eff_y_down else round(fy + fh - 75.0, 2))
        q_res = _add_nmos_sch_component(sch_patcher, nmos_it, qx, qy, y_axis_up=page_y_up)
        placed_comp_ids.append(q_res["component_id"])
        td = _pin_tip(sch_patcher, q_res["component_id"], "3", (qx - 40.0, qy - 10.0))
        ts = _pin_tip(sch_patcher, q_res["component_id"], "2", (qx + 40.0, qy + 10.0))
        tg = _pin_tip(sch_patcher, q_res["component_id"], "1", (qx - 40.0, qy + 10.0))
        n_in, n_out, n_gate = nmos_it["pin_nets"].get("3", "-12V"), nmos_it["pin_nets"].get("2", "-12V_PROT"), nmos_it["pin_nets"].get("1", "GND")
        in_x, out_x = round(fx + 45.0, 2), round(fx + fw - 45.0, 2)
        sch_patcher.add_wire([(in_x, td[1]), td], net_name=n_in)
        sch_patcher.add_power_rail_flag(in_x, td[1], n_in, is_gnd=False, y_down=eff_y_down)
        sch_patcher.add_wire([ts, (out_x, ts[1])], net_name=n_out)
        sch_patcher.add_power_rail_flag(out_x, ts[1], n_out, is_gnd=False, y_down=eff_y_down)

        if shunts:
            shunts.sort(key=lambda sh: (1 if any(is_ground_net_name(str(v)) for v in sh["pin_nets"].values()) else 0))
            gy_drop = round(fy + 155.0, 2) if eff_y_down else round(fy + fh - 155.0, 2)
            gnd_flag_y = round(fy + 185.0, 2) if eff_y_down else round(fy + fh - 185.0, 2)
            tap_x = _snap5(fx + 0.5 * fw)
            g_pts = (
                [tg, (tg[0], gy_drop - 25.0), (tap_x, gy_drop - 25.0), (tap_x, gy_drop)] if eff_y_down
                else [tg, (tg[0], round(qy + 25.0, 2)), (round(fx + 40.0, 2), round(qy + 25.0, 2)), (round(fx + 40.0, 2), round(gy_drop + 30.0, 2)), (tap_x, round(gy_drop + 30.0, 2)), (tap_x, gy_drop)]
            )
            sch_patcher.add_wire(g_pts, net_name=n_gate)
            for idx_s, sh in enumerate(shunts):
                sx = _snap5(fx + 0.5 * fw) if len(shunts) == 1 else round(fx + 100.0 + idx_s * 120.0, 2)
                sh_rot = 180.0 if (str(sh["cspec"].get("role") or "").lower() == "zener" and sh["pin_nets"].get("1") == n_gate and idx_s == 0) else 0.0
                s_res = _place_block_part(sch_patcher, sh, sx, gy_drop, rotation=sh_rot, y_axis_up=page_y_up)
                placed_comp_ids.append(s_res["component_id"])
                for pnum in sorted(sh["pin_nets"].keys()):
                    pn = sh["pin_nets"][pnum]
                    tip_p = _pin_tip(sch_patcher, s_res["component_id"], pnum, (sx, gy_drop))
                    if is_ground_net_name(pn):
                        sch_patcher.add_wire([tip_p, (tip_p[0], gnd_flag_y)], net_name=pn)
                        sch_patcher.add_power_rail_flag(tip_p[0], gnd_flag_y, pn, is_gnd=True, y_down=eff_y_down)
                    elif pn == n_gate:
                        if abs(tip_p[0] - tap_x) > 1.0:
                            sch_patcher.add_wire([tip_p, (tap_x, gy_drop)], net_name=pn)
                    else:
                        flag_x = round(fx + fw - 45.0, 2) if tip_p[0] > sx else round(fx + 45.0, 2)
                        sch_patcher.add_wire([(flag_x, tip_p[1]), tip_p], net_name=pn)
                        sch_patcher.add_power_rail_flag(flag_x, tip_p[1], pn, is_gnd=False, y_down=eff_y_down)
        else:
            gnd_y = round(fy + 125.0, 2) if eff_y_down else round(fy + fh - 125.0, 2)
            sch_patcher.add_wire([tg, (tg[0], gnd_y)], net_name=n_gate)
            sch_patcher.add_power_rail_flag(tg[0], gnd_y, n_gate, is_gnd=True, y_down=eff_y_down)
    else:
        d_it = items[0]
        dx, dy = _snap5(fx + 0.5 * fw), (round(fy + 75.0, 2) if eff_y_down else round(fy + fh - 75.0, 2))
        d_res = _place_block_part(sch_patcher, d_it, dx, dy, rotation=0.0, y_axis_up=page_y_up)
        placed_comp_ids.append(d_res["component_id"])
        t1, t2 = _pin_tip(sch_patcher, d_res["component_id"], "1", (dx - 20.0, dy)), _pin_tip(sch_patcher, d_res["component_id"], "2", (dx + 20.0, dy))
        n1, n2 = d_it["pin_nets"].get("1", "-12V"), d_it["pin_nets"].get("2", "-12V_PROT")
        in_x, out_x = round(fx + 45.0, 2), round(fx + fw - 45.0, 2)
        sch_patcher.add_wire([(in_x, t1[1]), t1], net_name=n1)
        sch_patcher.add_power_rail_flag(in_x, t1[1], n1, is_gnd=False, y_down=eff_y_down)
        sch_patcher.add_wire([t2, (out_x, t2[1])], net_name=n2)
        sch_patcher.add_power_rail_flag(out_x, t2[1], n2, is_gnd=False, y_down=eff_y_down)

    assert_all_group_primitives_inside_frame(sch_patcher.doc, (fx, fy, fx + fw, fy + fh), placed_comp_ids, tol_mil=2.0)
    frame_res = _draw_functional_frame(sch_patcher, fx, fy, fw, fh, title)
    return {"frame": frame_res, "group_kind": "neg_reverse_polarity", "title": title, "component_ids": placed_comp_ids}
