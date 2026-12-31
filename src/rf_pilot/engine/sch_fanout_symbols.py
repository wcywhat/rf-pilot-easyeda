"""v4.5 modular schematic fanout: component spec normalization, pin-side inference, IEEE symbol synthesis and pin-stub fanout."""

from __future__ import annotations

import json
import math
import re
from typing import Any
from ..eprj3.geometry import is_ground_net_name
from ..eprj3.sch_parser import (
    SafeEschPatcher,
    SchComponent,
    SchematicDocument,
    SchSymbolPin,
    SchWireGroup,
    SchWireSegment,
)
from .ir_drop import is_positive_power_rail
from .sch_label_layout import _text_width_est


_PASSIVE_2P_ROLES = frozenset(
    {"resistor", "capacitor", "inductor", "ferrite_bead", "fb", "bead", "led", "diode", "schottky", "zener", "tvs"}
)


_ROLE_DEFAULT_PREFIX: dict[str, str] = {
    "resistor": "R",
    "capacitor": "C",
    "inductor": "L",
    "ferrite_bead": "FB",
    "fb": "FB",
    "bead": "FB",
    "led": "D",
    "diode": "D",
    "schottky": "D",
    "zener": "D",
    "tvs": "D",
    "pmos": "Q",
    "nmos": "Q",
    "transistor": "Q",
    "ic": "U",
    "ldo": "U",
    "dcdc": "U",
    "mcu": "U",
    "sensor": "U",
    "opamp": "U",
    "connector": "J",
    "switch": "SW",
    "crystal": "Y",
}


_NC_TOKENS = frozenset({"", "NC", "N/C", "NO_CONNECT", "NOCONNECT", "DNC", "UNCONNECTED"})


_NEG_RAIL_RE = re.compile(
    r"^(?:-\d+(?:\.\d+)?V(?:$|[_A-Z0-9])|VEE(?:$|_)|VNEG(?:$|_)|VSS_NEG|NEG_\d|-V[CD]{2})|(?:^|_)-\d+(?:\.\d+)?V",
    re.IGNORECASE,
)


_STD_SHEET_SIZES: tuple[tuple[str, float, float], ...] = (
    ("A4", 1170.0, 825.0),
    ("A3", 1654.0, 1169.0),
    ("A2", 2339.0, 1654.0),
    ("A1", 3311.0, 2339.0),
)


_FRAME_GAP = 20.0


_CELL_GAP = 20.0


_TITLE_BAND_H = 42.0


_FRAME_PAD_X = 20.0


_FRAME_PAD_TOP = 20.0


def _snap10(v: float) -> float:
    return round(round(float(v) / 10.0) * 10.0, 2)


def _snap_up10(v: float) -> float:
    return round(math.ceil((float(v) - 1e-6) / 10.0) * 10.0, 2)


def _is_nc_net(net: str) -> bool:
    return str(net or "").strip().upper() in _NC_TOKENS


def _is_negative_power_rail(net: str) -> bool:
    u = str(net or "").strip().upper()
    if not u or is_ground_net_name(u):
        return False
    return bool(_NEG_RAIL_RE.search(u))


def _is_power_rail_net(net: str) -> bool:
    u = str(net or "").strip().upper()
    if not u or is_ground_net_name(u):
        return False
    return is_positive_power_rail(u) or _is_negative_power_rail(u)


def _pin_sort_key(pnum: str) -> tuple[int, int, str]:
    s = str(pnum).strip()
    if s.isdigit():
        return (0, int(s), s)
    m = re.match(r"^([A-Za-z]+)(\d+)$", s)
    if m:
        return (1, int(m.group(2)), m.group(1).upper())
    return (2, 0, s.upper())


def _is_page_y_up(sch_doc: SchematicDocument, page_uuid: str | None = None) -> bool:
    if page_uuid and page_uuid in sch_doc.pages:
        c_rec = sch_doc.pages[page_uuid].compacted_records.get(("CANVAS", "CANVAS"))
        if c_rec and isinstance(c_rec.data, dict):
            return str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up"
    for pinfo in sch_doc.pages.values():
        c_rec = pinfo.compacted_records.get(("CANVAS", "CANVAS"))
        if c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up":
            return True
    return False


def _infer_pin_side(pnum: str, pname: str, net: str, role: str, fallback_idx: int) -> str:
    """Infer IEEE schematic side (`left`/`right`/`top`/`bottom`) from electrical pin role."""
    r = role.strip().lower()
    up_name = str(pname or "").strip().upper()
    up_net = str(net or "").strip().upper()
    tok = up_name if (up_name and up_name != str(pnum).strip().upper()) else (up_net or up_name)

    if r in ("pmos", "nmos"):
        if up_name in ("G", "GATE"):
            return "left"
        if up_name in ("D", "DRAIN"):
            return "left"
        if up_name in ("S", "SOURCE"):
            return "right"
        if pnum in ("1", "3"):
            return "left"
        return "right"

    # Ground / exposed thermal pad / negative power rail (VCC-/VEE/-12V) -> bottom
    if (
        tok in ("GND", "AGND", "DGND", "PGND", "VSS", "AVSS", "DVSS", "EP", "EPAD", "PAD", "THERMAL", "VEE", "VCC-", "VDD-", "V-")
        or is_ground_net_name(tok)
        or _is_negative_power_rail(tok)
        or (up_net and is_ground_net_name(up_net) and not tok)
        or (up_name == str(pnum).strip().upper() and _is_negative_power_rail(up_net))
    ):
        return "bottom"

    # Regulator VIN -> left, VOUT/SW -> right
    if r in ("ldo", "dcdc"):
        if any(tok == k or tok.startswith(k) for k in ("VIN", "IN", "PVIN", "AVIN", "SUP")):
            return "left"
        if any(tok == k or tok.startswith(k) for k in ("VOUT", "OUT", "SW", "LX", "PH", "VO")):
            return "right"

    # Power inputs -> top (or left for VIN)
    if (
        any(tok == k or tok.startswith(k) for k in ("VCC", "VDD", "AVDD", "DVDD", "VDDIO", "VIO", "VBAT", "VBUS", "VSYS", "PWR"))
        or re.fullmatch(r"\+?\d+(?:\.\d+)?V(?:[_A-Z0-9]*)", tok)
        or _is_power_rail_net(tok)
        or (up_name == str(pnum).strip().upper() and _is_power_rail_net(up_net))
    ):
        return "left" if (r in ("ldo", "dcdc") and "OUT" not in tok) else "top"

    # Explicit outputs & bidirectional bus pins -> right
    if any(
        tok == k or tok.startswith(k) or tok.endswith(f"_{k}")
        for k in ("VOUT", "OUT", "SW", "LX", "TX", "TXD", "SDA", "SCL", "SDO", "MISO", "MOSI", "SWDIO", "SWO", "DOUT", "DAC", "PWM", "PG", "PGOOD", "INT", "IRQ", "FAULT", "FB", "VFB", "LED", "GPIO")
    ):
        return "right"

    # Inputs & control pins -> left
    if any(
        tok == k or tok.startswith(k) or tok.endswith(f"_{k}")
        for k in ("IN", "EN", "CE", "SHDN", "RST", "NRST", "RESET", "RX", "RXD", "CS", "CSN", "NSS", "CLK", "SCK", "SCLK", "SWCLK", "BOOT", "ADDR", "AD0", "SA0", "SDI", "DIN", "CTRL", "ADC", "AIN")
    ):
        return "left"

    return "left" if (fallback_idx % 2 == 0) else "right"


def _infer_pin_type(pname: str, net: str) -> str:
    tok = str(pname or "").strip().upper()
    if is_ground_net_name(tok) or _is_power_rail_net(tok) or is_ground_net_name(net) or _is_power_rail_net(net):
        return "Power"
    return "Undefined"


def _normalize_component_spec(raw: dict[str, Any], sch_patcher: SafeEschPatcher) -> dict[str, Any]:
    role = str(raw.get("role") or "").strip().lower()
    pins_raw = raw.get("pins") or {}
    pins = {str(k).strip(): str(v or "").strip() for k, v in pins_raw.items() if str(k).strip()}
    if not role:
        des_hint = str(raw.get("designator") or raw.get("prefix") or "").strip().upper()
        if des_hint.startswith("C"):
            role = "capacitor"
        elif des_hint.startswith("R"):
            role = "resistor"
        elif des_hint.startswith("FB"):
            role = "ferrite_bead"
        elif des_hint.startswith("L"):
            role = "inductor"
        elif des_hint.startswith("LED"):
            role = "led"
        elif des_hint.startswith("D"):
            role = "diode"
        elif des_hint.startswith("J") or des_hint.startswith("H"):
            role = "connector"
        elif des_hint.startswith("Q"):
            role = "nmos"
        elif len(pins) >= 3 or des_hint.startswith("U"):
            role = "ic"
        else:
            role = "resistor"

    prefix = str(raw.get("prefix") or raw.get("ref_prefix") or _ROLE_DEFAULT_PREFIX.get(role, "U")).strip().upper()
    des = str(raw.get("designator") or "").strip()
    if not des:
        des = sch_patcher.next_designator(prefix)
    else:
        sch_patcher._allocated_designators.add(des.upper())

    pin_names = {str(k).strip(): str(v).strip() for k, v in (raw.get("pin_names") or {}).items() if str(k).strip()}
    pin_sides = {
        str(k).strip(): str(v).strip().lower()
        for k, v in (raw.get("pin_sides") or {}).items()
        if str(k).strip() and str(v).strip().lower() in ("left", "right", "top", "bottom")
    }
    pin_types = {str(k).strip(): str(v).strip() for k, v in (raw.get("pin_types") or {}).items() if str(k).strip()}
    value = str(raw.get("value") or "").strip()
    package = str(raw.get("package") or raw.get("footprint") or ("0603" if role in _PASSIVE_2P_ROLES else "SOIC-8")).strip()
    lcsc_id = str(raw.get("lcsc_id") or raw.get("lcsc_part") or "").strip().upper()
    mpn = str(raw.get("mpn") or value or des).strip()
    return {
        "designator": des,
        "prefix": prefix,
        "role": role,
        "value": value,
        "package": package,
        "lcsc_id": lcsc_id,
        "mpn": mpn,
        "manufacturer": str(raw.get("manufacturer") or "").strip(),
        "voltage_rating": str(raw.get("voltage_rating") or "").strip(),
        "rotation": raw.get("rotation"),
        "pins": pins,
        "pin_names": pin_names,
        "pin_sides": pin_sides,
        "pin_types": pin_types,
        "unique_id": raw.get("unique_id"),
        "footprint_uuid": raw.get("footprint_uuid"),
        "footprint_lines": raw.get("footprint_lines"),
        "device_uuid": raw.get("device_uuid"),
    }


def _use_2pin_passive_symbol(cspec: dict[str, Any]) -> bool:
    return (
        cspec["role"] in _PASSIVE_2P_ROLES
        and len(cspec["pins"]) <= 2
        and set(cspec["pins"].keys()) <= {"1", "2"}
    )


def _choose_passive_rotation(cspec: dict[str, Any]) -> float:
    if cspec.get("rotation") is not None:
        return float(cspec["rotation"])
    n1 = cspec["pins"].get("1", "")
    n2 = cspec["pins"].get("2", "")
    g1, g2 = is_ground_net_name(n1), is_ground_net_name(n2)
    # Orient shunt-to-GND components vertically with non-GND pin UP and GND pin DOWN
    if g2 and not g1:
        return 270.0
    if g1 and not g2:
        return 90.0
    return 0.0


def _build_nmos_symbol_body_records(
    part_id: str,
    fmt_rec: Any,
    start_ticket: int = 3,
) -> tuple[list[str], tuple[float, float, float, float]]:
    """Build IEEE N-Channel MOSFET graphic primitives with inward N-channel arrow & S->D body diode."""
    tk = start_ticket
    recs: list[str] = []

    def _poly(eid: str, pts: list[tuple[float, float]], *, closed: bool = False) -> None:
        nonlocal tk
        recs.append(
            fmt_rec(
                "POLY",
                eid,
                tk,
                {
                    "partId": part_id,
                    "groupId": "",
                    "locked": False,
                    "zIndex": tk,
                    "points": [{"x": round(px, 3), "y": round(py, 3)} for px, py in pts],
                    "closed": closed,
                    "strokeColor": None,
                    "strokeStyle": "SOLID",
                    "fillColor": None,
                    "strokeWidth": 1,
                    "fillStyle": "NONE",
                    "startShape": None,
                    "endShape": None,
                },
            )
        )
        tk += 1

    _poly("e_ng_lead", [(-25.0, 10.0), (-15.0, 10.0)])
    _poly("e_ng_plate", [(-15.0, -12.0), (-15.0, 12.0)])
    _poly("e_nch_d", [(-10.0, -14.0), (-10.0, -6.0)])
    _poly("e_nch_b", [(-10.0, -3.0), (-10.0, 3.0)])
    _poly("e_nch_s", [(-10.0, 6.0), (-10.0, 14.0)])
    _poly("e_nd_lead", [(-25.0, -10.0), (-10.0, -10.0)])
    _poly("e_ns_lead", [(-10.0, 10.0), (25.0, 10.0)])
    _poly("e_nbulk", [(-10.0, 0.0), (3.0, 0.0), (3.0, 10.0)])
    # Inward N-channel arrow pointing toward gate channel
    _poly("e_narrow", [(-10.0, 0.0), (-4.0, -3.0), (-4.0, 3.0)], closed=True)
    # Body diode pointing S (+14, +10) -> D (-10, -10)
    _poly("e_nbd_bot", [(14.0, 10.0), (14.0, 4.0)])
    _poly("e_nbd_tri", [(10.0, 4.0), (18.0, 4.0), (14.0, -4.0)], closed=True)
    _poly("e_nbd_bar", [(10.0, -4.0), (18.0, -4.0)])
    _poly("e_nbd_top", [(14.0, -4.0), (14.0, -10.0), (-10.0, -10.0)])
    return recs, (-25.0, -16.0, 25.0, 16.0)


def _compute_4side_symbol_plan(cspec: dict[str, Any], *, y_up: bool) -> dict[str, Any]:
    """Compute proportionally sized 4-side IEEE symbol body & exact 10-unit-grid pin coordinates."""
    ordered = sorted(cspec["pins"].keys(), key=_pin_sort_key)
    by_side: dict[str, list[dict[str, Any]]] = {"left": [], "right": [], "top": [], "bottom": []}
    for idx, pnum in enumerate(ordered):
        net = cspec["pins"][pnum]
        pname = cspec["pin_names"].get(pnum) or pnum
        side = cspec["pin_sides"].get(pnum) or _infer_pin_side(pnum, pname, net, cspec["role"], idx)
        ptype = cspec["pin_types"].get(pnum) or _infer_pin_type(pname, net)
        by_side[side].append({"num": pnum, "name": pname, "net": net, "side": side, "type": ptype})

    pin_len = 10.0
    v_pitch = 20.0
    h_pitch = 40.0
    is_nmos = cspec["role"] == "nmos" and not by_side["top"] and not by_side["bottom"]

    if is_nmos:
        half_w, half_h = 25.0, 16.0
        pin_len = 15.0
    else:
        max_l_txt = max((_text_width_est(p["name"], 9.0) for p in by_side["left"]), default=0.0)
        max_r_txt = max((_text_width_est(p["name"], 9.0) for p in by_side["right"]), default=0.0)
        min_w_lr = max_l_txt + max_r_txt + 26.0
        min_w_tb = max(len(by_side["top"]), len(by_side["bottom"]), 1) * h_pitch + 20.0
        half_w = _snap_up10(max(30.0, 0.5 * max(min_w_lr, min_w_tb)))

        max_lr = max(len(by_side["left"]), len(by_side["right"]), 1)
        min_h_lr = max_lr * v_pitch + 20.0
        tb_extra = (16.0 if by_side["top"] else 0.0) + (16.0 if by_side["bottom"] else 0.0)
        half_h = _snap_up10(max(20.0, 0.5 * (min_h_lr + tb_extra)))

    placed_pins: list[dict[str, Any]] = []
    # Top-to-bottom visual ordering on left/right sides
    y_step_sign = -1.0 if y_up else 1.0
    for side_key, px_loc, rot in (("left", -half_w - pin_len, 0.0), ("right", half_w + pin_len, 180.0)):
        plist = by_side[side_key]
        n = len(plist)
        for i, p in enumerate(plist):
            if is_nmos:
                nm_u = p["name"].upper()
                if nm_u in ("D", "DRAIN"):
                    py_loc = -10.0
                elif nm_u in ("G", "GATE", "S", "SOURCE"):
                    py_loc = 10.0
                else:
                    py_loc = -10.0 if p["num"] == "3" else 10.0
            else:
                py_loc = round((i - 0.5 * (n - 1)) * v_pitch * y_step_sign, 2)
            placed_pins.append({**p, "x": round(px_loc, 2), "y": py_loc, "length": pin_len, "rotation": rot})

    top_y = round(half_h + pin_len, 2) if y_up else round(-half_h - pin_len, 2)
    bot_y = round(-half_h - pin_len, 2) if y_up else round(half_h + pin_len, 2)
    for side_key, py_loc, rot in (("top", top_y, 270.0), ("bottom", bot_y, 90.0)):
        plist = by_side[side_key]
        n = len(plist)
        for i, p in enumerate(plist):
            px_loc = round((i - 0.5 * (n - 1)) * h_pitch, 2)
            placed_pins.append({**p, "x": px_loc, "y": py_loc, "length": pin_len, "rotation": rot})

    return {
        "half_w": half_w,
        "half_h": half_h,
        "pin_len": pin_len,
        "is_nmos": is_nmos,
        "by_side": by_side,
        "pins": placed_pins,
    }


def _emit_4side_ic_component(
    sch_patcher: SafeEschPatcher,
    cspec: dict[str, Any],
    cx: float,
    cy: float,
    *,
    y_up: bool,
    page_uuid: str,
) -> dict[str, Any]:
    """Emit a V3 4-side IEEE SYMBOL (`RECT` or NMOS) + FOOTPRINT + DEVICE + COMPONENT + child ATTRs."""
    plan = _compute_4side_symbol_plan(cspec, y_up=y_up)
    half_w, half_h, is_nmos = plan["half_w"], plan["half_h"], plan["is_nmos"]
    sym_uuid = sch_patcher._new_id()
    uid_val = sch_patcher._alloc_unique_id(cspec.get("unique_id"))
    part_id = "pid8a0e77bacb214e"
    des = cspec["designator"]
    title_str = cspec["mpn"] or cspec["value"] or des
    pkg = cspec["package"]
    tags = [pkg, "NMOS"] if is_nmos else ([pkg, "连接器"] if cspec["role"] == "connector" else [pkg, "芯片"])
    des_tmpl = f"{cspec['prefix']}?"

    def _sym_attr(
        aid: str,
        tk_a: int,
        parent_pin: str,
        key: str,
        val: str,
        align: str,
        *,
        visible: bool = False,
        rot: float = 0.0,
        ax: float | None = None,
        ay: float | None = None,
    ) -> str:
        return sch_patcher._format_record(
            "ATTR",
            aid,
            tk_a,
            {
                "partId": part_id,
                "groupId": "",
                "locked": False,
                "zIndex": tk_a,
                "parentId": parent_pin,
                "key": key,
                "value": val,
                "keyVisible": False,
                "valueVisible": visible,
                "x": ax,
                "y": ay,
                "rotation": rot,
                "color": None,
                "fillColor": None,
                "fontFamily": None,
                "fontSize": 8.0,
                "strikeout": False,
                "underline": False,
                "italic": False,
                "fontWeight": False,
                "align": align,
            },
        )

    if is_nmos:
        body_recs, bb = _build_nmos_symbol_body_records(part_id, sch_patcher._format_record, start_ticket=3)
        tk = 3 + len(body_recs)
    else:
        bb = (-half_w, -half_h, half_w, half_h)
        body_recs = [
            sch_patcher._format_record(
                "RECT",
                "e_body",
                3,
                {
                    "partId": part_id,
                    "groupId": "",
                    "locked": False,
                    "zIndex": 3,
                    "dotX1": -half_w,
                    "dotY1": -half_h,
                    "dotX2": half_w,
                    "dotY2": half_h,
                    "radiusX": 0,
                    "radiusY": 0,
                    "rotation": 0,
                    "strokeColor": None,
                    "strokeStyle": "SOLID",
                    "fillColor": None,
                    "strokeWidth": 1,
                    "fillStyle": "NONE",
                },
            )
        ]
        tk = 4

    sym_lines = [
        sch_patcher._format_dochead("SYMBOL", sym_uuid, sch_patcher.doc.client or "rf_pilot"),
        sch_patcher._format_record("META", "META", 1, {"title": title_str, "description": f"{cspec['value']} {pkg}".strip(), "tags": tags, "docType": 2, "source": ""}),
        sch_patcher._format_record("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
        sch_patcher._format_record("PART", part_id, 2, {"BBOX": [bb[0], bb[1], bb[2], bb[3]], "title": ""}),
        *body_recs,
    ]

    pins_map: dict[str, SchSymbolPin] = {}
    for idx_p, pd in enumerate(plan["pins"], start=1):
        peid = f"p{idx_p}"
        p_raw = {
            "partId": part_id,
            "groupId": "",
            "locked": False,
            "zIndex": tk,
            "display": True,
            "x": pd["x"],
            "y": pd["y"],
            "length": pd["length"],
            "rotation": pd["rotation"],
            "color": None,
            "pinShape": "NONE",
        }
        sym_lines.append(sch_patcher._format_record("PIN", peid, tk, p_raw))
        tk += 1
        is_vert_pin = pd["side"] in ("top", "bottom")
        t_rot = 90.0 if is_vert_pin else 0.0
        px_p, py_p = float(pd["x"]), float(pd["y"])
        if pd["side"] == "left":
            nm_x, nm_y, align_name = round(-half_w + 3.0, 2), py_p, "LEFT_MIDDLE"
            no_x, no_y, align_num = round(-half_w - 2.5, 2), round(py_p + (2.0 if y_up else -2.0), 2), "RIGHT_BOTTOM"
        elif pd["side"] == "right":
            nm_x, nm_y, align_name = round(half_w - 3.0, 2), py_p, "RIGHT_MIDDLE"
            no_x, no_y, align_num = round(half_w + 2.5, 2), round(py_p + (2.0 if y_up else -2.0), 2), "LEFT_BOTTOM"
        elif pd["side"] == "top":
            nm_x = px_p
            nm_y = round(half_h - 3.0, 2) if y_up else round(-half_h + 3.0, 2)
            align_name = "RIGHT_MIDDLE"
            no_x, no_y, align_num = round(px_p - 2.0, 2), round(half_h + 2.5 if y_up else -half_h - 2.5, 2), "LEFT_BOTTOM"
        else:
            nm_x = px_p
            nm_y = round(-half_h + 3.0, 2) if y_up else round(half_h - 3.0, 2)
            align_name = "LEFT_MIDDLE"
            no_x, no_y, align_num = round(px_p - 2.0, 2), round(-half_h - 2.5 if y_up else half_h + 2.5, 2), "RIGHT_BOTTOM"
        sym_lines.append(_sym_attr(f"{peid}_name", tk, peid, "Pin Name", pd["name"], align_name, visible=True, rot=t_rot, ax=nm_x, ay=nm_y))
        tk += 1
        sym_lines.append(_sym_attr(f"{peid}_num", tk, peid, "Pin Number", pd["num"], align_num, visible=True, rot=t_rot, ax=no_x, ay=no_y))
        tk += 1
        sym_lines.append(_sym_attr(f"{peid}_type", tk, peid, "Pin Type", pd["type"], "LEFT_BOTTOM", visible=False, rot=t_rot))
        tk += 1
        pins_map[peid] = SchSymbolPin(
            pin_id=peid, x=pd["x"], y=pd["y"], length=pd["length"], rotation=pd["rotation"],
            pin_number=pd["num"], pin_name=pd["name"], pin_type=pd["type"], raw=p_raw, part_id=part_id,
        )

    sym_lines.append(_sym_attr("e_sym_name", tk, "", "Name", title_str, "LEFT_BOTTOM"))
    tk += 1
    sym_lines.append(_sym_attr("e_sym_des", tk, "", "Designator", des_tmpl, "LEFT_BOTTOM"))

    sch_patcher._pending_lib_blocks.append(("SYMBOL", sym_uuid, sym_lines))
    sch_patcher._added_lib_uuids.add(("SYMBOL", sym_uuid))
    sch_patcher.doc.symbol_pins[sym_uuid] = pins_map
    sch_patcher.doc.symbol_meta[sym_uuid] = {"title": title_str, "tags": tags, "docType": 2}
    pad_x = half_w + (plan["pin_len"] if (plan["by_side"]["left"] or plan["by_side"]["right"]) else 0.0)
    pad_y = half_h + (plan["pin_len"] if (plan["by_side"]["top"] or plan["by_side"]["bottom"]) else 0.0)
    sch_patcher.doc.symbol_body_bboxes[sym_uuid] = (-pad_x, -pad_y, pad_x, pad_y)

    embedded_fp = sch_patcher.ensure_embedded_footprint(
        cspec.get("footprint_uuid"),
        cspec.get("footprint_lines"),
        title=f"FP_{pkg}" if pkg else "",
        package=pkg,
        pin_nums=[pd["num"] for pd in plan["pins"]] or ["1", "2"],
    )
    dev_uuid = sch_patcher._ensure_device_block(
        device_uuid=cspec.get("device_uuid") or sch_patcher._new_id(),
        title=title_str,
        role="ic",
        value=cspec["value"],
        package=pkg,
        lcsc_id=cspec["lcsc_id"],
        mpn=cspec["mpn"],
        voltage_rating=cspec["voltage_rating"],
        symbol_uuid=sym_uuid,
        footprint_uuid=embedded_fp,
        manufacturer=cspec["manufacturer"],
    )

    sx0, sy0 = _snap10(cx), _snap10(cy)
    comp_id, comp_tk = sch_patcher._new_id(), sch_patcher._alloc_ticket(page_uuid)
    dev_name_json = json.dumps({"name": title_str, "uuid": dev_uuid, "source": ""}, separators=(",", ":"), ensure_ascii=False)
    comp_inner = {
        "partId": part_id,
        "x": sx0,
        "y": sy0,
        "rotation": 0.0,
        "isMirror": False,
        "attrs": {"Footprints": "[]", "Devices": "[]", "DeviceName": dev_name_json, "FootprintName": None, "pinClass": {}, "differentialPairClass": {}, "Symbols": "[]"},
        "zIndex": 10,
    }
    sch_patcher._queue_line(sch_patcher._format_record("COMPONENT", comp_id, comp_tk, comp_inner), page_uuid)

    # Place Designator & Name cleanly outside corners, avoiding top/bottom pin stubs
    has_top = bool(plan["by_side"]["top"])
    has_bot = bool(plan["by_side"]["bottom"])
    des_x = round(sx0 + half_w + 4.0, 2) if has_top else round(sx0 - half_w, 2)
    nam_x = round(sx0 + half_w + 4.0, 2) if has_bot else round(sx0 - half_w, 2)
    if y_up:
        des_y = round(sy0 + half_h + 6.0, 2)
        nam_y = round(sy0 - half_h - 16.0, 2)
    else:
        des_y = round(sy0 - half_h - 6.0, 2)
        nam_y = round(sy0 + half_h + 16.0, 2)

    attr_pairs: list[tuple[str, str, float | None, float | None, bool]] = [
        ("Symbol", sym_uuid, None, None, False),
        ("Device", dev_uuid, None, None, False),
        ("Unique ID", uid_val, None, None, False),
        ("Designator", des, des_x, des_y, True),
        ("Name", cspec["value"] or title_str, nam_x, nam_y, True),
        ("Value", cspec["value"] or title_str, None, None, False),
        ("Footprint", embedded_fp, None, None, False),
    ]
    if cspec["lcsc_id"]:
        attr_pairs.extend([("Supplier Part", cspec["lcsc_id"], None, None, False), ("Supplier", "LCSC", None, None, False)])
    if cspec["mpn"]:
        attr_pairs.append(("Manufacturer Part", cspec["mpn"], None, None, False))
    if cspec["manufacturer"]:
        attr_pairs.append(("Manufacturer", cspec["manufacturer"], None, None, False))
    if pkg:
        attr_pairs.append(("Supplier Footprint", pkg, None, None, False))

    child_attrs: dict[str, tuple[str, Any, dict[str, Any]]] = {}
    merged_attrs: dict[str, Any] = dict(comp_inner["attrs"])
    for z_off, (akey, aval, ax, ay, vis) in enumerate(attr_pairs, start=10):
        aid = sch_patcher._new_id()
        ainner = sch_patcher._make_attr_dict(comp_id, akey, str(aval), z_index=z_off, x=ax, y=ay, value_visible=vis)
        if ax is not None:
            ainner["align"] = "LEFT_BOTTOM"
        sch_patcher._queue_line(sch_patcher._format_record("ATTR", aid, sch_patcher._alloc_ticket(page_uuid), ainner), page_uuid)
        child_attrs[akey], merged_attrs[akey] = (aid, str(aval), ainner), str(aval)

    sch_patcher.doc.components[comp_id] = SchComponent(
        id=comp_id, ticket=comp_tk, part_id=part_id, x=sx0, y=sy0, rotation=0.0, is_mirror=False,
        attrs=merged_attrs, child_attrs=child_attrs, designator=des, name=cspec["value"] or title_str,
        value=cspec["value"] or title_str, unique_id=uid_val, symbol_uuid=sym_uuid, device_uuid=dev_uuid,
        page_uuid=page_uuid, raw=comp_inner, y_axis_up=y_up,
    )
    return {
        "component_id": comp_id,
        "designator": des,
        "unique_id": uid_val,
        "symbol_uuid": sym_uuid,
        "device_uuid": dev_uuid,
    }


def _place_fanout_component(
    sch_patcher: SafeEschPatcher,
    cspec: dict[str, Any],
    cx: float,
    cy: float,
    *,
    y_up: bool,
    page_uuid: str,
) -> dict[str, Any]:
    if _use_2pin_passive_symbol(cspec):
        rot = _choose_passive_rotation(cspec)
        pkg_p = cspec["package"] or "0603"
        emb_fp = sch_patcher.ensure_embedded_footprint(
            cspec.get("footprint_uuid"),
            cspec.get("footprint_lines"),
            title=f"FP_{pkg_p}",
            package=pkg_p,
            pin_nums=["1", "2"],
        )
        res = sch_patcher.add_passive_component(
            designator=cspec["designator"],
            value=cspec["value"],
            package=pkg_p,
            lcsc_id=cspec["lcsc_id"],
            mpn=cspec["mpn"],
            x=_snap10(cx),
            y=_snap10(cy),
            net_a="",
            net_b="",
            role=cspec["role"],
            voltage_rating=cspec["voltage_rating"],
            unique_id=cspec.get("unique_id"),
            footprint_uuid=emb_fp,
            device_uuid=cspec.get("device_uuid"),
            rotation=rot,
            manufacturer=cspec["manufacturer"],
            page_uuid=page_uuid,
            footprint_lines=cspec.get("footprint_lines"),
            add_stubs=False,
        )
        comp = sch_patcher.doc.components.get(res["component_id"])
        if comp is not None:
            comp.y_axis_up = y_up
        return res

    if cspec["role"] == "pmos" and len(cspec["pins"]) <= 3:
        ordered = sorted(cspec["pins"].keys(), key=_pin_sort_key)
        pkg_q = cspec["package"] or "SOT-23"
        emb_fp_q = sch_patcher.ensure_embedded_footprint(
            cspec.get("footprint_uuid"),
            cspec.get("footprint_lines"),
            title=f"FP_{pkg_q}",
            package=pkg_q,
            pin_nums=ordered or ["1", "2", "3"],
        )
        pin_defs = []
        for pn in ordered:
            pname = cspec["pin_names"].get(pn) or ("G" if pn == "1" else ("S" if pn == "2" else "D"))
            pu = pname.strip().upper()
            default_side = (
                "right" if pu in ("S", "SOURCE") else ("left" if pu in ("G", "GATE", "D", "DRAIN") else ("left" if pn in ("1", "3") else "right"))
            )
            pin_defs.append(
                {
                    "num": pn,
                    "name": pname,
                    "net": cspec["pins"][pn],
                    "side": cspec["pin_sides"].get(pn) or default_side,
                }
            )
        res = sch_patcher.add_ic_component(
            designator=cspec["designator"],
            value=cspec["value"],
            package=pkg_q,
            lcsc_id=cspec["lcsc_id"],
            mpn=cspec["mpn"],
            x=_snap10(cx),
            y=_snap10(cy),
            pin_defs=pin_defs,
            unique_id=cspec.get("unique_id"),
            footprint_uuid=emb_fp_q,
            device_uuid=cspec.get("device_uuid"),
            manufacturer=cspec["manufacturer"],
            page_uuid=page_uuid,
            footprint_lines=cspec.get("footprint_lines"),
            add_stubs=False,
            symbol_role="pmos",
        )
        comp = sch_patcher.doc.components.get(res["component_id"])
        if comp is not None:
            comp.y_axis_up = y_up
        return res

    return _emit_4side_ic_component(sch_patcher, cspec, cx, cy, y_up=y_up, page_uuid=page_uuid)


def _add_fanout_wire_stub(
    sch_patcher: SafeEschPatcher,
    pts: list[tuple[float, float]],
    *,
    net_label: str,
    resolved_net: str,
    label_xy: tuple[float, float] | None,
    page_uuid: str,
) -> str:
    """Emit exact-coordinate WIRE + LINE(s) + single clean ATTR(NET) (no grid-snap drift or duplicates)."""
    wire_id = sch_patcher._new_id()
    w_tk = sch_patcher._alloc_ticket(page_uuid)
    w_inner = {"zIndex": 15}
    sch_patcher._queue_line(sch_patcher._format_record("WIRE", wire_id, w_tk, w_inner), page_uuid)

    segs: list[SchWireSegment] = []
    for i in range(len(pts) - 1):
        x0, y0 = round(pts[i][0], 4), round(pts[i][1], 4)
        x1, y1 = round(pts[i + 1][0], 4), round(pts[i + 1][1], 4)
        if abs(x0 - x1) < 1e-6 and abs(y0 - y1) < 1e-6:
            continue
        lid, ltk = sch_patcher._new_id(), sch_patcher._alloc_ticket(page_uuid)
        linner = {
            "fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None,
            "startX": x0, "startY": y0, "endX": x1, "endY": y1, "lineGroup": wire_id,
        }
        sch_patcher._queue_line(sch_patcher._format_record("LINE", lid, ltk, linner), page_uuid)
        segs.append(SchWireSegment(lid, ltk, wire_id, x0, y0, x1, y1, page_uuid=page_uuid, raw=linner))

    vis = bool(net_label)
    lx, ly = label_xy if label_xy is not None else (round(pts[-1][0], 4), round(pts[-1][1], 4))
    net_aid = sch_patcher._new_id()
    net_inner = sch_patcher._make_attr_dict(wire_id, "NET", net_label, z_index=16, x=lx, y=ly, value_visible=vis)
    net_inner["align"] = "LEFT_BOTTOM"
    sch_patcher._queue_line(sch_patcher._format_record("ATTR", net_aid, sch_patcher._alloc_ticket(page_uuid), net_inner), page_uuid)

    sch_patcher.doc.wires[wire_id] = SchWireGroup(
        id=wire_id, ticket=w_tk, net_name=net_label, net_attr_id=net_aid, net_attr_raw=net_inner,
        segments=segs, resolved_net=resolved_net, page_uuid=page_uuid, raw=w_inner,
    )
    return wire_id
