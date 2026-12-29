"""Human-Grade Framed & Directly-Wired Hierarchical Schematic Synthesizer.

Replaces disconnected "floating net-label island" schematic generation with
cleanly framed functional blocks and directly-wired textbook sub-circuit motifs:
  - Parallel Vertical Shunt Capacitor Banks (shared top Power rail + bottom GND rail)
  - Direct LDO / Regulator Input & Output Rail Wiring (pwr_in -> VIN, VOUT -> pwr_out)
  - Crystal Pi-Load Topology (X1 flanked/supported by vertical C_L1 & C_L2 + GND tie)
  - RC Reset & Boot Button Circuits (vertical pull resistor -> junction node -> SW & C_rc)
  - Series LED + Limiting Resistor Direct Chains (Power -> LED -> direct wire -> R -> GND/GPIO)
  - Multi-Part MCU (.1/.2/.3) & Header Staggered Bus Fanout with Grouped Power/GND Trunks
  - Dashed Block Frames (`SCH_PrimitiveRectangle` with `SCH_PrimitivePolygon` fallback) + Bold Headers

Verified EasyEDA Pro V3 Schematic coordinate laws:
  - Units: 0.01 inch (10 mil) per unit; grid snap = 10 units.
  - +Y is UP on screen, -Y is DOWN on screen.
  - `createNetFlag('Power', rail, x, y, 0, false)` places pin at `(x, y)` drawing T-bar UPWARD (+Y).
  - `createNetFlag('Ground', gnd, x, y, 0, false)` places pin at `(x, y)` drawing GND bars DOWNWARD (-Y).
  - `SCH_PrimitiveRectangle.create(topLeftX, topLeftY, width, height, ...)` uses `topLeftX = minX`,
    `topLeftY = maxY` (+Y up), `width = maxX - minX`, `height = maxY - minY` (extending downward to `minY`).
  - Runtime pin polarity is ALWAYS verified via `getAllPinsByPrimitiveId(pid)` so rotated passives
    never swap nets regardless of symbol library origin/orientation.
"""

from __future__ import annotations

import copy
import json
import math
import re
from typing import Any


# ---------------------------------------------------------------------------
# Role -> Functional Block Classification
# ---------------------------------------------------------------------------

BLOCK_META: dict[str, dict[str, Any]] = {
    "BLOCK_POWER": {
        "order": 0,
        "title": "1. POWER INPUT & VOLTAGE REGULATION",
        "color": "#2B5B84",
        "row": 0,
        "col": 0,
    },
    "BLOCK_CLK_RST_BOOT": {
        "order": 1,
        "title": "2. CLOCK, RESET & BOOT CONTROL",
        "color": "#3A6B5C",
        "row": 0,
        "col": 1,
    },
    "BLOCK_DEBUG_UART": {
        "order": 2,
        "title": "3. USB-UART BRIDGE & DEBUG INTERFACE",
        "color": "#5B4B8A",
        "row": 0,
        "col": 2,
    },
    "BLOCK_MCU": {
        "order": 3,
        "title": "4. PRIMARY MCU & CORE SUPPORT",
        "color": "#1B365D",
        "row": 1,
        "col": 0,
    },
    "BLOCK_IO_PERIPHERALS": {
        "order": 4,
        "title": "5. USER IO, LEDS & BREAKOUT HEADERS",
        "color": "#4A607A",
        "row": 1,
        "col": 1,
    },
    "BLOCK_DECOUPLING": {
        "order": 5,
        "title": "6. MCU POWER DECOUPLING BANK",
        "color": "#7A5C3E",
        "row": 2,
        "col": 0,
    },
}

_POWER_ROLES = {
    "usb",
    "usb_cc",
    "ldo",
    "dcdc",
    "regulator",
    "pwr_in",
    "pwr_out",
    "cin",
    "cout",
    "inductor",
    "c_bst",
    "d_schottky",
    "r_fb_top",
    "r_fb_bot",
    "r_en",
}
_MCU_ROLES = {
    "mcu",
    "ic",
    "mcu_special",
    "mcu_special_passive",
}
_CLK_RST_BOOT_ROLES = {
    "xtal",
    "mcu_crystal",
    "xtal_cap",
    "mcu_crystal_cap",
    "rst_r",
    "rst_pull",
    "rst_c",
    "rst_cap",
    "rst_sw",
    "sw_en",
    "boot_r",
    "boot",
    "boot_sw",
    "sw_boot",
}
_DECOUP_ROLES = {
    "mcu_cap",
    "decoupling",
}
_DEBUG_UART_ROLES = {
    "uart",
    "uart_cap",
    "hdr_dbg",
    "debug",
}
_IO_PERIPH_ROLES = {
    "led_pwr",
    "led_pwr_r",
    "led_usr",
    "led_usr_r",
    "sw_usr",
    "sw_usr_r",
    "sw_usr_c",
    "hdr_left",
    "hdr_right",
    "connector",
    "peripheral",
}

_GND_NET_RE = re.compile(r"^(?:GND|AGND|DGND|PGND|VSS\w*|VSSA|RF_GND|GND_\w+)$", re.IGNORECASE)
_PWR_NET_RE = re.compile(
    r"^(?:\+?5V\d*|\+?3V3\d*|\+?3\.3V|\+?1V8|\+?2V5|\+?1V2|\+?12V|VBUS[\w+\-.]*|VIN[\w+\-.]*|VOUT[\w+\-.]*|VDD[\w+\-.]*|VCC[\w+\-.]*|VBAT[\w+\-.]*|VSYS[\w+\-.]*|AVDD[\w+\-.]*|DVDD[\w+\-.]*)$",
    re.IGNORECASE,
)


def _snap10(val: float) -> int:
    return int(round(val / 10.0) * 10)


def _estimate_title_visual_width(title: str) -> float:
    """Estimate schematic header text width in 10-mil units (CJK=22, ASCII=13.5)."""
    return sum(22.0 if ord(ch) > 127 else 13.5 for ch in str(title or ""))


def _is_gnd_net(net: str) -> bool:
    return bool(_GND_NET_RE.match((net or "").strip()))


def _is_pwr_net(net: str) -> bool:
    return bool(_PWR_NET_RE.match((net or "").strip()))


def _norm_role(spec: dict[str, Any]) -> str:
    return str(spec.get("role") or "").strip().lower()


_BLOCK_ALIAS_MAP = {
    "BLOCK_CLOCK_HSE": "BLOCK_CLK_RST_BOOT",
    "BLOCK_RESET_BOOT": "BLOCK_CLK_RST_BOOT",
    "BLOCK_CLK_RST": "BLOCK_CLK_RST_BOOT",
    "BLOCK_MCU_CORE": "BLOCK_MCU",
    "BLOCK_POWER_DECOUPLING": "BLOCK_DECOUPLING",
    "BLOCK_DEBUG_SWD": "BLOCK_DEBUG_UART",
    "BLOCK_MCU_LDO": "BLOCK_POWER",
}


def _classify_spec_block(spec: dict[str, Any]) -> str:
    custom = str(spec.get("block") or "").strip()
    if custom:
        raw_bid = custom if custom.startswith("BLOCK_") else f"BLOCK_{custom.upper()}"
        return _BLOCK_ALIAS_MAP.get(raw_bid, raw_bid)
    role = _norm_role(spec)
    if role in _POWER_ROLES:
        return "BLOCK_POWER"
    if role in _MCU_ROLES:
        return "BLOCK_MCU"
    if role in _CLK_RST_BOOT_ROLES:
        return "BLOCK_CLK_RST_BOOT"
    if role in _DECOUP_ROLES:
        return "BLOCK_DECOUPLING"
    if role in _DEBUG_UART_ROLES:
        return "BLOCK_DEBUG_UART"
    if role in _IO_PERIPH_ROLES:
        return "BLOCK_IO_PERIPHERALS"
    des_u = str(spec.get("des") or "").strip().upper()
    if des_u.startswith(("Y", "X")):
        return "BLOCK_CLK_RST_BOOT"
    return "BLOCK_IO_PERIPHERALS"


def _spec_nets_list(spec: dict[str, Any]) -> list[str]:
    nets = spec.get("nets") or {}
    if isinstance(nets, dict):
        return [str(v).strip() for v in nets.values() if str(v).strip()]
    return []


def _split_shunt_nets(spec: dict[str, Any]) -> tuple[str, str] | None:
    """For a 2-pin shunt passive connected to one GND net and one non-GND rail/signal net, return `(top_net, gnd_net)`."""
    nets = spec.get("nets") or {}
    if not isinstance(nets, dict) or len(nets) != 2:
        return None
    vals = [str(v).strip() for v in nets.values() if str(v).strip()]
    if len(vals) != 2:
        return None
    if _is_gnd_net(vals[0]) and not _is_gnd_net(vals[1]):
        return (vals[1], vals[0])
    if _is_gnd_net(vals[1]) and not _is_gnd_net(vals[0]):
        return (vals[0], vals[1])
    return None


def _shared_non_rail_net(spec_a: dict[str, Any], spec_b: dict[str, Any]) -> str | None:
    na = {n for n in _spec_nets_list(spec_a) if not _is_gnd_net(n) and not _is_pwr_net(n)}
    nb = {n for n in _spec_nets_list(spec_b) if not _is_gnd_net(n) and not _is_pwr_net(n)}
    common = sorted(na & nb)
    return common[0] if common else None


def _estimate_ic_footprint_size(spec: dict[str, Any]) -> tuple[int, int]:
    """Estimate schematic symbol bounding size `(w, h)` in 10-mil units from pin count and role."""
    role = _norm_role(spec)
    n_pins = len(spec.get("nets") or {}) + len(spec.get("nc") or [])
    if role == "mcu":
        # Balanced width for multi-part sub-units (.1 + .2) without creating wide empty gaps
        if n_pins >= 80:
            return (1220, 920)
        if n_pins >= 44:
            return (940, 720)
        return (760, 580)
    if role in ("hdr_left", "hdr_right"):
        h = max(320, n_pins * 22 + 120)
        return (340, _snap10(h))
    if role == "hdr_dbg":
        return (300, max(220, _snap10(n_pins * 24 + 100)))
    if role == "usb":
        return (440, 380)
    if role == "uart":
        return (420, 320)
    if role in ("ldo", "dcdc", "regulator"):
        return (300, 220)
    return (360, max(240, _snap10(n_pins * 16 + 120)))


# ---------------------------------------------------------------------------
# Local Block Layout Planners (coordinates relative to block origin (0, 0),
# where local X grows rightwards [0..W] and local Y grows UPWARDS [0..H])
# ---------------------------------------------------------------------------

def _layout_block_power(
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Place USB-C + CC pull-downs + Input Caps -> LDO/Regulator -> Output Caps in Left-to-Right flow."""
    motifs: list[dict[str, Any]] = []
    used: set[str] = set()

    usb_list = [s for s in specs if _norm_role(s) == "usb"]
    cc_list = [s for s in specs if _norm_role(s) == "usb_cc"]
    pwr_in = [s for s in specs if _norm_role(s) in ("pwr_in", "cin")]
    regs = [s for s in specs if _norm_role(s) in ("ldo", "dcdc", "regulator")]
    pwr_out = [s for s in specs if _norm_role(s) in ("pwr_out", "cout")]
    others = [
        s
        for s in specs
        if s["des"] not in {x["des"] for x in (usb_list + cc_list + pwr_in + regs + pwr_out)}
    ]

    cur_x = 180
    mid_y = 260
    max_h = 520

    # 1. USB-C connector
    for u in usb_list:
        uw, uh = _estimate_ic_footprint_size(u)
        u["x"] = _snap10(cur_x + uw * 0.40)
        u["y"] = _snap10(mid_y)
        u["rot"] = 0
        u["motif_kind"] = "ic_bus_fanout"
        used.add(u["des"])
        motifs.append(
            {
                "motif_id": f"M_USB_{u['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_POWER",
                "des": u["des"],
                "group_power_flags": True,
            }
        )
        cur_x += uw + 100
        max_h = max(max_h, uh + 180)

    # 2. USB CC pull-down resistors (vertical, shared bottom GND rail)
    if cc_list:
        cc_des = []
        for idx, rcc in enumerate(cc_list):
            rcc["x"] = _snap10(cur_x + idx * 120)
            rcc["y"] = _snap10(mid_y)
            rcc["rot"] = 90
            rcc["motif_kind"] = "usb_cc_pulldown"
            used.add(rcc["des"])
            cc_des.append(rcc["des"])
        motifs.append(
            {
                "motif_id": "M_USB_CC",
                "kind": "usb_cc_pulldown",
                "block_id": "BLOCK_POWER",
                "components": cc_des,
                "gnd_net": "GND",
            }
        )
        cur_x += max(1, len(cc_list)) * 120 + 130

    # 3. Regulator stage: pwr_in bank -> LDO -> pwr_out bank (DIRECTLY WIRED!)
    in_bank_id = None
    if pwr_in:
        shunt_info = _split_shunt_nets(pwr_in[0])
        rail_in = shunt_info[0] if shunt_info else "5V"
        gnd_in = shunt_info[1] if shunt_info else "GND"
        in_des = []
        for idx, cap in enumerate(pwr_in):
            cap["x"] = _snap10(cur_x + idx * 110)
            cap["y"] = _snap10(mid_y - 20)
            cap["rot"] = 90
            cap["motif_kind"] = "parallel_shunt_bank"
            used.add(cap["des"])
            in_des.append(cap["des"])
        in_bank_id = "M_PWR_IN_BANK"
        motifs.append(
            {
                "motif_id": in_bank_id,
                "kind": "parallel_shunt_bank",
                "block_id": "BLOCK_POWER",
                "components": in_des,
                "rail_net": rail_in,
                "gnd_net": gnd_in,
                "attach_power_flag": _is_pwr_net(rail_in),
                "direct_target_des": regs[0]["des"] if regs else None,
                "direct_target_side": "left",
            }
        )
        cur_x += len(pwr_in) * 110 + 130

    reg_des = None
    if regs:
        for idx, reg in enumerate(regs):
            reg["x"] = _snap10(cur_x + idx * 360 + 80)
            reg["y"] = _snap10(mid_y + 20)
            reg["rot"] = 0
            reg["motif_kind"] = "regulator_core"
            used.add(reg["des"])
            motifs.append(
                {
                    "motif_id": f"M_REG_{reg['des']}",
                    "kind": "ic_bus_fanout",
                    "block_id": "BLOCK_POWER",
                    "des": reg["des"],
                    "group_power_flags": True,
                    "skip_direct_wired_nets": [],
                }
            )
        reg_des = regs[0]["des"]
        cur_x += len(regs) * 340 + 60

    if pwr_out:
        shunt_info = _split_shunt_nets(pwr_out[0])
        rail_out = shunt_info[0] if shunt_info else "3V3"
        gnd_out = shunt_info[1] if shunt_info else "GND"
        out_des = []
        for idx, cap in enumerate(pwr_out):
            cap["x"] = _snap10(cur_x + idx * 110)
            cap["y"] = _snap10(mid_y - 20)
            cap["rot"] = 90
            cap["motif_kind"] = "parallel_shunt_bank"
            used.add(cap["des"])
            out_des.append(cap["des"])
        motifs.append(
            {
                "motif_id": "M_PWR_OUT_BANK",
                "kind": "parallel_shunt_bank",
                "block_id": "BLOCK_POWER",
                "components": out_des,
                "rail_net": rail_out,
                "gnd_net": gnd_out,
                "attach_power_flag": _is_pwr_net(rail_out),
                "direct_target_des": reg_des,
                "direct_target_side": "right",
            }
        )
        cur_x += len(pwr_out) * 110 + 90

    # Any extra power components (inductor, feedback divider, bootstrap cap, diode)
    for idx, oth in enumerate(others):
        oth["x"] = _snap10(cur_x + (idx % 3) * 160)
        oth["y"] = _snap10(mid_y + 60 - (idx // 3) * 160)
        oth["rot"] = 0
        oth["motif_kind"] = "ic_bus_fanout"
        used.add(oth["des"])
        motifs.append(
            {
                "motif_id": f"M_PWR_OTH_{oth['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_POWER",
                "des": oth["des"],
                "group_power_flags": True,
            }
        )
    if others:
        cur_x += min(len(others), 3) * 160 + 80

    total_w = max(560, _snap10(cur_x + 80))
    total_h = max(480, _snap10(max_h))
    return total_w, total_h, motifs


def _layout_block_clk_rst_boot(
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Place Crystal Pi-Load motif + Reset RC/Button motif + Boot Pull/Button motif cleanly side-by-side."""
    motifs: list[dict[str, Any]] = []
    used: set[str] = set()

    xtals = [s for s in specs if _norm_role(s) in ("xtal", "mcu_crystal")]
    xtal_caps = [s for s in specs if _norm_role(s) in ("xtal_cap", "mcu_crystal_cap")]
    rst_r = [s for s in specs if _norm_role(s) in ("rst_r", "rst_pull")]
    rst_c = [s for s in specs if _norm_role(s) in ("rst_c", "rst_cap")]
    rst_sw = [s for s in specs if _norm_role(s) in ("rst_sw", "sw_en")]
    boot_r = [s for s in specs if _norm_role(s) in ("boot_r", "boot")]
    boot_sw = [s for s in specs if _norm_role(s) in ("boot_sw", "sw_boot")]

    cur_x = 160
    mid_y = 260
    max_h = 520

    # 1. Crystal Pi-Load Motif
    for xi, xtal in enumerate(xtals):
        x_nets = {n for n in _spec_nets_list(xtal) if not _is_gnd_net(n)}
        matched_caps = [
            c
            for c in xtal_caps
            if c["des"] not in used and (set(_spec_nets_list(c)) & x_nets)
        ]
        cx = _snap10(cur_x + 130)
        xtal["x"] = cx
        xtal["y"] = _snap10(mid_y + 70)
        xtal["rot"] = 0
        xtal["motif_kind"] = "crystal_pi_load"
        used.add(xtal["des"])

        cap_entries = []
        if len(matched_caps) >= 1:
            c1 = matched_caps[0]
            c1["x"] = _snap10(cx - 110)
            c1["y"] = _snap10(mid_y - 70)
            c1["rot"] = 90
            c1["motif_kind"] = "crystal_pi_load"
            used.add(c1["des"])
            sn1 = _split_shunt_nets(c1)
            cap_entries.append({"des": c1["des"], "sig_net": sn1[0] if sn1 else "", "gnd_net": sn1[1] if sn1 else "GND", "side": "left"})
        if len(matched_caps) >= 2:
            c2 = matched_caps[1]
            c2["x"] = _snap10(cx + 110)
            c2["y"] = _snap10(mid_y - 70)
            c2["rot"] = 90
            c2["motif_kind"] = "crystal_pi_load"
            used.add(c2["des"])
            sn2 = _split_shunt_nets(c2)
            cap_entries.append({"des": c2["des"], "sig_net": sn2[0] if sn2 else "", "gnd_net": sn2[1] if sn2 else "GND", "side": "right"})

        motifs.append(
            {
                "motif_id": f"M_XTAL_PI_{xi + 1}",
                "kind": "crystal_pi_load",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "xtal_des": xtal["des"],
                "caps": cap_entries,
            }
        )
        cur_x += 410

    # 2. Reset RC & Button Motif(s) — strictly match R/SW/C by shared non-rail signal net
    rst_motif_idx = 0
    for sw0 in rst_sw:
        if sw0["des"] in used:
            continue
        r0 = next((r for r in rst_r if r["des"] not in used and _shared_non_rail_net(r, sw0)), None)
        c0 = next((c for c in rst_c if c["des"] not in used and _shared_non_rail_net(c, sw0)), None)
        node_net = ""
        if r0:
            node_net = _shared_non_rail_net(r0, sw0) or ""
        if not node_net and c0:
            node_net = _shared_non_rail_net(c0, sw0) or ""
        if not node_net:
            cands = [n for n in _spec_nets_list(sw0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
            node_net = cands[0] if cands else "NRST"

        sub_x = cur_x + 40
        r_rail = ""
        if r0:
            others_r = [n for n in _spec_nets_list(r0) if n != node_net]
            r_rail = others_r[0] if others_r else "3V3"
            r0["x"] = _snap10(sub_x)
            r0["y"] = _snap10(mid_y + (70 if not _is_gnd_net(r_rail) else -70))
            r0["rot"] = 90
            r0["motif_kind"] = "rc_reset_boot"
            used.add(r0["des"])
            sub_x += 130

        others_sw = [n for n in _spec_nets_list(sw0) if n != node_net]
        sw_rail = others_sw[0] if others_sw else "GND"
        sw0["x"] = _snap10(sub_x)
        sw0["y"] = _snap10(mid_y + (70 if _is_pwr_net(sw_rail) else -70))
        sw0["rot"] = 90
        sw0["motif_kind"] = "rc_reset_boot"
        used.add(sw0["des"])
        sub_x += 130

        c_rail = "GND"
        if c0:
            others_c = [n for n in _spec_nets_list(c0) if n != node_net]
            c_rail = others_c[0] if others_c else "GND"
            c0["x"] = _snap10(sub_x)
            c0["y"] = _snap10(mid_y - 70)
            c0["rot"] = 90
            c0["motif_kind"] = "rc_reset_boot"
            used.add(c0["des"])
            sub_x += 120

        rst_motif_idx += 1
        motifs.append(
            {
                "motif_id": "M_RESET_RC" if rst_motif_idx == 1 else f"M_RESET_RC_{rst_motif_idx}",
                "kind": "rc_reset_boot",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "node_net": node_net,
                "junction_y": _snap10(mid_y),
                "res_des": r0["des"] if r0 else None,
                "res_rail": r_rail,
                "sw_des": sw0["des"],
                "sw_rail": sw_rail,
                "cap_des": c0["des"] if c0 else None,
                "cap_rail": c_rail,
            }
        )
        cur_x = sub_x + 90

    # Standalone Reset pull resistor(s) (with optional net-matched reset cap, no mismatched switch)
    for r0 in rst_r:
        if r0["des"] in used:
            continue
        c0 = next((c for c in rst_c if c["des"] not in used and _shared_non_rail_net(r0, c)), None)
        node_net = _shared_non_rail_net(r0, c0) if c0 else ""
        if not node_net:
            cands = [n for n in _spec_nets_list(r0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
            node_net = cands[0] if cands else "NRST"
        others_r = [n for n in _spec_nets_list(r0) if n != node_net]
        r_rail = others_r[0] if others_r else "3V3"

        sub_x = cur_x + 40
        r0["x"] = _snap10(sub_x)
        r0["y"] = _snap10(mid_y + (70 if not _is_gnd_net(r_rail) else -70))
        r0["rot"] = 90
        r0["motif_kind"] = "rc_reset_boot"
        used.add(r0["des"])
        sub_x += 130

        c_rail = "GND"
        if c0:
            others_c = [n for n in _spec_nets_list(c0) if n != node_net]
            c_rail = others_c[0] if others_c else "GND"
            c0["x"] = _snap10(sub_x)
            c0["y"] = _snap10(mid_y - 70)
            c0["rot"] = 90
            c0["motif_kind"] = "rc_reset_boot"
            used.add(c0["des"])
            sub_x += 120

        rst_motif_idx += 1
        motifs.append(
            {
                "motif_id": "M_RESET_RC" if rst_motif_idx == 1 else f"M_RESET_RC_{rst_motif_idx}",
                "kind": "rc_reset_boot",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "node_net": node_net,
                "junction_y": _snap10(mid_y),
                "res_des": r0["des"],
                "res_rail": r_rail,
                "sw_des": None,
                "sw_rail": "",
                "cap_des": c0["des"] if c0 else None,
                "cap_rail": c_rail,
            }
        )
        cur_x = sub_x + 80

    # Standalone Reset capacitor(s) with no matched switch or pull resistor
    for c0 in rst_c:
        if c0["des"] in used:
            continue
        cands = [n for n in _spec_nets_list(c0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
        node_net = cands[0] if cands else "NRST"
        others_c = [n for n in _spec_nets_list(c0) if n != node_net]
        c_rail = others_c[0] if others_c else "GND"
        sub_x = cur_x + 40
        c0["x"] = _snap10(sub_x)
        c0["y"] = _snap10(mid_y - 70)
        c0["rot"] = 90
        c0["motif_kind"] = "rc_reset_boot"
        used.add(c0["des"])
        rst_motif_idx += 1
        motifs.append(
            {
                "motif_id": "M_RESET_RC" if rst_motif_idx == 1 else f"M_RESET_RC_{rst_motif_idx}",
                "kind": "rc_reset_boot",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "node_net": node_net,
                "junction_y": _snap10(mid_y),
                "res_des": None,
                "res_rail": "",
                "sw_des": None,
                "sw_rail": "",
                "cap_des": c0["des"],
                "cap_rail": c_rail,
            }
        )
        cur_x = sub_x + 190

    # 3. Boot Pull & Button Motif(s) — strictly pair boot_r & boot_sw by `_shared_non_rail_net(r, sw)`
    boot_motif_idx = 0
    for sw0 in boot_sw:
        if sw0["des"] in used:
            continue
        r0 = next((r for r in boot_r if r["des"] not in used and _shared_non_rail_net(r, sw0)), None)
        node_net = _shared_non_rail_net(r0, sw0) if r0 else ""
        if not node_net:
            cands = [n for n in _spec_nets_list(sw0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
            node_net = cands[0] if cands else "BOOT0"

        sub_x = cur_x + 40
        r_rail = "GND"
        if r0:
            others_r = [n for n in _spec_nets_list(r0) if n != node_net]
            r_rail = others_r[0] if others_r else "GND"
            r0["x"] = _snap10(sub_x)
            r0["y"] = _snap10(mid_y + (70 if _is_pwr_net(r_rail) else -70))
            r0["rot"] = 90
            r0["motif_kind"] = "rc_reset_boot"
            used.add(r0["des"])
            sub_x += 130

        others_sw = [n for n in _spec_nets_list(sw0) if n != node_net]
        sw_rail = others_sw[0] if others_sw else "GND"
        sw0["x"] = _snap10(sub_x)
        sw0["y"] = _snap10(mid_y + (70 if _is_pwr_net(sw_rail) else -70))
        sw0["rot"] = 90
        sw0["motif_kind"] = "rc_reset_boot"
        used.add(sw0["des"])
        sub_x += 130

        boot_motif_idx += 1
        motifs.append(
            {
                "motif_id": "M_BOOT_CTL" if boot_motif_idx == 1 else f"M_BOOT_CTL_{boot_motif_idx}",
                "kind": "rc_reset_boot",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "node_net": node_net,
                "junction_y": _snap10(mid_y),
                "res_des": r0["des"] if r0 else None,
                "res_rail": r_rail,
                "sw_des": sw0["des"],
                "sw_rail": sw_rail,
                "cap_des": None,
                "cap_rail": "",
            }
        )
        cur_x = sub_x + 80

    # Standalone strapping pull-up / pull-down resistors (e.g., ESP32-C3 IO8 pull-up R8 without a switch)
    for r0 in boot_r:
        if r0["des"] in used:
            continue
        cands = [n for n in _spec_nets_list(r0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
        if not cands:
            continue
        node_net = cands[0]
        others_r = [n for n in _spec_nets_list(r0) if n != node_net]
        r_rail = others_r[0] if others_r else "3V3"

        sub_x = cur_x + 40
        r0["x"] = _snap10(sub_x)
        r0["y"] = _snap10(mid_y + (70 if _is_pwr_net(r_rail) else -70))
        r0["rot"] = 90
        r0["motif_kind"] = "rc_reset_boot"
        used.add(r0["des"])

        boot_motif_idx += 1
        motifs.append(
            {
                "motif_id": f"M_STRAP_{r0['des']}",
                "kind": "rc_reset_boot",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "node_net": node_net,
                "junction_y": _snap10(mid_y),
                "res_des": r0["des"],
                "res_rail": r_rail,
                "sw_des": None,
                "sw_rail": "",
                "cap_des": None,
                "cap_rail": "",
            }
        )
        cur_x = sub_x + 190

    # Any leftover clk/rst/boot passives
    leftovers = [s for s in specs if s["des"] not in used]
    for idx, s in enumerate(leftovers):
        s["x"] = _snap10(cur_x + idx * 120)
        s["y"] = _snap10(mid_y)
        s["rot"] = 90 if _split_shunt_nets(s) else 0
        s["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_CLK_EXTRA_{s['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_CLK_RST_BOOT",
                "des": s["des"],
                "group_power_flags": True,
            }
        )
    if leftovers:
        cur_x += len(leftovers) * 120 + 60

    return max(500, _snap10(cur_x + 70)), max(480, _snap10(max_h)), motifs


def _layout_block_debug_uart(
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Place USB-UART bridge + vertical parallel local caps + SWD/Debug header."""
    motifs: list[dict[str, Any]] = []
    uarts = [s for s in specs if _norm_role(s) == "uart"]
    ucaps = [s for s in specs if _norm_role(s) == "uart_cap"]
    dbgs = [s for s in specs if _norm_role(s) in ("hdr_dbg", "debug")]
    others = [
        s for s in specs if s["des"] not in {x["des"] for x in (uarts + ucaps + dbgs)}
    ]

    cur_x = 180
    mid_y = 260
    max_h = 520

    for u in uarts:
        uw, uh = _estimate_ic_footprint_size(u)
        u["x"] = _snap10(cur_x + uw * 0.42)
        u["y"] = _snap10(mid_y)
        u["rot"] = 0
        u["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_UART_{u['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_DEBUG_UART",
                "des": u["des"],
                "group_power_flags": True,
            }
        )
        cur_x += uw + 90
        max_h = max(max_h, uh + 180)

    if ucaps:
        shunt = _split_shunt_nets(ucaps[0])
        rail = shunt[0] if shunt else "3V3"
        gnd = shunt[1] if shunt else "GND"
        cap_des = []
        for idx, cap in enumerate(ucaps):
            cap["x"] = _snap10(cur_x + idx * 110)
            cap["y"] = _snap10(mid_y - 10)
            cap["rot"] = 90
            cap["motif_kind"] = "parallel_shunt_bank"
            cap_des.append(cap["des"])
        motifs.append(
            {
                "motif_id": "M_UART_CAP_BANK",
                "kind": "parallel_shunt_bank",
                "block_id": "BLOCK_DEBUG_UART",
                "components": cap_des,
                "rail_net": rail,
                "gnd_net": gnd,
                "attach_power_flag": _is_pwr_net(rail),
            }
        )
        cur_x += len(ucaps) * 110 + 140

    for dh in dbgs:
        dw, d_h = _estimate_ic_footprint_size(dh)
        dh["x"] = _snap10(cur_x + dw * 0.45)
        dh["y"] = _snap10(mid_y)
        dh["rot"] = 0
        dh["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_DBG_{dh['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_DEBUG_UART",
                "des": dh["des"],
                "group_power_flags": True,
            }
        )
        cur_x += dw + 80
        max_h = max(max_h, d_h + 180)

    for idx, oth in enumerate(others):
        oth["x"] = _snap10(cur_x + idx * 140)
        oth["y"] = _snap10(mid_y)
        oth["rot"] = 0
        oth["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_DBG_OTH_{oth['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_DEBUG_UART",
                "des": oth["des"],
                "group_power_flags": True,
            }
        )
    if others:
        cur_x += len(others) * 140 + 60

    return max(500, _snap10(cur_x + 70)), max(480, _snap10(max_h)), motifs


def _layout_block_mcu(
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Place primary MCU with generous width for multi-part (.1/.2/.3) + VCAP/RBIAS vertical shunt passives."""
    motifs: list[dict[str, Any]] = []
    mcus = [s for s in specs if _norm_role(s) in ("mcu", "ic")]
    specials = [s for s in specs if _norm_role(s) in ("mcu_special", "mcu_special_passive")]
    others = [s for s in specs if s["des"] not in {x["des"] for x in (mcus + specials)}]

    cur_x = 340
    total_h = 760

    for m in mcus:
        mw, mh = _estimate_ic_footprint_size(m)
        total_h = max(total_h, mh + 200)
        m["x"] = _snap10(cur_x)
        m["y"] = _snap10(total_h * 0.50)
        m["rot"] = 0
        m["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_MCU_{m['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_MCU",
                "des": m["des"],
                "group_power_flags": True,
                "is_mcu": True,
            }
        )
        cur_x += mw

    # Group VCAP / RBIAS special external passives neatly to the right of the MCU sub-units
    if specials:
        # Group by top net if multiple share a rail, else lay out cleanly spaced vertically
        by_rail: dict[tuple[str, str], list[dict[str, Any]]] = {}
        non_shunt: list[dict[str, Any]] = []
        for sp in specials:
            sn = _split_shunt_nets(sp)
            if sn is not None:
                by_rail.setdefault(sn, []).append(sp)
            else:
                non_shunt.append(sp)

        sp_x = cur_x + 60
        for r_idx, ((rail_n, gnd_n), grp) in enumerate(by_rail.items()):
            g_des = []
            for idx, sp in enumerate(grp):
                sp["x"] = _snap10(sp_x + idx * 110)
                sp["y"] = _snap10(total_h * 0.50)
                sp["rot"] = 90
                sp["motif_kind"] = "parallel_shunt_bank"
                g_des.append(sp["des"])
            motifs.append(
                {
                    "motif_id": f"M_MCU_SPECIAL_{r_idx + 1}",
                    "kind": "parallel_shunt_bank",
                    "block_id": "BLOCK_MCU",
                    "components": g_des,
                    "rail_net": rail_n,
                    "gnd_net": gnd_n,
                    "attach_power_flag": _is_pwr_net(rail_n),
                }
            )
            sp_x += len(grp) * 110 + 130

        for idx, sp in enumerate(non_shunt):
            sp["x"] = _snap10(sp_x + idx * 140)
            sp["y"] = _snap10(total_h * 0.50)
            sp["rot"] = 0
            sp["motif_kind"] = "ic_bus_fanout"
            motifs.append(
                {
                    "motif_id": f"M_MCU_SP_OTH_{sp['des']}",
                    "kind": "ic_bus_fanout",
                    "block_id": "BLOCK_MCU",
                    "des": sp["des"],
                    "group_power_flags": True,
                }
            )
        cur_x = sp_x + len(non_shunt) * 140

    for idx, oth in enumerate(others):
        oth["x"] = _snap10(cur_x + idx * 140)
        oth["y"] = _snap10(total_h * 0.50)
        oth["rot"] = 0
        oth["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_MCU_OTH_{oth['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_MCU",
                "des": oth["des"],
                "group_power_flags": True,
            }
        )
    if others:
        cur_x += len(others) * 140

    return max(980, _snap10(cur_x + 120)), max(680, _snap10(total_h)), motifs


def _layout_block_decoupling(
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Place MCU decoupling capacitors in textbook vertical parallel shunt bank(s) spaced by 110 units."""
    motifs: list[dict[str, Any]] = []
    by_rail: dict[tuple[str, str], list[dict[str, Any]]] = {}
    others: list[dict[str, Any]] = []
    for sp in specs:
        sn = _split_shunt_nets(sp)
        if sn is not None:
            by_rail.setdefault(sn, []).append(sp)
        else:
            others.append(sp)

    # Sort capacitors inside each bank: bulk/larger capacitance first, then designator order
    def _cap_sort_key(c: dict[str, Any]) -> tuple[int, int, str]:
        val = str(c.get("value") or "").upper()
        is_bulk = 0 if ("UF" in val or "10U" in val or "4.7U" in val or "22U" in val) else 1
        m = re.search(r"(\d+)", str(c.get("des") or ""))
        num = int(m.group(1)) if m else 999
        return (is_bulk, num, str(c.get("des") or ""))

    max_per_row = 8
    pitch_x = 110
    row_pitch_y = 270
    cur_x = 150
    max_w = 560
    max_rows = 1

    bank_idx = 0
    for (rail_n, gnd_n), grp in sorted(by_rail.items()):
        grp_sorted = sorted(grp, key=_cap_sort_key)
        n_rows = max(1, math.ceil(len(grp_sorted) / max_per_row))
        max_rows = max(max_rows, n_rows)
        for r in range(n_rows):
            chunk = grp_sorted[r * max_per_row : (r + 1) * max_per_row]
            bank_idx += 1
            row_y = _snap10(190 + (n_rows - 1 - r) * row_pitch_y)
            c_des = []
            for idx, cap in enumerate(chunk):
                cap["x"] = _snap10(cur_x + idx * pitch_x)
                cap["y"] = row_y
                cap["rot"] = 90
                cap["motif_kind"] = "parallel_shunt_bank"
                c_des.append(cap["des"])
            motifs.append(
                {
                    "motif_id": f"M_DECOUP_BANK_{bank_idx}",
                    "kind": "parallel_shunt_bank",
                    "block_id": "BLOCK_DECOUPLING",
                    "components": c_des,
                    "rail_net": rail_n,
                    "gnd_net": gnd_n,
                    "attach_power_flag": _is_pwr_net(rail_n),
                }
            )
            max_w = max(max_w, _snap10(cur_x + len(chunk) * pitch_x + 120))
        cur_x = max_w + 60

    for idx, oth in enumerate(others):
        oth["x"] = _snap10(cur_x + idx * 140)
        oth["y"] = 190
        oth["rot"] = 0
        oth["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_DECOUP_OTH_{oth['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_DECOUPLING",
                "des": oth["des"],
                "group_power_flags": True,
            }
        )
        max_w = max(max_w, _snap10(oth["x"] + 160))

    total_h = _snap10(160 + max_rows * row_pitch_y)
    return max(520, max_w), max(400, total_h), motifs


def _layout_block_io_peripherals(
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Place Breakout Headers + Directly-Wired Series LED+Resistor chains + User Switch RC motifs."""
    motifs: list[dict[str, Any]] = []
    used: set[str] = set()

    hdrs = [s for s in specs if _norm_role(s) in ("hdr_left", "hdr_right", "connector")]
    leds = [s for s in specs if _norm_role(s) in ("led_pwr", "led_usr")]
    led_rs = [s for s in specs if _norm_role(s) in ("led_pwr_r", "led_usr_r")]
    sw_usrs = [s for s in specs if _norm_role(s) == "sw_usr"]
    sw_usr_rs = [s for s in specs if _norm_role(s) == "sw_usr_r"]
    sw_usr_cs = [s for s in specs if _norm_role(s) == "sw_usr_c"]

    # Place breakout headers on the left/top section of the block, LEDs & switches neatly beside/below
    cur_x = 200
    hdr_max_h = 0
    for h in hdrs:
        hw, hh = _estimate_ic_footprint_size(h)
        hdr_max_h = max(hdr_max_h, hh)
        h["x"] = _snap10(cur_x + hw * 0.45)
        h["y"] = _snap10(max(360, hh * 0.55 + 140))
        h["rot"] = 0
        h["motif_kind"] = "ic_bus_fanout"
        used.add(h["des"])
        motifs.append(
            {
                "motif_id": f"M_HDR_{h['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_IO_PERIPHERALS",
                "des": h["des"],
                "group_power_flags": True,
            }
        )
        cur_x += hw + 130

    # Place Series LED + Resistor motifs stacked vertically in a clean sub-column
    sub_col_x = cur_x + 40
    sub_y = max(480, _snap10(hdr_max_h + 40)) if hdrs else 420
    led_col_bottom = sub_y

    for li, led in enumerate(leds):
        matched_r = next(
            (r for r in led_rs if r["des"] not in used and _shared_non_rail_net(led, r)),
            None,
        )
        if matched_r is not None:
            mid_net = _shared_non_rail_net(led, matched_r) or ""
            led_other = next((n for n in _spec_nets_list(led) if n != mid_net), "3V3")
            res_other = next((n for n in _spec_nets_list(matched_r) if n != mid_net), "GND")
            led["x"] = _snap10(sub_col_x)
            led["y"] = _snap10(sub_y)
            led["rot"] = 0
            led["motif_kind"] = "series_led_resistor"
            matched_r["x"] = _snap10(sub_col_x + 170)
            matched_r["y"] = _snap10(sub_y)
            matched_r["rot"] = 0
            matched_r["motif_kind"] = "series_led_resistor"
            used.add(led["des"])
            used.add(matched_r["des"])
            motifs.append(
                {
                    "motif_id": f"M_LED_CHAIN_{li + 1}",
                    "kind": "series_led_resistor",
                    "block_id": "BLOCK_IO_PERIPHERALS",
                    "led_des": led["des"],
                    "res_des": matched_r["des"],
                    "mid_net": mid_net,
                    "left_net": led_other,
                    "right_net": res_other,
                }
            )
            sub_y -= 170
            led_col_bottom = min(led_col_bottom, sub_y)

    # User switch + RC motif(s) — strictly match R/SW/C by shared non-rail signal net
    usr_sw_idx = 0
    if sw_usrs or sw_usr_rs or sw_usr_cs:
        sw_y = max(210, _snap10(sub_y - 30))
        for sw0 in sw_usrs:
            if sw0["des"] in used:
                continue
            r0 = next((r for r in sw_usr_rs if r["des"] not in used and _shared_non_rail_net(r, sw0)), None)
            c0 = next((c for c in sw_usr_cs if c["des"] not in used and _shared_non_rail_net(c, sw0)), None)
            node_net = ""
            if r0:
                node_net = _shared_non_rail_net(r0, sw0) or ""
            if not node_net and c0:
                node_net = _shared_non_rail_net(c0, sw0) or ""
            if not node_net:
                cands = [n for n in _spec_nets_list(sw0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
                node_net = cands[0] if cands else "SW_USR"
            sx = sub_col_x
            r_rail = ""
            if r0:
                r_rail = next((n for n in _spec_nets_list(r0) if n != node_net), "3V3")
                r0["x"] = _snap10(sx)
                r0["y"] = _snap10(sw_y + (70 if not _is_gnd_net(r_rail) else -70))
                r0["rot"] = 90
                r0["motif_kind"] = "rc_reset_boot"
                used.add(r0["des"])
                sx += 130
            sw_rail = next((n for n in _spec_nets_list(sw0) if n != node_net), "GND")
            sw0["x"] = _snap10(sx)
            sw0["y"] = _snap10(sw_y + (70 if _is_pwr_net(sw_rail) else -70))
            sw0["rot"] = 90
            sw0["motif_kind"] = "rc_reset_boot"
            used.add(sw0["des"])
            sx += 130
            c_rail = "GND"
            if c0:
                c_rail = next((n for n in _spec_nets_list(c0) if n != node_net), "GND")
                c0["x"] = _snap10(sx)
                c0["y"] = _snap10(sw_y - 70)
                c0["rot"] = 90
                c0["motif_kind"] = "rc_reset_boot"
                used.add(c0["des"])
                sx += 120
            usr_sw_idx += 1
            motifs.append(
                {
                    "motif_id": "M_USR_SW_RC" if usr_sw_idx == 1 else f"M_USR_SW_RC_{usr_sw_idx}",
                    "kind": "rc_reset_boot",
                    "block_id": "BLOCK_IO_PERIPHERALS",
                    "node_net": node_net,
                    "junction_y": _snap10(sw_y),
                    "res_des": r0["des"] if r0 else None,
                    "res_rail": r_rail,
                    "sw_des": sw0["des"],
                    "sw_rail": sw_rail,
                    "cap_des": c0["des"] if c0 else None,
                    "cap_rail": c_rail,
                }
            )
            cur_x = max(cur_x, sx + 90)
            led_col_bottom = min(led_col_bottom, sw_y - 160)
            sw_y = _snap10(sw_y - 240)

        # Standalone user pull resistors (unmatched with any switch)
        for r0 in sw_usr_rs:
            if r0["des"] in used:
                continue
            c0 = next((c for c in sw_usr_cs if c["des"] not in used and _shared_non_rail_net(r0, c)), None)
            node_net = _shared_non_rail_net(r0, c0) if c0 else ""
            if not node_net:
                cands = [n for n in _spec_nets_list(r0) if not _is_gnd_net(n) and not _is_pwr_net(n)]
                if not cands:
                    continue
                node_net = cands[0]
            r_rail = next((n for n in _spec_nets_list(r0) if n != node_net), "3V3")
            sx = sub_col_x
            r0["x"] = _snap10(sx)
            r0["y"] = _snap10(sw_y + (70 if not _is_gnd_net(r_rail) else -70))
            r0["rot"] = 90
            r0["motif_kind"] = "rc_reset_boot"
            used.add(r0["des"])
            sx += 130
            c_rail = "GND"
            if c0:
                c_rail = next((n for n in _spec_nets_list(c0) if n != node_net), "GND")
                c0["x"] = _snap10(sx)
                c0["y"] = _snap10(sw_y - 70)
                c0["rot"] = 90
                c0["motif_kind"] = "rc_reset_boot"
                used.add(c0["des"])
                sx += 120
            usr_sw_idx += 1
            motifs.append(
                {
                    "motif_id": f"M_USR_PULL_{r0['des']}",
                    "kind": "rc_reset_boot",
                    "block_id": "BLOCK_IO_PERIPHERALS",
                    "node_net": node_net,
                    "junction_y": _snap10(sw_y),
                    "res_des": r0["des"],
                    "res_rail": r_rail,
                    "sw_des": None,
                    "sw_rail": "",
                    "cap_des": c0["des"] if c0 else None,
                    "cap_rail": c_rail,
                }
            )
            cur_x = max(cur_x, sx + 90)
            led_col_bottom = min(led_col_bottom, sw_y - 160)
            sw_y = _snap10(sw_y - 240)
    elif leds:
        cur_x = max(cur_x, sub_col_x + 340)

    # Shift everything up if `led_col_bottom < 120` so all local Y coordinates stay cleanly >= 120
    if led_col_bottom < 120:
        shift_up = _snap10(140 - led_col_bottom)
        for sp in specs:
            if sp["des"] in used:
                sp["y"] = _snap10(sp["y"] + shift_up)
        for m in motifs:
            if "junction_y" in m:
                m["junction_y"] = _snap10(m["junction_y"] + shift_up)

    # Remaining unclassified peripheral components
    rem = [s for s in specs if s["des"] not in used]
    for idx, s in enumerate(rem):
        col = idx % 3
        row = idx // 3
        s["x"] = _snap10(cur_x + col * 240)
        s["y"] = _snap10(340 - row * 190)
        s["rot"] = 0
        s["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_IO_EXTRA_{s['des']}",
                "kind": "ic_bus_fanout",
                "block_id": "BLOCK_IO_PERIPHERALS",
                "des": s["des"],
                "group_power_flags": True,
            }
        )
    if rem:
        cur_x += min(3, len(rem)) * 240 + 80

    all_ys = [int(s.get("y", 260)) for s in specs] or [260]
    min_y_loc = min(all_ys)
    if min_y_loc < 130:
        sh = _snap10(140 - min_y_loc)
        for sp in specs:
            sp["y"] = _snap10(sp["y"] + sh)
        for m in motifs:
            if "junction_y" in m:
                m["junction_y"] = _snap10(m["junction_y"] + sh)

    max_y_loc = max(int(s.get("y", 260)) for s in specs) if specs else 320
    total_w = max(560, _snap10(cur_x + 100))
    total_h = max(520, _snap10(max(max_y_loc + 220, hdr_max_h + 260)))
    return total_w, total_h, motifs


def _layout_generic_block(
    block_id: str,
    specs: list[dict[str, Any]],
) -> tuple[int, int, list[dict[str, Any]]]:
    """Fallback clean grid + shunt bank layout for any custom user-defined block."""
    motifs: list[dict[str, Any]] = []
    shunts = [s for s in specs if _split_shunt_nets(s) is not None]
    others = [s for s in specs if _split_shunt_nets(s) is None]

    cur_x = 180
    mid_y = 260
    for idx, s in enumerate(others):
        w, _ = _estimate_ic_footprint_size(s)
        s["x"] = _snap10(cur_x + w * 0.40)
        s["y"] = _snap10(mid_y)
        s["rot"] = 0
        s["motif_kind"] = "ic_bus_fanout"
        motifs.append(
            {
                "motif_id": f"M_{block_id}_{s['des']}",
                "kind": "ic_bus_fanout",
                "block_id": block_id,
                "des": s["des"],
                "group_power_flags": True,
            }
        )
        cur_x += max(220, w) + 90

    if shunts:
        by_rail: dict[tuple[str, str], list[dict[str, Any]]] = {}
        for sh in shunts:
            pair = _split_shunt_nets(sh)
            assert pair is not None
            by_rail.setdefault(pair, []).append(sh)
        for b_i, ((rail_n, gnd_n), grp) in enumerate(by_rail.items()):
            c_des = []
            for idx, cap in enumerate(grp):
                cap["x"] = _snap10(cur_x + idx * 110)
                cap["y"] = _snap10(mid_y - 10)
                cap["rot"] = 90
                cap["motif_kind"] = "parallel_shunt_bank"
                c_des.append(cap["des"])
            motifs.append(
                {
                    "motif_id": f"M_{block_id}_BANK_{b_i + 1}",
                    "kind": "parallel_shunt_bank",
                    "block_id": block_id,
                    "components": c_des,
                    "rail_net": rail_n,
                    "gnd_net": gnd_n,
                    "attach_power_flag": _is_pwr_net(rail_n),
                }
            )
            cur_x += len(grp) * 110 + 120

    return max(500, _snap10(cur_x + 80)), 500, motifs


# ---------------------------------------------------------------------------
# Public API 1: Hierarchical Block Planner
# ---------------------------------------------------------------------------

def plan_hierarchical_schematic_blocks(
    sch_specs: list[dict[str, Any]],
    *,
    mode: str = "full_board",
    title_prefix: str = "",
) -> dict[str, Any]:
    """Classify component `sch_specs` into framed 2D functional blocks with directly-wired motifs.

    Returns a complete block plan ready for `generate_framed_schematic_builder_js`:
      - Non-overlapping 2D block frames with guaranteed inter-block gutters >= 240 units (10-mil).
      - Component placements `(x, y, rot)` quantized to 10-unit schematic grid (+Y up).
      - Structured `motifs` driving direct rail wiring, crystal Pi-load, RC reset/boot,
        series LED+resistor direct chains, and multi-part MCU staggered bus fanouts.
    """
    specs_copy: list[dict[str, Any]] = [copy.deepcopy(sp) for sp in (sch_specs or [])]
    grouped: dict[str, list[dict[str, Any]]] = {}
    for sp in specs_copy:
        bid = _classify_spec_block(sp)
        sp["block_id"] = bid
        grouped.setdefault(bid, []).append(sp)

    # Plan each non-empty block in local coordinates [0..bw] x [0..bh]
    local_blocks: list[dict[str, Any]] = []
    block_order = sorted(
        grouped.keys(),
        key=lambda bid: (BLOCK_META.get(bid, {}).get("order", 99), bid),
    )

    for bid in block_order:
        b_specs = grouped[bid]
        if not b_specs:
            continue
        if bid == "BLOCK_POWER":
            bw, bh, b_motifs = _layout_block_power(b_specs)
        elif bid == "BLOCK_CLK_RST_BOOT":
            bw, bh, b_motifs = _layout_block_clk_rst_boot(b_specs)
        elif bid == "BLOCK_DEBUG_UART":
            bw, bh, b_motifs = _layout_block_debug_uart(b_specs)
        elif bid == "BLOCK_MCU":
            bw, bh, b_motifs = _layout_block_mcu(b_specs)
        elif bid == "BLOCK_DECOUPLING":
            bw, bh, b_motifs = _layout_block_decoupling(b_specs)
        elif bid == "BLOCK_IO_PERIPHERALS":
            bw, bh, b_motifs = _layout_block_io_peripherals(b_specs)
        else:
            bw, bh, b_motifs = _layout_generic_block(bid, b_specs)

        meta = BLOCK_META.get(
            bid,
            {
                "order": 50,
                "title": bid.replace("BLOCK_", "").replace("_", " "),
                "color": "#3B5998",
                "row": 2,
                "col": 1,
            },
        )
        raw_title = str(meta["title"])
        if bid == "BLOCK_DEBUG_UART" and not any(_norm_role(s) == "uart" for s in b_specs):
            raw_title = "3. SWD / JTAG DEBUG INTERFACE"
        full_title = f"{title_prefix.strip()} — {raw_title}" if title_prefix.strip() else raw_title
        min_title_w = _snap10(_estimate_title_visual_width(full_title) + 90.0)
        local_blocks.append(
            {
                "block_id": bid,
                "title": full_title,
                "color": str(meta["color"]),
                "row": int(meta["row"]),
                "col": int(meta["col"]),
                "width": max(_snap10(bw), min_title_w),
                "height": _snap10(bh),
                "specs": b_specs,
                "motifs": b_motifs,
            }
        )

    # Pack blocks into clean 2D rows (top row = +Y highest, subsequent rows stepped DOWNWARD in -Y)
    # with guaranteed inter-block gutters >= 260 units (>= 220 required).
    gutter_x = 260
    gutter_y = 260
    rows_map: dict[int, list[dict[str, Any]]] = {}
    for idx_b, blk in enumerate(local_blocks):
        r_key = blk["row"] if mode != "circuit_islands" else (idx_b // 2)
        rows_map.setdefault(r_key, []).append(blk)

    origin_x = 120
    cursor_top_y = 600  # Top row top-edge (+Y is UP on screen!)

    final_blocks: list[dict[str, Any]] = []
    all_motifs: list[dict[str, Any]] = []
    all_specs: list[dict[str, Any]] = []

    for r_key in sorted(rows_map.keys()):
        row_blks = sorted(rows_map[r_key], key=lambda b: (b["col"], b["block_id"]))
        row_h = max(b["height"] for b in row_blks)
        row_bot_y = _snap10(cursor_top_y - row_h)
        cursor_x = origin_x

        for blk in row_blks:
            bx0 = _snap10(cursor_x)
            by1 = _snap10(cursor_top_y)
            by0 = _snap10(by1 - blk["height"])
            bx1 = _snap10(bx0 + blk["width"])

            # Translate local component & motif coordinates into sheet coordinates
            for sp in blk["specs"]:
                sp["x"] = _snap10(bx0 + sp["x"])
                sp["y"] = _snap10(by0 + sp["y"])
                all_specs.append(sp)

            for m in blk["motifs"]:
                if "junction_y" in m:
                    m["junction_y"] = _snap10(by0 + m["junction_y"])
                all_motifs.append(m)

            final_blocks.append(
                {
                    "block_id": blk["block_id"],
                    "title": blk["title"],
                    "color": blk["color"],
                    "bbox": [bx0, by0, bx1, by1],
                    "width": bx1 - bx0,
                    "height": by1 - by0,
                    "components": [s["des"] for s in blk["specs"]],
                    "motifs": blk["motifs"],
                }
            )
            cursor_x = _snap10(bx1 + gutter_x)

        cursor_top_y = _snap10(row_bot_y - gutter_y)

    # Compute overall sheet bbox and verify minimum inter-block clearance
    if final_blocks:
        s_x0 = min(b["bbox"][0] for b in final_blocks)
        s_y0 = min(b["bbox"][1] for b in final_blocks)
        s_x1 = max(b["bbox"][2] for b in final_blocks)
        s_y1 = max(b["bbox"][3] for b in final_blocks)
    else:
        s_x0 = s_y0 = s_x1 = s_y1 = 0

    min_gutter = float("inf")
    for i in range(len(final_blocks)):
        a = final_blocks[i]["bbox"]
        for j in range(i + 1, len(final_blocks)):
            b = final_blocks[j]["bbox"]
            dx = max(0.0, max(a[0] - b[2], b[0] - a[2]))
            dy = max(0.0, max(a[1] - b[3], b[1] - a[3]))
            gap = math.hypot(dx, dy) if (dx > 0 and dy > 0) else max(dx, dy)
            min_gutter = min(min_gutter, gap)

    motif_counts: dict[str, int] = {}
    for m in all_motifs:
        k = str(m.get("kind") or "unknown")
        motif_counts[k] = motif_counts.get(k, 0) + 1

    return {
        "mode": mode,
        "title_prefix": title_prefix,
        "run_import_changes": mode != "circuit_islands",
        "gutter_x": gutter_x,
        "gutter_y": gutter_y,
        "sheet_bbox": [s_x0, s_y0, s_x1, s_y1],
        "blocks": final_blocks,
        "specs": all_specs,
        "motifs": all_motifs,
        "summary": {
            "block_count": len(final_blocks),
            "component_count": len(all_specs),
            "motif_count": len(all_motifs),
            "motif_counts": motif_counts,
            "min_inter_block_gutter": round(min_gutter, 1) if math.isfinite(min_gutter) else gutter_x,
        },
    }


# ---------------------------------------------------------------------------
# Public API 2: Headless EasyEDA Pro Framed Schematic Builder JS Generator
# ---------------------------------------------------------------------------

def generate_framed_schematic_builder_js(
    block_plan: dict[str, Any],
    page_uuid: str,
    *,
    clear_page: bool = True,
    delete_designators: list[str] | None = None,
    run_import_changes: bool | None = None,
) -> str:
    """Emit headless EasyEDA Pro JavaScript to synthesize the framed, directly-wired schematic.

    The returned JS resolves to:
      `{ ok, placedCount, placed, errors, ercPassed, ercRaw, pcbCompCount, bomRows, blockFramesCreated }`
    """
    specs = block_plan.get("specs") or []
    blocks = block_plan.get("blocks") or []
    motifs = block_plan.get("motifs") or []
    eff_run_import = (
        bool(block_plan.get("run_import_changes", True))
        if run_import_changes is None
        else bool(run_import_changes)
    )
    del_des_list = [str(d).strip().upper() for d in (delete_designators or []) if str(d).strip()]

    specs_json = json.dumps(specs, ensure_ascii=False)
    blocks_json = json.dumps(blocks, ensure_ascii=False)
    motifs_json = json.dumps(motifs, ensure_ascii=False)
    page_uuid_json = json.dumps(str(page_uuid))
    clear_page_js = "true" if clear_page else "false"
    run_import_js = "true" if eff_run_import else "false"
    force_sheet_frame_js = "true" if bool(block_plan.get("draw_sheet_frame", False)) else "false"
    del_des_json = json.dumps(del_des_list, ensure_ascii=False)

    js = f"""
const specs = {specs_json};
const blocks = {blocks_json};
const motifs = {motifs_json};
const pageUuid = {page_uuid_json};
const clearPage = {clear_page_js};
const runImportChanges = {run_import_js};
const forceSheetFrame = {force_sheet_frame_js};
const deleteDesignators = new Set({del_des_json});

await eda.dmt_EditorControl.openDocument(pageUuid);
await new Promise(r => setTimeout(r, 500));

const errors = [];
const placed = [];
const bomRows = [];
const placedSymbolBoxes = [];

// 1. Optional page cleanup (full clear or surgical designator deletion)
let hasExistingSheetFrame = false;
try {{
  const preComps = (await eda.sch_PrimitiveComponent?.getAll?.()) || [];
  for (const c of preComps) {{
    const ctype = String(c.getState_ComponentType ? c.getState_ComponentType() : '').trim().toUpperCase();
    if (ctype === 'SHEET') {{
      hasExistingSheetFrame = true;
      break;
    }}
  }}
}} catch (e) {{}}

if (clearPage) {{
  try {{
    const oldWires = (await eda.sch_PrimitiveWire?.getAllPrimitiveId?.()) || [];
    if (oldWires.length) await eda.sch_PrimitiveWire.delete(oldWires);
  }} catch (e) {{ errors.push('clearWires:' + String(e)); }}
  try {{
    const allOldComps = (await eda.sch_PrimitiveComponent?.getAll?.()) || [];
    const safeCompIds = [];
    for (const c of allOldComps) {{
      const ctype = String(c.getState_ComponentType ? c.getState_ComponentType() : '').trim().toUpperCase();
      const des = String(c.getState_Designator ? c.getState_Designator() : '').trim();
      const net = String(c.getState_Net ? c.getState_Net() : '').trim();
      if (ctype === 'SHEET') {{
        // Remove undersized default sheet frames when drawing our own adaptive engineering border
        if (blocks.length > 0) {{
          safeCompIds.push(c.getState_PrimitiveId());
          hasExistingSheetFrame = false;
        }}
        continue;
      }}
      if (!des && !net) continue;
      safeCompIds.push(c.getState_PrimitiveId());
    }}
    if (safeCompIds.length) await eda.sch_PrimitiveComponent.delete(safeCompIds);
  }} catch (e) {{ errors.push('clearComps:' + String(e)); }}
  try {{
    const oldRects = (await eda.sch_PrimitiveRectangle?.getAllPrimitiveId?.()) || [];
    if (oldRects.length) await eda.sch_PrimitiveRectangle.delete(oldRects);
  }} catch (e) {{}}
  try {{
    const oldPolys = (await eda.sch_PrimitivePolygon?.getAllPrimitiveId?.()) || [];
    if (oldPolys.length) await eda.sch_PrimitivePolygon.delete(oldPolys);
  }} catch (e) {{}}
  try {{
    const oldTexts = (await eda.sch_PrimitiveText?.getAllPrimitiveId?.()) || [];
    if (oldTexts.length) await eda.sch_PrimitiveText.delete(oldTexts);
  }} catch (e) {{}}
}} else if (deleteDesignators.size > 0) {{
  try {{
    const allComps = (await eda.sch_PrimitiveComponent?.getAll?.()) || [];
    const toDel = [];
    for (const c of allComps) {{
      const d = String(c.getState_Designator ? c.getState_Designator() : '').trim().toUpperCase();
      if (d && deleteDesignators.has(d)) toDel.push(c.getState_PrimitiveId());
    }}
    if (toDel.length) await eda.sch_PrimitiveComponent.delete(toDel);
  }} catch (e) {{ errors.push('delDes:' + String(e)); }}
}}

// 2. Batch resolve LCSC devices (plus JEDEC package carrier fallback for custom/offline MCUs)
const sysLibId = (eda.lib_LibrariesList && eda.lib_LibrariesList.getSystemLibraryUuid)
  ? await eda.lib_LibrariesList.getSystemLibraryUuid()
  : undefined;
const uniqCids = Array.from(new Set(specs.map(s => String(s.cid || '').trim().toUpperCase()).filter(Boolean)));
const devList = uniqCids.length ? ((await eda.lib_Device.getByLcscIds(uniqCids)) || []) : [];
const devByCid = {{}};
for (const d of devList) {{
  const op = d.otherProperty || {{}};
  const cid = String(d.supplierId || op['Supplier Part'] || '').trim().toUpperCase();
  if (cid && !devByCid[cid]) devByCid[cid] = d;
}}
for (const sp of specs) {{
  const rawCid = String(sp.cid || '').trim().toUpperCase();
  if (!rawCid && sp.pkg) {{
    const pkgQuery = String(sp.pkg).trim();
    const found = (await eda.lib_Device.search(pkgQuery, sysLibId, undefined, undefined, 25, 1)) || [];
    const cand = found.find(it => {{
      const op = (it && it.otherProperty) || {{}};
      const fp = String(op['Supplier Footprint'] || it.footprintName || '').toUpperCase();
      return it && it.uuid && it.symbolUuid && fp.includes(pkgQuery.toUpperCase());
    }}) || found[0];
    if (cand) {{
      const synthKey = 'SYNTH_' + sp.des;
      sp.cid = synthKey;
      devByCid[synthKey] = cand;
    }}
  }}
}}
const missing = specs.map(s => String(s.cid || '').toUpperCase()).filter(c => !c || !devByCid[c]);
if (missing.length) {{
  return {{
    ok: false,
    error: 'missing LCSC devices: ' + missing.join(','),
    placedCount: 0,
    placed: [],
    errors,
    ercPassed: false,
    ercRaw: null,
    pcbCompCount: 0,
    bomRows: [],
    blockFramesCreated: 0,
  }};
}}

// Geometry & classification helpers
const isGndNet = (n) => /^(?:GND|AGND|DGND|PGND|VSS\\w*|VSSA|RF_GND|GND_\\w+)$/i.test(String(n || '').trim());
const isPwrNet = (n) => /^(?:\\+?5V\\d*|\\+?3V3\\d*|\\+?3\\.3V|\\+?1V8|\\+?2V5|\\+?1V2|\\+?12V|VBUS[\\w+\\-.]*|VIN[\\w+\\-.]*|VOUT[\\w+\\-.]*|VDD[\\w+\\-.]*|VCC[\\w+\\-.]*|VBAT[\\w+\\-.]*|VSYS[\\w+\\-.]*|AVDD[\\w+\\-.]*|DVDD[\\w+\\-.]*)$/i.test(String(n || '').trim());
const snap10 = (v) => Math.round(Number(v) / 10) * 10;

const ptSegDist = (px, py, ax, ay, bx, by) => {{
  const vx = bx - ax, vy = by - ay;
  const wx = px - ax, wy = py - ay;
  const l2 = vx * vx + vy * vy;
  if (l2 <= 1e-6) return Math.hypot(px - ax, py - ay);
  const t = Math.max(0, Math.min(1, (wx * vx + wy * vy) / l2));
  return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
}};

// Track actual rendered geometry extents per block so dashed frames wrap cleanly with 0 overflow
const blockBounds = {{}};
const expandBlockBounds = (bid, x, y) => {{
  if (!bid || !Number.isFinite(x) || !Number.isFinite(y)) return;
  if (!blockBounds[bid]) blockBounds[bid] = [x, y, x, y];
  else {{
    blockBounds[bid][0] = Math.min(blockBounds[bid][0], x);
    blockBounds[bid][1] = Math.min(blockBounds[bid][1], y);
    blockBounds[bid][2] = Math.max(blockBounds[bid][2], x);
    blockBounds[bid][3] = Math.max(blockBounds[bid][3], y);
  }}
}};

const safeWire = async (coords, netName, blockId) => {{
  if (!Array.isArray(coords) || coords.length < 4) return null;
  // Filter degenerate zero-length single segment
  if (coords.length === 4 && Math.hypot(coords[2] - coords[0], coords[3] - coords[1]) < 0.2) return null;
  try {{
    const w = await eda.sch_PrimitiveWire.create(coords, netName || undefined);
    for (let i = 0; i + 1 < coords.length; i += 2) expandBlockBounds(blockId, coords[i], coords[i + 1]);
    return w;
  }} catch (e) {{
    errors.push('wire(' + String(netName) + '): ' + String(e));
    return null;
  }}
}};

const safeOrthWire = async (ax, ay, bx, by, netName, blockId, horizFirst = true) => {{
  if (Math.hypot(bx - ax, by - ay) < 0.25) return null;
  if (Math.abs(ax - bx) < 0.25 || Math.abs(ay - by) < 0.25) {{
    return await safeWire([ax, ay, bx, by], netName, blockId);
  }}
  const mx = horizFirst ? bx : ax;
  const my = horizFirst ? ay : by;
  try {{
    const w = await eda.sch_PrimitiveWire.create([[ax, ay, mx, my], [mx, my, bx, by]], netName || undefined);
    expandBlockBounds(blockId, ax, ay);
    expandBlockBounds(blockId, mx, my);
    expandBlockBounds(blockId, bx, by);
    return w;
  }} catch (e) {{
    // Fallback: two connected single segments — assign netName only ONCE (prefer horizontal segment)
    const firstNet = horizFirst ? netName : undefined;
    const secondNet = horizFirst ? undefined : netName;
    await safeWire([ax, ay, mx, my], firstNet, blockId);
    return await safeWire([mx, my, bx, by], secondNet, blockId);
  }}
}};

const safeNetFlag = async (kind, netName, x, y, blockId) => {{
  try {{
    const f = await eda.sch_PrimitiveComponent.createNetFlag(kind, netName, x, y, 0, false);
    expandBlockBounds(blockId, x - 20, y - (kind === 'Ground' ? 30 : 10));
    expandBlockBounds(blockId, x + 20, y + (kind === 'Power' ? 30 : 10));
    return f;
  }} catch (e) {{
    errors.push('flag(' + kind + ',' + netName + '): ' + String(e));
    return null;
  }}
}};

const readPins = async (pid) => {{
  const pins = (await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(pid)) || [];
  return pins.map(p => ({{
    pin: p,
    num: String(p.getState_PinNumber ? p.getState_PinNumber() : '').trim(),
    name: String(p.getState_PinName ? p.getState_PinName() : '').trim(),
    x: Number(p.getState_X ? p.getState_X() : NaN),
    y: Number(p.getState_Y ? p.getState_Y() : NaN),
  }})).filter(pt => Number.isFinite(pt.x) && Number.isFinite(pt.y));
}};

const getPinNet = (sp, pnum) => {{
  const nets = sp.nets || {{}};
  return nets[pnum] || nets[String(pnum).toUpperCase()] || nets[String(pnum).toLowerCase()] || '';
}};

// Self-correcting orientation helper for 2-pin passives/diodes/switches:
// Guarantees desired axis ('V' or 'H') AND guarantees the target net sits on the positive side (+Y for V, +X for H)!
const orientTwoPin = async (pid, sp, wantAxis, posSideNet) => {{
  const compObj = (eda.sch_PrimitiveComponent.get) ? (await eda.sch_PrimitiveComponent.get(pid)) : null;
  let curRot = ((compObj && compObj.getState_Rotation) ? Number(compObj.getState_Rotation()) : Number(sp.rot || 0)) % 360;
  if (!Number.isFinite(curRot)) curRot = 0;
  let pts = await readPins(pid);
  if (pts.length !== 2) return pts;

  const isAxisWrong = (ps) => {{
    const dx = Math.abs(ps[0].x - ps[1].x);
    const dy = Math.abs(ps[0].y - ps[1].y);
    return (wantAxis === 'V' && dy < dx) || (wantAxis === 'H' && dx < dy);
  }};
  const isSideWrong = (ps) => {{
    if (!posSideNet) return false;
    const pPos = ps.find(pt => String(getPinNet(sp, pt.num)).toUpperCase() === String(posSideNet).toUpperCase());
    const pNeg = ps.find(pt => pt !== pPos);
    if (!pPos || !pNeg) return false;
    return (wantAxis === 'V') ? (pPos.y < pNeg.y) : (pPos.x < pNeg.x);
  }};

  if (isAxisWrong(pts) || isSideWrong(pts)) {{
    const candidates = [(curRot + 180) % 360, (curRot + 90) % 360, (curRot + 270) % 360, 0, 90, 180, 270];
    const tried = new Set([curRot]);
    for (const rCand of candidates) {{
      if (tried.has(rCand)) continue;
      tried.add(rCand);
      await eda.sch_PrimitiveComponent.modify(pid, {{ rotation: rCand }});
      pts = await readPins(pid);
      if (!isAxisWrong(pts) && !isSideWrong(pts)) break;
    }}
  }}
  return pts;
}};

// 3. Place ALL components first (expanding multi-part .1/.2/.3 MCU sub-units cleanly)
const compMap = {{}}; // des -> {{ sp, units: [{{ pid, subX, subY, pins }}], wiredPins: Set }}
const specByDes = {{}};
for (const sp of specs) specByDes[sp.des] = sp;

for (const sp of specs) {{
  const dev = devByCid[String(sp.cid).toUpperCase()];
  const op = dev.otherProperty || {{}};
  const isSynth = String(sp.cid).startsWith('SYNTH_');
  const requiredPinNums = new Set(Object.keys(sp.nets || {{}}).map(k => String(k).trim().toUpperCase()).filter(Boolean));
  const seenPinNums = new Set();
  let subPartList = [undefined];
  const units = [];
  let totalPins = 0;

  for (let subIdx = 0; subIdx < subPartList.length; subIdx++) {{
    if (subIdx > 0 && requiredPinNums.size === 0) break;
    const subPartArg = subPartList[subIdx];
    let subX = (subIdx === 0) ? Number(sp.x) : (Number(sp.x) + 600);
    let subY = (subIdx <= 1) ? Number(sp.y) : (Number(sp.y) - (subIdx - 1) * 340);
    if (subIdx > 0) {{
      for (let shiftTry = 0; shiftTry < 8; shiftTry++) {{
        const hit = placedSymbolBoxes.some(b =>
          subX + 220 > b[0] && subX - 220 < b[2] && subY + 160 > b[1] && subY - 160 < b[3]
        );
        if (!hit) break;
        subY -= 300;
      }}
    }}
    let comp = null;
    try {{
      comp = await eda.sch_PrimitiveComponent.create(
        {{ uuid: dev.uuid, libraryUuid: dev.libraryUuid || sysLibId }},
        subX, subY, subPartArg, Number(sp.rot || 0), false, true, true
      );
    }} catch (ce) {{
      if (subIdx === 0) errors.push('create(' + sp.des + '): ' + String(ce));
      comp = null;
    }}
    if (!comp) {{
      if (subIdx === 0) errors.push('create failed: ' + sp.des);
      break;
    }}
    const pid = comp.getState_PrimitiveId();
    const stSub = (comp.getState_SubPartName && comp.getState_SubPartName()) ? String(comp.getState_SubPartName()) : '';
    if (subIdx > 0 && (!stSub || stSub !== subPartArg)) {{
      await eda.sch_PrimitiveComponent.delete([pid]);
      break;
    }}
    const allPinCoords = await readPins(pid);
    let newPinsFound = 0;
    for (const pt of allPinCoords) {{
      const pu = pt.num.toUpperCase();
      if (pu && !seenPinNums.has(pu)) {{
        seenPinNums.add(pu);
        newPinsFound += 1;
      }}
      requiredPinNums.delete(pu);
    }}
    if (subIdx > 0 && newPinsFound === 0) {{
      await eda.sch_PrimitiveComponent.delete([pid]);
      break;
    }}

    totalPins += allPinCoords.length;
    const modPatch = {{ designator: sp.des }};
    if (isSynth && sp.mpn) {{
      modPatch.otherProperty = Object.assign({{}}, op, {{ 'Manufacturer Part': String(sp.mpn), 'Value': String(sp.mpn) }});
    }}
    await eda.sch_PrimitiveComponent.modify(pid, modPatch);

    if (subIdx === 0 && (sp.role === 'mcu' || sp.role === 'ic') && stSub.endsWith('.1') && requiredPinNums.size > 0) {{
      const basePrefix = stSub.slice(0, -2);
      for (let k = 2; k <= 8; k++) subPartList.push(basePrefix + '.' + k);
    }}

    if (allPinCoords.length) {{
      const pxs = allPinCoords.map(p => p.x);
      const pys = allPinCoords.map(p => p.y);
      const b0 = Math.min(...pxs), b1 = Math.min(...pys), b2 = Math.max(...pxs), b3 = Math.max(...pys);
      placedSymbolBoxes.push([b0 - 110, b1 - 95, b2 + 110, b3 + 95]);
      expandBlockBounds(sp.block_id, b0 - 30, b1 - 30);
      expandBlockBounds(sp.block_id, b2 + 30, b3 + 30);
    }} else {{
      expandBlockBounds(sp.block_id, subX - 40, subY - 40);
      expandBlockBounds(sp.block_id, subX + 40, subY + 40);
    }}
    units.push({{ pid, subX, subY, pins: allPinCoords }});
  }}

  if (units.length) {{
    compMap[sp.des] = {{ sp, units, wiredPins: new Set(), ncCount: 0, totalPins, unmapped: [] }};
    bomRows.push({{
      designator: sp.des,
      lcsc_id: isSynth ? 'CUSTOM_JEDEC' : String(sp.cid).toUpperCase(),
      mpn: String((isSynth && sp.mpn) ? sp.mpn : (op['Manufacturer Part'] || dev.name || '')),
      footprint: String(op['Supplier Footprint'] || dev.footprintName || sp.pkg || ''),
      value: String(sp.value || (isSynth && sp.mpn) || op['Capacitance'] || op['Resistance'] || op['Value'] || op['Manufacturer Part'] || dev.name || ''),
      part_class: String(op['JLCPCB Part Class'] || 'Extended Part'),
    }});
  }}
}}

// Helper: mark a specific pin as wired
const markWired = (des, pid, pnum) => {{
  const rec = compMap[des];
  if (rec) rec.wiredPins.add(pid + ':' + String(pnum).toUpperCase());
}};
const isPinWired = (des, pid, pnum) => {{
  const rec = compMap[des];
  return rec ? rec.wiredPins.has(pid + ':' + String(pnum).toUpperCase()) : false;
}};

// 4. Execute Structured Direct-Wiring Motifs BEFORE generic IC bus fanout!
//    (So direct bank -> LDO, LED -> R, X1 -> C_L1/C_L2, and RC reset/boot nets are directly wired with ZERO floating islands!)

for (const m of motifs) {{
  const bid = m.block_id || '';

  // --- MOTIF A: Parallel Vertical Shunt Bank (Decoupling, LDO Input/Output, UART Caps, VCAP) ---
  if (m.kind === 'parallel_shunt_bank') {{
    const railNet = String(m.rail_net || '');
    const gndNet = String(m.gnd_net || 'GND');
    const topPins = [];
    const botPins = [];

    for (const des of (m.components || [])) {{
      const rec = compMap[des];
      if (!rec || !rec.units.length) continue;
      const u = rec.units[0];
      const pts = await orientTwoPin(u.pid, rec.sp, 'V', railNet);
      u.pins = pts;
      const pTop = pts.find(pt => String(getPinNet(rec.sp, pt.num)).toUpperCase() === railNet.toUpperCase()) || pts[0];
      const pBot = pts.find(pt => pt !== pTop) || pts[1];
      if (pTop && pBot) {{
        topPins.push({{ des, pid: u.pid, pt: pTop }});
        botPins.push({{ des, pid: u.pid, pt: pBot }});
        markWired(des, u.pid, pTop.num);
        markWired(des, u.pid, pBot.num);
      }}
    }}

    if (topPins.length && botPins.length) {{
      topPins.sort((a, b) => a.pt.x - b.pt.x);
      botPins.sort((a, b) => a.pt.x - b.pt.x);
      const yTopBus = Math.ceil((Math.max(...topPins.map(t => t.pt.y)) + 30) / 10) * 10;
      const yBotBus = Math.floor((Math.min(...botPins.map(b => b.pt.y)) - 30) / 10) * 10;

      // Vertical risers from each cap to shared rails (undefined netName: Power/Ground flags or single signal exit label assign the net!)
      for (const t of topPins) await safeWire([t.pt.x, t.pt.y, t.pt.x, yTopBus], undefined, bid);
      for (const b of botPins) await safeWire([b.pt.x, b.pt.y, b.pt.x, yBotBus], undefined, bid);

      // Shared top horizontal rail + Power flag (or single clean horizontal signal stub for VCAP)
      const xTop0 = topPins[0].pt.x, xTop1 = topPins[topPins.length - 1].pt.x;
      if (topPins.length > 1) await safeWire([xTop0, yTopBus, xTop1, yTopBus], undefined, bid);
      const midTopX = topPins[Math.floor(topPins.length / 2)].pt.x;

      if (m.attach_power_flag || isPwrNet(railNet)) {{
        await safeWire([midTopX, yTopBus, midTopX, yTopBus + 30], undefined, bid);
        await safeNetFlag('Power', railNet, midTopX, yTopBus + 30, bid);
      }} else {{
        const stubEx = snap10(xTop1 + Math.max(80, railNet.length * 7 + 30));
        await safeWire([xTop1, yTopBus, stubEx, yTopBus], railNet, bid);
      }}

      // Shared bottom horizontal GND rail + downward Ground flag (undefined netName prevents duplicate GND text)
      const xBot0 = botPins[0].pt.x, xBot1 = botPins[botPins.length - 1].pt.x;
      if (botPins.length > 1) await safeWire([xBot0, yBotBus, xBot1, yBotBus], undefined, bid);
      const midBotX = botPins[Math.floor(botPins.length / 2)].pt.x;
      await safeWire([midBotX, yBotBus, midBotX, yBotBus - 30], undefined, bid);
      await safeNetFlag('Ground', gndNet, midBotX, yBotBus - 30, bid);

      // Direct rail tie into adjacent Regulator VIN / VOUT pin(s) if specified!
      // Wires ALL same-net regulator pins (e.g. AMS1117 Pin 2 VOUT + Pin 4 VOUT) cleanly without colliding with +5V/GND!
      if (m.direct_target_des && compMap[m.direct_target_des]) {{
        const regRec = compMap[m.direct_target_des];
        const regUnit = regRec.units[0];
        if (regUnit) {{
          const matchingRegPins = regUnit.pins.filter(pt =>
            String(getPinNet(regRec.sp, pt.num)).toUpperCase() === railNet.toUpperCase() && !isPinWired(m.direct_target_des, regUnit.pid, pt.num)
          );
          if (matchingRegPins.length) {{
            const isLeft = (m.direct_target_side === 'left');
            const bankEdgeX = isLeft ? xTop1 : xTop0;
            const regXs = regUnit.pins.map(p => p.x);
            const regYs = regUnit.pins.map(p => p.y);
            const regCx = 0.5 * (Math.min(...regXs) + Math.max(...regXs));
            const regMinY = Math.min(...regYs), regMaxY = Math.max(...regYs);
            matchingRegPins.sort((a, b) => Math.hypot(a.x - bankEdgeX, a.y - yTopBus) - Math.hypot(b.x - bankEdgeX, b.y - yTopBus));
            const rp0 = matchingRegPins[0];
            const stepX = snap10(0.5 * (bankEdgeX + rp0.x));
            await safeWire([bankEdgeX, yTopBus, stepX, yTopBus], undefined, bid);
            let minStepY = Math.min(yTopBus, rp0.y);
            let maxStepY = Math.max(yTopBus, rp0.y);
            await safeWire([stepX, rp0.y, rp0.x, rp0.y], undefined, bid);
            markWired(m.direct_target_des, regUnit.pid, rp0.num);

            for (const rpExtra of matchingRegPins.slice(1)) {{
              if (Math.abs(rpExtra.x - rp0.x) < 12) {{
                // Sibling output pin on the SAME side of the regulator: tap straight into stepX trunk
                await safeWire([stepX, rpExtra.y, rpExtra.x, rpExtra.y], undefined, bid);
                minStepY = Math.min(minStepY, rpExtra.y);
                maxStepY = Math.max(maxStepY, rpExtra.y);
              }} else {{
                // Opposite-side same-net output pin (e.g. AMS1117 left VOUT pin -> right output bus):
                // Route cleanly OVER or UNDER the regulator body into stepX, clear of left +5V / GND pins!
                const sameSideOther = regUnit.pins.filter(op => op !== rpExtra && Math.abs(op.x - rpExtra.x) < 12);
                const hasAbove = sameSideOther.some(op => op.y > rpExtra.y + 1);
                const hasBelow = sameSideOther.some(op => op.y < rpExtra.y - 1);
                const sideSign = (rpExtra.x <= regCx) ? -1 : 1;
                const xTap = snap10(rpExtra.x + sideSign * 20);
                let yRoute;
                if (!hasAbove) {{
                  yRoute = Math.max(yTopBus, Math.ceil((regMaxY + 40) / 10) * 10);
                }} else if (!hasBelow) {{
                  yRoute = Math.floor((regMinY - 40) / 10) * 10;
                }} else {{
                  yRoute = Math.floor((regMinY - 50) / 10) * 10;
                }}
                await safeWire([rpExtra.x, rpExtra.y, xTap, rpExtra.y], undefined, bid);
                await safeWire([xTap, rpExtra.y, xTap, yRoute], undefined, bid);
                await safeWire([xTap, yRoute, stepX, yRoute], undefined, bid);
                minStepY = Math.min(minStepY, yRoute);
                maxStepY = Math.max(maxStepY, yRoute);
              }}
              markWired(m.direct_target_des, regUnit.pid, rpExtra.num);
            }}
            if (maxStepY - minStepY > 0.25) {{
              await safeWire([stepX, minStepY, stepX, maxStepY], undefined, bid);
            }}
          }}
        }}
      }}
    }}
  }}

  // --- MOTIF A2: USB CC Pull-Down Resistors ---
  else if (m.kind === 'usb_cc_pulldown') {{
    const gndNet = String(m.gnd_net || 'GND');
    const botPins = [];
    for (const des of (m.components || [])) {{
      const rec = compMap[des];
      if (!rec || !rec.units.length) continue;
      const u = rec.units[0];
      const ccNet = Object.values(rec.sp.nets || {{}}).find(n => !isGndNet(n)) || '';
      const pts = await orientTwoPin(u.pid, rec.sp, 'V', ccNet);
      u.pins = pts;
      const pTop = pts.find(pt => String(getPinNet(rec.sp, pt.num)).toUpperCase() === String(ccNet).toUpperCase()) || pts[0];
      const pBot = pts.find(pt => pt !== pTop) || pts[1];
      if (pTop && pBot) {{
        const yTop = Math.ceil((pTop.y + 30) / 10) * 10;
        await safeWire([pTop.x, pTop.y, pTop.x, yTop], undefined, bid);
        await safeWire([pTop.x, yTop, snap10(pTop.x + 80), yTop], ccNet, bid);
        botPins.push({{ des, pid: u.pid, pt: pBot }});
        markWired(des, u.pid, pTop.num);
        markWired(des, u.pid, pBot.num);
      }}
    }}
    if (botPins.length) {{
      botPins.sort((a, b) => a.pt.x - b.pt.x);
      const yBotBus = Math.floor((Math.min(...botPins.map(b => b.pt.y)) - 30) / 10) * 10;
      for (const b of botPins) await safeWire([b.pt.x, b.pt.y, b.pt.x, yBotBus], undefined, bid);
      if (botPins.length > 1) await safeWire([botPins[0].pt.x, yBotBus, botPins[botPins.length - 1].pt.x, yBotBus], undefined, bid);
      const midX = botPins[Math.floor(botPins.length / 2)].pt.x;
      await safeWire([midX, yBotBus, midX, yBotBus - 30], undefined, bid);
      await safeNetFlag('Ground', gndNet, midX, yBotBus - 30, bid);
    }}
  }}

  // --- MOTIF B: Crystal Pi-Load Topology (X1 + C_L1 + C_L2) ---
  else if (m.kind === 'crystal_pi_load') {{
    const xRec = compMap[m.xtal_des];
    const gndPts = [];
    if (xRec && xRec.units.length) {{
      const xu = xRec.units[0];
      const xPins = xu.pins;
      for (const ce of (m.caps || [])) {{
        const cRec = compMap[ce.des];
        if (!cRec || !cRec.units.length) continue;
        const cu = cRec.units[0];
        const sigNet = String(ce.sig_net || '');
        const gndNet = String(ce.gnd_net || 'GND');
        const cPts = await orientTwoPin(cu.pid, cRec.sp, 'V', sigNet);
        cu.pins = cPts;
        const pTop = cPts.find(pt => String(getPinNet(cRec.sp, pt.num)).toUpperCase() === sigNet.toUpperCase()) || cPts[0];
        const pBot = cPts.find(pt => pt !== pTop) || cPts[1];
        if (pTop && pBot) {{
          // Directly wire matching X1 signal pin to cap top pin + EXACTLY ONE outward labeled horizontal stub
          const xp = xPins.find(pt => String(getPinNet(xRec.sp, pt.num)).toUpperCase() === sigNet.toUpperCase() && !isPinWired(m.xtal_des, xu.pid, pt.num));
          const yNode = Math.ceil((pTop.y + 30) / 10) * 10;
          await safeWire([pTop.x, pTop.y, pTop.x, yNode], undefined, bid);
          if (xp) {{
            await safeOrthWire(xp.x, xp.y, pTop.x, yNode, undefined, bid, true);
            markWired(m.xtal_des, xu.pid, xp.num);
          }}
          const dirX = (ce.side === 'left') ? -1 : 1;
          const stubEx = snap10(pTop.x + dirX * Math.max(80, sigNet.length * 7 + 30));
          await safeWire([pTop.x, yNode, stubEx, yNode], sigNet, bid);
          markWired(ce.des, cu.pid, pTop.num);
          markWired(ce.des, cu.pid, pBot.num);
          gndPts.push({{ pt: pBot, net: gndNet }});
        }}
      }}
      // Tie X1 case GND pins cleanly without EVER crossing lower/upper sibling pins in the same column (4-pin SMD crystals!)
      const maxXtalY = Math.max(...xPins.map(p => p.y));
      const midXtalX = 0.5 * (Math.min(...xPins.map(p => p.x)) + Math.max(...xPins.map(p => p.x)));
      for (const xp of xPins) {{
        if (isPinWired(m.xtal_des, xu.pid, xp.num)) continue;
        const xNet = getPinNet(xRec.sp, xp.num);
        if (isGndNet(xNet)) {{
          const hasPinBelowSameCol = xPins.some(op => op !== xp && Math.abs(op.x - xp.x) < 12 && op.y < xp.y - 2);
          if (!hasPinBelowSameCol) {{
            const yDrop = Math.floor((xp.y - 30) / 10) * 10;
            await safeWire([xp.x, xp.y, xp.x, yDrop], undefined, bid);
            await safeNetFlag('Ground', xNet, xp.x, yDrop, bid);
          }} else {{
            // Upper-row GND pin on 4-pin SMD crystal: step UP over crystal top, jog outward, then drop 15 units downward (-Y) to Ground flag!
            const yOver = Math.ceil((maxXtalY + 35) / 10) * 10;
            const outDir = (xp.x <= midXtalX) ? -1 : 1;
            const xGnd = snap10(xp.x + outDir * 45);
            const yFlag = yOver - 15;
            await safeWire([xp.x, xp.y, xp.x, yOver], undefined, bid);
            await safeWire([xp.x, yOver, xGnd, yOver], undefined, bid);
            await safeWire([xGnd, yOver, xGnd, yFlag], undefined, bid);
            await safeNetFlag('Ground', xNet, xGnd, yFlag, bid);
          }}
          markWired(m.xtal_des, xu.pid, xp.num);
        }}
      }}
    }}
    if (gndPts.length) {{
      gndPts.sort((a, b) => a.pt.x - b.pt.x);
      const yBot = Math.floor((Math.min(...gndPts.map(g => g.pt.y)) - 30) / 10) * 10;
      for (const g of gndPts) await safeWire([g.pt.x, g.pt.y, g.pt.x, yBot], undefined, bid);
      if (gndPts.length > 1) await safeWire([gndPts[0].pt.x, yBot, gndPts[gndPts.length - 1].pt.x, yBot], undefined, bid);
      const mx = gndPts[Math.floor(gndPts.length / 2)].pt.x;
      await safeWire([mx, yBot, mx, yBot - 30], undefined, bid);
      await safeNetFlag('Ground', gndPts[0].net, mx, yBot - 30, bid);
    }}
  }}

  // --- MOTIF C: RC Reset & Boot Button Circuit (R_pull + SW + optional C_rc) ---
  else if (m.kind === 'rc_reset_boot') {{
    const nodeNet = String(m.node_net || '');
    const yJunc = snap10(m.junction_y || 0);
    const nodeXs = [];
    const botGndPts = [];

    const wireVertMember = async (des, fallbackRailNet) => {{
      const rec = compMap[des];
      if (!rec || !rec.units.length) return;
      const u = rec.units[0];
      // Strict net verification: component MUST genuinely declare a pin on `nodeNet` (NEVER coerce foreign-net pins!)
      const spNets = Object.values(rec.sp.nets || {{}}).map(v => String(v || '').trim()).filter(Boolean);
      const hasTrueNodeNet = spNets.some(n => n.toUpperCase() === nodeNet.toUpperCase());
      if (!hasTrueNodeNet) {{
        errors.push('rc_reset_boot_net_mismatch(' + des + ',' + nodeNet + ')');
        return;
      }}
      const actualRailNet = spNets.find(n => n.toUpperCase() !== nodeNet.toUpperCase()) || fallbackRailNet;
      const compAboveJunc = (Number(rec.sp.y || 0) >= yJunc);
      // Want `actualRailNet` on the outer side away from `yJunc` (+Y if compAboveJunc, -Y if compBelowJunc)
      let pts = await orientTwoPin(u.pid, rec.sp, 'V', compAboveJunc ? actualRailNet : nodeNet);
      let pNode = pts.find(pt => String(getPinNet(rec.sp, pt.num)).toUpperCase() === nodeNet.toUpperCase());
      if (!pNode) {{
        errors.push('rc_reset_boot_missing_pin(' + des + ',' + nodeNet + ')');
        return;
      }}
      let pRail = pts.find(pt => pt !== pNode && String(getPinNet(rec.sp, pt.num)).toUpperCase() === String(actualRailNet).toUpperCase())
        || (pts.length === 2 ? pts.find(pt => pt !== pNode) : null);
      if (!pRail) return;

      // Hard geometric check: `pNode` MUST be closer to `yJunc` than `pRail` so wires never cross through the component body!
      if (Math.abs(pNode.y - yJunc) > Math.abs(pRail.y - yJunc) + 0.5) {{
        const curR = Number((await eda.sch_PrimitiveComponent.get(u.pid))?.getState_Rotation?.() || rec.sp.rot || 90);
        await eda.sch_PrimitiveComponent.modify(u.pid, {{ rotation: (curR + 180) % 360 }});
        pts = await readPins(u.pid);
        pNode = pts.find(pt => String(getPinNet(rec.sp, pt.num)).toUpperCase() === nodeNet.toUpperCase());
        if (!pNode) return;
        pRail = pts.find(pt => pt !== pNode && String(getPinNet(rec.sp, pt.num)).toUpperCase() === String(actualRailNet).toUpperCase())
          || (pts.length === 2 ? pts.find(pt => pt !== pNode) : null);
        if (!pRail) return;
      }}
      u.pins = pts;

      // Vertical riser to junction bus passes undefined (single left horizontal exit stub assigns nodeNet once!)
      await safeWire([pNode.x, pNode.y, pNode.x, yJunc], undefined, bid);
      nodeXs.push(pNode.x);
      markWired(des, u.pid, pNode.num);

      const outUp = (pRail.y >= pNode.y);
      if (isGndNet(actualRailNet)) {{
        if (!outUp) {{
          botGndPts.push({{ pt: pRail, net: actualRailNet }});
        }} else {{
          const yOut = Math.ceil((pRail.y + 20) / 10) * 10;
          const xSide = snap10(pRail.x + 40);
          await safeWire([pRail.x, pRail.y, pRail.x, yOut], undefined, bid);
          await safeWire([pRail.x, yOut, xSide, yOut], undefined, bid);
          await safeNetFlag('Ground', actualRailNet, xSide, yOut, bid);
        }}
      }} else if (isPwrNet(actualRailNet)) {{
        if (outUp) {{
          const yUp = Math.ceil((pRail.y + 30) / 10) * 10;
          await safeWire([pRail.x, pRail.y, pRail.x, yUp], undefined, bid);
          await safeNetFlag('Power', actualRailNet, pRail.x, yUp, bid);
        }} else {{
          const yDn = Math.floor((pRail.y - 20) / 10) * 10;
          const xSide = snap10(pRail.x + 40);
          await safeWire([pRail.x, pRail.y, pRail.x, yDn], undefined, bid);
          await safeWire([pRail.x, yDn, xSide, yDn], undefined, bid);
          await safeNetFlag('Power', actualRailNet, xSide, yDn, bid);
        }}
      }} else if (actualRailNet) {{
        const yOut = outUp ? Math.ceil((pRail.y + 30) / 10) * 10 : Math.floor((pRail.y - 30) / 10) * 10;
        await safeWire([pRail.x, pRail.y, pRail.x, yOut], undefined, bid);
        await safeWire([pRail.x, yOut, snap10(pRail.x + 80), yOut], actualRailNet, bid);
      }}
      markWired(des, u.pid, pRail.num);
    }};

    if (m.res_des) await wireVertMember(m.res_des, String(m.res_rail || '3V3'));
    if (m.sw_des) await wireVertMember(m.sw_des, String(m.sw_rail || 'GND'));
    if (m.cap_des) await wireVertMember(m.cap_des, String(m.cap_rail || 'GND'));

    if (nodeXs.length) {{
      nodeXs.sort((a, b) => a - b);
      const xMin = nodeXs[0], xMax = nodeXs[nodeXs.length - 1];
      const stubLeft = snap10(xMin - Math.max(80, nodeNet.length * 7 + 30));
      // Assign nodeNet ONLY on the unobstructed left horizontal signal exit stub (0 overlap with vertical risers!)
      await safeWire([stubLeft, yJunc, xMin, yJunc], nodeNet, bid);
      if (xMax > xMin + 0.25) {{
        await safeWire([xMin, yJunc, xMax, yJunc], undefined, bid);
      }}
    }}
    if (botGndPts.length) {{
      botGndPts.sort((a, b) => a.pt.x - b.pt.x);
      const yBot = Math.floor((Math.min(...botGndPts.map(g => g.pt.y)) - 30) / 10) * 10;
      for (const g of botGndPts) await safeWire([g.pt.x, g.pt.y, g.pt.x, yBot], undefined, bid);
      if (botGndPts.length > 1) await safeWire([botGndPts[0].pt.x, yBot, botGndPts[botGndPts.length - 1].pt.x, yBot], undefined, bid);
      const mx = botGndPts[Math.floor(botGndPts.length / 2)].pt.x;
      await safeWire([mx, yBot, mx, yBot - 30], undefined, bid);
      await safeNetFlag('Ground', botGndPts[0].net, mx, yBot - 30, bid);
    }}
  }}

  // --- MOTIF D: Series LED + Limiting Resistor Direct Chain (ZERO floating LED1_K islands!) ---
  else if (m.kind === 'series_led_resistor') {{
    const ledRec = compMap[m.led_des];
    const resRec = compMap[m.res_des];
    const midNet = String(m.mid_net || '');
    const leftNet = String(m.left_net || '3V3');
    const rightNet = String(m.right_net || 'GND');

    if (ledRec && ledRec.units.length && resRec && resRec.units.length) {{
      const lu = ledRec.units[0], ru = resRec.units[0];
      // Orient LED so midNet (cathode) faces RIGHT (+X), and Resistor so rightNet faces RIGHT (+X) & midNet faces LEFT!
      const lPts = await orientTwoPin(lu.pid, ledRec.sp, 'H', midNet);
      const rPts = await orientTwoPin(ru.pid, resRec.sp, 'H', rightNet);
      lu.pins = lPts;
      ru.pins = rPts;

      const lMid = lPts.find(pt => String(getPinNet(ledRec.sp, pt.num)).toUpperCase() === midNet.toUpperCase()) || lPts[1];
      const lExt = lPts.find(pt => pt !== lMid) || lPts[0];
      const rMid = rPts.find(pt => String(getPinNet(resRec.sp, pt.num)).toUpperCase() === midNet.toUpperCase()) || rPts[0];
      const rExt = rPts.find(pt => pt !== rMid) || rPts[1];

      if (lMid && rMid) {{
        await safeOrthWire(lMid.x, lMid.y, rMid.x, rMid.y, midNet, bid, true);
        markWired(m.led_des, lu.pid, lMid.num);
        markWired(m.res_des, ru.pid, rMid.num);
      }}
      if (lExt) {{
        const lx = snap10(lExt.x - 30);
        if (isPwrNet(leftNet)) {{
          await safeOrthWire(lExt.x, lExt.y, lx, snap10(lExt.y + 30), undefined, bid, true);
          await safeNetFlag('Power', leftNet, lx, snap10(lExt.y + 30), bid);
        }} else if (isGndNet(leftNet)) {{
          await safeOrthWire(lExt.x, lExt.y, lx, snap10(lExt.y - 30), undefined, bid, true);
          await safeNetFlag('Ground', leftNet, lx, snap10(lExt.y - 30), bid);
        }} else {{
          await safeWire([lExt.x, lExt.y, snap10(lExt.x - 90), lExt.y], leftNet, bid);
        }}
        markWired(m.led_des, lu.pid, lExt.num);
      }}
      if (rExt) {{
        const rx = snap10(rExt.x + 30);
        if (isGndNet(rightNet)) {{
          await safeOrthWire(rExt.x, rExt.y, rx, snap10(rExt.y - 30), undefined, bid, true);
          await safeNetFlag('Ground', rightNet, rx, snap10(rExt.y - 30), bid);
        }} else if (isPwrNet(rightNet)) {{
          await safeOrthWire(rExt.x, rExt.y, rx, snap10(rExt.y + 30), undefined, bid, true);
          await safeNetFlag('Power', rightNet, rx, snap10(rExt.y + 30), bid);
        }} else {{
          const ex = snap10(rExt.x + Math.max(90, rightNet.length * 7 + 30));
          await safeWire([rExt.x, rExt.y, ex, rExt.y], rightNet, bid);
        }}
        markWired(m.res_des, ru.pid, rExt.num);
      }}
    }}
  }}
}}

// 5. Generic Staggered Bus Fanout + Grouped Power/Ground Flag Trunks for ALL remaining unwired pins
//    (Covers MCU .1/.2/.3, Headers H1/H2/H3, USB1, LDO remaining pins, UART U3, and any fallback pins)
for (const sp of specs) {{
  const rec = compMap[sp.des];
  if (!rec) continue;
  const bid = sp.block_id || '';
  const ncSet = new Set((sp.nc || []).map(x => String(x).toUpperCase()));

  for (const u of rec.units) {{
    const allPinCoords = u.pins;
    if (!allPinCoords.length) continue;
    const pxs = allPinCoords.map(p => p.x);
    const pys = allPinCoords.map(p => p.y);
    const minX = Math.min(...pxs), maxX = Math.max(...pxs);
    const minY = Math.min(...pys), maxY = Math.max(...pys);
    const cx = 0.5 * (minX + maxX), cy = 0.5 * (minY + maxY);
    const spanX = maxX - minX, spanY = maxY - minY;

    const plannedPins = [];
    for (const pt of allPinCoords) {{
      if (isPinWired(sp.des, u.pid, pt.num)) continue;
      const netName = String(getPinNet(sp, pt.num) || '').trim();
      if (!netName) {{
        if (pt.pin.setState_NoConnected) {{
          pt.pin.setState_NoConnected(true);
          await pt.pin.done();
          if (ncSet.has(pt.num.toUpperCase())) rec.ncCount += 1;
        }}
        if (!ncSet.has(pt.num.toUpperCase())) rec.unmapped.push(pt.num);
        continue;
      }}
      let prefUx = 0, prefUy = 0;
      if (spanX < 1.5 && spanY >= 1.5) {{
        prefUx = (pt.x <= u.subX + 1.0) ? -1 : 1;
      }} else if (spanY < 1.5 && spanX >= 1.5) {{
        prefUx = (pt.x < cx) ? -1 : 1;
      }} else {{
        const dLeft = Math.abs(pt.x - minX), dRight = Math.abs(maxX - pt.x);
        const dBot = Math.abs(pt.y - minY), dTop = Math.abs(maxY - pt.y);
        const mEdge = Math.min(dLeft, dRight, dBot, dTop);
        if (mEdge === dLeft) prefUx = -1;
        else if (mEdge === dRight) prefUx = 1;
        else if (mEdge === dBot) prefUy = -1;
        else prefUy = 1;
      }}
      plannedPins.push({{ pnum: pt.num, px: pt.x, py: pt.y, netName, prefUx, prefUy }});
    }}

    // Only group Power/Ground pins onto a shared perpendicular trunk on an edge when EVERY wired pin on that edge
    // belongs to that exact same power/ground net (e.g. `U1.2` left 3V3 bank & right GND bank)!
    // On mixed-net edges (headers H1/H2/H3, USB1, LDO U2, UART U3), perpendicular trunks would slice across neighbor pins,
    // so mixed-net edge pins exit cleanly via parallel non-crossing outward stubs (+ safe top/bottom edge-extremity flags)!
    const netsByEdge = {{}};
    const edgeExtremes = {{}};
    for (const item of plannedPins) {{
      const ek = item.prefUx + ',' + item.prefUy;
      if (!netsByEdge[ek]) netsByEdge[ek] = new Set();
      netsByEdge[ek].add(item.netName.toUpperCase());
      if (!edgeExtremes[ek]) edgeExtremes[ek] = {{ minY: item.py, maxY: item.py, minX: item.px, maxX: item.px }};
      else {{
        edgeExtremes[ek].minY = Math.min(edgeExtremes[ek].minY, item.py);
        edgeExtremes[ek].maxY = Math.max(edgeExtremes[ek].maxY, item.py);
        edgeExtremes[ek].minX = Math.min(edgeExtremes[ek].minX, item.px);
        edgeExtremes[ek].maxX = Math.max(edgeExtremes[ek].maxX, item.px);
      }}
    }}
    // Also check all physical pins on the edge (including already-wired motif pins like LDO VIN/VOUT!)
    for (const pt of allPinCoords) {{
      let pux = 0, puy = 0;
      if (spanX < 1.5 && spanY >= 1.5) pux = (pt.x <= u.subX + 1.0) ? -1 : 1;
      else if (spanY < 1.5 && spanX >= 1.5) pux = (pt.x < cx) ? -1 : 1;
      else {{
        const dL = Math.abs(pt.x - minX), dR = Math.abs(maxX - pt.x), dB = Math.abs(pt.y - minY), dT = Math.abs(maxY - pt.y);
        const mE = Math.min(dL, dR, dB, dT);
        if (mE === dL) pux = -1; else if (mE === dR) pux = 1; else if (mE === dB) puy = -1; else puy = 1;
      }}
      const ek = pux + ',' + puy;
      const pnNet = String(getPinNet(sp, pt.num) || '').trim().toUpperCase();
      if (pnNet) {{
        if (!netsByEdge[ek]) netsByEdge[ek] = new Set();
        netsByEdge[ek].add(pnNet);
      }}
      if (!edgeExtremes[ek]) edgeExtremes[ek] = {{ minY: pt.y, maxY: pt.y, minX: pt.x, maxX: pt.x }};
      else {{
        edgeExtremes[ek].minY = Math.min(edgeExtremes[ek].minY, pt.y);
        edgeExtremes[ek].maxY = Math.max(edgeExtremes[ek].maxY, pt.y);
        edgeExtremes[ek].minX = Math.min(edgeExtremes[ek].minX, pt.x);
        edgeExtremes[ek].maxX = Math.max(edgeExtremes[ek].maxX, pt.x);
      }}
    }}

    const railGroups = {{}};
    const sigPins = [];
    for (const item of plannedPins) {{
      const ek = item.prefUx + ',' + item.prefUy;
      const pureSingleRailEdge = (isPwrNet(item.netName) || isGndNet(item.netName)) && netsByEdge[ek] && netsByEdge[ek].size === 1;
      if (pureSingleRailEdge) {{
        const gk = ek + '|' + item.netName.toUpperCase();
        if (!railGroups[gk]) railGroups[gk] = {{ netName: item.netName, prefUx: item.prefUx, prefUy: item.prefUy, items: [] }};
        railGroups[gk].items.push(item);
      }} else {{
        sigPins.push(item);
      }}
    }}

    // Wire pure single-rail edges onto shared vertical/horizontal trunks (e.g. U1.2 / U7.2 left 3V3 bank & right GND bank)
    // Pass undefined for wire netName: the attached Power/Ground NetFlag assigns the rail net cleanly with ZERO duplicate text clutter!
    for (const gk of Object.keys(railGroups)) {{
      const grp = railGroups[gk];
      const netName = grp.netName;
      const flagKind = isGndNet(netName) ? 'Ground' : 'Power';
      const dirSign = (flagKind === 'Power') ? 1 : -1;
      const items = grp.items;

      if (grp.prefUx !== 0) {{
        items.sort((a, b) => a.py - b.py);
        const edgeX = (grp.prefUx < 0) ? Math.min(...items.map(i => i.px)) : Math.max(...items.map(i => i.px));
        const busX = snap10(edgeX + grp.prefUx * 50);
        for (const it of items) {{
          await safeWire([it.px, it.py, busX, it.py], undefined, bid);
          markWired(sp.des, u.pid, it.pnum);
        }}
        const yMin = items[0].py, yMax = items[items.length - 1].py;
        const yTip = (dirSign > 0) ? (Math.ceil((yMax + 35) / 10) * 10) : (Math.floor((yMin - 35) / 10) * 10);
        const yStart = (dirSign > 0) ? yMin : yMax;
        await safeWire([busX, yStart, busX, yTip], undefined, bid);
        await safeNetFlag(flagKind, netName, busX, yTip, bid);
      }} else {{
        items.sort((a, b) => a.px - b.px);
        const edgeY = (grp.prefUy < 0) ? Math.min(...items.map(i => i.py)) : Math.max(...items.map(i => i.py));
        const busY = snap10(edgeY + grp.prefUy * 40);
        for (const it of items) {{
          await safeWire([it.px, it.py, it.px, busY], undefined, bid);
          markWired(sp.des, u.pid, it.pnum);
        }}
        if (items.length > 1) await safeWire([items[0].px, busY, items[items.length - 1].px, busY], undefined, bid);
        const midX = items[Math.floor(items.length / 2)].px;
        const yTip = snap10(busY + dirSign * 30);
        await safeWire([midX, busY, midX, yTip], undefined, bid);
        await safeNetFlag(flagKind, netName, midX, yTip, bid);
      }}
    }}

    // Wire signal pins with staggered collision-free stubs (80 / 125 / 170 when dense so 0 label overlaps!)
    // On headers/connectors (e.g. H_SWD, H1, H2), route GND/Power pins cleanly outside all signal stubs to standard -Y Ground / +Y Power flags!
    sigPins.sort((a, b) => (a.prefUx - b.prefUx) || (a.prefUy - b.prefUy) || (b.py - a.py) || (a.px - b.px));
    const isHeaderConn = ['hdr_dbg', 'debug', 'hdr_left', 'hdr_right', 'connector'].includes(String(sp.role || '').toLowerCase());
    const sideCounters = {{}};
    const stubSegments = [];

    // Pass 5a: Resolve direction and stub length for each pin first so header rail columns sit cleanly outside all signal stubs
    const resolvedSigPins = [];
    const maxSigReachByEdge = {{}};
    for (const item of sigPins) {{
      const {{ pnum, px, py, netName, prefUx, prefUy }} = item;
      const dirs = [[prefUx, prefUy], [-1, 0], [1, 0], [0, -1], [0, 1]];
      let bestDir = [prefUx, prefUy];
      let bestClear = -1;
      const probeLen = 75;
      for (const [dux, duy] of dirs) {{
        if (dux === 0 && duy === 0) continue;
        const candEx = px + dux * probeLen;
        const candEy = py + duy * probeLen;
        let minD = 999;
        for (const opPt of allPinCoords) {{
          if (opPt.num === pnum && Math.hypot(opPt.x - px, opPt.y - py) < 0.5) continue;
          minD = Math.min(minD, ptSegDist(opPt.x, opPt.y, px, py, candEx, candEy));
        }}
        for (const sg of stubSegments) {{
          if (sg.net !== netName) minD = Math.min(minD, ptSegDist(candEx, candEy, sg.ax, sg.ay, sg.bx, sg.by));
        }}
        const outBonus = ((candEx - cx) * (px - cx) + (candEy - cy) * (py - cy)) >= 0 ? 0.5 : 0.0;
        const score = minD + (dux === prefUx && duy === prefUy ? 2.0 : 0.0) + outBonus;
        if (minD > 4.0 && score > bestClear) {{
          bestClear = score;
          bestDir = [dux, duy];
        }}
      }}
      const dKey = bestDir[0] + ',' + bestDir[1];
      const sideIdx = sideCounters[dKey] || 0;
      sideCounters[dKey] = sideIdx + 1;

      let minPerpPitch = 999;
      for (const other of sigPins) {{
        if (other === item) continue;
        if (other.prefUx === bestDir[0] && other.prefUy === bestDir[1]) {{
          const perp = (bestDir[0] !== 0) ? Math.abs(other.py - py) : Math.abs(other.px - px);
          if (perp > 0.1) minPerpPitch = Math.min(minPerpPitch, perp);
        }}
      }}
      const minLabelLen = Math.max(80, netName.length * 6 + 34);
      let baseStub = 80;
      if (bestDir[1] !== 0 && minPerpPitch < 48) {{
        baseStub = [80, 125, 170][sideIdx % 3];
      }} else if (minPerpPitch < 15.0) {{
        baseStub = [80, 125, 170][sideIdx % 3];
      }}
      const stubLen = Math.ceil(Math.max(baseStub, minLabelLen) / 10) * 10;
      const ex = bestDir[0] !== 0 ? snap10(px + bestDir[0] * stubLen) : px;
      const ey = bestDir[1] !== 0 ? snap10(py + bestDir[1] * stubLen) : py;
      if (!isPwrNet(netName) && !isGndNet(netName) && bestDir[0] !== 0) {{
        if (maxSigReachByEdge[dKey] === undefined) maxSigReachByEdge[dKey] = ex;
        else maxSigReachByEdge[dKey] = (bestDir[0] > 0) ? Math.max(maxSigReachByEdge[dKey], ex) : Math.min(maxSigReachByEdge[dKey], ex);
      }}
      resolvedSigPins.push({{ item, bestDir, dKey, stubLen, ex, ey }});
      stubSegments.push({{ ax: px, ay: py, bx: ex, by: ey, net: netName }});
    }}

    // Track staggered outer rail columns per horizontal edge for headers/connectors
    const hdrOuterRailCols = {{}};
    for (const r of resolvedSigPins) {{
      const {{ pnum, px, py, netName }} = r.item;
      const bestDir = r.bestDir;
      const ekCur = r.dKey;
      const extCur = edgeExtremes[ekCur];
      const isP = isPwrNet(netName);
      const isG = isGndNet(netName);

      if (bestDir[0] !== 0 && extCur) {{
        const dirX = bestDir[0];
        const isTopMost = Math.abs(py - extCur.maxY) < 0.5;
        const isBotMost = Math.abs(py - extCur.minY) < 0.5;

        if (isP && isTopMost) {{
          const xFlag = snap10(px + dirX * 40);
          const yUp = Math.ceil((py + 30) / 10) * 10;
          await safeWire([px, py, xFlag, py], undefined, bid);
          await safeWire([xFlag, py, xFlag, yUp], undefined, bid);
          await safeNetFlag('Power', netName, xFlag, yUp, bid);
        }} else if (isG && isBotMost) {{
          const xFlag = snap10(px + dirX * 40);
          const yDn = Math.floor((py - 30) / 10) * 10;
          await safeWire([px, py, xFlag, py], undefined, bid);
          await safeWire([xFlag, py, xFlag, yDn], undefined, bid);
          await safeNetFlag('Ground', netName, xFlag, yDn, bid);
        }} else if (isHeaderConn && (isG || isP)) {{
          if (!hdrOuterRailCols[ekCur]) {{
            const baseOuter = (maxSigReachByEdge[ekCur] !== undefined)
              ? maxSigReachByEdge[ekCur]
              : snap10(px + dirX * 90);
            const hasNonBotGnd = resolvedSigPins.some(o =>
              o.dKey === ekCur && isGndNet(o.item.netName) && Math.abs(o.item.py - extCur.minY) >= 0.5
            );
            const hasBotPwr = resolvedSigPins.some(o =>
              o.dKey === ekCur && isPwrNet(o.item.netName) && Math.abs(o.item.py - extCur.minY) < 0.5
            );
            hdrOuterRailCols[ekCur] = {{ baseOuter, gndIdx: 0, pwrIdx: 0, maxGndColX: baseOuter, hasNonBotGnd, hasBotPwr }};
          }}
          const hc = hdrOuterRailCols[ekCur];
          if (isG) {{
            // GND pin anywhere on header (e.g. H_SWD Pin 1 at top): extend past all signal stubs to staggered outer column, turn DOWN (-Y) to Ground flag!
            const xGnd = snap10(hc.baseOuter + dirX * (40 + hc.gndIdx * 40));
            hc.gndIdx += 1;
            hc.maxGndColX = (dirX > 0) ? Math.max(hc.maxGndColX, xGnd) : Math.min(hc.maxGndColX, xGnd);
            const yDn = hc.hasBotPwr
              ? Math.floor((Math.min(py - 20, extCur.minY) - 10) / 10) * 10
              : Math.floor((extCur.minY - 30) / 10) * 10;
            await safeWire([px, py, xGnd, py], undefined, bid);
            await safeWire([xGnd, py, xGnd, yDn], undefined, bid);
            await safeNetFlag('Ground', netName, xGnd, yDn, bid);
          }} else {{
            // Power pin anywhere on header (e.g. H_SWD Pin 4 at bottom): jog cleanly underneath if bottom-most below GND, then outer column UP (+Y) to Power flag!
            const xPwrBase = (hc.gndIdx > 0 || hc.hasNonBotGnd)
              ? snap10(hc.baseOuter + dirX * (40 + Math.max(1, hc.gndIdx) * 40 + 45 + hc.pwrIdx * 40))
              : snap10(hc.baseOuter + dirX * (40 + hc.pwrIdx * 40));
            hc.pwrIdx += 1;
            const yUp = Math.ceil((extCur.maxY + 30) / 10) * 10;
            if (isBotMost && hc.hasNonBotGnd) {{
              const xJog = snap10(px + dirX * 30);
              const yUnder = Math.floor((extCur.minY - 45) / 10) * 10;
              await safeWire([px, py, xJog, py], undefined, bid);
              await safeWire([xJog, py, xJog, yUnder], undefined, bid);
              await safeWire([xJog, yUnder, xPwrBase, yUnder], undefined, bid);
              await safeWire([xPwrBase, yUnder, xPwrBase, yUp], undefined, bid);
              await safeNetFlag('Power', netName, xPwrBase, yUp, bid);
            }} else {{
              await safeWire([px, py, xPwrBase, py], undefined, bid);
              await safeWire([xPwrBase, py, xPwrBase, yUp], undefined, bid);
              await safeNetFlag('Power', netName, xPwrBase, yUp, bid);
            }}
          }}
        }} else {{
          await safeWire([px, py, r.ex, r.ey], netName, bid);
        }}
      }} else if (bestDir[1] < 0 && isG) {{
        await safeWire([px, py, r.ex, r.ey], undefined, bid);
        await safeNetFlag('Ground', netName, r.ex, r.ey, bid);
      }} else if (bestDir[1] > 0 && isP) {{
        await safeWire([px, py, r.ex, r.ey], undefined, bid);
        await safeNetFlag('Power', netName, r.ex, r.ey, bid);
      }} else {{
        await safeWire([px, py, r.ex, r.ey], netName, bid);
      }}
      markWired(sp.des, u.pid, pnum);
    }}
  }}

  placed.push({{
    des: sp.des,
    subParts: rec.units.length,
    pins: rec.totalPins,
    wired: rec.wiredPins.size,
    nc: rec.ncCount,
    unmapped: rec.unmapped,
  }});
}}

// 6. Draw Dashed Functional Block Frames + Bold Section Titles
//    Uses EasyEDA V3 SCH +Y-up convention: topLeftX = minX, topLeftY = maxY, width = maxX - minX, height = maxY - minY
const calcTitleWidth = (s) => {{
  let w = 0;
  for (const ch of String(s || '')) w += (ch.charCodeAt(0) > 127) ? 22 : 13.5;
  return w;
}};

let blockFramesCreated = 0;
const blockFrameDetails = [];
for (const blk of blocks) {{
  const bid = blk.block_id;
  const planBox = blk.bbox || [0, 0, 400, 400];
  const act = blockBounds[bid];
  const titleStr = String(blk.title || bid);
  const titleVisW = calcTitleWidth(titleStr);
  let bx0 = planBox[0], by0 = planBox[1], bx1 = planBox[2], by1 = planBox[3];
  if (act) {{
    // Wrap actual placed pins & wires snugly while GUARANTEEING title stays 100% inside right frame border!
    const actWidth = act[2] - act[0];
    bx0 = Math.max(planBox[0] - 40, Math.floor((act[0] - 65) / 10) * 10);
    by0 = Math.max(planBox[1] - 40, Math.floor((act[1] - 55) / 10) * 10);
    const minReqW = Math.max(actWidth + 130, titleVisW + 90);
    bx1 = Math.max(
      Math.ceil((act[2] + 65) / 10) * 10,
      Math.ceil((bx0 + minReqW) / 10) * 10
    );
    by1 = Math.ceil((act[3] + 90) / 10) * 10;
  }} else {{
    const minReqW = titleVisW + 90;
    if (bx1 - bx0 < minReqW) bx1 = Math.ceil((bx0 + minReqW) / 10) * 10;
  }}
  const bw = Math.max(120, bx1 - bx0);
  const bh = Math.max(120, by1 - by0);
  const frameColor = blk.color || '#2B5B84';

  let frameOk = false;
  let frameMethod = 'rectangle';
  try {{
    if (eda.sch_PrimitiveRectangle && eda.sch_PrimitiveRectangle.create) {{
      const rect = await eda.sch_PrimitiveRectangle.create(
        bx0, by1, bw, bh, 12, 0, frameColor, 'none', 1.5, 1, null
      );
      if (rect) {{
        frameOk = true;
        // Dynamic sanity check on returned state (guard against negative height conventions)
        const rh = (rect.getState_Height) ? Number(rect.getState_Height()) : bh;
        if (!Number.isFinite(rh) || rh <= 0) {{
          await eda.sch_PrimitiveRectangle.modify(rect.getState_PrimitiveId(), {{ topLeftX: bx0, topLeftY: by1, width: bw, height: bh }});
        }}
      }}
    }}
  }} catch (e) {{
    errors.push('rect(' + bid + '): ' + String(e));
  }}

  if (!frameOk) {{
    frameMethod = 'polygon';
    try {{
      if (eda.sch_PrimitivePolygon && eda.sch_PrimitivePolygon.create) {{
        const poly = await eda.sch_PrimitivePolygon.create(
          [bx0, by0, bx1, by0, bx1, by1, bx0, by1],
          frameColor, 'none', 1.5, 1
        );
        if (poly) frameOk = true;
      }}
    }} catch (e2) {{
      errors.push('polyFrame(' + bid + '): ' + String(e2));
    }}
  }}

  // Bold section header placed neatly inside top-left header band (LEFT_TOP alignMode=1)
  try {{
    if (eda.sch_PrimitiveText && eda.sch_PrimitiveText.create) {{
      await eda.sch_PrimitiveText.create(
        bx0 + 18, by1 - 16, titleStr, 0, '#1B365D', 'Arial', 16, true, false, false, 1
      );
    }}
  }} catch (e3) {{
    errors.push('title(' + bid + '): ' + String(e3));
  }}

  if (frameOk) {{
    blockFramesCreated += 1;
    blockFrameDetails.push({{ block_id: bid, bbox: [bx0, by0, bx1, by1], method: frameMethod }});
  }}
}}

// 6B. Adaptive Double-Line Standard Engineering Drawing Border + Compact Title Block (eliminates OBJECTOUTSIDESHEET!)
if ((clearPage || forceSheetFrame || !hasExistingSheetFrame) && blockFrameDetails.length > 0) {{
  const allX0 = Math.min(...blockFrameDetails.map(b => b.bbox[0]));
  const allY0 = Math.min(...blockFrameDetails.map(b => b.bbox[1]));
  const allX1 = Math.max(...blockFrameDetails.map(b => b.bbox[2]));
  const allY1 = Math.max(...blockFrameDetails.map(b => b.bbox[3]));
  const fx0 = Math.floor((allX0 - 140) / 10) * 10;
  const fy0 = Math.floor((allY0 - 140) / 10) * 10;
  const fx1 = Math.ceil((allX1 + 140) / 10) * 10;
  const fy1 = Math.ceil((allY1 + 140) / 10) * 10;
  const ox0 = fx0 - 25, oy0 = fy0 - 25, ox1 = fx1 + 25, oy1 = fy1 + 25;

  const drawBorderRect = async (x0, y0, x1, y1, sw) => {{
    const rw = Math.max(40, x1 - x0), rh = Math.max(40, y1 - y0);
    let okR = false;
    try {{
      if (eda.sch_PrimitiveRectangle && eda.sch_PrimitiveRectangle.create) {{
        const r = await eda.sch_PrimitiveRectangle.create(x0, y1, rw, rh, 0, 0, '#1B365D', 'none', sw, 0, null);
        if (r) okR = true;
      }}
    }} catch (_e) {{}}
    if (!okR && eda.sch_PrimitivePolygon && eda.sch_PrimitivePolygon.create) {{
      try {{
        await eda.sch_PrimitivePolygon.create([x0, y0, x1, y0, x1, y1, x0, y1], '#1B365D', 'none', sw, 0);
      }} catch (_e2) {{}}
    }}
  }};

  await drawBorderRect(ox0, oy0, ox1, oy1, 2.0);
  await drawBorderRect(fx0, fy0, fx1, fy1, 1.0);

  // Compact engineering title block anchored at bottom-right corner inside the inner border
  const tbW = Math.min(440, Math.max(280, Math.floor((fx1 - fx0) * 0.35)));
  const tbH = 90;
  const tbX0 = fx1 - tbW;
  const tbY1 = fy0 + tbH;
  await drawBorderRect(tbX0, fy0, fx1, tbY1, 1.2);
  try {{
    if (eda.sch_PrimitiveText && eda.sch_PrimitiveText.create) {{
      await eda.sch_PrimitiveText.create(
        tbX0 + 16, tbY1 - 14, 'RF-Pilot Modular Schematic', 0, '#1B365D', 'Arial', 14, true, false, false, 1
      );
      const subLine = 'Blocks: ' + String(blockFrameDetails.length) + '  |  Components: ' + String(placed.length);
      await eda.sch_PrimitiveText.create(
        tbX0 + 16, tbY1 - 46, subLine, 0, '#4A607A', 'Arial', 11, false, false, false, 1
      );
    }}
  }} catch (_eTb) {{}}
}}

await eda.sch_Document.save();
await new Promise(r => setTimeout(r, 1200));
const ercPassed = await eda.sch_Drc.check(false, false, false);
const ercRaw = await eda.sch_Drc.check(false, false, true);

// 7. Optional Schematic -> PCB importChanges()
let pcbCompCount = 0;
let imported = false;
let schUuid = '';
if (runImportChanges) {{
  const pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
  if (!pcbs.length) {{
    return {{
      ok: false,
      error: 'no pcb found in project',
      placedCount: placed.length,
      placed,
      errors,
      ercPassed: Boolean(ercPassed),
      ercRaw,
      pcbCompCount: 0,
      bomRows,
      blockFramesCreated,
      blockFrameDetails,
    }};
  }}
  const pcbUuid = pcbs[0].uuid;
  await eda.dmt_EditorControl.openDocument(pcbUuid);
  await new Promise(r => setTimeout(r, 900));
  if (clearPage) {{
    const oldPLines = (await eda.pcb_PrimitiveLine.getAllPrimitiveId()) || [];
    if (oldPLines.length) await eda.pcb_PrimitiveLine.delete(oldPLines);
    const oldPVias = (await eda.pcb_PrimitiveVia.getAllPrimitiveId()) || [];
    if (oldPVias.length) await eda.pcb_PrimitiveVia.delete(oldPVias);
    const oldPPours = (await eda.pcb_PrimitivePour.getAllPrimitiveId()) || [];
    if (oldPPours.length) await eda.pcb_PrimitivePour.delete(oldPPours);
    const oldPRegs = (await eda.pcb_PrimitiveRegion.getAllPrimitiveId()) || [];
    if (oldPRegs.length) await eda.pcb_PrimitiveRegion.delete(oldPRegs);
    const oldPComps = (await eda.pcb_PrimitiveComponent.getAllPrimitiveId()) || [];
    if (oldPComps.length) await eda.pcb_PrimitiveComponent.delete(oldPComps);
    await new Promise(r => setTimeout(r, 400));
  }}

  const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo)
    ? ((await eda.dmt_Board.getAllBoardsInfo()) || [])
    : [];
  const linkedBoard = boards.find(b => b && b.pcb && b.pcb.uuid === pcbUuid && b.schematic && b.schematic.uuid)
    || boards.find(b => b && b.schematic && b.schematic.uuid && b.pcb && b.pcb.uuid);
  const schList = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicsInfo)
    ? ((await eda.dmt_Schematic.getAllSchematicsInfo()) || [])
    : [];
  schUuid = (linkedBoard && linkedBoard.schematic && linkedBoard.schematic.uuid)
    || (schList[0] && schList[0].uuid)
    || '';

  const placedDesSet = new Set(
    placed.map(p => String((p && p.des) || '').trim().toUpperCase()).filter(Boolean)
  );
  const expectedNamedByDes = new Map();
  let totalDeclaredPins = 0;
  for (const s of specs) {{
    const dKey = String((s && s.des) || '').trim().toUpperCase();
    if (placedDesSet.size > 0 && dKey && !placedDesSet.has(dKey)) continue;
    const namedVals = Object.values((s && s.nets) || {{}}).filter(v => {{
      const t = String(v || '').trim();
      return t.length > 0 && !t.startsWith('$');
    }});
    totalDeclaredPins += namedVals.length;
    if (dKey && namedVals.length >= 2) {{
      expectedNamedByDes.set(dKey, namedVals.length);
    }}
  }}
  const minExpectedNetPads = totalDeclaredPins > 0
    ? Math.min(totalDeclaredPins, Math.max(Math.min(6, totalDeclaredPins), Math.floor(totalDeclaredPins * 0.90)))
    : 0;

  const inspectPcbNetReadiness = async (compsNow, checkPerComp) => {{
    const allPadsNow = (eda.pcb_PrimitivePad && eda.pcb_PrimitivePad.getAll)
      ? ((await eda.pcb_PrimitivePad.getAll()) || [])
      : [];
    let cnt = 0;
    for (const pd of allPadsNow) {{
      const pn = (pd && pd.getState_Net) ? String(pd.getState_Net() || '').trim() : '';
      if (pn && !pn.startsWith('$')) cnt += 1;
    }}
    const missingComps = [];
    if (
      checkPerComp
      && cnt >= minExpectedNetPads
      && expectedNamedByDes.size > 0
      && eda.pcb_PrimitiveComponent
      && eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId
    ) {{
      const compsList = Array.isArray(compsNow) ? compsNow : ((await eda.pcb_PrimitiveComponent.getAll()) || []);
      const compByDes = new Map();
      for (const c of compsList) {{
        const d = String((c && c.getState_Designator) ? (c.getState_Designator() || '') : '').trim().toUpperCase();
        if (d) compByDes.set(d, c);
      }}
      const checks = [];
      for (const [d, expCnt] of expectedNamedByDes.entries()) {{
        const c = compByDes.get(d);
        if (!c) {{ missingComps.push(d); continue; }}
        const cid = c.getState_PrimitiveId ? String(c.getState_PrimitiveId() || '') : '';
        if (!cid) continue;
        checks.push(
          eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(cid).then(cpads => {{
            const padArr = Array.isArray(cpads) ? cpads : [];
            let namedHere = 0;
            for (const pd of padArr) {{
              const pn = (pd && pd.getState_Net) ? String(pd.getState_Net() || '').trim() : '';
              if (pn && !pn.startsWith('$')) namedHere += 1;
            }}
            const reqHere = Math.min(padArr.length, Math.max(2, Math.floor(expCnt * 0.75)));
            if (reqHere > 0 && namedHere < reqHere) missingComps.push(d);
          }}).catch(() => {{ missingComps.push(d); }})
        );
      }}
      if (checks.length) await Promise.all(checks);
    }}
    return {{ netPads: cnt, missingComps }};
  }};

  let newPComps = [];
  for (let impTry = 0; impTry < 3; impTry++) {{
    try {{
      imported = Boolean(await eda.pcb_Document.importChanges(schUuid || undefined, true));
    }} catch (e) {{
      errors.push('importChanges(uuid,true): ' + String(e));
      try {{
        imported = Boolean(await eda.pcb_Document.importChanges(schUuid || undefined));
      }} catch (e2) {{
        errors.push('importChanges(uuid): ' + String(e2));
      }}
    }}
    let prevNetPads = -1;
    let stableTicks = 0;
    for (let w = 0; w < 14; w++) {{
      await new Promise(r => setTimeout(r, 450));
      newPComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
      if (placed.length > 0 && newPComps.length >= placed.length) {{
        const rd = await inspectPcbNetReadiness(newPComps, w > 0);
        if (rd.netPads >= minExpectedNetPads && rd.missingComps.length === 0 && rd.netPads === prevNetPads) {{
          stableTicks += 1;
          if (stableTicks >= 2) break;
        }} else {{
          stableTicks = 0;
        }}
        prevNetPads = rd.netPads;
      }}
    }}
    if (placed.length > 0 && newPComps.length >= placed.length) {{
      // Second confirming netlist sync pass + poll until named pad count and every component reach readiness
      try {{
        await eda.pcb_Document.importChanges(schUuid || undefined, true);
      }} catch (_eSync) {{}}
      for (let w2 = 0; w2 < 8; w2++) {{
        await new Promise(r => setTimeout(r, 450));
        const rd2 = await inspectPcbNetReadiness(newPComps, true);
        if (rd2.netPads >= minExpectedNetPads && rd2.missingComps.length === 0) break;
      }}
      await new Promise(r => setTimeout(r, 600));
      const rdFinal = await inspectPcbNetReadiness(newPComps, true);
      if ((rdFinal.netPads >= minExpectedNetPads && rdFinal.missingComps.length === 0) || impTry === 2) break;
      await new Promise(r => setTimeout(r, 900));
    }}
  }}
  pcbCompCount = newPComps.length;
  await eda.pcb_Document.save();
  await new Promise(r => setTimeout(r, 800));
}}

return {{
  ok: true,
  placedCount: placed.length,
  placed,
  errors,
  ercPassed: Boolean(ercPassed),
  ercRaw,
  ercDetail: ercRaw,
  schUuid,
  imported: Boolean(imported),
  pcbCompCount,
  bomRows,
  blockFramesCreated,
  blockFrameDetails,
}};
"""
    return js.strip() + "\n"
