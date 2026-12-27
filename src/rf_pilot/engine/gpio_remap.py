"""Scenario C: Idle/Safe GPIO Auto-Remapping Engine (SCH + PCB + board_pins.h + ECO.md).

Automatically resolves MCU pinmux hazards (`MCU_OCTAL_PSRAM_PIN_CONFLICT`,
`MCU_STRAPPING_PIN_HAZARD`, `MCU_INTERNAL_FLASH_PIN_CONFLICT`) or explicit
`remap_requests` / `new_signal_nets` using datasheet-grounded safe GPIO rules:
- ESP32-S3: blocks GPIO26-32 (Flash), GPIO33-37 (Octal PSRAM), GPIO19-20 (USB if used),
  GPIO0/3/45/46 (strapping), and GPIO43/44 (UART0 TX/RX) by default.
- Classic ESP32: blocks GPIO6-11 (Flash), GPIO0/2/5/12/15 (strapping), and
  GPIO34-39 for output/bidirectional signals (input-only).
- Generic MCU: blocks BOOT0/1, NRST, SWDIO/SWCLK, OSC_IN/OUT, VDD/VSS, USB_DP/DM,
  and all already-occupied pins.
- Gracefully emits MANUAL_REVIEW (`automatable=False`) when 0 safe idle GPIOs remain.
"""

from __future__ import annotations

import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point
from shapely.ops import unary_union

from rf_pilot.eprj3.geometry import line_to_geometry, pad_to_geometry, parse_complex_polygon
from rf_pilot.eprj3.parser import LinePrimitive, PadPrimitive, PcbDocument, SafeEpcb2Patcher, pad_belongs_to_comp_id
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, SchematicDocument, _point_on_segment
from .board_surgery import extract_stm32_port_pin, infer_stm32_48pin_table
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .pi_emc import _is_gnd_net, _is_power_net
from .preflight import PreflightReport, _match_pad_to_comp
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import classify_component_role


_GENERIC_BLOCKED_PIN_TOKENS = (
    "BOOT0",
    "BOOT1",
    "NRST",
    "NRESET",
    "RESET",
    "RST",
    "CHIP_PU",
    "SWDIO",
    "SWCLK",
    "SWO",
    "JTCK",
    "JTMS",
    "JTDI",
    "JTDO",
    "TCK",
    "TMS",
    "TDI",
    "TDO",
    "OSC_IN",
    "OSC_OUT",
    "OSC32",
    "XTAL",
    "USB_DP",
    "USB_DM",
    "USBD+",
    "USBD-",
    "USB_D+",
    "USB_D-",
    "VDD",
    "VCC",
    "AVDD",
    "DVDD",
    "PVDD",
    "VBAT",
    "VBUS",
    "VSSA",
    "VDDA",
    "VSS",
    "GND",
    "AGND",
    "DGND",
    "PGND",
    "VREF",
    "VCAP",
    "NC",
)


def extract_gpio_number(pin_name: str) -> int | None:
    """Extract GPIO number from names like 'IO35', 'GPIO36', 'GPIO_10', 'MTDO/IO40', 'U0TXD/GPIO43'."""
    u = pin_name.strip().upper()
    if not u:
        return None
    m = re.search(r"(?:^|/|_|[^A-Z0-9])G?P?IO_?(\d{1,2})(?:\b|/|_|[^0-9])", u)
    if m:
        return int(m.group(1))
    m2 = re.match(r"^(?:GPIO|IO)_?(\d{1,2})$", u)
    if m2:
        return int(m2.group(1))
    return None


def _comp_full_upper(comp: Any) -> str:
    return f"{_extract_device_name(comp)} {comp.attrs.get('LCSC Part Name', '')} {comp.attrs.get('Value', '')}".upper()


def _detect_mcu_family(doc: PcbDocument, cid: str) -> str:
    comp = doc.components[cid]
    full_u = _comp_full_upper(comp)
    if "ESP32-S3" in full_u or "ESP32S3" in full_u:
        return "esp32_s3"
    if "ESP32" in full_u and "ESP32-C" not in full_u and "ESP32-S" not in full_u:
        return "esp32_classic"
    if "STM32" in full_u:
        return "stm32"
    return "generic_mcu"


def _is_stm32f1_osc_pd01_device(doc: PcbDocument, cid: str) -> bool:
    """True for 36/48/64-pin STM32F1 devices where PD0/PD1 are dedicated OSC_IN/OSC_OUT pins."""
    comp = doc.components.get(cid)
    if comp is None:
        return False
    full_u = _comp_full_upper(comp)
    return bool(re.search(r"\bSTM32F10[012357][TCR][0-9A-Z]*\b", full_u))


def _is_usb_used_on_board(doc: PcbDocument, mcu_cid: str) -> bool:
    for net_n in doc.component_pin_nets.get(mcu_cid, {}).values():
        u = net_n.strip().upper()
        if any(tok in u for tok in ("USB_D", "USBD", "USB_P", "USB_N", "DP", "DM", "D+", "D-")):
            return True
    for cid, comp in doc.components.items():
        if cid == mcu_cid:
            continue
        dev_u = f"{_extract_device_name(comp)} {comp.designator}".upper()
        if "USB" in dev_u or "TYPE-C" in dev_u or "TYPE_C" in dev_u:
            return True
    pmeta = doc.component_pin_meta.get(mcu_cid, {})
    for info in pmeta.values():
        g = extract_gpio_number(str(info.get("name") or ""))
        net = str(info.get("net") or "").strip()
        if g in (19, 20) and net:
            return True
    return False


def _is_pin_occupied(doc: PcbDocument, cid: str, pin_num: str, comp_pins: dict[str, dict[str, str]]) -> bool:
    net = (comp_pins.get(cid, {}).get(pin_num) or doc.component_pin_meta.get(cid, {}).get(pin_num, {}).get("net", "")).strip()
    if net:
        return True
    for pad in doc.pads.values():
        if pad_belongs_to_comp_id(pad.id, cid) and str(pad.num).strip() == str(pin_num).strip():
            if pad.net_name and pad.net_name.strip():
                return True
    return False


def _classify_pin_safety(
    family: str,
    pin_name: str,
    *,
    usb_used: bool = True,
    allow_uart0_pins: bool = False,
    signal_direction: str = "bidirectional",
    is_stm32f1_osc_pd01: bool = False,
) -> tuple[bool, str]:
    """Return (is_safe, block_reason_if_unsafe)."""
    u = pin_name.strip().upper()
    if not u:
        return False, "引脚名称未知"

    if family == "stm32":
        port = extract_stm32_port_pin(u)
        sub_tokens = [tok for tok in re.split(r"[/\-\s,;|()+]+", u) if tok]
        # 1. Power / Reset / Reference / VCAP / VBAT / NC pins (even if multiplexed like PG10-NRST)
        if any(
            tok in ("NRST", "NRESET", "RESET", "RST", "VBAT", "VBUS", "VDDA", "VSSA", "GND", "AGND", "DGND", "PGND", "NC")
            or tok.startswith(("VDD", "VSS", "VCC", "AVDD", "DVDD", "VREF", "VCAP"))
            for tok in sub_tokens
        ):
            return False, f"STM32 电源/复位/参考电压引脚 ({pin_name})"
        # 2. BOOT0 & PB2 (when marked BOOT1)
        if "BOOT0" in sub_tokens or "BOOT1" in sub_tokens or u.startswith("BOOT"):
            return False, f"STM32 启动模式配置引脚 ({pin_name})"
        # 3. PA13 / PA14 SWD debug programming pins
        if port in ("PA13", "PA14") or any(tok in ("SWDIO", "SWCLK", "JTMS", "JTCK") for tok in sub_tokens):
            return False, f"{port or pin_name} 为 STM32 SWD 烧录调试专用引脚 (SWDIO/SWCLK)"
        # 4. PB3 / PB4 / PA15 JTAG reset-default trap pins
        if port in ("PB3", "PB4", "PA15") or any(tok in ("JTDI", "JTDO", "NJTRST", "JTRST", "SWO", "TRACESWO") for tok in sub_tokens):
            return False, f"{port or pin_name} 为 STM32 JTAG 复位默认复用陷阱引脚"
        # 5. PC13 / PC14 / PC15 Backup-domain 3mA weak-drive & LSE 32.768kHz crystal pins
        if port in ("PC13", "PC14", "PC15") or any(tok.startswith("OSC32") for tok in sub_tokens):
            return False, f"{port or pin_name} 为 STM32 备份域 3mA 弱驱动与 LSE 32.768kHz 晶振引脚"
        # 6. HSE Main Crystal pins (PD0/PD1/PH0/PH1/PF0/PF1 with OSC, or 48/64-pin STM32F1 PD0/PD1)
        has_osc_tok = any(tok in ("OSC_IN", "OSC_OUT", "OSC", "XTAL") or tok.startswith("OSC_") for tok in sub_tokens)
        if has_osc_tok or (is_stm32f1_osc_pd01 and port in ("PD0", "PD1")):
            return False, f"{port or pin_name} 为 STM32 主晶振时钟引脚 (OSC_IN/OSC_OUT)"
        # 7. PA11 / PA12 USB pins when USB is used on board (or pure dedicated USB_DP/USB_DM pins)
        if port in ("PA11", "PA12"):
            if usb_used:
                return False, f"{port} 保留给板载 USB 接口 (USB_DM/USB_DP)"
            return True, ""
        if any(k in u for k in ("USB_DP", "USB_DM", "USBD+", "USBD-", "USB_D+", "USB_D-")):
            return False, f"USB 专用引脚 ({pin_name})"
        # 8. Remaining PAx..PKx pins are safe general-purpose GPIOs!
        if port is not None:
            return True, ""
        return False, f"非标准 STM32 通用 GPIO 引脚 ({pin_name})"

    # Exact or token match against generic reserved/power/debug/clock pins
    tokens = [tok for tok in re.split(r"[/\s,;|]+", u) if tok]
    if any(tok in _GENERIC_BLOCKED_PIN_TOKENS for tok in tokens) or u in ("EN", "CLK", "XTAL_P", "XTAL_N"):
        return False, f"电源/复位/调试/时钟/保留功能引脚 ({pin_name})"
    if any(u.startswith(pfx) for pfx in ("VDD", "VSS", "GND", "AVDD", "DVDD", "VBAT", "VBUS", "SWD", "OSC", "NRST", "BOOT")):
        return False, f"电源或系统控制引脚 ({pin_name})"

    gpio_n = extract_gpio_number(u)
    if family == "esp32_s3":
        if gpio_n is None:
            if any(k in u for k in ("U0TXD", "U0RXD", "TXD0", "RXD0")) and not allow_uart0_pins:
                return False, f"UART0 串口引脚 ({pin_name}) 默认保留给日志/下载"
            return False, f"非通用 GPIO 引脚 ({pin_name})"
        if 26 <= gpio_n <= 32:
            return False, f"GPIO{gpio_n} 被 ESP32-S3 内部 SPI Flash 占用 (GPIO26-32)"
        if 33 <= gpio_n <= 37:
            return False, f"GPIO{gpio_n} 被 ESP32-S3 内部 Octal PSRAM 占用 (GPIO33-37)"
        if gpio_n in (0, 3, 45, 46):
            return False, f"GPIO{gpio_n} 为 ESP32-S3 启动 Strapping 引脚"
        if gpio_n in (19, 20) and usb_used:
            return False, f"GPIO{gpio_n} 被原生 USB D-/D+ 占用 (GPIO19-20)"
        if gpio_n in (43, 44) and not allow_uart0_pins:
            return False, f"GPIO{gpio_n} 为 UART0 TX/RX 默认下载/串口引脚 (GPIO43-44)"
        return True, ""

    if family == "esp32_classic":
        if gpio_n is None:
            return False, f"非通用 GPIO 引脚 ({pin_name})"
        if 6 <= gpio_n <= 11:
            return False, f"GPIO{gpio_n} 被经典 ESP32 内部 SPI Flash 占用 (GPIO6-11)"
        if gpio_n in (0, 2, 5, 12, 15):
            return False, f"GPIO{gpio_n} 为 ESP32 启动 Strapping 引脚"
        if 34 <= gpio_n <= 39 and signal_direction.lower() != "input":
            return False, f"GPIO{gpio_n} 为只读输入引脚 (GPIO34-39 无输出驱动能力)"
        return True, ""

    # Generic MCU (RP2040 / nRF52 / GD32 / etc.)
    if any(k in u for k in ("USB_DP", "USB_DM", "USB_D+", "USB_D-")):
        return False, f"USB 专用引脚 ({pin_name})"
    if re.match(r"^(?:P[A-K]\d{1,2}|G?P?IO_?\d{1,2}|D\d{1,2}|A\d{1,2}|PIN_?\d+)", u) or gpio_n is not None:
        return True, ""
    return False, f"非标准通用 GPIO 引脚 ({pin_name})"


@dataclass
class SafeGpioCandidate:
    pin_number: str
    pin_name: str
    gpio_number: int | None
    pcb_pad_xy: tuple[float, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _compute_signal_target_centroid(
    doc: PcbDocument,
    mcu_cid: str,
    signal_net: str,
    from_pin: str = "",
) -> tuple[float, float] | None:
    """Compute target peripheral pad centroid on `signal_net` (excluding `mcu_cid` pads) for proximity GPIO ranking."""
    unet = (signal_net or "").strip().upper()
    if unet:
        periph_pads = [
            p
            for p in doc.pads.values()
            if p.net_name and p.net_name.strip().upper() == unet and not pad_belongs_to_comp_id(p.id, mcu_cid)
        ]
        if periph_pads:
            cx = sum(p.center_x for p in periph_pads) / len(periph_pads)
            cy = sum(p.center_y for p in periph_pads) / len(periph_pads)
            return (cx, cy)
    fp = (from_pin or "").strip()
    if fp:
        for p in doc.pads.values():
            if pad_belongs_to_comp_id(p.id, mcu_cid) and str(p.num).strip() == fp:
                return (p.center_x, p.center_y)
    return None


def find_safe_idle_gpios(
    doc: PcbDocument,
    mcu_cid: str,
    *,
    allow_uart0_pins: bool = False,
    usb_in_use: bool | None = None,
    signal_direction: str = "bidirectional",
    excluded_pins: set[str] | None = None,
    target_xy: tuple[float, float] | None = None,
    firmware_constraints_path: str | Path | None = None,
    firmware_constraints: dict[str, Any] | None = None,
) -> tuple[str, list[SafeGpioCandidate], list[str]]:
    """Return (mcu_family, safe_idle_candidates, blocked_reasons_summary) for mcu_cid."""
    comp_pins, _ = _build_comp_net_maps(doc)
    family = _detect_mcu_family(doc, mcu_cid)
    is_f1_pd01 = _is_stm32f1_osc_pd01_device(doc, mcu_cid) if family == "stm32" else False
    usb_used = _is_usb_used_on_board(doc, mcu_cid) if usb_in_use is None else bool(usb_in_use)
    pmeta = doc.component_pin_meta.get(mcu_cid, {})
    has_named_pmeta = any(bool(str(v.get("name") or "").strip()) for v in pmeta.values())
    fb_48 = infer_stm32_48pin_table(_comp_full_upper(doc.components[mcu_cid])) if (family == "stm32" and mcu_cid in doc.components) else None
    excl = {str(p).strip() for p in (excluded_pins or set())}

    fw_cons = firmware_constraints
    if fw_cons is None and firmware_constraints_path is not None:
        from .fw_pinmux_sync import build_hardware_remap_constraints_from_firmware

        fw_cons = build_hardware_remap_constraints_from_firmware(firmware_constraints_path)
    fw_locked_canon: set[str] = set()
    fw_pin_to_sig: dict[str, str] = {}
    fw_fam = ""
    canon_fn = None
    if isinstance(fw_cons, dict):
        from .fw_pinmux_sync import canonicalize_pin_name

        canon_fn = canonicalize_pin_name
        fw_fam = str(
            fw_cons.get("mcu_family")
            or (
                "STM32F4"
                if family == "stm32"
                else (
                    "ESP32-S3"
                    if family in ("esp32_s3", "esp32s3")
                    else ("ESP32-C3" if family in ("esp32_c3", "esp32c3") else ("ESP32" if family == "esp32" else ""))
                )
            )
        )
        for raw_p in fw_cons.get("locked_pins") or []:
            sp = str(raw_p).strip()
            if sp:
                fw_locked_canon.add(canon_fn(sp, fw_fam).upper())
                fw_locked_canon.add(sp.upper())
        for raw_k, raw_v in (fw_cons.get("pin_to_signal") or {}).items():
            sk = str(raw_k).strip()
            if sk:
                fw_pin_to_sig[canon_fn(sk, fw_fam).upper()] = str(raw_v)
                fw_pin_to_sig[sk.upper()] = str(raw_v)

    def _pin_canon_tokens(raw_name: str) -> set[str]:
        toks: set[str] = set()
        if canon_fn is None:
            return toks
        parts = [raw_name] + [t.strip() for t in re.split(r"[/|,\s]+", raw_name) if t.strip()]
        for part in parts:
            cp = canon_fn(part, fw_fam).upper()
            if cp:
                toks.add(cp)
            toks.add(part.upper())
        if (gnum := extract_gpio_number(raw_name)) is not None:
            toks.add(f"GPIO{gnum}")
        if (st_p := extract_stm32_port_pin(raw_name)) is not None:
            toks.add(st_p.upper())
        return toks

    pad_xy_by_num: dict[str, tuple[float, float]] = {}
    for pad in doc.pads.values():
        if pad_belongs_to_comp_id(pad.id, mcu_cid) and pad.num:
            pad_xy_by_num[str(pad.num).strip()] = (round(pad.center_x, 2), round(pad.center_y, 2))

    candidates: list[SafeGpioCandidate] = []
    blocked_notes: list[str] = []

    pnum_pool = set(pmeta.keys()) | set(comp_pins.get(mcu_cid, {}).keys())
    if not has_named_pmeta and fb_48 is not None:
        pnum_pool |= set(pad_xy_by_num.keys())
    all_pnums = sorted(pnum_pool, key=lambda s: (len(s), s))
    for pnum in all_pnums:
        if pnum in excl:
            continue
        pname = str(pmeta.get(pnum, {}).get("name") or "").strip()
        if not pname and not has_named_pmeta and fb_48 is not None:
            pname = fb_48.get(pnum, "")
        if not pname:
            continue
        if _is_pin_occupied(doc, mcu_cid, pnum, comp_pins):
            blocked_notes.append(f"#{pnum}({pname}): 已被占用")
            continue
        if canon_fn is not None:
            ptoks = _pin_canon_tokens(pname)
            hit_lock = next((tk for tk in ptoks if tk in fw_locked_canon), None)
            if hit_lock is not None:
                sig_note = fw_pin_to_sig.get(hit_lock, "locked")
                blocked_notes.append(f"#{pnum}({pname}): 固件已锁定 ({sig_note})")
                continue
            hit_sig = next((tk for tk in ptoks if tk in fw_pin_to_sig), None)
            if hit_sig is not None:
                blocked_notes.append(f"#{pnum}({pname}): 固件已分配给信号 {fw_pin_to_sig[hit_sig]}")
                continue
        safe, reason = _classify_pin_safety(
            family,
            pname,
            usb_used=usb_used,
            allow_uart0_pins=allow_uart0_pins,
            signal_direction=signal_direction,
            is_stm32f1_osc_pd01=is_f1_pd01,
        )
        if not safe:
            blocked_notes.append(f"#{pnum}({pname}): {reason}")
            continue
        candidates.append(
            SafeGpioCandidate(
                pin_number=pnum,
                pin_name=pname,
                gpio_number=extract_gpio_number(pname),
                pcb_pad_xy=pad_xy_by_num.get(pnum),
            )
        )

    if target_xy is not None and any(c.pcb_pad_xy is not None for c in candidates):
        tx, ty = float(target_xy[0]), float(target_xy[1])
        candidates.sort(
            key=lambda c: (
                round(math.hypot(c.pcb_pad_xy[0] - tx, c.pcb_pad_xy[1] - ty), 3)
                if c.pcb_pad_xy is not None
                else float("inf"),
                c.gpio_number if c.gpio_number is not None else 9999,
                extract_stm32_port_pin(c.pin_name) or c.pin_name,
                len(c.pin_number),
                c.pin_number,
            )
        )
    else:
        candidates.sort(
            key=lambda c: (c.gpio_number if c.gpio_number is not None else 9999, len(c.pin_number), c.pin_number)
        )
    return family, candidates, blocked_notes


def _resolve_mcu_component(doc: PcbDocument, mcu_hint: str | None = None) -> tuple[str, str] | tuple[None, None]:
    comp_pins, _ = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    if mcu_hint:
        want = mcu_hint.strip().upper()
        for cid, comp in doc.components.items():
            if (comp.designator or "").strip().upper() == want or cid.upper() == want:
                return cid, (comp.designator or cid)
    # Pick largest multi-pin IC
    ic_cands = [
        (len(doc.component_pin_meta.get(cid, {}) or comp_pins.get(cid, {})), cid, comp.designator or cid)
        for cid, comp in doc.components.items()
        if roles.get(cid) == "ic"
    ]
    if not ic_cands:
        return None, None
    ic_cands.sort(reverse=True)
    _, best_cid, best_des = ic_cands[0]
    return best_cid, best_des


def _find_pin_by_request(doc: PcbDocument, mcu_cid: str, req: dict[str, Any]) -> tuple[str | None, str, str]:
    """Return (pin_number, pin_name, current_net) matching from_gpio / from_pin / signal_net."""
    comp_pins, _ = _build_comp_net_maps(doc)
    pmeta = doc.component_pin_meta.get(mcu_cid, {})
    pmap = comp_pins.get(mcu_cid, {})
    has_named_pmeta = any(bool(str(v.get("name") or "").strip()) for v in pmeta.values())
    fb_48 = infer_stm32_48pin_table(_comp_full_upper(doc.components[mcu_cid])) if mcu_cid in doc.components else None

    want_pin = str(req.get("from_pin") or req.get("pin") or "").strip()
    want_gpio = req.get("from_gpio")
    want_net = str(req.get("signal_net") or req.get("net") or "").strip()

    for pnum in sorted(set(pmeta.keys()) | set(pmap.keys()), key=lambda s: (len(s), s)):
        pname = str(pmeta.get(pnum, {}).get("name") or "").strip()
        if not pname and not has_named_pmeta and fb_48 is not None:
            pname = fb_48.get(pnum, "")
        net = (pmap.get(pnum) or pmeta.get(pnum, {}).get("net", "")).strip()
        port = extract_stm32_port_pin(pname)
        if want_pin and (
            pnum == want_pin
            or pname.upper() == want_pin.upper()
            or (port is not None and port == want_pin.upper())
        ):
            return pnum, pname, net
        if want_gpio is not None and extract_gpio_number(pname) == int(want_gpio):
            return pnum, pname, net
        if want_net and net and net.upper() == want_net.upper():
            return pnum, pname, net
    return None, "", ""


def build_gpio_remap_reshape_items(
    doc: PcbDocument,
    preflight_report: PreflightReport,
    *,
    remap_requests: list[dict[str, Any]] | None = None,
    new_signal_nets: list[str] | None = None,
    allow_uart0_pins: bool = False,
    usb_in_use: bool | None = None,
    firmware_constraints_path: str | Path | None = None,
    firmware_constraints: dict[str, Any] | None = None,
) -> tuple[list[dict[str, Any]], set[tuple[str, str, str]]]:
    """Generate Scenario C tiered ReshapeItems for pinmux conflicts, explicit remaps, and new peripheral nets."""
    items: list[dict[str, Any]] = []
    covered_keys: set[tuple[str, str, str]] = set()
    allocated_pins_by_mcu: dict[str, set[str]] = {}

    fw_cons = firmware_constraints
    if fw_cons is None and firmware_constraints_path is not None:
        from .fw_pinmux_sync import build_hardware_remap_constraints_from_firmware

        fw_cons = build_hardware_remap_constraints_from_firmware(firmware_constraints_path)
    fw_fam = str((fw_cons or {}).get("mcu_family") or "")
    fw_locked_canon: set[str] = set()
    if isinstance(fw_cons, dict) and (fw_cons.get("locked_pins") or []):
        from .fw_pinmux_sync import canonicalize_pin_name

        for raw_lp in fw_cons.get("locked_pins") or []:
            sp = str(raw_lp).strip()
            if sp:
                fw_locked_canon.add(canonicalize_pin_name(sp, fw_fam).upper())
                fw_locked_canon.add(sp.upper())
    fw_forbidden_dma: set[str] = {
        str(r).strip().upper() for r in ((fw_cons or {}).get("forbidden_dma_requests") or []) if str(r).strip()
    }

    def _match_locked_source_pin(raw_pname: str) -> str | None:
        if not fw_locked_canon:
            return None
        from .fw_pinmux_sync import canonicalize_pin_name

        cand_toks = [raw_pname] + [t.strip() for t in re.split(r"[/|,\s]+", raw_pname) if t.strip()]
        for tk in cand_toks:
            cp = canonicalize_pin_name(tk, fw_fam).upper()
            if cp in fw_locked_canon:
                return cp
            if tk.upper() in fw_locked_canon:
                return tk.upper()
        if (gnum := extract_gpio_number(raw_pname)) is not None and f"GPIO{gnum}" in fw_locked_canon:
            return f"GPIO{gnum}"
        if (stp := extract_stm32_port_pin(raw_pname)) is not None and stp.upper() in fw_locked_canon:
            return stp.upper()
        return None

    def _next_safe_pin(
        mcu_cid: str,
        *,
        signal_net: str = "",
        from_pin: str = "",
        explicit_to_gpio: int | None = None,
        explicit_to_pin: str | None = None,
        direction: str = "bidirectional",
    ) -> tuple[str, SafeGpioCandidate | None, list[str]]:
        used = allocated_pins_by_mcu.setdefault(mcu_cid, set())
        target_xy = _compute_signal_target_centroid(doc, mcu_cid, signal_net, from_pin=from_pin)
        family, cands, blocked = find_safe_idle_gpios(
            doc,
            mcu_cid,
            allow_uart0_pins=allow_uart0_pins,
            usb_in_use=usb_in_use,
            signal_direction=direction,
            excluded_pins=used,
            target_xy=target_xy,
            firmware_constraints=fw_cons,
        )
        chosen: SafeGpioCandidate | None = None
        if explicit_to_pin:
            wp = str(explicit_to_pin).strip()
            chosen = next(
                (
                    c
                    for c in cands
                    if c.pin_number == wp
                    or c.pin_name.upper() == wp.upper()
                    or extract_stm32_port_pin(c.pin_name) == wp.upper()
                ),
                None,
            )
        elif explicit_to_gpio is not None:
            chosen = next((c for c in cands if c.gpio_number == int(explicit_to_gpio)), None)
        elif cands:
            chosen = cands[0]
        if chosen is not None:
            used.add(chosen.pin_number)
        return family, chosen, blocked

    seen_remap_targets: set[tuple[str, str, str]] = set()  # (mcu_cid, from_pin, signal_net)

    _AUTO_REMAP_CODES = (
        "MCU_OCTAL_PSRAM_PIN_CONFLICT",
        "MCU_STRAPPING_PIN_HAZARD",
        "MCU_INTERNAL_FLASH_PIN_CONFLICT",
        "STM32_SWD_DEBUG_PIN_CONFLICT",
        "STM32_JTAG_DEFAULT_PIN_TRAP",
        "STM32_BACKUP_DOMAIN_WEAK_DRIVE",
    )

    # 1. Auto-triggered from Preflight MCU pinmux trap findings
    for f in preflight_report.findings:
        if f.code not in _AUTO_REMAP_CODES:
            continue
        if f.metrics.get("remap_eligible") is False or f.metrics.get("has_crystal"):
            continue
        signal_net = (f.net_name or "").strip()
        if not signal_net or _is_gnd_net(signal_net) or _is_power_net(signal_net):
            continue
        mcu_des = f.designators[0] if f.designators else ""
        mcu_cid, resolved_des = _resolve_mcu_component(doc, mcu_des)
        if not mcu_cid or not resolved_des:
            continue
        from_pin = str(f.metrics.get("pin") or "")
        from_gpio = f.metrics.get("gpio")
        if not from_pin:
            from_pin, from_pname, _ = _find_pin_by_request(
                doc,
                mcu_cid,
                {"from_pin": f.metrics.get("port"), "from_gpio": from_gpio, "signal_net": signal_net},
            )
        else:
            from_pname = str(
                doc.component_pin_meta.get(mcu_cid, {}).get(from_pin, {}).get("name")
                or f.metrics.get("pin_name")
                or f.metrics.get("port")
                or (f"GPIO{from_gpio}" if from_gpio is not None else f"Pin{from_pin}")
            )
        if not from_pin:
            continue
        if (mcu_cid, from_pin, signal_net.upper()) in seen_remap_targets:
            covered_keys.add((f.code, mcu_des.upper(), signal_net.upper()))
            continue

        covered_keys.add((f.code, mcu_des.upper(), signal_net.upper()))
        seen_remap_targets.add((mcu_cid, from_pin, signal_net.upper()))

        if (locked_src := _match_locked_source_pin(from_pname)) is not None:
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "gpio_remap",
                    "title": f"{resolved_des} 引脚 #{from_pin}({from_pname}) 已在固件中锁定，拒绝自动迁移 '{signal_net}'",
                    "plain_summary": (
                        f"主控 {resolved_des} 引脚 #{from_pin}({from_pname}, 网络 '{signal_net}') 命中了 {f.code}，"
                        f"但固件约束已将 {locked_src} 标记为 Locked；如需强行迁移，请通过显式 remap_requests 传入 "
                        f"override_firmware_lock=True 并同步调用 sync_firmware_pinmux 更新固件补丁。"
                    ),
                    "finding_codes": [f.code, "FW_PIN_LOCKED_BY_FIRMWARE"],
                    "designators": [resolved_des],
                    "nets": [signal_net],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {
                        "mcu": resolved_des,
                        "from_pin": from_pin,
                        "from_pin_name": from_pname,
                        "signal_net": signal_net,
                        "firmware_locked_pin": locked_src,
                    },
                    "adjustable_fields": [],
                }
            )
            continue

        family, cand, blocked = _next_safe_pin(mcu_cid, signal_net=signal_net, from_pin=from_pin)
        if cand is None:
            reserved_desc = (
                "SWD/JTAG/备份域/BOOT/晶振/USB 保留脚"
                if family == "stm32"
                else "Flash/PSRAM/Strapping/UART0 保留脚"
            )
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "gpio_remap",
                    "title": f"{resolved_des} 无可用安全空闲 GPIO 替代 #{from_pin}({from_pname})",
                    "plain_summary": (
                        f"主控 {resolved_des} ({family}) 的引脚 #{from_pin}({from_pname}, 网络 '{signal_net}') 存在冲突，"
                        f"但排查全芯片引脚后剩余 0 个安全空闲 GPIO（其余引脚均已被占用或属于 {reserved_desc}），"
                        f"无法自动重映射，请人工释放其他非关键引脚或调整外设方案。"
                    ),
                    "finding_codes": [f.code, "GPIO_NO_SAFE_IDLE_PIN"],
                    "designators": [resolved_des],
                    "nets": [signal_net],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {
                        "mcu": resolved_des,
                        "from_pin": from_pin,
                        "from_pin_name": from_pname,
                        "signal_net": signal_net,
                        "blocked_summary": blocked[:12],
                    },
                    "adjustable_fields": [],
                    "risk_note": f"安全边界：零空闲可用 GPIO 时严禁强制占用 {reserved_desc} 或已占用引脚。",
                }
            )
            continue

        items.append(
            {
                "tier": "P0_CRITICAL" if f.severity == "CRITICAL" else "P1_RECOMMENDED",
                "domain": "gpio_remap",
                "title": f"自动重映射 {resolved_des} 引脚 #{from_pin}({from_pname}) -> #{cand.pin_number}({cand.pin_name}) [{signal_net}]",
                "plain_summary": (
                    f"主控 {resolved_des} 当前把信号 '{signal_net}' 接在了危险/冲突引脚 #{from_pin}({from_pname})；"
                    f"确认后将联动修改原理图连线、先清除旧焊盘连线与 PAD_NET 再把信号迁移至安全空闲引脚 #{cand.pin_number}({cand.pin_name})，"
                    f"并同步更新 PCB 走线（若密集受阻则保留飞线并在 ECO.md 标注）和固件头文件 board_pins.h。"
                ),
                "finding_codes": [f.code],
                "designators": [resolved_des],
                "nets": [signal_net],
                "automatable": True,
                "selected_by_default": True,
                "execution_mode": "gpio_remap",
                "params": {
                    "mcu": resolved_des,
                    "mcu_cid": mcu_cid,
                    "from_pin": from_pin,
                    "from_pin_name": from_pname,
                    "to_pin": cand.pin_number,
                    "to_pin_name": cand.pin_name,
                    "to_gpio": cand.gpio_number,
                    "signal_net": signal_net,
                    "reason": f.message,
                },
                "adjustable_fields": ["to_pin", "signal_net"],
                "risk_note": "改线后若局部布线受阻，PCB 会保留干净的 PAD_NET 飞线并写入 ECO.md 提示手拉微调。",
            }
        )

    # 2. Explicit remap_requests
    for req in remap_requests or []:
        if not isinstance(req, dict):
            continue
        mcu_cid, resolved_des = _resolve_mcu_component(doc, req.get("mcu"))
        if not mcu_cid or not resolved_des:
            continue
        from_pin, from_pname, cur_net = _find_pin_by_request(doc, mcu_cid, req)
        signal_net = str(req.get("signal_net") or req.get("net") or cur_net or "").strip()
        if not from_pin or not signal_net:
            continue
        if (mcu_cid, from_pin, signal_net.upper()) in seen_remap_targets:
            continue
        seen_remap_targets.add((mcu_cid, from_pin, signal_net.upper()))

        if fw_locked_canon and not bool(req.get("override_firmware_lock")):
            if (src_canon := _match_locked_source_pin(from_pname)) is not None:
                items.append(
                    {
                        "tier": "MANUAL_REVIEW",
                        "domain": "gpio_remap",
                        "title": f"{resolved_des} 引脚 #{from_pin}({from_pname}) 已在固件中锁定，拒绝自动迁移 '{signal_net}'",
                        "plain_summary": (
                            f"固件约束已将 {src_canon} ({signal_net}) 标记为 Locked；如需强行迁移，请显式传入 "
                            f"override_firmware_lock=True 并同步调用 sync_firmware_pinmux 更新固件补丁。"
                        ),
                        "finding_codes": ["FW_PIN_LOCKED_BY_FIRMWARE"],
                        "designators": [resolved_des],
                        "nets": [signal_net],
                        "automatable": False,
                        "selected_by_default": False,
                        "execution_mode": "manual_only",
                        "params": {
                            "mcu": resolved_des,
                            "from_pin": from_pin,
                            "from_pin_name": from_pname,
                            "signal_net": signal_net,
                            "firmware_locked_pin": src_canon,
                        },
                        "adjustable_fields": [],
                    }
                )
                continue

        dma_warn = ""
        req_dma_tok = str(req.get("dma_request") or "").strip().upper()
        if fw_forbidden_dma:
            sig_u = signal_net.upper()
            hit_dma = [r for r in sorted(fw_forbidden_dma) if (req_dma_tok and r == req_dma_tok) or (r in sig_u)]
            if hit_dma:
                dma_warn = f"注意：固件现有 DMA 占用与 {', '.join(hit_dma)} 冲突，迁移前请核对 DMA Stream/Channel。"

        family, cand, blocked = _next_safe_pin(
            mcu_cid,
            signal_net=signal_net,
            from_pin=from_pin,
            explicit_to_gpio=req.get("to_gpio"),
            explicit_to_pin=req.get("to_pin"),
            direction=str(req.get("direction") or "bidirectional"),
        )
        if cand is None:
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "gpio_remap",
                    "title": f"{resolved_des} 请求迁移 '{signal_net}' 但无安全空闲 GPIO",
                    "plain_summary": f"主控 {resolved_des} ({family}) 没有满足安全规则的空闲 GPIO 可用于重映射 '{signal_net}'。",
                    "finding_codes": ["GPIO_NO_SAFE_IDLE_PIN"],
                    "designators": [resolved_des],
                    "nets": [signal_net],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {"mcu": resolved_des, "from_pin": from_pin, "signal_net": signal_net, "blocked_summary": blocked[:12]},
                    "adjustable_fields": [],
                }
            )
            continue

        items.append(
            {
                "tier": "P0_CRITICAL",
                "domain": "gpio_remap",
                "title": f"按需迁移 {resolved_des} #{from_pin}({from_pname}) -> #{cand.pin_number}({cand.pin_name}) [{signal_net}]",
                "plain_summary": (
                    f"按改版需求将 {resolved_des} 的 '{signal_net}' 从 #{from_pin}({from_pname}) 迁至安全空闲脚 #{cand.pin_number}({cand.pin_name})，"
                    f"同步更新原理图、PCB 铜皮/PAD_NET 与 board_pins.h。"
                ),
                "finding_codes": ["GPIO_EXPLICIT_REMAP"],
                "designators": [resolved_des],
                "nets": [signal_net],
                "automatable": True,
                "selected_by_default": True,
                "execution_mode": "gpio_remap",
                "params": {
                    "mcu": resolved_des,
                    "mcu_cid": mcu_cid,
                    "from_pin": from_pin,
                    "from_pin_name": from_pname,
                    "to_pin": cand.pin_number,
                    "to_pin_name": cand.pin_name,
                    "to_gpio": cand.gpio_number,
                    "signal_net": signal_net,
                    "reason": str(req.get("reason") or "工程师显式请求重映射"),
                    **({"firmware_dma_warning": dma_warn} if dma_warn else {}),
                },
                "adjustable_fields": ["to_pin", "signal_net"],
                **({"risk_note": dma_warn} if dma_warn else {}),
            }
        )

    # 3. Interface expansion (`new_signal_nets`)
    for raw_net in new_signal_nets or []:
        sig_net = str(raw_net or "").strip()
        if not sig_net:
            continue
        mcu_cid, resolved_des = _resolve_mcu_component(doc, None)
        if not mcu_cid or not resolved_des:
            continue
        family, cand, blocked = _next_safe_pin(mcu_cid, signal_net=sig_net)
        if cand is None:
            items.append(
                {
                    "tier": "MANUAL_REVIEW",
                    "domain": "gpio_remap",
                    "title": f"扩接口 '{sig_net}' 失败：{resolved_des} 已无安全空闲 GPIO",
                    "plain_summary": f"为新增接口信号 '{sig_net}' 分配引脚时，主控 {resolved_des} ({family}) 已无安全空闲 GPIO。",
                    "finding_codes": ["GPIO_NO_SAFE_IDLE_PIN"],
                    "designators": [resolved_des],
                    "nets": [sig_net],
                    "automatable": False,
                    "selected_by_default": False,
                    "execution_mode": "manual_only",
                    "params": {"mcu": resolved_des, "signal_net": sig_net, "blocked_summary": blocked[:12]},
                    "adjustable_fields": [],
                }
            )
            continue

        items.append(
            {
                "tier": "P1_RECOMMENDED",
                "domain": "gpio_remap",
                "title": f"扩接口分配安全引脚 {resolved_des} #{cand.pin_number}({cand.pin_name}) -> '{sig_net}'",
                "plain_summary": (
                    f"为新增扩展信号 '{sig_net}' 自动挑选安全空闲引脚 {resolved_des} #{cand.pin_number}({cand.pin_name})，"
                    f"同步写入原理图网络桩、PCB PAD_NET 与 board_pins.h。"
                ),
                "finding_codes": ["GPIO_INTERFACE_EXPANSION"],
                "designators": [resolved_des],
                "nets": [sig_net],
                "automatable": True,
                "selected_by_default": True,
                "execution_mode": "gpio_remap",
                "params": {
                    "mcu": resolved_des,
                    "mcu_cid": mcu_cid,
                    "from_pin": "",
                    "from_pin_name": "",
                    "to_pin": cand.pin_number,
                    "to_pin_name": cand.pin_name,
                    "to_gpio": cand.gpio_number,
                    "signal_net": sig_net,
                    "reason": "扩展新外设接口信号",
                },
                "adjustable_fields": ["to_pin", "signal_net"],
            }
        )

    return items, covered_keys


def _find_pcb_pad(doc: PcbDocument, mcu_cid: str, pin_num: str) -> PadPrimitive | None:
    from ..eprj3.parser import pad_belongs_to_comp_id

    want = str(pin_num).strip()
    for pad in doc.pads.values():
        if pad_belongs_to_comp_id(pad.id, mcu_cid) and str(pad.num).strip() == want:
            return pad
    return None


def _disconnect_old_pad_traces(
    doc: PcbDocument,
    pcb_patcher: SafeEpcb2Patcher,
    old_pad: PadPrimitive,
    signal_net: str,
) -> tuple[list[str], list[tuple[float, float, int]]]:
    """Delete copper trace segments touching `old_pad` BEFORE clearing PAD_NET; return (deleted_ids, junction_anchors)."""
    deleted_ids: list[str] = []
    anchors: list[tuple[float, float, int]] = []
    old_pad_geom = pad_to_geometry(old_pad).buffer(2.5)
    unet = signal_net.strip().upper()
    pad_layers = set(doc.copper_layer_ids() or [1, 2]) if (old_pad.layer_id == 12 or old_pad.hole is not None) else {old_pad.layer_id}

    other_net_pads = [
        p for p in doc.pads.values()
        if p.id != old_pad.id and p.net_name.strip().upper() == unet
    ]

    for ln in list(doc.lines.values()):
        if ln.net_name.strip().upper() != unet or ln.layer_id not in pad_layers:
            continue
        seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
        d_start = math.hypot(ln.start_x - old_pad.center_x, ln.start_y - old_pad.center_y)
        d_end = math.hypot(ln.end_x - old_pad.center_x, ln.end_y - old_pad.center_y)
        touches_endpoint = min(d_start, d_end) <= 10.0
        touches_geom = line_to_geometry(ln).intersects(old_pad_geom)
        if not (touches_endpoint or touches_geom):
            continue

        # Preserve any segment that directly connects two OTHER pads without terminating at old_pad
        if not touches_endpoint:
            start_near_other = any(math.hypot(ln.start_x - op.center_x, ln.start_y - op.center_y) <= 12.0 for op in other_net_pads)
            end_near_other = any(math.hypot(ln.end_x - op.center_x, ln.end_y - op.center_y) <= 12.0 for op in other_net_pads)
            if start_near_other and end_near_other:
                continue

        # Record the far endpoint as a potential reconnection junction
        if d_start <= d_end:
            anchors.append((ln.end_x, ln.end_y, ln.layer_id))
        else:
            anchors.append((ln.start_x, ln.start_y, ln.layer_id))
        pcb_patcher.delete_line(ln.id)
        doc.lines.pop(ln.id, None)
        deleted_ids.append(ln.id)

    return deleted_ids, anchors


def _route_collision_safe_trace(
    doc: PcbDocument,
    pcb_patcher: SafeEpcb2Patcher,
    new_pad: PadPrimitive,
    target_xy: tuple[float, float],
    signal_net: str,
    *,
    width_mil: float = 8.0,
    min_clearance_mil: float = 5.5,
) -> list[str]:
    """Attempt collision-safe Manhattan/45°/detour trace from new_pad to target_xy; return created line IDs or []."""
    sx, sy = new_pad.center_x, new_pad.center_y
    tx, ty = target_xy
    if math.hypot(tx - sx, ty - sy) < 2.0:
        return []

    copper_layers = doc.copper_layer_ids() or [1, 2]
    layer_id = copper_layers[0] if (new_pad.layer_id == 12 or new_pad.hole is not None) else new_pad.layer_id
    foreign_obs = _build_foreign_obstacles(doc, ignore_nets={signal_net}, layer_id=layer_id)
    keepout_polys = []
    for rg in doc.regions.values():
        if rg.layer_id in (layer_id, 0, 12) and rg.prohibits_tracks:
            g = parse_complex_polygon(rg.path)
            if g is not None and not g.is_empty:
                keepout_polys.append(g)
    if keepout_polys:
        ko_u = unary_union(keepout_polys)
        foreign_obs = ko_u if foreign_obs.is_empty else foreign_obs.union(ko_u)

    board_poly = _board_bounds_polygon(doc)
    safe_board = board_poly.buffer(-10.0) if board_poly is not None else None

    def _path_ok(pts: list[tuple[float, float]]) -> bool:
        for i in range(len(pts) - 1):
            p0, p1 = pts[i], pts[i + 1]
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.5:
                continue
            ls = LineString([p0, p1])
            if safe_board is not None and not safe_board.contains(ls):
                return False
            buf = ls.buffer(width_mil / 2.0, cap_style="round")
            if not foreign_obs.is_empty and buf.distance(foreign_obs) < min_clearance_mil:
                return False
        return True

    # Candidate paths: direct, L-shapes, 45-deg doglegs, and lateral detours
    candidates: list[list[tuple[float, float]]] = [
        [(sx, sy), (tx, ty)],
        [(sx, sy), (tx, sy), (tx, ty)],
        [(sx, sy), (sx, ty), (tx, ty)],
    ]
    dx, dy = tx - sx, ty - sy
    if abs(dx) > 5.0 and abs(dy) > 5.0:
        d_m = min(abs(dx), abs(dy))
        sx_sign = 1.0 if dx > 0 else -1.0
        sy_sign = 1.0 if dy > 0 else -1.0
        candidates.append([(sx, sy), (sx + sx_sign * d_m, sy + sy_sign * d_m), (tx, ty)])
        candidates.append([(sx, sy), (tx - sx_sign * d_m, ty - sy_sign * d_m), (tx, ty)])
    for off in (30.0, -30.0, 60.0, -60.0, 95.0, -95.0, 140.0, -140.0):
        candidates.append([(sx, sy), (sx, sy + off), (tx, sy + off), (tx, ty)])
        candidates.append([(sx, sy), (sx + off, sy), (sx + off, ty), (tx, ty)])

    for pts in candidates:
        if _path_ok(pts):
            created_ids: list[str] = []
            for i in range(len(pts) - 1):
                p0, p1 = pts[i], pts[i + 1]
                if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 0.5:
                    continue
                lid = pcb_patcher.add_line(signal_net, layer_id, p0[0], p0[1], p1[0], p1[1], width_mil)
                doc.lines[lid] = LinePrimitive(
                    id=lid,
                    ticket=doc.max_ticket + 1,
                    net_name=signal_net,
                    layer_id=layer_id,
                    start_x=round(p0[0], 4),
                    start_y=round(p0[1], 4),
                    end_x=round(p1[0], 4),
                    end_y=round(p1[1], 4),
                    width=width_mil,
                )
                created_ids.append(lid)
            return created_ids
    return []


def _detach_sch_pin(sch_patcher: SafeEschPatcher, comp_des: str, pin_number: str, signal_net: str) -> None:
    """Cleanly detach `pin_number` on `comp_des` from `signal_net` in schematic without breaking siblings."""
    sch_doc = sch_patcher.doc
    comp = sch_doc.get_component(comp_des)
    if comp is None:
        return
    pin_obj, tip = sch_doc.get_component_pin_info(comp.id, pin_number)
    if pin_obj is None or tip is None:
        return
    px, py = tip
    pid = comp.page_uuid or sch_patcher._default_page_uuid

    # Clear pin NET override if present
    if pin_obj.pin_id in comp.pin_attrs and "NET" in comp.pin_attrs[pin_obj.pin_id]:
        sch_patcher._set_pin_net_override(comp, pin_obj, "", pid)

    for wg in list(sch_doc.wires.values()):
        if pid and wg.page_uuid and wg.page_uuid != pid:
            continue
        for seg in list(wg.segments):
            if not _point_on_segment(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.5):
                continue
            other_hits = []
            for ep_x, ep_y in ((seg.start_x, seg.start_y), (seg.end_x, seg.end_y)):
                other_hits.extend(sch_patcher._find_other_pins_at(ep_x, ep_y, comp.id, pin_obj.pin_id, pid, tol=0.5))
            if len(wg.segments) <= 1 and not other_hits:
                sch_patcher.delete_wire(wg.id)
            else:
                sch_patcher.delete_wire_segment(seg.id, page_uuid=pid)
                # Preserve signal_net on any sibling electrical pin at the other endpoint
                for sib_comp, sib_pin, (sx, sy) in other_hits:
                    if not sib_comp.is_net_flag and signal_net and not sch_doc.resolve_net_at_point(sx, sy, page_uuid=pid):
                        stub_end = (round(sx + 20.0, 4), round(sy, 4))
                        sch_patcher.add_wire([(sx, sy), stub_end], net_name=signal_net, page_uuid=pid)


def apply_gpio_remap_item(
    doc: PcbDocument,
    sch_doc: SchematicDocument | None,
    pcb_patcher: SafeEpcb2Patcher,
    sch_patcher: SafeEschPatcher | None,
    params: dict[str, Any],
) -> dict[str, Any]:
    """Execute linked SCH + PCB GPIO remap (trace cleanup BEFORE clearing PAD_NET, then assign & route)."""
    mcu_des = str(params.get("mcu") or "").strip()
    mcu_cid = str(params.get("mcu_cid") or "").strip()
    if not mcu_cid or mcu_cid not in doc.components:
        mcu_cid, mcu_des = _resolve_mcu_component(doc, mcu_des)
    if not mcu_cid:
        raise ValueError(f"MCU component not found for GPIO remap: {mcu_des}")

    from_pin = str(params.get("from_pin") or "").strip()
    to_pin = str(params.get("to_pin") or "").strip()
    signal_net = str(params.get("signal_net") or "").strip()
    if not to_pin or not signal_net:
        raise ValueError(f"GPIO remap requires to_pin and signal_net (got to_pin={to_pin!r}, signal_net={signal_net!r})")

    # 1. Schematic linked update
    sch_updated = False
    if sch_patcher is not None and sch_doc is not None and sch_doc.get_component(mcu_des) is not None:
        if from_pin:
            _detach_sch_pin(sch_patcher, mcu_des, from_pin, signal_net)
        sch_patcher.remap_pin_net(mcu_des, to_pin, "", signal_net)
        sch_updated = True

    # 2. PCB linked update (STRICT ORDER: delete old traces -> clear old PAD_NET -> set new PAD_NET -> route)
    deleted_line_ids: list[str] = []
    junction_anchors: list[tuple[float, float, int]] = []
    if from_pin:
        old_pad = _find_pcb_pad(doc, mcu_cid, from_pin)
        if old_pad is not None:
            deleted_line_ids, junction_anchors = _disconnect_old_pad_traces(doc, pcb_patcher, old_pad, signal_net)
        pcb_patcher.update_pad_net(mcu_cid, from_pin, pad_eid="", new_net="")

    pcb_patcher.update_pad_net(mcu_cid, to_pin, pad_eid="", new_net=signal_net)

    new_pad = _find_pcb_pad(doc, mcu_cid, to_pin)
    created_line_ids: list[str] = []
    created_via_ids: list[str] = []
    ratline_warning = ""
    if new_pad is not None:
        unet = signal_net.upper()
        peer_pads = [
            p for p in doc.pads.values()
            if p.id != new_pad.id and p.net_name.strip().upper() == unet
        ]
        target_xy: tuple[float, float] | None = None
        target_layer = 1
        if junction_anchors:
            best_anc = min(junction_anchors, key=lambda a: math.hypot(a[0] - new_pad.center_x, a[1] - new_pad.center_y))
            target_xy = (best_anc[0], best_anc[1])
            target_layer = int(best_anc[2])
        elif peer_pads:
            best_peer = min(peer_pads, key=lambda p: math.hypot(p.center_x - new_pad.center_x, p.center_y - new_pad.center_y))
            target_xy = (best_peer.center_x, best_peer.center_y)
            target_layer = 1 if (best_peer.layer_id == 12 or best_peer.hole is not None) else best_peer.layer_id

        if target_xy is not None:
            created_line_ids = _route_collision_safe_trace(doc, pcb_patcher, new_pad, target_xy, signal_net)
            if not created_line_ids:
                # Stage-2 Fallback: invoke PhysicsAwareAStarRouter (45° multi-layer A* with automatic layer-crossing vias)
                try:
                    from .layout_router import PhysicsAwareAStarRouter, commit_route_to_doc_and_patcher

                    copper_lids = doc.copper_layer_ids() or [1, 2]
                    start_layer = target_layer if (new_pad.layer_id == 12 or new_pad.hole is not None) else new_pad.layer_id
                    if start_layer not in copper_lids:
                        start_layer = copper_lids[0]
                    if target_layer not in copper_lids:
                        target_layer = copper_lids[0]
                    pad_margin = 320.0
                    roi = (
                        min(new_pad.center_x, target_xy[0]) - pad_margin,
                        min(new_pad.center_y, target_xy[1]) - pad_margin,
                        max(new_pad.center_x, target_xy[0]) + pad_margin,
                        max(new_pad.center_y, target_xy[1]) + pad_margin,
                    )
                    astar = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=10.0,
                        routing_layers="auto",
                        min_clearance_mil=6.0,
                        roi_bbox=roi,
                    )
                    r_astar = astar.route_two_points(
                        signal_net,
                        (new_pad.center_x, new_pad.center_y),
                        start_layer,
                        target_xy,
                        target_layer,
                        trace_width_mil=8.0,
                        allow_vias=True,
                    )
                    if r_astar.get("routed"):
                        lids_a, vids_a = commit_route_to_doc_and_patcher(doc, pcb_patcher, r_astar)
                        created_line_ids.extend(lids_a)
                        created_via_ids.extend(vids_a)
                except (ValueError, RuntimeError, IndexError, KeyError) as exc:
                    ratline_warning = (
                        f"GPIO 重映射提示：{mcu_des} 新引脚 #{to_pin} ('{signal_net}') A* 自动布线异常 ({exc})，"
                        f"已安全写入 PAD_NET 飞线，请在嘉立创EDA中手动微调拉线连通至 ({target_xy[0]:.1f}, {target_xy[1]:.1f}) mil。"
                    )
            if not created_line_ids and not ratline_warning:
                ratline_warning = (
                    f"GPIO 重映射提示：{mcu_des} 新引脚 #{to_pin} ('{signal_net}') 周围高密度障碍阻挡自动走线，"
                    f"已安全写入 PAD_NET 飞线，请在嘉立创EDA中手动微调拉线连通至 ({target_xy[0]:.1f}, {target_xy[1]:.1f}) mil。"
                )

    return {
        "mcu": mcu_des,
        "from_pin": from_pin,
        "to_pin": to_pin,
        "signal_net": signal_net,
        "sch_updated": sch_updated,
        "deleted_line_ids": deleted_line_ids,
        "created_line_ids": created_line_ids,
        "created_via_ids": created_via_ids,
        "routed": bool(created_line_ids),
        "ratline_warning": ratline_warning,
    }
