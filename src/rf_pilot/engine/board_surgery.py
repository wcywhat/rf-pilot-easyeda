"""Board-Level Autonomous Surgery, MCU Pinmux Trap Auditor, Firmware `board_pins.h` & `ECO.md` Generator.

Bridges the gap between whole-board diagnosis and actionable engineering revision (AI 辅助工程改版):
1. `audit_mcu_pinmux_traps`: Datasheet-verified MCU special pin traps (e.g. ESP32-S3 N16R8/N8R8 Octal PSRAM
   internal occupation of GPIO35/36/37, VDD_SPI 1.8V strapping trap on GPIO45, ESP32 Flash GPIO6..11).
2. `generate_firmware_pin_header`: Exports ready-to-compile `board_pins.h` C macros from real MCU pin-net wiring.
3. `apply_board_level_surgery`: Collision-safe board-wide repairs beyond single RF traces:
   - All-layer `PROHIBIT` copper/track keepout cutouts for onboard PCB-antenna modules (ESP32-WROOM, etc.);
   - Obstacle-aware power trunk widening for `POWER_TRUNK_NECKDOWN` rails;
   - Companion ground return-path `SUTURE` vias for single-ended high-speed clock layer transitions;
   - Optional physical dielectric stackup (`LAYER_PHYS`) write-back into `.epcb2`;
   - Produces `ECO.md` (with real LCSC `Cxxxxxx` BOM replacement candidates), `board_pins.h`, SVG `report.html`,
     and `live_canvas_operations` for real-time execution on an open EasyEDA window.
"""

from __future__ import annotations

import csv
import json
import math
import re
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable, search_lcsc_components
from rf_pilot.eprj3.geometry import build_layer_copper_geometry, is_ground_net_name, parse_complex_polygon
from rf_pilot.eprj3.parser import MIL_TO_MM, ComponentPrimitive, PcbDocument, SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from rf_pilot.physics.stackups import JLCPCB_STACKUPS
from rf_pilot.report.html_report import generate_preflight_html_report
from .analyzer import PCB_ANTENNA_MODULE_KEYWORDS
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .grounding_si import audit_high_speed_return_paths
from .pi_emc import _is_gnd_net, _is_power_net, check_power_trunk_capacity
from .preflight import PreflightFinding, PreflightReport, _match_pad_to_comp, run_preflight_audit
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import classify_component_role, parse_resistance_ohm


# ---------------------------------------------------------------------------
# 1. Datasheet-Verified MCU Special Pin Traps & Firmware `board_pins.h`
# ---------------------------------------------------------------------------
def _extract_gpio_number(pin_name: str) -> int | None:
    """Extract canonical GPIO index from pin names like 'IO35', 'GPIO36', 'IO0/BOOT', 'MTDO/IO40'."""
    u = pin_name.strip().upper()
    m = re.search(r"(?:^|/|_)G?P?IO(\d{1,2})(?:\b|/|_|[^0-9])", u)
    if m:
        return int(m.group(1))
    m2 = re.match(r"^IO(\d{1,2})$", u)
    if m2:
        return int(m2.group(1))
    return None


def audit_mcu_pinmux_traps(doc: PcbDocument) -> list[PreflightFinding]:
    """Check MCU modules/SoCs for datasheet-prohibited pin usages & strapping pull-up traps."""
    findings: list[PreflightFinding] = []
    if not doc.components:
        return findings

    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}

    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if roles.get(cid) != "ic":
            continue
        des = comp.designator or cid
        dev_u = _extract_device_name(comp).upper()
        lcsc_name_u = str(comp.attrs.get("LCSC Part Name") or "").upper()
        full_u = f"{dev_u} {lcsc_name_u}"

        is_esp32s3 = "ESP32-S3" in full_u or "ESP32S3" in full_u
        has_octal_psram = is_esp32s3 and bool(re.search(r"(?:N\d+R8|N\d+R16|-R8\b|-R16\b)", full_u))
        is_classic_esp32 = ("ESP32-WROOM-32" in full_u or "ESP32-D0WD" in full_u) and not is_esp32s3

        if not (is_esp32s3 or is_classic_esp32):
            continue

        pmeta = doc.component_pin_meta.get(cid, {})
        pmap = comp_pins.get(cid, {})
        all_pnums = sorted(set(pmeta.keys()) | set(pmap.keys()), key=lambda s: (len(s), s))

        for pn in all_pnums:
            net = (pmap.get(pn) or pmeta.get(pn, {}).get("net", "")).strip()
            pname = str(pmeta.get(pn, {}).get("name") or "").strip()
            if not net or not pname:
                continue
            gpio_n = _extract_gpio_number(pname)
            if gpio_n is None:
                continue

            other_cids = [oc for oc in net_to_comps.get(net, set()) if oc != cid]
            has_traces = bool(doc.net_lines(net) or doc.net_arcs(net))
            if not other_cids and not has_traces:
                continue
            other_des = sorted(
                {
                    doc.components[oc].designator or oc
                    for oc in other_cids
                    if oc in doc.components and roles.get(oc) != "testpoint_or_jumper"
                }
            )

            # Rule 1: ESP32-S3 R8/R16 Octal PSRAM internal GPIO35 / GPIO36 / GPIO37 conflict!
            if has_octal_psram and gpio_n in (35, 36, 37) and other_des:
                findings.append(
                    PreflightFinding(
                        code="MCU_OCTAL_PSRAM_PIN_CONFLICT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"嵌入式主控致命引脚冲突：{des} ({_extract_device_name(comp)}) 内置八线 Octal PSRAM，"
                            f"引脚 #{pn}({pname}/GPIO{gpio_n}) 已被模组内部 PSRAM 总线占用，外部却连接了器件 {other_des} "
                            f"(网络 '{net}')！开启 PSRAM 后必引发总线冲突死机，请改派至空闲 GPIO"
                        ),
                        designators=[des, *other_des[:4]],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                        metrics={"gpio": gpio_n, "pin": pn, "connected_to": other_des},
                    )
                )

            # Rule 2: ESP32-S3 GPIO45 (VDD_SPI voltage strapping) / GPIO46 hard external pull-up trap!
            if is_esp32s3 and gpio_n in (45, 46):
                for oc in other_cids:
                    if roles.get(oc) == "resistor":
                        onets = [n for n in comp_pins.get(oc, {}).values() if n and n != net]
                        if onets and _is_power_net(onets[0]):
                            rv = parse_resistance_ohm(doc.components[oc])
                            if rv is None or rv <= 50_000.0:
                                r_des = doc.components[oc].designator or oc
                                findings.append(
                                    PreflightFinding(
                                        code="MCU_STRAPPING_PIN_HAZARD",
                                        severity="CRITICAL" if gpio_n == 45 else "WARNING",
                                        confidence="CONFIRMED",
                                        category="boot_interface",
                                        message=(
                                            f"ESP32-S3 启动 Strapping 引脚陷阱：{des} 的 GPIO{gpio_n} (网络 '{net}') "
                                            f"被电阻 {r_des} 上拉至电源轨 '{onets[0]}'！"
                                            + (
                                                "GPIO45 上电为高会将内部 VDD_SPI 切换为 1.8V，导致 3.3V Flash/PSRAM 无法启动！"
                                                if gpio_n == 45
                                                else "GPIO46 严禁外部硬上拉，否则影响 ROM 启动模式判定！"
                                            )
                                        ),
                                        designators=[des, r_des],
                                        net_name=net,
                                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                                        metrics={"gpio": gpio_n, "pullup_resistor": r_des, "rail": onets[0]},
                                    )
                                )

            # Rule 3: Classic ESP32 internal SPI Flash pins GPIO6..11 exposed to external circuitry
            if is_classic_esp32 and 6 <= gpio_n <= 11 and other_des:
                findings.append(
                    PreflightFinding(
                        code="MCU_INTERNAL_FLASH_PIN_CONFLICT",
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="boot_interface",
                        message=(
                            f"ESP32 内部 Flash 总线冲突：{des} 的 GPIO{gpio_n} (引脚 #{pn}, 网络 '{net}') "
                            f"直连模组内部 SPI Flash，外部误接了 {other_des}，上电必无法从 Flash 启动！"
                        ),
                        designators=[des, *other_des[:4]],
                        net_name=net,
                        location_mil=(round(comp.x, 1), round(comp.y, 1)),
                    )
                )

    return findings


def generate_firmware_pin_header(doc: PcbDocument) -> str:
    """Generate a ready-to-compile C/C++ `board_pins.h` firmware header from actual PCB MCU wiring."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    project_name = (
        doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem
    )

    lines = [
        "/**",
        f" * @file board_pins.h",
        f" * @brief Auto-generated by RF-Pilot for EasyEDA from PCB netlist ({project_name})",
        " *        Zero manual transcription error — directly reflects physical PCB routing.",
        " */",
        "#pragma once",
        "",
    ]

    macro_used: set[str] = set()
    mcu_count = 0
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if roles.get(cid) != "ic":
            continue
        pmeta = doc.component_pin_meta.get(cid, {})
        pmap = comp_pins.get(cid, {})
        if len(pmeta) + len(pmap) < 8:
            continue
        des = comp.designator or cid
        dev = _extract_device_name(comp)
        mcu_count += 1
        lines.append(f"/* === {des}: {dev} === */")
        all_pnums = sorted(set(pmeta.keys()) | set(pmap.keys()), key=lambda s: (len(s), s))
        for pn in all_pnums:
            net = (pmap.get(pn) or pmeta.get(pn, {}).get("net", "")).strip()
            pname = str(pmeta.get(pn, {}).get("name") or "").strip()
            if not net or _is_gnd_net(net) or _is_power_net(net) or net.startswith("$"):
                continue
            gpio_n = _extract_gpio_number(pname)
            val_tok = str(gpio_n) if gpio_n is not None else f"/* Pin {pn} ({pname or '?'}) */ {pn if pn.isdigit() else 0}"
            clean_net = re.sub(r"[^A-Z0-9]+", "_", net.upper()).strip("_")
            if not clean_net or clean_net[0].isdigit():
                clean_net = f"NET_{clean_net}"
            macro = f"PIN_{clean_net}"
            if macro in macro_used:
                macro = f"PIN_{re.sub(r'[^A-Z0-9]+', '_', des.upper())}_{clean_net}"
            macro_used.add(macro)
            peers = sorted(
                {
                    doc.components[oc].designator or oc
                    for oc in net_to_comps.get(net, set())
                    if oc != cid and oc in doc.components
                }
            )
            peer_comment = f"  // -> {', '.join(peers[:5])} ({pname or 'pin ' + pn})" if peers else f"  // ({pname or 'pin ' + pn})"
            lines.append(f"#define {macro:<32} {val_tok}{peer_comment}")
        lines.append("")

    if mcu_count == 0:
        lines.append("/* No multi-pin MCU/SoC with named GPIO signals detected in this PCB snapshot. */")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 2. Board-Level Multi-Domain Surgical Fixer + LCSC BOM + ECO Generator
# ---------------------------------------------------------------------------
@dataclass
class BoardSurgeryResult:
    project_name: str
    output_epcb2: str
    report_html: str
    eco_markdown_path: str
    firmware_header_path: str
    before_findings_count: int
    after_findings_count: int
    before_critical_count: int
    after_critical_count: int
    bom_csv_path: str = ""
    antenna_keepouts_added: int = 0
    power_segments_widened: int = 0
    hs_return_vias_added: int = 0
    stackup_written: str | None = None
    lcsc_bom_recommendations: list[dict[str, Any]] = field(default_factory=list)
    actions: list[dict[str, Any]] = field(default_factory=list)
    live_canvas_applied: dict[str, Any] | None = None
    live_canvas_operations: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _compute_module_antenna_keepout_targets(doc: PcbDocument) -> list[tuple[str, str, list[tuple[float, float]], list[int]]]:
    """Return [(designator, dev_name, polygon_coords, missing_layer_ids)] for modules needing keepout regions."""
    copper_layers = doc.copper_layer_ids() or [1, 2]
    keepout_polys_by_layer: dict[int, list[Any]] = {}
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane:
            gp = parse_complex_polygon(rg.path)
            if gp is not None and not gp.is_empty:
                if rg.layer_id == 12:
                    for cl in copper_layers:
                        keepout_polys_by_layer.setdefault(cl, []).append(gp)
                else:
                    keepout_polys_by_layer.setdefault(rg.layer_id, []).append(gp)

    pour_nets_by_layer: dict[int, set[str]] = {}
    for pr in doc.pours.values():
        if pr.net_name:
            pour_nets_by_layer.setdefault(pr.layer_id, set()).add(pr.net_name)

    targets: list[tuple[str, str, list[tuple[float, float]], list[int]]] = []
    for comp in doc.components.values():
        dev_str = str(comp.attrs.get("DeviceName") or comp.attrs.get("Name") or "").upper()
        fp_str = str(comp.attrs.get("FootprintName") or "").upper()
        combined = f"{dev_str} {fp_str}"
        if not any(kw in combined for kw in PCB_ANTENNA_MODULE_KEYWORDS):
            continue
        if any(ext_tag in combined for ext_tag in ("WROOM-1U", "WROOM-32U", "WROOM-02U", "-1U-", "-32U")):
            continue

        fp_uuid = str(comp.attrs.get("Footprint") or "")
        pad_bb = doc.footprint_pad_bboxes.get(fp_uuid)
        body_bb = doc.footprint_body_bboxes.get(fp_uuid)
        local_ant_box: Polygon | None = None
        if pad_bb and body_bb:
            px0, py0, px1, py1 = pad_bb
            bx0, by0, bx1, by1 = body_bb
            overhangs = [
                ("+Y", by1 - py1, box(bx0, py1 + 15.0, bx1, by1)),
                ("-Y", py0 - by0, box(bx0, by0, bx1, py0 - 15.0)),
                ("+X", bx1 - px1, box(px1 + 15.0, by0, bx1, by1)),
                ("-X", px0 - bx0, box(bx0, by0, px0 - 15.0, by1)),
            ]
            _, best_ov, cand_box = max(overhangs, key=lambda item: item[1])
            if best_ov >= 120.0:
                local_ant_box = cand_box
        if local_ant_box is None:
            local_ant_box = box(-340.0, 355.0, 340.0, 620.0)

        world_ant = local_ant_box
        if comp.layer_id == 2:
            world_ant = affinity.scale(world_ant, xfact=1.0, yfact=-1.0, origin=(0.0, 0.0))
        if abs(comp.angle) > 1e-6:
            world_ant = affinity.rotate(world_ant, comp.angle, origin=(0.0, 0.0))
        world_ant = affinity.translate(world_ant, xoff=comp.x, yoff=comp.y)
        ant_area = max(world_ant.area, 1.0)

        missing_layers: list[int] = []
        has_any_pour_intrusion = False
        for lid in copper_layers:
            kpolys = keepout_polys_by_layer.get(lid, [])
            has_k = any(kp.intersection(world_ant).area / ant_area >= 0.5 for kp in kpolys)
            if not has_k:
                missing_layers.append(lid)
                for pnet in pour_nets_by_layer.get(lid, set()):
                    cgeom = build_layer_copper_geometry(doc, lid, pnet)
                    if not cgeom.is_empty and cgeom.intersects(world_ant):
                        if cgeom.intersection(world_ant).area / ant_area >= 0.05:
                            has_any_pour_intrusion = True

        if has_any_pour_intrusion and missing_layers:
            coords = [(round(float(x), 3), round(float(y), 3)) for x, y in list(world_ant.exterior.coords)[:-1]]
            targets.append((comp.designator or comp.id, _extract_device_name(comp), coords, missing_layers))
    return targets


def _recommend_lcsc_bom_for_findings(doc: PcbDocument, findings: list[PreflightFinding]) -> list[dict[str, Any]]:
    """Automatically query real LCSC Mall replacement parts for component-value / voltage-rating findings."""
    recs: list[dict[str, Any]] = []
    seen_keys: set[tuple[str, str]] = set()
    des_to_comp = {(c.designator or cid): c for cid, c in doc.components.items()}

    for f in findings:
        des = f.designators[0] if f.designators else ""
        if (f.code, des) in seen_keys:
            continue

        comp = des_to_comp.get(des)
        fp_raw = str((comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "") if comp else "")
        pkg = next((p for p in ("0402", "0603", "0805", "1206") if p in fp_raw), "0603")

        if f.code in ("CAP_VOLTAGE_OVERSTRESS", "CAP_VOLTAGE_DERATING_INSUFFICIENT"):
            seen_keys.add((f.code, des))
            rail_v = float(f.metrics.get("rail_voltage_v") or 12.0)
            req_v = 25.0 if rail_v >= 10.0 else (16.0 if rail_v >= 4.5 else 10.0)
            val_s = str((comp.attrs.get("Value") or "10uF") if comp else "10uF").strip()
            if val_s.startswith("={") or not val_s:
                val_s = "10uF"
            srch = search_lcsc_components(value=val_s, package=pkg, min_voltage_v=req_v, prefer_basic=True, limit=3)
            if not srch.get("candidates") and pkg == "0603":
                srch = search_lcsc_components(value=val_s, package="0805", min_voltage_v=req_v, prefer_basic=True, limit=3)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": des,
                    "net_name": f.net_name,
                    "reason": f"电源轨 '{f.net_name}' (~{rail_v:g}V) 需耐压 ≥ {req_v:g}V 的可靠 MLCC 电容",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
        elif f.code in ("TYPEC_CC1_CC2_SHARED_RESISTOR", "TYPEC_CC_RESISTOR_WRONG_VALUE"):
            seen_keys.add((f.code, des))
            srch = search_lcsc_components(value="5.1kΩ", package=pkg, prefer_basic=True, limit=3)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": des,
                    "net_name": f.net_name,
                    "reason": "USB Type-C Sink 规范要求 CC1 与 CC2 各自独立配置 1 颗 5.1kΩ ±1% 下拉电阻至 GND",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
        elif f.code in ("I2C_PULLUP_MISSING", "I2C_PULLUP_OUT_OF_RANGE") and len(recs) < 6:
            seen_keys.add((f.code, f.net_name))
            srch = search_lcsc_components(value="4.7kΩ", package="0603", prefer_basic=True, limit=2)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": des or f.net_name,
                    "net_name": f.net_name,
                    "reason": f"I2C 开漏总线 '{f.net_name}' 标准外部上拉电阻（4.7kΩ，嘉立创 SMT 基础库免换料费）",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
        elif f.code == "HS_VIA_REF_PLANE_CHANGE_NO_STITCH_CAP" and len(recs) < 8:
            seen_keys.add((f.code, f.net_name))
            srch = search_lcsc_components(value="100nF", package="0402", min_voltage_v=16.0, prefer_basic=True, limit=2)
            recs.append(
                {
                    "finding_code": f.code,
                    "designator": f.net_name,
                    "net_name": f.net_name,
                    "reason": f"高速信号 '{f.net_name}' 异网参考面换层孔旁就近跨接 {f.metrics.get('ref_a')}↔{f.metrics.get('ref_b')} 的高频缝合电容",
                    "search_source": srch.get("source"),
                    "candidates": srch.get("candidates", []),
                }
            )
    return recs


def apply_board_level_surgery(
    doc: PcbDocument,
    output_dir: str | Path,
    *,
    fix_module_antennas: bool = True,
    fix_power_trunks: bool = True,
    fix_hs_return_vias: bool = True,
    write_stackup_name: str | None = None,
    target_power_width_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> BoardSurgeryResult:
    """Execute collision-safe board-level repairs, LCSC BOM matching, `board_pins.h`, and `ECO.md` generation."""
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "patched_project"

    before_rep: PreflightReport = run_preflight_audit(doc)
    patcher = SafeEpcb2Patcher(doc)
    pad_to_comp = _match_pad_to_comp(doc)
    board_poly = _board_bounds_polygon(doc)

    actions: list[dict[str, Any]] = []
    live_ops: dict[str, Any] = {
        "line_width_updates": [],
        "delete_line_ids": [],
        "create_lines": [],
        "create_vias": [],
        "create_keepout_regions": [],
    }

    # 1. Optional physical stackup LAYER_PHYS write-back
    stackup_written: str | None = None
    if write_stackup_name:
        if write_stackup_name not in JLCPCB_STACKUPS:
            raise ValueError(f"Unknown stackup '{write_stackup_name}'. Available: {list(JLCPCB_STACKUPS)}")
        st = JLCPCB_STACKUPS[write_stackup_name]
        pp_mil = st.prepreg_h_mm / MIL_TO_MM
        tot_mil = (1.0 if "0410" in write_stackup_name else (1.2 if "12" in write_stackup_name else 1.6)) / MIL_TO_MM
        written_lids = patcher.write_stackup_layer_phys(
            prepreg_h_mil=pp_mil,
            er=st.er,
            loss_tangent=st.loss_tangent,
            material_label=write_stackup_name,
            total_board_mil=tot_mil,
        )
        if written_lids:
            stackup_written = write_stackup_name
            actions.append(
                {
                    "action": "WRITE_STACKUP_LAYER_PHYS",
                    "detail": f"已将板厂真实叠层 {write_stackup_name} (介质厚 {st.prepreg_h_mm} mm, Er={st.er}) 写入 .epcb2 LAYER_PHYS ({len(written_lids)} 条物理层记录)",
                }
            )

    # 2. Wireless module onboard PCB-antenna all-layer PROHIBIT keepouts
    ant_added = 0
    if fix_module_antennas:
        for des, dev, coords, missing_lids in _compute_module_antenna_keepout_targets(doc):
            for lid in missing_lids:
                patcher.add_keepout_polygon(
                    layer_id=lid,
                    coords=coords,
                    name=f"ANT_KEEPOUT_{des}_L{lid}",
                    prohibit_types=["TRACK", "COPPER", "PLANE"],
                )
                ant_added += 1
            live_ops["create_keepout_regions"].append(
                {
                    "name": f"ANT_KEEPOUT_{des}",
                    "layers": missing_lids,
                    "coords": [[x, y] for x, y in coords],
                }
            )
            actions.append(
                {
                    "action": "ADD_MODULE_ANTENNA_KEEPOUT",
                    "detail": f"已为无线模组 {des} ({dev}) 板载天线辐射区在铜层 {missing_lids} 自动写入全层 PROHIBIT 禁铺铜/禁走线挖空区（重铺铜后自动退回入侵铜皮）",
                }
            )

    # 3. Collision-safe widening of skinny power trunk segments (`POWER_TRUNK_NECKDOWN`)
    pwr_widened = 0
    if fix_power_trunks:
        neckdowns = [it for it in check_power_trunk_capacity(doc, pad_to_comp) if it.code == "POWER_TRUNK_NECKDOWN"]
        flagged_rails = sorted({it.net_name for it in neckdowns if it.net_name})
        obs_cache: dict[tuple[str, int], Any] = {}
        for rail in flagged_rails:
            rail_widened_here = 0
            for ln in list(doc.lines.values()):
                if ln.net_name.upper() != rail.upper() or ln.locked or ln.width >= target_power_width_mil - 0.2:
                    continue
                seg_ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                if seg_ls.length < 18.0:
                    continue
                okey = (rail.upper(), ln.layer_id)
                if okey not in obs_cache:
                    obs_cache[okey] = _build_foreign_obstacles(doc, {ln.net_name}, ln.layer_id)
                f_obs = obs_cache[okey]
                d_obs = float(seg_ls.distance(f_obs)) if not f_obs.is_empty else 999.0
                max_safe_w = 2.0 * (d_obs - min_clearance_mil)
                cand_w = round(min(target_power_width_mil, max_safe_w), 2)
                if cand_w >= ln.width + 1.5 and cand_w >= 14.0:
                    patcher.update_line(ln, width=cand_w)
                    live_ops["line_width_updates"].append({"id": ln.id, "width_mil": cand_w})
                    pwr_widened += 1
                    rail_widened_here += 1
            if rail_widened_here > 0:
                actions.append(
                    {
                        "action": "WIDEN_POWER_TRUNK",
                        "detail": f"电源干路 '{rail}' 共 {rail_widened_here} 段细导线已在确保异网安全间距 ≥ {min_clearance_mil} mil 前提下自动防撞加粗至最高 {target_power_width_mil} mil",
                    }
                )

    # 4. Companion ground return-path SUTURE vias for single-ended high-speed clock layer transitions
    hs_vias_added = 0
    if fix_hs_return_vias:
        hs_issues = [it for it in audit_high_speed_return_paths(doc) if it.code == "HS_VIA_MISSING_RETURN_VIA"]
        copper_layers = doc.copper_layer_ids() or [1, 2]
        placed_pts: list[tuple[float, float]] = [(v.center_x, v.center_y) for v in doc.vias.values()]
        via_rad = 23.622 / 2.0
        for issue in hs_issues:
            if issue.location_mil is None:
                continue
            vx, vy = issue.location_mil
            ref_net = str(issue.metrics.get("ref_net") or "GND")
            all_layer_obs = [_build_foreign_obstacles(doc, {ref_net}, lid) for lid in copper_layers]
            best_pt: tuple[float, float] | None = None
            for radius in (42.0, 54.0, 66.0, 78.0):
                for deg in range(0, 360, 30):
                    rad = math.radians(deg)
                    cx = round(vx + radius * math.cos(rad), 2)
                    cy = round(vy + radius * math.sin(rad), 2)
                    cand_disc = Point(cx, cy).buffer(via_rad + min_clearance_mil)
                    if board_poly is not None and not board_poly.buffer(-15.0).contains(Point(cx, cy)):
                        continue
                    if any(math.hypot(cx - px, cy - py) < 23.622 + min_clearance_mil for px, py in placed_pts):
                        continue
                    if any((not obs.is_empty and obs.intersects(cand_disc)) for obs in all_layer_obs):
                        continue
                    best_pt = (cx, cy)
                    break
                if best_pt is not None:
                    break
            if best_pt is not None:
                patcher.add_stitching_via(best_pt[0], best_pt[1], net_name=ref_net)
                placed_pts.append(best_pt)
                live_ops["create_vias"].append(
                    {"net": ref_net, "x": best_pt[0], "y": best_pt[1], "hole_mil": 11.811, "diameter_mil": 23.622, "suture": True}
                )
                hs_vias_added += 1
                actions.append(
                    {
                        "action": "ADD_HS_RETURN_VIA",
                        "detail": f"已在高速时钟 '{issue.net_name}' 换层孔 ({vx:.1f}, {vy:.1f}) 旁 ({best_pt[0]:.1f}, {best_pt[1]:.1f}) mil 自动补打防撞伴随 '{ref_net}' 回流地过孔",
                    }
                )

    out_epcb2 = patcher.write_to_project(patched_proj_dir)
    after_doc = parse_epcb2(out_epcb2)
    after_rep = run_preflight_audit(after_doc)

    report_html = generate_preflight_html_report(after_doc, after_rep, out_root / "report.html")
    fw_header_text = generate_firmware_pin_header(after_doc)
    fw_header_path = out_root / "board_pins.h"
    fw_header_path.write_text(fw_header_text, encoding="utf-8", newline="\n")

    bom_csv_info = export_jlcpcb_smt_bom_csv(after_doc, out_root / "bom_jlcpcb_smt.csv")
    bom_recs = _recommend_lcsc_bom_for_findings(after_doc, before_rep.findings)

    # Optional live canvas execution in user's open EasyEDA Pro window!
    live_res: dict[str, Any] | None = None
    has_live_ops = any(bool(live_ops[k]) for k in ("line_width_updates", "delete_line_ids", "create_lines", "create_vias", "create_keepout_regions"))
    if apply_to_live_easyeda and has_live_ops:
        cli = LcedaCli()
        live_res = cli.apply_live_canvas_operations(
            live_ops,
            session_id=live_session_id,
            backup_dir=out_root / "live_backup",
            rebuild_copper=True,
            run_drc=True,
            highlight_after=True,
        )

    # Render clean Markdown Engineering Change Order (`ECO.md`)
    eco_path = out_root / "ECO.md"
    eco_md = _render_eco_markdown(
        project_name=before_rep.project_name,
        before_rep=before_rep,
        after_rep=after_rep,
        actions=actions,
        bom_recs=bom_recs,
        out_epcb2=out_epcb2,
        fw_header_path=fw_header_path,
        bom_csv_path=Path(bom_csv_info["bom_csv_path"]),
        live_res=live_res,
    )
    eco_path.write_text(eco_md, encoding="utf-8", newline="\n")

    return BoardSurgeryResult(
        project_name=before_rep.project_name,
        output_epcb2=str(out_epcb2),
        report_html=str(report_html),
        eco_markdown_path=str(eco_path),
        firmware_header_path=str(fw_header_path),
        bom_csv_path=str(bom_csv_info["bom_csv_path"]),
        before_findings_count=len(before_rep.findings),
        after_findings_count=len(after_rep.findings),
        before_critical_count=before_rep.confirmed_critical_count,
        after_critical_count=after_rep.confirmed_critical_count,
        antenna_keepouts_added=ant_added,
        power_segments_widened=pwr_widened,
        hs_return_vias_added=hs_vias_added,
        stackup_written=stackup_written,
        lcsc_bom_recommendations=bom_recs,
        actions=actions,
        live_canvas_applied=live_res,
        live_canvas_operations=live_ops,
    )


def _render_eco_markdown(
    *,
    project_name: str,
    before_rep: PreflightReport,
    after_rep: PreflightReport,
    actions: list[dict[str, Any]],
    bom_recs: list[dict[str, Any]],
    out_epcb2: Path,
    fw_header_path: Path | None = None,
    bom_csv_path: Path | None = None,
    live_res: dict[str, Any] | None = None,
    native_erc: dict[str, Any] | None = None,
    native_drc: dict[str, Any] | None = None,
) -> str:
    ts = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    lines = [
        f"# 工程变更记录单 (Engineering Change Order — `{project_name}`)",
        "",
        f"- **生成时间**：`{ts}`",
        f"- **交付新版工程文件**：`{out_epcb2}`",
    ]
    if fw_header_path is not None:
        lines.append(f"- **配套嵌入式引脚头文件**：`{fw_header_path}`")
    if bom_csv_path is not None:
        lines.append(f"- **嘉立创 SMT 生产 BOM 表**：`{bom_csv_path}`")
    lines.append(
        f"- **全板风险项收敛**：`{len(before_rep.findings)} 项` → **`{len(after_rep.findings)} 项`**（致命 CRITICAL：`{before_rep.confirmed_critical_count}` → **`{after_rep.confirmed_critical_count}`**）"
    )
    if native_erc and native_erc.get("ran"):
        lines.append(
            f"- **嘉立创EDA 原生原理图 ERC 验签**：`passed={native_erc.get('passed')}`（errors=`{native_erc.get('error_count', 0)}`, warnings=`{native_erc.get('warning_count', 0)}`）"
        )
    if native_drc and native_drc.get("ran"):
        lines.append(
            f"- **嘉立创EDA 原生 PCB DRC 验签**：`passed={native_drc.get('passed')}`（间距冲突=`{native_drc.get('clearance_error_count', 0)}`）"
        )
    if live_res:
        drc_info = live_res.get("native_drc") or {}
        lines.append(
            f"- **嘉立创EDA 活跃窗口实时同步**：✅ 已实时写入画布（原生 DRC 通过=`{drc_info.get('passed')}`, 备份快照=`{live_res.get('backup_snapshot_path')}`）"
        )
    lines.extend(["", "## 一、已自动执行的版图与叠层变更 (PCB Layout & Stackup Changes)", ""])
    if actions:
        for idx, act in enumerate(actions, start=1):
            lines.append(f"{idx}. **`{act['action']}`**：{act['detail']}")
    else:
        lines.append("- 本次无需自动修改 PCB 几何图元。")

    lines.extend(["", "## 二、立创商城真实元器件选型与 BOM 替换清单 (LCSC Mall BOM ECO)", ""])
    if bom_recs:
        lines.append("| 关联问题 | 涉及位号/网络 | 改版原因 | 推荐立创商城料号 (`Cxxxxxx`) | 型号 (MPN) | 封装 / 规格 | 嘉立创 SMT 库别 |")
        lines.append("| :--- | :--- | :--- | :--- | :--- | :--- | :--- |")
        for rec in bom_recs:
            cands = rec.get("candidates") or []
            if cands:
                top = cands[0]
                cls_badge = "✅ 基础库 (免换料费)" if top.get("is_basic_part") else "扩展库"
                spec = f"{top.get('package', '')} / {top.get('value', '')} {top.get('voltage_rating', '')}".strip()
                lines.append(
                    f"| `{rec['finding_code']}` | `{rec['designator']}` | {rec['reason']} | **`{top['lcsc_id']}`** | `{top['mpn']}` | `{spec}` | {cls_badge} |"
                )
    else:
        lines.append("- 当前 BOM 阻容感与耐压参数均达标，无需替换元器件。")

    lines.extend(["", "## 三、残留需人工结合原理图/结构确认事项 (Residual Manual Review)", ""])
    if after_rep.findings:
        for f in after_rep.findings:
            lines.append(f"- **[{f.severity} / `{f.code}`]** (`{f.net_name or ','.join(f.designators)}`): {f.message}")
    else:
        lines.append("- ✅ 全板确定性防呆与电磁检查全部清零通过！")

    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# 3. 3-Way Schematic + PCB + JLCPCB SMT BOM Sync & Native ERC/DRC Sign-Off
# ---------------------------------------------------------------------------
_DNP_TOKENS = frozenset({"DNP", "NC", "DNS", "NM", "DO NOT POPULATE", "NOT MOUNTED", "不贴", "空贴"})


def _natural_des_key(des: str) -> tuple[str, int, str]:
    m = re.match(r"^([A-Za-z_]+)(\d+)(.*)$", des.strip())
    if m:
        return (m.group(1).upper(), int(m.group(2)), m.group(3))
    return (des.strip().upper(), 0, "")


def _is_dnp_component(comp: ComponentPrimitive) -> bool:
    add_bom = str(comp.attrs.get("Add into BOM") or comp.attrs.get("BOM") or "yes").strip().lower()
    if add_bom in ("no", "false", "0"):
        return True
    mounted = str(comp.attrs.get("Mounted") or "yes").strip().lower()
    if mounted in ("no", "false", "0", "dnp", "nc"):
        return True
    val_u = str(comp.attrs.get("Value") or "").strip().upper()
    if val_u in _DNP_TOKENS:
        return True
    return False


def export_jlcpcb_smt_bom_csv(doc: PcbDocument, out_csv: str | Path) -> dict[str, Any]:
    """Export production-ready JLCPCB SMT BOM CSV (`Comment,Designator,Footprint,LCSC Part #`), excluding DNP parts."""
    csv_path = Path(out_csv)
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    comp_pins, _ = _build_comp_net_maps(doc)
    grouped: dict[tuple[str, str, str], list[str]] = {}
    skipped_dnp: list[str] = []
    missing_lcsc: list[str] = []
    populated_cnt = 0
    lcsc_cnt = 0

    for cid, comp in sorted(doc.components.items(), key=lambda kv: _natural_des_key(kv[1].designator or kv[0])):
        des = (comp.designator or "").strip()
        if not des or des.startswith("={"):
            continue
        role = classify_component_role(doc, cid, comp_pins)
        if role == "testpoint_or_jumper":
            fp_u = str(comp.attrs.get("FootprintName") or "").upper()
            if any(k in fp_u for k in ("TESTPOINT", "TP-", "FIDUCIAL", "HOLE", "MOUNT")):
                continue
        if _is_dnp_component(comp):
            skipped_dnp.append(des)
            continue

        val_s = str(comp.attrs.get("Value") or "").strip()
        if val_s.startswith("={"):
            val_s = ""
        v_rat = str(comp.attrs.get("Voltage Rating") or "").strip()
        if v_rat.startswith("={"):
            v_rat = ""
        mpn_s = str(comp.attrs.get("Manufacturer Part") or "").strip()
        if mpn_s.startswith("={"):
            mpn_s = ""
        comment = val_s or mpn_s or _extract_device_name(comp) or des
        if role == "capacitor" and v_rat and v_rat.upper() not in comment.upper():
            comment = f"{comment} {v_rat}".strip()

        fp_s = str(
            comp.attrs.get("Supplier Footprint")
            or comp.attrs.get("Package")
            or comp.attrs.get("FootprintName")
            or ""
        ).strip()
        if fp_s.startswith("={"):
            fp_s = str(comp.attrs.get("FootprintName") or "").strip()

        raw_lcsc = str(comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or "").strip().upper()
        lcsc_id = raw_lcsc if re.match(r"^C[1-9]\d{1,8}$", raw_lcsc) else ""

        populated_cnt += 1
        if lcsc_id:
            lcsc_cnt += 1
        else:
            missing_lcsc.append(des)

        grouped.setdefault((comment, fp_s, lcsc_id), []).append(des)

    with csv_path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (comment, fp_s, lcsc_id), des_list in sorted(
            grouped.items(), key=lambda kv: _natural_des_key(kv[1][0])
        ):
            des_sorted = sorted(des_list, key=_natural_des_key)
            writer.writerow([comment, ",".join(des_sorted), fp_s, lcsc_id])

    return {
        "bom_csv_path": str(csv_path),
        "total_populated_parts": populated_cnt,
        "grouped_bom_rows": len(grouped),
        "lcsc_matched_parts": lcsc_cnt,
        "missing_lcsc_designators": missing_lcsc,
        "skipped_dnp_designators": skipped_dnp,
    }


def _enrich_replacement_item(item: dict[str, Any], comp: ComponentPrimitive | None) -> dict[str, Any]:
    """Normalize and enrich a component replacement specification from LCSC catalog if needed."""
    des = str(item.get("designator") or "").strip()
    lcsc_id = str(item.get("lcsc_id") or item.get("supplier_part") or "").strip().upper()
    val = str(item.get("value") or "").strip()
    v_rat = str(item.get("voltage_rating") or "").strip()
    mpn = str(item.get("mpn") or item.get("manufacturer_part") or "").strip()
    mfg = str(item.get("manufacturer") or "").strip()
    pclass = str(item.get("jlcpcb_part_class") or "").strip()
    reason = str(item.get("reason") or "工程改版三端联动器件参数升级").strip()
    min_v = item.get("min_voltage_v")
    min_v_f = float(min_v) if min_v is not None else None

    fp_raw = str((comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "") if comp else "")
    pkg = str(item.get("package") or next((p for p in ("0201", "0402", "0603", "0805", "1206") if p in fp_raw), "")).strip()

    # Enrich missing fields from live/verified LCSC library when lcsc_id or value/min_voltage_v is given
    if (lcsc_id and not mpn) or (not lcsc_id and (val or min_v_f is not None)):
        srch = search_lcsc_components(
            keyword=lcsc_id,
            value=val if not lcsc_id else "",
            package=pkg if not lcsc_id else "",
            min_voltage_v=min_v_f if not lcsc_id else None,
            prefer_basic=True,
            limit=4,
        )
        cands = srch.get("candidates") or []
        chosen = next((c for c in cands if lcsc_id and str(c.get("lcsc_id", "")).upper() == lcsc_id), None) or (
            cands[0] if cands else None
        )
        if chosen:
            lcsc_id = lcsc_id or str(chosen.get("lcsc_id") or "")
            val = val or str(chosen.get("value") or "")
            v_rat = v_rat or str(chosen.get("voltage_rating") or "")
            mpn = mpn or str(chosen.get("mpn") or "")
            mfg = mfg or str(chosen.get("manufacturer") or "")
            pclass = pclass or str(chosen.get("jlcpcb_part_class") or "")

    attr_map: dict[str, str] = {}
    if val:
        attr_map["Value"] = val
    if v_rat:
        attr_map["Voltage Rating"] = v_rat
    if lcsc_id:
        attr_map["Supplier Part"] = lcsc_id
        attr_map["Supplier"] = "LCSC"
    if mpn:
        attr_map["Manufacturer Part"] = mpn
    if mfg:
        attr_map["Manufacturer"] = mfg
    if pclass:
        attr_map["JLCPCB Part Class"] = pclass
    extra = item.get("extra_attrs")
    if isinstance(extra, dict):
        for ek, ev in extra.items():
            if ev is not None and str(ev) != "":
                attr_map[str(ek)] = str(ev)

    return {
        "designator": des,
        "lcsc_id": lcsc_id,
        "value": val,
        "voltage_rating": v_rat,
        "mpn": mpn,
        "manufacturer": mfg,
        "jlcpcb_part_class": pclass,
        "reason": reason,
        "attr_updates": attr_map,
    }


def sync_bom_sch_pcb_and_verify(
    project_path: str | Path,
    output_dir: str | Path,
    *,
    replacements: list[dict[str, Any]] | None = None,
    auto_from_findings: bool = True,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """3-Way Schematic + PCB + JLCPCB SMT BOM component upgrade write-back with native EasyEDA ERC + DRC sign-off."""
    epcb2_list = find_epcb2_files(project_path)
    src_epcb2 = epcb2_list[0]
    doc = parse_epcb2(src_epcb2)
    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    patched_proj_dir = out_root / "patched_project"

    before_rep = run_preflight_audit(doc)
    des_to_comp = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}

    merged_specs: list[dict[str, Any]] = []
    explicit_des: set[str] = set()
    for raw_item in replacements or []:
        des_u = str(raw_item.get("designator") or "").strip().upper()
        if not des_u:
            continue
        explicit_des.add(des_u)
        merged_specs.append(_enrich_replacement_item(raw_item, des_to_comp.get(des_u)))

    if auto_from_findings:
        auto_recs = _recommend_lcsc_bom_for_findings(doc, before_rep.findings)
        for rec in auto_recs:
            if rec["finding_code"] not in (
                "CAP_VOLTAGE_OVERSTRESS",
                "CAP_VOLTAGE_DERATING_INSUFFICIENT",
                "TYPEC_CC_RESISTOR_WRONG_VALUE",
                "I2C_PULLUP_OUT_OF_RANGE",
            ):
                continue
            des_u = str(rec.get("designator") or "").strip().upper()
            if not des_u or des_u in explicit_des or des_u not in des_to_comp:
                continue
            cands = rec.get("candidates") or []
            if not cands:
                continue
            top = cands[0]
            explicit_des.add(des_u)
            merged_specs.append(
                _enrich_replacement_item(
                    {
                        "designator": des_to_comp[des_u].designator,
                        "lcsc_id": top.get("lcsc_id", ""),
                        "value": top.get("value", ""),
                        "voltage_rating": top.get("voltage_rating", ""),
                        "mpn": top.get("mpn", ""),
                        "manufacturer": top.get("manufacturer", ""),
                        "jlcpcb_part_class": top.get("jlcpcb_part_class", ""),
                        "reason": rec.get("reason", ""),
                    },
                    des_to_comp[des_u],
                )
            )

    patcher = SafeEpcb2Patcher(doc)
    sch_replacements_by_des: dict[str, dict[str, str]] = {}
    pcb_updated_designators: list[str] = []
    actions: list[dict[str, Any]] = []
    eco_bom_recs: list[dict[str, Any]] = []

    for spec in merged_specs:
        des = spec["designator"]
        des_u = des.upper()
        attr_updates = spec["attr_updates"]
        if not attr_updates:
            continue
        sch_replacements_by_des[des] = attr_updates
        comp = des_to_comp.get(des_u)
        if comp is not None:
            patcher.update_component_attrs(comp, attr_updates)
            pcb_updated_designators.append(comp.designator or des)
        summary_kv = ", ".join(f"{k}={v}" for k, v in attr_updates.items() if k != "Supplier")
        actions.append(
            {
                "action": "SYNC_SCH_PCB_BOM_COMPONENT",
                "designator": des,
                "detail": f"器件 `{des}` 已完成原理图 + PCB + BOM 三端属性无损同步（{summary_kv}；原因：{spec['reason']}）",
            }
        )
        if spec["lcsc_id"]:
            eco_bom_recs.append(
                {
                    "finding_code": "THREE_WAY_BOM_SYNC",
                    "designator": des,
                    "net_name": "",
                    "reason": spec["reason"],
                    "candidates": [
                        {
                            "lcsc_id": spec["lcsc_id"],
                            "mpn": spec["mpn"] or "-",
                            "package": str(
                                (comp.attrs.get("Supplier Footprint") or comp.attrs.get("FootprintName") or "")
                                if comp
                                else ""
                            ),
                            "value": spec["value"],
                            "voltage_rating": spec["voltage_rating"],
                            "is_basic_part": "BASIC" in spec["jlcpcb_part_class"].upper(),
                        }
                    ],
                }
            )

    out_epcb2 = patcher.write_to_project(patched_proj_dir, sch_replacements_by_des=sch_replacements_by_des)
    patched_esch_files = sorted(patched_proj_dir.rglob("*.esch2"))
    after_doc = parse_epcb2(out_epcb2)
    after_rep = run_preflight_audit(after_doc)

    bom_info = export_jlcpcb_smt_bom_csv(after_doc, out_root / "bom_jlcpcb_smt.csv")
    report_html = generate_preflight_html_report(after_doc, after_rep, out_root / "report.html")

    format_validation: dict[str, Any] = {"available": False}
    native_erc_dict: dict[str, Any] | None = None
    native_drc_dict: dict[str, Any] | None = None

    if validate_erc_drc:
        if detect_lceda_executable() is not None:
            cli = LcedaCli()
            pcb_fv = cli.format_validate(out_epcb2)
            sch_fvs: dict[str, Any] = {}
            for esch in patched_esch_files:
                sfv = cli.format_validate(esch)
                sch_fvs[esch.name] = {
                    "ok": sfv.ok,
                    "error_count": sfv.error_count,
                    "warning_count": sfv.warning_count,
                }
            format_validation = {
                "available": True,
                "pcb_ok": pcb_fv.ok,
                "pcb_error_count": pcb_fv.error_count,
                "schematic_files": sch_fvs,
                "all_ok": pcb_fv.ok and all(v["ok"] for v in sch_fvs.values()),
            }

            open_candidates = (
                sorted(patched_proj_dir.glob("*.eprj3"))
                or sorted(patched_proj_dir.glob("*.epru"))
                or sorted(patched_proj_dir.glob("*.epro2"))
            )
            if open_candidates:
                erc_res = cli.run_native_erc(open_candidates[0], headless=True)
                native_erc_dict = erc_res.to_dict()
                drc_res = cli.run_native_drc(
                    open_candidates[0],
                    headless=True,
                    rebuild_copper=False,
                    save_after_rebuild=False,
                )
                native_drc_dict = {
                    "ran": drc_res.ran,
                    "passed": drc_res.passed,
                    "clearance_error_count": drc_res.clearance_error_count,
                    "total_leaf_errors": drc_res.total_leaf_errors,
                    "by_category": drc_res.by_category,
                    "summary": drc_res.summary,
                }

    live_res: dict[str, Any] | None = None
    if apply_to_live_easyeda and merged_specs:
        cli = LcedaCli()
        live_res = cli.sync_live_components_and_verify(
            merged_specs,
            session_id=live_session_id,
            backup_dir=out_root / "live_backup",
            run_erc=True,
            run_drc=True,
        )

    eco_path = out_root / "ECO.md"
    eco_md = _render_eco_markdown(
        project_name=before_rep.project_name,
        before_rep=before_rep,
        after_rep=after_rep,
        actions=actions,
        bom_recs=eco_bom_recs,
        out_epcb2=out_epcb2,
        bom_csv_path=Path(bom_info["bom_csv_path"]),
        live_res=live_res,
        native_erc=native_erc_dict,
        native_drc=native_drc_dict,
    )
    eco_path.write_text(eco_md, encoding="utf-8", newline="\n")

    return {
        "project_name": before_rep.project_name,
        "patched_project_dir": str(patched_proj_dir),
        "patched_epcb2": str(out_epcb2),
        "patched_schematic_files": [str(p) for p in patched_esch_files],
        "bom_jlcpcb_smt": bom_info,
        "eco_markdown_path": str(eco_path),
        "report_html": str(report_html),
        "synced_components_count": len(actions),
        "pcb_updated_designators": pcb_updated_designators,
        "schematic_requested_designators": list(sch_replacements_by_des.keys()),
        "replacements_applied": merged_specs,
        "before_findings_count": len(before_rep.findings),
        "after_findings_count": len(after_rep.findings),
        "before_critical_count": before_rep.confirmed_critical_count,
        "after_critical_count": after_rep.confirmed_critical_count,
        "format_validation": format_validation,
        "native_erc": native_erc_dict,
        "native_drc": native_drc_dict,
        "live_easyeda_sync": live_res,
    }
