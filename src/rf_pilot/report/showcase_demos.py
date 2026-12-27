"""Live-computed offline demo payload builders for Showcase 2.0 (Tabs 2, 6, 7).

All data returned here is computed deterministically at runtime by the real RF-Pilot
engines (`parse_epcb2`, `audit_schematic_semantics`, `audit_team_rules_for_preflight`,
`sync_firmware_pinmux`) inside the showcase output directory — strictly NEVER mutating
`cases/` and NEVER fabricating hardcoded results.
"""

from __future__ import annotations

import json
import math
import tempfile
from pathlib import Path
from typing import Any

from shapely.geometry import Polygon

from rf_pilot.engine.fw_pinmux_sync import sync_firmware_pinmux
from rf_pilot.engine.sch_semantic_audit import audit_schematic_semantics
from rf_pilot.engine.team_rules import audit_team_rules_for_preflight, parse_yaml_text, validate_team_rules_dict
from rf_pilot.eprj3.geometry import (
    arc_to_linestring,
    build_layer_any_ground_geometry,
    is_ground_net_name,
    pad_to_geometry,
    parse_complex_polygon,
)
from rf_pilot.eprj3.parser import PcbDocument, parse_epcb2


def _compact_ring(coords: Any, max_pts: int = 80) -> list[list[float]]:
    pts = list(coords)
    if len(pts) < 3:
        return []
    if len(pts) > max_pts:
        step = max(1, len(pts) // max_pts)
        pts = pts[::step]
    return [[round(float(x), 1), round(float(y), 1)] for x, y in pts]


def _poly_shapes_compact(geom: Any, *, max_polys: int = 24, max_pts: int = 80) -> list[dict[str, Any]]:
    """Convert a Shapely Polygon/MultiPolygon into compact exterior + interior-hole rings for even-odd SVG `<path>`."""
    if geom is None or geom.is_empty:
        return []
    polys = [geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", ()) if isinstance(g, Polygon)]
    polys.sort(key=lambda p: p.area, reverse=True)
    shapes: list[dict[str, Any]] = []
    for p in polys[:max_polys]:
        simp = p.simplify(2.0, preserve_topology=True)
        ext = _compact_ring(simp.exterior.coords, max_pts=max_pts)
        if len(ext) < 3:
            continue
        holes: list[list[list[float]]] = []
        for interior in simp.interiors:
            hr = _compact_ring(interior.coords, max_pts=max_pts)
            if len(hr) >= 3:
                holes.append(hr)
        shapes.append({"ext": ext, "holes": holes})
    return shapes


def _snapshot_pcb_svg_layer(doc: PcbDocument, highlight_nets_upper: set[str]) -> dict[str, Any]:
    """Extract compact normalized PCB copper/via/keepout geometry from a real `PcbDocument`."""
    cu_layers = doc.copper_layer_ids() or [1, 2]
    cu_layer_set = set(cu_layers)
    ref_lid = cu_layers[1] if len(cu_layers) >= 2 else cu_layers[0]
    gnd_geom = build_layer_any_ground_geometry(doc, ref_lid)
    gnd_shapes = _poly_shapes_compact(gnd_geom)

    outline_segs: list[list[float]] = [
        [round(ln.start_x, 1), round(ln.start_y, 1), round(ln.end_x, 1), round(ln.end_y, 1)]
        for ln in doc.board_outline
    ]

    hi_lines: list[dict[str, Any]] = []
    bg_lines: list[list[float]] = []
    hi_w_len_sum = 0.0
    hi_len_sum = 0.0
    for ln in doc.lines.values():
        if ln.layer_id not in cu_layer_set:
            continue
        nu = (ln.net_name or "").strip().upper()
        if nu in highlight_nets_upper:
            w_val = round(max(1.0, float(ln.width)), 2)
            seg_len = math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y)
            hi_w_len_sum += w_val * max(seg_len, 1.0)
            hi_len_sum += max(seg_len, 1.0)
            hi_lines.append(
                {
                    "x1": round(ln.start_x, 1),
                    "y1": round(ln.start_y, 1),
                    "x2": round(ln.end_x, 1),
                    "y2": round(ln.end_y, 1),
                    "w": w_val,
                    "l": int(ln.layer_id),
                    "n": ln.net_name,
                }
            )
        elif len(bg_lines) < 360:
            bg_lines.append(
                [round(ln.start_x, 1), round(ln.start_y, 1), round(ln.end_x, 1), round(ln.end_y, 1), round(float(ln.width), 1)]
            )

    for arc in doc.arcs.values():
        if arc.layer_id not in cu_layer_set:
            continue
        nu = (arc.net_name or "").strip().upper()
        ls = arc_to_linestring(arc)
        if ls.is_empty:
            continue
        coords = list(ls.coords)
        w_val = round(max(1.0, float(arc.width)), 2)
        if nu in highlight_nets_upper:
            arc_len = max(float(ls.length), 1.0)
            hi_w_len_sum += w_val * arc_len
            hi_len_sum += arc_len
        for i in range(len(coords) - 1):
            x1, y1 = float(coords[i][0]), float(coords[i][1])
            x2, y2 = float(coords[i + 1][0]), float(coords[i + 1][1])
            if nu in highlight_nets_upper:
                hi_lines.append(
                    {
                        "x1": round(x1, 1),
                        "y1": round(y1, 1),
                        "x2": round(x2, 1),
                        "y2": round(y2, 1),
                        "w": w_val,
                        "l": int(arc.layer_id),
                        "n": arc.net_name,
                    }
                )
            elif len(bg_lines) < 360:
                bg_lines.append([round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1), round(float(arc.width), 1)])

    # Prioritize highlighted-net pads before truncating to 260 pads
    ordered_pads = sorted(
        doc.pads.values(),
        key=lambda p: 0 if (p.net_name or "").strip().upper() in highlight_nets_upper else 1,
    )
    pads: list[list[Any]] = []
    for p in ordered_pads[:260]:
        nu = (p.net_name or "").strip().upper()
        pg = pad_to_geometry(p)
        if not pg.is_empty:
            bx1, by1, bx2, by2 = pg.bounds
            pw, ph = max(6.0, float(bx2 - bx1)), max(6.0, float(by2 - by1))
        else:
            pw, ph = 18.0, 18.0
        pads.append(
            [
                round(p.center_x, 1),
                round(p.center_y, 1),
                round(pw, 1),
                round(ph, 1),
                1 if nu in highlight_nets_upper else 0,
            ]
        )

    gnd_vias: list[list[float]] = []
    sig_vias: list[list[float]] = []
    for v in doc.vias.values():
        rad = round(max(6.0, float(v.via_diameter) * 0.5), 1)
        if is_ground_net_name(v.net_name or ""):
            gnd_vias.append([round(v.center_x, 1), round(v.center_y, 1), rad])
        else:
            sig_vias.append([round(v.center_x, 1), round(v.center_y, 1), rad])

    keepouts: list[dict[str, Any]] = []
    for rg in doc.regions.values():
        if rg.prohibits_tracks or rg.prohibits_vias or bool(rg.prohibit_types):
            kg = parse_complex_polygon(rg.path)
            keepouts.extend(_poly_shapes_compact(kg, max_polys=6, max_pts=32))

    xs: list[float] = []
    ys: list[float] = []
    for seg in outline_segs:
        xs.extend([seg[0], seg[2]])
        ys.extend([seg[1], seg[3]])
    for hl in hi_lines:
        xs.extend([hl["x1"], hl["x2"]])
        ys.extend([hl["y1"], hl["y2"]])
    for p in pads:
        xs.append(float(p[0]))
        ys.append(float(p[1]))
    for v in gnd_vias + sig_vias:
        xs.append(v[0])
        ys.append(v[1])
    if not outline_segs:
        for bl in bg_lines:
            xs.extend([bl[0], bl[2]])
            ys.extend([bl[1], bl[3]])
        for ko in keepouts:
            for pt in ko.get("ext") or []:
                xs.append(float(pt[0]))
                ys.append(float(pt[1]))

    bbox = (
        [round(min(xs), 1), round(min(ys), 1), round(max(xs), 1), round(max(ys), 1)]
        if xs and ys
        else [0.0, 0.0, 1200.0, 800.0]
    )
    return {
        "bbox": bbox,
        "ref_layer_id": int(ref_lid),
        "outline": outline_segs,
        "gnd_rings": gnd_shapes,
        "hi_lines": hi_lines,
        "bg_lines": bg_lines,
        "pads": pads,
        "gnd_vias": gnd_vias,
        "sig_vias": sig_vias,
        "keepouts": keepouts,
        "stats": {
            "hi_segments": len(hi_lines),
            "gnd_vias": len(gnd_vias),
            "keepouts": len(keepouts),
            "avg_hi_width_mil": round(hi_w_len_sum / hi_len_sum, 2) if hi_len_sum > 0.0 else 0.0,
        },
    }


def extract_pcb_copper_svg_data(
    before_doc: PcbDocument,
    after_doc: PcbDocument,
    highlight_nets: list[str],
) -> dict[str, Any]:
    """Build synchronized Before/After PCB copper SVG payloads sharing one exact world viewport."""
    hi_u = {n.strip().upper() for n in highlight_nets if n.strip()}
    b_snap = _snapshot_pcb_svg_layer(before_doc, hi_u)
    a_snap = _snapshot_pcb_svg_layer(after_doc, hi_u)
    bb = b_snap["bbox"]
    ab = a_snap["bbox"]
    shared_bbox = [
        round(min(bb[0], ab[0]) - 40.0, 1),
        round(min(bb[1], ab[1]) - 40.0, 1),
        round(max(bb[2], ab[2]) + 40.0, 1),
        round(max(bb[3], ab[3]) + 40.0, 1),
    ]
    if not all(math.isfinite(v) for v in shared_bbox):
        shared_bbox = [0.0, 0.0, 1200.0, 800.0]
    return {
        "highlight_nets": list(highlight_nets),
        "shared_bbox": shared_bbox,
        "before": b_snap,
        "after": a_snap,
    }


def _v3_rec(rtype: str, rid: str, ticket: int, data: dict[str, Any]) -> str:
    outer = json.dumps({"type": rtype, "id": rid, "ticket": ticket}, separators=(",", ":"), ensure_ascii=False)
    inner = json.dumps(data, separators=(",", ":"), ensure_ascii=False)
    return f"{outer}||{inner}|"


def _build_demo_esch2_page(
    page_uuid: str,
    title: str,
    comps: list[tuple[str, str, dict[str, str], list[tuple[str, str, str]]]],
) -> list[str]:
    """Build a valid EasyEDA Pro V3 `.esch2` sheet for live semantic audit demonstration."""
    lines: list[str] = []
    for cid, des, attrs, pin_list in comps:
        sym_id = f"sym_{cid}_{page_uuid}"
        dev_id = f"dev_{cid}_{page_uuid}"
        lines.append(_v3_rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_id, "version": "1"}))
        lines.append(_v3_rec("META", "META", 2, {"title": attrs.get("Value", des), "docType": 2}))
        lines.append(_v3_rec("PART", "pid1", 3, {"BBOX": [-20, -20, 20, 20], "title": ""}))
        st = 10
        for idx_p, (pnum, pname, _) in enumerate(pin_list):
            pid = f"p_{pnum}"
            lines.append(_v3_rec("PIN", pid, st, {"partId": "pid1", "x": 20.0, "y": -idx_p * 20.0, "length": 10.0, "rotation": 180.0}))
            st += 1
            lines.append(_v3_rec("ATTR", f"pn_{pnum}", st, {"parentId": pid, "key": "Pin Number", "value": pnum}))
            st += 1
            lines.append(_v3_rec("ATTR", f"pm_{pnum}", st, {"parentId": pid, "key": "Pin Name", "value": pname}))
            st += 1
        lines.append(_v3_rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": dev_id, "version": "1"}))
        lines.append(_v3_rec("META", "META", 2, {"title": attrs.get("Manufacturer Part") or attrs.get("Value") or des, "attributes": {"Symbol": sym_id, **attrs}}))

    lines.append(_v3_rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": page_uuid, "version": "1"}))
    lines.append(_v3_rec("META", "META", 2, {"title": title}))
    t = 10
    for idx_c, (cid, des, attrs, pin_list) in enumerate(comps):
        sym_id = f"sym_{cid}_{page_uuid}"
        dev_id = f"dev_{cid}_{page_uuid}"
        cx = 100.0 + idx_c * 320.0
        cy = 200.0
        lines.append(_v3_rec("COMPONENT", cid, t, {"x": cx, "y": cy, "rotation": 0.0, "isMirror": False, "attrs": {}}))
        t += 1
        for k_attr, v_attr in (("Symbol", sym_id), ("Device", dev_id), ("Designator", des), *attrs.items()):
            lines.append(_v3_rec("ATTR", f"a_{cid}_{k_attr}", t, {"parentId": cid, "key": k_attr, "value": v_attr}))
            t += 1
        for idx_p, (pnum, _, net_name) in enumerate(pin_list):
            if not net_name:
                continue
            tip_x = cx + 20.0
            tip_y = cy - idx_p * 20.0
            wid = f"w_{cid}_{pnum}_{page_uuid}"
            lines.append(_v3_rec("WIRE", wid, t, {"zIndex": 1}))
            t += 1
            lines.append(_v3_rec("LINE", f"seg_{wid}", t, {"startX": tip_x, "startY": tip_y, "endX": tip_x + 40.0, "endY": tip_y, "lineGroup": wid}))
            t += 1
            lines.append(_v3_rec("ATTR", f"wn_{wid}", t, {"parentId": wid, "key": "NET", "value": net_name}))
            t += 1
    return lines


def run_cross_page_and_team_rules_demo(_work_dir: Path | None = None) -> dict[str, Any]:
    """Run live Wave-2 Cross-Page Schematic Semantics (all 4 rules) + `rfpilot.rules.yaml` Team Rules."""
    with tempfile.TemporaryDirectory(prefix="rf_pilot_sem_demo_") as tmp_dir:
        demo_proj = Path(tmp_dir) / "semantics_and_rules_proj"
        pcb_dir = demo_proj / "pcb"
        sch_dir = demo_proj / "sch" / "Schematic1"
        pcb_dir.mkdir(parents=True, exist_ok=True)
        sch_dir.mkdir(parents=True, exist_ok=True)
        (demo_proj / "project.eprj3").write_text('{"name":"showcase_semantics_demo"}', encoding="utf-8")

        # 1. Realistic 2-page schematic triggering all 4 Wave-2 cross-page semantic rules
        page1 = _build_demo_esch2_page(
            "pg_mcu",
            "Sheet1_MCU_And_Power",
            [
                (
                    "c_mcu", "U1",
                    {"Value": "ESP32-S3-WROOM-1", "Manufacturer Part": "ESP32-S3-WROOM-1"},
                    [
                        ("1", "VDD", "3V3"), ("2", "GND", "GND"),
                        ("3", "IO4", "SENSOR_SPI_MOSI"), ("4", "IO5", "UART_5V_RX"),
                        ("5", "IO6", "I2C_SCL"), ("6", "IO7", "I2C_SDA"),
                        ("7", "ADC1_CH0", "VBAT_ADC"), ("8", "VREF+", "EXT_VREF"),
                    ],
                ),
                (
                    "c_5v", "U2",
                    {"Value": "ATMEGA328P", "Manufacturer Part": "ATMEGA328P"},
                    [("1", "VCC", "5V"), ("2", "GND", "GND"), ("3", "TXD", "UART_5V_RX")],
                ),
                (
                    "c_reg1", "U3",
                    {"Value": "TPS54302", "Manufacturer Part": "TPS54302"},
                    [("1", "VIN", "12V"), ("2", "GND", "GND"), ("3", "VOUT", "5V"), ("4", "EN", "EN_REG1"), ("5", "PG", "EN_REG2")],
                ),
                (
                    "c_reg2", "U4",
                    {"Value": "TLV62569", "Manufacturer Part": "TLV62569"},
                    [("1", "VIN", "5V"), ("2", "GND", "GND"), ("3", "VOUT", "1V8"), ("4", "EN", "EN_REG2"), ("5", "PG", "EN_REG1")],
                ),
                ("c_rtop", "R1", {"Value": "10k"}, [("1", "1", "12V"), ("2", "2", "VBAT_ADC")]),
                ("c_rbot", "R2", {"Value": "10k"}, [("1", "1", "VBAT_ADC"), ("2", "2", "GND")]),
            ],
        )
        page2 = _build_demo_esch2_page(
            "pg_sensors",
            "Sheet2_Sensors_And_I2C",
            [
                (
                    "c_imu", "U5",
                    {"Value": "ICM42688", "Manufacturer Part": "ICM-42688-P"},
                    [("1", "VDDIO", "1V8"), ("2", "GND", "GND"), ("3", "SDI", "SENSOR_SPI_MOSI")],
                ),
                (
                    "c_bmp1", "U6",
                    {"Value": "BMP280", "Manufacturer Part": "BMP280"},
                    [("1", "VDD", "3V3"), ("2", "GND", "GND"), ("3", "SCL", "I2C_SCL"), ("4", "SDA", "I2C_SDA"), ("5", "SDO", "GND")],
                ),
                (
                    "c_bmp2", "U7",
                    {"Value": "BMP280", "Manufacturer Part": "BMP280"},
                    [("1", "VDD", "3V3"), ("2", "GND", "GND"), ("3", "SCL", "I2C_SCL"), ("4", "SDA", "I2C_SDA"), ("5", "SDO", "GND")],
                ),
            ],
        )
        (sch_dir / "Sheet1_MCU_And_Power.esch2").write_text("\n".join(page1) + "\n", encoding="utf-8")
        (sch_dir / "Sheet2_Sensors_And_I2C.esch2").write_text("\n".join(page2) + "\n", encoding="utf-8")

        # 2. Companion .epcb2 + real `rfpilot.rules.yaml` catching forbidden 0201, blacklist, fab limits & tiny silkscreen
        pcb_lines = [
            _v3_rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "version": "3.0"}),
            _v3_rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "TopLayer", "use": True}),
            _v3_rec("LAYER", '["LAYER",2]', 3, {"layerId": 2, "layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
            _v3_rec("LAYER", '["LAYER",11]', 4, {"layerId": 11, "layerType": "BOARD_OUTLINE", "layerName": "BoardOutLine", "use": True}),
            _v3_rec("LINE", "bo1", 5, {"layerId": 11, "startX": 0, "startY": 0, "endX": 1400, "endY": 0, "width": 5}),
            _v3_rec("LINE", "bo2", 6, {"layerId": 11, "startX": 1400, "startY": 0, "endX": 1400, "endY": 900, "width": 5}),
            _v3_rec("LINE", "bo3", 7, {"layerId": 11, "startX": 1400, "startY": 900, "endX": 0, "endY": 900, "width": 5}),
            _v3_rec("LINE", "bo4", 8, {"layerId": 11, "startX": 0, "startY": 900, "endX": 0, "endY": 0, "width": 5}),
            _v3_rec("COMPONENT", "c_0201", 10, {"layerId": 1, "x": 300, "y": 300, "rotation": 0, "attrs": {"Designator": "R12", "Footprint": "R0201", "Value": "10k"}}),
            _v3_rec("COMPONENT", "c_blk", 11, {"layerId": 1, "x": 600, "y": 300, "rotation": 0, "attrs": {"Designator": "U9", "Footprint": "SOT-223", "Manufacturer Part": "AMS1117-3.3", "Supplier Part": "C6186"}}),
            _v3_rec("ATTR", "a_silk", 12, {"parentId": "c_0201", "key": "Designator", "value": "R12", "valueVisible": True, "fontSize": 18, "strokeWidth": 3.0}),
            _v3_rec("LINE", "l_thin", 13, {"netName": "SPI_CLK", "layerId": 1, "startX": 200, "startY": 500, "endX": 600, "endY": 500, "width": 3.5}),
            _v3_rec("LINE", "l_sp1", 14, {"netName": "3V3", "layerId": 1, "startX": 200, "startY": 620, "endX": 500, "endY": 620, "width": 8.0}),
            _v3_rec("LINE", "l_sp2", 15, {"netName": "GND", "layerId": 1, "startX": 200, "startY": 630.5, "endX": 500, "endY": 630.5, "width": 8.0}),
        ]
        pcb_path = pcb_dir / "PCB1.epcb2"
        pcb_path.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")

        rules_yaml_text = (
            "schema_version: 1\n"
            'team_name: "SZTU-Hardware-Lab Standard Charter"\n'
            "forbidden_packages:\n"
            '  - "0201"\n'
            '  - "01005"\n'
            '  - "BGA"\n'
            "fab_process_limits:\n"
            '  default_fab: "JLCPCB_4L_STD"\n'
            "  min_trace_mil: 5.0\n"
            "  min_space_mil: 5.0\n"
            "  min_via_drill_mil: 12.0\n"
            "  min_annular_ring_mil: 5.0\n"
            "  min_edge_clearance_mil: 12.0\n"
            "preferred_parts_whitelist:\n"
            '  - "C14663"\n'
            '  - "C15850"\n'
            "forbidden_parts_blacklist:\n"
            '  - "AMS1117-3.3"\n'
            "silkscreen:\n"
            "  min_font_size_mil: 28.0\n"
            "  min_line_width_mil: 4.5\n"
            "thermal:\n"
            "  ambient_c: 25.0\n"
            "  max_tj_warn_c: 95.0\n"
            "  max_tj_critical_c: 115.0\n"
            "  max_temp_rise_c: 60.0\n"
        )
        rules_path = demo_proj / "rfpilot.rules.yaml"
        rules_path.write_text(rules_yaml_text, encoding="utf-8", newline="\n")

        sem_rep = audit_schematic_semantics(demo_proj)
        team_cfg = validate_team_rules_dict(
            parse_yaml_text(rules_path.read_text(encoding="utf-8")),
            source_path="rfpilot.rules.yaml",
        )
        team_issues = audit_team_rules_for_preflight(parse_epcb2(pcb_path), team_cfg)

    return {
        "schematic_semantics": {
            "page_count": int(sem_rep.page_count),
            "cross_page_nets_bridged": sorted(list(sem_rep.cross_page_nets_bridged)),
            "critical_count": int(sem_rep.critical_count),
            "warning_count": int(sem_rep.warning_count),
            "passed": bool(sem_rep.passed),
            "issues": [
                {
                    "code": it.code,
                    "severity": it.severity,
                    "category": it.category,
                    "designators": list(it.designators),
                    "net_name": it.net_name,
                    "message": it.message,
                    "metrics": dict(it.metrics),
                }
                for it in sem_rep.issues
            ],
        },
        "team_rules": {
            "team_name": team_cfg.team_name,
            "rules_yaml": rules_yaml_text,
            "issues": [
                {
                    "code": ti.code,
                    "severity": ti.severity,
                    "designators": list(ti.designators),
                    "net_name": ti.net_name,
                    "message": ti.message,
                    "metrics": dict(ti.metrics),
                }
                for ti in team_issues
            ],
        },
    }


def run_firmware_pinmux_demo(_work_dir: Path | None = None) -> dict[str, Any]:
    """Run live `sync_firmware_pinmux` on an STM32F4 `.ioc` with AF error + DMA stream collision."""
    with tempfile.TemporaryDirectory(prefix="rf_pilot_fw_demo_") as tmp_dir:
        fw_dir = Path(tmp_dir) / "stm32_fw_demo"
        fw_dir.mkdir(parents=True, exist_ok=True)
        ioc_path = fw_dir / "board.ioc"
        ioc_content = (
            "File.Version=6\n"
            "Mcu.Family=STM32F4\n"
            "Mcu.Name=STM32F405RGTx\n"
            "Mcu.Package=LQFP64\n"
            "Mcu.Pin0=PA9\n"
            "Mcu.Pin1=PA10\n"
            "Mcu.Pin2=PB6\n"
            "Mcu.Pin3=PB7\n"
            "Mcu.Pin4=PA0\n"
            "Mcu.PinsNb=5\n"
            "PA9.Signal=USART1_TX\n"
            "PA10.Signal=USART1_RX\n"
            "PB6.Locked=true\n"
            "PB6.Signal=I2C1_SCL\n"
            "PB7.Signal=I2C1_SDA\n"
            "PA0.Signal=I2C2_SCL\n"
            "Dma.Request0=ADC1\n"
            "Dma.Request1=SPI1_RX\n"
            "Dma.ADC1.0.Instance=DMA2_Stream0\n"
            "Dma.ADC1.0.Channel=DMA_CHANNEL_0\n"
            "Dma.SPI1_RX.0.Instance=DMA2_Stream0\n"
            "Dma.SPI1_RX.0.Channel=DMA_CHANNEL_3\n"
        )
        ioc_path.write_text(ioc_content, encoding="utf-8", newline="\n")

        res = sync_firmware_pinmux(
            ioc_path,
            pin_migrations=[{"signal": "I2C2_SCL", "old_pin": "PA0", "new_pin": "PB10"}],
            output_dir=fw_dir / "sync_out",
            apply_in_place=False,
        )
    pre_v = res.get("pre_validation") or {}
    post_v = res.get("post_validation") or {}
    return {
        "firmware_file": "board.ioc",
        "format_kind": str(res.get("format_kind") or "stm32_ioc"),
        "mcu_name": str(res.get("mcu_name") or "STM32F405RGTx"),
        "mcu_family": str(res.get("mcu_family") or "STM32F4"),
        "pre_valid": bool(pre_v.get("valid", False)),
        "post_valid": bool(post_v.get("valid", False)),
        "pre_findings": list(pre_v.get("findings") or []),
        "post_findings": list(post_v.get("findings") or []),
        "applied_migrations": list(res.get("applied_migrations") or []),
        "dma_resolutions": list(res.get("dma_resolutions") or []),
        "patch_text": str(res.get("patch_text") or ""),
        "board_pins_h": str(res.get("board_pins_h") or ""),
    }
