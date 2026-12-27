"""Wave-1 Unit & CLI Test Suite: Open-Pattern Distillation, Circuit Islands, Framed Schematics, PCB Gloss/River & Wiring.

100% pure-Python offline deterministic tests (zero lceda-pro / LcedaCli invocation).
"""

from __future__ import annotations

import inspect
import json
import math
from pathlib import Path
from typing import Any

import pytest
from PIL import Image, ImageDraw
from shapely.geometry import LineString, box as shapely_box

from rf_pilot import cli
from rf_pilot.agent.orchestrator import TOOL_SCHEMAS as ORCHESTRATOR_TOOLS
from rf_pilot.engine.circuit_islands import (
    BoardIslandPartition,
    BoundaryPort,
    CircuitIsland,
    execute_island_preserving_mcu_upgrade,
    match_island_ports_to_mcu_contract,
    partition_board_islands,
)
from rf_pilot.engine.datasheet_ingest import (
    ingest_mcu_datasheet,
    write_deterministic_datasheet_pdf,
)
from rf_pilot.engine.open_pattern_distill import (
    DistilledDesignPriors,
    compute_board_aesthetic_score,
    distill_open_source_board_priors,
    load_distilled_priors,
)
from rf_pilot.engine.pcb_gloss_river import (
    gloss_pcb_routes,
    inspect_rendered_png_pixels,
    place_aligned_fanout_vias,
    place_mcu_tight_passive_macrocell,
    route_bus_river_bundle,
)
from rf_pilot.engine.sch_block_layout import (
    generate_framed_schematic_builder_js,
    plan_hierarchical_schematic_blocks,
)
from rf_pilot.eprj3.geometry import component_body_box
from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    LayerInfo,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    PourPrimitive,
    RawRecord,
    RegionPrimitive,
    SafeEpcb2Patcher,
    ViaPrimitive,
    parse_epcb2,
)
from rf_pilot.eprj3.sch_parser import (
    SchComponent,
    SchematicDocument,
    SchSymbolPin,
    SchWireGroup,
    SchWireSegment,
    parse_esch2,
)
from rf_pilot.mcp_server import (
    mcp_upgrade_mcu_cross_package,
    upgrade_mcu_cross_package_json,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
CASE_4LAYER_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"
PRIORS_JSON = REPO_ROOT / "src" / "rf_pilot" / "data" / "distilled_open_priors.json"

LOCAL_WIFI3_EPCB2 = (
    REPO_ROOT
    / "output"
    / "wild_boards_bench"
    / "prepared"
    / "local_backup"
    / "local_WIFI3"
    / "WIFI3_2026-11-30-15-36-00"
    / "pcb"
    / "PCB1.epcb2"
)
LOCAL_AD9833_EPCB2 = (
    REPO_ROOT
    / "output"
    / "wild_boards_bench"
    / "prepared"
    / "local_backup"
    / "local_AD9833"
    / "AD9833_2026-06-02-21-36-36"
    / "pcb"
    / "PCB-v2.0.epcb2"
)


# ---------------------------------------------------------------------------
# Pure-Python Synthetic Fixture Builders (in-memory & .epcb2 on tmp_path)
# ---------------------------------------------------------------------------


def _make_rect_pad(w: float = 24.0, h: float = 16.0) -> list[Any]:
    return ["RECT", w, h, 0]


def _make_4layer_layers() -> dict[int, LayerInfo]:
    return {
        1: LayerInfo(1, "TOP", "TopLayer", True, 1),
        15: LayerInfo(15, "PLANE", "Inner1(GND)", True, 2),
        16: LayerInfo(16, "PLANE", "Inner2(3V3)", True, 3),
        2: LayerInfo(2, "BOTTOM", "BottomLayer", True, 4),
    }


def _make_board_outline(width: float = 2400.0, height: float = 1600.0) -> list[LinePrimitive]:
    return [
        LinePrimitive("ol_b", 1, "", 11, 0.0, 0.0, width, 0.0, 6.0),
        LinePrimitive("ol_r", 2, "", 11, width, 0.0, width, height, 6.0),
        LinePrimitive("ol_t", 3, "", 11, width, height, 0.0, height, 6.0),
        LinePrimitive("ol_l", 4, "", 11, 0.0, height, 0.0, 0.0, 6.0),
    ]


def _add_comp_with_pads(
    doc: PcbDocument,
    cid: str,
    designator: str,
    x: float,
    y: float,
    pad_defs: list[tuple[str, str, float, float, int, float, float]],
    *,
    angle: float = 0.0,
    layer_id: int = 1,
    attrs: dict[str, Any] | None = None,
    fp_uuid: str | None = None,
    body_bbox: tuple[float, float, float, float] | None = None,
) -> ComponentPrimitive:
    """Attach a ComponentPrimitive + PadPrimitives + footprint bbox metadata."""
    a = dict(attrs or {})
    a.setdefault("Designator", designator)
    if fp_uuid:
        a["Footprint"] = fp_uuid
    comp = ComponentPrimitive(
        id=cid,
        ticket=10,
        layer_id=layer_id,
        x=x,
        y=y,
        angle=angle,
        designator=designator,
        attrs=a,
    )
    doc.components[cid] = comp
    doc.component_pin_nets[cid] = {}
    xs: list[float] = []
    ys: list[float] = []
    for num, net, dx, dy, plid, pw, ph in pad_defs:
        pid = f"{cid}p{num}"
        rad = math.radians(angle)
        wx = x + dx * math.cos(rad) - dy * math.sin(rad)
        wy = y + dx * math.sin(rad) + dy * math.cos(rad)
        doc.pads[pid] = PadPrimitive(
            id=pid,
            ticket=11,
            net_name=net,
            layer_id=plid,
            num=num,
            center_x=round(wx, 3),
            center_y=round(wy, 3),
            pad_angle=angle,
            default_pad=_make_rect_pad(pw, ph),
        )
        doc.component_pin_nets[cid][num] = net
        xs.extend([dx - pw / 2.0, dx + pw / 2.0])
        ys.extend([dy - ph / 2.0, dy + ph / 2.0])
    if fp_uuid and xs and ys:
        doc.footprint_pad_bboxes[fp_uuid] = (min(xs), min(ys), max(xs), max(ys))
        doc.footprint_body_bboxes[fp_uuid] = body_bbox or (
            min(xs) - 4.0,
            min(ys) - 4.0,
            max(xs) + 4.0,
            max(ys) + 4.0,
        )
        doc.footprint_shape_bboxes[fp_uuid] = body_bbox or (
            min(xs) - 2.0,
            min(ys) - 2.0,
            max(xs) + 2.0,
            max(ys) + 2.0,
        )
    return comp


def _rec_line(rec_type: str, rec_id: str, ticket: int, inner: dict[str, Any]) -> str:
    outer = json.dumps({"type": rec_type, "ticket": ticket, "id": rec_id}, separators=(",", ":"))
    body = json.dumps(inner, separators=(",", ":"))
    return f"{outer}||{body}|"


def _write_synthetic_multi_island_epcb2(tmp_path: Path) -> dict[str, Any]:
    """Create a realistic multi-island `.eprj3` project on disk for `partition_board_islands` & HITL tests.

    Layout (all coordinates in mil, TopLayer=1):
      - Surgery Island:
          * Old MCU `U1` (STM32F103C8T6, 16-pad package) centered at (500, 600)
          * Private crystal `X1` at (320, 600) on OSC_IN/OSC_OUT
          * Private load caps `C1` (22pF) & `C2` (22pF) at (260, 540) / (260, 660)
          * Private local decoupling cap `C3` (100nF) at (500, 440) (160 mil from U1 -> <= 190 mil)
          * Old antenna PROHIBIT keepout region overlapping U1
      - Frozen Peripheral Island 1 (Analog/DAC):
          * `U2` (MCP4921 SPI DAC) at (1500, 800)
          * `U3` (OPA2197 op-amp) at (1850, 800)
          * Internal `DAC_OUT` copper line connecting U2 -> U3
      - Frozen Peripheral Island 2 (Sensor Header):
          * `H1` (sensor header) at (1500, 350)
          * Shared `SPI_SCK` trunk connecting U2 <-> H1, with a dangling branch stub going to U1!
          * Boundary ports: `USB_DP`, `USB_DM`, `I2C_SCL`, `I2C_SDA`, `ADC_IN0`, `SPI_SCK`, `SPI_MOSI`
    """
    proj_dir = tmp_path / "synth_multi_island"
    pcb_dir = proj_dir / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    eprj3_path = proj_dir / "synth_multi_island.eprj3"
    eprj3_path.write_text(json.dumps({"name": "synth_multi_island", "version": "3.0"}), encoding="utf-8")
    sch_dir = proj_dir / "sch" / "Schematic1"
    sch_dir.mkdir(parents=True, exist_ok=True)
    (sch_dir / "P1.esch2").write_text(
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"SCH_PAGE","uuid":"sch_synth_p1","client":"test"}|\n',
        encoding="utf-8",
    )
    epcb2_path = pcb_dir / "PCB1.epcb2"

    ticket = 1
    lines: list[str] = [
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","uuid":"fp_mcu16","client":"test"}|',
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","uuid":"fp_0603","client":"test"}|',
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","uuid":"fp_xtal","client":"test"}|',
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","uuid":"fp_soic8","client":"test"}|',
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","uuid":"fp_hdr6","client":"test"}|',
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_synth_island","client":"test"}|',
    ]

    def emit(rtype: str, rid: str, inner: dict[str, Any]) -> str:
        nonlocal ticket
        ticket += 1
        lines.append(_rec_line(rtype, rid, ticket, inner))
        return rid

    # Layers
    for lid, ltype, lname, used, order_idx in [
        (1, "TOP", "TopLayer", True, 1),
        (2, "BOTTOM", "BottomLayer", True, 2),
        (11, "OUTLINE", "BoardOutLine", True, 3),
        (12, "MULTI", "MultiLayer", True, 4),
    ]:
        emit(
            "LAYER",
            str(lid),
            {
                "layerId": lid,
                "layerType": ltype,
                "layerName": lname,
                "used": used,
                "orderIndex": order_idx,
            },
        )

    # Board outline 2400 x 1400 mil
    for idx, (x1, y1, x2, y2) in enumerate(
        [(0, 0, 2400, 0), (2400, 0, 2400, 1400), (2400, 1400, 0, 1400), (0, 1400, 0, 0)]
    ):
        emit("LINE", f"ol_{idx}", {"netName": "", "layerId": 11, "startX": x1, "startY": y1, "endX": x2, "endY": y2, "width": 6})

    def add_comp_and_pads(
        cid: str,
        des: str,
        x: float,
        y: float,
        attrs: dict[str, Any],
        pad_defs: list[tuple[str, str, float, float, int, float, float]],
    ) -> dict[str, tuple[float, float]]:
        emit(
            "COMPONENT",
            cid,
            {
                "layerId": 1,
                "x": x,
                "y": y,
                "angle": 0,
                "attrs": {**attrs, "Designator": des},
            },
        )
        pad_xy: dict[str, tuple[float, float]] = {}
        for pnum, net, dx, dy, plid, pw, ph in pad_defs:
            wx, wy = x + dx, y + dy
            emit(
                "PAD",
                f"{cid}p{pnum}",
                {
                    "netName": net,
                    "layerId": plid,
                    "num": pnum,
                    "centerX": wx,
                    "centerY": wy,
                    "padAngle": 0,
                    "defaultPad": ["RECT", pw, ph, 0],
                },
            )
            pad_xy[pnum] = (wx, wy)
        return pad_xy

    # Old MCU U1 (16 pads around (500, 600))
    u1_pads = [
        ("1", "OSC_IN", -120, -40, 1, 24, 16),
        ("2", "OSC_OUT", -120, 40, 1, 24, 16),
        ("3", "VDD33", -40, -120, 1, 16, 24),
        ("4", "GND", 40, -120, 1, 16, 24),
        ("5", "SPI_SCK", 120, 100, 1, 24, 16),
        ("6", "SPI_MOSI", 120, 60, 1, 24, 16),
        ("7", "SPI_CS", 120, 20, 1, 24, 16),
        ("8", "I2C_SCL", 120, -20, 1, 24, 16),
        ("9", "I2C_SDA", 120, -60, 1, 24, 16),
        ("10", "ADC_IN0", 120, -100, 1, 24, 16),
        ("11", "USB_DP", -40, 120, 1, 16, 24),
        ("12", "USB_DM", 40, 120, 1, 16, 24),
        ("13", "GND", -120, -80, 1, 24, 16),
        ("14", "VDD33", -120, 80, 1, 24, 16),
        ("15", "NRST", 0, 120, 1, 16, 24),
        ("16", "BOOT0", 0, -120, 1, 16, 24),
    ]
    u1_xy = add_comp_and_pads(
        "c_u1",
        "U1",
        500,
        600,
        {
            "Manufacturer Part": "STM32F103C8T6",
            "Supplier Footprint": "LQFP-48",
            "Footprint": "fp_mcu16",
        },
        u1_pads,
    )

    # Private crystal X1 + load caps C1, C2 + local decoupling C3
    x1_xy = add_comp_and_pads(
        "c_x1",
        "X1",
        300,
        600,
        {"Manufacturer Part": "8MHz_XTAL", "Value": "8MHz", "Footprint": "fp_xtal"},
        [
            ("1", "OSC_IN", 25, -20, 1, 20, 18),
            ("2", "OSC_OUT", 25, 20, 1, 20, 18),
        ],
    )
    c1_xy = add_comp_and_pads(
        "c_c1",
        "C1",
        240,
        540,
        {"Value": "22pF", "Footprint": "fp_0603"},
        [("1", "OSC_IN", 20, 0, 1, 18, 16), ("2", "GND", -20, 0, 1, 18, 16)],
    )
    c2_xy = add_comp_and_pads(
        "c_c2",
        "C2",
        240,
        660,
        {"Value": "22pF", "Footprint": "fp_0603"},
        [("1", "OSC_OUT", 20, 0, 1, 18, 16), ("2", "GND", -20, 0, 1, 18, 16)],
    )
    add_comp_and_pads(
        "c_c3",
        "C3",
        460,
        440,
        {"Value": "100nF", "Footprint": "fp_0603"},
        [("1", "VDD33", 0, 20, 1, 16, 18), ("2", "GND", 0, -20, 1, 16, 18)],
    )

    # Frozen Island 1: U2 (SPI DAC) + U3 (OPA2197 op-amp)
    u2_xy = add_comp_and_pads(
        "c_u2",
        "U2",
        1500,
        800,
        {"Manufacturer Part": "MCP4921", "Value": "MCP4921", "Footprint": "fp_soic8"},
        [
            ("1", "VDD33", -80, -60, 1, 24, 16),
            ("2", "GND", -80, -20, 1, 24, 16),
            ("3", "SPI_CS", -80, 20, 1, 24, 16),
            ("4", "SPI_SCK", -80, 60, 1, 24, 16),
            ("5", "SPI_MOSI", 80, 60, 1, 24, 16),
            ("6", "DAC_OUT", 80, 0, 1, 24, 16),
            ("7", "VDD33", 80, -40, 1, 24, 16),
            ("8", "GND", 80, -80, 1, 24, 16),
        ],
    )
    u3_xy = add_comp_and_pads(
        "c_u3",
        "U3",
        1850,
        800,
        {"Manufacturer Part": "OPA2197", "Value": "OPA2197", "Footprint": "fp_soic8"},
        [
            ("1", "DAC_OUT", -80, 0, 1, 24, 16),
            ("2", "ANALOG_OUT", 80, 0, 1, 24, 16),
            ("3", "VDD33", -80, -60, 1, 24, 16),
            ("4", "GND", -80, 60, 1, 24, 16),
        ],
    )

    # Frozen Island 2: H1 (sensor header sharing SPI_SCK with U2!)
    h1_xy = add_comp_and_pads(
        "c_h1",
        "H1",
        1500,
        350,
        {"Manufacturer Part": "HDR-1x6", "Value": "SENSOR_HDR", "Footprint": "fp_hdr6"},
        [
            ("1", "SPI_SCK", -60, 80, 12, 30, 30),
            ("2", "I2C_SCL", -60, 40, 12, 30, 30),
            ("3", "I2C_SDA", -60, 0, 12, 30, 30),
            ("4", "ADC_IN0", -60, -40, 12, 30, 30),
            ("5", "USB_DP", 60, 40, 12, 30, 30),
            ("6", "USB_DM", 60, 0, 12, 30, 30),
        ],
    )

    # Internal Frozen copper trace: DAC_OUT (U2.6 -> U3.1) -> MUST be 100% preserved!
    dac_line_id = emit(
        "LINE",
        "ln_dac_internal",
        {
            "netName": "DAC_OUT",
            "layerId": 1,
            "startX": u2_xy["6"][0],
            "startY": u2_xy["6"][1],
            "endX": u3_xy["1"][0],
            "endY": u3_xy["1"][1],
            "width": 10,
        },
    )

    # Shared SPI_SCK trunk (U2.4 -> H1.1) -> MUST be 100% preserved!
    sck_trunk = emit(
        "LINE",
        "ln_sck_trunk",
        {
            "netName": "SPI_SCK",
            "layerId": 1,
            "startX": u2_xy["4"][0],
            "startY": u2_xy["4"][1],
            "endX": h1_xy["1"][0],
            "endY": h1_xy["1"][1],
            "width": 8,
        },
    )
    # Dangling branch stub from trunk midpoint -> U1.5 -> MUST be stripped!
    junc_x = 0.5 * (u2_xy["4"][0] + h1_xy["1"][0])
    junc_y = 0.5 * (u2_xy["4"][1] + h1_xy["1"][1])
    sck_mcu_branch = emit(
        "LINE",
        "ln_sck_branch_u1",
        {
            "netName": "SPI_SCK",
            "layerId": 1,
            "startX": junc_x,
            "startY": junc_y,
            "endX": u1_xy["5"][0],
            "endY": u1_xy["5"][1],
            "width": 8,
        },
    )

    # Pure-surgery traces (OSC_IN & OSC_OUT) -> MUST be stripped!
    osc_in_ln = emit(
        "LINE",
        "ln_osc_in",
        {
            "netName": "OSC_IN",
            "layerId": 1,
            "startX": u1_xy["1"][0],
            "startY": u1_xy["1"][1],
            "endX": x1_xy["1"][0],
            "endY": x1_xy["1"][1],
            "width": 8,
        },
    )
    osc_in_cap_ln = emit(
        "LINE",
        "ln_osc_in_cap",
        {
            "netName": "OSC_IN",
            "layerId": 1,
            "startX": x1_xy["1"][0],
            "startY": x1_xy["1"][1],
            "endX": c1_xy["1"][0],
            "endY": c1_xy["1"][1],
            "width": 8,
        },
    )
    osc_out_ln = emit(
        "LINE",
        "ln_osc_out",
        {
            "netName": "OSC_OUT",
            "layerId": 1,
            "startX": u1_xy["2"][0],
            "startY": u1_xy["2"][1],
            "endX": x1_xy["2"][0],
            "endY": x1_xy["2"][1],
            "width": 8,
        },
    )
    osc_out_cap_ln = emit(
        "LINE",
        "ln_osc_out_cap",
        {
            "netName": "OSC_OUT",
            "layerId": 1,
            "startX": x1_xy["2"][0],
            "startY": x1_xy["2"][1],
            "endX": c2_xy["1"][0],
            "endY": c2_xy["1"][1],
            "width": 8,
        },
    )

    # Old MCU private antenna PROHIBIT region overlapping U1 -> MUST be stripped!
    ant_region_id = emit(
        "REGION",
        "rg_old_mcu_ant",
        {
            "regionType": "PROHIBIT",
            "layerId": 1,
            "name": "OLD_ANT_KEEPOUT",
            "prohibitTypes": ["COPPER", "TRACK", "VIA"],
            "path": [["R", 380, 740, 240, 280, 0]],
        },
    )

    epcb2_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return {
        "project_path": eprj3_path,
        "epcb2_path": epcb2_path,
        "dac_line_id": dac_line_id,
        "sck_trunk_ids": {sck_trunk},
        "sck_mcu_branch_id": sck_mcu_branch,
        "osc_line_ids": {osc_in_ln, osc_in_cap_ln, osc_out_ln, osc_out_cap_ln},
        "ant_region_id": ant_region_id,
    }


def _build_synthetic_mcu_pdf(tmp_path: Path, filename: str, part: str, pkg: str, pin_rows: list[str]) -> Path:
    pdf_path = tmp_path / filename
    page1 = [
        f"{part} Datasheet Rev 1.0",
        f"Part Number: {part}",
        "Manufacturer: WaveTestSilicon",
        f"Package: {pkg}",
        "VDD Range: 2.0V to 3.6V",
        "Peak Supply Current: 120 mA",
        "Fastest Rise Time: 2.0 ns",
        "Max Bus Frequency: 120 MHz",
        "External Clock: 16MHz external crystal resonator",
        "Crystal Load Capacitance: 12 pF",
    ]
    page2 = [f"Table 1: {part} Pin Definitions ({pkg})"] + pin_rows
    return write_deterministic_datasheet_pdf(pdf_path, [page1, page2])


def _build_clean_framed_schematic() -> SchematicDocument:
    """Construct a textbook framed, directly-wired, upright-rail-flagged SchematicDocument."""
    doc = SchematicDocument(
        source_path=Path("clean_framed.esch2"),
        doc_uuid="clean_sch",
        client="test",
        max_ticket=100,
        sch_block_start_line=0,
        sch_block_end_line=0,
    )
    # 2 dashed functional RECT frames + 2 bold TEXT headers
    doc.compacted_records[("RECT", "f1")] = RawRecord(
        "SCH", "clean_sch", "test", "RECT", "f1", 1,
        {"dotX1": 0, "dotY1": 0, "dotX2": 600, "dotY2": 400, "strokeStyle": "DASH"}, 1,
    )
    doc.compacted_records[("RECT", "f2")] = RawRecord(
        "SCH", "clean_sch", "test", "RECT", "f2", 2,
        {"dotX1": 800, "dotY1": 0, "dotX2": 1400, "dotY2": 400, "strokeStyle": "DASH"}, 2,
    )
    doc.compacted_records[("TEXT", "t1")] = RawRecord(
        "SCH", "clean_sch", "test", "TEXT", "t1", 3,
        {"value": "1. POWER & DECOUPLING", "fontSize": 14, "fontWeight": True}, 3,
    )
    doc.compacted_records[("TEXT", "t2")] = RawRecord(
        "SCH", "clean_sch", "test", "TEXT", "t2", 4,
        {"value": "2. MCU & PERIPHERALS", "fontSize": 14, "fontWeight": True}, 4,
    )

    # Symbols: 2-pin vertical passive, 2-pin IC, Power flag (+Y), Ground flag (-Y)
    doc.symbol_pins["sym_2p"] = {
        "p1": SchSymbolPin("p1", 0, 20, 10, 270, "1", "1"),
        "p2": SchSymbolPin("p2", 0, -20, 10, 90, "2", "2"),
    }
    doc.symbol_pins["sym_pwr"] = {
        "p1": SchSymbolPin("p1", 0, 0, 10, 90, "1", "3V3"),
    }
    doc.symbol_pins["sym_gnd"] = {
        "p1": SchSymbolPin("p1", 0, 0, 10, 270, "1", "GND"),
    }
    doc.symbol_pins["sym_ic"] = {
        "p1": SchSymbolPin("p1", 40, 20, 10, 0, "1", "SIG_A"),
        "p2": SchSymbolPin("p2", 40, -20, 10, 0, "2", "SIG_B"),
        "p3": SchSymbolPin("p3", -40, 20, 10, 180, "3", "SIG_C"),
        "p4": SchSymbolPin("p4", -40, -20, 10, 180, "4", "VDD"),
    }

    # Block 1: C1, C2 vertical parallel caps + Power (+Y) & Ground (-Y) flags
    doc.components["C1"] = SchComponent("C1", 10, "1", 200, 200, 0, False, designator="C1", symbol_uuid="sym_2p")
    doc.components["C2"] = SchComponent("C2", 11, "1", 290, 200, 0, False, designator="C2", symbol_uuid="sym_2p")
    doc.components["R1"] = SchComponent("R1", 12, "1", 420, 200, 0, False, designator="R1", symbol_uuid="sym_2p")
    doc.components["R2"] = SchComponent("R2", 13, "1", 510, 200, 0, False, designator="R2", symbol_uuid="sym_2p")

    doc.components["NF_3V3"] = SchComponent(
        "NF_3V3", 14, "1", 200, 280, 0, False,
        name="3V3", symbol_uuid="sym_pwr", is_net_flag=True, global_net_name="3V3",
    )
    doc.components["NF_GND"] = SchComponent(
        "NF_GND", 15, "1", 200, 120, 0, False,
        name="GND", symbol_uuid="sym_gnd", is_net_flag=True, global_net_name="GND",
    )

    # Block 2: U1 and U2 directly wired on SIG_A, SIG_B, SIG_C
    doc.components["U1"] = SchComponent("U1", 20, "1", 960, 200, 0, False, designator="U1", symbol_uuid="sym_ic")
    doc.components["U2"] = SchComponent("U2", 21, "1", 1220, 200, 0, False, designator="U2", symbol_uuid="sym_ic")

    # Wires: 3V3 top bus (vertical stem UP to flag)
    doc.wires["w_3v3"] = SchWireGroup(
        "w_3v3", 30, "3V3", resolved_net="3V3",
        segments=[
            SchWireSegment("s1", 30, "w_3v3", 200, 220, 200, 280),
            SchWireSegment("s2", 31, "w_3v3", 200, 250, 290, 250),
            SchWireSegment("s3", 32, "w_3v3", 290, 220, 290, 250),
        ],
    )
    # GND bottom bus (vertical stem DOWN to flag)
    doc.wires["w_gnd"] = SchWireGroup(
        "w_gnd", 33, "GND", resolved_net="GND",
        segments=[
            SchWireSegment("s4", 33, "w_gnd", 200, 180, 200, 120),
            SchWireSegment("s5", 34, "w_gnd", 200, 150, 290, 150),
            SchWireSegment("s6", 35, "w_gnd", 290, 180, 290, 150),
        ],
    )
    # Direct R1 <-> R2 signal wire + direct U1 <-> U2 signal wires
    doc.wires["w_sig_r"] = SchWireGroup(
        "w_sig_r", 40, "SIG_R", resolved_net="SIG_R",
        segments=[SchWireSegment("sr1", 40, "w_sig_r", 420, 220, 510, 220)],
    )
    doc.wires["w_sig_a"] = SchWireGroup(
        "w_sig_a", 41, "SIG_A", resolved_net="SIG_A",
        segments=[SchWireSegment("sa1", 41, "w_sig_a", 1000, 220, 1180, 220)],
    )
    doc.wires["w_sig_b"] = SchWireGroup(
        "w_sig_b", 42, "SIG_B", resolved_net="SIG_B",
        segments=[SchWireSegment("sb1", 42, "w_sig_b", 1000, 180, 1180, 180)],
    )
    return doc


def _build_clean_45_parallel_pcb() -> PcbDocument:
    """Construct a clean 4-layer PCB with cardinal close decoupling, 8 parallel 45° bus lanes & aligned vias."""
    doc = PcbDocument(
        source_path=Path("clean_45.epcb2"),
        doc_uuid="clean_pcb",
        client="test",
        max_ticket=100,
        pcb_block_end_line=0,
        layers=_make_4layer_layers(),
        board_outline=_make_board_outline(2000.0, 1200.0),
    )
    # MCU U1 at (400, 600)
    u1_pads = [("1", "VDD", -100, -40, 1, 20, 16), ("2", "GND", -100, 40, 1, 20, 16)]
    for i in range(8):
        u1_pads.append((str(3 + i), f"D{i}", 100, -70 + i * 20, 1, 22, 14))
    _add_comp_with_pads(
        doc, "c_u1", "U1", 400, 600, u1_pads, angle=0, fp_uuid="fp_u1",
    )
    # Edge-aligned cardinal decoupling caps within ~65 mil of U1
    for i in range(4):
        cx = 230.0
        cy = 500.0 + i * 65.0
        _add_comp_with_pads(
            doc,
            f"c_cap{i}",
            f"C{i + 1}",
            cx,
            cy,
            [("1", "VDD", 20, 0, 1, 18, 16), ("2", "GND", -20, 0, 1, 18, 16)],
            angle=0,
            fp_uuid="fp_cap",
        )
    # Header H1 aligned right side
    h1_pads = [(str(1 + i), f"D{i}", 0, -70 + i * 20, 12, 30, 30) for i in range(8)]
    _add_comp_with_pads(doc, "c_h1", "H1", 1400, 660, h1_pads, angle=0, fp_uuid="fp_h1")

    # 8 parallel 45° mitered bus lanes at uniform 18 mil pitch
    for i in range(8):
        y0 = 530.0 + i * 20.0
        y1 = y0 + 60.0
        xm1 = 760.0
        xm2 = 820.0
        doc.lines[f"bus_{i}_a"] = LinePrimitive(f"bus_{i}_a", 10 + i * 3, f"D{i}", 1, 500.0, y0, xm1, y0, 8.0)
        doc.lines[f"bus_{i}_b"] = LinePrimitive(f"bus_{i}_b", 11 + i * 3, f"D{i}", 1, xm1, y0, xm2, y1, 8.0)
        doc.lines[f"bus_{i}_c"] = LinePrimitive(f"bus_{i}_c", 12 + i * 3, f"D{i}", 1, xm2, y1, 1400.0, y1, 8.0)

    # Collinear grid-snapped GND fanout vias
    for i in range(4):
        doc.vias[f"v_gnd_{i}"] = ViaPrimitive(
            f"v_gnd_{i}", 50 + i, "GND", 180.0, 500.0 + i * 60.0, 12.0, 22.0
        )
    return doc


# ---------------------------------------------------------------------------
# 1. open_pattern_distill Tests (3 tests)
# ---------------------------------------------------------------------------


def test_load_distilled_priors_default_and_fallback(tmp_path: Path) -> None:
    priors = load_distilled_priors(PRIORS_JSON)
    assert isinstance(priors, DistilledDesignPriors)
    assert priors.corpus_board_count >= 8
    assert priors.corpus_sch_page_count >= 1
    assert priors.schematic.block_gutter_10mil >= 100.0
    assert priors.pcb.passive_axis_aligned_ratio > 0.8
    assert priors.pcb.river_lane_pitch_mil > 0.0

    # Nonexistent path falls back gracefully to default DistilledDesignPriors
    fallback = load_distilled_priors(tmp_path / "does_not_exist_priors.json")
    assert isinstance(fallback, DistilledDesignPriors)
    assert fallback.corpus_board_count == 0
    assert fallback.pcb.river_track_width_mil > 0.0


def test_distill_open_source_board_priors_deterministic_json_roundtrip(tmp_path: Path) -> None:
    out_a = tmp_path / "priors_a.json"
    out_b = tmp_path / "priors_b.json"

    p_a = distill_open_source_board_priors(board_paths=[CASE_4LAYER_DIR], output_json_path=out_a)
    p_b = distill_open_source_board_priors(board_paths=[CASE_4LAYER_DIR], output_json_path=out_b)

    assert out_a.is_file() and out_b.is_file()
    assert out_a.read_text(encoding="utf-8") == out_b.read_text(encoding="utf-8")
    assert p_a.to_dict() == p_b.to_dict()
    assert p_a.corpus_board_count == 1

    loaded = DistilledDesignPriors.from_dict(json.loads(out_a.read_text(encoding="utf-8")))
    assert loaded.to_dict() == p_a.to_dict()


def test_compute_board_aesthetic_score_clean_beats_scattered_by_20plus() -> None:
    priors = load_distilled_priors(PRIORS_JSON)
    scattered_pcb = parse_epcb2(CASE_4LAYER_DIR / "pcb" / "PCB1.epcb2")
    scattered_sch = parse_esch2(CASE_4LAYER_DIR / "sch" / "Schematic1" / "P1.esch2")
    scattered_score = compute_board_aesthetic_score(scattered_pcb, scattered_sch, priors)

    clean_pcb = _build_clean_45_parallel_pcb()
    clean_sch = _build_clean_framed_schematic()
    clean_score = compute_board_aesthetic_score(clean_pcb, clean_sch, priors)

    assert clean_score["sch_score"] > scattered_score["sch_score"] + 20.0
    assert clean_score["pcb_score"] > scattered_score["pcb_score"] + 20.0
    assert clean_score["overall_score"] - scattered_score["overall_score"] >= 20.0


# ---------------------------------------------------------------------------
# 2. circuit_islands Tests (5 tests)
# ---------------------------------------------------------------------------


def test_partition_board_islands_synthetic_preserves_frozen_and_strips_surgery(tmp_path: Path) -> None:
    fx = _write_synthetic_multi_island_epcb2(tmp_path)
    doc = parse_epcb2(fx["epcb2_path"])

    part = partition_board_islands(doc)

    assert part.old_mcu_designator == "U1"
    for des in ("U1", "X1", "C1", "C2", "C3"):
        assert des in part.surgery_designators, f"Expected {des} in surgery_island"
    for des in ("U2", "U3", "H1"):
        assert des in part.frozen_designators, f"Expected {des} in frozen_islands"

    preserved = set(part.preserved_line_ids)
    stripped = set(part.stripped_line_ids)

    # 100% preserve internal DAC_OUT copper line ID and Frozen<->Frozen SPI_SCK trunk IDs
    assert fx["dac_line_id"] in preserved
    assert fx["dac_line_id"] not in stripped
    assert fx["sck_trunk_ids"].issubset(preserved)
    assert fx["sck_trunk_ids"].isdisjoint(stripped)

    # Strip dangling MCU branch stub, surgery-private OSC traces, and old MCU antenna PROHIBIT region
    assert fx["sck_mcu_branch_id"] in stripped
    assert fx["osc_line_ids"].issubset(stripped)
    assert fx["ant_region_id"] in set(part.stripped_region_ids)


def test_match_island_ports_to_mcu_contract_capability_and_monotonic_bus(tmp_path: Path) -> None:
    pin_rows = [
        "| 1 | VDD_1 | POWER | No | - | Digital 3.3V supply |",
        "| 2 | VSS_1 | GND | No | - | Digital ground |",
        "| 3 | OSC_IN | CLOCK | No | OSC | 16MHz crystal input |",
        "| 4 | OSC_OUT | CLOCK | No | OSC | 16MHz crystal output |",
        "| 5 | NRST | RESET | No | RESET | Active-low reset |",
        "| 6 | BOOT0 | BOOT | No | BOOT | Boot select |",
        "| 7 | PA0 | IO | No | GPIO,ADC | ADC0 input |",
        "| 8 | PA1 | IO | No | GPIO,ADC | ADC1 input |",
        "| 9 | PA2 | IO | No | GPIO,DAC,PWM | DAC0/PWM0 output |",
        "| 10 | PA3 | IO | Yes | GPIO,PWM | PWM1 output |",
        "| 11 | PA4 | IO | Yes | GPIO,SPI | SPI1 NSS |",
        "| 12 | PA5 | IO | Yes | GPIO,SPI | SPI1 SCK |",
        "| 13 | PA6 | IO | Yes | GPIO,SPI | SPI1 MISO |",
        "| 14 | PA7 | IO | Yes | GPIO,SPI | SPI1 MOSI |",
        "| 15 | VSS_2 | GND | No | - | Ground |",
        "| 16 | VDD_2 | POWER | No | - | 3.3V supply |",
        "| 17 | PB0 | IO | Yes | GPIO | Camera D0 |",
        "| 18 | PB1 | IO | Yes | GPIO | Camera D1 |",
        "| 19 | PB2 | IO | Yes | GPIO | Camera D2 |",
        "| 20 | PB3 | IO | Yes | GPIO | Camera D3 |",
        "| 21 | PB6 | IO | Yes | GPIO,I2C_SCL | I2C1 SCL |",
        "| 22 | PB7 | IO | Yes | GPIO,I2C_SDA | I2C1 SDA |",
        "| 23 | USB_DM | IO | Yes | USB_DM,GPIO | Native USB D- |",
        "| 24 | USB_DP | IO | Yes | USB_DP,GPIO | Native USB D+ |",
        "| 25 | SWDIO | DEBUG | Yes | SWD | Debug data |",
        "| 26 | SWCLK | DEBUG | Yes | SWD | Debug clock |",
        "| 27 | PC13 | IO | Yes | GPIO | Spare IO |",
        "| 28 | PC14 | IO | Yes | GPIO | Spare IO |",
        "| 29 | PC15 | IO | Yes | GPIO | Spare IO |",
        "| 30 | PD0 | IO | Yes | GPIO | Spare IO |",
        "| 31 | VSSA | GND | No | - | Analog ground |",
        "| 32 | VDDA | POWER | No | - | Analog 3.3V |",
    ]
    pdf_p = _build_synthetic_mcu_pdf(tmp_path, "SYNTH_MCU32.pdf", "SYNTH_MCU32", "LQFP-32", pin_rows)
    profile = ingest_mcu_datasheet(pdf_p, allow_live_lcsc=False)

    ports = [
        BoundaryPort("USB_DP", "ISL_1", "USB_POWER", ["J1"], (1200, 700), required_capability="USB_DP", priority=1),
        BoundaryPort("USB_DM", "ISL_1", "USB_POWER", ["J1"], (1200, 680), required_capability="USB_DM", priority=1),
        BoundaryPort("ADC_IN0", "ISL_2", "ANALOG_DDS_RF", ["U2"], (900, 500), required_capability="ADC", priority=2),
        BoundaryPort("DAC_OUT", "ISL_2", "ANALOG_DDS_RF", ["U2"], (900, 540), required_capability="DAC", priority=2),
        BoundaryPort("I2C_SCL", "ISL_3", "SENSOR_PERIPHERAL", ["H1"], (1100, 400), required_capability="I2C_SCL", priority=2),
        BoundaryPort("I2C_SDA", "ISL_3", "SENSOR_PERIPHERAL", ["H1"], (1100, 380), required_capability="I2C_SDA", priority=2),
        BoundaryPort("SPI_SCK", "ISL_3", "SENSOR_PERIPHERAL", ["H1"], (1100, 460), required_capability="SPI_SCK", priority=2),
        BoundaryPort("SPI_MOSI", "ISL_3", "SENSOR_PERIPHERAL", ["H1"], (1100, 440), required_capability="SPI_MOSI", priority=2),
        BoundaryPort("CAM_D0", "ISL_4", "CAMERA_DVP", ["CAM1"], (1200, 300), required_capability="GPIO", bus_group="CAM_D", bus_bit_index=0, priority=3),
        BoundaryPort("CAM_D1", "ISL_4", "CAMERA_DVP", ["CAM1"], (1200, 320), required_capability="GPIO", bus_group="CAM_D", bus_bit_index=1, priority=3),
        BoundaryPort("CAM_D2", "ISL_4", "CAMERA_DVP", ["CAM1"], (1200, 340), required_capability="GPIO", bus_group="CAM_D", bus_bit_index=2, priority=3),
        BoundaryPort("CAM_D3", "ISL_4", "CAMERA_DVP", ["CAM1"], (1200, 360), required_capability="GPIO", bus_group="CAM_D", bus_bit_index=3, priority=3),
    ]
    part = BoardIslandPartition(
        old_mcu_id="c_u1",
        old_mcu_designator="U1",
        old_mcu_part="OLD_MCU",
        old_mcu_package="LQFP-48",
        old_mcu_layer_id=1,
        old_mcu_bbox_mil=(400, 400, 600, 600),
        surgery_cavity_mil=(350, 350, 650, 650),
        surgery_island=CircuitIsland("ISL_SURG", "Old MCU", "SURGERY_MCU", False, ["c_u1"], ["U1"]),
        boundary_ports=ports,
    )

    res = match_island_ports_to_mcu_contract(part, profile)
    assert res.unmatched_ports == []
    assert len(res.assignments) == len(ports)
    # Every assigned pin number must be unique
    assert len(set(res.pin_to_net.keys())) == len(ports)

    by_net = {a.net_name: a for a in res.assignments}
    assert by_net["USB_DP"].target_pin_number == "24"
    assert by_net["USB_DM"].target_pin_number == "23"
    assert by_net["ADC_IN0"].matched_capability == "ADC"
    assert by_net["ADC_IN0"].target_pin_number in ("7", "8", "9", "10", "11", "12", "13", "14")
    assert by_net["DAC_OUT"].matched_capability in ("DAC", "PWM")
    assert by_net["I2C_SCL"].target_pin_number == "21"
    assert by_net["I2C_SDA"].target_pin_number == "22"
    assert by_net["SPI_SCK"].target_pin_number in ("11", "12", "13", "14")
    assert by_net["SPI_MOSI"].target_pin_number in ("11", "12", "13", "14")
    assert "CAM_D" in res.bus_coherence_summary


def test_match_island_ports_overflow_reports_honestly(tmp_path: Path) -> None:
    tiny_rows = [
        "| 1 | VDD | POWER | No | - | 3.3V |",
        "| 2 | VSS | GND | No | - | GND |",
        "| 3 | NRST | RESET | No | RESET | Reset |",
        "| 4 | PA0 | IO | No | GPIO | IO0 |",
        "| 5 | PA1 | IO | No | GPIO | IO1 |",
        "| 6 | PA2 | IO | No | GPIO | IO2 |",
    ]
    pdf_p = _build_synthetic_mcu_pdf(tmp_path, "TINY6.pdf", "TINY6", "SOT23-6", tiny_rows)
    profile = ingest_mcu_datasheet(pdf_p, allow_live_lcsc=False)

    ports = [
        BoundaryPort(f"SIG_{i}", "ISL_1", "SENSOR_PERIPHERAL", ["H1"], (900, 300 + i * 20), required_capability="GPIO")
        for i in range(7)
    ] + [
        BoundaryPort("USB_DP", "ISL_1", "USB_POWER", ["J1"], (900, 500), required_capability="USB_DP", priority=1),
        BoundaryPort("USB_DM", "ISL_1", "USB_POWER", ["J1"], (900, 520), required_capability="USB_DM", priority=1),
    ]
    part = BoardIslandPartition(
        old_mcu_id="c_u1",
        old_mcu_designator="U1",
        old_mcu_part="OLD_MCU",
        old_mcu_package="LQFP-48",
        old_mcu_layer_id=1,
        old_mcu_bbox_mil=(400, 400, 600, 600),
        surgery_cavity_mil=(350, 350, 650, 650),
        surgery_island=CircuitIsland("ISL_SURG", "Old MCU", "SURGERY_MCU", False, ["c_u1"], ["U1"]),
        boundary_ports=ports,
    )

    res = match_island_ports_to_mcu_contract(part, profile)
    assert len(res.unmatched_ports) >= 4
    assert len(res.resource_conflicts) >= 1


def test_execute_island_preserving_mcu_upgrade_hitl_gate_and_literal_bool(tmp_path: Path) -> None:
    fx = _write_synthetic_multi_island_epcb2(tmp_path)
    out_dir = tmp_path / "should_not_be_created"

    # confirmed=False -> strict read-only preview, zero disk writes
    res_false = execute_island_preserving_mcu_upgrade(
        project_path=fx["project_path"],
        target_mcu="STM32G431CBT6",
        output_dir=out_dir,
        confirmed=False,
        allow_live_lcsc=False,
    )
    assert res_false["ok"] is True
    assert res_false["status"] == "CONFIRMATION_REQUIRED"
    assert res_false["applied"] is False
    assert res_false["needs_confirmation"] is True
    assert not out_dir.exists()

    # confirmed="yes" (truthy non-bool string) -> MUST be rejected by `confirmed is not True`
    res_str = execute_island_preserving_mcu_upgrade(
        project_path=fx["project_path"],
        target_mcu="STM32G431CBT6",
        output_dir=out_dir,
        confirmed="yes",  # type: ignore[arg-type]
        allow_live_lcsc=False,
    )
    assert res_str["ok"] is True
    assert res_str["status"] == "CONFIRMATION_REQUIRED"
    assert res_str["applied"] is False
    assert not out_dir.exists()


@pytest.mark.skipif(
    not (LOCAL_WIFI3_EPCB2.is_file() and LOCAL_AD9833_EPCB2.is_file()),
    reason="local_WIFI3 / local_AD9833 prepared fixtures not present",
)
def test_partition_board_islands_real_local_wifi3_and_ad9833() -> None:
    wifi_doc = parse_epcb2(LOCAL_WIFI3_EPCB2)
    wifi_part = partition_board_islands(wifi_doc)
    assert len(wifi_part.frozen_component_ids) == 25

    ad_doc = parse_epcb2(LOCAL_AD9833_EPCB2)
    ad_part = partition_board_islands(ad_doc)
    top_total = sum(1 for c in ad_doc.components.values() if c.layer_id == 1)
    top_frozen = sum(1 for cid in ad_part.frozen_component_ids if ad_doc.components[cid].layer_id == 1)
    assert top_total == 77
    assert top_frozen == 77


# ---------------------------------------------------------------------------
# 3. sch_block_layout Tests (2 tests)
# ---------------------------------------------------------------------------


def test_plan_hierarchical_schematic_blocks_non_overlapping_and_motifs() -> None:
    specs = [
        {"des": "J1", "role": "usb", "cid": "C165948", "nets": {"A1": "GND", "A4": "5V", "A5": "CC1", "B5": "CC2"}},
        {"des": "R_CC1", "role": "usb_cc", "cid": "C25905", "nets": {"1": "CC1", "2": "GND"}},
        {"des": "R_CC2", "role": "usb_cc", "cid": "C25905", "nets": {"1": "CC2", "2": "GND"}},
        {"des": "C_IN1", "role": "pwr_in", "cid": "C15849", "nets": {"1": "5V", "2": "GND"}},
        {"des": "U2", "role": "ldo", "cid": "C6186", "nets": {"1": "GND", "2": "3V3", "3": "5V"}},
        {"des": "C_OUT1", "role": "pwr_out", "cid": "C45783", "nets": {"1": "3V3", "2": "GND"}},
        {"des": "X1", "role": "mcu_crystal", "cid": "C13738", "nets": {"1": "OSC_IN", "2": "GND", "3": "OSC_OUT", "4": "GND"}},
        {"des": "C_XL1", "role": "mcu_crystal_cap", "cid": "C1804", "nets": {"1": "OSC_IN", "2": "GND"}},
        {"des": "C_XL2", "role": "mcu_crystal_cap", "cid": "C1804", "nets": {"1": "OSC_OUT", "2": "GND"}},
        {"des": "R_RST", "role": "rst_pull", "cid": "C25804", "nets": {"1": "3V3", "2": "NRST"}},
        {"des": "C_RST", "role": "rst_cap", "cid": "C1525", "nets": {"1": "NRST", "2": "GND"}},
        {"des": "SW1", "role": "sw_en", "cid": "C318884", "nets": {"1": "NRST", "2": "GND"}},
        {"des": "U1", "role": "mcu", "cid": "C8734", "nets": {"1": "3V3", "2": "GND", "5": "OSC_IN", "6": "OSC_OUT", "7": "NRST"}},
        {"des": "C_D1", "role": "mcu_cap", "cid": "C1525", "nets": {"1": "3V3", "2": "GND"}},
        {"des": "C_D2", "role": "mcu_cap", "cid": "C1525", "nets": {"1": "3V3", "2": "GND"}},
        {"des": "C_D3", "role": "mcu_cap", "cid": "C1525", "nets": {"1": "3V3", "2": "GND"}},
        {"des": "C_D4", "role": "mcu_cap", "cid": "C1525", "nets": {"1": "3V3", "2": "GND"}},
        {"des": "LED1", "role": "led_pwr", "cid": "C2286", "nets": {"1": "3V3", "2": "LED1_K"}},
        {"des": "R_LED1", "role": "led_pwr_r", "cid": "C21190", "nets": {"1": "LED1_K", "2": "GND"}},
        {"des": "H_DBG", "role": "hdr_dbg", "cid": "C124375", "nets": {"1": "3V3", "2": "SWDIO", "3": "SWCLK", "4": "GND"}},
    ]
    plan = plan_hierarchical_schematic_blocks(specs, mode="full_board")
    blocks = plan["blocks"]
    assert len(blocks) >= 5
    assert plan["summary"]["min_inter_block_gutter"] >= 200.0

    # Zero pairwise block bbox overlap
    for i in range(len(blocks)):
        a = blocks[i]["bbox"]
        for j in range(i + 1, len(blocks)):
            b = blocks[j]["bbox"]
            assert not shapely_box(*a).intersects(shapely_box(*b))

    motif_kinds = {m["kind"] for m in plan["motifs"]}
    for expected in (
        "parallel_shunt_bank",
        "crystal_pi_load",
        "rc_reset_boot",
        "series_led_resistor",
        "usb_cc_pulldown",
    ):
        assert expected in motif_kinds, f"Missing motif {expected} in {motif_kinds}"


def test_generate_framed_schematic_builder_js_contracts() -> None:
    specs = [
        {"des": "U1", "role": "mcu", "cid": "C8734", "nets": {"1": "3V3", "2": "GND"}},
        {"des": "C1", "role": "mcu_cap", "cid": "C1525", "nets": {"1": "3V3", "2": "GND"}},
    ]
    plan_full = plan_hierarchical_schematic_blocks(specs, mode="full_board")
    js_full = generate_framed_schematic_builder_js(plan_full, "page_uuid_1")
    for token in ("subPartList", "requiredPinNums", "orientTwoPin", "sch_PrimitiveRectangle", "runImportChanges = true"):
        assert token in js_full

    plan_isl = plan_hierarchical_schematic_blocks(specs, mode="circuit_islands")
    js_isl = generate_framed_schematic_builder_js(
        plan_isl, "page_uuid_2", clear_page=False, delete_designators=["U1", "C1"]
    )
    assert "runImportChanges = false" in js_isl
    assert '"U1"' in js_isl and '"C1"' in js_isl


# ---------------------------------------------------------------------------
# 4. pcb_gloss_river Tests (5 tests)
# ---------------------------------------------------------------------------


def test_place_mcu_tight_passive_macrocell_and_aligned_fanout_vias() -> None:
    doc = PcbDocument(
        source_path=Path("macrocell.epcb2"),
        doc_uuid="mc_pcb",
        client="test",
        max_ticket=10,
        pcb_block_end_line=0,
        layers=_make_4layer_layers(),
        board_outline=_make_board_outline(2000.0, 1600.0),
    )
    patcher = SafeEpcb2Patcher(doc)
    mcu = _add_comp_with_pads(
        doc,
        "c_u1",
        "U1",
        900.0,
        800.0,
        [
            ("1", "OSC_IN", -120, -25, 1, 22, 14),
            ("2", "OSC_OUT", -120, 25, 1, 22, 14),
            ("3", "VDD", 120, -60, 1, 22, 14),
            ("4", "GND", 120, -20, 1, 22, 14),
            ("5", "VDD", 120, 20, 1, 22, 14),
            ("6", "GND", 120, 60, 1, 22, 14),
        ],
        fp_uuid="fp_mcu",
        body_bbox=(-130, -110, 130, 110),
    )
    x1 = _add_comp_with_pads(
        doc, "c_x1", "X1", 200.0, 200.0,
        [("1", "OSC_IN", -25, 0, 1, 20, 18), ("2", "OSC_OUT", 25, 0, 1, 20, 18)],
        fp_uuid="fp_xtal",
    )
    c1 = _add_comp_with_pads(
        doc, "c_c1", "C1", 200.0, 350.0,
        [("1", "OSC_IN", -20, 0, 1, 18, 16), ("2", "GND", 20, 0, 1, 18, 16)],
        fp_uuid="fp_0603",
    )
    c2 = _add_comp_with_pads(
        doc, "c_c2", "C2", 200.0, 450.0,
        [("1", "OSC_OUT", -20, 0, 1, 18, 16), ("2", "GND", 20, 0, 1, 18, 16)],
        fp_uuid="fp_0603",
    )
    decoups = [
        _add_comp_with_pads(
            doc, f"c_d{i}", f"C{3 + i}", 1500.0, 300.0 + i * 100.0,
            [("1", "VDD", -20, 0, 1, 18, 16), ("2", "GND", 20, 0, 1, 18, 16)],
            fp_uuid="fp_0603",
        )
        for i in range(3)
    ]

    groups = [
        {"comp": x1, "role": "xtal", "anchor_mcu_pins": ["1", "2"]},
        {"comp": c1, "role": "xtal_cap", "anchor_mcu_pins": ["1"]},
        {"comp": c2, "role": "xtal_cap", "anchor_mcu_pins": ["2"]},
    ] + [{"comp": d, "role": "mcu_cap", "anchor_mcu_pins": ["3" if i == 0 else "5"]} for i, d in enumerate(decoups)]

    res = place_mcu_tight_passive_macrocell(doc, patcher, mcu, groups)
    assert res["placed_count"] == 6

    all_passives = [x1, c1, c2] + decoups
    # Cardinal 0°/90° alignment
    for p in all_passives:
        assert abs(p.angle % 90.0) < 1e-3 or abs((p.angle % 90.0) - 90.0) < 1e-3

    # Zero component_body_box overlaps between passives and against MCU
    boxes = [shapely_box(*component_body_box(doc, mcu))] + [
        shapely_box(*component_body_box(doc, p)) for p in all_passives
    ]
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            assert not boxes[i].intersects(boxes[j]), f"Overlap between box {i} and box {j}"

    # Collinear GND fanout vias on right-side MCU GND pads
    gnd_pads = [p for p in doc.pads.values() if p.id.startswith("c_u1") and p.net_name == "GND"]
    vias_placed = place_aligned_fanout_vias(
        doc, patcher, gnd_pads, "GND", mcu_bbox=component_body_box(doc, mcu)
    )
    assert len(vias_placed) == len(gnd_pads)
    assert len({round(v["rail_coord"], 1) for v in vias_placed}) == 1


def test_route_bus_river_bundle_8_parallel_lanes_and_crossing_fallback() -> None:
    doc = PcbDocument(
        source_path=Path("river.epcb2"),
        doc_uuid="rv_pcb",
        client="test",
        max_ticket=10,
        pcb_block_end_line=0,
        layers=_make_4layer_layers(),
        board_outline=_make_board_outline(2400.0, 1400.0),
    )
    patcher = SafeEpcb2Patcher(doc)

    # 8 monotonic parallel lanes D0..D7 + 2 crossing nets X0, X1
    u1_pads = [(str(i + 1), f"D{i}", 0, i * 28.0, 1, 20, 14) for i in range(8)]
    u1_pads.extend([("9", "X0", 0, 240.0, 1, 20, 14), ("10", "X1", 0, 268.0, 1, 20, 14)])
    h1_pads = [(str(i + 1), f"D{i}", 0, i * 28.0, 12, 26, 20) for i in range(8)]
    # Swap X0 and X1 targets on H1 so they cross D-group / each other!
    h1_pads.extend([("9", "X0", 0, -35.0, 12, 26, 20), ("10", "X1", 0, 268.0, 12, 26, 20)])

    _add_comp_with_pads(doc, "c_u1", "U1", 400.0, 450.0, u1_pads, fp_uuid="fp_bank_a")
    _add_comp_with_pads(doc, "c_h1", "H1", 1600.0, 520.0, h1_pads, fp_uuid="fp_bank_b")

    nets = [f"D{i}" for i in range(8)] + ["X0", "X1"]
    res = route_bus_river_bundle(
        doc, patcher, nets, layer_id=1, trace_width_mil=7.0, lane_gap_mil=8.0, min_clearance_mil=6.8
    )

    assert len(res["routed_nets"]) >= 8
    assert "X0" in res["fallback_nets"]
    for i in range(8):
        assert f"D{i}" in res["routed_nets"]

    # Zero Shapely clearance violations between distinct routed nets
    by_net: dict[str, list[LineString]] = {}
    for ln in doc.lines.values():
        if ln.layer_id == 1:
            by_net.setdefault(ln.net_name, []).append(
                LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
            )
    rnames = sorted(by_net.keys())
    for i in range(len(rnames)):
        for j in range(i + 1, len(rnames)):
            for ls_a in by_net[rnames[i]]:
                for ls_b in by_net[rnames[j]]:
                    # Center-to-center distance >= width (7.0) + gap (6.8) - tolerance
                    assert ls_a.distance(ls_b) >= 7.0 + 6.5


def test_gloss_pcb_routes_collapses_staircase_and_respects_locks() -> None:
    doc = PcbDocument(
        source_path=Path("gloss.epcb2"),
        doc_uuid="gl_pcb",
        client="test",
        max_ticket=10,
        pcb_block_end_line=0,
        layers=_make_4layer_layers(),
        board_outline=_make_board_outline(1600.0, 1200.0),
    )
    patcher = SafeEpcb2Patcher(doc)

    # Unlocked 8-segment staircase SIG_JOG from (200, 200) -> (600, 320)
    jog_pts = [
        (200.0, 200.0), (260.0, 200.0), (260.0, 240.0), (380.0, 240.0),
        (380.0, 280.0), (480.0, 280.0), (480.0, 320.0), (600.0, 320.0), (600.0, 360.0),
    ]
    for i in range(len(jog_pts) - 1):
        patcher.add_line("SIG_JOG", 1, jog_pts[i][0], jog_pts[i][1], jog_pts[i + 1][0], jog_pts[i + 1][1], 8.0)

    # Locked staircase SIG_LOCKED (must remain byte-for-byte identical)
    locked_pts = [(200.0, 600.0), (300.0, 600.0), (300.0, 660.0), (420.0, 660.0), (420.0, 720.0)]
    locked_ids: set[str] = set()
    for i in range(len(locked_pts) - 1):
        lid = patcher.add_line("SIG_LOCKED", 1, locked_pts[i][0], locked_pts[i][1], locked_pts[i + 1][0], locked_pts[i + 1][1], 8.0)
        locked_ids.add(lid)

    # Protected net RF_PROTECTED (must remain byte-for-byte identical)
    prot_pts = [(200.0, 900.0), (320.0, 900.0), (320.0, 960.0), (460.0, 960.0), (460.0, 1000.0)]
    for i in range(len(prot_pts) - 1):
        patcher.add_line("RF_PROTECTED", 1, prot_pts[i][0], prot_pts[i][1], prot_pts[i + 1][0], prot_pts[i + 1][1], 10.0)

    locked_before = {lid: repr(doc.lines[lid]) for lid in locked_ids}
    prot_before = {
        lid: repr(ln) for lid, ln in doc.lines.items() if ln.net_name == "RF_PROTECTED"
    }

    res = gloss_pcb_routes(
        doc, patcher, locked_line_ids=locked_ids, protected_nets={"RF_PROTECTED"}
    )
    jog_after = [ln for ln in doc.lines.values() if ln.net_name == "SIG_JOG"]
    assert len(jog_after) <= 2
    assert res["jogs_eliminated"] >= 4

    # Verify locked & protected traces are 100% untouched byte-for-byte
    for lid, snap in locked_before.items():
        assert lid in doc.lines
        assert repr(doc.lines[lid]) == snap
    for lid, snap in prot_before.items():
        assert lid in doc.lines
        assert repr(doc.lines[lid]) == snap


def test_inspect_rendered_png_pixels_pcb_silkscreen_bleed_vs_clean(tmp_path: Path) -> None:
    def _make_pcb_png(path: Path, bleed: bool) -> None:
        img = Image.new("RGB", (240, 240), (12, 12, 16))
        draw = ImageDraw.Draw(img)
        # Red SMD pads across quadrants
        for px, py in [(60, 60), (170, 60), (60, 170), (170, 170)]:
            draw.rectangle([px - 16, py - 12, px + 16, py + 12], fill=(220, 35, 35))
            if bleed:
                # Yellow silkscreen bleeding directly over the red copper pads
                draw.rectangle([px - 10, py - 10, px + 10, py + 10], fill=(245, 235, 30))
            else:
                # Cleanly separated yellow silkscreen well outside the pads
                draw.rectangle([px - 12, py - 34, px + 12, py - 24], fill=(245, 235, 30))
        img.save(path)

    bad_png = tmp_path / "pcb_bleed.png"
    good_png = tmp_path / "pcb_clean.png"
    _make_pcb_png(bad_png, bleed=True)
    _make_pcb_png(good_png, bleed=False)

    bad_findings = inspect_rendered_png_pixels(bad_png, domain="pcb")
    good_findings = inspect_rendered_png_pixels(good_png, domain="pcb")

    assert any(f["code"] == "PIXEL_SILKSCREEN_BLEED_ON_COPPER" for f in bad_findings)
    assert not any(f["code"] == "PIXEL_SILKSCREEN_BLEED_ON_COPPER" for f in good_findings)


def test_inspect_rendered_png_pixels_sch_text_wire_collision_vs_clean(tmp_path: Path) -> None:
    def _make_sch_png(path: Path, collide: bool) -> None:
        img = Image.new("RGB", (320, 240), (250, 248, 240))
        draw = ImageDraw.Draw(img)
        # Green schematic wire across middle
        draw.line([(40, 120), (280, 120)], fill=(20, 160, 40), width=3)
        if collide:
            # Dark blue text pixels colliding directly on top of the green wire
            for x in range(80, 220, 10):
                draw.rectangle([x, 114, x + 5, 126], fill=(20, 40, 180))
        else:
            # Cleanly separated label text well above the green wire
            for x in range(80, 220, 10):
                draw.rectangle([x, 78, x + 5, 90], fill=(20, 40, 180))
        img.save(path)

    bad_png = tmp_path / "sch_collide.png"
    good_png = tmp_path / "sch_clean.png"
    _make_sch_png(bad_png, collide=True)
    _make_sch_png(good_png, collide=False)

    bad_findings = inspect_rendered_png_pixels(bad_png, domain="sch")
    good_findings = inspect_rendered_png_pixels(good_png, domain="sch")

    assert any(f["code"] == "PIXEL_SCH_TEXT_WIRE_COLLISION" for f in bad_findings)
    assert not any(f["code"] == "PIXEL_SCH_TEXT_WIRE_COLLISION" for f in good_findings)


# ---------------------------------------------------------------------------
# 5. MCP / Orchestrator / CLI Wiring Test (1 test)
# ---------------------------------------------------------------------------


def test_mcp_orchestrator_cli_wiring_for_island_upgrade(monkeypatch: pytest.MonkeyPatch) -> None:
    # MCP Python helper & FastMCP tool signatures
    for fn in (upgrade_mcu_cross_package_json, mcp_upgrade_mcu_cross_package):
        sig = inspect.signature(fn)
        assert "preserve_peripheral_islands" in sig.parameters
        assert "engineer_requirements" in sig.parameters

    # Orchestrator tool schema
    umcu_tool = next(
        t for t in ORCHESTRATOR_TOOLS if t["function"]["name"] == "upgrade_mcu_cross_package"
    )
    props = umcu_tool["function"]["parameters"]["properties"]
    assert "preserve_peripheral_islands" in props
    assert "engineer_requirements" in props

    # CLI argument parsing -> forwards preserve_peripheral_islands & parsed engineer_requirements
    captured: dict[str, Any] = {}

    def _fake_upgrade(**kwargs: Any) -> dict[str, Any]:
        captured.update(kwargs)
        return {"ok": True, "status": "CONFIRMATION_REQUIRED", "applied": False}

    import rf_pilot.mcp_server as mcp_mod

    monkeypatch.setattr(mcp_mod, "upgrade_mcu_cross_package_json", _fake_upgrade)
    rc = cli.main(
        [
            "upgrade-mcu",
            "dummy.eprj3",
            "--target",
            "STM32G431CBT6",
            "--preserve-islands",
            "true",
            "--requirements-json",
            '{"upgrade_to_4layer": true}',
            "--no-erc-drc",
        ]
    )
    assert rc == 0
    assert captured["preserve_peripheral_islands"] == "true"
    assert captured["engineer_requirements"] == {"upgrade_to_4layer": True}
    assert captured["confirmed"] is False
    assert captured["validate_erc_drc"] is False


# ---------------------------------------------------------------------------
# 6. Round-2 Red-Team Regression Guards ([R2-B1]..[R2-B4])
# ---------------------------------------------------------------------------


def test_r2_b1_single_layer_router_rejects_opposite_side_smd_pad(tmp_path: Path) -> None:
    from rf_pilot.engine.layout_router import PhysicsAwareAStarRouter
    from rf_pilot.eprj3.parser import parse_epcb2

    pcb_path = Path(_write_synthetic_multi_island_epcb2(tmp_path)["project_path"]).parent / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(pcb_path)
    # Single-layer L1 router must NEVER silently coerce a Bottom-Layer (L2) SMD pad onto L1
    router_l1 = PhysicsAwareAStarRouter(doc, grid_mil=5.0, routing_layers=(1,))
    res = router_l1.route_two_points("MCP_SCK", (400.0, 500.0), 1, (700.0, 500.0), 2, trace_width_mil=6.0)
    assert res["routed"] is False
    assert "outside routing_layers" in str(res.get("reason") or "")
    assert res["segments"] == []


def test_r2_b2_pad_explicit_copper_tie_ignores_stale_unrepoured_pour(tmp_path: Path) -> None:
    from rf_pilot.engine.island_pinmux import _pad_has_explicit_copper_tie
    from rf_pilot.eprj3.geometry import pad_to_geometry
    from rf_pilot.eprj3.parser import PourPrimitive, PouredPrimitive, SafeEpcb2Patcher, parse_epcb2

    pcb_path = Path(_write_synthetic_multi_island_epcb2(tmp_path)["project_path"]).parent / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(pcb_path)
    doc.regions.pop("rg_old_mcu_ant", None)
    gnd_pad = next(p for p in doc.pads.values() if p.layer_id == 1 and p.net_name == "GND")
    # Inject a stale pre-repour L1 POURED polygon covering gnd_pad with 0 lines and 0 vias
    doc.pours["pr_top_gnd"] = PourPrimitive(
        id="pr_top_gnd", ticket=1, net_name="GND", layer_id=1, name="TOP_GND", order=0,
        path=[[0, 0, "L", 2200, 0, 2200, 1400, 0, 1400, 0, 0]], raw={},
    )
    doc.poured["pd_stale_l1"] = PouredPrimitive(
        id="pd_stale_l1", ticket=2, target_pour_id="pr_top_gnd",
        fills=[{"path": [[0, 0, "L", 2200, 0, 2200, 1400, 0, 1400, 0, 0]]}], raw={},
    )
    assert _pad_has_explicit_copper_tie(doc, gnd_pad, pad_to_geometry, check_poured=False) is False
    assert _pad_has_explicit_copper_tie(doc, gnd_pad, pad_to_geometry, check_poured=True) is True
    from rf_pilot.engine.island_pinmux import _tie_deferred_fine_pitch_vdd_pads
    from rf_pilot.engine.layout_router import PhysicsAwareAStarRouter, commit_route_to_doc_and_patcher

    patcher = SafeEpcb2Patcher(doc)
    l_gnd, _ = patcher.ensure_4layer_inner_layers("Inner1_GND", "Inner2_VDD33")
    patcher.add_pour("GND", l_gnd, [(20, 20), (2180, 20), (2180, 1380), (20, 1380), (20, 20)], name="INNER_GND")
    router_25 = PhysicsAwareAStarRouter(doc, grid_mil=5.0, routing_layers=(1, 2), ref_gnd_layer=l_gnd)
    unconn = _tie_deferred_fine_pitch_vdd_pads(
        doc, patcher, router_25, [gnd_pad.id], "GND", doc.components.get("c_u1"), l_gnd,
        pad_to_geometry, commit_route_to_doc_and_patcher,
    )
    assert unconn == []
    assert _pad_has_explicit_copper_tie(doc, gnd_pad, pad_to_geometry, check_poured=False) is True


def test_r2_b3_schematic_net_alias_unification(tmp_path: Path) -> None:
    from rf_pilot.engine.island_pinmux import PinAssignment, PinmuxSolveResult, _apply_schematic_net_aliases
    from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2

    pcb_path = Path(_write_synthetic_multi_island_epcb2(tmp_path)["project_path"]).parent / "pcb" / "PCB1.epcb2"
    doc = parse_epcb2(pcb_path)
    patcher = SafeEpcb2Patcher(doc)
    sch_specs = [{"des": "U7", "nets": {"22": "SPI_CS", "1": "VDD33"}}]
    pinmux = PinmuxSolveResult(
        assignments=[
            PinAssignment(
                net_name="SPI_CS", target_pin_number="22", target_pin_name="PC1",
                required_capability="PWM", matched_capability="PWM", island_id="ISL-1",
                bus_group="", target_side="LEFT", cost=1.0,
            )
        ]
    )
    alias_map = {"SPI_CS": "SERVO_PWM"}
    n_pre = _apply_schematic_net_aliases(alias_map, sch_specs=sch_specs, pinmux=pinmux)
    n_post = _apply_schematic_net_aliases(alias_map, doc=doc, patcher=patcher)
    assert n_pre >= 2
    assert n_post >= 2
    assert sch_specs[0]["nets"]["22"] == "SERVO_PWM"
    assert pinmux.assignments[0].net_name == "SERVO_PWM"
    assert not any(p.net_name == "SPI_CS" for p in doc.pads.values())
    assert any(p.net_name == "SERVO_PWM" for p in doc.pads.values())


def test_r2_b4_layer_aware_baseline_drc_clearance_attribution(tmp_path: Path) -> None:
    from rf_pilot.engine.island_partition import _compute_drc_clearance_attribution
    from rf_pilot.eprj3.parser import PadPrimitive, parse_epcb2

    pcb_path = Path(_write_synthetic_multi_island_epcb2(tmp_path)["project_path"]).parent / "pcb" / "PCB1.epcb2"
    before_doc = parse_epcb2(pcb_path)
    final_doc = parse_epcb2(pcb_path)
    frozen_cids = set(before_doc.components.keys())
    locked_lids = set(before_doc.lines.keys())
    # Add a new Bottom-Layer (L2) component & pad directly underneath an untouched Top-Layer (L1) Frozen trace
    u2_l1_pad = next(p for p in final_doc.pads.values() if p.id.startswith("c_u2") and p.net_name == "DAC_OUT")
    final_doc.components["c_new_l2"] = before_doc.components["c_u1"]
    frozen_cids.discard("c_new_l2")
    final_doc.pads["c_new_l2p1"] = PadPrimitive(
        id="c_new_l2p1", ticket=999, net_name="NEW_L2_SIG", layer_id=2, num="1",
        center_x=u2_l1_pad.center_x, center_y=u2_l1_pad.center_y, pad_angle=0.0,
        default_pad={"padType": "RECT", "width": 20.0, "height": 20.0, "radius": 0}, hole=None, raw={},
    )
    fake_hit = [(u2_l1_pad.center_x, u2_l1_pad.center_y, "DAC_OUT")]
    attr = _compute_drc_clearance_attribution(
        before_doc, final_doc, frozen_cids, locked_lids,
        {"drc_ran": True, "drc_clearance": 1},
        lambda _d, min_clearance_mil=5.8: list(fake_hit),
    )
    assert attr["baseline_frozen_drc_clearance"] == 1
    assert attr["new_surgery_drc_clearance"] == 0
