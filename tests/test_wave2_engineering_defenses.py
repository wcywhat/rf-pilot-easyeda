"""Comprehensive offline tests for Wave-2 Engineering Defense Modules & 4 New MCP/CLI/Orchestrator Tools.

Covers all 5 Wave-2 engines + preflight/layout/interface wiring:
1. `supply_chain_alt.py`: MLCC DC-bias derating physics, preflight positive/clean checks,
   domestic/JLCPCB Basic alternative part finder, E24 divider/inductor retune, & batch cost delta.
2. `pdn_impedance.py`: 10 kHz - 500 MHz frequency-domain PDN solver, anti-resonance peak detection,
   LCSC Basic decoupling optimizer, clean-rail zero-FP check, and SVG HTML + 1600x960 PNG rendering.
3. `thermal_mcad.py` + `layout_router.py` + `interface_expansion.py`: steady-state T_J thermal runaway
   vs cool LDO, locked mechanical anchors (blocking relocation), 3D Z-height limits, 3D OLED
   daughterboard overhang collision + 4-orientation avoidance, and SVG HTML + 1840x960 PNG rendering.
4. `sch_semantic_graph.py` + `sch_semantic_audit.py`: cross-page `.esch2` graph & all 4 semantic
   rules (cross-domain/5V-to-non-FT, I2C address collision, PMIC enable cycle, ADC divider over-range
   + unfiltered VREF+) with both positive detections and clean zero-FP counterexamples.
5. `fw_pinmux_sync.py` + `gpio_remap.py` + `island_pinmux.py`: `.ioc` / `.dts` / `pins.h` parsing,
   AF & DMA conflict detection + auto-reallocation, real `git apply --check` & `git apply` (LF & CRLF),
   and hardware remap constraint integration (`firmware_constraints_path`).
6. MCP Tools #35-#38, CLI (`find-alt`, `thermal-mcad`, `sync-fw`, `pdn-analyze`), Agent Orchestrator
   38-tool parity & dispatch, and Wave-2 structured `recovery_hints`.
"""

from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path
from typing import Any

import pytest
from PIL import Image

from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS, _default_tool_dispatch, run_rf_agent
from rf_pilot.agent.providers import ChatTurnResponse, LLMProvider, ToolCallItem
from rf_pilot.agent.recovery_hints import enrich_tool_response_with_recovery
from rf_pilot.cli import main as cli_main
from rf_pilot.engine.datasheet_ingest import ingest_mcu_datasheet
from rf_pilot.engine.fw_pinmux_sync import (
    build_hardware_remap_constraints_from_firmware,
    parse_firmware_pinmux,
    sync_firmware_pinmux,
    validate_pinmux_and_dma,
)
from rf_pilot.engine.gpio_remap import build_gpio_remap_reshape_items, find_safe_idle_gpios
from rf_pilot.engine.interface_expansion import execute_interface_expansion
from rf_pilot.engine.island_partition import BoardIslandPartition, BoundaryPort, CircuitIsland
from rf_pilot.engine.island_pinmux import match_island_ports_to_mcu_contract
from rf_pilot.engine.layout_router import relocate_and_route_pcb
from rf_pilot.engine.pdn_impedance import analyze_pdn_impedance, render_pdn_png, render_pdn_svg_html
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.sch_semantic_audit import audit_schematic_semantics
from rf_pilot.engine.supply_chain_alt import (
    audit_mlcc_dc_bias,
    estimate_mlcc_dc_bias_retention,
    find_alternative_part,
)
from rf_pilot.engine.thermal_mcad import (
    audit_board_thermals,
    audit_z_height_limits,
    check_mating_overhang_collisions,
    detect_mechanical_anchors,
    render_thermal_mcad_png,
    render_thermal_mcad_svg_html,
    run_thermal_mcad_audit,
    verify_mechanical_anchors_preserved,
)
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.mcp_server import (
    mcp,
    mcp_analyze_pdn_impedance,
    mcp_audit_thermal_and_mcad,
    mcp_find_alternative_part,
    mcp_sync_firmware_pinmux,
)


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_DIR = REPO_ROOT / "cases" / "full_board_reshape_4layer"
CASE1_DIR = REPO_ROOT / "cases" / "esp32_2g4_4layer"


# ---------------------------------------------------------------------------
# Helpers: Synthetic EasyEDA Pro V3 .epcb2 / .esch2 Builders
# ---------------------------------------------------------------------------


def _v3(rtype: str, rid: str, ticket: int, data: dict[str, Any] | str) -> str:
    outer = json.dumps({"type": rtype, "id": rid, "ticket": ticket}, separators=(",", ":"), ensure_ascii=False)
    inner = json.dumps(data, separators=(",", ":"), ensure_ascii=False) if isinstance(data, dict) else f'"{data}"'
    return f"{outer}||{inner}|"


def _std_4layer_header(board_w: float = 2000.0, board_h: float = 1400.0) -> list[str]:
    return [
        _v3("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "version": "3.0"}),
        _v3("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _v3("LAYER", '["LAYER",15]', 3, {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _v3("LAYER", '["LAYER",17]', 4, {"layerId": 17, "layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _v3("LAYER", '["LAYER",2]', 5, {"layerId": 2, "layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _v3("LAYER", '["LAYER",11]', 6, {"layerId": 11, "layerType": "BOARD_OUTLINE", "layerName": "BoardOutLine", "use": True}),
        _v3(
            "LAYER_PHYS",
            "lp_4l",
            7,
            {
                "stackupName": "JLC04161H-3313",
                "layers": [
                    {"layerId": 1, "thickness_mm": 0.035, "er": 4.05, "dielectric_mm": 0.0994},
                    {"layerId": 15, "thickness_mm": 0.0152, "er": 4.6, "dielectric_mm": 1.265},
                    {"layerId": 17, "thickness_mm": 0.0152, "er": 4.05, "dielectric_mm": 0.0994},
                    {"layerId": 2, "thickness_mm": 0.035},
                ],
            },
        ),
        _v3("LINE", "bo1", 8, {"layerId": 11, "startX": 0.0, "startY": 0.0, "endX": board_w, "endY": 0.0, "width": 5.0}),
        _v3("LINE", "bo2", 9, {"layerId": 11, "startX": board_w, "startY": 0.0, "endX": board_w, "endY": board_h, "width": 5.0}),
        _v3("LINE", "bo3", 10, {"layerId": 11, "startX": board_w, "startY": board_h, "endX": 0.0, "endY": board_h, "width": 5.0}),
        _v3("LINE", "bo4", 11, {"layerId": 11, "startX": 0.0, "startY": board_h, "endX": 0.0, "endY": 0.0, "width": 5.0}),
        _v3(
            "POUR",
            "pour_gnd",
            12,
            {"netName": "GND", "layerId": 15, "path": ["M", 15.0, 15.0, "L", board_w - 15.0, 15.0, board_w - 15.0, board_h - 15.0, 15.0, board_h - 15.0, "Z"]},
        ),
        _v3(
            "POURED",
            "poured_gnd",
            13,
            {
                "targetPourId": "pour_gnd",
                "pourFill": [{"path": ["M", 150.0, 150.0, "L", (board_w - 15.0) * 10.0, 150.0, (board_w - 15.0) * 10.0, (board_h - 15.0) * 10.0, 150.0, (board_h - 15.0) * 10.0, "Z"]}],
            },
        ),
    ]


def _write_eprj3(proj_dir: Path, pcb_lines: list[str], sch_pages: dict[str, list[str]] | None = None) -> Path:
    pcb_dir = proj_dir / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "project.eprj3").write_text('{"name":"wave2_test"}', encoding="utf-8")
    (pcb_dir / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    if sch_pages:
        sch_dir = proj_dir / "sch" / "Schematic1"
        sch_dir.mkdir(parents=True, exist_ok=True)
        for fname, lines in sch_pages.items():
            (sch_dir / fname).write_text("\n".join(lines) + "\n", encoding="utf-8")
    return proj_dir


def _add_comp_and_pads(
    lines: list[str],
    t: int,
    cid: str,
    des: str,
    x: float,
    y: float,
    attrs: dict[str, Any],
    pins: list[tuple[str, str, str, float, float]],  # (pad_num, pin_name, net, dx, dy)
    *,
    layer_id: int = 1,
    angle: float = 0.0,
    pad_w: float = 24.0,
    pad_h: float = 24.0,
    hole: dict[str, Any] | None = None,
    locked: bool = False,
) -> int:
    comp_data: dict[str, Any] = {
        "layerId": layer_id,
        "x": x,
        "y": y,
        "angle": angle,
        "attrs": {"Designator": des, **attrs},
    }
    if locked:
        comp_data["locked"] = True
    lines.append(_v3("COMPONENT", cid, t, comp_data))
    t += 1
    for pnum, pname, net, dx, dy in pins:
        pad_d: dict[str, Any] = {
            "layerId": 12 if hole is not None else layer_id,
            "num": pnum,
            "netName": net,
            "centerX": x + dx,
            "centerY": y + dy,
            "padAngle": 0.0,
            "defaultPad": {"padType": "RECT" if hole is None else "ELLIPSE", "width": pad_w, "height": pad_h},
            "pinName": pname,
        }
        if hole is not None:
            pad_d["hole"] = hole
        lines.append(_v3("PAD", f"{cid}.p{pnum}", t, pad_d))
        t += 1
        if net:
            lines.append(_v3("PAD_NET", f'["PAD_NET","{cid}","{pnum}"]', t, {"compId": cid, "padNum": pnum, "net": net}))
            t += 1
        if pname:
            lines.append(_v3("SYMBOL_PIN", f"{cid}.sp{pnum}", t, {"compId": cid, "num": pnum, "name": pname, "net": net}))
            t += 1
    return t


def _build_sch_page(
    page_uuid: str,
    title: str,
    comps: list[tuple[str, str, dict[str, str], list[tuple[str, str, str]]]],
) -> list[str]:
    """Build a valid EasyEDA Pro V3 `.esch2` page (SYMBOLs + DEVICEs first, then SCH_PAGE + COMPONENTs + WIREs)."""
    lines: list[str] = []
    # 1) Emit embedded SYMBOL and DEVICE documents BEFORE SCH_PAGE (V3 parser requirement)
    for cid, des, attrs, pin_list in comps:
        sym_id = f"sym_{cid}_{page_uuid}"
        dev_id = f"dev_{cid}_{page_uuid}"
        lines.append(_v3("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_id, "version": "1"}))
        lines.append(_v3("META", "META", 2, {"title": attrs.get("Value", des), "docType": 2}))
        lines.append(_v3("PART", "pid1", 3, {"BBOX": [-20, -20, 20, 20], "title": ""}))
        st = 10
        for idx_p, (pnum, pname, _) in enumerate(pin_list):
            py_local = -idx_p * 20.0
            pid = f"p_{pnum}"
            lines.append(_v3("PIN", pid, st, {"partId": "pid1", "x": 20.0, "y": py_local, "length": 10.0, "rotation": 180.0}))
            st += 1
            lines.append(_v3("ATTR", f"pn_{pnum}", st, {"parentId": pid, "key": "Pin Number", "value": pnum}))
            st += 1
            lines.append(_v3("ATTR", f"pm_{pnum}", st, {"parentId": pid, "key": "Pin Name", "value": pname}))
            st += 1
        lines.append(_v3("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": dev_id, "version": "1"}))
        lines.append(_v3("META", "META", 2, {"title": attrs.get("Manufacturer Part") or attrs.get("Value") or des, "attributes": {"Symbol": sym_id, **attrs}}))

    # 2) Emit SCH_PAGE + COMPONENTs + WIREs + NET labels
    lines.append(_v3("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": page_uuid, "version": "1"}))
    lines.append(_v3("META", "META", 2, {"title": title}))
    t = 10
    for idx_c, (cid, des, attrs, pin_list) in enumerate(comps):
        sym_id = f"sym_{cid}_{page_uuid}"
        dev_id = f"dev_{cid}_{page_uuid}"
        cx = 100.0 + idx_c * 320.0
        cy = 200.0
        lines.append(_v3("COMPONENT", cid, t, {"x": cx, "y": cy, "rotation": 0.0, "isMirror": False, "attrs": {}}))
        t += 1
        lines.append(_v3("ATTR", f"a_{cid}_sym", t, {"parentId": cid, "key": "Symbol", "value": sym_id}))
        t += 1
        lines.append(_v3("ATTR", f"a_{cid}_dev", t, {"parentId": cid, "key": "Device", "value": dev_id}))
        t += 1
        lines.append(_v3("ATTR", f"a_{cid}_des", t, {"parentId": cid, "key": "Designator", "value": des}))
        t += 1
        for ak, av in attrs.items():
            lines.append(_v3("ATTR", f"a_{cid}_{ak}", t, {"parentId": cid, "key": ak, "value": av}))
            t += 1

        for idx_p, (pnum, _, net_name) in enumerate(pin_list):
            if not net_name:
                continue
            tip_x = cx + 20.0
            tip_y = cy - idx_p * 20.0
            wid = f"w_{cid}_{pnum}_{page_uuid}"
            lines.append(_v3("WIRE", wid, t, {"zIndex": 1}))
            t += 1
            lines.append(
                _v3(
                    "LINE",
                    f"seg_{wid}",
                    t,
                    {"startX": tip_x, "startY": tip_y, "endX": tip_x + 40.0, "endY": tip_y, "lineGroup": wid},
                )
            )
            t += 1
            lines.append(_v3("ATTR", f"wn_{wid}", t, {"parentId": wid, "key": "NET", "value": net_name}))
            t += 1
    return lines


# ---------------------------------------------------------------------------
# 1. Supply Chain Alt & MLCC DC-Bias Physics Tests
# ---------------------------------------------------------------------------


def test_mlcc_dc_bias_physics_and_preflight_positive_vs_clean(tmp_path: Path) -> None:
    # Small 0402 10uF 6.3V X5R at 5V suffers severe ferroelectric domain saturation
    bad = estimate_mlcc_dc_bias_retention(10e-6, 5.0, "0402", dielectric="X5R", v_rated=6.3)
    good = estimate_mlcc_dc_bias_retention(10e-6, 5.0, "0805", dielectric="X7R", v_rated=25.0)
    c0g = estimate_mlcc_dc_bias_retention(100e-12, 12.0, "0402", dielectric="C0G", v_rated=50.0)
    elec = estimate_mlcc_dc_bias_retention(100e-6, 12.0, "", dielectric="", v_rated=25.0, cap_technology="AL_ELEC")

    assert bad["retention_ratio"] < 0.35
    assert good["retention_ratio"] > bad["retention_ratio"] + 0.30
    assert c0g["retention_ratio"] >= 0.99
    assert elec["retention_ratio"] >= 0.99

    # Positive board: 12V->5V regulator output using tiny 0402 10uF 6.3V X5R cap
    lines_bad = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines_bad, t, "u_ldo", "U1", 400.0, 400.0,
        {"Value": "AMS1117-5.0", "Manufacturer Part": "AMS1117-5.0", "FootprintName": "SOT-223"},
        [("1", "GND", "GND", -60.0, 0.0), ("2", "VOUT", "5V", 0.0, 60.0), ("3", "VIN", "12V", 60.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_bad, t, "c_bad", "C1", 520.0, 460.0,
        {"Value": "10uF 6.3V X5R", "Package": "0402", "FootprintName": "C0402", "Manufacturer Part": "CL05A106MQ5NUNC"},
        [("1", "1", "5V", -15.0, 0.0), ("2", "2", "GND", 15.0, 0.0)],
    )
    bad_proj = _write_eprj3(tmp_path / "mlcc_bad", lines_bad)
    bad_doc = parse_epcb2(find_epcb2_files(bad_proj)[0])
    dc_res = audit_mlcc_dc_bias(bad_doc)
    assert any(f["code"] == "MLCC_DC_BIAS_DERATING_CRITICAL" and "C1" in f["designators"] for f in dc_res["findings"])
    pf_bad = run_preflight_audit(bad_doc)
    assert any(f.code == "MLCC_DC_BIAS_DERATING_CRITICAL" for f in pf_bad.findings)

    # Clean board: 0805 22uF 25V X7R + 100pF C0G on 5V rail -> 0 MLCC DC-bias findings
    lines_ok = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines_ok, t, "u_ldo", "U1", 400.0, 400.0,
        {"Value": "AMS1117-5.0", "Manufacturer Part": "AMS1117-5.0", "FootprintName": "SOT-223"},
        [("1", "GND", "GND", -60.0, 0.0), ("2", "VOUT", "5V", 0.0, 60.0), ("3", "VIN", "12V", 60.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_ok, t, "c_ok1", "C1", 520.0, 460.0,
        {"Value": "10uF 25V X7R", "Package": "0805", "FootprintName": "C0805", "Manufacturer Part": "CL21B106KAQNNNE"},
        [("1", "1", "5V", -30.0, 0.0), ("2", "2", "GND", 30.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_ok, t, "c_ok2", "C2", 620.0, 460.0,
        {"Value": "100pF 50V C0G", "Package": "0402", "FootprintName": "C0402"},
        [("1", "1", "5V", -15.0, 0.0), ("2", "2", "GND", 15.0, 0.0)],
    )
    ok_proj = _write_eprj3(tmp_path / "mlcc_ok", lines_ok)
    ok_doc = parse_epcb2(find_epcb2_files(ok_proj)[0])
    assert not any(f["code"] == "MLCC_DC_BIAS_DERATING_CRITICAL" for f in audit_mlcc_dc_bias(ok_doc)["findings"])


def test_find_alternative_part_xref_passive_and_board_context() -> None:
    # Active Buck regulator: TPS54302DDCR -> domestic / Basic candidates with cost & E24 retune analysis
    res_buck = find_alternative_part("TPS54302DDCR", board_qty=10, prefer_domestic=True, prefer_basic_library=True)
    assert res_buck["ok"] is True
    assert res_buck["mode"] == "verified_xref_database"
    assert len(res_buck["candidates"]) >= 1
    c0 = res_buck["candidates"][0]
    assert "lcsc_id" in c0 and "cost_impact" in c0 and "limit_params_comparison" in c0

    # Passive DC-bias upgrade: 10uF 0402 -> larger 0805 Basic Part with higher C_eff
    res_cap = find_alternative_part("10uF 6.3V 0402 X5R", allow_non_pin_to_pin=True, board_qty=5)
    assert res_cap["ok"] is True
    assert res_cap["mode"] == "passive_catalog_and_dc_bias_upgrade"
    assert len(res_cap["candidates"]) >= 1

    # Project-context lookup on Case 5 (includes BOM supply-chain audit)
    res_proj = find_alternative_part("", project_path=CASE5_DIR, board_qty=5)
    assert res_proj["ok"] is True
    assert res_proj["bom_supply_chain_audit"] is not None
    assert res_proj["bom_supply_chain_audit"]["total_populated_parts"] > 0


# ---------------------------------------------------------------------------
# 2. PDN Frequency-Domain Impedance & Anti-Resonance Tests
# ---------------------------------------------------------------------------


def test_pdn_anti_resonance_spike_optimization_and_clean_rail(tmp_path: Path) -> None:
    # Positive: 3V3 rail with wide cap gap (22uF 0805 + 100pF 0402, missing 100nF/1uF) & 1.5A transient
    lines_bad = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines_bad, t, "u_reg", "U2", 300.0, 500.0,
        {"Value": "AMS1117-3.3", "Manufacturer Part": "AMS1117-3.3", "FootprintName": "SOT-223"},
        [("1", "GND", "GND", -60.0, 0.0), ("2", "VOUT", "3V3", 0.0, 60.0), ("3", "VIN", "5V", 60.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_bad, t, "u_mcu", "U1", 900.0, 500.0,
        {"Value": "STM32F405RGT6", "Manufacturer Part": "STM32F405RGT6", "FootprintName": "LQFP-64"},
        [("1", "VDD", "3V3", -60.0, 0.0), ("2", "VSS", "GND", 60.0, 0.0), ("3", "PA0", "SIG0", 0.0, 60.0)],
    )
    # 10uF 0805 bulk cap far from IC + 100pF 0402 -> creates sharp mid-band anti-resonance / exceedance
    t = _add_comp_and_pads(
        lines_bad, t, "c_bulk", "C1", 550.0, 500.0,
        {"Value": "10uF 10V X5R", "Package": "0805", "FootprintName": "C0805"},
        [("1", "1", "3V3", -35.0, 0.0), ("2", "2", "GND", 35.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_bad, t, "c_tiny", "C2", 830.0, 500.0,
        {"Value": "100pF 50V C0G", "Package": "0402", "FootprintName": "C0402"},
        [("1", "1", "3V3", -15.0, 0.0), ("2", "2", "GND", 15.0, 0.0)],
    )
    # Connect 3V3 traces & GND vias
    lines_bad.append(_v3("LINE", "l_3v3_1", t, {"netName": "3V3", "layerId": 1, "startX": 300.0, "startY": 560.0, "endX": 840.0, "endY": 500.0, "width": 12.0}))
    lines_bad.append(_v3("VIA", "v_gnd_1", t + 1, {"netName": "GND", "centerX": 585.0, "centerY": 525.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    lines_bad.append(_v3("VIA", "v_gnd_2", t + 2, {"netName": "GND", "centerX": 845.0, "centerY": 525.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    proj_bad = _write_eprj3(tmp_path / "pdn_bad", lines_bad)

    out_dir = tmp_path / "pdn_charts"
    rep = analyze_pdn_impedance(
        proj_bad,
        power_net="3V3",
        vdd_override_v=3.3,
        transient_current_a=2.0,
        ripple_tolerance_pct=5.0,
        output_dir=out_dir,
    )
    assert rep["power_net"] == "3V3"
    assert rep["meets_target"] is False
    assert rep["plane_capacitance_pf"] >= 0.0
    assert any(f["code"] in ("PDN_ANTI_RESONANCE_SPIKE", "PDN_TARGET_IMPEDANCE_EXCEEDED") for f in rep["findings"])
    opt = rep["optimization"]
    assert len(opt["recommended_additions"]) >= 1
    assert opt["peak_reduction_db"] > 1.5
    assert opt["after_max_z_ohm"] < opt["before_max_z_ohm"]

    # DC-bias physics monotonicity check
    rep_nobias = analyze_pdn_impedance(
        proj_bad, power_net="3V3", vdd_override_v=3.3, transient_current_a=2.0, apply_dc_bias_derating=False
    )
    assert rep_nobias["total_effective_capacitance_uf"] >= rep["total_effective_capacitance_uf"]

    # Verify SVG HTML & Pillow PNG charts
    html_p = Path(rep["html_report_path"])
    png_p = Path(rep["png_chart_path"])
    assert html_p.is_file() and "<svg" in html_p.read_text(encoding="utf-8")
    assert png_p.is_file() and png_p.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    with Image.open(png_p) as im:
        assert im.size == (1600, 960)

    # Direct render helpers check
    raw_png = render_pdn_png(rep)
    assert raw_png.startswith(b"\x89PNG\r\n\x1a\n")
    assert "PDN Impedance Report" in render_pdn_svg_html(rep)

    # Clean rail: well-decoupled 3V3 with modest transient step -> meets_target True
    lines_ok = list(lines_bad)
    t2 = t + 20
    for idx_c, (des, val, pkg, cx) in enumerate([
        ("C3", "10uF 25V X7R", "0805", 760.0),
        ("C4", "1uF 25V X7R", "0402", 800.0),
        ("C5", "100nF 25V X7R", "0402", 840.0),
        ("C6", "100nF 25V X7R", "0402", 860.0),
        ("C7", "10nF 25V X7R", "0402", 880.0),
    ]):
        t2 = _add_comp_and_pads(
            lines_ok, t2, f"c_add_{idx_c}", des, cx, 460.0,
            {"Value": val, "Package": pkg, "FootprintName": f"C{pkg}"},
            [("1", "1", "3V3", -15.0, 0.0), ("2", "2", "GND", 15.0, 0.0)],
        )
        lines_ok.append(_v3("VIA", f"vg_ok_{idx_c}", t2, {"netName": "GND", "centerX": cx + 15.0, "centerY": 480.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
        t2 += 1
    proj_ok = _write_eprj3(tmp_path / "pdn_ok", lines_ok)
    rep_ok = analyze_pdn_impedance(proj_ok, power_net="3V3", vdd_override_v=3.3, transient_current_a=0.1, ripple_tolerance_pct=5.0)
    assert rep_ok["meets_target"] is True
    assert not any(f["code"] == "PDN_TARGET_IMPEDANCE_EXCEEDED" for f in rep_ok["findings"])


# ---------------------------------------------------------------------------
# 3. Thermal Physics, Mechanical Anchors, 3D Z-Height & OLED Overhang Tests
# ---------------------------------------------------------------------------


def test_thermal_runaway_vs_cool_ldo_and_mcad_rendering(tmp_path: Path) -> None:
    # Positive: AMS1117-3.3 dropping 12V -> 3.3V at 500mA (P = 4.35W!) with minimal copper -> TJ > 125C
    lines = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines, t, "u_ldo", "U2", 500.0, 500.0,
        {"Value": "AMS1117-3.3", "Manufacturer Part": "AMS1117-3.3", "FootprintName": "SOT-223"},
        [("1", "GND", "GND", -90.0, -60.0), ("2", "VOUT", "3V3", 0.0, 60.0), ("3", "VIN", "12V", 90.0, -60.0)],
    )
    t = _add_comp_and_pads(
        lines, t, "u_mcu", "U1", 1100.0, 500.0,
        {"Value": "ESP32-S3-WROOM-1", "Manufacturer Part": "ESP32-S3-WROOM-1-N16R8", "FootprintName": "ESP32-S3-WROOM-1"},
        [("1", "GND", "GND", -120.0, 0.0), ("2", "3V3", "3V3", 120.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines, t, "j_dc", "DC1", 120.0, 700.0,
        {"Value": "DC-005", "Manufacturer Part": "DC-005", "FootprintName": "DC-005"},
        [("1", "VIN", "12V", 0.0, 0.0), ("2", "GND", "GND", 80.0, 0.0)],
        hole={"width": 40.0, "height": 40.0},
    )
    t = _add_comp_and_pads(
        lines, t, "mh1", "MH1", 100.0, 100.0,
        {"Value": "M3_HOLE", "FootprintName": "MountingHole_M3"},
        [("1", "1", "GND", 0.0, 0.0)],
        hole={"width": 126.0, "height": 126.0},
    )
    proj = _write_eprj3(tmp_path / "thermal_proj", lines)
    doc = parse_epcb2(find_epcb2_files(proj)[0])

    th_hot = audit_board_thermals(doc, ambient_temp_c=25.0, rail_load_overrides_ma={"3V3": 500.0})
    assert th_hot.critical_count >= 1
    assert th_hot.peak_tj_c > 125.0
    assert any(i.code == "THERMAL_RUNAWAY_RISK" and "U2" in i.designators for i in th_hot.issues)

    # Legal/cool case: same board at 40mA load -> TJ stays safe (< 90C)
    th_cool = audit_board_thermals(doc, ambient_temp_c=25.0, rail_load_overrides_ma={"3V3": 40.0})
    assert th_cool.critical_count == 0
    assert th_cool.peak_tj_c < 90.0

    # 3D Z-height limit check: DC-005 (~11.0 mm) fails 6.0 mm ceiling, passes 15.0 mm ceiling
    _, z_fail = audit_z_height_limits(doc, max_top_z_mm=6.0)
    assert any(i.code == "MCAD_Z_HEIGHT_EXCEEDED" and "DC1" in i.designators for i in z_fail)
    _, z_pass = audit_z_height_limits(doc, max_top_z_mm=15.0)
    assert len(z_pass) == 0

    # Dual-view SVG HTML & Pillow PNG export
    full_rep = run_thermal_mcad_audit(doc, rail_load_overrides_ma={"3V3": 500.0}, max_top_z_mm=6.0)
    html_p = tmp_path / "thermal_out" / "report_thermal_mcad.html"
    png_p = tmp_path / "thermal_out" / "thermal_mcad_overview.png"
    html_str = render_thermal_mcad_svg_html(doc, full_rep, html_p)
    out_png = render_thermal_mcad_png(doc, full_rep, png_p)
    assert html_p.is_file() and "<svg" in html_str
    assert out_png.is_file() and out_png.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    with Image.open(out_png) as im:
        assert im.size == (1840, 960)


def test_mechanical_anchor_lock_blocks_relocation_and_oled_3d_overhang_avoidance(tmp_path: Path) -> None:
    lines = _std_4layer_header(board_w=2400.0, board_h=1600.0)
    t = 100
    t = _add_comp_and_pads(
        lines, t, "mh1", "MH1", 120.0, 120.0,
        {"Value": "M3_HOLE", "FootprintName": "MountingHole_M3"},
        [("1", "1", "GND", 0.0, 0.0)],
        hole={"width": 126.0, "height": 126.0},
    )
    t = _add_comp_and_pads(
        lines, t, "usb1", "USB1", 120.0, 800.0,
        {"Value": "USB-TYPE-C", "Manufacturer Part": "TYPE-C-16P", "FootprintName": "USB-C-SMD"},
        [("1", "VBUS", "5V", 0.0, -25.0), ("2", "GND", "GND", 0.0, 25.0)],
    )
    t = _add_comp_and_pads(
        lines, t, "sw1", "SW1", 1200.0, 820.0,
        {"Value": "KEY_RST", "Manufacturer Part": "TS-1187A", "FootprintName": "SW-SMD_4P"},
        [("1", "1", "NRST", -35.0, 0.0), ("2", "2", "GND", 35.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines, t, "c_tall", "C_ECAP", 1200.0, 1020.0,
        {"Value": "470uF 25V 8x10.2", "Manufacturer Part": "CAP-SMD_BD8.0-10.2", "FootprintName": "CAP-SMD_BD8.0-10.2"},
        [("1", "+", "5V", -60.0, 0.0), ("2", "-", "GND", 60.0, 0.0)],
    )
    # Place an OLED 4-pin header pointing directly over SW1 + C_ECAP (+Y overhang)
    t = _add_comp_and_pads(
        lines, t, "h_oled", "OLED1", 1200.0, 560.0,
        {"Value": "0.96 OLED I2C", "FootprintName": "HDR-TH_4P-P2.54-V-M"},
        [("1", "GND", "GND", -150.0, 0.0), ("2", "VCC", "3V3", -50.0, 0.0), ("3", "SCL", "I2C_SCL", 50.0, 0.0), ("4", "SDA", "I2C_SDA", 150.0, 0.0)],
        hole={"width": 35.0, "height": 35.0},
    )
    proj = _write_eprj3(tmp_path / "mcad_ov_proj", lines)
    doc = parse_epcb2(find_epcb2_files(proj)[0])

    # 1. Mechanical anchors detected & protected in verify_mechanical_anchors_preserved + layout_router
    anchors = detect_mechanical_anchors(doc)
    anc_des = {a.designator for a in anchors}
    assert {"MH1", "USB1", "SW1"}.issubset(anc_des)
    assert verify_mechanical_anchors_preserved(doc, doc) == []

    # Mutate MH1 in a cloned doc and verify MECHANICAL_ANCHOR_SHIFTED triggers
    doc_shifted = parse_epcb2(find_epcb2_files(proj)[0])
    doc_shifted.components["mh1"].x += 45.0
    shift_issues = verify_mechanical_anchors_preserved(doc, doc_shifted)
    assert any(i.code == "MECHANICAL_ANCHOR_SHIFTED" and "MH1" in i.designators for i in shift_issues)

    # layout_router must refuse to move locked mechanical anchor MH1 / USB1
    lr_res = relocate_and_route_pcb(
        proj,
        component_moves=[{"designator": "MH1", "x": 300.0, "y": 300.0}, {"designator": "USB1", "x": 400.0, "y": 800.0}],
        confirmed=False,
    )
    blocked_by_des = {b["designator"]: b["reason"] for b in lr_res.get("blocked_moves", [])}
    assert blocked_by_des.get("MH1") == "mechanical_anchor_locked"
    assert blocked_by_des.get("USB1") == "mechanical_anchor_locked"

    # 2. 3D overhang collision catches BOTH tall electrolytic cap AND tactile switch actuation block!
    ov_issues = check_mating_overhang_collisions(doc)
    ov_codes = {i.code for i in ov_issues}
    assert "MCAD_MATING_OVERHANG_COLLISION" in ov_codes
    assert "UI_ACTUATION_BLOCKED_BY_OVERHANG" in ov_codes

    # Preflight hook surfaces the 3D overhang findings too
    pf = run_preflight_audit(doc)
    assert pf.thermal_mcad_issue_count >= 2

    # 3. Interface expansion adds a new 0.96" I2C OLED on Case 5 and selects a 3D-collision-free site/angle
    case5_copy = tmp_path / "case5_oled"
    shutil.copytree(CASE5_DIR, case5_copy)
    oled_action = {
        "type": "add_subcircuit",
        "name": "0.96_I2C_OLED",
        "placement_hint": "auto",
        "mcu_pin_requests": [{"net": "OLED_SCL"}, {"net": "OLED_SDA"}],
        "components": [
            {
                "role": "display_header",
                "prefix": "H_OLED",
                "value": "0.96 OLED I2C 4P",
                "package": "HDR-1x4",
                "lcsc_id": "C42391438",
                "pins": {"1": "{GND}", "2": "{3V3}", "3": "OLED_SCL", "4": "OLED_SDA"},
            },
            {
                "role": "pullup",
                "prefix": "R",
                "value": "4.7kΩ",
                "package": "0603",
                "lcsc_id": "C23162",
                "pins": {"1": "{3V3}", "2": "OLED_SCL"},
            },
            {
                "role": "pullup",
                "prefix": "R",
                "value": "4.7kΩ",
                "package": "0603",
                "lcsc_id": "C23162",
                "pins": {"1": "{3V3}", "2": "OLED_SDA"},
            },
        ],
    }
    exp_res = execute_interface_expansion(
        project_path=case5_copy,
        actions=[oled_action],
        output_dir=tmp_path / "oled_exp_out",
        confirmed=True,
        validate_erc_drc=False,
    )
    assert exp_res["ok"] is True
    assert exp_res["status"] == "APPLIED"
    out_epcb2 = exp_res.get("output_epcb2") or find_epcb2_files(tmp_path / "oled_exp_out")[0]
    after_doc = parse_epcb2(out_epcb2)
    # Placed OLED header must NOT collide with any tall component or block UI actuation
    assert not any(
        i.code in ("MCAD_MATING_OVERHANG_COLLISION", "UI_ACTUATION_BLOCKED_BY_OVERHANG")
        and any("H_OLED" in d for d in i.designators)
        for i in check_mating_overhang_collisions(after_doc)
    )


# ---------------------------------------------------------------------------
# 4. Cross-Page Schematic Semantic Graph & 4 Deep Logic Rules Tests
# ---------------------------------------------------------------------------


def test_cross_page_schematic_semantics_all_4_rules_positive_and_clean(tmp_path: Path) -> None:
    # --- Positive Case: Multi-Page Schematic triggering ALL 4 semantic rules ---
    page1 = _build_sch_page(
        "pg_mcu",
        "Page1_MCU_And_Power",
        [
            (
                "c_mcu", "U1",
                {"Value": "ESP32-S3-WROOM-1", "Manufacturer Part": "ESP32-S3-WROOM-1"},
                [
                    ("1", "VDD", "3V3"),
                    ("2", "GND", "GND"),
                    ("3", "IO4", "SENSOR_SPI_MOSI"),
                    ("4", "IO5", "UART_5V_RX"),
                    ("5", "IO6", "I2C_SCL"),
                    ("6", "IO7", "I2C_SDA"),
                    ("7", "ADC1_CH0", "VBAT_ADC"),
                    ("8", "VREF+", "EXT_VREF"),
                ],
            ),
            # 5V MCU directly driving ESP32-S3 non-FT pin -> Rule 1b
            (
                "c_5v", "U2",
                {"Value": "ATMEGA328P", "Manufacturer Part": "ATMEGA328P"},
                [("1", "VCC", "5V"), ("2", "GND", "GND"), ("3", "TXD", "UART_5V_RX")],
            ),
            # PMIC enable deadlock cycle: U_REG1.PG -> EN2 -> U_REG2.PG -> EN1 -> Rule 3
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
            # ADC over-range divider: 12V -> 10k / 10k = 6.0V into 3.3V ADC -> Rule 4a
            ("c_rtop", "R1", {"Value": "10k"}, [("1", "1", "12V"), ("2", "2", "VBAT_ADC")]),
            ("c_rbot", "R2", {"Value": "10k"}, [("1", "1", "VBAT_ADC"), ("2", "2", "GND")]),
        ],
    )
    page2 = _build_sch_page(
        "pg_sensors",
        "Page2_Sensors",
        [
            # 1.8V sensor directly wired to 3.3V ESP32 across pages -> Rule 1a
            (
                "c_sens18", "U5",
                {"Value": "ICM42688", "Manufacturer Part": "ICM-42688-P"},
                [("1", "VDDIO", "1V8"), ("2", "GND", "GND"), ("3", "SDI", "SENSOR_SPI_MOSI")],
            ),
            # Two BMP280 sensors on I2C bus BOTH strapped SDO->GND (0x76 vs 0x76) -> Rule 2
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
    bad_proj = _write_eprj3(
        tmp_path / "sch_sem_bad",
        _std_4layer_header(),
        sch_pages={"P1.esch2": page1, "P2.esch2": page2},
    )
    sem_bad = audit_schematic_semantics(bad_proj)
    assert sem_bad.page_count == 2
    assert len(sem_bad.cross_page_nets_bridged) >= 2
    codes_bad = {i.code for i in sem_bad.issues}
    assert "CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT" in codes_bad
    assert "I2C_SLAVE_ADDRESS_COLLISION" in codes_bad
    assert "PMIC_POWER_SEQUENCING_VIOLATION" in codes_bad
    assert "ANALOG_ADC_FRONTEND_LOGIC_ERROR" in codes_bad

    # Verify Preflight also integrates these semantic findings
    pf_sem = run_preflight_audit(parse_epcb2(find_epcb2_files(bad_proj)[0]))
    assert pf_sem.sch_semantic_issue_count >= 4

    # --- Clean Legal Design: Zero False Positives across all 4 rules ---
    page1_ok = _build_sch_page(
        "pg_mcu_ok",
        "Page1_Clean",
        [
            (
                "c_mcu", "U1",
                {"Value": "ESP32-S3-WROOM-1", "Manufacturer Part": "ESP32-S3-WROOM-1"},
                [
                    ("1", "VDD", "3V3"),
                    ("2", "GND", "GND"),
                    ("3", "IO4", "SPI_3V3_MOSI"),
                    ("4", "IO6", "I2C_SCL"),
                    ("5", "IO7", "I2C_SDA"),
                    ("6", "ADC1_CH0", "VBAT_ADC"),
                    ("7", "VREF+", "EXT_VREF"),
                ],
            ),
            # Level shifter isolates 3.3V side from 1.8V side
            (
                "c_lvl", "U2",
                {"Value": "TXS0108E", "Manufacturer Part": "TXS0108EPWR"},
                [("1", "VCCA", "1V8"), ("2", "VCCB", "3V3"), ("3", "GND", "GND"), ("4", "B1", "SPI_3V3_MOSI"), ("5", "A1", "SPI_1V8_MOSI")],
            ),
            # Acyclic PMIC sequencing: U3.VOUT -> U4.EN
            (
                "c_reg1", "U3",
                {"Value": "TPS54302", "Manufacturer Part": "TPS54302"},
                [("1", "VIN", "12V"), ("2", "GND", "GND"), ("3", "VOUT", "5V"), ("4", "EN", "12V")],
            ),
            (
                "c_reg2", "U4",
                {"Value": "TLV62569", "Manufacturer Part": "TLV62569"},
                [("1", "VIN", "5V"), ("2", "GND", "GND"), ("3", "VOUT", "1V8"), ("4", "EN", "5V")],
            ),
            # Safe ADC divider: 12V * 10k / (47k + 10k) = 2.105V <= 3.3V + 100nF VREF+ filter cap
            ("c_rtop", "R1", {"Value": "47k"}, [("1", "1", "12V"), ("2", "2", "VBAT_ADC")]),
            ("c_rbot", "R2", {"Value": "10k"}, [("1", "1", "VBAT_ADC"), ("2", "2", "GND")]),
            ("c_vref", "C1", {"Value": "100nF"}, [("1", "1", "EXT_VREF"), ("2", "2", "GND")]),
        ],
    )
    page2_ok = _build_sch_page(
        "pg_sens_ok",
        "Page2_Clean",
        [
            (
                "c_sens18", "U5",
                {"Value": "ICM42688", "Manufacturer Part": "ICM-42688-P"},
                [("1", "VDDIO", "1V8"), ("2", "GND", "GND"), ("3", "SDI", "SPI_1V8_MOSI")],
            ),
            # Two BMP280 sensors with distinct SDO straps (GND -> 0x76, 3V3 -> 0x77)
            (
                "c_bmp1", "U6",
                {"Value": "BMP280", "Manufacturer Part": "BMP280"},
                [("1", "VDD", "3V3"), ("2", "GND", "GND"), ("3", "SCL", "I2C_SCL"), ("4", "SDA", "I2C_SDA"), ("5", "SDO", "GND")],
            ),
            (
                "c_bmp2", "U7",
                {"Value": "BMP280", "Manufacturer Part": "BMP280"},
                [("1", "VDD", "3V3"), ("2", "GND", "GND"), ("3", "SCL", "I2C_SCL"), ("4", "SDA", "I2C_SDA"), ("5", "SDO", "3V3")],
            ),
        ],
    )
    ok_proj = _write_eprj3(
        tmp_path / "sch_sem_ok",
        _std_4layer_header(),
        sch_pages={"P1.esch2": page1_ok, "P2.esch2": page2_ok},
    )
    sem_ok = audit_schematic_semantics(ok_proj)
    assert sem_ok.passed is True
    assert sem_ok.critical_count == 0
    assert len(sem_ok.issues) == 0


# ---------------------------------------------------------------------------
# 5. Firmware Pinmux Sync, AF/DMA Validation, Real `git apply` & Remap Hooks
# ---------------------------------------------------------------------------


def _assert_git_apply_succeeds(repo_dir: Path, patch_path: Path) -> None:
    chk = subprocess.run(["git", "apply", "--check", str(patch_path)], cwd=repo_dir, capture_output=True, text=True)
    assert chk.returncode == 0, f"git apply --check failed: {chk.stderr}"
    app = subprocess.run(["git", "apply", str(patch_path)], cwd=repo_dir, capture_output=True, text=True)
    assert app.returncode == 0, f"git apply failed: {app.stderr}"


def test_fw_pinmux_sync_stm32_ioc_dma_conflict_and_git_apply_crlf(tmp_path: Path) -> None:
    repo = tmp_path / "stm32_repo"
    repo.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=repo, check=True)
    subprocess.run(["git", "config", "core.autocrlf", "false"], cwd=repo, check=True)

    ioc_content = (
        "File.Version=6\r\n"
        "Mcu.Family=STM32F4\r\n"
        "Mcu.Name=STM32F405RGTx\r\n"
        "Mcu.Package=LQFP64\r\n"
        "Mcu.Pin0=PA9\r\n"
        "Mcu.Pin1=PA10\r\n"
        "Mcu.Pin2=PB6\r\n"
        "Mcu.Pin3=PB7\r\n"
        "Mcu.Pin4=PA0\r\n"
        "Mcu.PinsNb=5\r\n"
        "PA9.Signal=USART1_TX\r\n"
        "PA10.Signal=USART1_RX\r\n"
        "PB6.Locked=true\r\n"
        "PB6.Signal=I2C1_SCL\r\n"
        "PB7.Signal=I2C1_SDA\r\n"
        "PA0.Signal=I2C2_SCL\r\n"
        "Dma.Request0=ADC1\r\n"
        "Dma.Request1=SPI1_RX\r\n"
        "Dma.ADC1.0.Instance=DMA2_Stream0\r\n"
        "Dma.ADC1.0.Channel=DMA_CHANNEL_0\r\n"
        "Dma.SPI1_RX.0.Instance=DMA2_Stream0\r\n"
        "Dma.SPI1_RX.0.Channel=DMA_CHANNEL_3\r\n"
    )
    ioc_path = repo / "board.ioc"
    ioc_path.write_bytes(ioc_content.encode("utf-8"))

    # Pre-validation must catch BOTH AF incompatibility (PA0 cannot mux I2C2_SCL) AND DMA collision on DMA2_Stream0
    pre_spec = parse_firmware_pinmux(ioc_path)
    pre_rep = validate_pinmux_and_dma(pre_spec)
    pre_codes = {f.code for f in pre_rep.findings}
    assert "FW_PIN_AF_INCOMPATIBLE" in pre_codes
    assert "FW_DMA_CHANNEL_CONFLICT" in pre_codes
    dma_finding = next(f for f in pre_rep.findings if f.code == "FW_DMA_CHANNEL_CONFLICT")
    assert dma_finding.auto_fixable is True
    assert dma_finding.suggested_dma_stream == "DMA2_Stream2"

    # Sync: migrate invalid I2C2_SCL PA0 -> PB10 AND auto-resolve SPI1_RX DMA stream collision
    out_dir = repo / "sync_out"
    res = sync_firmware_pinmux(
        ioc_path,
        pin_migrations=[{"signal": "I2C2_SCL", "old_pin": "PA0", "new_pin": "PB10"}],
        output_dir=out_dir,
    )
    assert res["valid"] is True
    assert res["critical_count"] == 0
    assert res["changed"] is True
    assert Path(res["artifacts"]["board_pins_h_path"]).is_file()
    patch_p = Path(res["artifacts"]["patch_path"])
    assert patch_p.is_file()

    # Real `git apply --check` & `git apply` on CRLF file with autocrlf=false!
    _assert_git_apply_succeeds(repo, patch_p)
    applied_spec = parse_firmware_pinmux(ioc_path)
    assert applied_spec.signal_to_pin["I2C2_SCL"] == "PB10"
    assert validate_pinmux_and_dma(applied_spec).valid is True


def test_fw_pinmux_sync_devicetree_dts_and_c_header_git_apply(tmp_path: Path) -> None:
    # 1) Rockchip RK3566 + STM32 DeviceTree `.dts`
    dts_repo = tmp_path / "dts_repo"
    dts_repo.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=dts_repo, check=True)
    dts_text = (
        "/dts-v1/;\n"
        "/ {\n"
        '    compatible = "rockchip,rk3566";\n'
        "    pinctrl {\n"
        "        i2c1_xfer: i2c1-xfer {\n"
        "            rockchip,pins =\n"
        "                <0 RK_PB3 1 &pcfg_pull_none>,\n"
        "                <0 RK_PB4 1 &pcfg_pull_none>;\n"
        "        };\n"
        "        i2c3_bad: i2c3-bad {\n"
        "            rockchip,pins = <0 RK_PA0 1 &pcfg_pull_none>;\n"
        "        };\n"
        "    };\n"
        "    leds {\n"
        "        status_led: status-led {\n"
        "            gpios = <&gpio0 RK_PC2 GPIO_ACTIVE_HIGH>;\n"
        "        };\n"
        "    };\n"
        "};\n"
    )
    dts_path = dts_repo / "board.dts"
    dts_path.write_text(dts_text, encoding="utf-8")

    pre_dts = validate_pinmux_and_dma(parse_firmware_pinmux(dts_path))
    assert any(f.code == "FW_PIN_AF_INCOMPATIBLE" and f.pin == "GPIO0_A0" for f in pre_dts.findings)

    res_dts = sync_firmware_pinmux(
        dts_path,
        pin_migrations=[
            {"old_pin": "GPIO0_A0", "new_pin": "GPIO1_A1"},
            {"old_pin": "GPIO0_C2", "new_pin": "GPIO0_C3"},
        ],
        output_dir=dts_repo / "out_dts",
    )
    assert res_dts["valid"] is True
    _assert_git_apply_succeeds(dts_repo, Path(res_dts["artifacts"]["patch_path"]))
    assert "<1 RK_PA1 1 &pcfg_pull_none>" in dts_path.read_text(encoding="utf-8")
    assert "&gpio0 RK_PC3" in dts_path.read_text(encoding="utf-8")

    # 2) ESP-IDF C `pins.h` (ESP32-S3-N16R8 Octal PSRAM GPIO35 hazard + double-assign + git apply)
    c_repo = tmp_path / "c_repo"
    c_repo.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=c_repo, check=True)
    pins_h_text = (
        "#pragma once\n"
        "/* Target: ESP32-S3-WROOM-1-N16R8 */\n"
        "#define I2C_SDA_PIN GPIO_NUM_35\n"
        "#define I2C_SCL_PIN GPIO_NUM_8\n"
        "#define LED_STATUS_PIN GPIO_NUM_8\n"
    )
    h_path = c_repo / "pins.h"
    h_path.write_text(pins_h_text, encoding="utf-8")

    pre_h = validate_pinmux_and_dma(parse_firmware_pinmux(h_path, target_mcu="ESP32-S3-N16R8"))
    pre_h_codes = {f.code for f in pre_h.findings}
    assert "FW_PIN_AF_INCOMPATIBLE" in pre_h_codes  # GPIO35 Octal PSRAM conflict
    assert "FW_PIN_DOUBLE_ASSIGNED" in pre_h_codes  # GPIO8 shared by I2C_SCL & LED_STATUS

    res_h = sync_firmware_pinmux(
        h_path,
        target_mcu="ESP32-S3-N16R8",
        pin_migrations=[
            {"signal": "I2C_SDA", "new_pin": "GPIO9"},
            {"signal": "LED_STATUS", "new_pin": "GPIO10"},
        ],
        output_dir=c_repo / "out_h",
    )
    assert res_h["valid"] is True
    _assert_git_apply_succeeds(c_repo, Path(res_h["artifacts"]["patch_path"]))
    patched_h = h_path.read_text(encoding="utf-8")
    assert "#define I2C_SDA_PIN GPIO_NUM_9" in patched_h
    assert "#define LED_STATUS_PIN GPIO_NUM_10" in patched_h


def test_firmware_constraints_wired_into_gpio_remap_and_island_pinmux(tmp_path: Path) -> None:
    # STM32F1 .ioc with PA5 locked + DMA1_Channel2/3 occupied by USART3_TX/RX (forbids SPI1_RX/TX DMA!)
    ioc_path = tmp_path / "fw_lock.ioc"
    ioc_path.write_text(
        "File.Version=6\n"
        "Mcu.Family=STM32F1\n"
        "Mcu.Name=STM32F103C8Tx\n"
        "Mcu.Package=LQFP48\n"
        "PA5.Locked=true\n"
        "PA5.Signal=MY_LOCKED_SIG\n"
        "PA1.Locked=true\n"
        "PA1.Signal=LOCKED_SRC\n"
        "Dma.Request0=USART3_TX\n"
        "Dma.Request1=USART3_RX\n"
        "Dma.USART3_TX.0.Instance=DMA1_Channel2\n"
        "Dma.USART3_RX.0.Instance=DMA1_Channel3\n",
        encoding="utf-8",
    )
    fw_cons = build_hardware_remap_constraints_from_firmware(ioc_path)
    assert "PA5" in fw_cons["locked_pins"]
    assert "SPI1_RX" in fw_cons["forbidden_dma_requests"]
    assert "SPI1_TX" in fw_cons["forbidden_dma_requests"]

    # 1) `gpio_remap.find_safe_idle_gpios` & `build_gpio_remap_reshape_items` honor locked_pins
    lines = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines, t, "u_stm", "U1", 800.0, 600.0,
        {"Value": "STM32F103C8T6", "Manufacturer Part": "STM32F103C8T6", "FootprintName": "LQFP-48"},
        [
            ("11", "PA1", "LOCKED_SRC", -80.0, 0.0),
            ("15", "PA5", "", -40.0, 0.0),
            ("16", "PA6", "", 0.0, 0.0),
            ("17", "PA7", "", 40.0, 0.0),
            ("24", "VDD", "3V3", 80.0, 0.0),
            ("23", "VSS", "GND", 120.0, 0.0),
        ],
    )
    proj = _write_eprj3(tmp_path / "stm_remap", lines)
    doc = parse_epcb2(find_epcb2_files(proj)[0])
    _, cands_free, _ = find_safe_idle_gpios(doc, "u_stm")
    _, cands_locked, blocked_notes = find_safe_idle_gpios(doc, "u_stm", firmware_constraints_path=ioc_path)
    assert any(c.pin_name == "PA5" for c in cands_free)
    assert not any(c.pin_name == "PA5" for c in cands_locked)
    assert any("PA5" in note and "固件已锁定" in note for note in blocked_notes)

    pf = run_preflight_audit(doc)
    items, _ = build_gpio_remap_reshape_items(
        doc,
        pf,
        remap_requests=[{"mcu": "U1", "from_pin": "11", "signal_net": "LOCKED_SRC"}],
        firmware_constraints_path=ioc_path,
    )
    assert any("FW_PIN_LOCKED_BY_FIRMWARE" in it.get("finding_codes", []) and it["tier"] == "MANUAL_REVIEW" for it in items)

    # 2) `island_pinmux.match_island_ports_to_mcu_contract` shields locked PA5 & avoids DMA-conflicted SPI1
    prof = ingest_mcu_datasheet("STM32F103C8T6", allow_live_lcsc=False, download_pdf=False)
    part = BoardIslandPartition(
        old_mcu_id="u_stm",
        old_mcu_designator="U1",
        old_mcu_part="STM32F103C8T6",
        old_mcu_package="LQFP-48",
        old_mcu_layer_id=1,
        old_mcu_bbox_mil=(650.0, 450.0, 950.0, 750.0),
        surgery_cavity_mil=(600.0, 400.0, 1000.0, 800.0),
        surgery_island=CircuitIsland(
            island_id="ISL_SURG", title="MCU Surgery", category="SURGERY_MCU", is_frozen=False,
            component_ids=["u_stm"], designators=["U1"],
        ),
        boundary_ports=[
            BoundaryPort("FLASH_SCK", "ISL_SPI", "SPI", ["U2"], (700.0, 600.0), required_capability="SPI_SCK", bus_group="SPI_FLASH", priority=1),
            BoundaryPort("FLASH_MISO", "ISL_SPI", "SPI", ["U2"], (700.0, 620.0), required_capability="SPI_MISO", bus_group="SPI_FLASH", priority=1),
            BoundaryPort("FLASH_MOSI", "ISL_SPI", "SPI", ["U2"], (700.0, 640.0), required_capability="SPI_MOSI", bus_group="SPI_FLASH", priority=1),
        ],
    )
    pm_res = match_island_ports_to_mcu_contract(part, prof, firmware_constraints_path=ioc_path)
    assigned_pnames = {a.target_pin_name.split("/")[0].upper() for a in pm_res.assignments}
    assert "PA5" not in assigned_pnames
    spi_insts = {a.peripheral_instance for a in pm_res.assignments if a.bus_group == "SPI_FLASH"}
    assert "SPI1" not in spi_insts  # Automatically steered to SPI2 because SPI1 DMA is forbidden!


# ---------------------------------------------------------------------------
# 6. 4 New MCP Tools (#35-#38), CLI Subcommands, Orchestrator & Recovery Hints
# ---------------------------------------------------------------------------


def test_wave2_4_new_mcp_cli_orchestrator_and_recovery_hints(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "mcp_wave2_trace.jsonl"))

    # 1. Verify 42 tools across MCP, TOOL_SCHEMAS, _default_tool_dispatch, and SYSTEM_PROMPT
    mcp_names = {t.name for t in mcp._tool_manager.list_tools()}
    schema_names = {s["function"]["name"] for s in TOOL_SCHEMAS}
    dispatch = _default_tool_dispatch()
    assert len(mcp_names) == 42
    assert mcp_names == schema_names == set(dispatch.keys())
    for tool_n in ("find_alternative_part", "audit_thermal_and_mcad", "sync_firmware_pinmux", "analyze_pdn_impedance"):
        assert tool_n in mcp_names
        assert tool_n in SYSTEM_PROMPT

    # 2. MCP #35 + CLI `find-alt`
    res_35 = json.loads(mcp_find_alternative_part(part_or_lcsc="TPS54302DDCR", board_qty=5))
    assert res_35["ok"] is True and len(res_35["candidates"]) >= 1
    rc_fa = cli_main(["find-alt", "AMS1117-3.3", "--qty", "10"])
    assert rc_fa == 0 and json.loads(capsys.readouterr().out)["ok"] is True

    # 3. MCP #36 + CLI `thermal-mcad`
    tm_out = tmp_path / "mcp_tm_out"
    res_36 = json.loads(mcp_audit_thermal_and_mcad(project_path=str(CASE5_DIR), output_dir=str(tm_out)))
    assert res_36["ok"] is True
    assert Path(res_36["artifacts"]["html"]).is_file()
    assert Path(res_36["artifacts"]["png"]).is_file()
    rc_tm = cli_main(["thermal-mcad", str(CASE5_DIR), "--max-top-z", "20.0"])
    assert rc_tm == 0 and json.loads(capsys.readouterr().out)["ok"] is True

    # 4. MCP #37 + CLI `sync-fw` (+ recovery_hint on invalid AF)
    bad_h = tmp_path / "bad_esp.h"
    bad_h.write_text("#define LED_OUT_PIN GPIO_NUM_34\n", encoding="utf-8")
    res_37_bad = json.loads(mcp_sync_firmware_pinmux(firmware_path=str(bad_h), target_mcu="ESP32"))
    assert res_37_bad["ok"] is True
    assert res_37_bad["valid"] is False
    assert res_37_bad["error_code"] == "FW_PINMUX_VALIDATION_FAILED"
    assert "pin_migrations" in res_37_bad["recovery_hint"]

    cli_fw_out = tmp_path / "cli_fw_out"
    rc_fw = cli_main(["sync-fw", str(bad_h), "--target-mcu", "ESP32", "--migrate", "LED_OUT:GPIO16", "--out", str(cli_fw_out)])
    cli_fw_json = json.loads(capsys.readouterr().out)
    assert rc_fw == 0 and cli_fw_json["valid"] is True
    assert (cli_fw_out / "pinmux_diff.patch").is_file()
    assert (cli_fw_out / "board_pins.h").is_file()

    # 5. MCP #38 + CLI `pdn-analyze`
    pdn_out = tmp_path / "mcp_pdn_out"
    res_38 = json.loads(mcp_analyze_pdn_impedance(project_path=str(CASE1_DIR), output_dir=str(pdn_out)))
    assert res_38["ok"] is True
    assert Path(res_38["html_report_path"]).is_file()
    assert Path(res_38["png_chart_path"]).is_file()
    rc_pdn = cli_main(["pdn-analyze", str(CASE1_DIR), "--ripple-pct", "5.0"])
    assert rc_pdn == 0 and json.loads(capsys.readouterr().out)["ok"] is True

    # 6. Agent Orchestrator live dispatch + Wave-2 recovery_hints
    class _Wave2MockProvider(LLMProvider):
        vendor_id = "mock"
        model_name = "mock-wave2"

        def __init__(self) -> None:
            self.tool_results: list[dict[str, Any]] = []

        def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
            tool_msgs = [m for m in messages if m.get("role") == "tool"]
            if not tool_msgs:
                return ChatTurnResponse(
                    content="",
                    tool_calls=[
                        ToolCallItem(id="c1", name="find_alternative_part", arguments={"part_or_lcsc": "NON_EXISTENT_XYZ_9999"}),
                        ToolCallItem(id="c2", name="analyze_pdn_impedance", arguments={"project_path": str(CASE1_DIR)}),
                    ],
                    prompt_tokens=10,
                    completion_tokens=10,
                )
            self.tool_results = [json.loads(str(m["content"])) for m in tool_msgs]
            return ChatTurnResponse(content="Done Wave-2 audit.", tool_calls=[], prompt_tokens=12, completion_tokens=8)

    prov = _Wave2MockProvider()
    run_res = run_rf_agent(prov, "Check alt part and PDN", tmp_path / "agent_w2", max_turns=3)
    assert run_res.tool_calls_executed == 2
    assert prov.tool_results[0]["error_code"] == "NO_VERIFIED_ALTERNATIVE_PART"
    assert prov.tool_results[1]["ok"] is True

    # Direct recovery hint check for MCAD_3D_OVERHANG_BLOCKED
    enr = enrich_tool_response_with_recovery(
        "execute_interface_expansion",
        {"ok": False, "status": "NOT_APPLIED", "action_logs": [{"status": "MCAD_3D_OVERHANG_BLOCKED", "error": "OLED blocked"}]},
    )
    assert enr["error_code"] == "MCAD_3D_OVERHANG_BLOCKED"
    assert "audit_thermal_and_mcad" in enr["recovery_hint"]


# ---------------------------------------------------------------------------
# 7. Independent Red-Team Adversarial Regression Tests (P0 / P1 Sign-Off)
# ---------------------------------------------------------------------------


def test_red_team_wave2_supply_chain_and_pdn_regressions(tmp_path: Path) -> None:
    from rf_pilot.engine.supply_chain_alt import (
        _normalize_mlcc_package,
        _recommend_dc_bias_safe_mlccs,
    )
    from rf_pilot.mcp_server import find_alternative_part_json

    # 1. SCT2432STER pinout differs from TPS5430DDAR (Pin2=VIN / Pin7=GND) -> MUST be NON_PIN_TO_PIN_REDESIGN
    res_5430 = find_alternative_part("TPS5430DDAR", allow_non_pin_to_pin=True)
    sct = next(c for c in res_5430["candidates"] if c["mpn"] == "SCT2432STER")
    assert sct["compatibility_tier"] == "NON_PIN_TO_PIN_REDESIGN"
    assert sct["pin_compatibility_pct"] < 100.0

    # 2. Prefix lookup must NEVER map 5V LDO / 100-pin MCU / MSOP-10 CH340E to wrong voltage/package
    for wrong_q in ("AMS1117-5.0", "ME6211C50M5G", "STM32F405VGT6", "CH340E"):
        r_bad = find_alternative_part(wrong_q, allow_live_lcsc=False)
        assert r_bad["mode"] != "verified_xref_database", f"{wrong_q} falsely matched {r_bad.get('target_part')}"

    # 3. CAN 5V vs 3.3V isolation + TJA1050T Pin 8='S' matching SIT1051T/3
    res_can5 = find_alternative_part("TJA1050T")
    can5_mpns = {c["mpn"]: c for c in res_can5["candidates"]}
    assert "SIT65HVD230DR" not in can5_mpns
    assert "SIT1051T/3" in can5_mpns
    assert can5_mpns["SIT1051T/3"]["compatibility_tier"] == "PIN_COMPATIBLE_PASSIVE_RETUNE"
    assert can5_mpns["SIT1051T/3"]["vin_compatible"] is True

    # 4. Passive matcher voltage, C0G dielectric, 1% resistor tolerance, & 60V MLCC safety
    r_50v = find_alternative_part("100nF 50V 0402 X7R", allow_non_pin_to_pin=False)
    for c in r_50v["candidates"]:
        if c["lcsc_id"] == "C1525":  # 16V cap
            assert c["vin_compatible"] is False
    r_cog = find_alternative_part("1nF 50V 0402 C0G", allow_non_pin_to_pin=False)
    assert all(c["lcsc_id"] != "C1523" for c in r_cog["candidates"])
    r_1pct = find_alternative_part("22R 0402 1%", allow_non_pin_to_pin=False)
    assert all(c["lcsc_id"] != "C25092" for c in r_1pct["candidates"])
    assert _recommend_dc_bias_safe_mlccs(10e-6, 60.0) == []

    # 5. Metric TDK C0603 = EIA 0201 (not 0603), and explicit Y5V <1nF is NOT exempted as C0G
    assert _normalize_mlcc_package("", "C0603X5R1A104K030BA") == "0201"
    est_y5v = estimate_mlcc_dc_bias_retention(470e-12, 24.0, "0402", dielectric="Y5V", v_rated=25.0)
    assert est_y5v["is_class2_mlcc"] is True and est_y5v["retention_ratio"] < 0.85

    # 6. Non-existent project_path fails fast with FILE_NOT_FOUND (never crawls parent dir)
    r_miss = find_alternative_part_json(project_path=str(tmp_path / "does_not_exist.eprj3"))
    assert r_miss["ok"] is False and r_miss["error_code"] == "FILE_NOT_FOUND"

    # 7. PDN: f_min_hz > f_pdn_max_hz, NaN/empty renderers, 24V 50V-cap optimizer, empty-board Z_target, via-in-pad dist=0
    lines_24v = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines_24v, t, "u_load", "U1", 800.0, 500.0,
        {"Value": "DRV8871", "Manufacturer Part": "DRV8871", "FootprintName": "SOIC-8"},
        [("1", "VM", "24V", -60.0, 0.0), ("2", "GND", "GND", 60.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_24v, t, "c_vip", "C1", 600.0, 500.0,
        {"Value": "100nF 50V X7R", "Package": "0402", "FootprintName": "C0402"},
        [("1", "1", "24V", -15.0, 0.0), ("2", "2", "GND", 15.0, 0.0)],
    )
    # Exact via-in-pad at C1 pads (dist == 0.0!)
    lines_24v.append(_v3("VIA", "v_p", t, {"netName": "24V", "centerX": 585.0, "centerY": 500.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    lines_24v.append(_v3("VIA", "v_g", t + 1, {"netName": "GND", "centerX": 615.0, "centerY": 500.0, "holeDiameter": 12.0, "viaDiameter": 24.0}))
    proj_24v = _write_eprj3(tmp_path / "pdn_24v", lines_24v)

    rep_hi = analyze_pdn_impedance(proj_24v, power_net="24V", vdd_override_v=24.0, transient_current_a=2.0, f_min_hz=200e6, f_max_hz=500e6)
    assert rep_hi["power_net"] == "24V"
    rep_24 = analyze_pdn_impedance(proj_24v, power_net="24V", vdd_override_v=24.0, transient_current_a=3.0)
    assert len(rep_24["optimization"]["recommended_additions"]) >= 1
    assert all(a["rated_v"] >= 50.0 for a in rep_24["optimization"]["recommended_additions"])
    # Empty/NaN curve resilience in renderers
    bad_rep = dict(rep_24)
    bad_rep["rail_list"] = [dict(rep_24["rail_list"][0], frequency_curve={"freqs_hz": [1e4, float("nan")], "z_pdn_ohm": [0.1, float("nan")], "z_pdn_opt_ohm": [0.1, 0.1]})]
    assert render_pdn_png(bad_rep).startswith(b"\x89PNG\r\n\x1a\n")
    assert "<svg" in render_pdn_svg_html(bad_rep)

    # Empty board Z_target respects overrides (1.8V * 3% / 2.0A = 0.027 Ohm, not hardcoded 0.33)
    proj_empty = _write_eprj3(tmp_path / "pdn_empty", _std_4layer_header())
    rep_empty = analyze_pdn_impedance(proj_empty, vdd_override_v=1.8, transient_current_a=2.0, ripple_tolerance_pct=3.0)
    assert abs(rep_empty["z_target_ohm"] - 0.027) < 1e-4

    # Via-in-pad dist==0.0 must yield realistic 4L PWR+GND via loop inductance (no 0.0 falsy bug or 0.02 nH underestimate)
    assert rep_24["capacitors"][0]["l_via_nh"] > 0.20


def test_red_team_wave2_thermal_mcad_and_semantics_regressions(tmp_path: Path) -> None:
    from rf_pilot.engine.thermal_mcad import (
        _infer_regulator_vref,
        evaluate_candidate_mating_placement,
        infer_mating_overhang_envelopes,
    )
    from rf_pilot.engine.sch_semantic_audit import _recommend_e24_divider

    # 1. TPS5430DDAR Vref = 1.221V (not 0.80V)
    assert abs((_infer_regulator_vref("TPS5430DDAR", "buck") or 0.0) - 1.221) < 1e-3
    assert abs((_infer_regulator_vref("TPS54302DDCR", "buck") or 0.0) - 0.596) < 1e-3

    # 2. XC6206 over-current thermal runaway NOT masked by 180mA clamp + non-connector DC1/ANT_L1 NOT locked
    lines_th = _std_4layer_header()
    t = 100
    t = _add_comp_and_pads(
        lines_th, t, "u_xc", "U2", 500.0, 500.0,
        {"Value": "XC6206P332MR", "Manufacturer Part": "XC6206P332MR", "FootprintName": "SOT-23-3"},
        [("1", "GND", "GND", -30.0, -30.0), ("2", "VOUT", "3V3", 0.0, 30.0), ("3", "VIN", "5V", 30.0, -30.0)],
    )
    t = _add_comp_and_pads(
        lines_th, t, "u_esp", "U1", 900.0, 500.0,
        {"Value": "ESP32-S3-WROOM-1", "Manufacturer Part": "ESP32-S3-WROOM-1", "FootprintName": "ESP32-S3-WROOM-1"},
        [("1", "GND", "GND", -80.0, 0.0), ("2", "3V3", "3V3", 80.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_th, t, "u_eth", "U3", 1200.0, 500.0,
        {"Value": "LAN8720A", "Manufacturer Part": "LAN8720A", "FootprintName": "QFN-24"},
        [("1", "GND", "GND", -40.0, 0.0), ("2", "VDD", "3V3", 40.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_th, t, "u_stm", "U4", 1500.0, 500.0,
        {"Value": "STM32F405RGT6", "Manufacturer Part": "STM32F405RGT6", "FootprintName": "LQFP-64"},
        [("1", "GND", "GND", -40.0, 0.0), ("2", "VDD", "3V3", 40.0, 0.0)],
    )
    t = _add_comp_and_pads(
        lines_th, t, "u_buck_dc", "DC1", 700.0, 800.0,
        {"Value": "MP1584EN", "Manufacturer Part": "MP1584EN", "FootprintName": "SOIC-8"},
        [("1", "SW", "SW1", -40.0, 0.0), ("7", "VIN", "12V", 40.0, 0.0), ("5", "GND", "GND", 0.0, -40.0)],
    )
    t = _add_comp_and_pads(
        lines_th, t, "l_ant", "ANT_L1", 1000.0, 800.0,
        {"Value": "3.9nH", "FootprintName": "L0402"},
        [("1", "1", "RF_ANT", -15.0, 0.0), ("2", "2", "RF_OUT", 15.0, 0.0)],
    )
    # Vertical-pad OLED header at angle 0 vs 180 + explicit overhang_side="-Y"
    t = _add_comp_and_pads(
        lines_th, t, "h_v0", "OLED1", 1200.0, 400.0,
        {"Value": "0.96 OLED I2C", "FootprintName": "HDR-TH_4P"},
        [("1", "GND", "GND", 0.0, -150.0), ("2", "VCC", "3V3", 0.0, -50.0), ("3", "SCL", "SCL", 0.0, 50.0), ("4", "SDA", "SDA", 0.0, 150.0)],
        angle=0.0,
    )
    t = _add_comp_and_pads(
        lines_th, t, "h_v180", "OLED2", 1200.0, 1200.0,
        {"Value": "0.96 OLED I2C", "FootprintName": "HDR-TH_4P"},
        [("1", "GND", "GND", 0.0, -150.0), ("2", "VCC", "3V3", 0.0, -50.0), ("3", "SCL", "SCL", 0.0, 50.0), ("4", "SDA", "SDA", 0.0, 150.0)],
        angle=180.0,
    )
    proj_th = _write_eprj3(tmp_path / "th_rt", lines_th)
    doc_th = parse_epcb2(find_epcb2_files(proj_th)[0])
    th_rep = audit_board_thermals(doc_th)
    xc_prof = next(p for p in th_rep.profiles if p.designator == "U2")
    assert xc_prof.i_load_avg_ma > 200.0
    assert xc_prof.tj_c > 125.0
    anc_names = {a.designator for a in detect_mechanical_anchors(doc_th)}
    assert "DC1" not in anc_names and "ANT_L1" not in anc_names

    # Vertical-row OLED1 (0°) vs OLED2 (180°) MUST have opposite overhang directions (180° apart!)
    envs = {e.designator: e for e in infer_mating_overhang_envelopes(doc_th, forbid_board_overhang=True)}
    assert abs(((envs["OLED1"].overhang_direction_deg - envs["OLED2"].overhang_direction_deg + 180.0) % 360.0) - 180.0) > 150.0
    # evaluate_candidate_mating_placement honors explicit overhang_side="-Y"
    ok_m, _, _, poly_m = evaluate_candidate_mating_placement(
        doc_th, 1000.0, 500.0, 0.0, 1, mating_spec={"module_kind": "oled_096_i2c", "overhang_side": "-Y"},
        test_orientations=False, forbid_board_overhang=False,
    )
    assert poly_m.bounds[1] < 500.0 and poly_m.bounds[3] < 700.0

    # 3. Rule 4b: LM358 single-supply with +IN = -5V MUST fire CRITICAL (previously unreachable dead code!)
    #    Rule 1b: 3.3V pull-up on 1.8V net MUST fire CRITICAL; 3V3_I2C_SCL is a signal net (not power rail!)
    #    Rule 2: AT24C16C collides with PCF8563 (0x51), BMP280 with 10k CSB pull-up is I2C mode
    sch_rt = _build_sch_page(
        "pg_rt", "RedTeamChecks",
        [
            ("c_op", "U10", {"Value": "LM358DR", "Manufacturer Part": "LM358DR"},
             [("8", "VCC", "5V"), ("4", "GND", "GND"), ("3", "+IN", "-5V"), ("2", "-IN", "OP_FB"), ("1", "OUT", "OP_OUT")]),
            ("c_s18", "U11", {"Value": "ICM42688", "Manufacturer Part": "ICM-42688-P"},
             [("1", "VDDIO", "1V8"), ("2", "GND", "GND"), ("3", "INT1", "SENS_1V8_IRQ")]),
            ("c_pu33", "R10", {"Value": "10k"}, [("1", "1", "3V3"), ("2", "2", "SENS_1V8_IRQ")]),
            ("c_ee", "U12", {"Value": "AT24C16C", "Manufacturer Part": "AT24C16C"},
             [("1", "VCC", "3V3"), ("2", "GND", "GND"), ("3", "SCL", "3V3_I2C_SCL"), ("4", "SDA", "3V3_I2C_SDA")]),
            ("c_rtc", "U13", {"Value": "PCF8563", "Manufacturer Part": "PCF8563"},
             [("1", "VDD", "3V3"), ("2", "GND", "GND"), ("3", "SCL", "3V3_I2C_SCL"), ("4", "SDA", "3V3_I2C_SDA")]),
        ],
    )
    rt_proj = _write_eprj3(tmp_path / "sch_rt", _std_4layer_header(), sch_pages={"P1.esch2": sch_rt})
    sem_rt = audit_schematic_semantics(rt_proj)
    assert any(i.code == "ANALOG_ADC_FRONTEND_LOGIC_ERROR" and "U10" in i.designators for i in sem_rt.issues)
    assert any(i.code == "CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT" and "U11" in i.designators for i in sem_rt.issues)
    assert any(i.code == "I2C_SLAVE_ADDRESS_COLLISION" and {"U12", "U13"}.issubset(set(i.designators)) for i in sem_rt.issues)

    # 4. Rule 3: Legal PG pull-up to 5V rail (shared with upstream U1.EN=5V) MUST NOT emit false deadlock cycle!
    #    Rule 1c: Reverse-polarity P-MOSFET (G=GND) MUST NOT mark rail SWITCHED!
    sch_ok_pg = _build_sch_page(
        "pg_legal", "LegalPower",
        [
            ("c_r1", "U1", {"Value": "TPS54302", "Manufacturer Part": "TPS54302"},
             [("1", "VIN", "5V"), ("2", "GND", "GND"), ("3", "VOUT", "3V3"), ("4", "EN", "5V")]),
            ("c_r2", "U2", {"Value": "TLV62569", "Manufacturer Part": "TLV62569"},
             [("1", "VIN", "3V3"), ("2", "GND", "GND"), ("3", "VOUT", "1V8"), ("4", "EN", "3V3"), ("5", "PG", "PG_1V8")]),
            ("c_rpg", "R1", {"Value": "10k"}, [("1", "1", "PG_1V8"), ("2", "2", "5V")]),
            ("c_pmos", "Q1", {"Value": "AO3401A", "Manufacturer Part": "AO3401A"},
             [("1", "G", "GND"), ("2", "S", "5V"), ("3", "D", "5V_PROT")]),
        ],
    )
    ok_pg_proj = _write_eprj3(tmp_path / "sch_ok_pg", _std_4layer_header(), sch_pages={"P1.esch2": sch_ok_pg})
    sem_pg = audit_schematic_semantics(ok_pg_proj)
    assert not any(i.code == "PMIC_POWER_SEQUENCING_VIOLATION" for i in sem_pg.issues)

    # 5. _recommend_e24_divider(48V -> 1.8V) with 100k target drops r_bot so v_out <= 1.8V!
    _, _, v_rec = _recommend_e24_divider(48.0, 1.8, r_bot_target=100_000.0)
    assert v_rec <= 1.8 * 0.96


def test_red_team_wave2_pinmux_dma_git_apply_and_remap_regressions(tmp_path: Path) -> None:
    from rf_pilot.engine.fw_pinmux_sync import FirmwareDmaBinding, FirmwarePinmuxSpec

    # 1. STM32F4 augmenting-path DMA displacement: ADC1=D2S0, ADC3=D2S0, USART6_RX=D2S1, SPI4_TX=D2S4
    #    EOF line has NO trailing newline and NO Channel line (tests BOTH P0-3 and P0-6!)
    repo1 = tmp_path / "f4_aug"
    repo1.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=repo1, check=True)
    subprocess.run(["git", "config", "core.autocrlf", "false"], cwd=repo1, check=True)
    ioc_aug = (
        "Mcu.Family=STM32F4\n"
        "Mcu.Name=STM32F405RGTx\n"
        "Mcu.Package=LQFP64\n"
        "Dma.Request0=ADC1\n"
        "Dma.Request1=ADC3\n"
        "Dma.Request2=USART6_RX\n"
        "Dma.Request3=SPI4_TX\n"
        "Dma.ADC1.0.Instance=DMA2_Stream0\n"
        "Dma.ADC1.0.Channel=DMA_CHANNEL_0\n"
        "Dma.ADC3.0.Instance=DMA2_Stream0\n"
        "Dma.USART6_RX.0.Instance=DMA2_Stream1\n"
        "Dma.USART6_RX.0.Channel=DMA_CHANNEL_5\n"
        "Dma.SPI4_TX.0.Instance=DMA2_Stream4\n"
        "Dma.SPI4_TX.0.Channel=DMA_CHANNEL_5"
    )
    ioc_p = repo1 / "aug.ioc"
    ioc_p.write_bytes(ioc_aug.encode("utf-8"))
    res_aug = sync_firmware_pinmux(ioc_p, output_dir=repo1 / "out")
    assert res_aug["valid"] is True, f"Augmenting-path DMA failed: {res_aug['post_validation']['findings']}"
    assert len(res_aug["dma_resolutions"]) >= 2
    assert "DMA2_Stream1Dma." not in res_aug["patched_text"]
    _assert_git_apply_succeeds(repo1, Path(res_aug["artifacts"]["patch_path"]))

    # 2. STM32F103RCTx (LQFP-64) PC10/PC11 must NOT be rejected by LQFP-48 built-in profile!
    spec_rc = parse_firmware_pinmux(
        "Mcu.Family=STM32F1\nMcu.Name=STM32F103RCTx\nMcu.Package=LQFP64\n"
        "PC10.Signal=UART4_TX\nPC11.Signal=UART4_RX\n",
        format_hint="ioc",
    )
    rep_rc = validate_pinmux_and_dma(spec_rc)
    assert rep_rc.valid is True, f"LQFP-64 PC10/PC11 rejected: {rep_rc.findings}"

    # 3. STM32G4 TIM1_CH1=PA8(AF6) & STM32H7 USART6_TX=PC6(AF7) validate cleanly
    spec_g4 = parse_firmware_pinmux(
        "&pinctrl { tim1_ch1_pa8: tim1_ch1_pa8 { pinmux = <STM32_PINMUX('A', 8, AF6)>; }; };",
        format_hint="dts", target_mcu="STM32G431CBT6",
    )
    assert validate_pinmux_and_dma(spec_g4, target_mcu="STM32G431CBT6").valid is True
    spec_h7 = parse_firmware_pinmux(
        "&pinctrl { usart6_tx_pc6: usart6_tx_pc6 { pinmux = <STM32_PINMUX('C', 6, AF7)>; }; };",
        format_hint="dts", target_mcu="STM32H750VBT6",
    )
    assert validate_pinmux_and_dma(spec_h7, target_mcu="STM32H750VBT6").valid is True

    # 4. ESP32-S3 saturated GDMA TX pool MUST NOT recommend an _RX channel for a _TX request
    spec_gdma = FirmwarePinmuxSpec(
        format_kind="c_header", source_path="gdma.h", mcu_name="ESP32-S3", mcu_family="ESP32-S3",
        dma_bindings=[
            FirmwareDmaBinding(request=f"SPI{i}_TX", controller_stream=f"GDMA_Channel{i}_TX") for i in range(5)
        ] + [FirmwareDmaBinding(request="I2S0_TX", controller_stream="GDMA_Channel0_TX")],
    )
    rep_gdma = validate_pinmux_and_dma(spec_gdma, target_mcu="ESP32-S3")
    assert all(not (f.suggested_dma_stream or "").endswith("_RX") for f in rep_gdma.findings)

    # 5. Mixed LF/CRLF + UTF-8 BOM + `#define PIN (18)` + `(gpio_num_t)19` -> parses & `git apply` passes!
    repo2 = tmp_path / "mixed_eol"
    repo2.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=repo2, check=True)
    subprocess.run(["git", "config", "core.autocrlf", "false"], cwd=repo2, check=True)
    mixed_h = "\ufeff#define I2C_SDA_PIN (18)\r\n#define I2C_SCL_PIN (gpio_num_t)19\n#define LED_OUT_PIN GPIO_NUM_34\r\n"
    h_p = repo2 / "mixed.h"
    h_p.write_bytes(mixed_h.encode("utf-8"))
    res_mix = sync_firmware_pinmux(
        h_p, target_mcu="ESP32",
        pin_migrations=[{"signal": "LED_OUT", "new_pin": "GPIO16"}, {"signal": "I2C_SDA", "new_pin": "GPIO21"}],
        output_dir=repo2 / "out",
    )
    assert res_mix["valid"] is True and len(res_mix["applied_migrations"]) == 2
    _assert_git_apply_succeeds(repo2, Path(res_mix["artifacts"]["patch_path"]))
    assert h_p.read_bytes().startswith(b"\xef\xbb\xbf")

    # 6. DTS hyphenated `pwr-en-gpios` + Rockchip `RK_FUNC_GPIO` preservation (never `RK_FUNC_0`)
    dts_rk = (
        "/dts-v1/;\n"
        "/ { compatible = \"rockchip,rk3566\";\n"
        "    reg_vcc { pwr-en-gpios = <&gpio0 RK_PC1 0>; };\n"
        "    pinctrl { led_pin: led-pin { rockchip,pins = <0 RK_PB5 RK_FUNC_GPIO &pcfg_pull_none>; }; };\n"
        "};\n"
    )
    dts_p = tmp_path / "rk_hyp.dts"
    dts_p.write_text(dts_rk, encoding="utf-8")
    res_rk = sync_firmware_pinmux(
        dts_p, target_mcu="RK3566",
        pin_migrations=[{"old_pin": "GPIO0_C1", "new_pin": "GPIO0_C2"}, {"old_pin": "GPIO0_B5", "new_pin": "GPIO0_B6"}],
    )
    assert res_rk["valid"] is True
    assert "RK_PC2" in res_rk["patched_text"]
    assert "RK_FUNC_GPIO" in res_rk["patched_text"] and "RK_FUNC_0" not in res_rk["patched_text"]

    # 7. island_pinmux DMA penalty (150 < 240) must NOT degrade hardware SPI into GPIO_SOFT_SPI,
    #    and Phase-1b locked PB6 keeps sibling I2C_SDA on I2C1 (same_instance)!
    f1_prof = ingest_mcu_datasheet("STM32F103C8T6", allow_live_lcsc=False, download_pdf=False)
    part_dma = BoardIslandPartition(
        old_mcu_id="u1",
        old_mcu_designator="U1",
        old_mcu_part="STM32F103C8T6",
        old_mcu_package="LQFP-48",
        old_mcu_layer_id=1,
        old_mcu_bbox_mil=(450.0, 450.0, 650.0, 650.0),
        surgery_cavity_mil=(400.0, 400.0, 700.0, 700.0),
        surgery_island=CircuitIsland(
            island_id="ISL_SURG", title="MCU Surgery", category="SURGERY_MCU", is_frozen=False,
            component_ids=["u1"], designators=["U1"],
        ),
        boundary_ports=[
            BoundaryPort("FLASH_SCK", "ISL_SPI", "SPI", ["U2"], (900.0, 500.0), required_capability="SPI_SCK", bus_group="SPI_FLASH", priority=1),
            BoundaryPort("FLASH_MISO", "ISL_SPI", "SPI", ["U2"], (900.0, 540.0), required_capability="SPI_MISO", bus_group="SPI_FLASH", priority=1),
            BoundaryPort("FLASH_MOSI", "ISL_SPI", "SPI", ["U2"], (900.0, 580.0), required_capability="SPI_MOSI", bus_group="SPI_FLASH", priority=1),
            BoundaryPort("SENS_SCL", "ISL_I2C", "I2C", ["U3"], (200.0, 500.0), required_capability="I2C_SCL", bus_group="I2C_SENS", priority=1),
            BoundaryPort("SENS_SDA", "ISL_I2C", "I2C", ["U3"], (200.0, 540.0), required_capability="I2C_SDA", bus_group="I2C_SENS", priority=1),
        ],
    )
    pm_rt = match_island_ports_to_mcu_contract(
        part_dma, f1_prof,
        firmware_constraints={
            "mcu_family": "STM32F1",
            "locked_pins": ["PB6"],
            "signal_to_pin": {"SENS_SCL": "PB6"},
            "forbidden_dma_requests": ["SPI1_TX", "SPI2_TX"],
        },
    )
    by_net_rt = {a.net_name: a for a in pm_rt.assignments}
    assert all(not by_net_rt[n].matched_capability.startswith("GPIO_SOFT_") for n in ("FLASH_SCK", "FLASH_MISO", "FLASH_MOSI"))
    assert by_net_rt["SENS_SCL"].peripheral_instance == "I2C1"
    assert by_net_rt["SENS_SDA"].peripheral_instance == "I2C1"

    # 8. gpio_remap: canonicalizes direct firmware_constraints dict (`GPIO_NUM_4`, `MTDO/IO40`) and blocks Section-1 auto-remap on locked pins
    lines_esp = _std_4layer_header()
    t_e = 100
    t_e = _add_comp_and_pads(
        lines_esp, t_e, "u_s3", "U1", 800.0, 600.0,
        {"Value": "ESP32-S3-WROOM-1-N16R8", "Manufacturer Part": "ESP32-S3-WROOM-1-N16R8", "FootprintName": "ESP32-S3-WROOM-1"},
        [
            ("4", "IO4", "", -80.0, 0.0),
            ("5", "IO5", "", -40.0, 0.0),
            ("28", "IO35", "LOCKED_PSRAM_SIG", 0.0, 0.0),
            ("33", "MTDO/IO40", "", 40.0, 0.0),
            ("2", "3V3", "3V3", 80.0, 0.0),
            ("1", "GND", "GND", 120.0, 0.0),
        ],
    )
    t_e = _add_comp_and_pads(
        lines_esp, t_e, "r_sig", "R1", 1000.0, 600.0,
        {"Value": "10k", "FootprintName": "R0603"},
        [("1", "1", "LOCKED_PSRAM_SIG", -20.0, 0.0), ("2", "2", "GND", 20.0, 0.0)],
    )
    proj_esp = _write_eprj3(tmp_path / "esp_fw_lock", lines_esp)
    doc_esp = parse_epcb2(find_epcb2_files(proj_esp)[0])
    doc_esp.component_pin_meta["u_s3"] = {
        "4": {"name": "IO4"}, "5": {"name": "IO5"}, "28": {"name": "IO35"},
        "33": {"name": "MTDO/IO40"}, "2": {"name": "3V3"}, "1": {"name": "GND"},
    }
    fw_dict = {"mcu_family": "ESP32-S3", "locked_pins": ["GPIO_NUM_4", "IO40", "GPIO_NUM_35"], "pin_to_signal": {"GPIO_NUM_4": "KEEP_IO4"}}
    _, cands_esp, _ = find_safe_idle_gpios(doc_esp, "u_s3", firmware_constraints=fw_dict)
    cand_pnames_esp = {c.pin_name for c in cands_esp}
    assert "IO4" not in cand_pnames_esp and "MTDO/IO40" not in cand_pnames_esp
    assert "IO5" in cand_pnames_esp
    pf_esp = run_preflight_audit(doc_esp)
    items_esp, _ = build_gpio_remap_reshape_items(doc_esp, pf_esp, firmware_constraints=fw_dict)
    auto_locked = [it for it in items_esp if "LOCKED_PSRAM_SIG" in (it.get("nets") or [])]
    assert len(auto_locked) >= 1
    assert all(it["tier"] == "MANUAL_REVIEW" and "FW_PIN_LOCKED_BY_FIRMWARE" in it["finding_codes"] for it in auto_locked)
