"""Standard MCP Server for RF-Pilot for EasyEDA (stdio / SSE / streamable-http).

Plug directly into Google Antigravity, Claude Code, Cursor, Trae, or JLCEDA's official Agent.
All heavy electromagnetic math and Shapely collision geometry live in deterministic Python tools
so even lightweight models across 10+ vendors can orchestrate reliably with zero hallucination.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import time
import zipfile
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

try:
    from mcp.server.mcpserver import MCPServer as _MCPServerClass  # mcp >= 2.0
except ImportError:
    from mcp.server.fastmcp import FastMCP as _MCPServerClass  # type: ignore[no-redef]  # mcp 1.x

from rf_pilot.agent.recovery_hints import enrich_tool_response_with_recovery
from rf_pilot.eda.workspace_pull import pull_workspace_project as engine_pull_workspace_project
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.eprj3.sch_parser import find_esch2_files, parse_esch2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.bus_timing import audit_highspeed_bus_timing
from rf_pilot.engine.circuit_digest import extract_circuit_digest
from rf_pilot.engine.cross_pkg_upgrade import upgrade_mcu_cross_package as engine_upgrade_mcu_cross_package
from rf_pilot.engine.datasheet_ingest import ingest_mcu_datasheet, list_builtin_mcu_profiles
from rf_pilot.engine.diff_pair import analyze_diff_pair, apply_diff_pair_optimization
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.engine.fw_pinmux_sync import sync_firmware_pinmux as engine_sync_firmware_pinmux
from rf_pilot.engine.layout_router import (
    _resolve_epcb2_path,
    relocate_and_route_pcb as engine_relocate_and_route_pcb,
    tune_bus_group_delay as engine_tune_bus_group_delay,
)
from rf_pilot.engine.layer_upgrade import (
    execute_2layer_to_4layer_upgrade as engine_execute_2layer_to_4layer_upgrade,
    plan_2layer_to_4layer_upgrade as engine_plan_2layer_to_4layer_upgrade,
)
from rf_pilot.engine.interface_expansion import (
    execute_interface_expansion as engine_execute_interface_expansion,
    plan_interface_expansion as engine_plan_interface_expansion,
)
from rf_pilot.engine.manufacturing import export_manufacturing_pack as engine_export_manufacturing_pack
from rf_pilot.engine.mcu_swap import evaluate_mcu_swap as engine_evaluate_mcu_swap
from rf_pilot.engine.pdn_impedance import analyze_pdn_impedance as engine_analyze_pdn_impedance
from rf_pilot.engine.pmic_audit import audit_pmic_and_bga_power
from rf_pilot.engine.power_topology import (
    execute_power_topology_swap as engine_execute_power_topology_swap,
    plan_power_topology_swap as engine_plan_power_topology_swap,
)
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.project_diff import diff_project_versions as engine_diff_project_versions
from rf_pilot.engine.rf_chain import discover_rf_chains
from rf_pilot.engine.supply_chain_alt import find_alternative_part as engine_find_alternative_part
from rf_pilot.engine.thermal_mcad import (
    render_thermal_mcad_png,
    render_thermal_mcad_svg_html,
    run_thermal_mcad_audit as engine_run_thermal_mcad_audit,
)
from rf_pilot.physics.impedance import (
    coupled_microstrip_impedance_mil,
    coupled_stripline_impedance_mil,
    solve_width_for_impedance_mil,
)
from rf_pilot.physics.stackups import (
    DIELECTRIC_MATERIALS,
    JLCPCB_STACKUPS,
    resolve_stackup_with_source,
)
from rf_pilot.report.html_report import (
    generate_diff_pair_html_report,
    generate_html_report,
    generate_preflight_html_report,
)


mcp = _MCPServerClass(
    "rf-pilot-easyeda",
    instructions=(
        "RF-Pilot for EasyEDA: Autonomous RF/High-Speed/Power PCB hardware diagnosis, "
        "LCSC Mall real C-number part selection, collision-safe .eprj3 & live EasyEDA canvas optimization, "
        "multi-turn DRC self-healing, ECO & firmware board_pins.h generation."
    ),
)


def _code_git_commit() -> str:
    repo_root = Path(__file__).resolve().parents[2]
    if not (repo_root / ".git").exists():
        return "unknown"
    try:
        p = subprocess.run(
            ["git", "log", "-1", "--format=%h", "--", "src", "cases", "pyproject.toml", "SKILL.md"],
            cwd=str(repo_root),
            capture_output=True,
            text=True,
            timeout=5,
        )
        h = p.stdout.strip()
        if h:
            return h
        p2 = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=str(repo_root), capture_output=True, text=True, timeout=5)
        return p2.stdout.strip() or "uncommitted"
    except Exception:
        return "unknown"


def _mcp_json_with_trace(tool_name: str, args: dict[str, Any], fn) -> str:
    """Execute an MCP tool function and automatically append an authentic JSONL trace record for Agent Host verification."""
    t0 = time.perf_counter()
    res_obj = fn()
    if isinstance(res_obj, dict):
        res_obj = enrich_tool_response_with_recovery(tool_name, res_obj)
    elapsed = round(time.perf_counter() - t0, 3)
    try:
        repo_root = Path(__file__).resolve().parents[2]
        default_trace = repo_root / "output" / "mcp_host_trace" / "mcp_trace.jsonl"
        trace_file = Path(os.environ.get("RF_PILOT_MCP_TRACE_FILE") or default_trace)
        trace_file.parent.mkdir(parents=True, exist_ok=True)
        entry = {
            "event": "mcp_host_tool_call",
            "timestamp_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "git_commit": _code_git_commit(),
            "tool": tool_name,
            "args": args,
            "elapsed_sec": elapsed,
            "result": res_obj,
        }
        with trace_file.open("a", encoding="utf-8", newline="\n") as f:
            f.write(json.dumps(entry, ensure_ascii=False) + "\n")
    except (OSError, TypeError, ValueError):
        return json.dumps(res_obj, ensure_ascii=False, indent=2)
    return json.dumps(res_obj, ensure_ascii=False, indent=2)


def inspect_project_overview(project_path: str) -> dict[str, Any]:
    """Inspect nets, copper layers, components, and stackup status of an .eprj3 / .epcb2 project."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    net_counts: dict[str, int] = {}
    for ln in doc.lines.values():
        if ln.net_name:
            net_counts[ln.net_name] = net_counts.get(ln.net_name, 0) + 1
    for arc in doc.arcs.values():
        if arc.net_name:
            net_counts[arc.net_name] = net_counts.get(arc.net_name, 0) + 1

    # Highlight likely RF/high-speed candidate nets for agent intent discovery
    rf_keywords = ("RF", "ANT", "WIFI", "BLE", "LORA", "GNSS", "GPS", "50R", "USB", "DP", "DM", "CLK")
    candidate_nets = [
        n for n in sorted(net_counts) if any(k in n.upper() for k in rf_keywords)
    ]
    res = resolve_stackup_with_source(doc, preset_name=None)
    components = [
        {"id": c.id, "designator": c.designator, "x": c.x, "y": c.y, "layerId": c.layer_id}
        for c in doc.components.values()
    ]
    return {
        "epcb2_path": str(files[0]),
        "copper_layers": doc.copper_layer_ids(),
        "total_lines": len(doc.lines),
        "total_arcs": len(doc.arcs),
        "total_vias": len(doc.vias),
        "total_pads_expanded": len(doc.pads),
        "total_pours": len(doc.pours),
        "nets_with_line_counts": net_counts,
        "likely_rf_or_hs_nets": candidate_nets,
        "components": components[:40],
        "stackup_resolution": {
            "source": res.source,
            "stackup_name": res.stackup.name,
            "er": res.stackup.er,
            "prepreg_h_mm": res.stackup.prepreg_h_mm,
            "warning": res.warning,
        },
    }


def list_stackups_and_materials() -> dict[str, Any]:
    """Return all built-in JLCPCB/Rogers stackups and dielectric materials."""
    return {
        "stackups": {
            k: {
                "layer_count": v.layer_count,
                "prepreg_h_mm": v.prepreg_h_mm,
                "er": v.er,
                "loss_tangent": v.loss_tangent,
                "description": v.description,
            }
            for k, v in JLCPCB_STACKUPS.items()
        },
        "materials": {k: asdict(v) for k, v in DIELECTRIC_MATERIALS.items()},
    }


def calculate_transmission_line(
    mode: str = "cpwg",
    target_z0_ohm: float = 50.0,
    stackup_name: str = "JLC04161H-7628",
    freq_ghz: float = 2.45,
    coplanar_gap_mil: float | None = 8.0,
    width_mil: float | None = None,
    spacing_mil: float = 6.0,
) -> dict[str, Any]:
    """Calculate single-ended (microstrip/cpwg/cpw/stripline) or differential (coupled_microstrip/coupled_stripline)."""
    if stackup_name not in JLCPCB_STACKUPS:
        return {"error": f"Unknown stackup '{stackup_name}'. Available: {list(JLCPCB_STACKUPS.keys())}"}
    st = JLCPCB_STACKUPS[stackup_name]
    m = mode.lower()
    if m == "coupled_microstrip":
        w = width_mil if width_mil is not None else 10.0
        return asdict(coupled_microstrip_impedance_mil(w, spacing_mil, st, freq_ghz=freq_ghz))
    if m == "coupled_stripline":
        w = width_mil if width_mil is not None else 6.0
        return asdict(coupled_stripline_impedance_mil(w, spacing_mil, st))
    sol = solve_width_for_impedance_mil(
        target_z0_ohm,
        st,
        coplanar_gap_mil=(coplanar_gap_mil if m in ("cpwg", "cpw") else None),
        mode=m,
        freq_ghz=freq_ghz,
    )
    return asdict(sol)


def diagnose_rf_pcb_json(
    project_path: str,
    net_name: str = "RF_ANT",
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    stackup_name: str | None = None,
    z0_tolerance_pct: float = 5.0,
) -> dict[str, Any]:
    """Run all 10 deterministic RF/High-Speed PCB electromagnetic checks."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    rep = analyze_rf_pcb(
        doc,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        z0_tolerance_pct=z0_tolerance_pct,
    )
    return rep.to_dict()


def apply_rf_fix_json(
    project_path: str,
    output_dir: str,
    net_name: str = "RF_ANT",
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    stackup_name: str | None = None,
    min_clearance_mil: float = 6.0,
) -> dict[str, Any]:
    """Apply collision-safe RF optimization, write patched .eprj3, and generate interactive report.html."""
    files = find_epcb2_files(project_path)
    before_doc = parse_epcb2(files[0])
    out = Path(output_dir)
    proj_out = out / "patched_project"
    summary = apply_rf_optimization(
        before_doc,
        output_project_dir=proj_out,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        min_clearance_mil=min_clearance_mil,
    )
    after_doc = parse_epcb2(summary.output_epcb2)
    report_path = generate_html_report(before_doc, after_doc, summary, out / "report.html")
    (out / "summary.json").write_text(
        json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8"
    )
    acceptance_pass = (
        summary.after.max_z0_error_pct <= summary.after.z0_tolerance_pct
        and summary.after.sharp_corner_count == 0
        and summary.after.stitching_coverage_pct >= 90.0
        and summary.after.has_antenna_keepout
        and summary.after.missing_return_via_count == 0
        and summary.after.stub_count == 0
        and summary.offline_drc.passed
    )
    return {
        "acceptance_passed": acceptance_pass,
        "patched_project_dir": str(proj_out),
        "patched_epcb2": summary.output_epcb2,
        "report_html": str(report_path),
        "before_score": summary.before.health_score,
        "after_score": summary.after.health_score,
        "before_avg_z0": summary.before.avg_z0_ohm,
        "after_avg_z0": summary.after.avg_z0_ohm,
        "after_max_z0_error_pct": summary.after.max_z0_error_pct,
        "corners_before_after": [summary.before.sharp_corner_count, summary.after.sharp_corner_count],
        "stubs_before_after": [summary.before.stub_count, summary.after.stub_count],
        "pruned_stub_ids": list(summary.pruned_stub_ids),
        "stitching_cov_before_after": [
            summary.before.stitching_coverage_pct,
            summary.after.stitching_coverage_pct,
        ],
        "added_stitching_vias": len(summary.added_via_coords),
        "has_antenna_keepout": summary.after.has_antenna_keepout,
        "width_clamped_segments": [
            a.metrics for a in summary.actions if a.action == "WIDTH_CLAMPED_BY_OBSTACLE"
        ],
        "offline_drc": asdict(summary.offline_drc),
        "actions": [asdict(a) for a in summary.actions],
    }


def validate_with_lceda_json(
    project_path: str,
    net_name: str = "RF_ANT",
    rebuild_copper: bool = True,
    include_erc: bool = False,
) -> dict[str, Any]:
    """Run official lceda-pro format validate + headless copper repour + native DRC (+ optional Schematic ERC)."""
    from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable

    if detect_lceda_executable() is None:
        return {
            "available": False,
            "message": "lceda-pro (v4.1.70+) not detected on this host; rely on offline_drc.",
        }
    cli = LcedaCli()
    epcb2_files = find_epcb2_files(project_path)
    fv = cli.format_validate(epcb2_files[0])

    proj_dir = Path(project_path)
    if proj_dir.is_file():
        proj_dir = proj_dir.parent.parent if proj_dir.parent.name.lower() == "pcb" else proj_dir.parent
    eprj3_files = (
        sorted(proj_dir.glob("*.eprj3"))
        or sorted(proj_dir.glob("*.epru"))
        or sorted(proj_dir.glob("*.epro2"))
    )

    native_drc = None
    native_erc = None
    if eprj3_files:
        if include_erc:
            erc = cli.run_native_erc(eprj3_files[0], headless=True)
            native_erc = erc.to_dict()
        drc = cli.run_native_drc(
            eprj3_files[0],
            rf_net=net_name,
            headless=True,
            rebuild_copper=rebuild_copper,
            save_after_rebuild=True,
        )
        native_drc = {
            "ran": drc.ran,
            "passed": drc.passed,
            "clearance_error_count": drc.clearance_error_count,
            "by_category": drc.by_category,
            "summary": drc.summary,
        }
    res_dict: dict[str, Any] = {
        "available": True,
        "format_validate": {
            "ok": fv.ok,
            "error_count": fv.error_count,
            "warning_count": fv.warning_count,
            "by_code": fv.by_code,
        },
        "native_drc": native_drc,
    }
    if native_erc is not None:
        res_dict["native_erc"] = native_erc
    return res_dict


# Register MCP tools cleanly
@mcp.tool(name="inspect_project")
def mcp_inspect_project(project_path: str) -> str:
    """Inspect nets, components, copper layers, and stackup status of an EasyEDA .eprj3/.epcb2 project."""
    return _mcp_json_with_trace("inspect_project", {"project_path": project_path}, lambda: inspect_project_overview(project_path))


@mcp.tool(name="list_stackups")
def mcp_list_stackups() -> str:
    """List verified JLCPCB and Rogers stackups and dielectric material constants."""
    return _mcp_json_with_trace("list_stackups", {}, list_stackups_and_materials)


@mcp.tool(name="calculate_impedance")
def mcp_calculate_impedance(
    mode: str = "cpwg",
    target_z0_ohm: float = 50.0,
    stackup_name: str = "JLC04161H-7628",
    freq_ghz: float = 2.45,
    coplanar_gap_mil: float | None = 8.0,
    width_mil: float | None = None,
    spacing_mil: float = 6.0,
) -> str:
    """Calculate PCB transmission-line width/impedance/loss for microstrip, cpwg, cpw, stripline, coupled_microstrip, or coupled_stripline."""
    kw = dict(
        mode=mode,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        freq_ghz=freq_ghz,
        coplanar_gap_mil=coplanar_gap_mil,
        width_mil=width_mil,
        spacing_mil=spacing_mil,
    )
    return _mcp_json_with_trace("calculate_impedance", kw, lambda: calculate_transmission_line(**kw))


@mcp.tool(name="diagnose_rf_pcb")
def mcp_diagnose_rf_pcb(
    project_path: str,
    net_name: str = "RF_ANT",
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    stackup_name: str | None = None,
    z0_tolerance_pct: float = 5.0,
) -> str:
    """Run all 10 deterministic RF electromagnetic & geometric PCB health checks."""
    kw = dict(
        project_path=project_path,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        z0_tolerance_pct=z0_tolerance_pct,
    )
    return _mcp_json_with_trace("diagnose_rf_pcb", kw, lambda: diagnose_rf_pcb_json(**kw))


@mcp.tool(name="apply_rf_fix")
def mcp_apply_rf_fix(
    project_path: str,
    output_dir: str,
    net_name: str = "RF_ANT",
    freq_ghz: float = 2.45,
    target_z0_ohm: float = 50.0,
    stackup_name: str | None = None,
    min_clearance_mil: float = 6.0,
) -> str:
    """Apply collision-safe RF width tuning, 45° chamfering, SUTURE stitching/return vias, keepout REGION, and HTML report."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        net_name=net_name,
        freq_ghz=freq_ghz,
        target_z0_ohm=target_z0_ohm,
        stackup_name=stackup_name,
        min_clearance_mil=min_clearance_mil,
    )
    return _mcp_json_with_trace("apply_rf_fix", kw, lambda: apply_rf_fix_json(**kw))


@mcp.tool(name="validate_with_lceda")
def mcp_validate_with_lceda(
    project_path: str,
    net_name: str = "RF_ANT",
    rebuild_copper: bool = True,
    include_erc: bool = False,
) -> str:
    """Run official EasyEDA Pro (lceda-pro) format validate, headless copper repour, native PCB DRC, and optional native Schematic ERC check."""
    kw = dict(project_path=project_path, net_name=net_name, rebuild_copper=rebuild_copper, include_erc=include_erc)
    return _mcp_json_with_trace("validate_with_lceda", kw, lambda: validate_with_lceda_json(**kw))


def diagnose_diff_pair_json(
    project_path: str,
    pos_net: str = "USB_DP",
    neg_net: str = "USB_DM",
    freq_ghz: float = 0.48,
    target_zdiff_ohm: float = 90.0,
    stackup_name: str | None = None,
) -> dict[str, Any]:
    """Run high-speed differential pair (90Ω/100Ω) diagnosis: Zdiff, skew, splits, return vias."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    return analyze_diff_pair(
        doc,
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        stackup_name=stackup_name,
    ).to_dict()


def apply_diff_pair_fix_json(
    project_path: str,
    output_dir: str,
    pos_net: str = "USB_DP",
    neg_net: str = "USB_DM",
    freq_ghz: float = 0.48,
    target_zdiff_ohm: float = 90.0,
    stackup_name: str | None = None,
) -> dict[str, Any]:
    """Optimize differential pair width to target 90Ω/100Ω and add missing GND return-path vias."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    out = Path(output_dir)
    summary = apply_diff_pair_optimization(
        doc,
        output_project_dir=out / "patched_project",
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        stackup_name=stackup_name,
    )
    after_doc = parse_epcb2(summary.output_epcb2)
    report_path = generate_diff_pair_html_report(doc, after_doc, summary, out / "report.html")
    (out / "summary.json").write_text(
        json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8"
    )
    acceptance_pass = (
        summary.after.z_diff_error_pct <= summary.after.zdiff_tolerance_pct
        and summary.after.missing_return_via_count == 0
        and summary.offline_drc.passed
    )
    return {
        "acceptance_passed": acceptance_pass,
        "patched_project_dir": str(out / "patched_project"),
        "patched_epcb2": summary.output_epcb2,
        "report_html": str(report_path),
        "before_zdiff_ohm": summary.before.z_diff_ohm,
        "after_zdiff_ohm": summary.after.z_diff_ohm,
        "after_zdiff_error_pct": summary.after.z_diff_error_pct,
        "missing_return_via_before_after": [
            summary.before.missing_return_via_count,
            summary.after.missing_return_via_count,
        ],
        "added_return_vias": len(summary.added_return_via_coords),
        "length_skew_mil": summary.after.length_skew_mil,
        "offline_drc": asdict(summary.offline_drc),
        "before_score": summary.before.health_score,
        "after_score": summary.after.health_score,
    }


@mcp.tool(name="diagnose_diff_pair")
def mcp_diagnose_diff_pair(
    project_path: str,
    pos_net: str = "USB_DP",
    neg_net: str = "USB_DM",
    freq_ghz: float = 0.48,
    target_zdiff_ohm: float = 90.0,
    stackup_name: str | None = None,
) -> str:
    """Diagnose high-speed differential pair (USB 90Ω / HDMI 100Ω) impedance, length skew, splits, and return vias."""
    kw = dict(
        project_path=project_path,
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        stackup_name=stackup_name,
    )
    return _mcp_json_with_trace("diagnose_diff_pair", kw, lambda: diagnose_diff_pair_json(**kw))


@mcp.tool(name="apply_diff_pair_fix")
def mcp_apply_diff_pair_fix(
    project_path: str,
    output_dir: str,
    pos_net: str = "USB_DP",
    neg_net: str = "USB_DM",
    freq_ghz: float = 0.48,
    target_zdiff_ohm: float = 90.0,
    stackup_name: str | None = None,
) -> str:
    """Tune differential pair trace widths to target Zdiff and auto-place missing GND return-path vias."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        pos_net=pos_net,
        neg_net=neg_net,
        freq_ghz=freq_ghz,
        target_zdiff_ohm=target_zdiff_ohm,
        stackup_name=stackup_name,
    )
    return _mcp_json_with_trace("apply_diff_pair_fix", kw, lambda: apply_diff_pair_fix_json(**kw))


def trace_rf_chain_json(project_path: str, max_hops: int = 6) -> dict[str, Any]:
    """Automatically discover RF signal chains (including anonymous nets like $23N14149) from connectors/ICs."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    return discover_rf_chains(doc, max_hops=max_hops)


@mcp.tool(name="trace_rf_chain")
def mcp_trace_rf_chain(project_path: str, max_hops: int = 6) -> str:
    """Auto-discover RF signal chains (connectors -> matching passives -> RF IC), even when RF nets have anonymous names like $23N14149."""
    kw = {"project_path": project_path, "max_hops": max_hops}
    return _mcp_json_with_trace("trace_rf_chain", kw, lambda: trace_rf_chain_json(**kw))


def extract_circuit_digest_json(project_path: str) -> dict[str, Any]:
    """Extract compact whole-board circuit netlist, power tree, IC pin wiring, RF ABCD matching, and R/L/C BOM values."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    return extract_circuit_digest(doc)


@mcp.tool(name="extract_circuit_digest")
def mcp_extract_circuit_digest(project_path: str) -> str:
    """Extract a compact, zero-coordinate-noise whole-board circuit topology & R/L/C value digest (power tree, IC pin wiring, RF ABCD matching, interfaces) for AI Agent schematic-level reasoning."""
    return _mcp_json_with_trace("extract_circuit_digest", {"project_path": project_path}, lambda: extract_circuit_digest_json(project_path))


def preflight_check_json(project_path: str, output_dir: str | None = None) -> dict[str, Any]:
    """Run deterministic Pre-Flight Board Bring-Up & Fatal Routing Audit and optionally write SVG report.html."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    rep = run_preflight_audit(doc)
    data = rep.to_dict()
    if output_dir:
        out_p = Path(output_dir)
        html_target = out_p if out_p.suffix.lower() == ".html" else (out_p / "report.html")
        report_path = generate_preflight_html_report(doc, rep, html_target)
        data["report_html"] = str(report_path)
    return data


@mcp.tool(name="preflight_check")
def mcp_preflight_check(project_path: str, output_dir: str | None = None) -> str:
    """Run Pre-Flight Board Bring-Up Audit (unrouted nets, decoupling cap distance, crystal layout, boot/USB/UART pins, module PCB antenna keepout) and optionally generate SVG report.html."""
    kw = {"project_path": project_path, "output_dir": output_dir}
    return _mcp_json_with_trace("preflight_check", kw, lambda: preflight_check_json(**kw))


def _discover_differential_pairs(doc: Any) -> list[tuple[str, str]]:
    """Auto-discover routed differential pair net names (e.g. USB_DP/USB_DM, D+/D-, DP1/DN1, TX0_P/TX0_N)."""
    routed: set[str] = set()
    for ln in doc.lines.values():
        if ln.net_name:
            routed.add(ln.net_name)
    for arc in doc.arcs.values():
        if arc.net_name:
            routed.add(arc.net_name)

    by_upper = {n.upper(): n for n in routed}
    pairs: list[tuple[str, str]] = []
    seen: set[tuple[str, str]] = set()
    suffix_pairs = [
        ("_DP", "_DM"),
        ("_DP", "_DN"),
        ("DP", "DM"),
        ("DP", "DN"),
        ("D+", "D-"),
        ("_P", "_N"),
        ("P", "N"),
        ("+", "-"),
    ]
    diff_hints = ("USB", "DP", "HDMI", "MIPI", "CSI", "DSI", "LVDS", "ETH", "MDI", "PCIE", "SATA", "TX", "RX", "CLK", "DIFF")
    for u_pos in sorted(by_upper):
        if u_pos.startswith(("+", "-")) or any(k in u_pos for k in ("VCC", "VDD", "PWR", "VBAT", "VBUS")):
            continue
        for s_pos, s_neg in suffix_pairs:
            if not u_pos.endswith(s_pos):
                continue
            prefix = u_pos[: -len(s_pos)]
            if s_pos in ("P", "+", "_P") and not any(kw in prefix for kw in diff_hints):
                continue
            u_neg = prefix + s_neg
            if u_neg in by_upper and u_neg != u_pos:
                pair = (by_upper[u_pos], by_upper[u_neg])
                if pair not in seen:
                    seen.add(pair)
                    pairs.append(pair)
                break

    for u_pos in sorted(by_upper):
        m = re.match(r"^(.*?)(DP|D\+)(\d+)$", u_pos)
        if m:
            pref, kind, idx = m.groups()
            for neg_kind in (("DM", "DN") if kind == "DP" else ("D-",)):
                u_neg = f"{pref}{neg_kind}{idx}"
                if u_neg in by_upper:
                    pair = (by_upper[u_pos], by_upper[u_neg])
                    if pair not in seen:
                        seen.add(pair)
                        pairs.append(pair)
    return pairs


def inspect_active_easyeda_json(
    output_dir: str = "output/active_easyeda",
    session_id: str | None = None,
    freq_ghz: float = 2.45,
) -> dict[str, Any]:
    """Read-only capture of active PCB from open EasyEDA window + preflight + RF chain/diff-pair diagnosis + live DRC."""
    from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable

    if detect_lceda_executable() is None:
        return {
            "available": False,
            "error": "未检测到本机 lceda-pro / easyeda-pro (v4.1.70+) 客户端。",
        }

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    cli = LcedaCli()
    snap = cli.export_active_pcb_snapshot(output_dir=out, session_id=session_id)
    doc = parse_epcb2(snap.snapshot_path)

    overview = inspect_project_overview(snap.snapshot_path)
    preflight_rep = run_preflight_audit(doc)
    preflight_dict = preflight_rep.to_dict()
    try:
        from rf_pilot.report.html_report import generate_preflight_html_report

        pf_html = generate_preflight_html_report(doc, preflight_rep, out / "report.html")
        preflight_dict["report_html"] = str(pf_html)
    except ImportError:
        pass

    rf_chains = discover_rf_chains(doc, max_hops=6)
    diff_pairs = _discover_differential_pairs(doc)
    diff_nets = {n for pair in diff_pairs for n in pair}

    rf_target_nets: list[str] = []
    for ch in rf_chains.get("chains") or []:
        if ch.get("chain_category") != "rf_high_freq":
            continue
        for raw_n in ch.get("nets") or []:
            n = str(raw_n.get("net_name") or "") if isinstance(raw_n, dict) else str(raw_n or "")
            if n and n not in rf_target_nets and n not in diff_nets and (doc.net_lines(n) or doc.net_arcs(n)):
                rf_target_nets.append(n)
    for n in overview.get("likely_rf_or_hs_nets") or []:
        u = n.upper()
        if n in rf_target_nets or n in diff_nets or any(k in u for k in ("USB", "DP", "DM", "CLK")):
            continue
        if doc.net_lines(n) or doc.net_arcs(n):
            rf_target_nets.append(n)

    rf_diagnoses = [
        analyze_rf_pcb(doc, net_name=net, freq_ghz=freq_ghz).to_dict()
        for net in rf_target_nets[:4]
    ]
    diff_diagnoses = [
        analyze_diff_pair(doc, pos_net=pos, neg_net=neg).to_dict()
        for pos, neg in diff_pairs[:4]
    ]

    payload = {
        "available": True,
        "session": snap.to_dict(),
        "project_overview": overview,
        "preflight": preflight_dict,
        "rf_chains": rf_chains,
        "rf_diagnoses": rf_diagnoses,
        "diff_pair_diagnoses": diff_diagnoses,
        "native_drc": snap.to_dict()["native_drc"],
    }
    (out / "live_inspection.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return payload


@mcp.tool(name="inspect_active_easyeda")
def mcp_inspect_active_easyeda(
    output_dir: str = "output/active_easyeda",
    session_id: str | None = None,
    freq_ghz: float = 2.45,
) -> str:
    """Directly capture the active PCB (read-only) from the currently open EasyEDA client window and run preflight, RF chain discovery, RF/differential diagnosis, and live native DRC."""
    kw = {"output_dir": output_dir, "session_id": session_id, "freq_ghz": freq_ghz}
    return _mcp_json_with_trace("inspect_active_easyeda", kw, lambda: inspect_active_easyeda_json(**kw))


def highlight_in_easyeda_json(
    designators: list[str] | str | None = None,
    nets: list[str] | str | None = None,
    primitive_ids: list[str] | str | None = None,
    location_mil: list[float] | None = None,
    radius_mil: float = 90.0,
    message: str = "",
    clear_only: bool = False,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Select, highlight, draw non-destructive radar markers, and fly/zoom camera in the active EasyEDA PCB window."""
    from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable

    exe = detect_lceda_executable()
    if exe is None:
        return {"ok": False, "error": "本机未检测到 lceda-pro / easyeda-pro 客户端。"}

    def _to_str_list(v: list[str] | str | None) -> list[str]:
        if v is None:
            return []
        if isinstance(v, str):
            return [x.strip() for x in v.split(",") if x.strip()]
        return [str(x).strip() for x in v if str(x).strip()]

    loc_tuple: tuple[float, float] | None = None
    if isinstance(location_mil, (list, tuple)) and len(location_mil) >= 2:
        loc_tuple = (float(location_mil[0]), float(location_mil[1]))

    cli = LcedaCli(exe)
    try:
        res = cli.highlight_in_active_pcb(
            designators=_to_str_list(designators),
            nets=_to_str_list(nets),
            primitive_ids=_to_str_list(primitive_ids),
            location_mil=loc_tuple,
            radius_mil=radius_mil,
            message=message,
            clear_only=clear_only,
            session_id=session_id,
        )
        return res.to_dict()
    except Exception as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="highlight_in_easyeda")
def mcp_highlight_in_easyeda(
    designators: list[str] | None = None,
    nets: list[str] | None = None,
    primitive_ids: list[str] | None = None,
    location_mil: list[float] | None = None,
    radius_mil: float = 90.0,
    message: str = "",
    clear_only: bool = False,
    session_id: str | None = None,
) -> str:
    """Fly the camera of the currently open EasyEDA PCB window directly to target component designators (e.g. ['U3','C4']), nets (e.g. ['VCC+3.3V']), primitive IDs, or (x, y) mil coordinates, highlight/select them, draw a non-destructive radar target marker, and display an in-app toast alert."""
    kw = dict(
        designators=designators,
        nets=nets,
        primitive_ids=primitive_ids,
        location_mil=location_mil,
        radius_mil=radius_mil,
        message=message,
        clear_only=clear_only,
        session_id=session_id,
    )
    return _mcp_json_with_trace("highlight_in_easyeda", kw, lambda: highlight_in_easyeda_json(**kw))


def search_lcsc_part_json(
    keyword: str = "",
    value: str = "",
    package: str = "",
    min_voltage_v: float | None = None,
    prefer_basic: bool = True,
    limit: int = 8,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Search real LCSC Mall C-number parts via live EasyEDA System Library (prioritizing JLCPCB SMT Basic Parts)."""
    from rf_pilot.eda.lceda_cli import search_lcsc_components

    return search_lcsc_components(
        keyword=keyword,
        value=value,
        package=package,
        min_voltage_v=min_voltage_v,
        prefer_basic=prefer_basic,
        limit=limit,
        session_id=session_id,
    )


@mcp.tool(name="search_lcsc_part")
def mcp_search_lcsc_part(
    keyword: str = "",
    value: str = "",
    package: str = "",
    min_voltage_v: float | None = None,
    prefer_basic: bool = True,
    limit: int = 8,
    session_id: str | None = None,
) -> str:
    """Search real LCSC Mall components (`Cxxxxxx`) in EasyEDA's System Library by value, SMD package (0402/0603/0805), minimum voltage rating, and keyword, prioritizing JLCPCB SMT Basic Parts."""
    kw = dict(
        keyword=keyword,
        value=value,
        package=package,
        min_voltage_v=min_voltage_v,
        prefer_basic=prefer_basic,
        limit=limit,
        session_id=session_id,
    )
    return _mcp_json_with_trace("search_lcsc_part", kw, lambda: search_lcsc_part_json(**kw))


def apply_board_fix_json(
    project_path: str,
    output_dir: str,
    fix_module_antennas: bool = True,
    fix_power_trunks: bool = True,
    fix_hs_return_vias: bool = True,
    write_stackup_name: str | None = None,
    target_power_width_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """Execute board-wide collision-safe surgery (module antenna keepout cutouts, skinny power trunk widening, HS clock return vias, stackup write-back), LCSC BOM matching, `board_pins.h`, and `ECO.md`."""
    from rf_pilot.engine.board_surgery import apply_board_level_surgery

    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    res = apply_board_level_surgery(
        doc,
        output_dir=output_dir,
        fix_module_antennas=fix_module_antennas,
        fix_power_trunks=fix_power_trunks,
        fix_hs_return_vias=fix_hs_return_vias,
        write_stackup_name=write_stackup_name,
        target_power_width_mil=target_power_width_mil,
        min_clearance_mil=min_clearance_mil,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
    )
    return res.to_dict()


@mcp.tool(name="apply_board_fix")
def mcp_apply_board_fix(
    project_path: str,
    output_dir: str,
    fix_module_antennas: bool = True,
    fix_power_trunks: bool = True,
    fix_hs_return_vias: bool = True,
    write_stackup_name: str | None = None,
    target_power_width_mil: float = 20.0,
    min_clearance_mil: float = 6.5,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> str:
    """Execute board-level collision-safe repairs (all-layer PROHIBIT cutout for onboard PCB antennas like ESP32, power trunk widening, high-speed clock return vias, LAYER_PHYS stackup write-back), generate `ECO.md` (with LCSC Mall C-numbers) & `board_pins.h`, and optionally apply directly to the open EasyEDA window."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        fix_module_antennas=fix_module_antennas,
        fix_power_trunks=fix_power_trunks,
        fix_hs_return_vias=fix_hs_return_vias,
        write_stackup_name=write_stackup_name,
        target_power_width_mil=target_power_width_mil,
        min_clearance_mil=min_clearance_mil,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
    )
    return _mcp_json_with_trace("apply_board_fix", kw, lambda: apply_board_fix_json(**kw))


def sync_bom_and_run_erc_json(
    project_path: str,
    output_dir: str,
    replacements: list[dict[str, Any]] | None = None,
    auto_from_findings: bool = True,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """3-Way Schematic + PCB + JLCPCB SMT BOM component upgrade write-back with native EasyEDA ERC + DRC dual sign-off."""
    from rf_pilot.engine.board_surgery import sync_bom_sch_pcb_and_verify

    return sync_bom_sch_pcb_and_verify(
        project_path=project_path,
        output_dir=output_dir,
        replacements=replacements,
        auto_from_findings=auto_from_findings,
        validate_erc_drc=validate_erc_drc,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
    )


@mcp.tool(name="sync_bom_and_run_erc")
def mcp_sync_bom_and_run_erc(
    project_path: str,
    output_dir: str,
    replacements: list[dict[str, Any]] | None = None,
    auto_from_findings: bool = True,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> str:
    """Synchronize LCSC Mall component replacements (`Cxxxxxx`, Value, Voltage Rating, MPN, Manufacturer) across 3 endpoints — Schematic (`.esch2`/`SCH_PAGE`), PCB (`.epcb2`), and JLCPCB SMT production BOM (`bom_jlcpcb_smt.csv`) + `ECO.md` — and optionally run official EasyEDA native Schematic ERC (`eda.sch_Drc.check`) + PCB DRC (`eda.pcb_Drc.check`) dual sign-off."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        replacements=replacements,
        auto_from_findings=auto_from_findings,
        validate_erc_drc=validate_erc_drc,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
    )
    return _mcp_json_with_trace("sync_bom_and_run_erc", kw, lambda: sync_bom_and_run_erc_json(**kw))


def plan_board_reshape_json(
    project_path: str | None = None,
    output_dir: str | None = None,
    goals: list[str] | None = None,
    include_cost_down: bool = True,
    include_power_upgrade: bool = True,
    include_gpio_remap: bool = True,
    live_session_id: str | None = None,
    remap_requests: list[dict[str, Any]] | None = None,
    new_signal_nets: list[str] | None = None,
    upgrade_requests: list[dict[str, Any]] | None = None,
    allow_uart0_pins: bool = False,
    allow_live_lcsc_lookup: bool = False,
    target_mcu_datasheet: str | None = None,
    current_mcu_datasheet: str | None = None,
    mcu_designator: str = "",
) -> dict[str, Any]:
    """Read-only whole-board audit and tiered HITL reshape proposal generator (`P0_CRITICAL`, `P1_RECOMMENDED`, `P2_OPTIMIZE`, `MANUAL_REVIEW`)."""
    from rf_pilot.engine.reshape_planner import plan_board_reshape

    target_ds = (
        (target_mcu_datasheet.strip() or None)
        if isinstance(target_mcu_datasheet, str)
        else target_mcu_datasheet
    )
    current_ds = (
        (current_mcu_datasheet.strip() or None)
        if isinstance(current_mcu_datasheet, str)
        else current_mcu_datasheet
    )
    try:
        return plan_board_reshape(
            project_path=project_path,
            output_dir=output_dir,
            goals=goals,
            include_cost_down=include_cost_down,
            include_power_upgrade=include_power_upgrade,
            include_gpio_remap=include_gpio_remap,
            live_session_id=live_session_id,
            remap_requests=remap_requests,
            new_signal_nets=new_signal_nets,
            upgrade_requests=upgrade_requests,
            allow_uart0_pins=allow_uart0_pins,
            allow_live_lcsc_lookup=allow_live_lcsc_lookup,
            target_mcu_datasheet=target_ds,
            current_mcu_datasheet=current_ds,
            mcu_designator=mcu_designator,
        )
    except (FileNotFoundError, ValueError) as exc:
        return {"error": str(exc)}


@mcp.tool(name="plan_board_reshape")
def mcp_plan_board_reshape(
    project_path: str | None = None,
    output_dir: str | None = None,
    goals: list[str] | None = None,
    include_cost_down: bool = True,
    include_power_upgrade: bool = True,
    include_gpio_remap: bool = True,
    live_session_id: str | None = None,
    remap_requests: list[dict[str, Any]] | None = None,
    new_signal_nets: list[str] | None = None,
    upgrade_requests: list[dict[str, Any]] | None = None,
    allow_uart0_pins: bool = False,
    allow_live_lcsc_lookup: bool = False,
    target_mcu_datasheet: str | None = None,
    current_mcu_datasheet: str | None = None,
    mcu_designator: str = "",
) -> str:
    """Strictly read-only whole-board audit + tiered Human-in-the-Loop (HITL) reshape proposal across 86-rule preflight checks, JLCPCB Basic Library cost-down, power supply upgrade, safe GPIO auto-remapping, and optional datasheet-driven MCU swap evaluation. Writes `reshape_plan.json`, `reshape_plan.md`, and interactive `report_reshape_plan.html` without mutating any design files."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        goals=goals,
        include_cost_down=include_cost_down,
        include_power_upgrade=include_power_upgrade,
        include_gpio_remap=include_gpio_remap,
        live_session_id=live_session_id,
        remap_requests=remap_requests,
        new_signal_nets=new_signal_nets,
        upgrade_requests=upgrade_requests,
        allow_uart0_pins=allow_uart0_pins,
        allow_live_lcsc_lookup=allow_live_lcsc_lookup,
        target_mcu_datasheet=target_mcu_datasheet,
        current_mcu_datasheet=current_mcu_datasheet,
        mcu_designator=mcu_designator,
    )
    return _mcp_json_with_trace("plan_board_reshape", kw, lambda: plan_board_reshape_json(**kw))


def execute_board_reshape_json(
    project_path: str,
    output_dir: str,
    plan_path: str | None = None,
    plan_dict: dict[str, Any] | None = None,
    confirmed: bool = False,
    approved_item_ids: list[str] | None = None,
    rejected_item_ids: list[str] | None = None,
    item_overrides: dict[str, dict[str, Any]] | None = None,
    expected_plan_hash: str | None = None,
    allow_session_mismatch: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> dict[str, Any]:
    """Confirmation-gated whole-board reshape executor across Schematic, PCB, copper pours, and JLCPCB SMT BOM."""
    from rf_pilot.engine.reshape_planner import execute_board_reshape

    return execute_board_reshape(
        project_path=project_path,
        output_dir=output_dir,
        plan_path=plan_path,
        plan_dict=plan_dict,
        confirmed=confirmed,
        approved_item_ids=approved_item_ids,
        rejected_item_ids=rejected_item_ids,
        item_overrides=item_overrides,
        expected_plan_hash=expected_plan_hash,
        allow_session_mismatch=allow_session_mismatch,
        validate_erc_drc=validate_erc_drc,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
    )


@mcp.tool(name="execute_board_reshape")
def mcp_execute_board_reshape(
    project_path: str,
    output_dir: str,
    plan_path: str | None = None,
    plan_dict: dict[str, Any] | None = None,
    confirmed: bool = False,
    approved_item_ids: list[str] | None = None,
    rejected_item_ids: list[str] | None = None,
    item_overrides: dict[str, dict[str, Any]] | None = None,
    expected_plan_hash: str | None = None,
    allow_session_mismatch: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
) -> str:
    """Execute engineer-confirmed whole-board reshape items (SCH primitives, PCB geometry/pours, GPIO remap, 3-way BOM sync, ECO.md, board_pins.h, optional ERC/DRC & live EasyEDA sync). Strictly refuses mutation (`CONFIRMATION_REQUIRED`) unless `confirmed=True` is explicitly provided."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        plan_path=plan_path,
        plan_dict=plan_dict,
        confirmed=confirmed,
        approved_item_ids=approved_item_ids,
        rejected_item_ids=rejected_item_ids,
        item_overrides=item_overrides,
        expected_plan_hash=expected_plan_hash,
        allow_session_mismatch=allow_session_mismatch,
        validate_erc_drc=validate_erc_drc,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
    )
    return _mcp_json_with_trace("execute_board_reshape", kw, lambda: execute_board_reshape_json(**kw))


def ingest_mcu_datasheet_json(
    source_or_part: str,
    allow_live_lcsc: bool = True,
    prefer_live_lcsc: bool = False,
    download_pdf: bool = True,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Parse a local MCU datasheet (PDF/MD/JSON), built-in verified part, or auto-fetch symbol pinout + official LCSC PDF via live EasyEDA Pro."""
    try:
        if not str(source_or_part or "").strip():
            raise ValueError("source_or_part 不能为空，请提供本地数据手册路径、芯片型号或立创商城 C 编号。")
        profile = ingest_mcu_datasheet(
            source_or_part,
            allow_live_lcsc=allow_live_lcsc,
            prefer_live_lcsc=prefer_live_lcsc,
            download_pdf=download_pdf,
            session_id=session_id,
        )
        return profile.to_dict()
    except (FileNotFoundError, ValueError) as exc:
        return {
            "error": str(exc),
            "available_builtin_profiles": list_builtin_mcu_profiles(),
        }


@mcp.tool(name="ingest_mcu_datasheet")
def mcp_ingest_mcu_datasheet(
    source_or_part: str,
    allow_live_lcsc: bool = True,
    prefer_live_lcsc: bool = False,
    download_pdf: bool = True,
    session_id: str | None = None,
) -> str:
    """Ingest a chip datasheet from: (1) local .pdf/.md/.txt/.json file, (2) built-in verified catalog, or (3) LIVE EasyEDA System Library + official LCSC PDF auto-download by ANY part number or LCSC C-number (e.g. 'STM32F407VET6', 'C28730', 'ESP32-C3', 'C5137636')! Returns complete pinout, VDD, VCAP, 5V FT flags, high-speed SI specs, datasheet_url, cached PDF path, and page citations."""
    kw = dict(
        source_or_part=source_or_part,
        allow_live_lcsc=allow_live_lcsc,
        prefer_live_lcsc=prefer_live_lcsc,
        download_pdf=download_pdf,
        session_id=session_id,
    )
    return _mcp_json_with_trace("ingest_mcu_datasheet", kw, lambda: ingest_mcu_datasheet_json(**kw))


def evaluate_mcu_swap_json(
    project_path: str,
    target_datasheet: str,
    current_datasheet: str | None = None,
    mcu_designator: str = "",
    stackup_name: str | None = None,
    min_clearance_mil: float = 6.5,
) -> dict[str, Any]:
    """Compare current board MCU vs target MCU datasheet across L_crit, dB insertion loss, 5V non-FT, VCAP, and package boundaries."""
    curr_ds = (
        (current_datasheet.strip() or None)
        if isinstance(current_datasheet, str)
        else current_datasheet
    )
    stk_name = (
        (stackup_name.strip() or None)
        if isinstance(stackup_name, str)
        else stackup_name
    )
    try:
        if not str(target_datasheet or "").strip():
            raise ValueError("target_datasheet 不能为空，请提供目标新主控数据手册路径或内置型号。")
        files = find_epcb2_files(project_path)
        doc = parse_epcb2(files[0])
        sch_doc = None
        try:
            sch_files = find_esch2_files(project_path)
            if sch_files:
                sch_doc = parse_esch2(sch_files[0])
        except (FileNotFoundError, Exception):
            sch_doc = None
        return engine_evaluate_mcu_swap(
            doc,
            sch_doc,
            target_datasheet=target_datasheet,
            current_datasheet=curr_ds,
            mcu_designator=mcu_designator,
            stackup_name=stk_name,
            min_clearance_mil=min_clearance_mil,
        )
    except FileNotFoundError as exc:
        return {
            "error": str(exc),
            "available_builtin_profiles": list_builtin_mcu_profiles(),
        }
    except ValueError as exc:
        return {"error": str(exc)}


@mcp.tool(name="evaluate_mcu_swap")
def mcp_evaluate_mcu_swap(
    project_path: str,
    target_datasheet: str,
    current_datasheet: str | None = None,
    mcu_designator: str = "",
    stackup_name: str | None = None,
    min_clearance_mil: float = 6.5,
) -> str:
    """Evaluate an MCU swap against the board's existing PCB/schematic: computes L_crit shift, high-frequency dB insertion loss, timing skew, 5V non-FT burn hazards, VCAP requirements, and same-package vs cross-package reshape items + board_pins_draft.h."""
    kw = dict(
        project_path=project_path,
        target_datasheet=target_datasheet,
        current_datasheet=current_datasheet,
        mcu_designator=mcu_designator,
        stackup_name=stackup_name,
        min_clearance_mil=min_clearance_mil,
    )
    return _mcp_json_with_trace("evaluate_mcu_swap", kw, lambda: evaluate_mcu_swap_json(**kw))


def relocate_and_route_pcb_json(
    project_path: str,
    component_moves: list[dict[str, Any]] | None = None,
    reroute_nets: list[str] | None = None,
    net_rules: dict[str, dict[str, Any]] | None = None,
    locked_designators: list[str] | None = None,
    grid_mil: float | None = None,
    routing_layers: list[int] | str | None = None,
    ref_gnd_layer: int | None = None,
    min_clearance_mil: float = 7.0,
    roi_bbox: list[float] | None = None,
    auto_lock_core_zones: bool = False,
    enable_ripup_and_reroute: bool = True,
    enable_congestion_push: bool = True,
    add_hs_return_gnd_vias: bool = True,
    output_dir: str | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
    save_live_after: bool = False,
) -> dict[str, Any]:
    """Relocate/rotate PCB components with collision & neighbor-push guards, then re-route affected nets using our custom physics-aware 45° multi-layer A* Steiner router (NOT EasyEDA's built-in Beta autorouter)."""
    try:
        rl_arg: tuple[int, ...] | str = (
            routing_layers
            if isinstance(routing_layers, str)
            else (tuple(routing_layers) if routing_layers else (1, 2))
        )
        return engine_relocate_and_route_pcb(
            project_path,
            component_moves=component_moves,
            reroute_nets=reroute_nets,
            net_rules=net_rules,
            locked_designators=locked_designators,
            grid_mil=grid_mil,
            routing_layers=rl_arg,
            ref_gnd_layer=ref_gnd_layer,
            min_clearance_mil=min_clearance_mil,
            roi_bbox=roi_bbox,
            auto_lock_core_zones=auto_lock_core_zones,
            enable_ripup_and_reroute=enable_ripup_and_reroute,
            enable_congestion_push=enable_congestion_push,
            add_hs_return_gnd_vias=add_hs_return_gnd_vias,
            output_dir=output_dir,
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
            apply_to_live_easyeda=apply_to_live_easyeda,
            live_session_id=live_session_id,
            save_live_after=save_live_after,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="relocate_and_route_pcb")
def mcp_relocate_and_route_pcb(
    project_path: str,
    component_moves: list[dict[str, Any]] | None = None,
    reroute_nets: list[str] | None = None,
    net_rules: dict[str, dict[str, Any]] | None = None,
    locked_designators: list[str] | None = None,
    grid_mil: float | None = None,
    routing_layers: list[int] | str | None = None,
    ref_gnd_layer: int | None = None,
    min_clearance_mil: float = 7.0,
    roi_bbox: list[float] | None = None,
    auto_lock_core_zones: bool = False,
    enable_ripup_and_reroute: bool = True,
    enable_congestion_push: bool = True,
    add_hs_return_gnd_vias: bool = True,
    output_dir: str | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = False,
    apply_to_live_easyeda: bool = False,
    live_session_id: str | None = None,
    save_live_after: bool = False,
) -> str:
    """Constraint-aware PCB component relocation + custom physics-aware 45° multi-layer A* Steiner router (GND split avoidance, 3W crosstalk repulsion, automatic L1<->L2 crossing vias + HS return GND vias, Rip-up & Reroute, neighbor congestion push, orphan GND reconnection, ROI windowing & core-zone hard locking). Runs read-only in-memory preview (`CONFIRMATION_REQUIRED`) unless `confirmed=True`."""
    kw = dict(
        project_path=project_path,
        component_moves=component_moves,
        reroute_nets=reroute_nets,
        net_rules=net_rules,
        locked_designators=locked_designators,
        grid_mil=grid_mil,
        routing_layers=routing_layers,
        ref_gnd_layer=ref_gnd_layer,
        min_clearance_mil=min_clearance_mil,
        roi_bbox=roi_bbox,
        auto_lock_core_zones=auto_lock_core_zones,
        enable_ripup_and_reroute=enable_ripup_and_reroute,
        enable_congestion_push=enable_congestion_push,
        add_hs_return_gnd_vias=add_hs_return_gnd_vias,
        output_dir=output_dir,
        confirmed=confirmed,
        validate_erc_drc=validate_erc_drc,
        apply_to_live_easyeda=apply_to_live_easyeda,
        live_session_id=live_session_id,
        save_live_after=save_live_after,
    )
    return _mcp_json_with_trace("relocate_and_route_pcb", kw, lambda: relocate_and_route_pcb_json(**kw))


def upgrade_mcu_cross_package_json(
    project_path: str,
    target_mcu: str,
    output_dir: str = "output/mcu_cross_upgrade",
    mcu_designator: str = "",
    allow_board_expand: bool = True,
    stackup_name: str = "JLC04161H-3313",
    preserve_peripheral_islands: str = "auto",
    engineer_requirements: dict[str, Any] | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """Cross-package / cross-architecture MCU upgrade (Frozen-Island incremental surgery or framed full-board synthesis + River-Routing/Glossing + native ERC/DRC)."""
    try:
        return engine_upgrade_mcu_cross_package(
            project_path=project_path,
            target_mcu=target_mcu,
            output_dir=output_dir,
            mcu_designator=mcu_designator,
            allow_board_expand=allow_board_expand,
            stackup_name=stackup_name,
            preserve_peripheral_islands=preserve_peripheral_islands,
            engineer_requirements=engineer_requirements,
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="upgrade_mcu_cross_package")
def mcp_upgrade_mcu_cross_package(
    project_path: str,
    target_mcu: str,
    output_dir: str = "output/mcu_cross_upgrade",
    mcu_designator: str = "",
    allow_board_expand: bool = True,
    stackup_name: str = "JLC04161H-3313",
    preserve_peripheral_islands: str = "auto",
    engineer_requirements: dict[str, Any] | None = None,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> str:
    """Reusable cross-package / cross-architecture MCU upgrade engine: automatically preserves custom source peripheral islands (`preserve_peripheral_islands="auto"` / `"true"`, freezing business peripherals & internal copper traces while executing hardware-capability pinmux + incremental surgery + optional `engineer_requirements` like `upgrade_to_4layer` / `power_swap` / `add_subcircuits`), or builds framed directly-wired hierarchical schematics + tight macro-cell River-Routed & Glossed 4-layer PCBs on dev boards, verified via native EasyEDA ERC/DRC + 87-rule preflight. Strictly read-only (`CONFIRMATION_REQUIRED`) unless `confirmed=True`."""
    kw = dict(
        project_path=project_path,
        target_mcu=target_mcu,
        output_dir=output_dir,
        mcu_designator=mcu_designator,
        allow_board_expand=allow_board_expand,
        stackup_name=stackup_name,
        preserve_peripheral_islands=preserve_peripheral_islands,
        engineer_requirements=engineer_requirements,
        confirmed=confirmed,
        validate_erc_drc=validate_erc_drc,
    )
    return _mcp_json_with_trace("upgrade_mcu_cross_package", kw, lambda: upgrade_mcu_cross_package_json(**kw))


def plan_power_topology_swap_json(
    project_path: str,
    regulator_designator: str = "",
    target_regulator: str = "",
    vin_v: float | None = None,
    vout_v: float | None = None,
    load_current_ma: float | None = None,
    low_noise_analog: bool = False,
    vref_override: float | None = None,
    allow_live_lcsc: bool = False,
) -> dict[str, Any]:
    """Read-only bidirectional LDO <-> Buck/Boost DCDC thermal/efficiency advisor & sub-circuit replacement planner."""
    try:
        return engine_plan_power_topology_swap(
            project_path=project_path,
            regulator_designator=regulator_designator,
            target_regulator=target_regulator,
            vin_v=vin_v,
            vout_v=vout_v,
            load_current_ma=load_current_ma,
            low_noise_analog=low_noise_analog,
            vref_override=vref_override,
            allow_live_lcsc=allow_live_lcsc,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="plan_power_topology_swap")
def mcp_plan_power_topology_swap(
    project_path: str,
    regulator_designator: str = "",
    target_regulator: str = "",
    vin_v: float | None = None,
    vout_v: float | None = None,
    load_current_ma: float | None = None,
    low_noise_analog: bool = False,
    vref_override: float | None = None,
    allow_live_lcsc: bool = False,
) -> str:
    """Strictly read-only bidirectional power topology advisor (`LDO -> Buck/Boost DCDC` or `DCDC -> low-noise LDO`): detects regulator IC & Vin/Vout rails, computes thermal loss & junction temperature rise, ranks verified LCSC Basic/Extended candidates, solves exact E24 feedback divider & shielded power inductor, and enforces Vref/PMIC safety guards without modifying disk."""
    kw = dict(
        project_path=project_path,
        regulator_designator=regulator_designator,
        target_regulator=target_regulator,
        vin_v=vin_v,
        vout_v=vout_v,
        load_current_ma=load_current_ma,
        low_noise_analog=low_noise_analog,
        vref_override=vref_override,
        allow_live_lcsc=allow_live_lcsc,
    )
    return _mcp_json_with_trace("plan_power_topology_swap", kw, lambda: plan_power_topology_swap_json(**kw))


def execute_power_topology_swap_json(
    project_path: str,
    output_dir: str = "output/power_topology_swap",
    regulator_designator: str = "",
    target_regulator: str = "",
    vin_v: float | None = None,
    vout_v: float | None = None,
    load_current_ma: float | None = None,
    low_noise_analog: bool = False,
    vref_override: float | None = None,
    allow_live_lcsc: bool = False,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated bidirectional `LDO <-> Buck/Boost DCDC` sub-circuit replacement across SCH + PCB + BOM."""
    try:
        return engine_execute_power_topology_swap(
            project_path=project_path,
            output_dir=output_dir,
            regulator_designator=regulator_designator,
            target_regulator=target_regulator,
            vin_v=vin_v,
            vout_v=vout_v,
            load_current_ma=load_current_ma,
            low_noise_analog=low_noise_analog,
            vref_override=vref_override,
            allow_live_lcsc=allow_live_lcsc,
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="execute_power_topology_swap")
def mcp_execute_power_topology_swap(
    project_path: str,
    output_dir: str = "output/power_topology_swap",
    regulator_designator: str = "",
    target_regulator: str = "",
    vin_v: float | None = None,
    vout_v: float | None = None,
    load_current_ma: float | None = None,
    low_noise_analog: bool = False,
    vref_override: float | None = None,
    allow_live_lcsc: bool = False,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> str:
    """Execute bidirectional `LDO <-> Buck/Boost DCDC` sub-circuit replacement (schematic + low-hot-loop PCB island + single-layer SW copper + E24 FB divider + shielded inductor + Schottky diode for async DCDC + JLCPCB BOM/ECO/HTML + official `lceda-pro` format validate & native DRC). Strictly read-only (`CONFIRMATION_REQUIRED`) unless `confirmed=True`."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        regulator_designator=regulator_designator,
        target_regulator=target_regulator,
        vin_v=vin_v,
        vout_v=vout_v,
        load_current_ma=load_current_ma,
        low_noise_analog=low_noise_analog,
        vref_override=vref_override,
        allow_live_lcsc=allow_live_lcsc,
        confirmed=confirmed,
        validate_erc_drc=validate_erc_drc,
    )
    return _mcp_json_with_trace("execute_power_topology_swap", kw, lambda: execute_power_topology_swap_json(**kw))


def plan_interface_expansion_json(
    project_path: str,
    actions: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Read-only planner for inline ESD/TVS insertion, RS485/CAN bus expansion, and approved interface surgeries."""
    try:
        return engine_plan_interface_expansion(project_path=project_path, actions=actions)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="plan_interface_expansion")
def mcp_plan_interface_expansion(
    project_path: str,
    actions: list[dict[str, Any]] | None = None,
) -> str:
    """Strictly read-only planner for UNIVERSAL declarative sub-circuit expansion (`add_subcircuit` for ANY peripheral: I2C OLED, LED + current-limiting resistor, tactile button, buzzer driver, sensor, SD card, CAN, RS485, etc.), inline ESD/TVS (`USBLC6-2SC6`, `SRV05-4`, `SM712`), `swap_net_pair`, and `ferrite_bead_to_0ohm`. Reports detected power rails, primary MCU, safe idle & breakout-tap GPIO counts without modifying disk."""
    kw = dict(project_path=project_path, actions=actions)
    return _mcp_json_with_trace("plan_interface_expansion", kw, lambda: plan_interface_expansion_json(**kw))


def execute_interface_expansion_json(
    project_path: str,
    actions: list[dict[str, Any]],
    output_dir: str = "output/interface_expansion",
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated executor for inline ESD/TVS insertion, RS485/CAN bus expansion, and approved surgeries."""
    try:
        return engine_execute_interface_expansion(
            project_path=project_path,
            output_dir=output_dir,
            actions=actions,
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="execute_interface_expansion")
def mcp_execute_interface_expansion(
    project_path: str,
    actions: list[dict[str, Any]],
    output_dir: str = "output/interface_expansion",
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> str:
    """HITL-gated UNIVERSAL declarative sub-circuit synthesizer (`{"type":"add_subcircuit","name":...,"placement_hint":"board_edge|near_mcu|auto","mcu_pin_requests":[{"net":...}],"components":[{"role":...,"prefix":...,"value":...,"package":...,"lcsc_id":...,"pins":{...}}]}` — supports ANY peripheral: OLED, LED, button, sensor, buzzer, SD card, CAN, RS485...), plus inline ESD/TVS, `swap_net_pair`, and `ferrite_bead_to_0ohm`. Automatically allocates safe MCU GPIOs (never stealing Flash/PSRAM/Strapping/SWD/USB), updates SCH + PCB + BOM + `board_pins.h`, routes via shared `BoardConstraintSet` + 45° A*, and runs the global unified 86-rule + native DRC self-healing delivery gate (`self_heal_rounds`). Strictly read-only unless `confirmed=True`."""
    kw = dict(
        project_path=project_path,
        actions=actions,
        output_dir=output_dir,
        confirmed=confirmed,
        validate_erc_drc=validate_erc_drc,
    )
    return _mcp_json_with_trace("execute_interface_expansion", kw, lambda: execute_interface_expansion_json(**kw))


def plan_2layer_to_4layer_upgrade_json(
    project_path: str,
    stackup_name: str = "JLC04161H-3313",
    inner_pwr_net: str = "",
) -> dict[str, Any]:
    """Read-only 2-layer -> 4-layer stackup, reference-plane, and impedance upgrade planner."""
    try:
        return engine_plan_2layer_to_4layer_upgrade(
            project_path=project_path,
            stackup_name=stackup_name,
            inner_pwr_net=inner_pwr_net,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="plan_2layer_to_4layer_upgrade")
def mcp_plan_2layer_to_4layer_upgrade(
    project_path: str,
    stackup_name: str = "JLC04161H-3313",
    inner_pwr_net: str = "",
) -> str:
    """Strictly read-only evaluator comparing current 2-layer board against 4-layer stackup (`JLC04161H-3313` / `7628`): reports 50Ω RF width slimming, HS reference-GND coverage gain, SMD GND pads to via-attach, and primary power net for `L17`."""
    kw = dict(project_path=project_path, stackup_name=stackup_name, inner_pwr_net=inner_pwr_net)
    return _mcp_json_with_trace("plan_2layer_to_4layer_upgrade", kw, lambda: plan_2layer_to_4layer_upgrade_json(**kw))


def execute_2layer_to_4layer_upgrade_json(
    project_path: str,
    output_dir: str = "output/upgrade_2l_to_4l",
    stackup_name: str = "JLC04161H-3313",
    inner_pwr_net: str = "",
    strip_redundant_outer_gnd_traces: bool = True,
    retune_rf_and_diff_widths: bool = True,
    add_edge_shield_vias: bool = True,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """HITL confirmation-gated 2-layer -> 4-layer stackup, inner plane, GND via, and impedance upgrade executor."""
    try:
        return engine_execute_2layer_to_4layer_upgrade(
            project_path=project_path,
            output_dir=output_dir,
            stackup_name=stackup_name,
            inner_pwr_net=inner_pwr_net,
            strip_redundant_outer_gnd_traces=strip_redundant_outer_gnd_traces,
            retune_rf_and_diff_widths=retune_rf_and_diff_widths,
            add_edge_shield_vias=add_edge_shield_vias,
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="execute_2layer_to_4layer_upgrade")
def mcp_execute_2layer_to_4layer_upgrade(
    project_path: str,
    output_dir: str = "output/upgrade_2l_to_4l",
    stackup_name: str = "JLC04161H-3313",
    inner_pwr_net: str = "",
    strip_redundant_outer_gnd_traces: bool = True,
    retune_rf_and_diff_widths: bool = True,
    add_edge_shield_vias: bool = True,
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> str:
    """Upgrade a 2-layer EasyEDA Pro PCB to a 4-layer stackup (`L1 / L15 GND / L17 PWR / L2`, `JLC04161H-3313` `LAYER_PHYS`, full inner pours honoring `PROHIBIT` keepouts, collision-free SMD GND vias, safe outer GND trace stripping with 0 orphans, 50Ω/90Ω width slimming, perimeter `SUTURE` fence, and official `lceda-pro` format validate + repour + native DRC). Strictly read-only unless `confirmed=True`."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        stackup_name=stackup_name,
        inner_pwr_net=inner_pwr_net,
        strip_redundant_outer_gnd_traces=strip_redundant_outer_gnd_traces,
        retune_rf_and_diff_widths=retune_rf_and_diff_widths,
        add_edge_shield_vias=add_edge_shield_vias,
        confirmed=confirmed,
        validate_erc_drc=validate_erc_drc,
    )
    return _mcp_json_with_trace(
        "execute_2layer_to_4layer_upgrade", kw, lambda: execute_2layer_to_4layer_upgrade_json(**kw)
    )


def export_manufacturing_pack_json(
    project_path: str,
    output_dir: str = "output/manufacturing_pack",
    force: bool = False,
    run_lceda_export: bool = True,
    include_3d_step: bool = False,
) -> dict[str, Any]:
    """DRC-gated one-click JLCPCB manufacturing pack exporter."""
    try:
        return engine_export_manufacturing_pack(
            project_path=project_path,
            output_dir=output_dir,
            force=force,
            run_lceda_export=run_lceda_export,
            include_3d_step=include_3d_step,
        )
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="export_manufacturing_pack")
def mcp_export_manufacturing_pack(
    project_path: str,
    output_dir: str = "output/manufacturing_pack",
    force: bool = False,
    run_lceda_export: bool = True,
    include_3d_step: bool = False,
) -> str:
    """Export a JLCPCB manufacturing pack (official Gerber ZIP + drill, SMT BOM, CPL, `fab_notes.md`, optional 3D STEP) from an `.eprj3` project without modifying it. Safety gate: returns `BLOCKED_BY_DRC` and writes nothing when format validation fails, clearance errors exist, or the native DRC could not run. Set `force=True` ONLY after the engineer explicitly accepts the reported blocking reasons."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        force=force,
        run_lceda_export=run_lceda_export,
        include_3d_step=include_3d_step,
    )
    return _mcp_json_with_trace("export_manufacturing_pack", kw, lambda: export_manufacturing_pack_json(**kw))


def audit_highspeed_bus_and_pmic_json(
    project_path: str,
    max_skew_overrides: dict[str, float] | None = None,
    rail_currents_a: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Read-only multilayer high-speed bus timing (ps Time-of-Flight, dual-ref splits, via stubs) and PMIC/BGA power audit."""
    try:
        epcb2_path, _ = _resolve_epcb2_path(project_path)
        doc = parse_epcb2(epcb2_path)
        bus_rep = audit_highspeed_bus_timing(doc, max_skew_overrides=max_skew_overrides)
        pmic_rep = audit_pmic_and_bga_power(doc, rail_currents_a=rail_currents_a)
        return {
            "ok": True,
            "source_epcb2": str(epcb2_path),
            "project_name": bus_rep.project_name,
            "copper_layer_count": bus_rep.copper_layer_count,
            "total_board_thickness_mil": bus_rep.total_board_thickness_mil,
            "summary": {
                "bus_group_count": len(bus_rep.bus_groups),
                "bus_timing_fail_count": bus_rep.timing_skew_fail_count,
                "cross_layer_velocity_trap_count": bus_rep.cross_layer_velocity_trap_count,
                "dual_ref_split_count": bus_rep.dual_ref_split_count,
                "via_stub_issue_count": bus_rep.via_stub_issue_count,
                "pmic_count": pmic_rep.pmic_count,
                "dcdc_count": pmic_rep.dcdc_count,
                "ldo_count": pmic_rep.ldo_count,
                "power_tree_edge_count": len(pmic_rep.power_tree_edges),
                "locked_core_zone_count": len(pmic_rep.locked_core_zones),
                "pmic_issue_count": len(pmic_rep.issues),
            },
            "bus_timing": bus_rep.to_dict(),
            "pmic_power": pmic_rep.to_dict(),
        }
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="audit_highspeed_bus_and_pmic")
def mcp_audit_highspeed_bus_and_pmic(
    project_path: str,
    max_skew_overrides: dict[str, float] | None = None,
    rail_currents_a: dict[str, float] | None = None,
) -> str:
    """Strictly read-only 6–8+ layer High-Speed Bus Timing & PMIC/BGA Power Auditor: computes exact stackup layer propagation delay (ps/mil), catches cross-layer velocity traps, inner stripline dual-reference-plane splits, GHz via-stub quarter-wave resonances, multi-rail PMIC/DC-DC power trees, core power via-array ampacity, BGA backside HF decoupling coverage, and hard-locked BGA/DDR/PMIC core zones."""
    kw = dict(
        project_path=project_path,
        max_skew_overrides=max_skew_overrides,
        rail_currents_a=rail_currents_a,
    )
    return _mcp_json_with_trace("audit_highspeed_bus_and_pmic", kw, lambda: audit_highspeed_bus_and_pmic_json(**kw))


def tune_bus_group_delay_json(
    project_path: str,
    group_name: str = "",
    target_nets: list[str] | None = None,
    target_max_skew_ps: float | None = None,
    min_clearance_mil: float = 5.0,
    lock_core_zones: bool = True,
    roi_bbox: list[float] | None = None,
    output_dir: str = "",
    confirmed: bool = False,
    validate_erc_drc: bool = False,
) -> dict[str, Any]:
    """Core-locked picosecond-domain 45° serpentine delay tuning for high-speed bus groups on 4–8+ layer PCBs."""
    try:
        res = engine_tune_bus_group_delay(
            project_path,
            group_name=group_name,
            target_nets=target_nets,
            target_max_skew_ps=target_max_skew_ps,
            min_clearance_mil=min_clearance_mil,
            lock_core_zones=lock_core_zones,
            roi_bbox=roi_bbox,
            output_dir=(output_dir or None),
            confirmed=confirmed,
            validate_erc_drc=validate_erc_drc,
        )
        if isinstance(res.get("locked_core_zones"), list):
            res["locked_core_zones"] = [
                {k: v for k, v in z.items() if k != "polygon"} if isinstance(z, dict) else z
                for z in res["locked_core_zones"]
            ]
        return res
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": str(exc)}


@mcp.tool(name="tune_bus_group_delay")
def mcp_tune_bus_group_delay(
    project_path: str,
    group_name: str = "",
    target_nets: list[str] | None = None,
    target_max_skew_ps: float | None = None,
    min_clearance_mil: float = 5.0,
    lock_core_zones: bool = True,
    roi_bbox: list[float] | None = None,
    output_dir: str = "",
    confirmed: bool = False,
    validate_erc_drc: bool = False,
) -> str:
    """HITL-gated picosecond-domain (ps) 45° serpentine bus delay tuner: compensates true layer-dependent Time-of-Flight skew across outer microstrip and inner stripline layers using STRtree collision avoidance, automatically hard-locks BGA/DDR/PMIC core zones (`lock_core_zones=True`), and emits `report_bus_tune.html` + `ECO.md`. Strictly read-only (`CONFIRMATION_REQUIRED`) unless `confirmed=True`."""
    kw = dict(
        project_path=project_path,
        group_name=group_name,
        target_nets=target_nets,
        target_max_skew_ps=target_max_skew_ps,
        min_clearance_mil=min_clearance_mil,
        lock_core_zones=lock_core_zones,
        roi_bbox=roi_bbox,
        output_dir=output_dir,
        confirmed=confirmed,
        validate_erc_drc=validate_erc_drc,
    )
    return _mcp_json_with_trace("tune_bus_group_delay", kw, lambda: tune_bus_group_delay_json(**kw))


def visual_board_review_json(
    project_path: str,
    output_dir: str = "output/visual_review",
    auto_refine: bool = True,
    confirmed: bool = False,
    vision_provider: str = "auto",
    max_silk_drift_mil: float = 115.0,
) -> dict[str, Any]:
    """Multimodal human-eye visual review + confirmation-gated 1-pass schematic/PCB aesthetic refinement."""
    try:
        from rf_pilot.engine.visual_review import visual_board_review as engine_visual_board_review

        res = engine_visual_board_review(
            project_path=project_path,
            output_dir=output_dir,
            auto_refine=auto_refine,
            confirmed=confirmed,
            vision_provider=vision_provider,
            max_silk_drift_mil=max_silk_drift_mil,
        )
        return enrich_tool_response_with_recovery("visual_board_review", res)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return enrich_tool_response_with_recovery("visual_board_review", {"ok": False, "error": str(exc)})


@mcp.tool(name="visual_board_review")
def mcp_visual_board_review(
    project_path: str,
    output_dir: str = "output/visual_review",
    auto_refine: bool = True,
    confirmed: bool = False,
    vision_provider: str = "auto",
    max_silk_drift_mil: float = 115.0,
) -> str:
    """Multimodal 'Human-Eye' Visual Board Review & 1-Pass Aesthetic Auto-Refiner: exports real high-res Schematic & rendered PCB PNGs via `lceda-pro`, combines multimodal vision + deterministic geometric aesthetic inspection to catch schematic text-on-wire overlaps, drifted/ambiguous PCB silkscreen designators, and chaotic silkscreen orientation missed by electrical DRC. Runs read-only (`CONFIRMATION_REQUIRED` / `AUDIT_ONLY`) unless `confirmed=True`, and emits `before_vs_after_closeup.png` + `report_visual_review.html`."""
    kw = dict(
        project_path=project_path,
        output_dir=output_dir,
        auto_refine=auto_refine,
        confirmed=confirmed,
        vision_provider=vision_provider,
        max_silk_drift_mil=max_silk_drift_mil,
    )
    return _mcp_json_with_trace("visual_board_review", kw, lambda: visual_board_review_json(**kw))


def diff_project_versions_json(
    old_project_path: str,
    new_project_path: str,
    output_dir: str = "output/project_diff",
    run_preflight_diff: bool = True,
    run_bus_timing_diff: bool = True,
) -> dict[str, Any]:
    """Compare two EasyEDA project revisions (V1 vs V2) across BOM/cost, netlist/pins, traces/ps-timing, and 86-rule risk convergence."""
    try:
        res = engine_diff_project_versions(
            old_project_path=old_project_path,
            new_project_path=new_project_path,
            output_dir=(output_dir or None),
            run_preflight_diff=run_preflight_diff,
            run_bus_timing_diff=run_bus_timing_diff,
        )
        out = {"ok": True, **res}
        return enrich_tool_response_with_recovery("diff_project_versions", out)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return enrich_tool_response_with_recovery("diff_project_versions", {"ok": False, "error": str(exc)})


@mcp.tool(name="diff_project_versions")
def mcp_diff_project_versions(
    old_project_path: str,
    new_project_path: str,
    output_dir: str = "output/project_diff",
    run_preflight_diff: bool = True,
    run_bus_timing_diff: bool = True,
) -> str:
    """Strictly read-only V1 vs V2 Engineering Revision Diff: compares any two EasyEDA revisions (AI-reshaped or human-edited) across BOM add/remove/modify + JLCPCB Extended Feeder fee delta, netlist & MCU pin migration table, per-net trace width/length/layer/via/impedance & picosecond ToF/Skew delta, and 86-rule preflight risk convergence, emitting JSON, Markdown, dual-pane `report_project_diff.html`, and `project_diff_visual.png`."""
    kw = dict(
        old_project_path=old_project_path,
        new_project_path=new_project_path,
        output_dir=output_dir,
        run_preflight_diff=run_preflight_diff,
        run_bus_timing_diff=run_bus_timing_diff,
    )
    return _mcp_json_with_trace("diff_project_versions", kw, lambda: diff_project_versions_json(**kw))


def pull_workspace_project_json(
    project_name_or_uuid: str = "",
    output_dir: str = "output/pulled_workspace_project",
    list_only: bool = False,
    session_id: str | None = None,
) -> dict[str, Any]:
    """List or pull a project from the open EasyEDA workspace into an isolated local `.eprj3` directory without discarding unsaved user edits."""
    try:
        res = engine_pull_workspace_project(
            project_name_or_uuid=project_name_or_uuid,
            output_dir=output_dir,
            list_only=list_only,
            session_id=session_id,
        )
        return enrich_tool_response_with_recovery("pull_workspace_project", res)
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        return enrich_tool_response_with_recovery("pull_workspace_project", {"ok": False, "error": str(exc)})


@mcp.tool(name="pull_workspace_project")
def mcp_pull_workspace_project(
    project_name_or_uuid: str = "",
    output_dir: str = "output/pulled_workspace_project",
    list_only: bool = False,
    session_id: str | None = None,
) -> str:
    """List (`list_only=True`) or pull a project by name/UUID from the currently open EasyEDA desktop workspace (`dmt_Team` / `dmt_Project` / `getProjectFileByProjectUuid`) into an isolated local `.eprj3` folder without calling `openProject()` over unsaved user tabs."""
    kw = dict(
        project_name_or_uuid=project_name_or_uuid,
        output_dir=output_dir,
        list_only=list_only,
        session_id=session_id,
    )
    return _mcp_json_with_trace("pull_workspace_project", kw, lambda: pull_workspace_project_json(**kw))


def find_alternative_part_json(
    part_or_lcsc: str = "",
    project_path: str = "",
    designator: str = "",
    prefer_domestic: bool = True,
    prefer_basic_library: bool = True,
    allow_non_pin_to_pin: bool = True,
    board_qty: int = 5,
    allow_live_lcsc: bool = False,
) -> dict[str, Any]:
    """Find verified pin-to-pin / domestic / JLCPCB Basic alternative parts, E24 passive retunes, and BOM MLCC DC-bias & supply-chain risks."""
    try:
        res = engine_find_alternative_part(
            part_or_lcsc=part_or_lcsc,
            project_path=(project_path or None),
            designator=designator,
            prefer_domestic=prefer_domestic,
            prefer_basic_library=prefer_basic_library,
            allow_non_pin_to_pin=allow_non_pin_to_pin,
            board_qty=board_qty,
            allow_live_lcsc=allow_live_lcsc,
        )
        return enrich_tool_response_with_recovery("find_alternative_part", res)
    except (FileNotFoundError, ValueError, RuntimeError, OSError, zipfile.BadZipFile) as exc:
        return enrich_tool_response_with_recovery("find_alternative_part", {"ok": False, "error": str(exc)})


@mcp.tool(name="find_alternative_part")
def mcp_find_alternative_part(
    part_or_lcsc: str = "",
    project_path: str = "",
    designator: str = "",
    prefer_domestic: bool = True,
    prefer_basic_library: bool = True,
    allow_non_pin_to_pin: bool = True,
    board_qty: int = 5,
    allow_live_lcsc: bool = False,
) -> str:
    """Strictly read-only Supply-Chain Alternative Part & MLCC DC-Bias Auditor (#35): ranks verified domestic/JLCPCB Basic drop-in and cross-topology substitutes (pinout diff, board Vin/Vout gating, Vref/fsw E24 feedback & inductor retuning, batch BOM + feeder fee delta CNY), and when `project_path` is provided also audits whole-board BOM supply-chain concentration and Class-II MLCC DC-bias derating (`MLCC_DC_BIAS_DERATING_CRITICAL`)."""
    kw = dict(
        part_or_lcsc=part_or_lcsc,
        project_path=project_path,
        designator=designator,
        prefer_domestic=prefer_domestic,
        prefer_basic_library=prefer_basic_library,
        allow_non_pin_to_pin=allow_non_pin_to_pin,
        board_qty=board_qty,
        allow_live_lcsc=allow_live_lcsc,
    )
    return _mcp_json_with_trace("find_alternative_part", kw, lambda: find_alternative_part_json(**kw))


def audit_thermal_and_mcad_json(
    project_path: str,
    ambient_temp_c: float = 25.0,
    tj_max_c: float = 125.0,
    tj_warn_c: float = 100.0,
    rail_load_overrides_ma: dict[str, float] | None = None,
    explicit_anchors: list[str] | None = None,
    include_ui_controls: bool = True,
    max_top_z_mm: float | None = None,
    max_bottom_z_mm: float | None = None,
    height_zones: list[dict[str, Any]] | None = None,
    explicit_mating_envelopes: list[dict[str, Any]] | None = None,
    forbid_board_overhang: bool = False,
    output_dir: str = "",
) -> dict[str, Any]:
    """Run steady-state IC junction temperature (T_J) thermal physics, mechanical anchor lock, 3D Z-height, and plug-in overhang collision audit."""
    try:
        epcb2_path, _ = _resolve_epcb2_path(project_path)
        doc = parse_epcb2(epcb2_path)
        rep = engine_run_thermal_mcad_audit(
            doc,
            ambient_temp_c=ambient_temp_c,
            tj_max_c=tj_max_c,
            tj_warn_c=tj_warn_c,
            rail_load_overrides_ma=rail_load_overrides_ma,
            explicit_anchors=explicit_anchors,
            include_ui_controls=include_ui_controls,
            max_top_z_mm=max_top_z_mm,
            max_bottom_z_mm=max_bottom_z_mm,
            height_zones=height_zones,
            explicit_mating_envelopes=explicit_mating_envelopes,
            forbid_board_overhang=forbid_board_overhang,
        )
        data: dict[str, Any] = {"ok": True, "source_epcb2": str(epcb2_path), **rep.to_dict()}
        artifacts: dict[str, str] = {}
        if output_dir:
            out_p = Path(output_dir)
            out_p.mkdir(parents=True, exist_ok=True)
            html_p = out_p / "report_thermal_mcad.html"
            png_p = out_p / "thermal_mcad_overview.png"
            json_p = out_p / "thermal_mcad_report.json"
            render_thermal_mcad_svg_html(doc, rep, html_p)
            render_thermal_mcad_png(doc, rep, png_p)
            json_p.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
            artifacts = {
                "html": str(html_p.resolve()),
                "png": str(png_p.resolve()),
                "json": str(json_p.resolve()),
            }
        data["artifacts"] = artifacts
        return enrich_tool_response_with_recovery("audit_thermal_and_mcad", data)
    except (FileNotFoundError, ValueError, RuntimeError, OSError, zipfile.BadZipFile) as exc:
        return enrich_tool_response_with_recovery("audit_thermal_and_mcad", {"ok": False, "error": str(exc)})


@mcp.tool(name="audit_thermal_and_mcad")
def mcp_audit_thermal_and_mcad(
    project_path: str,
    ambient_temp_c: float = 25.0,
    tj_max_c: float = 125.0,
    tj_warn_c: float = 100.0,
    rail_load_overrides_ma: dict[str, float] | None = None,
    explicit_anchors: list[str] | None = None,
    include_ui_controls: bool = True,
    max_top_z_mm: float | None = None,
    max_bottom_z_mm: float | None = None,
    height_zones: list[dict[str, Any]] | None = None,
    explicit_mating_envelopes: list[dict[str, Any]] | None = None,
    forbid_board_overhang: bool = False,
    output_dir: str = "",
) -> str:
    """Strictly read-only Steady-State Thermal Physics & 3D MCAD / Daughterboard Overhang Auditor (#36): computes power IC copper heatsink area, thermal via counts, effective Theta_JA and steady-state junction temperature T_J (`THERMAL_RUNAWAY_RISK`), detects locked mechanical anchors (mounting holes, edge USB/SMA/DC jacks, buttons), audits 3D Z-height envelopes (`MCAD_Z_HEIGHT_EXCEEDED`), and checks 3D plug-in OLED/daughterboard overhang & UI actuation collisions (`MCAD_MATING_OVERHANG_COLLISION`, `UI_ACTUATION_BLOCKED_BY_OVERHANG`, `MCAD_CONNECTOR_MATING_BLOCKED`), optionally rendering dual-pane SVG HTML + Pillow PNG maps."""
    kw = dict(
        project_path=project_path,
        ambient_temp_c=ambient_temp_c,
        tj_max_c=tj_max_c,
        tj_warn_c=tj_warn_c,
        rail_load_overrides_ma=rail_load_overrides_ma,
        explicit_anchors=explicit_anchors,
        include_ui_controls=include_ui_controls,
        max_top_z_mm=max_top_z_mm,
        max_bottom_z_mm=max_bottom_z_mm,
        height_zones=height_zones,
        explicit_mating_envelopes=explicit_mating_envelopes,
        forbid_board_overhang=forbid_board_overhang,
        output_dir=output_dir,
    )
    return _mcp_json_with_trace("audit_thermal_and_mcad", kw, lambda: audit_thermal_and_mcad_json(**kw))


def sync_firmware_pinmux_json(
    firmware_path: str,
    project_path: str = "",
    before_project_path: str = "",
    pin_migrations: list[dict[str, str]] | None = None,
    target_mcu: str = "",
    output_dir: str = "",
    apply_in_place: bool = False,
) -> dict[str, Any]:
    """Validate and bidirectionally synchronize STM32 `.ioc`, Linux/Zephyr `.dts`/`.dtsi`, or ESP-IDF/C `pins.h` with PCB pin remaps and emit `git apply` patches."""
    try:
        res = engine_sync_firmware_pinmux(
            firmware_path=firmware_path,
            project_path=(project_path or None),
            before_project_path=(before_project_path or None),
            pin_migrations=pin_migrations,
            target_mcu=target_mcu,
            output_dir=(output_dir or None),
            apply_in_place=apply_in_place,
        )
        return enrich_tool_response_with_recovery("sync_firmware_pinmux", {"ok": True, **res})
    except (FileNotFoundError, ValueError, RuntimeError, OSError, zipfile.BadZipFile) as exc:
        return enrich_tool_response_with_recovery("sync_firmware_pinmux", {"ok": False, "error": str(exc)})


@mcp.tool(name="sync_firmware_pinmux")
def mcp_sync_firmware_pinmux(
    firmware_path: str,
    project_path: str = "",
    before_project_path: str = "",
    pin_migrations: list[dict[str, str]] | None = None,
    target_mcu: str = "",
    output_dir: str = "",
    apply_in_place: bool = False,
) -> str:
    """Hardware-Firmware Bidirectional Pinmux, AF/DMA Conflict Validator & `git apply` Patch Engine (#37): parses STM32CubeMX `.ioc`, Linux/Zephyr DeviceTree `.dts`/`.dtsi`, and ESP-IDF/C `pins.h`, validates datasheet AF multiplexing (`FW_PIN_AF_INCOMPATIBLE`), double-assigned pins (`FW_PIN_DOUBLE_ASSIGNED`), bus instance splits (`FW_PERIPHERAL_INSTANCE_SPLIT`), and DMA stream/channel collisions (`FW_DMA_CHANNEL_CONFLICT`) with automatic collision-free stream reallocation, and emits `board_pins.h` + standard `git apply`-compatible `pinmux_diff.patch` (never mutates original firmware file unless `apply_in_place=True`)."""
    kw = dict(
        firmware_path=firmware_path,
        project_path=project_path,
        before_project_path=before_project_path,
        pin_migrations=pin_migrations,
        target_mcu=target_mcu,
        output_dir=output_dir,
        apply_in_place=apply_in_place,
    )
    return _mcp_json_with_trace("sync_firmware_pinmux", kw, lambda: sync_firmware_pinmux_json(**kw))


def analyze_pdn_impedance_json(
    project_path: str,
    power_net: str = "",
    vdd_override_v: float | None = None,
    transient_current_a: float | None = None,
    ripple_tolerance_pct: float = 5.0,
    f_min_hz: float = 10000.0,
    f_max_hz: float = 500000000.0,
    num_points: int = 400,
    apply_dc_bias_derating: bool = True,
    output_dir: str = "",
) -> dict[str, Any]:
    """Solve 10 kHz - 500 MHz frequency-domain PDN target impedance |Z_PDN(f)|, detect parallel anti-resonance spikes, optimize decoupling, and render SVG/PNG curves."""
    try:
        res = engine_analyze_pdn_impedance(
            project_path,
            power_net=power_net,
            vdd_override_v=vdd_override_v,
            transient_current_a=transient_current_a,
            ripple_tolerance_pct=ripple_tolerance_pct,
            f_min_hz=f_min_hz,
            f_max_hz=f_max_hz,
            num_points=num_points,
            apply_dc_bias_derating=apply_dc_bias_derating,
            output_dir=(output_dir or None),
        )
        return enrich_tool_response_with_recovery("analyze_pdn_impedance", {"ok": True, **res})
    except (FileNotFoundError, ValueError, RuntimeError, OSError, zipfile.BadZipFile) as exc:
        return enrich_tool_response_with_recovery("analyze_pdn_impedance", {"ok": False, "error": str(exc)})


@mcp.tool(name="analyze_pdn_impedance")
def mcp_analyze_pdn_impedance(
    project_path: str,
    power_net: str = "",
    vdd_override_v: float | None = None,
    transient_current_a: float | None = None,
    ripple_tolerance_pct: float = 5.0,
    f_min_hz: float = 10000.0,
    f_max_hz: float = 500000000.0,
    num_points: int = 400,
    apply_dc_bias_derating: bool = True,
    output_dir: str = "",
) -> str:
    """Strictly read-only 10 kHz – 500 MHz Frequency-Domain PDN Target Impedance & Anti-Resonance Solver (#38): extracts shunt decoupling capacitors with MLCC DC-bias derating C_eff(Vdd), ESR(f), mounting/via/spreading loop inductance L_loop, VRM RL branch, and inter-plane capacitance C_plane, locates parallel anti-resonance spikes (`PDN_ANTI_RESONANCE_SPIKE`, `PDN_TARGET_IMPEDANCE_EXCEEDED`), synthesizes LCSC Basic Part bridging decoupling plans, and optionally exports dark-mode SVG HTML + 1600x960 Pillow PNG impedance profiles. Note: `transient_current_a` is the dynamic step current `Delta_I_step` (A) used directly in `Z_target = Vdd * ripple_tolerance_pct% / Delta_I_step`."""
    kw = dict(
        project_path=project_path,
        power_net=power_net,
        vdd_override_v=vdd_override_v,
        transient_current_a=transient_current_a,
        ripple_tolerance_pct=ripple_tolerance_pct,
        f_min_hz=f_min_hz,
        f_max_hz=f_max_hz,
        num_points=num_points,
        apply_dc_bias_derating=apply_dc_bias_derating,
        output_dir=output_dir,
    )
    return _mcp_json_with_trace("analyze_pdn_impedance", kw, lambda: analyze_pdn_impedance_json(**kw))


def run_mcp_server(transport: str = "stdio") -> None:
    mcp.run(transport=transport)  # type: ignore[arg-type]


if __name__ == "__main__":
    run_mcp_server("stdio")
