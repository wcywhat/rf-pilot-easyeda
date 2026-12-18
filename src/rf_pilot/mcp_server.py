"""Standard MCP Server for RF-Pilot for EasyEDA (stdio / SSE / streamable-http).

Plug directly into Google Antigravity, Claude Code, Cursor, Trae, or JLCEDA's official Agent.
All heavy electromagnetic math and Shapely collision geometry live in deterministic Python tools
so even lightweight models across 10+ vendors can orchestrate reliably with zero hallucination.
"""

from __future__ import annotations

import json
from dataclasses import asdict
from pathlib import Path
from typing import Any

try:
    from mcp.server.mcpserver import MCPServer as _MCPServerClass  # mcp >= 2.0
except ImportError:
    from mcp.server.fastmcp import FastMCP as _MCPServerClass  # type: ignore[no-redef]  # mcp 1.x

from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.diff_pair import analyze_diff_pair, apply_diff_pair_optimization
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.rf_chain import discover_rf_chains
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
from rf_pilot.report.html_report import generate_html_report


mcp = _MCPServerClass(
    "rf-pilot-easyeda",
    instructions=(
        "RF-Pilot for EasyEDA: Deterministic RF/High-Speed PCB electromagnetic diagnosis, "
        "collision-safe .eprj3/.epcb2 optimization, and native lceda-pro DRC verification."
    ),
)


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
        "stitching_cov_before_after": [
            summary.before.stitching_coverage_pct,
            summary.after.stitching_coverage_pct,
        ],
        "added_stitching_vias": len(summary.added_via_coords),
        "has_antenna_keepout": summary.after.has_antenna_keepout,
        "offline_drc": asdict(summary.offline_drc),
        "actions": [asdict(a) for a in summary.actions],
    }


def validate_with_lceda_json(
    project_path: str,
    net_name: str = "RF_ANT",
    rebuild_copper: bool = True,
) -> dict[str, Any]:
    """Run official lceda-pro format validate + headless copper repour + native DRC."""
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
    eprj3_files = sorted(proj_dir.glob("*.eprj3"))

    native_drc = None
    if eprj3_files:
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
    return {
        "available": True,
        "format_validate": {
            "ok": fv.ok,
            "error_count": fv.error_count,
            "warning_count": fv.warning_count,
            "by_code": fv.by_code,
        },
        "native_drc": native_drc,
    }


# Register MCP tools cleanly
@mcp.tool(name="inspect_project")
def mcp_inspect_project(project_path: str) -> str:
    """Inspect nets, components, copper layers, and stackup status of an EasyEDA .eprj3/.epcb2 project."""
    return json.dumps(inspect_project_overview(project_path), ensure_ascii=False, indent=2)


@mcp.tool(name="list_stackups")
def mcp_list_stackups() -> str:
    """List verified JLCPCB and Rogers stackups and dielectric material constants."""
    return json.dumps(list_stackups_and_materials(), ensure_ascii=False, indent=2)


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
    return json.dumps(
        calculate_transmission_line(
            mode=mode,
            target_z0_ohm=target_z0_ohm,
            stackup_name=stackup_name,
            freq_ghz=freq_ghz,
            coplanar_gap_mil=coplanar_gap_mil,
            width_mil=width_mil,
            spacing_mil=spacing_mil,
        ),
        ensure_ascii=False,
        indent=2,
    )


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
    return json.dumps(
        diagnose_rf_pcb_json(
            project_path=project_path,
            net_name=net_name,
            freq_ghz=freq_ghz,
            target_z0_ohm=target_z0_ohm,
            stackup_name=stackup_name,
            z0_tolerance_pct=z0_tolerance_pct,
        ),
        ensure_ascii=False,
        indent=2,
    )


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
    return json.dumps(
        apply_rf_fix_json(
            project_path=project_path,
            output_dir=output_dir,
            net_name=net_name,
            freq_ghz=freq_ghz,
            target_z0_ohm=target_z0_ohm,
            stackup_name=stackup_name,
            min_clearance_mil=min_clearance_mil,
        ),
        ensure_ascii=False,
        indent=2,
    )


@mcp.tool(name="validate_with_lceda")
def mcp_validate_with_lceda(
    project_path: str,
    net_name: str = "RF_ANT",
    rebuild_copper: bool = True,
) -> str:
    """Run official EasyEDA Pro (lceda-pro) format validate, headless copper repour, and native DRC check."""
    return json.dumps(
        validate_with_lceda_json(
            project_path=project_path,
            net_name=net_name,
            rebuild_copper=rebuild_copper,
        ),
        ensure_ascii=False,
        indent=2,
    )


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
        "patched_epcb2": summary.output_epcb2,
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
    return json.dumps(
        diagnose_diff_pair_json(project_path, pos_net, neg_net, freq_ghz, target_zdiff_ohm, stackup_name),
        ensure_ascii=False,
        indent=2,
    )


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
    return json.dumps(
        apply_diff_pair_fix_json(project_path, output_dir, pos_net, neg_net, freq_ghz, target_zdiff_ohm, stackup_name),
        ensure_ascii=False,
        indent=2,
    )


def trace_rf_chain_json(project_path: str, max_hops: int = 6) -> dict[str, Any]:
    """Automatically discover RF signal chains (including anonymous nets like $23N14149) from connectors/ICs."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    return discover_rf_chains(doc, max_hops=max_hops)


@mcp.tool(name="trace_rf_chain")
def mcp_trace_rf_chain(project_path: str, max_hops: int = 6) -> str:
    """Auto-discover RF signal chains (connectors -> matching passives -> RF IC), even when RF nets have anonymous names like $23N14149."""
    return json.dumps(trace_rf_chain_json(project_path, max_hops=max_hops), ensure_ascii=False, indent=2)


def preflight_check_json(project_path: str) -> dict[str, Any]:
    """Run deterministic Pre-Flight Board Bring-Up & Fatal Routing Audit (unrouted nets, decoupling, crystal, boot/USB/UART pins, module antenna keepout)."""
    files = find_epcb2_files(project_path)
    doc = parse_epcb2(files[0])
    return run_preflight_audit(doc).to_dict()


@mcp.tool(name="preflight_check")
def mcp_preflight_check(project_path: str) -> str:
    """Run Pre-Flight Board Bring-Up Audit: unrouted copper nets, power/LDO/decoupling cap distance, crystal layout, boot/EN/USB/UART pin wiring, and module PCB antenna keepout."""
    return json.dumps(preflight_check_json(project_path), ensure_ascii=False, indent=2)


def run_mcp_server(transport: str = "stdio") -> None:
    mcp.run(transport=transport)  # type: ignore[arg-type]


if __name__ == "__main__":
    run_mcp_server("stdio")
