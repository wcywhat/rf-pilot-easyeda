"""Command-line entry point for RF-Pilot for EasyEDA."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.report.html_report import (
    generate_diff_pair_html_report,
    generate_html_report,
    generate_preflight_html_report,
)


def _load_primary_pcb(project_path: str):
    p = Path(project_path)
    target = p.parent if (p.is_file() and p.suffix.lower() == ".eprj3") else p
    files = find_epcb2_files(target)
    return parse_epcb2(files[0])


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rf-pilot", description="RF-Pilot for EasyEDA (.eprj3)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_diag = sub.add_parser("diagnose", help="Run 10-rule deterministic RF diagnosis on .eprj3")
    p_diag.add_argument("project", help="Path to .eprj3 directory or .epcb2 file")
    p_diag.add_argument("--net", default="RF_ANT")
    p_diag.add_argument("--freq-ghz", type=float, default=2.45)
    p_diag.add_argument("--z0", type=float, default=50.0)
    p_diag.add_argument("--stackup", default=None)

    p_fix = sub.add_parser("fix", help="Run RF diagnosis, collision-safe optimization, and HTML report")
    p_fix.add_argument("project", help="Path to .eprj3 directory or .epcb2 file")
    p_fix.add_argument("--net", default="RF_ANT")
    p_fix.add_argument("--freq-ghz", type=float, default=2.45)
    p_fix.add_argument("--z0", type=float, default=50.0)
    p_fix.add_argument("--stackup", default="JLC04161H-7628")
    p_fix.add_argument("--out", required=True, help="Output directory for patched .eprj3 & report.html")
    p_fix.add_argument(
        "--native-drc",
        action="store_true",
        help="Run official lceda-pro format validate + copper repour + native DRC check",
    )

    p_mcp = sub.add_parser("mcp", help="Start RF-Pilot MCP Server (stdio) for Antigravity/Claude/Cursor/EasyEDA Agent")
    p_mcp.add_argument("--transport", default="stdio", choices=["stdio", "sse", "streamable-http"])
    p_mcp.add_argument(
        "--toolset",
        default=None,
        choices=["full", "compact"],
        help="MCP tool surface: 'full' (42 atomic tools) or 'compact' (8 orthogonal facade tools, -84%% tokens for small/medium LLMs)",
    )

    p_agent = sub.add_parser("agent", help="Run autonomous AI Agent with any of 12+ global LLM vendors")
    p_agent.add_argument("prompt", help="Natural-language RF engineering instruction")
    p_agent.add_argument("--vendor", required=True, help="Vendor id (see `rf-pilot vendors`)")
    p_agent.add_argument("--model", default=None, help="Explicit model version override")
    p_agent.add_argument("--base-url", default=None, help="Optional custom OpenAI-compatible base URL")
    p_agent.add_argument("--out", required=True, help="Output directory for trace.jsonl, run_record.json & patched PCB")
    p_agent.add_argument("--max-turns", type=int, default=10)
    p_agent.add_argument(
        "--toolset",
        default=None,
        choices=["full", "compact", "dynamic"],
        help="Agent tool surface: 'full' (42 tools), 'compact' (8 orthogonal facades), or 'dynamic' (0ms BM25 Top-8 + discover_tools)",
    )

    p_diff = sub.add_parser("fix-diff", help="Diagnose & optimize a high-speed differential pair (e.g., USB 90Ω)")
    p_diff.add_argument("project", help="Path to .eprj3 directory or .epcb2 file")
    p_diff.add_argument("--pos", default="USB_DP")
    p_diff.add_argument("--neg", default="USB_DM")
    p_diff.add_argument("--zdiff", type=float, default=90.0)
    p_diff.add_argument("--stackup", default=None)
    p_diff.add_argument("--out", required=True)

    p_verify = sub.add_parser("verify-all", help="Run automated acceptance checks across all 3 core benchmark cases")
    p_verify.add_argument("--cases-dir", default="cases")
    p_verify.add_argument("--out", default="output/verify_all")

    p_trace = sub.add_parser("trace-rf", help="Auto-discover RF signal chains (including anonymous nets) from connectors/ICs")
    p_trace.add_argument("project", help="Path to .eprj3 directory or .epcb2/.epru/.epro2 file")
    p_trace.add_argument("--max-hops", type=int, default=6)

    p_dig = sub.add_parser("digest", help="Extract compact whole-board circuit connectivity & R/L/C value digest")
    p_dig.add_argument("project", help="Path to .eprj3 directory or .epcb2/.epru/.epro2 file")

    p_pre = sub.add_parser("preflight", help="Run deterministic Pre-Flight Board Bring-Up & Fatal Routing Audit")
    p_pre.add_argument("project", help="Path to .eprj3 directory or .epcb2/.epru/.epro2 file")
    p_pre.add_argument(
        "--out",
        default="output/preflight",
        help="Output directory (or .html path) for single-file SVG report.html (pass '' to skip HTML)",
    )
    p_pre.add_argument("--profile", default=None, help="Optional engineer profile name or comma-separated list (e.g. rf,power)")
    p_pre.add_argument("--fast-scan", action="store_true", help="Restrict findings to the active engineer profile's fast-scan categories")
    p_pre.add_argument(
        "--report-output-path",
        default=None,
        help="Optional path/stem to export dual Markdown (.md) and dark-theme HTML (.html) audit reports",
    )

    p_ab = sub.add_parser(
        "audit-board",
        help="Unified single-call board audit (Preflight, SCH<->PCB parity, Review Packet, PDN, Thermal/MCAD, RF) + MD/HTML report export",
    )
    p_ab.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 file or directory")
    p_ab.add_argument("--report-output-path", default=None, help="Optional path/stem to export <stem>.md and <stem>.html")
    p_ab.add_argument("--board", default=None, help="Optional specific board name/slug/UUID inside a multi-board .epro2/.epru archive")
    p_ab.add_argument("--stackup", default=None, help="Optional stackup preset override")
    p_ab.add_argument("--no-pdn", action="store_true", help="Skip PDN impedance analysis")
    p_ab.add_argument("--no-thermal", action="store_true", help="Skip steady-state thermal & 3D MCAD audit")
    p_ab.add_argument("--no-rf", action="store_true", help="Skip RF chain & trace audit")
    p_ab.add_argument("--json", dest="as_json", action="store_true", help="Print full structured JSON payload")

    p_live = sub.add_parser(
        "inspect-live",
        help="Read-only capture & full audit of the active PCB in an open EasyEDA client window",
    )
    p_live.add_argument("--out", default="output/active_easyeda", help="Output directory for snapshot & report.html")
    p_live.add_argument("--session", default=None, help="Optional specific EasyEDA session ID")
    p_live.add_argument("--freq-ghz", type=float, default=2.45)

    p_hl = sub.add_parser(
        "highlight",
        help="Fly camera, select/highlight components or nets, and draw radar marker in the open EasyEDA window",
    )
    p_hl.add_argument("--designators", default="", help="Comma-separated component designators, e.g. U3,C4")
    p_hl.add_argument("--nets", default="", help="Comma-separated net names, e.g. USB-D+,USB-D-")
    p_hl.add_argument("--ids", default="", help="Comma-separated primitive IDs")
    p_hl.add_argument("--location", default="", help="Target x,y coordinates in mil, e.g. 639.1,-142.0")
    p_hl.add_argument("--radius", type=float, default=95.0, help="Radar marker radius in mil")
    p_hl.add_argument("--message", default="", help="Optional toast message inside EasyEDA")
    p_hl.add_argument("--clear", action="store_true", help="Clear existing canvas selection & radar markers")
    p_hl.add_argument("--session", default=None, help="Optional specific EasyEDA session ID")

    sub.add_parser("vendors", help="List all built-in supported global LLM vendors")

    p_bench = sub.add_parser(
        "bench",
        help="Run batch multi-vendor LLM benchmark across Cases 1-3 and generate benchmarks/LEADERBOARD.md",
    )
    p_bench.add_argument(
        "--vendors",
        default="configured",
        help="Comma-separated vendor IDs, 'configured' (default: run all ready keys), or 'none' (render leaderboard only)",
    )
    p_bench.add_argument("--cases-dir", default="cases")
    p_bench.add_argument("--out", default="benchmarks", help="Benchmark output directory (default: benchmarks)")
    p_bench.add_argument("--work-dir", default="output/bench_work", help="Scratch directory for patched PCBs")
    p_bench.add_argument("--model", default=None, help="Optional explicit model override")
    p_bench.add_argument("--base-url", default=None, help="Optional custom OpenAI-compatible base URL")
    p_bench.add_argument("--native-drc", action="store_true", help="Require live lceda-pro native DRC verification")
    p_bench.add_argument("--max-turns", type=int, default=10)
    p_bench.add_argument("--dotenv", default=".env", help="Path to local .env file with vendor API keys")
    p_bench.add_argument("--status", action="store_true", help="Only display API key readiness for all 12 vendors")
    p_bench.add_argument(
        "--toolset",
        default=None,
        choices=["full", "compact", "dynamic"],
        help="Agent tool surface for benchmark runs: 'full' (42 tools), 'compact' (8 facades), or 'dynamic' (0ms BM25 Top-8)",
    )

    p_lcsc = sub.add_parser("search-lcsc", help="Search real LCSC Mall C-number parts via EasyEDA System Library")
    p_lcsc.add_argument("--keyword", default="", help="Free-text keyword (e.g. 'AMS1117', 'X5R')")
    p_lcsc.add_argument("--value", default="", help="Target value (e.g. '10uF', '5.1kΩ', '100nF')")
    p_lcsc.add_argument("--package", default="", help="SMD package filter (e.g. '0402', '0603', '0805')")
    p_lcsc.add_argument("--min-voltage", type=float, default=None, help="Minimum voltage rating in Volts")
    p_lcsc.add_argument("--limit", type=int, default=6)

    p_bfix = sub.add_parser(
        "fix-board",
        help="Run board-wide collision-safe surgery (module antenna keepouts, power widening, HS return vias, ECO.md & board_pins.h)",
    )
    p_bfix.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2")
    p_bfix.add_argument("--out", required=True, help="Output directory for patched PCB, ECO.md, board_pins.h & report.html")
    p_bfix.add_argument("--stackup", default=None, help="Optional stackup preset to persist into LAYER_PHYS")
    p_bfix.add_argument("--power-width", type=float, default=20.0, help="Target widened power trunk width in mil")
    p_bfix.add_argument("--live", action="store_true", help="Also execute repairs directly on the open EasyEDA window")

    p_sbom = sub.add_parser(
        "sync-bom",
        help="3-Way Schematic + PCB + JLCPCB SMT BOM component sync & native EasyEDA ERC + DRC dual sign-off",
    )
    p_sbom.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2")
    p_sbom.add_argument("--out", required=True, help="Output directory for patched project, bom_jlcpcb_smt.csv & ECO.md")
    p_sbom.add_argument(
        "--set",
        action="append",
        default=[],
        help="Explicit replacement item 'DESIGNATOR=LCSC_ID[:VALUE[:VOLTAGE]]', e.g. 'C1=C3038124:10uF:25V' (repeatable)",
    )
    p_sbom.add_argument("--no-auto", action="store_true", help="Disable auto-upgrading parts from preflight findings")
    p_sbom.add_argument("--erc-drc", action="store_true", help="Run official lceda-pro format validate + native ERC + native DRC")
    p_sbom.add_argument("--live", action="store_true", help="Also synchronize Schematic + PCB live in the open EasyEDA window")

    p_ahost = sub.add_parser(
        "archive-host-bench",
        help="Verify & archive authentic MCP Host (e.g. Google Antigravity / Trae / EasyEDA Agent) runs across Cases 1-3 into LEADERBOARD.md",
    )
    p_ahost.add_argument("--vendor", required=True, help="Vendor ID (e.g. google, anthropic, openai, bytedance_doubao)")
    p_ahost.add_argument("--host", required=True, help="Agent Host name (e.g. 'Google Antigravity')")
    p_ahost.add_argument("--model", required=True, help="Model name & version active in the host")
    p_ahost.add_argument("--out", default="benchmarks")

    p_rplan = sub.add_parser(
        "reshape-plan",
        help="Read-only whole-board audit + tiered HITL reshape proposal (reshape_plan.json, reshape_plan.md, report_reshape_plan.html)",
    )
    p_rplan.add_argument(
        "project",
        nargs="?",
        default=None,
        help="Path to .eprj3/.epcb2/.epru/.epro2 project (or 'live' when inspecting active EasyEDA window)",
    )
    p_rplan.add_argument("--live", action="store_true", help="Inspect the active open EasyEDA Pro client window (read-only)")
    p_rplan.add_argument("--goals", nargs="+", action="append", default=None, help="Optional focus goals (e.g. cost_down power_upgrade gpio_remap preflight rf)")
    p_rplan.add_argument("--no-cost-down", action="store_true", help="Exclude Scenario A (JLCPCB Basic Library cost-down)")
    p_rplan.add_argument("--no-power-upgrade", action="store_true", help="Exclude Scenario B (power supply upgrade)")
    p_rplan.add_argument("--no-gpio-remap", action="store_true", help="Exclude Scenario C (safe idle GPIO auto-remap)")
    p_rplan.add_argument("--remap-pin", action="append", default=[], help="Explicit GPIO remap request 'MCU:PIN_OR_GPIO[:REASON]' or JSON dict (repeatable)")
    p_rplan.add_argument("--new-net", nargs="+", action="append", default=None, help="New peripheral signal net(s) needing safe idle GPIO assignment")
    p_rplan.add_argument("--allow-uart0", action="store_true", help="Allow UART0 pins (GPIO43/44 on ESP32-S3) as remap candidates")
    p_rplan.add_argument("--live-lcsc", action="store_true", help="Enable live EasyEDA System Library lookup in addition to offline catalog")
    p_rplan.add_argument("--session-id", default=None, help="Explicit EasyEDA live session ID")
    p_rplan.add_argument("--target-mcu", default=None, help="Target MCU datasheet path (.pdf/.md/.json) or built-in MPN for MCU swap evaluation")
    p_rplan.add_argument("--current-mcu", default=None, help="Optional current MCU datasheet path or built-in MPN")
    p_rplan.add_argument("--mcu-des", default="", help="Optional target MCU designator (e.g. U1)")
    p_rplan.add_argument("--out", default="output/reshape_plan", help="Output directory for proposal artifacts")

    p_ing = sub.add_parser(
        "ingest-datasheet",
        help="Parse local MCU datasheet (.pdf/.md/.txt/.json), built-in MPN, or auto-fetch symbol pinout + official LCSC PDF via live EasyEDA",
    )
    p_ing.add_argument("source", nargs="?", default=None, help="Path to local datasheet, part number (e.g. STM32F407VET6), or LCSC C-number (e.g. C28730)")
    p_ing.add_argument("--source", dest="source_opt", default=None, help="Alternative flag for datasheet path, MPN, or LCSC C-number")
    p_ing.add_argument("--prefer-live-lcsc", action="store_true", help="Force fetching live symbol pinout & official PDF from EasyEDA LCSC Library even if part is in built-in catalog")
    p_ing.add_argument("--no-live-lcsc", action="store_true", help="Disable live EasyEDA LCSC Library fetch (offline local/builtin only)")
    p_ing.add_argument("--no-pdf", action="store_true", help="Fetch EasyEDA System Library metadata + symbol pins only without downloading official PDF")
    p_ing.add_argument("--session-id", default=None, help="Explicit EasyEDA live session ID")
    p_ing.add_argument("--json-out", default=None, help="Optional output path to save extracted McuDatasheetProfile JSON")

    p_mswap = sub.add_parser(
        "mcu-swap",
        help="Evaluate MCU swap physics (L_crit, dB insertion loss, 5V non-FT, VCAP, package boundary) & export board_pins_draft.h",
    )
    p_mswap.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")
    p_mswap.add_argument("--target", required=True, help="Target MCU datasheet path (.pdf/.md/.json) or built-in MPN")
    p_mswap.add_argument("--current", default=None, help="Optional current MCU datasheet path or built-in MPN")
    p_mswap.add_argument("--mcu-des", default="", help="Optional target MCU designator (e.g. U1)")
    p_mswap.add_argument("--stackup", default=None, help="Optional stackup preset name override")
    p_mswap.add_argument("--min-clearance", type=float, default=6.5, help="Minimum copper clearance in mil (default: 6.5)")
    p_mswap.add_argument("--json-out", default=None, help="Optional output path for MCU swap JSON report")
    p_mswap.add_argument("--header-out", default=None, help="Optional output path for board_pins_draft.h")

    p_rapply = sub.add_parser(
        "reshape-apply",
        help="Confirmation-gated whole-board reshape execution across SCH + PCB + BOM (requires --confirm or interactive y/yes)",
    )
    p_rapply.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")
    p_rapply.add_argument("--plan", default=None, help="Path to reshape_plan.json generated by reshape-plan")
    p_rapply.add_argument("--approve", nargs="+", action="append", default=None, help="Comma/space-separated item IDs to execute (e.g. RSH-001,RSH-002)")
    p_rapply.add_argument("--reject", nargs="+", action="append", default=None, help="Comma/space-separated item IDs to skip")
    p_rapply.add_argument("--set", action="append", default=[], help="Override adjustable field: 'ITEM_ID.field=value' (repeatable)")
    p_rapply.add_argument("--confirm", action="store_true", help="Explicit confirmation flag required to mutate project or live canvas")
    p_rapply.add_argument("--expected-plan-hash", default=None, help="Optional plan_hash guard against stale proposals")
    p_rapply.add_argument("--erc-drc", action="store_true", help="Run official lceda-pro format validate + native ERC + native DRC")
    p_rapply.add_argument("--live", action="store_true", help="Also synchronize changes into the matching live EasyEDA Pro session")
    p_rapply.add_argument("--session-id", default=None, help="Explicit EasyEDA live session ID")
    p_rapply.add_argument("--allow-session-mismatch", action="store_true", help="Allow applying even if live session differs from plan")
    p_rapply.add_argument("--firmware", default=None, help="Optional firmware file (.ioc / .dts / .dtsi / pins.h) to auto-generate git-apply pinmux_diff.patch after GPIO remaps (never mutates original)")
    p_rapply.add_argument("--out", default="output/reshape_applied", help="Output directory for patched_project, ECO.md, bom_jlcpcb_smt.csv & report")

    p_lroute = sub.add_parser(
        "layout-route",
        help="Constraint-aware PCB component relocation + custom physics-aware 45° multi-layer A* Steiner router",
    )
    p_lroute.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru project")
    p_lroute.add_argument("--move", action="append", default=[], help="Explicit component move 'DES:X:Y[:ANGLE]' (repeatable)")
    p_lroute.add_argument("--pull-near", action="append", default=[], help="Constraint-guided move 'DES:ANCHOR[:NET][:DIST_MIL]' (repeatable)")
    p_lroute.add_argument("--nets", default="", help="Comma-separated extra nets to strip and re-route (e.g. SPI_CS,+12V,3V3)")
    p_lroute.add_argument("--lock", default="", help="Comma-separated locked component designators")
    p_lroute.add_argument("--grid", type=float, default=None, help="Optional A* grid resolution in mil (default: adaptive)")
    p_lroute.add_argument("--min-clearance", type=float, default=7.0, help="Minimum copper clearance in mil (default: 7.0)")
    p_lroute.add_argument("--no-ripup", action="store_true", help="Disable Rip-up & Reroute")
    p_lroute.add_argument("--no-congestion-push", action="store_true", help="Disable automatic passive congestion push")
    p_lroute.add_argument("--no-return-vias", action="store_true", help="Disable companion GND return-path vias on HS layer transitions")
    p_lroute.add_argument("--confirm", action="store_true", help="Confirm and write patched project/report (without --confirm runs pure dry-run preview)")
    p_lroute.add_argument("--native-drc", action="store_true", help="Run official lceda-pro format validate + headless repour + native DRC")
    p_lroute.add_argument("--live", action="store_true", help="Also apply moves & routed tracks/vias live to the active EasyEDA window")
    p_lroute.add_argument("--session-id", default=None, help="Explicit EasyEDA live session ID")
    p_lroute.add_argument("--save-live", action="store_true", help="Save the active EasyEDA document after live update")
    p_lroute.add_argument("--out", default="output/layout_route", help="Output directory for routed_project, report_layout_route.html & ECO.md")

    p_umcu = sub.add_parser(
        "upgrade-mcu",
        help="Reusable cross-package / cross-architecture MCU upgrade (rebuild Schematic + 4-layer PCB + 45° A* routing + native ERC/DRC)",
    )
    p_umcu.add_argument("project", help="Path to source .eprj3 / .epru / .epcb2 project (never mutated)")
    p_umcu.add_argument("--target", required=True, help="Target MCU part number or LCSC ID (e.g. ESP32-S3-WROOM-1-N16R8)")
    p_umcu.add_argument("--mcu-des", default="", help="Optional source MCU designator (auto-detected if omitted)")
    p_umcu.add_argument("--no-expand", action="store_true", help="Disallow automatic board outline expansion")
    p_umcu.add_argument("--stackup", default="JLC04161H-3313", help="Target 4-layer stackup preset (default: JLC04161H-3313)")
    p_umcu.add_argument("--preserve-islands", default="auto", choices=["auto", "true", "false"], help="Preserve custom source peripheral islands and internal traces (default: auto)")
    p_umcu.add_argument("--requirements-json", default="", help="Optional JSON string of engineer_requirements (e.g. '{\"upgrade_to_4layer\": true}')")
    p_umcu.add_argument("--confirm", action="store_true", help="Confirm execution (without --confirm runs read-only plan preview)")
    p_umcu.add_argument("--no-erc-drc", action="store_true", help="Skip official lceda-pro ERC/DRC validation")
    p_umcu.add_argument("--out", default="output/mcu_cross_upgrade", help="Output directory for upgraded .eprj3, BOM, board_pins.h, ECO.md & HTML report")

    p_pswap = sub.add_parser(
        "power-swap",
        help="Bidirectional LDO <-> Buck/Boost DCDC power topology advisor and sub-circuit replacement",
    )
    p_pswap.add_argument("project", help="Path to source .eprj3 / .epru / .epcb2 project")
    p_pswap.add_argument("--regulator", default="", help="Optional source regulator designator (auto-detected if omitted)")
    p_pswap.add_argument("--target", default="", help="Optional target regulator part/LCSC ID (auto-recommended if omitted)")
    p_pswap.add_argument("--vin", type=float, default=None, help="Override input voltage Vin (V)")
    p_pswap.add_argument("--vout", type=float, default=None, help="Override target output voltage Vout (V)")
    p_pswap.add_argument("--load-ma", type=float, default=None, help="Expected load current in mA (default: 500)")
    p_pswap.add_argument("--low-noise", action="store_true", help="Indicate low-noise analog/RF load (favors LDO)")
    p_pswap.add_argument("--vref", type=float, default=None, help="Explicit feedback Vref (V) for unknown adjustable DCDC")
    p_pswap.add_argument("--live-lcsc", action="store_true", help="Allow live EasyEDA System Library + PDF lookup")
    p_pswap.add_argument("--confirm", action="store_true", help="Confirm execution (without --confirm runs read-only preview)")
    p_pswap.add_argument("--no-erc-drc", action="store_true", help="Skip official lceda-pro format/DRC validation")
    p_pswap.add_argument("--out", default="output/power_topology_swap", help="Output directory")

    p_ifexp = sub.add_parser(
        "expand-interface",
        help="Inline ESD/TVS protection, RS485/CAN bus expansion (120Ω coupled diff pair), and approved surgeries",
    )
    p_ifexp.add_argument("project", help="Path to source .eprj3 / .epru / .epcb2 project")
    p_ifexp.add_argument("--actions-json", default="", help="JSON list of action dicts (if omitted, auto-plans from board audit)")
    p_ifexp.add_argument("--esd-nets", default="", help="Shortcut: comma-separated nets for inline ESD/TVS (e.g. USB_DP,USB_DM)")
    p_ifexp.add_argument("--tvs-part", default="USBLC6-2SC6", help="ESD/TVS part number (default: USBLC6-2SC6)")
    p_ifexp.add_argument("--bus", default="", choices=("", "CAN", "RS485"), help="Shortcut: add standard CAN or RS485 bus transceiver")
    p_ifexp.add_argument("--fb-to-0r", default="", help="Shortcut: replace split-ground ferrite bead designator with 0R jumper")
    p_ifexp.add_argument("--confirm", action="store_true", help="Confirm execution (without --confirm runs read-only preview)")
    p_ifexp.add_argument("--no-erc-drc", action="store_true", help="Skip official lceda-pro format/DRC validation")
    p_ifexp.add_argument("--out", default="output/interface_expansion", help="Output directory")

    p_up4 = sub.add_parser(
        "upgrade-4layer",
        help="Upgrade 2-layer PCB to 4-layer stackup (L15 GND + L17 PWR + JLC04161H-3313 + 50Ω slimming + native DRC)",
    )
    p_up4.add_argument("project", help="Path to source 2-layer .eprj3 / .epru / .epcb2 project")
    p_up4.add_argument("--stackup", default="JLC04161H-3313", help="Target 4-layer stackup preset (default: JLC04161H-3313)")
    p_up4.add_argument("--inner-pwr-net", default="", help="Optional power net name for L17 plane (auto-detected if omitted)")
    p_up4.add_argument("--keep-outer-gnd", action="store_true", help="Do not strip redundant outer-layer GND traces")
    p_up4.add_argument("--no-retune-widths", action="store_true", help="Do not slim RF/diff trace widths to 4-layer targets")
    p_up4.add_argument("--no-edge-vias", action="store_true", help="Do not add perimeter SUTURE GND shielding vias")
    p_up4.add_argument("--confirm", action="store_true", help="Confirm execution (without --confirm runs read-only preview)")
    p_up4.add_argument("--no-erc-drc", action="store_true", help="Skip official lceda-pro format/DRC validation")
    p_up4.add_argument("--out", default="output/upgrade_2l_to_4l", help="Output directory")

    p_mfg = sub.add_parser(
        "export-mfg",
        help="Export DRC-gated JLCPCB manufacturing pack (Gerber ZIP + BOM + CPL + fab notes, optional 3D STEP)",
    )
    p_mfg.add_argument("project", help="Path to source .eprj3 / .epcb2 project")
    p_mfg.add_argument("--force", action="store_true", help="Export even when the pre-fab safety gate blocks")
    p_mfg.add_argument("--offline", action="store_true", help="Skip lceda-pro (BOM + CPL + fab notes only, no Gerber)")
    p_mfg.add_argument("--step", action="store_true", help="Also export the 3D STEP model")
    p_mfg.add_argument("--out", default="output/manufacturing_pack", help="Output directory")

    p_abp = sub.add_parser(
        "audit-bus-pmic",
        help="Audit 6-8+ layer high-speed bus timing (ps ToF, dual-ref splits, via stubs) and PMIC/BGA power tree & decoupling",
    )
    p_abp.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru project")
    p_abp.add_argument("--rail-current", action="append", default=[], help="Override rail current 'NET=AMPS' (repeatable)")
    p_abp.add_argument("--max-skew", action="append", default=[], help="Override bus group skew budget 'GROUP=PS' (repeatable)")

    p_tbus = sub.add_parser(
        "tune-bus",
        help="Core-locked picosecond-domain 45° serpentine delay tuning for high-speed bus groups",
    )
    p_tbus.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru project")
    p_tbus.add_argument("--group", default="", help="Bus group name (auto-selects worst failing group if omitted)")
    p_tbus.add_argument("--nets", default="", help="Comma-separated explicit target nets (>= 2 nets)")
    p_tbus.add_argument("--max-skew-ps", type=float, default=None, help="Target max skew budget in picoseconds")
    p_tbus.add_argument("--min-clearance", type=float, default=5.0, help="Minimum copper clearance in mil (default: 5.0)")
    p_tbus.add_argument("--no-lock-core", action="store_true", help="Disable automatic BGA/DDR/PMIC core-zone locking")
    p_tbus.add_argument("--roi", default="", help="Optional ROI bounding box 'X0,Y0,X1,Y1' in mil")
    p_tbus.add_argument("--out", default="", help="Output directory for tuned project, report_bus_tune.html & ECO.md")
    p_tbus.add_argument("--confirm", action="store_true", help="Confirm execution (without --confirm runs read-only preview)")
    p_tbus.add_argument("--erc-drc", action="store_true", help="Run official lceda-pro format validate + native DRC")

    p_vr = sub.add_parser(
        "visual-review",
        help="Multimodal human-eye visual board review (high-res Schematic & PCB PNG export + 1-pass aesthetic refinement)",
    )
    p_vr.add_argument("project", help="Path to .eprj3 / .epcb2 / .esch2 project")
    p_vr.add_argument("--out", default="output/visual_review", help="Output directory for PNGs & report_visual_review.html")
    p_vr.add_argument("--audit-only", action="store_true", help="Inspect and export PNGs without proposing refinement")
    p_vr.add_argument("--confirm", action="store_true", help="Confirm 1-pass aesthetic auto-refinement into refined_project")
    p_vr.add_argument("--vision-provider", default="auto", help="Vision LLM provider ('auto', 'gemini', 'openai', or 'none')")
    p_vr.add_argument("--max-silk-drift", type=float, default=115.0, help="Maximum allowed PCB silkscreen drift in mil (default: 115.0)")

    p_diff = sub.add_parser(
        "diff",
        help="Compare two EasyEDA project revisions (V1 vs V2) across BOM/cost, pins, copper/ps-timing, and 86-rule preflight",
    )
    p_diff.add_argument("old_project", help="Path to baseline V1 .eprj3 / .epcb2 / .epru / .epro2 project")
    p_diff.add_argument("new_project", help="Path to revised V2 .eprj3 / .epcb2 / .epru / .epro2 project")
    p_diff.add_argument("--out", default="output/project_diff", help="Output directory for JSON, Markdown, HTML & PNG diff")
    p_diff.add_argument("--no-preflight", action="store_true", help="Skip 86-rule preflight risk convergence diff")
    p_diff.add_argument("--no-bus-timing", action="store_true", help="Skip high-speed bus picosecond timing diff")

    p_pull = sub.add_parser(
        "pull-project",
        help="List or pull an EasyEDA project by name/UUID from the open desktop workspace into an isolated local folder",
    )
    p_pull.add_argument("query", nargs="?", default="", help="Project name or UUID (omit or pass --list to enumerate workspace)")
    p_pull.add_argument("--list", dest="list_only", action="store_true", help="List all enumerated workspace projects without pulling")
    p_pull.add_argument("--out", default="output/pulled_workspace_project", help="Output directory for pulled project")
    p_pull.add_argument("--session-id", default=None, help="Optional target EasyEDA GUI session ID")

    p_init = sub.add_parser(
        "init",
        help="Run RF-Pilot environment doctor and emit ready-to-paste MCP host configs (Antigravity, Claude Code, Cursor, Trae)",
    )
    p_init.add_argument("--host", default="all", help="Target MCP host ('all', 'antigravity', 'claude_code', 'cursor', 'trae')")
    p_init.add_argument("--write", default=None, help="Optional config file path to write/merge non-destructively")

    p_falt = sub.add_parser(
        "find-alt",
        help="Find verified domestic / JLCPCB Basic alternative parts, E24 retunes, and BOM MLCC DC-bias & supply-chain risks",
    )
    p_falt.add_argument("part", nargs="?", default="", help="Part MPN or LCSC C-number (e.g. TPS54302DDCR, C8598, 10uF 0402)")
    p_falt.add_argument("--project", default="", help="Optional .eprj3 / .epcb2 project path for board Vin/Vout & BOM risk audit")
    p_falt.add_argument("--designator", default="", help="Optional component designator in --project (e.g. U2, C5)")
    p_falt.add_argument("--no-domestic", action="store_true", help="Do not prioritize domestic Chinese manufacturers")
    p_falt.add_argument("--no-basic", action="store_true", help="Do not prioritize JLCPCB Basic Parts")
    p_falt.add_argument("--pin-to-pin-only", action="store_true", help="Exclude non-pin-to-pin redesign candidates")
    p_falt.add_argument("--qty", type=int, default=5, help="Batch board quantity for total cost impact (default: 5)")
    p_falt.add_argument("--live-lcsc", action="store_true", help="Allow live EasyEDA System Library enrichment")

    p_tmcad = sub.add_parser(
        "thermal-mcad",
        help="Audit steady-state IC junction temperature T_J, mechanical anchor locks, 3D Z-height, and plug-in overhang collisions",
    )
    p_tmcad.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")
    p_tmcad.add_argument("--ambient", type=float, default=25.0, help="Ambient temperature in Celsius (default: 25.0)")
    p_tmcad.add_argument("--tj-max", type=float, default=125.0, help="Critical junction temperature limit in Celsius (default: 125.0)")
    p_tmcad.add_argument("--tj-warn", type=float, default=100.0, help="Warning junction temperature threshold in Celsius (default: 100.0)")
    p_tmcad.add_argument("--rail-load", action="append", default=[], help="Override rail average load current 'NET=MA' (repeatable)")
    p_tmcad.add_argument("--anchors", default="", help="Comma-separated explicit locked mechanical anchor designators")
    p_tmcad.add_argument("--no-ui-controls", action="store_true", help="Do not treat buttons/switches as locked mechanical anchors")
    p_tmcad.add_argument("--max-top-z", type=float, default=None, help="Maximum allowed top-side component height in mm")
    p_tmcad.add_argument("--max-bottom-z", type=float, default=None, help="Maximum allowed bottom-side component height in mm")
    p_tmcad.add_argument("--forbid-overhang", action="store_true", help="Forbid daughterboard/OLED overhang beyond board outline")
    p_tmcad.add_argument("--out", default="", help="Optional output directory for report_thermal_mcad.html & thermal_mcad_overview.png")

    p_sfw = sub.add_parser(
        "sync-fw",
        help="Validate and bidirectionally synchronize STM32 .ioc, Linux/Zephyr .dts/.dtsi, or C pins.h with git apply patch output",
    )
    p_sfw.add_argument("firmware", help="Path to firmware pinmux file (.ioc, .dts, .dtsi, pins.h)")
    p_sfw.add_argument("--project", default="", help="Optional EasyEDA .eprj3 / .epcb2 project path to sync PCB pins from")
    p_sfw.add_argument("--before-project", default="", help="Optional baseline EasyEDA project path before pin remap")
    p_sfw.add_argument("--migrate", action="append", default=[], help="Explicit pin migration 'SIGNAL:NEW_PIN' or 'OLD_PIN->NEW_PIN' (repeatable)")
    p_sfw.add_argument("--migrations-json", default="", help="Optional JSON list of pin migration dicts")
    p_sfw.add_argument("--target-mcu", default="", help="Optional target MCU override (e.g. STM32F405RGT6, ESP32-S3, RK3566)")
    p_sfw.add_argument("--out", default="", help="Optional output directory for pinmux_diff.patch, board_pins.h & markdown report")
    p_sfw.add_argument("--apply-in-place", action="store_true", help="Apply validated patch in-place to the firmware source file")

    p_pdn = sub.add_parser(
        "pdn-analyze",
        help="Solve 10 kHz - 500 MHz frequency-domain PDN target impedance |Z_PDN(f)|, locate anti-resonance spikes, and render charts",
    )
    p_pdn.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")
    p_pdn.add_argument("--net", default="", help="Optional specific power rail net name (analyzes all power rails if omitted)")
    p_pdn.add_argument("--vdd", type=float, default=None, help="Optional supply voltage override in Volts")
    p_pdn.add_argument("--transient-a", type=float, default=None, help="Optional transient step current Delta_I in Amps")
    p_pdn.add_argument("--ripple-pct", type=float, default=5.0, help="Allowed voltage ripple tolerance percentage (default: 5.0)")
    p_pdn.add_argument("--f-min-hz", type=float, default=10000.0, help="Sweep start frequency in Hz (default: 10000)")
    p_pdn.add_argument("--f-max-hz", type=float, default=500000000.0, help="Sweep end frequency in Hz (default: 500000000)")
    p_pdn.add_argument("--points", type=int, default=400, help="Number of log-spaced frequency points (default: 400)")
    p_pdn.add_argument("--no-dc-bias", action="store_true", help="Disable Class-II MLCC DC-bias capacitance derating")
    p_pdn.add_argument("--out", default="", help="Optional output directory for report_pdn_impedance.html & pdn_impedance_curve.png")

    p_insp = sub.add_parser("inspect", help="Inspect nets, components, copper layers, and stackup status of an EasyEDA project")
    p_insp.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")

    sub.add_parser("list-stackups", help="List built-in verified JLCPCB and Rogers stackups and dielectric materials")

    p_imp = sub.add_parser(
        "calc-impedance",
        help="Calculate PCB transmission-line impedance/width/loss (microstrip/cpwg/cpw/stripline/coupled)",
    )
    p_imp.add_argument(
        "--mode",
        default="cpwg",
        choices=["microstrip", "cpwg", "cpw", "stripline", "coupled_microstrip", "coupled_stripline"],
    )
    p_imp.add_argument("--z0", type=float, default=50.0, help="Target single-ended impedance in Ohms (default: 50.0)")
    p_imp.add_argument("--stackup", default="JLC04161H-7628", help="Stackup preset name (default: JLC04161H-7628)")
    p_imp.add_argument("--freq-ghz", type=float, default=2.45, help="Operating frequency in GHz (default: 2.45)")
    p_imp.add_argument("--gap-mil", type=float, default=8.0, help="Coplanar ground gap in mil for cpwg/cpw (default: 8.0)")
    p_imp.add_argument("--width-mil", type=float, default=None, help="Trace width in mil (for coupled differential modes)")
    p_imp.add_argument("--spacing-mil", type=float, default=6.0, help="Edge-to-edge pair spacing in mil (default: 6.0)")

    p_ddiff = sub.add_parser("diagnose-diff", help="Diagnose high-speed differential pair (USB 90Ω / HDMI 100Ω) without mutating disk")
    p_ddiff.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")
    p_ddiff.add_argument("--pos", default="USB_DP", help="Positive net name (default: USB_DP)")
    p_ddiff.add_argument("--neg", default="USB_DM", help="Negative net name (default: USB_DM)")
    p_ddiff.add_argument("--freq-ghz", type=float, default=0.48, help="Frequency in GHz (default: 0.48)")
    p_ddiff.add_argument("--zdiff", type=float, default=90.0, help="Target differential impedance in Ohms (default: 90.0)")
    p_ddiff.add_argument("--stackup", default=None, help="Optional stackup preset override")

    p_vl = sub.add_parser(
        "validate-lceda",
        help="Run official EasyEDA Pro (lceda-pro) format validate, headless copper repour, and native DRC/ERC",
    )
    p_vl.add_argument("project", help="Path to .eprj3 / .epcb2 / .epru / .epro2 project")
    p_vl.add_argument("--net", default="RF_ANT", help="Primary RF/high-speed net name (default: RF_ANT)")
    p_vl.add_argument("--no-rebuild", action="store_true", help="Skip headless copper repour before native DRC")
    p_vl.add_argument("--erc", action="store_true", help="Also run official native Schematic ERC check")

    p_show = sub.add_parser(
        "showcase",
        help="Generate an offline zero-build interactive HTML5+SVG+CSS+JS judge showcase across bundled benchmark cases",
    )
    p_show.add_argument("--cases-dir", default="cases", help="Path to benchmark cases directory (default: cases)")
    p_show.add_argument("--out", default="output/showcase", help="Output directory for showcase_index.html and visual assets")

    p_pit = sub.add_parser(
        "pitfalls",
        help="Manage evolvable hardware pitfall memory (YAML + BM25 search + audit) and infinite custom engineer profiles",
    )
    p_pit.add_argument(
        "action",
        choices=[
            "list", "search", "add", "disable", "enable", "audit",
            "list_profiles", "resolve_profile", "save_profile", "delete_profile",
        ],
        help="Pitfall memory / profile action",
    )
    p_pit.add_argument("--query", default="", help="Search query for BM25 pitfall retrieval")
    p_pit.add_argument("--id", dest="pitfall_id", default="", help="Pitfall ID for disable/enable")
    p_pit.add_argument("--project", default="", help="Optional project path for local YAML store or board audit")
    p_pit.add_argument("--profile", default=None, help="Engineer profile name or comma-separated list")
    p_pit.add_argument("--profile-name", default="", help="Target profile name for delete_profile/resolve_profile")
    p_pit.add_argument("--data-json", default="", help="JSON payload for add (pitfall_data) or save_profile (profile_data)")
    p_pit.add_argument("--scope", default="project", choices=["project", "user"], help="Storage scope (project or user)")
    p_pit.add_argument("--category", default="", help="Optional category filter")
    p_pit.add_argument("--tag", default="", help="Optional tag filter")
    p_pit.add_argument("--top-k", type=int, default=5, help="Max BM25 search hits (default: 5)")
    p_pit.add_argument("--fast-scan", action="store_true", help="Restrict audit to profile fast-scan categories")

    p_dlab = sub.add_parser(
        "diagnose-lab",
        help="Attribute lab symptoms, VNA .s1p/.s2p, oscilloscope CSV, or waveform PNG to PCB nets & ECO proposals",
    )
    p_dlab.add_argument("--project", default="", help="Optional EasyEDA .eprj3/.epcb2/.epru project path")
    p_dlab.add_argument("--symptom", default="", help="Natural-language bench symptom description")
    p_dlab.add_argument("--touchstone", default="", help="Path to VNA Touchstone .s1p / .s2p file")
    p_dlab.add_argument("--scope-csv", default="", help="Path to oscilloscope CSV waveform export")
    p_dlab.add_argument("--waveform-image", default="", help="Path to oscilloscope/VNA screenshot PNG/JPG")
    p_dlab.add_argument("--target-freq-ghz", type=float, default=None, help="Target RF center frequency in GHz")
    p_dlab.add_argument("--volts-per-div", type=float, default=None, help="Optional oscilloscope vertical scale (V/div)")
    p_dlab.add_argument("--time-per-div", type=float, default=None, help="Optional oscilloscope horizontal scale (s/div)")
    p_dlab.add_argument("--freq-start-ghz", type=float, default=None, help="Optional VNA plot start frequency (GHz)")
    p_dlab.add_argument("--freq-stop-ghz", type=float, default=None, help="Optional VNA plot stop frequency (GHz)")
    p_dlab.add_argument("--out", default="", help="Optional output directory for lab_diagnostics_report.json")

    p_bode = sub.add_parser(
        "sim-bode",
        help="Simulate RC/LC/RLC filter & active op-amp Bode magnitude/phase curves (Before vs After) + optional SPICE .cir",
    )
    p_bode.add_argument("--project", default="", help="Optional EasyEDA .eprj3/.epcb2/.epru project path")
    p_bode.add_argument("--netlist-json", default="", help="Optional JSON list of explicit circuit elements")
    p_bode.add_argument("--input-net", default="", help="Optional explicit input net name")
    p_bode.add_argument("--output-net", default="", help="Optional explicit output net name")
    p_bode.add_argument("--override", action="append", default=[], help="Value override 'REF=VALUE' e.g. 'R3=2k' (repeatable)")
    p_bode.add_argument("--f-start-hz", type=float, default=None, help="Sweep start frequency in Hz")
    p_bode.add_argument("--f-stop-hz", type=float, default=None, help="Sweep stop frequency in Hz")
    p_bode.add_argument("--points", type=int, default=301, help="Number of log-spaced points (default: 301)")
    p_bode.add_argument("--use-spice", default="auto", choices=["auto", "true", "false"], help="SPICE bridge mode (default: auto)")
    p_bode.add_argument("--out", default="", help="Optional output directory for bode_plot.png/.svg/.html & circuit.cir")

    p_dfm = sub.add_parser(
        "fix-dfm-thermal",
        help="HITL confirmation-gated RF antipad cutout, thermal via array, SMD thermal relief & polarity silkscreen fixer",
    )
    p_dfm.add_argument("project", help="Path to EasyEDA .eprj3/.epcb2/.epru project")
    p_dfm.add_argument("--actions", default="", help="Comma-separated actions (antipad,thermal_vias,thermal_relief,polarity_silkscreen,unused_opamp_follower)")
    p_dfm.add_argument("--targets", default="", help="Comma-separated target designators (e.g. U2,RF1)")
    p_dfm.add_argument("--via-pitch", type=float, default=45.0, help="Thermal via grid pitch in mil (default: 45.0)")
    p_dfm.add_argument("--antipad-clearance", type=float, default=12.0, help="Antipad cutout clearance in mil (default: 12.0)")
    p_dfm.add_argument("--out", default="", help="Output directory for patched project & report_dfm_thermal_fix.html")
    p_dfm.add_argument("--confirm", action="store_true", help="Confirm execution (omit for read-only HITL preview)")
    p_dfm.add_argument("--no-self-heal", action="store_true", help="Skip post-edit unified self-heal gate")
    p_dfm.add_argument("--erc-drc", action="store_true", help="Run official lceda-pro format validate + native DRC")

    args = parser.parse_args(argv)

    if args.cmd == "diagnose":
        doc = _load_primary_pcb(args.project)
        rep = analyze_rf_pcb(
            doc,
            net_name=args.net,
            freq_ghz=args.freq_ghz,
            target_z0_ohm=args.z0,
            stackup_name=args.stackup,
        )
        print(json.dumps(rep.to_dict(), indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "fix":
        before_doc = _load_primary_pcb(args.project)
        out_dir = Path(args.out)
        proj_out = out_dir / "patched_project"
        summary = apply_rf_optimization(
            before_doc,
            output_project_dir=proj_out,
            net_name=args.net,
            freq_ghz=args.freq_ghz,
            target_z0_ohm=args.z0,
            stackup_name=args.stackup,
        )
        after_doc = parse_epcb2(summary.output_epcb2)
        report_html = generate_html_report(before_doc, after_doc, summary, out_dir / "report.html")
        (out_dir / "summary.json").write_text(
            json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"Patched .epcb2 : {summary.output_epcb2}")
        print(f"Visual report  : {report_html}")
        print(
            f"Before -> After: Z0={summary.before.avg_z0_ohm:.1f}Ω -> {summary.after.avg_z0_ohm:.1f}Ω | "
            f"Corners={summary.before.sharp_corner_count} -> {summary.after.sharp_corner_count} | "
            f"ViaCov={summary.before.stitching_coverage_pct:.1f}% -> {summary.after.stitching_coverage_pct:.1f}% | "
            f"Keepout={summary.before.has_antenna_keepout} -> {summary.after.has_antenna_keepout} | "
            f"OfflineDRC={'PASS' if summary.offline_drc.passed else 'FAIL'} | "
            f"Score={summary.before.health_score} -> {summary.after.health_score}"
        )
        if args.native_drc:
            from rf_pilot.eda.lceda_cli import LcedaCli

            cli = LcedaCli()
            fv = cli.format_validate(summary.output_epcb2)
            print(f"Official format validate: errors={fv.error_count}, warnings={fv.warning_count}, info={fv.info_count}")
            eprj3_files = sorted(proj_out.glob("*.eprj3"))
            if eprj3_files:
                ndrc = cli.run_native_drc(
                    eprj3_files[0],
                    rf_net=args.net,
                    headless=True,
                    rebuild_copper=True,
                    save_after_rebuild=True,
                )
                print(f"Official live repour + DRC: {ndrc.summary}")
                return 0 if (summary.offline_drc.passed and ndrc.clearance_error_count == 0) else 1
        return 0 if summary.offline_drc.passed else 1

    if args.cmd == "mcp":
        from rf_pilot.mcp_server import run_mcp_server

        run_mcp_server(transport=args.transport, toolset=args.toolset)
        return 0

    if args.cmd == "fix-diff":
        from rf_pilot.engine.diff_pair import apply_diff_pair_optimization

        doc = _load_primary_pcb(args.project)
        out_dir = Path(args.out)
        summary = apply_diff_pair_optimization(
            doc,
            output_project_dir=out_dir / "patched_project",
            pos_net=args.pos,
            neg_net=args.neg,
            target_zdiff_ohm=args.zdiff,
            stackup_name=args.stackup,
        )
        after_doc = parse_epcb2(summary.output_epcb2)
        report_html = generate_diff_pair_html_report(doc, after_doc, summary, out_dir / "report.html")
        (out_dir / "summary.json").write_text(
            json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(f"Patched .epcb2 : {summary.output_epcb2}")
        print(f"Visual report  : {report_html}")
        print(
            f"DiffPair ({args.pos}/{args.neg}): Zdiff={summary.before.z_diff_ohm:.1f}Ω -> {summary.after.z_diff_ohm:.1f}Ω | "
            f"RetViaMissing={summary.before.missing_return_via_count} -> {summary.after.missing_return_via_count} | "
            f"Skew={summary.after.length_skew_mil:.1f}mil | OfflineDRC={'PASS' if summary.offline_drc.passed else 'FAIL'} | "
            f"Score={summary.before.health_score} -> {summary.after.health_score}"
        )
        return 0 if summary.offline_drc.passed else 1

    if args.cmd == "verify-all":
        from rf_pilot.mcp_server import apply_diff_pair_fix_json, apply_rf_fix_json

        cases_dir = Path(args.cases_dir)
        out_root = Path(args.out)
        out_root.mkdir(parents=True, exist_ok=True)
        verdicts: list[tuple[str, bool, str]] = []

        c1 = apply_rf_fix_json(
            str(cases_dir / "esp32_2g4_4layer"),
            str(out_root / "case1_esp32"),
            net_name="RF_ANT",
            freq_ghz=2.45,
            target_z0_ohm=50.0,
            stackup_name="JLC04161H-7628",
        )
        verdicts.append((
            "Case 1 (ESP32 2.45GHz 4L)",
            c1["acceptance_passed"],
            f"Z0 {c1['before_avg_z0']}->{c1['after_avg_z0']}Ω, Corners {c1['corners_before_after']}, ViaCov {c1['stitching_cov_before_after']}, Score {c1['before_score']}->{c1['after_score']}",
        ))

        c2 = apply_rf_fix_json(
            str(cases_dir / "lora_subg_split_gnd"),
            str(out_root / "case2_lora"),
            net_name="LORA_RF",
            freq_ghz=0.868,
            target_z0_ohm=50.0,
            stackup_name="JLC04161H-7628",
        )
        verdicts.append((
            "Case 2 (LoRa 868MHz Split-GND)",
            c2["acceptance_passed"],
            f"Z0 {c2['before_avg_z0']}->{c2['after_avg_z0']}Ω, Corners {c2['corners_before_after']}, ViaCov {c2['stitching_cov_before_after']}, Score {c2['before_score']}->{c2['after_score']}",
        ))

        c3 = apply_diff_pair_fix_json(
            str(cases_dir / "usb_hs_diff_4layer"),
            str(out_root / "case3_usb_diff"),
            pos_net="USB_DP",
            neg_net="USB_DM",
            freq_ghz=0.48,
            target_zdiff_ohm=90.0,
            stackup_name="JLC04161H-7628",
        )
        verdicts.append((
            "Case 3 (USB 90Ω Diff Pair)",
            c3["acceptance_passed"],
            f"Zdiff {c3['before_zdiff_ohm']}->{c3['after_zdiff_ohm']}Ω, MissingRetVia {c3['missing_return_via_before_after']}, Score {c3['before_score']}->{c3['after_score']}",
        ))

        all_ok = True
        for name, ok, info in verdicts:
            tag = "PASS" if ok else "FAIL"
            print(f"[{tag}] {name}: {info}")
            all_ok = all_ok and ok
        return 0 if all_ok else 1

    if args.cmd == "preflight":
        from rf_pilot.engine.preflight import run_preflight_audit

        doc = _load_primary_pcb(args.project)
        rep = run_preflight_audit(doc, engineer_profile=args.profile, fast_scan=bool(args.fast_scan))
        payload = rep.to_dict()
        if args.out:
            out_p = Path(args.out)
            if out_p.suffix.lower() == ".html":
                html_path = generate_preflight_html_report(doc, rep, out_p)
            else:
                out_p.mkdir(parents=True, exist_ok=True)
                html_path = generate_preflight_html_report(doc, rep, out_p / "report.html")
                (out_p / "preflight.json").write_text(
                    json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
                )
            payload["report_html"] = str(html_path)
        if args.report_output_path:
            from rf_pilot.engine.audit_report_export import export_audit_reports

            payload["report_paths"] = export_audit_reports(payload, args.report_output_path)
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "audit-board":
        from rf_pilot.engine.audit_board import audit_board

        try:
            res_ab = audit_board(
                args.project,
                report_output_path=args.report_output_path,
                stackup_name=args.stackup,
                include_pdn=not args.no_pdn,
                include_thermal=not args.no_thermal,
                include_rf=not args.no_rf,
                compact=True,
                board_name=args.board,
            )
        except (FileNotFoundError, ValueError, OSError) as exc:
            print(json.dumps({"ok": False, "error": str(exc)}, indent=2, ensure_ascii=False))
            return 2
        if args.as_json:
            print(json.dumps(res_ab, indent=2, ensure_ascii=False))
        elif res_ab.get("multi_board"):
            sm = res_ab.get("summary") or {}
            print(f"=== RF-Pilot Multi-Board Audit: {res_ab.get('project_name')} ({res_ab.get('board_count')} boards) ===")
            print(
                f"Overall Verdict: {sm.get('verdict')} | Total Critical: {sm.get('critical_count')} | "
                f"Warning: {sm.get('warning_count')} | Info: {sm.get('info_count')} | "
                f"Total Elapsed: {res_ab.get('elapsed_ms')} ms"
            )
            for b in res_ab.get("boards") or []:
                bsm = b.get("summary") or {}
                brp = b.get("report_paths") or {}
                print(
                    f"  - {b.get('board_display_name'):<16} | {bsm.get('verdict'):<15} | "
                    f"CRIT={bsm.get('critical_count'):<2} WARN={bsm.get('warning_count'):<2} INFO={bsm.get('info_count'):<2} | "
                    f"parity={bsm.get('sch_pcb_parity_status'):<8} | {b.get('elapsed_ms')} ms | "
                    f"html={brp.get('html_path') or '-'}"
                )
            for sb in res_ab.get("skipped_boards") or []:
                print(f"  - [SKIPPED EMPTY] {sb.get('display_name') or sb.get('pcb_title')}")
            rp = res_ab.get("report_paths")
            if isinstance(rp, dict):
                print(f"Summary Markdown: {rp.get('md_path')}")
                print(f"Summary HTML    : {rp.get('html_path')}")
        else:
            sm = res_ab.get("summary") or {}
            print(f"=== RF-Pilot Board Audit: {res_ab.get('project_name')} ===")
            print(
                f"Verdict: {sm.get('verdict')} | Bring-Up Ready: {sm.get('bringup_ready')} | "
                f"Critical: {sm.get('critical_count')} | Warning: {sm.get('warning_count')} | "
                f"Info: {sm.get('info_count')} | Elapsed: {res_ab.get('elapsed_ms')} ms"
            )
            print(
                f"SCH<->PCB: {sm.get('sch_pcb_parity_status')} | PDN Passed: {sm.get('pdn_passed')} "
                f"(Peaks: {sm.get('pdn_peak_count')}) | Thermal Passed: {sm.get('thermal_passed')} "
                f"(Peak T_J: {sm.get('peak_tj_c')} C) | RF Board: {sm.get('is_rf_board')}"
            )
            rp = res_ab.get("report_paths")
            if isinstance(rp, dict):
                print(f"Markdown Report: {rp.get('md_path')}")
                print(f"HTML Report    : {rp.get('html_path')}")
        return 0

    if args.cmd == "inspect-live":
        from rf_pilot.mcp_server import inspect_active_easyeda_json

        res = inspect_active_easyeda_json(
            output_dir=args.out,
            session_id=args.session,
            freq_ghz=args.freq_ghz,
        )
        print(json.dumps(res, indent=2, ensure_ascii=False))
        return 0 if res.get("available") else 1

    if args.cmd == "digest":
        from rf_pilot.engine.circuit_digest import extract_circuit_digest

        doc = _load_primary_pcb(args.project)
        print(json.dumps(extract_circuit_digest(doc), indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "trace-rf":
        from rf_pilot.engine.rf_chain import discover_rf_chains

        doc = _load_primary_pcb(args.project)
        print(json.dumps(discover_rf_chains(doc, max_hops=args.max_hops), indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "vendors":
        from rf_pilot.agent.providers import VENDOR_PRESETS

        for vid, v in VENDOR_PRESETS.items():
            print(f"{vid:<18} | {v.display_name:<38} | env={v.api_key_env:<18} | default={v.default_model}")
        return 0

    if args.cmd == "highlight":
        from rf_pilot.mcp_server import highlight_in_easyeda_json

        loc_list = None
        if args.location.strip():
            parts = [float(x.strip()) for x in args.location.split(",") if x.strip()]
            if len(parts) >= 2:
                loc_list = parts[:2]
        res_hl = highlight_in_easyeda_json(
            designators=args.designators,
            nets=args.nets,
            primitive_ids=args.ids,
            location_mil=loc_list,
            radius_mil=args.radius,
            message=args.message,
            clear_only=args.clear,
            session_id=args.session,
        )
        print(json.dumps(res_hl, indent=2, ensure_ascii=False))
        return 0 if res_hl.get("ok") else 1

    if args.cmd == "agent":
        from rf_pilot.agent.benchmark import load_local_dotenv
        from rf_pilot.agent.orchestrator import run_rf_agent
        from rf_pilot.agent.providers import OpenAICompatProvider

        load_local_dotenv(".env")
        provider = OpenAICompatProvider(
            vendor_id=args.vendor,
            model_name=args.model,
            base_url=args.base_url,
        )
        ts_flag = f" --toolset {args.toolset}" if args.toolset else ""
        cmd_hint = f"rf-pilot agent --vendor {args.vendor} --model {provider.model_name}{ts_flag} --out {args.out} \"{args.prompt}\""
        res = run_rf_agent(
            provider=provider,
            user_prompt=args.prompt,
            output_dir=args.out,
            max_turns=args.max_turns,
            cli_command_hint=cmd_hint,
            tool_mode=args.toolset,
        )
        print(res.final_answer)
        print(
            f"\n[RF-Pilot Agent] vendor={res.vendor_id} model={res.model_version} "
            f"turns={res.turns} tools={res.tool_calls_executed} elapsed={res.elapsed_sec}s "
            f"ACCEPTANCE={'PASS' if res.acceptance_passed else 'FAIL'}"
        )
        print(f"Trace : {res.trace_path}")
        print(f"Record: {res.record_path}")
        return 0 if res.acceptance_passed else 1

    if args.cmd == "bench":
        from rf_pilot.agent.benchmark import (
            inspect_vendor_readiness,
            load_local_dotenv,
            run_multi_vendor_benchmark,
        )

        load_local_dotenv(args.dotenv)
        if args.status:
            rows = inspect_vendor_readiness(probe_ollama=True)
            ready_cnt = sum(1 for r in rows if r["ready"])
            print(f"Vendor Readiness ({ready_cnt}/{len(rows)} ready):")
            for r in rows:
                flag = "READY  " if r["ready"] else "PENDING"
                print(
                    f"  [{flag}] {r['vendor_id']:<18} | {r['display_name']:<38} | "
                    f"model={r['default_model']:<24} | {r['status_note']}"
                )
            return 0

        v_list = [x.strip() for x in args.vendors.split(",") if x.strip()]
        summary = run_multi_vendor_benchmark(
            cases_dir=args.cases_dir,
            bench_dir=args.out,
            work_root=args.work_dir,
            vendors=v_list,
            model_override=args.model,
            base_url_override=args.base_url,
            native_drc=args.native_drc,
            max_turns=args.max_turns,
            dotenv_path=args.dotenv,
            tool_mode=args.toolset,
        )
        print(f"Leaderboard : {summary.leaderboard_path}")
        print(f"Summary JSON: {summary.summary_json_path}")
        print(
            f"Git Commit  : {summary.git_commit} | "
            f"Executed Vendors: {len(summary.executed_vendors)} | "
            f"Unique Passing Vendors (3/3): {summary.unique_passing_vendors}/{summary.total_registered_vendors}"
        )
        return 0

    if args.cmd == "search-lcsc":
        from rf_pilot.mcp_server import search_lcsc_part_json

        res_s = search_lcsc_part_json(
            keyword=args.keyword,
            value=args.value,
            package=args.package,
            min_voltage_v=args.min_voltage,
            limit=args.limit,
        )
        print(json.dumps(res_s, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "fix-board":
        from rf_pilot.mcp_server import apply_board_fix_json

        res_b = apply_board_fix_json(
            project_path=args.project,
            output_dir=args.out,
            write_stackup_name=args.stackup,
            target_power_width_mil=args.power_width,
            apply_to_live_easyeda=args.live,
        )
        print(json.dumps(res_b, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "sync-bom":
        from rf_pilot.mcp_server import sync_bom_and_run_erc_json

        explicit_reps: list[dict[str, Any]] = []
        for spec_s in args.set or []:
            if "=" not in spec_s:
                continue
            des_part, rhs = spec_s.split("=", 1)
            toks = rhs.split(":")
            item: dict[str, Any] = {"designator": des_part.strip()}
            if toks and toks[0].strip():
                t0 = toks[0].strip()
                if t0.upper().startswith("C") and t0[1:].isdigit():
                    item["lcsc_id"] = t0.upper()
                else:
                    item["value"] = t0
            if len(toks) >= 2 and toks[1].strip():
                item["value"] = toks[1].strip()
            if len(toks) >= 3 and toks[2].strip():
                item["voltage_rating"] = toks[2].strip()
            explicit_reps.append(item)

        res_s = sync_bom_and_run_erc_json(
            project_path=args.project,
            output_dir=args.out,
            replacements=explicit_reps or None,
            auto_from_findings=not args.no_auto,
            validate_erc_drc=args.erc_drc,
            apply_to_live_easyeda=args.live,
        )
        print(json.dumps(res_s, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "archive-host-bench":
        from rf_pilot.agent.benchmark import archive_mcp_host_benchmark

        summary = archive_mcp_host_benchmark(
            vendor_id=args.vendor,
            host_name=args.host,
            model_version=args.model,
            bench_dir=args.out,
        )
        print(f"Leaderboard : {summary.leaderboard_path}")
        print(
            f"Code Commit : {summary.git_commit} | "
            f"Unique Passing Vendors (3/3): {summary.unique_passing_vendors}/{summary.total_registered_vendors} "
            f"({summary.passing_vendors})"
        )
        return 0

    if args.cmd == "reshape-plan":
        from rf_pilot.mcp_server import plan_board_reshape_json

        def _flatten_tokens(nested: list[list[str]] | None) -> list[str] | None:
            if not nested:
                return None
            out_toks: list[str] = []
            for group in nested:
                for tok in group:
                    for part in str(tok).split(","):
                        s = part.strip()
                        if s:
                            out_toks.append(s)
            return out_toks or None

        remap_reqs: list[dict[str, Any]] = []
        for raw_rp in args.remap_pin or []:
            s = str(raw_rp).strip()
            if not s:
                continue
            if s.startswith("{"):
                remap_reqs.append(json.loads(s))
                continue
            parts = [p.strip() for p in s.split(":")]
            req: dict[str, Any] = {}
            if len(parts) == 1:
                p0 = parts[0]
                if p0.isdigit():
                    req["from_gpio"] = int(p0)
                elif p0.upper().startswith("GPIO") and p0[4:].isdigit():
                    req["from_gpio"] = int(p0[4:])
                else:
                    req["from_pin"] = p0
            else:
                req["mcu"] = parts[0]
                p1 = parts[1]
                if p1.isdigit():
                    req["from_gpio"] = int(p1)
                elif p1.upper().startswith("GPIO") and p1[4:].isdigit():
                    req["from_gpio"] = int(p1[4:])
                else:
                    req["from_pin"] = p1
                if len(parts) >= 3 and parts[2]:
                    req["reason"] = ":".join(parts[2:])
            remap_reqs.append(req)

        target_proj = None if (args.live or (args.project and args.project.strip().lower() in ("live", "active"))) else args.project
        if target_proj is None and not args.live and not (args.project and args.project.strip().lower() in ("live", "active")):
            print("错误：请提供工程路径，或传入 --live 检查当前打开的嘉立创EDA 窗口。", file=sys.stderr)
            return 2

        plan = plan_board_reshape_json(
            project_path=target_proj,
            output_dir=args.out,
            goals=_flatten_tokens(args.goals),
            include_cost_down=not args.no_cost_down,
            include_power_upgrade=not args.no_power_upgrade,
            include_gpio_remap=not args.no_gpio_remap,
            live_session_id=args.session_id,
            remap_requests=remap_reqs or None,
            new_signal_nets=_flatten_tokens(args.new_net),
            allow_uart0_pins=args.allow_uart0,
            allow_live_lcsc_lookup=args.live_lcsc,
            target_mcu_datasheet=args.target_mcu,
            current_mcu_datasheet=args.current_mcu,
            mcu_designator=args.mcu_des,
        )

        if "error" in plan:
            print(f"错误：{plan['error']}", file=sys.stderr)
            return 2

        tc = plan.get("tier_counts") or {}
        print(f"=== 整板智能重塑方案提案: {plan.get('project_name')} ===")
        print(f"方案编号 (plan_id)  : {plan.get('plan_id')}")
        print(f"校验哈希 (plan_hash): {plan.get('plan_hash')}")
        print(f"工程指纹            : {plan.get('source_fingerprint')}")
        print(
            f"分级统计            : P0致命={tc.get('P0_CRITICAL', 0)} | "
            f"P1推荐={tc.get('P1_RECOMMENDED', 0)} | "
            f"P2降本={tc.get('P2_OPTIMIZE', 0)} | "
            f"人工核对={tc.get('MANUAL_REVIEW', 0)}"
        )
        if plan.get("mcu_swap_summary"):
            ms = plan["mcu_swap_summary"]
            phys = ms.get("physics_summary") or {}
            print(
                f"换芯物理评估        : {ms.get('mcu_designator')} {ms.get('current_mcu')} ({ms.get('current_package')}) -> "
                f"{ms.get('target_mcu')} ({ms.get('target_package')}) | "
                f"同封装兼容={ms.get('package_compatible')} | "
                f"L_crit={phys.get('l_crit_old_mm')}->{phys.get('l_crit_new_mm')}mm"
            )
        for it in plan.get("items") or []:
            mark = "[x]" if it.get("selected_by_default") else "[ ]"
            auto_txt = "可自动" if it.get("automatable") else "仅人工"
            print(f"  {mark} {it.get('item_id')} [{it.get('tier')}] ({auto_txt}) {it.get('title')}")
        print("")
        print(f"JSON 方案   : {plan.get('plan_json_path', '')}")
        print(f"Markdown    : {plan.get('plan_markdown_path', '')}")
        print(f"交互确认页  : {plan.get('plan_html_path', '')}")
        return 0

    if args.cmd == "ingest-datasheet":
        from rf_pilot.mcp_server import ingest_mcu_datasheet_json

        src_val = args.source_opt if args.source_opt is not None else args.source
        if src_val is None or not str(src_val).strip():
            print("错误：请提供数据手册文件路径、芯片型号或立创 C 编号（source 或 --source）。", file=sys.stderr)
            return 2
        res_ds = ingest_mcu_datasheet_json(
            str(src_val).strip(),
            allow_live_lcsc=not args.no_live_lcsc,
            prefer_live_lcsc=bool(args.prefer_live_lcsc),
            download_pdf=not args.no_pdf,
            session_id=args.session_id,
        )
        if args.json_out:
            out_p = Path(args.json_out)
            out_p.parent.mkdir(parents=True, exist_ok=True)
            out_p.write_text(json.dumps(res_ds, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(res_ds, indent=2, ensure_ascii=False))
        if "error" in res_ds:
            print(f"错误：{res_ds['error']}", file=sys.stderr)
            return 1
        return 0

    if args.cmd == "mcu-swap":
        from rf_pilot.mcp_server import evaluate_mcu_swap_json

        res_sw = evaluate_mcu_swap_json(
            project_path=args.project,
            target_datasheet=args.target,
            current_datasheet=args.current,
            mcu_designator=args.mcu_des,
            stackup_name=args.stackup,
            min_clearance_mil=args.min_clearance,
        )
        if args.json_out:
            out_j = Path(args.json_out)
            out_j.parent.mkdir(parents=True, exist_ok=True)
            out_j.write_text(json.dumps(res_sw, indent=2, ensure_ascii=False), encoding="utf-8")
        if args.header_out and "board_pins_draft_h" in res_sw:
            out_h = Path(args.header_out)
            out_h.parent.mkdir(parents=True, exist_ok=True)
            out_h.write_text(str(res_sw["board_pins_draft_h"]), encoding="utf-8")
        print(json.dumps(res_sw, indent=2, ensure_ascii=False))
        if "error" in res_sw:
            print(f"错误：{res_sw['error']}", file=sys.stderr)
            return 1
        return 0

    if args.cmd == "reshape-apply":
        from rf_pilot.mcp_server import execute_board_reshape_json

        def _parse_id_list(nested: list[list[str]] | None) -> list[str] | None:
            if nested is None:
                return None
            out_ids: list[str] = []
            for group in nested:
                for tok in group:
                    for part in str(tok).split(","):
                        s = part.strip()
                        if s:
                            out_ids.append(s)
            return out_ids

        loaded_plan: dict[str, Any] | None = None
        if args.plan:
            loaded_plan = json.loads(Path(args.plan).read_text(encoding="utf-8"))

        items_by_id = {str(it.get("item_id")): it for it in ((loaded_plan or {}).get("items") or [])}

        def _coerce_override_value(item_id: str, field: str, raw_val: str) -> Any:
            orig = (items_by_id.get(item_id) or {}).get("params", {}).get(field)
            if isinstance(orig, bool):
                low = raw_val.strip().lower()
                if low in ("true", "1", "yes"):
                    return True
                if low in ("false", "0", "no"):
                    return False
                return raw_val
            if isinstance(orig, int) and not isinstance(orig, bool):
                try:
                    return int(raw_val)
                except ValueError:
                    return raw_val
            if isinstance(orig, float):
                try:
                    return float(raw_val)
                except ValueError:
                    return raw_val
            if orig is None and field.endswith(("_mil", "_ohm", "_ghz", "_v")):
                try:
                    return float(raw_val)
                except ValueError:
                    return raw_val
            return raw_val

        overrides: dict[str, dict[str, Any]] = {}
        for spec_s in args.set or []:
            if "=" not in spec_s or "." not in spec_s.split("=", 1)[0]:
                print(f"错误：无效的 --set 格式 '{spec_s}'，期望格式为 ITEM_ID.field=value", file=sys.stderr)
                return 2
            lhs, val_raw = spec_s.split("=", 1)
            item_id, field = lhs.split(".", 1)
            item_id = item_id.strip()
            field = field.strip()
            overrides.setdefault(item_id, {})[field] = _coerce_override_value(item_id, field, val_raw.strip())

        approved_ids = _parse_id_list(args.approve)
        rejected_ids = _parse_id_list(args.reject)

        is_confirmed = bool(args.confirm)
        if not is_confirmed:
            preview = execute_board_reshape_json(
                project_path=args.project,
                output_dir=args.out,
                plan_path=args.plan,
                plan_dict=loaded_plan,
                confirmed=False,
                approved_item_ids=approved_ids,
                rejected_item_ids=rejected_ids,
                item_overrides=overrides or None,
                expected_plan_hash=args.expected_plan_hash,
                allow_session_mismatch=args.allow_session_mismatch,
                validate_erc_drc=args.erc_drc,
                apply_to_live_easyeda=args.live,
                live_session_id=args.session_id,
                firmware_path=args.firmware,
            )
            pending = preview.get("pending_items") or []
            print(f"待确认重塑方案: {preview.get('plan_id')} (plan_hash={preview.get('plan_hash')})")
            for p_it in pending:
                mark = "[x]" if p_it.get("selected_by_default") else "[ ]"
                print(f"  {mark} {p_it.get('item_id')} [{p_it.get('tier')}] {p_it.get('title')}")
            if sys.stdin.isatty():
                try:
                    sys.stderr.write("是否确认执行以上整板重塑修改？输入 y/yes 确认，其他任意键取消: ")
                    sys.stderr.flush()
                    ans = input().strip().lower()
                except (EOFError, KeyboardInterrupt):
                    ans = ""
                if ans in ("y", "yes"):
                    is_confirmed = True
                else:
                    print(json.dumps(preview, indent=2, ensure_ascii=False))
                    return 1
            else:
                print(json.dumps(preview, indent=2, ensure_ascii=False))
                return 1

        res_exec = execute_board_reshape_json(
            project_path=args.project,
            output_dir=args.out,
            plan_path=args.plan,
            plan_dict=loaded_plan,
            confirmed=is_confirmed,
            approved_item_ids=approved_ids,
            rejected_item_ids=rejected_ids,
            item_overrides=overrides or None,
            expected_plan_hash=args.expected_plan_hash,
            allow_session_mismatch=args.allow_session_mismatch,
            validate_erc_drc=args.erc_drc,
            apply_to_live_easyeda=args.live,
            live_session_id=args.session_id,
            firmware_path=args.firmware,
        )
        print(json.dumps(res_exec, indent=2, ensure_ascii=False))
        return 0 if res_exec.get("executed") is True else 1

    if args.cmd == "layout-route":
        from rf_pilot.mcp_server import relocate_and_route_pcb_json

        moves: list[dict[str, Any]] = []
        for raw in args.move or []:
            parts = [p.strip() for p in str(raw).split(":")]
            if len(parts) < 3:
                print(f"错误：无效的 --move 格式 '{raw}'，应为 DES:X:Y[:ANGLE]", file=sys.stderr)
                return 2
            mv_d: dict[str, Any] = {"designator": parts[0], "x": float(parts[1]), "y": float(parts[2])}
            if len(parts) >= 4 and parts[3] != "":
                mv_d["angle"] = float(parts[3])
            moves.append(mv_d)
        for raw in args.pull_near or []:
            parts = [p.strip() for p in str(raw).split(":")]
            if len(parts) < 2:
                print(f"错误：无效的 --pull-near 格式 '{raw}'，应为 DES:ANCHOR[:NET][:DIST_MIL]", file=sys.stderr)
                return 2
            pn_d: dict[str, Any] = {"designator": parts[0], "near_designator": parts[1]}
            if len(parts) >= 3 and parts[2]:
                pn_d["target_net"] = parts[2]
            if len(parts) >= 4 and parts[3]:
                pn_d["preferred_distance_mil"] = float(parts[3])
            moves.append(pn_d)

        extra_nets = [n.strip() for n in str(args.nets or "").split(",") if n.strip()]
        locked = [d.strip() for d in str(args.lock or "").split(",") if d.strip()]
        res_lr = relocate_and_route_pcb_json(
            project_path=args.project,
            component_moves=moves or None,
            reroute_nets=extra_nets or None,
            locked_designators=locked or None,
            grid_mil=args.grid,
            min_clearance_mil=args.min_clearance,
            enable_ripup_and_reroute=not args.no_ripup,
            enable_congestion_push=not args.no_congestion_push,
            add_hs_return_gnd_vias=not args.no_return_vias,
            output_dir=args.out,
            confirmed=bool(args.confirm),
            validate_erc_drc=bool(args.native_drc),
            apply_to_live_easyeda=bool(args.live),
            live_session_id=args.session_id,
            save_live_after=bool(args.save_live),
        )
        print(json.dumps(res_lr, indent=2, ensure_ascii=False))
        if not res_lr.get("ok"):
            return 1
        return 0

    if args.cmd == "upgrade-mcu":
        from rf_pilot.mcp_server import upgrade_mcu_cross_package_json

        eng_reqs = json.loads(args.requirements_json) if getattr(args, "requirements_json", "") else None
        res_u = upgrade_mcu_cross_package_json(
            project_path=args.project,
            target_mcu=args.target,
            output_dir=args.out,
            mcu_designator=args.mcu_des,
            allow_board_expand=not args.no_expand,
            stackup_name=args.stackup,
            preserve_peripheral_islands=getattr(args, "preserve_islands", "auto"),
            engineer_requirements=eng_reqs,
            confirmed=bool(args.confirm),
            validate_erc_drc=not args.no_erc_drc,
        )
        print(json.dumps(res_u, indent=2, ensure_ascii=False))
        return 0 if res_u.get("ok") else 1

    if args.cmd == "power-swap":
        from rf_pilot.mcp_server import execute_power_topology_swap_json

        res_p = execute_power_topology_swap_json(
            project_path=args.project,
            output_dir=args.out,
            regulator_designator=args.regulator,
            target_regulator=args.target,
            vin_v=args.vin,
            vout_v=args.vout,
            load_current_ma=args.load_ma,
            low_noise_analog=bool(args.low_noise),
            vref_override=args.vref,
            allow_live_lcsc=bool(args.live_lcsc),
            confirmed=bool(args.confirm),
            validate_erc_drc=not args.no_erc_drc,
        )
        print(json.dumps(res_p, indent=2, ensure_ascii=False))
        return 0 if res_p.get("ok") else 1

    if args.cmd == "expand-interface":
        from rf_pilot.mcp_server import execute_interface_expansion_json, plan_interface_expansion_json

        act_list: list[dict[str, Any]] = []
        if args.actions_json:
            act_list = json.loads(args.actions_json)
        if args.esd_nets:
            nets = [n.strip() for n in args.esd_nets.split(",") if n.strip()]
            act_list.append({"type": "insert_esd_tvs", "tvs_part": args.tvs_part, "protected_nets": nets})
        if args.bus:
            act_list.append({"type": "expand_bus_interface", "bus": args.bus})
        if args.fb_to_0r:
            act_list.append({"type": "ferrite_bead_to_0ohm", "designator": args.fb_to_0r})
        if not act_list:
            act_list = plan_interface_expansion_json(args.project).get("planned_actions") or []
        res_i = execute_interface_expansion_json(
            project_path=args.project,
            actions=act_list,
            output_dir=args.out,
            confirmed=bool(args.confirm),
            validate_erc_drc=not args.no_erc_drc,
        )
        print(json.dumps(res_i, indent=2, ensure_ascii=False))
        return 0 if res_i.get("ok") else 1

    if args.cmd == "upgrade-4layer":
        from rf_pilot.mcp_server import execute_2layer_to_4layer_upgrade_json

        res_4 = execute_2layer_to_4layer_upgrade_json(
            project_path=args.project,
            output_dir=args.out,
            stackup_name=args.stackup,
            inner_pwr_net=args.inner_pwr_net,
            strip_redundant_outer_gnd_traces=not args.keep_outer_gnd,
            retune_rf_and_diff_widths=not args.no_retune_widths,
            add_edge_shield_vias=not args.no_edge_vias,
            confirmed=bool(args.confirm),
            validate_erc_drc=not args.no_erc_drc,
        )
        print(json.dumps(res_4, indent=2, ensure_ascii=False))
        return 0 if res_4.get("ok") else 1

    if args.cmd == "export-mfg":
        from rf_pilot.mcp_server import export_manufacturing_pack_json

        res_m = export_manufacturing_pack_json(
            project_path=args.project,
            output_dir=args.out,
            force=bool(args.force),
            run_lceda_export=not args.offline,
            include_3d_step=bool(args.step),
        )
        print(json.dumps(res_m, indent=2, ensure_ascii=False))
        return 0 if res_m.get("ok") else 1

    if args.cmd == "audit-bus-pmic":
        from rf_pilot.mcp_server import audit_highspeed_bus_and_pmic_json

        rail_currents: dict[str, float] = {}
        for spec_rc in args.rail_current or []:
            if "=" not in spec_rc:
                print(f"错误：无效的 --rail-current 格式 '{spec_rc}'，期望 NET=AMPS", file=sys.stderr)
                return 2
            k, v = spec_rc.split("=", 1)
            try:
                rail_currents[k.strip()] = float(v.strip())
            except ValueError:
                print(f"错误：无效的电流数值 '{v}'", file=sys.stderr)
                return 2

        max_skews: dict[str, float] = {}
        for spec_ms in args.max_skew or []:
            if "=" not in spec_ms:
                print(f"错误：无效的 --max-skew 格式 '{spec_ms}'，期望 GROUP=PS", file=sys.stderr)
                return 2
            k, v = spec_ms.split("=", 1)
            try:
                max_skews[k.strip()] = float(v.strip())
            except ValueError:
                print(f"错误：无效的偏斜数值 '{v}'", file=sys.stderr)
                return 2

        res_bp = audit_highspeed_bus_and_pmic_json(
            project_path=args.project,
            max_skew_overrides=max_skews or None,
            rail_currents_a=rail_currents or None,
        )
        print(json.dumps(res_bp, indent=2, ensure_ascii=False))
        return 0 if res_bp.get("ok") else 1

    if args.cmd == "tune-bus":
        from rf_pilot.mcp_server import tune_bus_group_delay_json

        target_nets = [n.strip() for n in str(args.nets or "").split(",") if n.strip()] or None
        roi_bbox: list[float] | None = None
        if str(args.roi or "").strip():
            parts = [p.strip() for p in str(args.roi).split(",") if p.strip()]
            if len(parts) != 4:
                print(f"错误：无效的 --roi 格式 '{args.roi}'，期望 X0,Y0,X1,Y1", file=sys.stderr)
                return 2
            try:
                roi_bbox = [float(p) for p in parts]
            except ValueError:
                print(f"错误：无效的 --roi 坐标 '{args.roi}'", file=sys.stderr)
                return 2

        res_tb = tune_bus_group_delay_json(
            project_path=args.project,
            group_name=args.group,
            target_nets=target_nets,
            target_max_skew_ps=args.max_skew_ps,
            min_clearance_mil=args.min_clearance,
            lock_core_zones=not args.no_lock_core,
            roi_bbox=roi_bbox,
            output_dir=args.out,
            confirmed=bool(args.confirm),
            validate_erc_drc=bool(args.erc_drc),
        )
        print(json.dumps(res_tb, indent=2, ensure_ascii=False))
        return 0 if res_tb.get("ok") else 1

    if args.cmd == "visual-review":
        from rf_pilot.mcp_server import visual_board_review_json

        res_vr = visual_board_review_json(
            project_path=args.project,
            output_dir=args.out,
            auto_refine=not args.audit_only,
            confirmed=bool(args.confirm),
            vision_provider=args.vision_provider,
            max_silk_drift_mil=args.max_silk_drift,
        )
        print(json.dumps(res_vr, indent=2, ensure_ascii=False))
        return 0 if res_vr.get("ok") else 1

    if args.cmd == "diff":
        from rf_pilot.mcp_server import diff_project_versions_json

        res_df = diff_project_versions_json(
            old_project_path=args.old_project,
            new_project_path=args.new_project,
            output_dir=args.out,
            run_preflight_diff=not args.no_preflight,
            run_bus_timing_diff=not args.no_bus_timing,
        )
        print(json.dumps(res_df, indent=2, ensure_ascii=False))
        return 0 if res_df.get("ok") else 1

    if args.cmd == "pull-project":
        from rf_pilot.mcp_server import pull_workspace_project_json

        res_pw = pull_workspace_project_json(
            project_name_or_uuid=args.query,
            output_dir=args.out,
            list_only=bool(args.list_only or not str(args.query or "").strip()),
            session_id=args.session_id,
        )
        print(json.dumps(res_pw, indent=2, ensure_ascii=False))
        return 0 if res_pw.get("ok") else 1

    if args.cmd == "init":
        from rf_pilot.agent.recovery_hints import run_init_wizard

        try:
            res_in = run_init_wizard(host=args.host, write_path=args.write)
        except ValueError as exc:
            print(json.dumps({"ok": False, "error": str(exc)}, indent=2, ensure_ascii=False))
            return 2
        print(json.dumps(res_in, indent=2, ensure_ascii=False))
        return 0 if res_in.get("ok") else 1

    if args.cmd == "find-alt":
        from rf_pilot.mcp_server import find_alternative_part_json

        res_fa = find_alternative_part_json(
            part_or_lcsc=args.part,
            project_path=args.project,
            designator=args.designator,
            prefer_domestic=not args.no_domestic,
            prefer_basic_library=not args.no_basic,
            allow_non_pin_to_pin=not args.pin_to_pin_only,
            board_qty=args.qty,
            allow_live_lcsc=bool(args.live_lcsc),
        )
        print(json.dumps(res_fa, indent=2, ensure_ascii=False))
        return 0 if res_fa.get("ok") else 1

    if args.cmd == "thermal-mcad":
        from rf_pilot.mcp_server import audit_thermal_and_mcad_json

        rail_loads: dict[str, float] = {}
        for spec_rl in args.rail_load or []:
            if "=" not in spec_rl:
                print(f"错误：无效的 --rail-load 格式 '{spec_rl}'，期望 NET=MA", file=sys.stderr)
                return 2
            k, v = spec_rl.split("=", 1)
            try:
                rail_loads[k.strip()] = float(v.strip())
            except ValueError:
                print(f"错误：无效的电流数值 '{v}'", file=sys.stderr)
                return 2
        explicit_anc = [a.strip() for a in str(args.anchors or "").split(",") if a.strip()] or None
        res_tm = audit_thermal_and_mcad_json(
            project_path=args.project,
            ambient_temp_c=args.ambient,
            tj_max_c=args.tj_max,
            tj_warn_c=args.tj_warn,
            rail_load_overrides_ma=rail_loads or None,
            explicit_anchors=explicit_anc,
            include_ui_controls=not args.no_ui_controls,
            max_top_z_mm=args.max_top_z,
            max_bottom_z_mm=args.max_bottom_z,
            forbid_board_overhang=bool(args.forbid_overhang),
            output_dir=args.out,
        )
        print(json.dumps(res_tm, indent=2, ensure_ascii=False))
        return 0 if res_tm.get("ok") else 1

    if args.cmd == "sync-fw":
        from rf_pilot.mcp_server import sync_firmware_pinmux_json

        mig_list: list[dict[str, str]] = []
        if args.migrations_json:
            try:
                parsed_m = json.loads(args.migrations_json)
            except json.JSONDecodeError as exc:
                print(f"错误：无效的 --migrations-json：{exc}", file=sys.stderr)
                return 2
            if isinstance(parsed_m, list):
                mig_list.extend(dict(it) for it in parsed_m if isinstance(it, dict))
            elif isinstance(parsed_m, dict):
                mig_list.extend({"old_pin": str(k), "new_pin": str(v)} for k, v in parsed_m.items())
            else:
                print("错误：--migrations-json 必须为 JSON 对象数组或 {OLD_PIN: NEW_PIN} 字典", file=sys.stderr)
                return 2
        for raw_m in args.migrate or []:
            s = str(raw_m).strip()
            if not s:
                continue
            if ":" in s and "->" in s:
                sig_p, rhs = s.split(":", 1)
                old_p, new_p = rhs.split("->", 1)
                mig_list.append({"signal": sig_p.strip(), "old_pin": old_p.strip(), "new_pin": new_p.strip()})
            elif "->" in s:
                old_p, new_p = s.split("->", 1)
                mig_list.append({"old_pin": old_p.strip(), "new_pin": new_p.strip()})
            elif ":" in s:
                sig_p, new_p = s.split(":", 1)
                mig_list.append({"signal": sig_p.strip(), "new_pin": new_p.strip()})
            else:
                print(f"错误：无效的 --migrate 格式 '{raw_m}'，期望 SIGNAL:NEW_PIN 或 OLD_PIN->NEW_PIN", file=sys.stderr)
                return 2
        res_fw = sync_firmware_pinmux_json(
            firmware_path=args.firmware,
            project_path=args.project,
            before_project_path=args.before_project,
            pin_migrations=mig_list or None,
            target_mcu=args.target_mcu,
            output_dir=args.out,
            apply_in_place=bool(args.apply_in_place),
        )
        print(json.dumps(res_fw, indent=2, ensure_ascii=False))
        return 0 if res_fw.get("ok") else 1

    if args.cmd == "pdn-analyze":
        from rf_pilot.mcp_server import analyze_pdn_impedance_json

        res_pdn = analyze_pdn_impedance_json(
            project_path=args.project,
            power_net=args.net,
            vdd_override_v=args.vdd,
            transient_current_a=args.transient_a,
            ripple_tolerance_pct=args.ripple_pct,
            f_min_hz=args.f_min_hz,
            f_max_hz=args.f_max_hz,
            num_points=args.points,
            apply_dc_bias_derating=not args.no_dc_bias,
            output_dir=args.out,
        )
        print(json.dumps(res_pdn, indent=2, ensure_ascii=False))
        return 0 if res_pdn.get("ok") else 1

    if args.cmd == "inspect":
        from rf_pilot.mcp_server import inspect_project_overview

        try:
            res_insp = inspect_project_overview(args.project)
        except (FileNotFoundError, ValueError, OSError) as exc:
            print(json.dumps({"ok": False, "error": str(exc)}, indent=2, ensure_ascii=False))
            return 2
        print(json.dumps(res_insp, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "list-stackups":
        from rf_pilot.mcp_server import list_stackups_and_materials

        res_st = list_stackups_and_materials()
        print(json.dumps(res_st, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "calc-impedance":
        from rf_pilot.mcp_server import calculate_transmission_line

        for flag_name, fval in (
            ("--z0", args.z0),
            ("--freq-ghz", args.freq_ghz),
            ("--gap-mil", args.gap_mil),
            ("--spacing-mil", args.spacing_mil),
        ):
            if fval is not None and float(fval) <= 0.0:
                print(json.dumps({"ok": False, "error": f"{flag_name} must be > 0, got {fval}"}, indent=2, ensure_ascii=False))
                return 2
        if args.width_mil is not None and float(args.width_mil) <= 0.0:
            print(json.dumps({"ok": False, "error": f"--width-mil must be > 0, got {args.width_mil}"}, indent=2, ensure_ascii=False))
            return 2
        res_imp = calculate_transmission_line(
            mode=args.mode,
            target_z0_ohm=args.z0,
            stackup_name=args.stackup,
            freq_ghz=args.freq_ghz,
            coplanar_gap_mil=args.gap_mil,
            width_mil=args.width_mil,
            spacing_mil=args.spacing_mil,
        )
        print(json.dumps(res_imp, indent=2, ensure_ascii=False))
        return 0 if "error" not in res_imp else 2

    if args.cmd == "diagnose-diff":
        from rf_pilot.mcp_server import diagnose_diff_pair_json

        try:
            res_dd = diagnose_diff_pair_json(
                project_path=args.project,
                pos_net=args.pos,
                neg_net=args.neg,
                freq_ghz=args.freq_ghz,
                target_zdiff_ohm=args.zdiff,
                stackup_name=args.stackup,
            )
        except (FileNotFoundError, ValueError, OSError) as exc:
            print(json.dumps({"ok": False, "error": str(exc)}, indent=2, ensure_ascii=False))
            return 2
        print(json.dumps(res_dd, indent=2, ensure_ascii=False))
        return 0

    if args.cmd == "validate-lceda":
        from rf_pilot.mcp_server import validate_with_lceda_json

        try:
            res_vl = validate_with_lceda_json(
                project_path=args.project,
                net_name=args.net,
                rebuild_copper=not args.no_rebuild,
                include_erc=bool(args.erc),
            )
        except (FileNotFoundError, ValueError, OSError) as exc:
            print(json.dumps({"ok": False, "error": str(exc)}, indent=2, ensure_ascii=False))
            return 2
        print(json.dumps(res_vl, indent=2, ensure_ascii=False))
        if res_vl.get("available") is False:
            return 0
        fv_ok = bool((res_vl.get("format_validate") or {}).get("ok"))
        ndrc = res_vl.get("native_drc")
        drc_ok = True if ndrc is None else (bool(ndrc.get("ran")) and bool(ndrc.get("passed")) and int(ndrc.get("clearance_error_count", 0)) == 0)
        nerc = res_vl.get("native_erc")
        erc_ok = True if nerc is None else (bool(nerc.get("ran")) and bool(nerc.get("passed")))
        return 0 if (fv_ok and drc_ok and erc_ok) else 1

    if args.cmd == "showcase":
        from rf_pilot.report.showcase_report import generate_offline_showcase

        try:
            res_sh = generate_offline_showcase(cases_dir=args.cases_dir, output_dir=args.out)
        except (FileNotFoundError, ValueError, OSError) as exc:
            print(json.dumps({"ok": False, "error": str(exc)}, indent=2, ensure_ascii=False))
            return 2
        print(json.dumps(res_sh, indent=2, ensure_ascii=False))
        return 0 if res_sh.get("ok") else 1

    if args.cmd == "pitfalls":
        from rf_pilot.mcp_server import manage_pitfall_memory_json

        parsed_data: dict[str, Any] | None = None
        if args.data_json:
            try:
                parsed_data = json.loads(args.data_json)
            except json.JSONDecodeError as exc:
                print(json.dumps({"ok": False, "error": f"Invalid --data-json: {exc}"}, indent=2, ensure_ascii=False))
                return 2
        res_pit = manage_pitfall_memory_json(
            action=args.action,
            query=args.query,
            pitfall_id=args.pitfall_id,
            pitfall_data=parsed_data if args.action == "add" else None,
            profile=args.profile,
            profile_data=parsed_data if args.action == "save_profile" else None,
            profile_name=args.profile_name,
            project_path=args.project,
            scope=args.scope,
            category=args.category,
            tag=args.tag,
            top_k=args.top_k,
            fast_scan=bool(args.fast_scan),
        )
        print(json.dumps(res_pit, indent=2, ensure_ascii=False))
        return 0 if res_pit.get("ok") else 1

    if args.cmd == "diagnose-lab":
        from rf_pilot.mcp_server import diagnose_lab_symptom_json

        res_dl = diagnose_lab_symptom_json(
            project_path=args.project,
            symptom_text=args.symptom,
            touchstone_path=args.touchstone,
            scope_csv_path=args.scope_csv,
            waveform_image_path=args.waveform_image,
            target_freq_ghz=args.target_freq_ghz,
            volts_per_div=args.volts_per_div,
            time_per_div_s=args.time_per_div,
            freq_start_ghz=args.freq_start_ghz,
            freq_stop_ghz=args.freq_stop_ghz,
            output_dir=args.out,
        )
        print(json.dumps(res_dl, indent=2, ensure_ascii=False))
        return 0 if res_dl.get("ok") else 1

    if args.cmd == "sim-bode":
        from rf_pilot.mcp_server import simulate_circuit_bode_json

        parsed_nl: list[dict[str, Any]] | None = None
        if args.netlist_json:
            try:
                parsed_nl = json.loads(args.netlist_json)
            except json.JSONDecodeError as exc:
                print(json.dumps({"ok": False, "error": f"Invalid --netlist-json: {exc}"}, indent=2, ensure_ascii=False))
                return 2
        overrides: dict[str, Any] = {}
        for ov in args.override or []:
            if "=" in ov:
                k, v = ov.split("=", 1)
                overrides[k.strip()] = v.strip()
        res_bd = simulate_circuit_bode_json(
            project_path=args.project,
            netlist=parsed_nl,
            input_net=args.input_net,
            output_net=args.output_net,
            value_overrides=overrides or None,
            f_start_hz=args.f_start_hz,
            f_stop_hz=args.f_stop_hz,
            num_points=args.points,
            use_spice=args.use_spice,
            output_dir=args.out,
        )
        print(json.dumps(res_bd, indent=2, ensure_ascii=False))
        return 0 if res_bd.get("ok") else 1

    if args.cmd == "fix-dfm-thermal":
        from rf_pilot.mcp_server import apply_dfm_and_thermal_fix_json

        act_list = [a.strip() for a in str(args.actions or "").split(",") if a.strip()] or None
        tgt_list = [t.strip() for t in str(args.targets or "").split(",") if t.strip()] or None
        res_dfm = apply_dfm_and_thermal_fix_json(
            project_path=args.project,
            actions=act_list,
            target_designators=tgt_list,
            via_pitch_mil=args.via_pitch,
            antipad_clearance_mil=args.antipad_clearance,
            output_dir=args.out,
            confirmed=bool(args.confirm),
            run_self_heal=not args.no_self_heal,
            run_lceda_validation=bool(args.erc_drc),
        )
        print(json.dumps(res_dfm, indent=2, ensure_ascii=False))
        return 0 if res_dfm.get("ok") else 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
