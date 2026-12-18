"""Command-line entry point for RF-Pilot for EasyEDA."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.fixer import apply_rf_optimization
from rf_pilot.report.html_report import generate_html_report


def _load_primary_pcb(project_path: str):
    files = find_epcb2_files(project_path)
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

    p_mcp = sub.add_parser("mcp", help="Start RF-Pilot MCP Server (stdio) for Antigravity/Claude/Cursor/JLC Agent")
    p_mcp.add_argument("--transport", default="stdio", choices=["stdio", "sse", "streamable-http"])

    p_agent = sub.add_parser("agent", help="Run autonomous AI Agent with any of 12+ global LLM vendors")
    p_agent.add_argument("prompt", help="Natural-language RF engineering instruction")
    p_agent.add_argument("--vendor", required=True, help="Vendor id (see `rf-pilot vendors`)")
    p_agent.add_argument("--model", default=None, help="Explicit model version override")
    p_agent.add_argument("--base-url", default=None, help="Optional custom OpenAI-compatible base URL")
    p_agent.add_argument("--out", required=True, help="Output directory for trace.jsonl, run_record.json & patched PCB")
    p_agent.add_argument("--max-turns", type=int, default=10)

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
    p_trace.add_argument("project", help="Path to .eprj3 directory or .epcb2/.epru file")
    p_trace.add_argument("--max-hops", type=int, default=6)

    p_pre = sub.add_parser("preflight", help="Run deterministic Pre-Flight Board Bring-Up & Fatal Routing Audit")
    p_pre.add_argument("project", help="Path to .eprj3 directory or .epcb2/.epru file")

    sub.add_parser("vendors", help="List all built-in supported global LLM vendors")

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

        run_mcp_server(transport=args.transport)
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
        (out_dir / "summary.json").write_text(
            json.dumps(summary.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8"
        )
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
        print(json.dumps(run_preflight_audit(doc).to_dict(), indent=2, ensure_ascii=False))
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

    if args.cmd == "agent":
        from rf_pilot.agent.orchestrator import run_rf_agent
        from rf_pilot.agent.providers import OpenAICompatProvider

        provider = OpenAICompatProvider(
            vendor_id=args.vendor,
            model_name=args.model,
            base_url=args.base_url,
        )
        cmd_hint = f"rf-pilot agent --vendor {args.vendor} --model {provider.model_name} --out {args.out} \"{args.prompt}\""
        res = run_rf_agent(
            provider=provider,
            user_prompt=args.prompt,
            output_dir=args.out,
            max_turns=args.max_turns,
            cli_command_hint=cmd_hint,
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

    return 0


if __name__ == "__main__":
    sys.exit(main())
