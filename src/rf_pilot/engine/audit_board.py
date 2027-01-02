"""Unified single-call Board Audit Engine (`audit_board`).

Aggregates preflight (RLC + JLCPCB capability + 103+ rules), SCH<->PCB parity,
First-Principles review packet (physical vitals, raw anomaly radar, engineering profile),
PDN frequency-domain impedance, steady-state thermal & 3D MCAD, and RF chain audit,
plus optional dual Markdown + dark-HTML report export.
"""

from __future__ import annotations

import json
import logging
import re
import tempfile
import time
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.parser import MIL_TO_MM, PcbDocument, ProjectBoardInfo, find_epcb2_files, list_boards_in_project, parse_epcb2
from rf_pilot.eprj3.sch_parser import find_esch2_files, parse_esch2
from rf_pilot.physics.stackups import resolve_stackup_with_source
from .analyzer import analyze_rf_pcb
from .audit_report_export import _normalize_report_stem, export_audit_reports
from .multiboard_report import export_multiboard_summary_reports
from .pdn_impedance import analyze_pdn_impedance
from .preflight import run_preflight_audit
from .reshape_recommendations import build_proactive_audit_recommendations
from .review_packet import build_design_review_packet
from .rf_chain import discover_rf_chains
from .rlc_audit import is_component_dnp
from .thermal_mcad import run_thermal_mcad_audit

logger = logging.getLogger(__name__)


def _resolve_project_targets(project_path: str | Path) -> tuple[Path, Path]:
    """Resolve `(pcb_source_file, sch_search_root)` for `.epro2`, `.epru`, `.eprj3`, `.epcb2`, or dir."""
    p = Path(project_path)
    if not p.exists():
        raise FileNotFoundError(f"Project path does not exist: {p}")
    if p.is_file() and p.suffix.lower() == ".eprj3":
        files = find_epcb2_files(p.parent)
        return files[0], p.parent
    files = find_epcb2_files(p)
    sch_root = p if (p.is_dir() or p.suffix.lower() in (".epro2", ".epru")) else (
        p.parent.parent if p.parent.name.lower() == "pcb" else p.parent
    )
    return files[0], sch_root


def _compute_physical_vitals(
    doc: PcbDocument,
    pf_dict: dict[str, Any],
    *,
    stackup_name: str | None = None,
) -> dict[str, Any]:
    """Compute physical board geometry, stackup, component, and LCSC BOM vitals."""
    xs: list[float] = []
    ys: list[float] = []
    for ln in doc.board_outline or list(doc.lines.values()):
        xs.extend([ln.start_x, ln.end_x])
        ys.extend([ln.start_y, ln.end_y])
    if xs and ys:
        w_mm = round((max(xs) - min(xs)) * MIL_TO_MM, 2)
        h_mm = round((max(ys) - min(ys)) * MIL_TO_MM, 2)
        board_size_mm = f"{w_mm} x {h_mm} mm"
    else:
        w_mm, h_mm, board_size_mm = 0.0, 0.0, "Unknown"

    stk_res = resolve_stackup_with_source(doc, preset_name=stackup_name)
    dnp_cnt = sum(1 for c in doc.components.values() if is_component_dnp(c))
    active_cnt = len(doc.components) - dnp_cnt
    lcsc_cnt = sum(
        1 for c in doc.components.values()
        if not is_component_dnp(c) and str(c.attrs.get("Supplier Part") or "").strip().upper().startswith("C")
    )
    cu_layers = doc.copper_layer_ids()
    return {
        "project_name": pf_dict.get("project_name") or doc.source_path.stem,
        "board_width_mm": w_mm,
        "board_height_mm": h_mm,
        "board_size_mm": board_size_mm,
        "copper_layers": cu_layers,
        "copper_layer_count": len(cu_layers),
        "stackup_name": stk_res.stackup.name,
        "stackup_source": stk_res.source,
        "stackup_label": f"{stk_res.stackup.name} ({stk_res.source})",
        "total_components": len(doc.components),
        "active_components": active_cnt,
        "dnp_components": dnp_cnt,
        "component_summary": f"{active_cnt} active / {dnp_cnt} DNP ({len(doc.components)} total)",
        "lcsc_assigned_count": lcsc_cnt,
        "lcsc_coverage": f"{lcsc_cnt}/{active_cnt} ({round(lcsc_cnt * 100.0 / max(active_cnt, 1), 1)}%)",
        "has_embedded_symbol_pins": bool(pf_dict.get("has_embedded_symbol_pins", False)),
        "total_nets_checked": int(pf_dict.get("total_nets_checked", 0)),
        "nets_summary": f"{pf_dict.get('total_nets_checked', 0)} checked",
        "primitives_summary": (
            f"{len(doc.lines)} lines / {len(doc.arcs)} arcs / {len(doc.vias)} vias / "
            f"{len(doc.pads)} pads / {len(doc.pours)} pours"
        ),
    }


def _fallback_sch_pcb_parity(sch_root: Path, doc: PcbDocument, *, compact: bool = True) -> dict[str, Any]:
    """Lightweight SCH<->PCB component & value parity check when `sch_pcb_parity` is unavailable."""
    try:
        sch_files = find_esch2_files(sch_root)
        sch_doc = parse_esch2(sch_files[0])
    except (FileNotFoundError, ValueError, OSError, KeyError) as exc:
        return {
            "status": "skipped_no_schematic", "source": "fallback", "schematic_source": None,
            "matched_count": 0, "sch_only": [], "pcb_only": [], "mismatches": [],
            "net_mismatches": [], "passed": True, "note": f"Schematic parity skipped: {exc}",
        }

    sch_comps = {
        (c.designator or "").strip().upper(): c
        for c in sch_doc.components.values()
        if not c.is_net_flag and not c.is_drawing_frame
        and (c.designator or "").strip().upper()
        and not (c.designator or "").strip().upper().startswith(("#", "GND", "VCC", "PWR"))
    }
    pcb_comps = {(c.designator or "").strip().upper(): c for c in doc.components.values() if (c.designator or "").strip()}
    matched = sorted(set(sch_comps) & set(pcb_comps))
    sch_only = sorted(set(sch_comps) - set(pcb_comps))
    pcb_only = [d for d in sorted(set(pcb_comps) - set(sch_comps)) if not d.startswith(("MH", "HOLE", "FID", "TP"))]

    mismatches: list[dict[str, str]] = []
    for des in matched:
        sv = str(sch_comps[des].value or "").strip()
        pv = str(pcb_comps[des].attrs.get("Value") or "").strip()
        if sv and pv and sv.upper() != pv.upper() and not sv.startswith("={") and not pv.startswith("={"):
            mismatches.append({"designator": des, "sch_value": sv, "pcb_value": pv})

    passed = not sch_only and not pcb_only and not mismatches
    cap = 20 if compact else 200
    return {
        "status": "PASS" if passed else "MISMATCH", "source": "fallback",
        "schematic_source": str(sch_files[0]), "matched_count": len(matched),
        "sch_only": sch_only[:cap], "pcb_only": pcb_only[:cap], "mismatches": mismatches[:cap],
        "net_mismatches": [], "passed": passed,
        "note": "Basic component/value parity (sch_pcb_parity module not present).",
    }


def _run_sch_pcb_parity(sch_root: Path, doc: PcbDocument, *, compact: bool = True) -> dict[str, Any]:
    try:
        from rf_pilot.engine.sch_pcb_parity import audit_sch_pcb_parity
    except ImportError:
        return _fallback_sch_pcb_parity(sch_root, doc, compact=compact)

    res = audit_sch_pcb_parity(doc)
    d = res.to_dict() if hasattr(res, "to_dict") else dict(res)
    mismatches = list(d.get("mismatches") or [])
    mismatch_cnt = int(d.get("mismatch_count", len(mismatches)))
    status = str(d.get("status") or "unknown")
    d.setdefault("source", "sch_pcb_parity")
    d.setdefault("passed", mismatch_cnt == 0)
    d.setdefault("matched_count", int(d.get("checked_component_count", 0)))
    d.setdefault("sch_only", [])
    d.setdefault("pcb_only", [])
    d.setdefault("net_mismatches", mismatches)
    if status == "no_schematic":
        d.setdefault("note", "No schematic (.esch2/.epru/.epro2 SCH_PAGE) found.")
    if compact and len(mismatches) > 25:
        d["mismatches"] = mismatches[:25]
    return d


def _enhance_review_packet_and_radar(
    packet: dict[str, Any], *, compact: bool = True
) -> tuple[dict[str, Any], dict[str, Any], dict[str, Any]]:
    """Extract Track-2 review_packet enhancements and build anomaly radar + engineering profile."""
    signals: list[dict[str, Any]] = []
    raw_radar = packet.get("raw_anomaly_radar")
    if isinstance(raw_radar, dict):
        for ns in raw_radar.get("nonstandard_layer_primitives") or []:
            if isinstance(ns, dict):
                signals.append({"severity": "WARNING", "source": "raw_anomaly_radar", "code": "NONSTANDARD_LAYER_PRIMITIVE", "target": f"{ns.get('type', 'PRIM')} L{ns.get('layer_id', '?')} ({ns.get('layer_name', '')})", "detail": f"{ns.get('count', 1)} primitive(s): {ns.get('reason', 'nonstandard')}"})
        for cr in raw_radar.get("custom_rules") or []:
            if isinstance(cr, dict):
                signals.append({"severity": "INFO", "source": "raw_anomaly_radar", "code": "CUSTOM_RULE_DEFINED", "target": f"{cr.get('rule_class', 'RULE')}:{cr.get('name', '?')}", "detail": f"state={cr.get('state', 'NORMAL')}"})
        for attr_msg in raw_radar.get("anomalous_attributes") or []:
            signals.append({"severity": "WARNING", "source": "raw_anomaly_radar", "code": "ANOMALOUS_ATTRIBUTE", "target": "-", "detail": str(attr_msg)})
        orphan = raw_radar.get("orphan_primitives") or {}
        if isinstance(orphan, dict):
            u_pads = int(orphan.get("unattached_pads", orphan.get("floating_pad_count", 0)) or 0)
            u_trks = int(orphan.get("unattached_tracks", 0) or 0)
            o_txts = int(orphan.get("out_of_board_texts", 0) or 0)
            if u_pads > 0:
                signals.append({"severity": "WARNING", "source": "raw_anomaly_radar", "code": "ORPHAN_PADS", "target": f"{u_pads} pad(s)", "detail": f"{u_pads} unattached pad(s) without parent component."})
            if u_trks > 0:
                signals.append({"severity": "WARNING", "source": "raw_anomaly_radar", "code": "ORPHAN_TRACKS", "target": f"{u_trks} track(s)", "detail": f"{u_trks} copper track(s)/arc(s) missing net assignment."})
            if o_txts > 0:
                signals.append({"severity": "INFO", "source": "raw_anomaly_radar", "code": "OUT_OF_BOARD_SILKSCREEN", "target": f"{o_txts} text(s)", "detail": f"{o_txts} silkscreen text(s) outside board outline."})
            if int(orphan.get("connectors_missing_silkscreen_count", 0) or 0) > 0:
                signals.append({"severity": "INFO", "source": "raw_anomaly_radar", "code": "CONNECTOR_MISSING_SILKSCREEN", "target": f"{orphan.get('connectors_missing_silkscreen_count')} connector(s)", "detail": "Connector(s) missing port silkscreen labels."})
        for ap in raw_radar.get("abnormal_passives") or []:
            if isinstance(ap, dict):
                signals.append({"severity": "WARNING", "source": "raw_anomaly_radar", "code": str(ap.get("reason") or "ABNORMAL_PASSIVE"), "target": str(ap.get("designator") or "-"), "detail": f"{ap.get('value', '')} ({ap.get('detail', '')})".strip()})

    for h in packet.get("pitfall_hints") or []:
        if isinstance(h, dict):
            signals.append({"severity": h.get("severity", "INFO"), "source": "pitfall_hints", "code": h.get("id", "PITFALL"), "target": ", ".join(h.get("designators") or []) or h.get("net_name") or "-", "detail": h.get("title", "")})
    for row in packet.get("spatial_passive_placement_matrix") or []:
        if not isinstance(row, dict):
            continue
        rail = str(row.get("rail") or "")
        for cap in row.get("capacitors") or []:
            nic = cap.get("nearest_active_ic_pin") if isinstance(cap, dict) else None
            if isinstance(nic, dict) and float(nic.get("dist_mm") or 0.0) > 15.0:
                signals.append({"severity": "WARNING", "source": "spatial_matrix", "code": "DISTANT_DECAP_MM", "target": f"{rail}: {cap.get('designator', '?')} -> {nic.get('designator', '?')}", "detail": f"Decoupling cap is {nic.get('dist_mm')} mm from {nic.get('pin_name', '')}"})
        for cl in row.get("clusters") or []:
            if isinstance(cl, dict) and cl.get("distant_headers_over_10mm"):
                signals.append({"severity": "WARNING", "source": "spatial_matrix", "code": "CAP_CLUSTER_DISTANT_HEADER", "target": f"{rail}: {', '.join((cl.get('designators') or [])[:4])}", "detail": f"{cl.get('count')}x {cl.get('value')} cluster >10 mm from {cl.get('distant_headers_over_10mm')}"})

    devs = packet.get("active_device_topology") or []
    loops = packet.get("power_and_analog_loops") or []
    b_prof = packet.get("board_engineering_profile") if isinstance(packet.get("board_engineering_profile"), dict) else {}
    eng_profile = {
        "primary_domain": b_prof.get("primary_domain", "mixed"),
        "detected_domains": list(b_prof.get("detected_domains") or []),
        "checklist": list(b_prof.get("checklist") or []),
        "mcu_or_soc_devices": [f"{d.get('designator')}({d.get('part_name')})" for d in devs if d.get("device_category") == "mcu_soc"][:8],
        "power_regulators": [f"{d.get('designator')}({d.get('part_name')})" for d in devs if d.get("device_category") in ("ldo_regulator", "dcdc_regulator")][:10],
        "primary_power_rails": [lp.get("rail") for lp in loops[:12] if lp.get("rail")],
        "active_device_count": len(devs),
        "power_loop_count": len(loops),
    }
    radar = {"signal_count": len(signals), "signals": signals[:30] if compact else signals, "raw_anomaly_radar": raw_radar if isinstance(raw_radar, dict) else {}}
    return packet, radar, eng_profile


def _summarize_pdn(doc: PcbDocument, *, compact: bool = True) -> dict[str, Any]:
    raw = analyze_pdn_impedance(doc)
    if not compact:
        return raw
    slim_rails: list[dict[str, Any]] = []
    for r in raw.get("rail_list") or []:
        rc = {k: v for k, v in r.items() if k != "frequency_curve"}
        slim_rails.append(rc)
    return {
        "skipped": False,
        "board_speed_profile": raw.get("board_speed_profile"),
        "stackup_name": raw.get("stackup_name"),
        "rails_analyzed": raw.get("rails_analyzed", len(slim_rails)),
        "passed": raw.get("passed", True),
        "critical_count": raw.get("critical_count", 0),
        "warning_count": raw.get("warning_count", 0),
        "primary_rail": raw.get("primary_rail", ""),
        "z_target_ohm": raw.get("z_target_ohm"),
        "max_z_in_band_ohm": raw.get("max_z_in_band_ohm"),
        "max_z_freq_mhz": raw.get("max_z_freq_mhz"),
        "anti_resonance_peaks": raw.get("anti_resonance_peaks", []),
        "rail_list": slim_rails,
        "findings": raw.get("findings", []),
        "runtime_ms": raw.get("runtime_ms"),
    }


def _summarize_thermal(
    doc: PcbDocument,
    *,
    mcad_constraints: dict[str, Any] | str | Path | None = None,
) -> dict[str, Any]:
    rep = run_thermal_mcad_audit(doc, mcad_constraints=mcad_constraints)
    d = rep.to_dict()
    th = d.get("thermal") or {}
    out: dict[str, Any] = {
        "skipped": False,
        "passed": d.get("passed", True),
        "critical_count": d.get("critical_count", 0),
        "warning_count": d.get("warning_count", 0),
        "ambient_temp_c": th.get("ambient_temp_c", 25.0),
        "power_components_evaluated": th.get("power_components_evaluated", 0),
        "peak_tj_c": th.get("peak_tj_c"),
        "peak_designator": th.get("peak_designator", ""),
        "total_power_diss_w": th.get("total_power_diss_w", 0.0),
        "anchor_count": len(d.get("mechanical_anchors") or []),
        "max_top_z_actual_mm": d.get("max_top_z_actual_mm", 0.0),
        "max_bottom_z_actual_mm": d.get("max_bottom_z_actual_mm", 0.0),
        "profiles": th.get("profiles", []),
        "issues": d.get("issues", []),
    }
    if mcad_constraints is not None:
        from .mcad_keepout import load_mcad_constraints

        mcad_issues = [iss for iss in (d.get("issues") or []) if iss.get("category") == "mcad_keepout"]
        mc_crit = sum(1 for iss in mcad_issues if str(iss.get("severity")).upper() == "CRITICAL")
        mc_warn = sum(1 for iss in mcad_issues if str(iss.get("severity")).upper() == "WARNING")
        zones_eval = len(load_mcad_constraints(mcad_constraints).zones)
        out["mcad_keepout"] = {
            "passed": mc_crit == 0,
            "critical_count": mc_crit,
            "warning_count": mc_warn,
            "zones_evaluated": zones_eval,
            "issues": mcad_issues,
            "summary": f"MCAD keepout audit ({zones_eval} zone(s)): {'PASS' if mc_crit == 0 else 'FAIL'} — {mc_crit} CRITICAL, {mc_warn} WARNING.",
        }
    return out


def _summarize_rf(doc: PcbDocument, *, stackup_name: str | None = None) -> dict[str, Any]:
    chains_res = discover_rf_chains(doc, max_hops=6)
    chains = list(chains_res.get("chains") or [])
    hf_chains = [c for c in chains if c.get("chain_category") == "rf_high_freq"]
    if not hf_chains:
        return {
            "skipped": False,
            "is_rf_board": False,
            "status": "non_rf_board",
            "rf_chain_count": 0,
            "chains": [],
            "rf_diagnoses": [],
        }
    diag_nets: list[str] = []
    for ch in hf_chains:
        for n in ch.get("nets") or []:
            nm = str(n.get("net_name") or "") if isinstance(n, dict) else str(n or "")
            if nm and nm not in diag_nets and (doc.net_lines(nm) or doc.net_arcs(nm)):
                diag_nets.append(nm)
    diags = [
        analyze_rf_pcb(doc, net_name=nm, stackup_name=stackup_name).to_dict()
        for nm in diag_nets[:3]
    ]
    return {
        "skipped": False,
        "is_rf_board": True,
        "status": "rf_detected",
        "rf_chain_count": len(hf_chains),
        "chains": hf_chains,
        "rf_diagnoses": diags,
    }


def _archive_raw_track1_draft(
    payload: dict[str, Any],
    report_output_path: str | Path | None = None,
) -> str:
    """Persist unfiltered Track-1 deterministic audit telemetry for traceability without cluttering deliverables."""
    raw_draft = {
        "schema": "rf_pilot_track1_raw_draft_v45",
        "project_name": payload.get("project_name"),
        "project_path": payload.get("project_path"),
        "source_epcb2": payload.get("source_epcb2"),
        "elapsed_ms": payload.get("elapsed_ms"),
        "summary": payload.get("summary"),
        "physical_vitals": payload.get("physical_vitals"),
        "engineering_profile": payload.get("engineering_profile"),
        "preflight": payload.get("preflight"),
        "sch_pcb_parity": payload.get("sch_pcb_parity"),
        "anomaly_radar": payload.get("anomaly_radar"),
        "pdn": payload.get("pdn"),
        "thermal_mcad": payload.get("thermal_mcad"),
        "rf": payload.get("rf"),
    }
    safe_proj = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(payload.get("project_name") or "board")).strip("_") or "board"
    ts_ms = int(time.time() * 1000)
    fallback_dir = Path(tempfile.gettempdir()) / "rf_pilot_track1_drafts"
    if report_output_path:
        try:
            stem = _normalize_report_stem(report_output_path)
            target = stem.parent / "_raw_track1_draft.json"
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(json.dumps(raw_draft, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
            return str(target.resolve())
        except OSError as exc:
            logger.warning("Failed to archive raw Track-1 draft next to report (%s); falling back to temp dir.", exc)
    try:
        fallback_dir.mkdir(parents=True, exist_ok=True)
        target = fallback_dir / f"{safe_proj}_{ts_ms}_raw_track1_draft.json"
        target.write_text(json.dumps(raw_draft, ensure_ascii=False, indent=2), encoding="utf-8", newline="\n")
        return str(target.resolve())
    except OSError as exc:
        logger.warning("Failed to archive raw Track-1 draft in temp dir: %s", exc)
        return ""


def _audit_single_board(
    project_path: str | Path,
    pcb_path: Path,
    sch_root: Path,
    *,
    board_uuid: str | None = None,
    board_name: str | None = None,
    board_info: ProjectBoardInfo | None = None,
    report_output_path: str | Path | None = None,
    stackup_name: str | None = None,
    include_pdn: bool = True,
    include_thermal: bool = True,
    include_rf: bool = True,
    include_supply_chain: bool = True,
    mcad_constraints: dict[str, Any] | str | Path | None = None,
    compact: bool = True,
    archive_raw_draft: bool = True,
) -> dict[str, Any]:
    """Run unified single-board audit on one isolated `PcbDocument` and optionally export `.md` + `.html`."""
    t_total0 = time.perf_counter()
    stage_ms: dict[str, float] = {}

    t0 = time.perf_counter()
    doc = parse_epcb2(
        pcb_path,
        board_uuid=board_info.pcb_uuid if board_info is not None else board_uuid,
        board_name=None if board_info is not None else board_name,
    )
    stage_ms["parse_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    pf_dict = run_preflight_audit(doc).to_dict()
    if board_info is not None:
        pf_dict["project_name"] = board_info.display_name
    stage_ms["preflight_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    parity_dict = _run_sch_pcb_parity(sch_root, doc, compact=compact)
    stage_ms["sch_pcb_parity_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    raw_pkt = build_design_review_packet(doc, compact_for_live=compact)
    review_packet, anomaly_radar, eng_profile = _enhance_review_packet_and_radar(raw_pkt, compact=compact)
    stage_ms["review_packet_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    pdn_summary = _summarize_pdn(doc, compact=compact) if include_pdn else {"skipped": True}
    stage_ms["pdn_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    if include_thermal:
        thermal_summary = _summarize_thermal(doc, mcad_constraints=mcad_constraints)
    elif mcad_constraints is not None:
        from .mcad_keepout import audit_mcad_keepout_constraints

        mcad_k = audit_mcad_keepout_constraints(doc, mcad_constraints)
        thermal_summary = {
            "skipped": False,
            "thermal_skipped": True,
            "passed": bool(mcad_k.get("passed", True)),
            "critical_count": int(mcad_k.get("critical_count", 0)),
            "warning_count": int(mcad_k.get("warning_count", 0)),
            "issues": list(mcad_k.get("issues") or []),
            "mcad_keepout": {
                k: mcad_k.get(k) for k in ("passed", "critical_count", "warning_count", "zones_evaluated", "issues", "summary")
            },
        }
    else:
        thermal_summary = {"skipped": True}
    stage_ms["thermal_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    supply_chain_summary: dict[str, Any] = {"skipped": True}
    if include_supply_chain:
        from .supply_chain_audit import audit_supply_chain

        sc_rep = audit_supply_chain(doc, offline_only=True, allow_live=False, allow_network=False)
        vol_data = sc_rep.get("volume_breakdown")
        supply_chain_summary = {
            "ok": sc_rep.get("ok", True),
            "summary": sc_rep.get("summary"),
            "volume_breakdown": vol_data,
            "volume_costs": vol_data,
            "consolidation_opportunities": (sc_rep.get("consolidation_opportunities") or [])[: (6 if compact else 25)],
            "findings": (sc_rep.get("findings") or [])[: (10 if compact else 50)],
        }
    stage_ms["supply_chain_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    t0 = time.perf_counter()
    rf_summary = _summarize_rf(doc, stackup_name=stackup_name) if include_rf else {"skipped": True}
    stage_ms["rf_ms"] = round((time.perf_counter() - t0) * 1000.0, 2)

    vitals = _compute_physical_vitals(doc, pf_dict, stackup_name=stackup_name)
    if board_info is not None:
        vitals["project_name"] = board_info.display_name
    if isinstance(review_packet.get("board_physical_vitals"), dict):
        vitals["board_physical_vitals"] = review_packet["board_physical_vitals"]
    if pdn_summary.get("board_speed_profile"):
        eng_profile["board_speed_profile"] = pdn_summary["board_speed_profile"]

    findings = pf_dict.get("findings") or []
    crit_cnt = sum(1 for f in findings if str(f.get("severity")).upper() == "CRITICAL")
    warn_cnt = sum(1 for f in findings if str(f.get("severity")).upper() == "WARNING")
    info_cnt = sum(1 for f in findings if str(f.get("severity")).upper() == "INFO")
    conf_crit = int(pf_dict.get("confirmed_critical_count", 0))
    verdict = "ACTION_REQUIRED" if (conf_crit > 0 or crit_cnt > 0 or not thermal_summary.get("passed", True)) else (
        "WARNING" if (warn_cnt > 0 or not pdn_summary.get("passed", True)) else "PASS"
    )
    peak_cnt = sum(len(r.get("anti_resonance_peaks") or []) for r in (pdn_summary.get("rail_list") or []))

    proactive_recs = build_proactive_audit_recommendations(doc, pf_dict, eng_profile, review_packet)
    elapsed_ms = round((time.perf_counter() - t_total0) * 1000.0, 2)
    payload: dict[str, Any] = {
        "ok": True,
        "project_name": vitals["project_name"],
        "project_path": str(project_path),
        "source_epcb2": str(pcb_path),
        "board_uuid": doc.board_uuid or (board_info.board_uuid if board_info else ""),
        "pcb_uuid": doc.doc_uuid or (board_info.pcb_uuid if board_info else ""),
        "board_display_name": board_info.display_name if board_info else (doc.pcb_title or vitals["project_name"]),
        "board_slug": board_info.safe_slug if board_info else "",
        "line_count": len(doc.lines),
        "via_count": len(doc.vias),
        "elapsed_ms": elapsed_ms,
        "stage_timing_ms": stage_ms,
        "summary": {
            "verdict": verdict,
            "bringup_ready": bool(pf_dict.get("bringup_ready", conf_crit == 0)),
            "critical_count": crit_cnt,
            "warning_count": warn_cnt,
            "info_count": info_cnt,
            "confirmed_critical_count": conf_crit,
            "needs_manual_check_count": int(pf_dict.get("needs_manual_check_count", 0)),
            "total_findings": len(findings),
            "sch_pcb_parity_status": str(parity_dict.get("status", "unknown")),
            "pdn_passed": bool(pdn_summary.get("passed", True)),
            "pdn_peak_count": peak_cnt,
            "thermal_passed": bool(thermal_summary.get("passed", True)),
            "peak_tj_c": thermal_summary.get("peak_tj_c"),
            "is_rf_board": bool(rf_summary.get("is_rf_board", False)),
            "proactive_recommendation_count": len(proactive_recs),
        },
        "physical_vitals": vitals,
        "engineering_profile": eng_profile,
        "proactive_recommendations": proactive_recs,
        "preflight": pf_dict,
        "sch_pcb_parity": parity_dict,
        "review_packet": review_packet,
        "anomaly_radar": anomaly_radar,
        "pdn": pdn_summary,
        "thermal_mcad": thermal_summary,
        "rf": rf_summary,
        "supply_chain": supply_chain_summary,
        "raw_draft_path": None,
        "report_paths": None,
    }

    if archive_raw_draft:
        raw_draft_path = _archive_raw_track1_draft(payload, report_output_path=report_output_path)
        payload["raw_draft_path"] = raw_draft_path or None

    if report_output_path:
        report_paths = export_audit_reports(payload, report_output_path)
        if payload.get("raw_draft_path"):
            report_paths["raw_draft_path"] = str(payload["raw_draft_path"])
        payload["report_paths"] = report_paths
    return payload


def audit_board(
    project_path: str | Path,
    *,
    report_output_path: str | Path | None = None,
    stackup_name: str | None = None,
    include_pdn: bool = True,
    include_thermal: bool = True,
    include_rf: bool = True,
    include_supply_chain: bool = True,
    mcad_constraints: dict[str, Any] | str | Path | None = None,
    compact: bool = True,
    archive_raw_draft: bool = True,
    board_uuid: str | None = None,
    board_name: str | None = None,
    audit_all_boards: bool = True,
) -> dict[str, Any]:
    """Run unified single-call board audit and optionally export `.md` + `.html` reports.

    Automatically detects multi-board `.epro2`/`.epru` archives containing >= 2 non-empty `PCB`
    documents: unless `board_uuid`/`board_name` is specified (or `audit_all_boards=False`),
    audits every non-empty board in isolation and exports per-board reports plus a master index.
    """
    pcb_path, sch_root = _resolve_project_targets(project_path)
    if board_uuid is None and board_name is None and audit_all_boards:
        all_boards = list_boards_in_project(pcb_path)
        non_empty = [b for b in all_boards if not b.is_empty]
        if len(non_empty) >= 2:
            t_multi0 = time.perf_counter()
            skipped = [b.to_dict() for b in all_boards if b.is_empty]
            stem = _normalize_report_stem(report_output_path) if report_output_path else None
            board_results: list[dict[str, Any]] = []
            for b in non_empty:
                sub_rep = (stem.parent / b.safe_slug / f"audit_{b.safe_slug}") if stem is not None else None
                res_b = _audit_single_board(
                    project_path,
                    pcb_path,
                    sch_root,
                    board_info=b,
                    report_output_path=sub_rep,
                    stackup_name=stackup_name,
                    include_pdn=include_pdn,
                    include_thermal=include_thermal,
                    include_rf=include_rf,
                    include_supply_chain=include_supply_chain,
                    mcad_constraints=mcad_constraints,
                    compact=compact,
                    archive_raw_draft=archive_raw_draft,
                )
                board_results.append(res_b)

            total_ms = round((time.perf_counter() - t_multi0) * 1000.0, 2)
            crit_tot = sum(int((r.get("summary") or {}).get("critical_count", 0)) for r in board_results)
            conf_tot = sum(int((r.get("summary") or {}).get("confirmed_critical_count", 0)) for r in board_results)
            warn_tot = sum(int((r.get("summary") or {}).get("warning_count", 0)) for r in board_results)
            info_tot = sum(int((r.get("summary") or {}).get("info_count", 0)) for r in board_results)
            find_tot = sum(int((r.get("summary") or {}).get("total_findings", 0)) for r in board_results)
            verdict_all = "ACTION_REQUIRED" if (conf_tot > 0 or crit_tot > 0 or any((r.get("summary") or {}).get("verdict") == "ACTION_REQUIRED" for r in board_results)) else (
                "WARNING" if (warn_tot > 0 or any((r.get("summary") or {}).get("verdict") == "WARNING" for r in board_results)) else "PASS"
            )
            multi_payload: dict[str, Any] = {
                "ok": True,
                "multi_board": True,
                "project_name": Path(project_path).stem if Path(project_path).is_file() else Path(project_path).name,
                "project_path": str(project_path),
                "source_epcb2": str(pcb_path),
                "board_count": len(board_results),
                "skipped_empty_board_count": len(skipped),
                "elapsed_ms": total_ms,
                "per_board_elapsed_ms": {
                    str(r.get("board_display_name") or r.get("project_name")): r.get("elapsed_ms")
                    for r in board_results
                },
                "summary": {
                    "verdict": verdict_all,
                    "bringup_ready": all(bool((r.get("summary") or {}).get("bringup_ready", False)) for r in board_results),
                    "critical_count": crit_tot,
                    "confirmed_critical_count": conf_tot,
                    "warning_count": warn_tot,
                    "info_count": info_tot,
                    "total_findings": find_tot,
                    "boards_audited": len(board_results),
                    "boards_skipped_empty": len(skipped),
                },
                "boards": board_results,
                "skipped_boards": skipped,
                "report_paths": None,
            }
            if report_output_path:
                multi_payload["report_paths"] = export_multiboard_summary_reports(multi_payload, report_output_path)
            return multi_payload

    return _audit_single_board(
        project_path,
        pcb_path,
        sch_root,
        board_uuid=board_uuid,
        board_name=board_name,
        report_output_path=report_output_path,
        stackup_name=stackup_name,
        include_pdn=include_pdn,
        include_thermal=include_thermal,
        include_rf=include_rf,
        include_supply_chain=include_supply_chain,
        mcad_constraints=mcad_constraints,
        compact=compact,
        archive_raw_draft=archive_raw_draft,
    )
