"""Global Unified Post-Edit 86-Rule + Native DRC Self-Healing Quality Gate.

Single source of truth middleware invoked at the delivery gate of EVERY PCB-mutating engine
(`add_subcircuit` / `interface_expansion`, `power_topology`, `layer_upgrade`, `layout_router`,
and `cross_pkg_upgrade`):

1. Sanitizes EasyEDA Pro v4.1 serializer quirks (`PRIMITIVE.display`, `NO_CONNECT`, LF newlines);
2. Runs official `lceda-pro` `format validate` + headless repour + native `DRC` (and optional `ERC`)
   or offline Shapely exact clearance audit when offline;
3. Runs all 86 deterministic `preflight_check` rules + auto-discovered differential-pair physics audit;
4. Automatically self-heals every deterministically fixable defect (up to `max_rounds=2`, zero infinite loops):
   - `SILKSCREEN_OUT_OF_BOARD` / `SILKSCREEN_OVERLAP_PAD` -> `auto_place_clean_silkscreen`
   - `POUR_COVERAGE_ANOMALY` -> expand declared pour contour to board inset minus `PROHIBIT`
   - `BOARD_EDGE_RADIATION_NO_FENCE` -> collision-safe perimeter `SUTURE` GND fence vias
   - `POWER_TRUNK_NECKDOWN` / `POWER_TRUNK_TOO_NARROW` -> IPC-2152 collision-safe widening
   - `MISSING_RETURN_VIA` -> `<= 54 mil` companion GND return via
   - `DIFF_PAIR_LENGTH_SKEW` -> collision-safe 45° serpentine length tuning
   - `DRC_CLEARANCE > 0` (native or offline) -> transactional rip-up & reroute at `7.5 mil` (auto-restores original copper on failure)
5. Re-repours & re-verifies cleanly, logging transparent before/after `self_heal_rounds`, `audit_warnings`, and honest `remaining_findings`.
"""

from __future__ import annotations

import json
import math
import shutil
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import is_ground_net_name, line_to_geometry, pad_to_geometry, parse_complex_polygon
from ..eprj3.parser import LinePrimitive, PcbDocument, SafeEpcb2Patcher, ViaPrimitive, parse_epcb2
from .constraints import extract_board_constraints
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    _rip_up_committed_net,
    auto_place_clean_silkscreen,
    tune_diff_pair_length_serpentine,
)
from .preflight import run_preflight_audit


_AUTO_HEALABLE_PREFLIGHT_CODES: frozenset[str] = frozenset(
    {
        "SILKSCREEN_OUT_OF_BOARD",
        "SILKSCREEN_OVERLAP_PAD",
        "POUR_COVERAGE_ANOMALY",
        "BOARD_EDGE_RADIATION_NO_FENCE",
        "BOARD_EDGE_RADIATION",
        "POWER_TRUNK_NECKDOWN",
        "POWER_TRUNK_TOO_NARROW",
        "DIFF_PAIR_LENGTH_SKEW",
    }
)


def transactional_ripup_and_reroute_net(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    router: PhysicsAwareAStarRouter,
    net_name: str,
    *,
    trace_width_mil: float = 7.5,
    high_speed: bool = False,
) -> dict[str, Any]:
    """Transactionally rip up `net_name`'s lines & vias and reroute; restores exact original copper if reroute fails."""
    saved_lines = [
        {
            "layer_id": int(ln.layer_id),
            "start_x": float(ln.start_x),
            "start_y": float(ln.start_y),
            "end_x": float(ln.end_x),
            "end_y": float(ln.end_y),
            "width": float(ln.width),
        }
        for ln in doc.lines.values()
        if ln.net_name == net_name
    ]
    saved_vias = [
        {
            "x": float(vv.center_x),
            "y": float(vv.center_y),
            "hole_diameter": float(vv.hole_diameter),
            "via_diameter": float(vv.via_diameter),
            "via_type": str(getattr(vv, "via_type", "NORMAL") or "NORMAL"),
        }
        for vv in doc.vias.values()
        if vv.net_name == net_name
    ]

    for lid, ln in list(doc.lines.items()):
        if ln.net_name == net_name:
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
    for vid, vv in list(doc.vias.items()):
        if vv.net_name == net_name:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)
    router._spatial_rev = (-1, -1, -1, -1)

    rr = router.route_net_steiner(net_name, patcher, trace_width_mil=trace_width_mil, high_speed=high_speed)
    if rr.get("routed"):
        router._spatial_rev = (-1, -1, -1, -1)
        return {
            "routed": True,
            "rolled_back": False,
            "route": rr,
            "restored_lines": 0,
            "restored_vias": 0,
        }

    # Rollback: remove any partial segments/vias committed during failed Steiner attempt, then restore original copper!
    _rip_up_committed_net(doc, patcher, rr)
    for lid, ln in list(doc.lines.items()):
        if ln.net_name == net_name:
            patcher.delete_line(lid)
            doc.lines.pop(lid, None)
    for vid, vv in list(doc.vias.items()):
        if vv.net_name == net_name:
            patcher.delete_via(vid)
            doc.vias.pop(vid, None)

    for sl in saved_lines:
        new_lid = patcher.add_line(
            net_name=net_name,
            layer_id=sl["layer_id"],
            start_x=sl["start_x"],
            start_y=sl["start_y"],
            end_x=sl["end_x"],
            end_y=sl["end_y"],
            width=sl["width"],
        )
        if new_lid not in doc.lines:
            doc.lines[new_lid] = LinePrimitive(
                id=new_lid,
                ticket=patcher._next_ticket,
                net_name=net_name,
                layer_id=sl["layer_id"],
                start_x=sl["start_x"],
                start_y=sl["start_y"],
                end_x=sl["end_x"],
                end_y=sl["end_y"],
                width=sl["width"],
            )
    for sv in saved_vias:
        new_vid = patcher.add_via(
            sv["x"],
            sv["y"],
            net_name=net_name,
            hole_diameter=sv["hole_diameter"],
            via_diameter=sv["via_diameter"],
            via_type=sv["via_type"],
        )
        if new_vid not in doc.vias:
            doc.vias[new_vid] = ViaPrimitive(
                id=new_vid,
                ticket=patcher._next_ticket,
                net_name=net_name,
                center_x=sv["x"],
                center_y=sv["y"],
                hole_diameter=sv["hole_diameter"],
                via_diameter=sv["via_diameter"],
                via_type=sv["via_type"],
            )
    router._spatial_rev = (-1, -1, -1, -1)
    return {
        "routed": False,
        "rolled_back": True,
        "route": rr,
        "restored_lines": len(saved_lines),
        "restored_vias": len(saved_vias),
    }


def sanitize_v3_schema_files(sch_file: Path | None, pcb_file: Path | None) -> None:
    """Fix minor EasyEDA Pro v4.1 serializer omissions so `lceda-pro format validate` reports 0 schema errors (LF)."""
    if sch_file is not None and sch_file.is_file():
        out_sch: list[str] = []
        raw_bytes = sch_file.read_bytes()
        changed = b"\r\n" in raw_bytes
        for raw in raw_bytes.decode("utf-8").splitlines():
            if "||" in raw and ('"NO_CONNECT"' in raw or '"type":"TEXT"' in raw):
                h, rest = raw.split("||", 1)
                tail = "|" if rest.endswith("|") else ""  # the last record of a file has no trailing `|`
                try:
                    hd = json.loads(h)
                    body = json.loads(rest.removesuffix("|"))
                    is_nc = hd.get("type") == "ATTR" and isinstance(body, dict) and body.get("key") == "NO_CONNECT"
                    # Page-level TEXT saved by v4.1.140 lacks the required `strikeout` (symbol TEXT has partId)
                    is_page_text = hd.get("type") == "TEXT" and isinstance(body, dict) and "partId" not in body and "strikeout" not in body
                    if is_nc:
                        body.setdefault("keyVisible", False)
                        body.setdefault("valueVisible", False)
                        body.setdefault("rotation", 0)
                        for nullable_k in ("align", "color", "fillColor", "fontFamily", "fontSize", "fontWeight", "italic", "underline"):
                            body.setdefault(nullable_k, None)
                    if is_page_text:
                        body["strikeout"] = False
                    if is_nc or is_page_text:
                        out_sch.append(f"{h}||{json.dumps(body, ensure_ascii=False, separators=(',', ':'))}{tail}")
                        changed = True
                        continue
                except Exception:
                    pass
            out_sch.append(raw)
        if changed:
            sch_file.write_bytes(("\n".join(out_sch) + "\n").encode("utf-8"))

    if pcb_file is not None and pcb_file.is_file():
        raw_bytes = pcb_file.read_bytes()
        lines = raw_bytes.decode("utf-8").splitlines()
        deleted_pours: set[str] = set()
        for raw in lines:
            if "|||" in raw and '"type":"POUR"' in raw:
                try:
                    hd = json.loads(raw.split("|||", 1)[0])
                    if hd.get("type") == "POUR" and hd.get("id"):
                        deleted_pours.add(str(hd["id"]))
                except Exception:
                    pass
        out_pcb: list[str] = []
        changed = b"\r\n" in raw_bytes
        for raw in lines:
            if "||" not in raw:
                out_pcb.append(raw)
                continue
            h, rest = raw.split("||", 1)
            if rest.strip() == "|":
                out_pcb.append(raw)
                continue
            try:
                hd = json.loads(h)
            except Exception:
                out_pcb.append(raw)
                continue
            t = hd.get("type")
            if t == "PRIMITIVE" and rest.endswith("|"):
                try:
                    body = json.loads(rest[:-1])
                    if isinstance(body, dict) and "display" not in body:
                        body["display"] = True
                        out_pcb.append(f"{h}||{json.dumps(body, ensure_ascii=False, separators=(',', ':'))}|")
                        changed = True
                        continue
                except Exception:
                    pass
            elif t == "POURED" and deleted_pours:
                pid_raw = str(hd.get("id") or "")
                if any(f'"{dp}"' in pid_raw for dp in deleted_pours):
                    changed = True
                    continue
            out_pcb.append(raw)
        if changed:
            pcb_file.write_bytes(("\n".join(out_pcb) + "\n").encode("utf-8"))


def _offline_clearance_violation_points(
    doc: PcbDocument,
    *,
    min_clearance_mil: float = 5.8,
) -> list[tuple[float, float, str]]:
    """Fast Shapely foreign-copper clearance audit returning `[(x, y, offending_net), ...]` for outer layers."""
    lines_l12 = [ln for ln in doc.lines.values() if ln.layer_id in (1, 2) and ln.net_name]
    pads_all = list(doc.pads.values())
    if not lines_l12:
        return []

    pad_geoms = [(p, pad_to_geometry(p)) for p in pads_all]
    line_geoms = [(ln, line_to_geometry(ln)) for ln in lines_l12]
    hits: list[tuple[float, float, str]] = []
    seen_nets: set[str] = set()

    # Check LINE vs foreign PAD and LINE vs foreign LINE
    for ln, lg in line_geoms:
        if ln.net_name in seen_nets:
            continue
        un = ln.net_name.strip().upper()
        # vs pads
        for p, pg in pad_geoms:
            if p.layer_id not in (12, ln.layer_id):
                continue
            if p.net_name and p.net_name.strip().upper() == un:
                continue
            if lg.distance(pg) < min_clearance_mil:
                hits.append((round(0.5 * (ln.start_x + ln.end_x), 1), round(0.5 * (ln.start_y + ln.end_y), 1), ln.net_name))
                seen_nets.add(ln.net_name)
                break
        if ln.net_name in seen_nets:
            continue
        # vs foreign lines on same layer
        for ln2, lg2 in line_geoms:
            if ln2.id == ln.id or ln2.layer_id != ln.layer_id:
                continue
            if ln2.net_name.strip().upper() == un:
                continue
            if lg.distance(lg2) < min_clearance_mil:
                hits.append((round(0.5 * (ln.start_x + ln.end_x), 1), round(0.5 * (ln.start_y + ln.end_y), 1), ln.net_name))
                seen_nets.add(ln.net_name)
                break
    return hits


def _extract_native_drc_clearance_points(drc_raw: dict[str, Any] | None) -> list[tuple[float, float]]:
    """Recursively scan EasyEDA native `drcDetail` tree for clearance error `(x, y)` mil coordinates."""
    pts: list[tuple[float, float]] = []

    def _walk(node: Any, in_clearance: bool = False) -> None:
        if isinstance(node, dict):
            title = str(node.get("title") or node.get("name") or node.get("ruleName") or "").lower()
            is_clr = in_clearance or ("clearance" in title or "间距" in title)
            if is_clr:
                x = node.get("x") if node.get("x") is not None else node.get("centerX")
                y = node.get("y") if node.get("y") is not None else node.get("centerY")
                if isinstance(x, (int, float)) and isinstance(y, (int, float)):
                    pts.append((float(x), float(y)))
            for k in ("children", "items", "errors", "list", "drcDetail"):
                if k in node and isinstance(node[k], list):
                    for ch in node[k]:
                        _walk(ch, is_clr)
        elif isinstance(node, list):
            for ch in node:
                _walk(ch, in_clearance)

    if drc_raw:
        _walk(drc_raw, False)
    return pts


def verify_and_self_heal_pcb(
    project_dir: str | Path,
    *,
    validate_erc_drc: bool = True,
    run_erc: bool = False,
    max_rounds: int = 2,
    inner_gnd_layer: int | None = None,
    inner_pwr_layer: int | None = None,
    min_clearance_mil: float = 7.5,
    protected_nets: set[str] | None = None,
    auto_heal_silkscreen: bool = True,
    auto_heal_pour: bool = False,
    auto_heal_edge_vias: bool = True,
    auto_heal_power_width: bool = True,
    auto_heal_diff_pairs: bool = True,
    auto_heal_decoupling: bool = True,
    auto_heal_drc_clearance: bool = True,
) -> dict[str, Any]:
    """Universal post-edit 86-rule + native DRC verification & automatic self-healing delivery gate."""
    proj_dir = Path(project_dir)
    eprj3_path = next(proj_dir.glob("*.eprj3"), None)
    pcb_file = next(proj_dir.rglob("*.epcb2"), None)
    sch_file = next(proj_dir.rglob("*.esch2"), None)
    if pcb_file is None:
        raise FileNotFoundError(f"未在 {proj_dir} 中找到 .epcb2 文件")

    sanitize_v3_schema_files(sch_file, pcb_file)
    has_lceda = bool(validate_erc_drc and detect_lceda_executable() is not None)
    cli = LcedaCli() if has_lceda else None

    self_heal_rounds: list[dict[str, Any]] = []
    audit_warnings: list[str] = []
    validation: dict[str, Any] = {
        "format_ok": True,
        "sch_format_errors": 0,
        "pcb_format_errors": 0,
        "erc_ran": False,
        "erc_passed": True,
        "erc_errors": 0,
        "drc_ran": False,
        "drc_passed": False,
        "drc_clearance": 0,
        "drc_total": 0,
        "offline_clearance_count": 0,
    }
    pf_findings: list[dict[str, Any]] = []
    diff_pair_audit: list[dict[str, Any]] = []
    protected_u = {n.strip().upper() for n in (protected_nets or set()) if n}

    native_drc_runs = 0
    total_round_cap = max(1, int(max_rounds)) + (1 if cli is not None else 0)
    for r_idx in range(1, total_round_cap + 1):
        sanitize_v3_schema_files(sch_file, pcb_file)
        drc_raw_dict: dict[str, Any] | None = None
        round_warnings: list[str] = []

        def _record_warn(msg: str) -> None:
            round_warnings.append(msg)
            if msg not in audit_warnings:
                audit_warnings.append(msg)

        def _audit_offline() -> tuple[
            PcbDocument,
            int | None,
            int | None,
            Any,
            list[dict[str, Any]],
            int,
            int,
            list[dict[str, Any]],
            list[str],
            list[str],
            list[tuple[float, float, str]],
            set[str],
        ]:
            d = parse_epcb2(pcb_file)
            cu = d.copper_layer_ids()
            eg = inner_gnd_layer if inner_gnd_layer is not None else (
                next((l for l in cu if l not in (1, 2)), None)
                or next((pr.layer_id for pr in d.pours.values() if pr.layer_id not in (1, 2) and is_ground_net_name(pr.net_name)), None)
            )
            ep = inner_pwr_layer if inner_pwr_layer is not None else (
                next((l for l in cu if l not in (1, 2, eg)), None)
                or next((pr.layer_id for pr in d.pours.values() if pr.layer_id not in (1, 2, eg)), None)
            )
            cs = extract_board_constraints(d)
            pr = run_preflight_audit(d)
            pff = list(pr.to_dict().get("findings") or [])
            cc = sum(1 for f in pff if str(f.get("severity")).upper() == "CRITICAL")
            wc = sum(1 for f in pff if str(f.get("severity")).upper() == "WARNING")
            dpa: list[dict[str, Any]] = []
            mrp: list[str] = []
            skp: list[str] = []
            for dp in cs.diff_pairs:
                try:
                    dr = analyze_diff_pair(
                        d, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz
                    )
                    mr = sum(1 for df in dr.defects if df.code == "MISSING_RETURN_VIA")
                    if mr > 0:
                        mrp.append(f"{dp.pos_net}/{dp.neg_net}")
                    if dr.length_skew_mil > dp.max_skew_mil:
                        skp.append(f"{dp.pos_net}/{dp.neg_net}")
                    dpa.append(
                        {
                            "pair": f"{dp.pos_net}/{dp.neg_net}",
                            "zdiff_ohm": round(dr.z_diff_ohm, 2),
                            "skew_mil": round(dr.length_skew_mil, 2),
                            "missing_return_via": mr,
                            "score": dr.health_score,
                        }
                    )
                except Exception as exc:
                    _record_warn(f"diff_pair_audit({dp.pos_net}/{dp.neg_net}): {type(exc).__name__}: {exc}")
            och = _offline_clearance_violation_points(d, min_clearance_mil=5.8)
            fc = {str(f.get("code")) for f in pff} & _AUTO_HEALABLE_PREFLIGHT_CODES
            if not auto_heal_silkscreen:
                fc -= {"SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD"}
            if not auto_heal_pour:
                fc.discard("POUR_COVERAGE_ANOMALY")
            if not auto_heal_edge_vias:
                fc -= {"BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"}
            if not auto_heal_power_width:
                fc -= {"POWER_TRUNK_NECKDOWN", "POWER_TRUNK_TOO_NARROW"}
            if not auto_heal_diff_pairs:
                fc.discard("DIFF_PAIR_LENGTH_SKEW")
                mrp = []
                skp = []
            return d, eg, ep, cs, pff, cc, wc, dpa, mrp, skp, och, fc

        # Fast offline 86-rule + diff-pair + Shapely audit FIRST (<0.2s) before invoking heavy lceda-pro!
        doc, eff_gnd_l, eff_pwr_l, cset, pf_findings, crit_cnt, warn_cnt, diff_pair_audit, missing_ret_pairs, skew_pairs, offline_clr_hits, fixable_codes = _audit_offline()
        validation["offline_clearance_count"] = len(offline_clr_hits)
        offline_needs_heal = bool(
            fixable_codes or missing_ret_pairs or skew_pairs or (auto_heal_drc_clearance and len(offline_clr_hits) > 0)
        )

        # Invoke official lceda-pro when offline checks are already clean, or on the final round (at most 2 native passes)
        run_native_now = (cli is not None) and (not offline_needs_heal or r_idx >= int(max_rounds)) and native_drc_runs < 2
        if run_native_now:
            native_drc_runs += 1
            fv_pcb = cli.format_validate(pcb_file)
            fv_sch = cli.format_validate(sch_file) if sch_file else None
            validation["pcb_format_errors"] = fv_pcb.error_count
            validation["sch_format_errors"] = fv_sch.error_count if fv_sch else 0
            validation["format_ok"] = fv_pcb.ok and (fv_sch.ok if fv_sch else True)
            if run_erc and sch_file is not None and eprj3_path is not None and (fv_sch is None or fv_sch.ok):
                try:
                    erc = cli.run_native_erc(eprj3_path, headless=True)
                    validation.update({"erc_ran": erc.ran, "erc_passed": erc.passed, "erc_errors": erc.error_count})
                except Exception as exc:
                    _record_warn(f"run_native_erc: {type(exc).__name__}: {exc}")
            if fv_pcb.ok and eprj3_path is not None:
                drc = cli.run_native_drc(eprj3_path, headless=True, rebuild_copper=True, save_after_rebuild=True)
                sanitize_v3_schema_files(sch_file, pcb_file)
                drc_raw_dict = drc.raw if isinstance(drc.raw, dict) else None
                validation.update(
                    {
                        "drc_ran": drc.ran,
                        "drc_passed": drc.passed,
                        "drc_clearance": drc.clearance_error_count,
                        "drc_total": drc.total_leaf_errors,
                    }
                )
                # Refresh post-repour preflight metrics
                doc, eff_gnd_l, eff_pwr_l, cset, pf_findings, crit_cnt, warn_cnt, diff_pair_audit, missing_ret_pairs, skew_pairs, offline_clr_hits, fixable_codes = _audit_offline()
                validation["offline_clearance_count"] = len(offline_clr_hits)

        has_drc_clearance = (validation["drc_clearance"] > 0) or (not validation["drc_ran"] and len(offline_clr_hits) > 0)
        needs_heal = bool(fixable_codes or missing_ret_pairs or skew_pairs or (auto_heal_drc_clearance and has_drc_clearance))
        round_rec: dict[str, Any] = {
            "round": r_idx,
            "critical_count": crit_cnt,
            "warning_count": warn_cnt,
            "drc_clearance": validation["drc_clearance"],
            "drc_total": validation["drc_total"],
            "offline_clearance_count": len(offline_clr_hits),
            "fixable_codes_seen": sorted(
                fixable_codes
                | ({"MISSING_RETURN_VIA"} if missing_ret_pairs else set())
                | ({"DRC_CLEARANCE"} if (auto_heal_drc_clearance and has_drc_clearance) else set())
            ),
            "repairs_applied": [],
            "audit_warnings": round_warnings,
            "converged": not needs_heal,
        }
        self_heal_rounds.append(round_rec)
        # Stop when converged (and native DRC already ran if enabled), or when we hit the round cap
        if (not needs_heal and (cli is None or native_drc_runs > 0)) or r_idx >= total_round_cap or (cli is None and r_idx >= int(max_rounds)):
            break
        if not needs_heal:
            continue

        # ---- Execute Deterministic Self-Healing Repairs ----
        heal_patcher = SafeEpcb2Patcher(doc)
        repairs: list[str] = []

        # 1. Silkscreen out-of-board / overlap pad
        if fixable_codes & {"SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD"}:
            s_fix = auto_place_clean_silkscreen(doc, heal_patcher, board_margin_mil=10.0, pad_margin_mil=4.0, label_gap_mil=8.5)
            if s_fix["relocated_count"] > 0:
                repairs.append(f"relocated {s_fix['relocated_count']} silkscreen label(s)")

        # 2. Pour coverage anomaly -> expand declared pour contour to board inset minus PROHIBIT
        if "POUR_COVERAGE_ANOMALY" in fixable_codes:
            bpoly = _board_bounds_polygon(doc)
            if bpoly is not None and not bpoly.is_empty:
                bx0, by0, bx1, by1 = bpoly.bounds
                full_rect = [(bx0 + 18.0, by0 + 18.0), (bx1 - 18.0, by0 + 18.0), (bx1 - 18.0, by1 - 18.0), (bx0 + 18.0, by1 - 18.0), (bx0 + 18.0, by0 + 18.0)]
                bad_layers = {int((f.get("metrics") or {}).get("layer_id", 0)) for f in pf_findings if f.get("code") == "POUR_COVERAGE_ANOMALY"}
                for pr in list(doc.pours.values()):
                    if pr.layer_id in bad_layers:
                        try:
                            heal_patcher.reshape_pour(pr, full_rect, outline_inset_mil=18.0)
                            repairs.append(f"expanded L{pr.layer_id} pour {pr.name or pr.id} to full board minus PROHIBIT")
                        except Exception as exc:
                            _record_warn(f"reshape_pour({pr.id}): {type(exc).__name__}: {exc}")

        # 3. Board-edge HS radiation -> collision-safe outer perimeter SUTURE GND shielding fence vias
        has_any_gnd_plane = eff_gnd_l is not None or any(is_ground_net_name(pr.net_name) for pr in doc.pours.values())
        if (fixable_codes & {"BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"}) and has_any_gnd_plane:
            bpoly = _board_bounds_polygon(doc)
            if bpoly is not None and not bpoly.is_empty:
                bx0, by0, bx1, by1 = bpoly.bounds
                edge_cands: list[tuple[float, float]] = []
                for f in pf_findings:
                    if f.get("code") not in ("BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"):
                        continue
                    f_lid = str((f.get("metrics") or {}).get("line_id") or "")
                    flagged_ln = doc.lines.get(f_lid) if f_lid else None
                    sample_pts: list[tuple[float, float]] = []
                    if flagged_ln is not None:
                        seg_ls = LineString([(flagged_ln.start_x, flagged_ln.start_y), (flagged_ln.end_x, flagged_ln.end_y)])
                        n_sp = max(2, int(seg_ls.length / 65.0) + 1)
                        for k_s in range(n_sp):
                            sp_pt = seg_ls.interpolate((k_s / max(n_sp - 1, 1)) * seg_ls.length)
                            sample_pts.append((float(sp_pt.x), float(sp_pt.y)))
                    elif f.get("location_mil"):
                        lx0, ly0 = float(f["location_mil"][0]), float(f["location_mil"][1])
                        for delta in (-140.0, -70.0, 0.0, 70.0, 140.0):
                            if min(abs(lx0 - bx0), abs(lx0 - bx1)) <= min(abs(ly0 - by0), abs(ly0 - by1)):
                                sample_pts.append((lx0, ly0 + delta))
                            else:
                                sample_pts.append((lx0 + delta, ly0))
                    for lx, ly in sample_pts:
                        for inset in (19.0, 23.0, 38.0):
                            if min(abs(lx - bx0), abs(lx - bx1)) <= min(abs(ly - by0), abs(ly - by1)):
                                ex = bx0 + inset if abs(lx - bx0) <= abs(lx - bx1) else bx1 - inset
                                edge_cands.append((round(ex, 1), round(max(by0 + 25.0, min(by1 - 25.0, ly)), 1)))
                            else:
                                ey = by0 + inset if abs(ly - by0) <= abs(ly - by1) else by1 - inset
                                edge_cands.append((round(max(bx0 + 25.0, min(bx1 - 25.0, lx)), 1), round(ey, 1)))
                check_lids = [lid for lid in (1, 2, eff_gnd_l, eff_pwr_l) if lid is not None]
                f_obs_e = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in check_lids]
                added_edge = 0
                placed_xy: list[tuple[float, float]] = [(ev.center_x, ev.center_y) for ev in doc.vias.values()]
                for ex, ey in edge_cands:
                    pt = Point(ex, ey)
                    if any(pad_to_geometry(op).buffer(17.0).contains(pt) for op in doc.pads.values()):
                        continue
                    if any(not o.is_empty and pt.buffer(16.5).intersects(o) for o in f_obs_e):
                        continue
                    if any(math.hypot(ex - vx0, ey - vy0) < 34.0 for vx0, vy0 in placed_xy):
                        continue
                    heal_patcher.add_via(ex, ey, net_name="GND", hole_diameter=12.0, via_diameter=20.0, via_type="SUTURE")
                    placed_xy.append((ex, ey))
                    added_edge += 1
                if added_edge > 0:
                    repairs.append(f"added {added_edge} board-edge SUTURE GND shielding via(s)")

        # 4. Skinny power trunk -> IPC-2152 collision-safe widening
        if fixable_codes & {"POWER_TRUNK_NECKDOWN", "POWER_TRUNK_TOO_NARROW"}:
            widened_cnt = 0
            for f in pf_findings:
                if f.get("code") in ("POWER_TRUNK_NECKDOWN", "POWER_TRUNK_TOO_NARROW") and f.get("net_name"):
                    pnet = str(f["net_name"])
                    target_w = float(cset.power_min_widths_mil.get(pnet) or (f.get("metrics") or {}).get("recommended_min_width_mil") or 18.0)
                    for ln in list(doc.lines.values()):
                        if ln.net_name.upper() == pnet.upper() and ln.width < target_w - 0.5:
                            f_obs_w = _build_foreign_obstacles(doc, {pnet}, ln.layer_id)
                            ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                            ls_buf = ls.buffer(target_w / 2.0 + 6.5)
                            hits_prohibit = False
                            for reg in doc.regions.values():
                                if reg.region_type == "PROHIBIT" and reg.layer_id in (ln.layer_id, 12):
                                    rp = parse_complex_polygon(reg.path)
                                    if rp is not None and not rp.is_empty and ls_buf.intersects(rp):
                                        hits_prohibit = True
                                        break
                            if not hits_prohibit and (f_obs_w is None or f_obs_w.is_empty or not ls_buf.intersects(f_obs_w)):
                                heal_patcher.update_line(ln, width=target_w)
                                ln.width = target_w
                                widened_cnt += 1
            if widened_cnt > 0:
                repairs.append(f"widened {widened_cnt} skinny power trunk segment(s) to IPC-2152 spec")

        # 5. Diff-pair companion return GND vias & 45° serpentine skew healing
        if missing_ret_pairs or skew_pairs or ("DIFF_PAIR_LENGTH_SKEW" in fixable_codes):
            dp_router = PhysicsAwareAStarRouter(
                doc, grid_mil=5.0, routing_layers=(1, 2), ref_gnd_layer=eff_gnd_l, min_clearance_mil=6.5
            )
            for dp in cset.diff_pairs:
                try:
                    dr_h = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
                    for d_it in dr_h.defects:
                        if d_it.code == "MISSING_RETURN_VIA" and d_it.location_mil is not None:
                            rv = dp_router.place_companion_return_gnd_via(heal_patcher, d_it.location_mil, max_dist_mil=54.0)
                            if rv is not None:
                                repairs.append(f"{dp.pos_net}/{dp.neg_net}: added return GND via @({rv['x']},{rv['y']})")
                    if dr_h.length_skew_mil > dp.max_skew_mil:
                        st_h = tune_diff_pair_length_serpentine(
                            doc, heal_patcher, dp.pos_net, dp.neg_net, max_skew_mil=dp.max_skew_mil, min_clearance_mil=6.5, pair_gap_mil=dp.spacing_mil
                        )
                        if st_h.get("applied"):
                            repairs.append(f"{dp.pos_net}/{dp.neg_net}: serpentine skew {st_h['skew_before_mil']}->{st_h['skew_after_mil']}mil")
                except Exception as exc:
                    _record_warn(f"diff_pair_heal({dp.pos_net}/{dp.neg_net}): {type(exc).__name__}: {exc}")

        # 6. DRC clearance errors (native or offline) -> transactional rip-up & reroute offending non-locked tracks at 7.5mil!
        if auto_heal_drc_clearance and has_drc_clearance:
            locked_u = cset.diff_net_names_upper() | protected_u
            offending_nets: list[str] = []
            for _, _, onet in offline_clr_hits:
                if onet and not is_ground_net_name(onet) and onet.upper() not in locked_u and onet not in offending_nets:
                    offending_nets.append(onet)
            for dx, dy in _extract_native_drc_clearance_points(drc_raw_dict)[:6]:
                pt_d = Point(dx, dy)
                for ln in doc.lines.values():
                    if (
                        ln.net_name
                        and not is_ground_net_name(ln.net_name)
                        and ln.net_name.upper() not in locked_u
                        and ln.net_name not in offending_nets
                        and LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(pt_d) < 40.0
                    ):
                        offending_nets.append(ln.net_name)
                        if len(offending_nets) >= 6:
                            break
            if offending_nets:
                drc_router = PhysicsAwareAStarRouter(
                    doc,
                    grid_mil=10.0,
                    routing_layers=(1, 2),
                    ref_gnd_layer=eff_gnd_l,
                    min_clearance_mil=max(7.5, float(min_clearance_mil)),
                    via_hole_mil=12.0,
                    via_dia_mil=22.0,
                )
                for onet in offending_nets[:6]:
                    old_widths = [ln.width for ln in doc.lines.values() if ln.net_name == onet]
                    target_w = min(old_widths) if old_widths else 7.5
                    target_w = max(6.0, min(target_w, 10.0))
                    tx_res = transactional_ripup_and_reroute_net(
                        doc,
                        heal_patcher,
                        drc_router,
                        onet,
                        trace_width_mil=target_w,
                        high_speed=False,
                    )
                    if tx_res["routed"]:
                        repairs.append(f"DRC rip-up & rerouted offending net {onet} at {max(7.5, float(min_clearance_mil))}mil clearance")
                    else:
                        _record_warn(
                            f"drc_reroute_rollback({onet}): reroute failed, restored {tx_res['restored_lines']} line(s) and {tx_res['restored_vias']} via(s)"
                        )

        round_rec["repairs_applied"] = repairs
        if not repairs:
            if cli is not None and native_drc_runs == 0:
                continue
            break

        # Atomically write repaired project & re-enter next verification round
        heal_tmp = proj_dir.parent / f"_{proj_dir.name}_heal_tmp"
        if heal_tmp.exists():
            shutil.rmtree(heal_tmp)
        heal_patcher.write_to_project(heal_tmp)
        shutil.rmtree(proj_dir)
        shutil.move(str(heal_tmp), str(proj_dir))
        eprj3_path = next(proj_dir.glob("*.eprj3"), None)
        pcb_file = next(proj_dir.rglob("*.epcb2"), None)
        sch_file = next(proj_dir.rglob("*.esch2"), None)
        sanitize_v3_schema_files(sch_file, pcb_file)

    crit_final = sum(1 for f in pf_findings if str(f.get("severity")).upper() == "CRITICAL")
    warn_final = sum(1 for f in pf_findings if str(f.get("severity")).upper() == "WARNING")
    return {
        "validation": validation,
        "preflight": {
            "critical_count": crit_final,
            "warning_count": warn_final,
            "total_findings": len(pf_findings),
            "top_findings": [
                {
                    "severity": f.get("severity"),
                    "code": f.get("code"),
                    "message": str(f.get("message") or f.get("summary") or "")[:140],
                }
                for f in pf_findings[:12]
            ],
        },
        "diff_pair_audit": diff_pair_audit,
        "audit_warnings": audit_warnings,
        "self_heal_rounds": self_heal_rounds,
        "converged": bool(self_heal_rounds and self_heal_rounds[-1].get("converged")),
        "remaining_findings": [
            {
                "severity": f.get("severity"),
                "code": f.get("code"),
                "message": str(f.get("message") or f.get("summary") or "")[:140],
            }
            for f in pf_findings
            if str(f.get("severity")).upper() in ("CRITICAL", "WARNING")
        ],
    }
