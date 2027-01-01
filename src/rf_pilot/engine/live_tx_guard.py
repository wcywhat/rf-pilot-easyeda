"""Native EasyEDA Rules Sync, Dual-Hash Concurrency Lock & Centerline Readback Guard.

Provides deterministic transaction-safety primitives for live EasyEDA Pro bridge
execution (`lceda_live_canvas.py`) and offline verification:
1. Bidirectional Native Rules Sync (`build_native_rules_sync_payload`, `verify_native_rules_readback`)
2. Dual-Hash Optimistic Concurrency Lock & Atomic `CommandGroup` Wrapper
   (`compute_pcb_source_double_hash`, `wrap_live_js_command_group`)
3. Geometric Centerline Readback Consistency (`verify_centerline_readback_consistency`)
"""

from __future__ import annotations

import hashlib, json, math
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point
from shapely.ops import substring, unary_union

from ..eprj3.geometry import _sample_arc, arc_to_linestring
from ..eprj3.parser import PcbDocument
from ..eprj3.pcb_reader import parse_epcb2_line
from .bus_timing import discover_highspeed_bus_groups
from .constraints import BoardConstraintSet, DiffPairConstraint, extract_board_constraints
from .team_rules import resolve_team_rules_for_doc

__all__ = [
    "build_native_rules_sync_payload", "verify_native_rules_readback",
    "compute_pcb_source_double_hash", "wrap_live_js_command_group", "verify_centerline_readback_consistency",
]

_COPPER_RECORD_TYPES = frozenset({"LINE", "ARC", "VIA", "PAD", "POUR", "FILL"})
_UI_EPHEMERAL_KEYS = frozenset({"zIndex", "updateTime", "version"})
_FR4_NOMINAL_PS_PER_MIL = 0.165


# ---------------------------------------------------------------------------
# 1. Native Rules Bidirectional Payload Builder & Readback Verifier
# ---------------------------------------------------------------------------


def _build_js_apply_rules(payload: dict[str, Any]) -> str:
    """Emit self-contained EasyEDA Pro JS applying native `eda.pcb_Drc` rules with readback."""
    data_json = json.dumps(payload, ensure_ascii=False)
    return f"""
const _rfRules = {data_json};
const _applied = {{ netRules: 0, diffPairs: 0, matchGroups: 0, safeSpacing: false }};
const _errors = [];
const _drc = (typeof eda !== 'undefined') ? eda.pcb_Drc : null;
if (_drc && typeof _drc.getCurrentRuleConfiguration === 'function') {{
  try {{
    const _cur = await _drc.getCurrentRuleConfiguration();
    const _cfg = Object.assign({{}}, (_cur && _cur.config) ? _cur.config : (_cur || {{}}));
    const _sp = _rfRules.safe_spacing || {{}};
    _cfg.rfPilotSafeSpacing = {{ minClearanceMil: Number(_sp.min_clearance_mil || 6.0), minTraceWidthMil: Number(_sp.min_trace_width_mil || 5.0), minViaDrillMil: Number(_sp.min_via_drill_mil || 11.811), minViaDiameterMil: Number(_sp.min_via_diameter_mil || 23.622), edgeClearanceMil: Number(_sp.edge_clearance_mil || 11.8) }};
    _cfg.rfPilotDiffPairs = (_rfRules.diff_pairs || []).map(d => ({{ name: d.name, posNet: d.pos_net, negNet: d.neg_net, widthMil: d.width_mil, gapMil: d.gap_mil }}));
    if (typeof _drc.overwriteCurrentRuleConfiguration === 'function') {{ await _drc.overwriteCurrentRuleConfiguration(_cfg); _applied.safeSpacing = true; }}
  }} catch (e) {{ _errors.push('safe_spacing: ' + (e && e.message ? e.message : String(e))); }}
}}
if (_drc && typeof _drc.overwriteNetRules === 'function') {{
  try {{
    const _ex = (typeof _drc.getNetRules === 'function') ? ((await _drc.getNetRules()) || []) : [];
    const _map = new Map();
    for (const r of (Array.isArray(_ex) ? _ex : [])) {{ const k = String((r && (r.net || r.netName || r.name)) || '').trim().toUpperCase(); if (k) _map.set(k, Object.assign({{}}, r)); }}
    for (const nr of (_rfRules.net_rules || [])) {{
      const k = String(nr.net || nr.name || '').trim().toUpperCase();
      if (!k) continue;
      _map.set(k, Object.assign({{}}, _map.get(k) || {{}}, {{ name: nr.name, net: nr.net, netName: nr.net, minWidth: Number(nr.min_width_mil), lineWidth: Number(nr.preferred_width_mil), clearance: Number(nr.clearance_mil), viaHole: Number(nr.via_hole_mil || 11.811), viaDiameter: Number(nr.via_dia_mil || 23.622) }}));
      _applied.netRules += 1;
    }}
    await _drc.overwriteNetRules(Array.from(_map.values()));
  }} catch (e) {{ _errors.push('net_rules: ' + (e && e.message ? e.message : String(e))); }}
}}
if (_drc && typeof _drc.createDifferentialPair === 'function') {{
  let _exDp = [];
  try {{ const _raw = (typeof _drc.getAllDifferentialPairs === 'function') ? await _drc.getAllDifferentialPairs() : []; _exDp = Array.isArray(_raw) ? _raw : Object.values(_raw || {{}}); }} catch (e) {{ _exDp = []; }}
  const _seenDp = new Set(_exDp.map(d => String((d && d.name) || '').trim().toUpperCase()));
  for (const dp of (_rfRules.diff_pairs || [])) {{
    try {{ if (!_seenDp.has(String(dp.name || '').trim().toUpperCase())) await _drc.createDifferentialPair(String(dp.name), String(dp.pos_net), String(dp.neg_net)); _applied.diffPairs += 1; }}
    catch (e) {{ _errors.push('diff_pair ' + String(dp.name || '') + ': ' + (e && e.message ? e.message : String(e))); }}
  }}
}}
if (_drc && typeof _drc.createEqualLengthNetGroup === 'function') {{
  let _exMg = [];
  try {{ _exMg = (typeof _drc.getAllEqualLengthNetGroups === 'function') ? ((await _drc.getAllEqualLengthNetGroups()) || []) : []; }} catch (e) {{ _exMg = []; }}
  const _seenMg = new Set((Array.isArray(_exMg) ? _exMg : []).map(g => String((g && g.name) || '').trim().toUpperCase()));
  for (const mg of (_rfRules.match_groups || [])) {{
    try {{
      const _nets = Array.isArray(mg.nets) ? mg.nets.map(String) : [];
      if (!_seenMg.has(String(mg.name || '').trim().toUpperCase())) await _drc.createEqualLengthNetGroup(String(mg.name), _nets, {{ r: 56, g: 189, b: 248, alpha: 1 }});
      else if (_nets.length > 0 && typeof _drc.addNetToEqualLengthNetGroup === 'function') await _drc.addNetToEqualLengthNetGroup(String(mg.name), _nets);
      _applied.matchGroups += 1;
    }} catch (e) {{ _errors.push('match_group ' + String(mg.name || '') + ': ' + (e && e.message ? e.message : String(e))); }}
  }}
}}
let _rbSafe = _rfRules.safe_spacing, _rbCfgDp = [];
if (_drc && typeof _drc.getCurrentRuleConfiguration === 'function') {{
  try {{ const _rc = await _drc.getCurrentRuleConfiguration(); const _cc = (_rc && _rc.config) ? _rc.config : (_rc || {{}}); if (_cc.rfPilotSafeSpacing) _rbSafe = _cc.rfPilotSafeSpacing; if (Array.isArray(_cc.rfPilotDiffPairs)) _rbCfgDp = _cc.rfPilotDiffPairs; }} catch (e) {{}}
}}
const _rbNet = (_drc && typeof _drc.getNetRules === 'function') ? ((await _drc.getNetRules()) || []) : [];
const _rbDpRaw = (_drc && typeof _drc.getAllDifferentialPairs === 'function') ? await _drc.getAllDifferentialPairs() : [];
const _cfgDpMap = new Map(_rbCfgDp.map(d => [String((d && d.name) || '').trim().toUpperCase(), d]));
const _rbDp = (Array.isArray(_rbDpRaw) ? _rbDpRaw : Object.values(_rbDpRaw || {{}})).map(d => Object.assign({{}}, _cfgDpMap.get(String((d && d.name) || '').trim().toUpperCase()) || {{}}, d || {{}}));
const _rbMg = (_drc && typeof _drc.getAllEqualLengthNetGroups === 'function') ? ((await _drc.getAllEqualLengthNetGroups()) || []) : [];
return {{ ok: _errors.length === 0, applied: _applied, errors: _errors, readback: {{ safe_spacing: _rbSafe, net_rules: _rbNet, diff_pairs: _rbDp, match_groups: _rbMg }} }};
""".strip()


def _coerce_constraint_set(doc: PcbDocument, constraint_set: Any | None, yaml_str: str | None) -> BoardConstraintSet:
    if constraint_set is None:
        return extract_board_constraints(doc, team_rules_path=yaml_str)
    if isinstance(constraint_set, BoardConstraintSet) or (
        hasattr(constraint_set, "diff_pairs") and hasattr(constraint_set, "power_min_widths_mil")
    ):
        return constraint_set
    if isinstance(constraint_set, dict):
        base = extract_board_constraints(doc, team_rules_path=yaml_str)
        for attr in ("min_clearance_mil", "min_trace_width_mil", "min_via_drill_mil"):
            if attr in constraint_set and constraint_set[attr] is not None:
                setattr(base, attr, float(constraint_set[attr]))
        if isinstance(constraint_set.get("power_min_widths_mil"), dict):
            base.power_min_widths_mil = {str(k): float(v) for k, v in constraint_set["power_min_widths_mil"].items()}
        if isinstance(constraint_set.get("high_speed_nets"), list):
            base.high_speed_nets = [str(n) for n in constraint_set["high_speed_nets"]]
        if isinstance(constraint_set.get("diff_pairs"), list):
            base.diff_pairs = [
                dp if isinstance(dp, DiffPairConstraint) else DiffPairConstraint(
                    pos_net=str(dp["pos_net"]), neg_net=str(dp["neg_net"]),
                    target_zdiff_ohm=float(dp.get("target_zdiff_ohm", 90.0)), freq_ghz=float(dp.get("freq_ghz", 0.5)),
                    width_mil=float(dp.get("width_mil", 7.0)), spacing_mil=float(dp.get("spacing_mil", dp.get("gap_mil", 7.0))),
                    est_zdiff_ohm=float(dp.get("est_zdiff_ohm", dp.get("target_zdiff_ohm", 90.0))),
                    max_skew_mil=float(dp.get("max_skew_mil", 20.0)), preferred_layer=int(dp.get("preferred_layer", 1)),
                )
                for dp in constraint_set["diff_pairs"]
            ]
        return base
    return extract_board_constraints(doc, team_rules_path=yaml_str)


def build_native_rules_sync_payload(
    doc: PcbDocument,
    constraint_set: BoardConstraintSet | dict[str, Any] | None = None,
    *,
    rules_yaml_path: str | Path | None = None,
) -> dict[str, Any]:
    """Translate `BoardConstraintSet` + optional `rfpilot.rules.yaml` into native EasyEDA rule payload + JS."""
    yaml_str = str(rules_yaml_path) if rules_yaml_path is not None else None
    cs = _coerce_constraint_set(doc, constraint_set, yaml_str)
    eff_yaml = yaml_str or cs.team_rules_path
    team = resolve_team_rules_for_doc(doc, team_rules_path=eff_yaml) if eff_yaml else None

    min_clr = max(float(cs.min_clearance_mil), float(team.fab_process_limits.min_space_mil) if team else 0.0)
    min_tr = max(float(cs.min_trace_width_mil), float(team.fab_process_limits.min_trace_mil) if team else 0.0)
    min_drill = max(float(cs.min_via_drill_mil), float(team.fab_process_limits.min_via_drill_mil) if team else 0.0)
    min_ann = float(team.fab_process_limits.min_annular_ring_mil) if team else 4.0
    min_vdia = round(max(min_drill + 2.0 * min_ann, 23.622), 3)
    edge_clr = float(team.fab_process_limits.min_edge_clearance_mil) if team else 11.8
    def_w = round(max(min_tr, 8.0), 3)

    safe_spacing = {
        "min_clearance_mil": round(min_clr, 3), "min_trace_width_mil": round(min_tr, 3),
        "default_trace_width_mil": def_w, "min_via_drill_mil": round(min_drill, 3),
        "min_via_diameter_mil": min_vdia, "min_annular_ring_mil": round(min_ann, 3),
        "edge_clearance_mil": round(edge_clr, 3),
    }

    net_rules: list[dict[str, Any]] = [{
        "name": "default", "net": "*", "rule_kind": "default",
        "min_width_mil": round(min_tr, 3), "preferred_width_mil": def_w,
        "clearance_mil": round(min_clr, 3), "via_hole_mil": round(min_drill, 3), "via_dia_mil": min_vdia,
    }]
    seen_nets = {"*"}
    for net_name in sorted(cs.power_min_widths_mil):
        w = round(max(float(cs.power_min_widths_mil[net_name]), min_tr), 3)
        seen_nets.add(net_name.strip().upper())
        net_rules.append({
            "name": f"PWR_{net_name}", "net": net_name, "rule_kind": "power",
            "min_width_mil": w, "preferred_width_mil": w, "clearance_mil": round(min_clr, 3),
            "via_hole_mil": round(min_drill, 3), "via_dia_mil": min_vdia,
            "min_vias": int(cs.power_min_vias.get(net_name, 1)),
            "design_current_amp": round(float(cs.power_currents_amp.get(net_name, 0.5)), 3),
        })
    for hs_net in sorted(cs.high_speed_nets):
        if hs_net.strip().upper() not in seen_nets:
            seen_nets.add(hs_net.strip().upper())
            net_rules.append({
                "name": f"HS_{hs_net}", "net": hs_net, "rule_kind": "high_speed",
                "min_width_mil": round(min_tr, 3), "preferred_width_mil": round(max(min_tr, 8.0), 3),
                "clearance_mil": round(max(min_clr, 7.0), 3), "via_hole_mil": round(min_drill, 3), "via_dia_mil": min_vdia,
            })

    diff_pairs = [
        {
            "name": f"DIFF_{dp.pos_net}_{dp.neg_net}", "pos_net": dp.pos_net, "neg_net": dp.neg_net,
            "width_mil": round(max(float(dp.width_mil), min_tr), 3),
            "gap_mil": round(max(float(dp.spacing_mil), min_clr), 3),
            "spacing_mil": round(max(float(dp.spacing_mil), min_clr), 3),
            "target_zdiff_ohm": round(float(dp.target_zdiff_ohm), 2),
            "max_skew_mil": round(float(dp.max_skew_mil), 3), "preferred_layer": int(dp.preferred_layer),
        }
        for dp in sorted(cs.diff_pairs, key=lambda d: (d.pos_net.upper(), d.neg_net.upper()))
    ]

    match_groups: list[dict[str, Any]] = []
    seen_groups: set[str] = set()
    for bg in sorted(discover_highspeed_bus_groups(doc), key=lambda g: g.group_name):
        gkey = bg.group_name.strip().upper()
        if gkey not in seen_groups and len(bg.nets) >= 2:
            seen_groups.add(gkey)
            match_groups.append({
                "name": bg.group_name, "bus_type": bg.bus_type, "nets": list(bg.nets),
                "tolerance_mil": round(float(bg.max_allowed_skew_ps) / _FR4_NOMINAL_PS_PER_MIL, 2),
                "budget_ps": round(float(bg.max_allowed_skew_ps), 2),
            })
    for dp_e in diff_pairs:
        gname = f"MATCH_{dp_e['name']}"
        if gname.upper() not in seen_groups:
            seen_groups.add(gname.upper())
            match_groups.append({
                "name": gname, "bus_type": "DIFF_PAIR", "nets": [dp_e["pos_net"], dp_e["neg_net"]],
                "tolerance_mil": dp_e["max_skew_mil"],
                "budget_ps": round(dp_e["max_skew_mil"] * _FR4_NOMINAL_PS_PER_MIL, 2),
            })

    core = {"safe_spacing": safe_spacing, "net_rules": net_rules, "diff_pairs": diff_pairs, "match_groups": match_groups}
    return {
        **core,
        "rules_yaml_path": yaml_str or cs.team_rules_path,
        "js_apply_rules": _build_js_apply_rules(core),
        "summary": {
            "net_rule_count": len(net_rules), "diff_pair_count": len(diff_pairs),
            "match_group_count": len(match_groups), "min_clearance_mil": safe_spacing["min_clearance_mil"],
            "min_trace_width_mil": safe_spacing["min_trace_width_mil"],
        },
    }


def _pick_num(d: dict[str, Any], *keys: str) -> float | None:
    for k in keys:
        if k in d and d[k] is not None:
            try:
                return float(d[k])
            except (TypeError, ValueError):
                return None
    return None


def verify_native_rules_readback(
    expected_payload: dict[str, Any],
    readback_rules: dict[str, Any],
    *,
    tol_mil: float = 0.5,
) -> dict[str, Any]:
    """Verify every expected net rule, differential pair `(pos, neg, width, gap)`, match group & safe spacing."""
    missing: list[dict[str, Any]] = []
    mismatched: list[dict[str, Any]] = []
    verified = expected = 0

    exp_sp = expected_payload.get("safe_spacing")
    rb_sp = (readback_rules.get("safe_spacing") or readback_rules.get("safeSpacing")) if isinstance(readback_rules, dict) else None
    if isinstance(exp_sp, dict) and exp_sp:
        expected += 1
        if not isinstance(rb_sp, dict):
            missing.append({"kind": "safe_spacing", "name": "safe_spacing", "detail": "safe_spacing absent in readback."})
        else:
            diffs = []
            for ek, rks in (
                ("min_clearance_mil", ("min_clearance_mil", "minClearanceMil", "clearance")),
                ("min_trace_width_mil", ("min_trace_width_mil", "minTraceWidthMil", "minWidth")),
                ("min_via_drill_mil", ("min_via_drill_mil", "minViaDrillMil", "viaHole")),
            ):
                if ek in exp_sp and exp_sp[ek] is not None:
                    ev, av = float(exp_sp[ek]), _pick_num(rb_sp, *rks)
                    if av is None or abs(av - ev) > tol_mil:
                        diffs.append(f"{ek}: expected={ev}, actual={av}")
            if diffs:
                mismatched.append({"kind": "safe_spacing", "name": "safe_spacing", "detail": "; ".join(diffs)})
            else:
                verified += 1

    rb_net_map = {
        str(r.get("net") or r.get("netName") or r.get("name") or "").strip().upper(): r
        for r in (readback_rules.get("net_rules") or readback_rules.get("netRules") or [])
        if isinstance(r, dict) and str(r.get("net") or r.get("netName") or r.get("name") or "").strip()
    }
    for exp_nr in expected_payload.get("net_rules") or []:
        expected += 1
        nk = str(exp_nr.get("net") or exp_nr.get("name") or "").strip().upper()
        rb_nr = rb_net_map.get(nk)
        if rb_nr is None:
            missing.append({"kind": "net_rule", "name": exp_nr.get("name") or nk, "net": exp_nr.get("net"), "detail": f"Net rule '{exp_nr.get('net')}' missing in readback."})
            continue
        diffs = []
        ew = _pick_num(exp_nr, "preferred_width_mil", "min_width_mil", "width_mil")
        aw = _pick_num(rb_nr, "preferred_width_mil", "lineWidth", "min_width_mil", "minWidth", "width_mil")
        if ew is not None and (aw is None or abs(aw - ew) > tol_mil):
            diffs.append(f"width_mil expected={ew}, actual={aw}")
        emin_w = _pick_num(exp_nr, "min_width_mil")
        amin_w = _pick_num(rb_nr, "min_width_mil", "minWidth")
        if emin_w is not None and amin_w is not None and abs(amin_w - emin_w) > tol_mil:
            diffs.append(f"min_width_mil expected={emin_w}, actual={amin_w}")
        ec = _pick_num(exp_nr, "clearance_mil")
        ac = _pick_num(rb_nr, "clearance_mil", "clearance")
        if ec is not None and (ac is None or abs(ac - ec) > tol_mil):
            diffs.append(f"clearance_mil expected={ec}, actual={ac}")
        if diffs:
            mismatched.append({"kind": "net_rule", "name": exp_nr.get("name") or nk, "net": exp_nr.get("net"), "detail": "; ".join(diffs)})
        else:
            verified += 1

    rb_dps_raw = readback_rules.get("diff_pairs") or readback_rules.get("diffPairs") or []
    rb_dps = list(rb_dps_raw.values()) if isinstance(rb_dps_raw, dict) else list(rb_dps_raw)
    for exp_dp in expected_payload.get("diff_pairs") or []:
        expected += 1
        wn = str(exp_dp.get("name") or "").strip().upper()
        wp = str(exp_dp.get("pos_net") or exp_dp.get("positiveNet") or exp_dp.get("posNet") or "").strip().upper()
        wnn = str(exp_dp.get("neg_net") or exp_dp.get("negativeNet") or exp_dp.get("negNet") or "").strip().upper()
        rb_dp = next(
            (
                c for c in rb_dps if isinstance(c, dict) and (
                    (wn and str(c.get("name") or "").strip().upper() == wn)
                    or (wp and wnn and str(c.get("pos_net") or c.get("positiveNet") or c.get("posNet") or "").strip().upper() == wp and str(c.get("neg_net") or c.get("negativeNet") or c.get("negNet") or "").strip().upper() == wnn)
                )
            ),
            None,
        )
        if rb_dp is None:
            missing.append({"kind": "diff_pair", "name": exp_dp.get("name"), "pos_net": exp_dp.get("pos_net"), "neg_net": exp_dp.get("neg_net"), "detail": f"Differential pair '{exp_dp.get('name')}' missing in readback."})
            continue
        diffs = []
        ap = str(rb_dp.get("pos_net") or rb_dp.get("positiveNet") or rb_dp.get("posNet") or "").strip().upper()
        an = str(rb_dp.get("neg_net") or rb_dp.get("negativeNet") or rb_dp.get("negNet") or "").strip().upper()
        if wp != ap or wnn != an:
            diffs.append(f"nets expected=({wp},{wnn}), actual=({ap},{an})")
        ew = _pick_num(exp_dp, "width_mil", "widthMil", "width", "lineWidth")
        aw = _pick_num(rb_dp, "width_mil", "widthMil", "width", "lineWidth")
        if ew is not None and (aw is None or abs(aw - ew) > tol_mil):
            diffs.append(f"width_mil expected={ew}, actual={aw}")
        eg = _pick_num(exp_dp, "gap_mil", "gapMil", "spacing_mil", "spacingMil", "gap", "diffGap")
        ag = _pick_num(rb_dp, "gap_mil", "gapMil", "spacing_mil", "spacingMil", "gap", "diffGap")
        if eg is not None and (ag is None or abs(ag - eg) > tol_mil):
            diffs.append(f"gap_mil expected={eg}, actual={ag}")
        if diffs:
            mismatched.append({"kind": "diff_pair", "name": exp_dp.get("name"), "detail": "; ".join(diffs)})
        else:
            verified += 1

    rb_mg_map = {
        str(g["name"]).strip().upper(): g
        for g in (readback_rules.get("match_groups") or readback_rules.get("matchGroups") or readback_rules.get("equalLengthNetGroups") or [])
        if isinstance(g, dict) and g.get("name")
    }
    for exp_mg in expected_payload.get("match_groups") or []:
        expected += 1
        gname = str(exp_mg.get("name") or "").strip()
        rb_mg = rb_mg_map.get(gname.upper())
        if rb_mg is None:
            missing.append({"kind": "match_group", "name": gname, "detail": f"Match group '{gname}' missing in readback."})
            continue
        exp_set = {str(n).strip().upper() for n in (exp_mg.get("nets") or []) if str(n).strip()}
        act_set = {str(n).strip().upper() for n in (rb_mg.get("nets") or []) if str(n).strip()}
        absent = sorted(exp_set - act_set)
        if absent:
            mismatched.append({"kind": "match_group", "name": gname, "detail": f"Match group '{gname}' missing nets: {absent}"})
        else:
            verified += 1

    passed = not missing and not mismatched
    return {
        "passed": passed, "verified_count": verified, "expected_count": expected,
        "missing_rules": missing, "mismatched_rules": mismatched,
        "summary": (
            f"Native rules readback PASSED ({verified}/{expected} rules verified)."
            if passed
            else f"Native rules readback FAILED: verified={verified}/{expected}, missing={len(missing)}, mismatched={len(mismatched)}."
        ),
    }


# ---------------------------------------------------------------------------
# 2. Dual-Hash Optimistic Concurrency Lock & Atomic CommandGroup JS Wrapper
# ---------------------------------------------------------------------------


def _load_normalized_lines(raw_lines: list[str] | str | Path) -> list[str]:
    if isinstance(raw_lines, Path):
        text = raw_lines.read_text(encoding="utf-8", errors="replace")
    elif isinstance(raw_lines, str):
        if "\n" not in raw_lines and "||" not in raw_lines and len(raw_lines) < 512 and Path(raw_lines).is_file():
            text = Path(raw_lines).read_text(encoding="utf-8", errors="replace")
        else:
            text = raw_lines
    else:
        text = "\n".join(str(x).rstrip("\r\n") for x in raw_lines)
    norm = text.replace("\r\n", "\n").replace("\r", "\n").rstrip("\n")
    return norm.split("\n") if norm else []


def _is_copper_layer_id(layer_id: Any) -> bool:
    if layer_id is None:
        return True
    try:
        lid = int(layer_id)
    except (TypeError, ValueError):
        return False
    return lid in (1, 2, 12) or (15 <= lid <= 46)


def _canon_num(val: Any) -> Any:
    if isinstance(val, bool):
        return val
    if isinstance(val, float) and math.isfinite(val) and val.is_integer():
        return int(val)
    if isinstance(val, dict):
        return {k: _canon_num(v) for k, v in val.items() if k not in _UI_EPHEMERAL_KEYS}
    if isinstance(val, list):
        return [_canon_num(x) for x in val]
    return val


def compute_pcb_source_double_hash(raw_lines: list[str] | str | Path) -> dict[str, str]:
    """Compute deterministic `full_sha256` and copper-only `copper_sha256` (invariant to UI/view noise)."""
    lines = _load_normalized_lines(raw_lines)
    full_sha256 = hashlib.sha256("\n".join(lines).encode("utf-8")).hexdigest()

    has_dochead, in_pcb_block = False, True
    latest: dict[tuple[str, str], tuple[int, int, dict[str, Any] | None]] = {}
    for idx, ln in enumerate(lines):
        try:
            parsed = parse_epcb2_line(ln)
        except (ValueError, TypeError):
            continue
        if parsed is None:
            continue
        outer, inner = parsed
        rtype = str(outer.get("type") or "").strip().upper()
        if rtype == "DOCHEAD":
            has_dochead = True
            in_pcb_block = (str(inner.get("docType") or "").strip().upper() == "PCB") if isinstance(inner, dict) else False
            continue
        if (has_dochead and not in_pcb_block) or rtype not in _COPPER_RECORD_TYPES:
            continue
        key = (rtype, str(outer.get("id") or ""))
        ticket = int(outer.get("ticket", 0) or 0)
        prev = latest.get(key)
        if prev is None or (ticket, idx) >= (prev[0], prev[1]):
            latest[key] = (ticket, idx, inner if isinstance(inner, dict) else None)

    canonical = [
        [rtype, rid, _canon_num(data)]
        for (rtype, rid), (_, _, data) in sorted(latest.items())
        if data is not None and (rtype in ("VIA", "PAD", "POUR") or _is_copper_layer_id(data.get("layerId")))
    ]
    copper_blob = json.dumps(canonical, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return {"full_sha256": full_sha256, "copper_sha256": hashlib.sha256(copper_blob).hexdigest()}


def wrap_live_js_command_group(
    js_body: str,
    *,
    group_name: str = "rf_pilot_atomic_tx",
    expected_full_hash: str | None = None,
    expected_copper_hash: str | None = None,
) -> str:
    """Wrap EasyEDA Pro JS body in optimistic SHA-256 hash check & atomic `CommandGroup` rollback."""
    gname_json = json.dumps(str(group_name or "rf_pilot_atomic_tx"), ensure_ascii=False)
    hash_guard_js = ""
    if expected_full_hash or expected_copper_hash:
        hash_guard_js = f"""
const _expectedFullHash = {json.dumps(expected_full_hash) if expected_full_hash else 'null'};
const _expectedCopperHash = {json.dumps(expected_copper_hash) if expected_copper_hash else 'null'};
const _sha256Hex = async (txt) => {{
  const norm = String(txt || '').replace(/\\r\\n/g, '\\n').replace(/\\r/g, '\\n').replace(/\\n+$/, '');
  if (typeof crypto !== 'undefined' && crypto.subtle && typeof TextEncoder !== 'undefined') {{
    const buf = await crypto.subtle.digest('SHA-256', new TextEncoder().encode(norm));
    return Array.from(new Uint8Array(buf)).map(b => b.toString(16).padStart(2, '0')).join('');
  }}
  if (typeof require === 'function') {{
    return require('crypto').createHash('sha256').update(norm, 'utf8').digest('hex');
  }}
  return null;
}};
const _computeCopperHash = async (src) => {{
  const cuTypes = new Set(['LINE', 'ARC', 'VIA', 'PAD', 'POUR', 'FILL']);
  const ephem = new Set(['zIndex', 'updateTime', 'version']);
  const isCuLayer = (l) => l === null || l === undefined || l === 1 || l === 2 || l === 12 || (Number(l) >= 15 && Number(l) <= 46);
  const stable = (v) => Array.isArray(v) ? v.map(stable) : (v && typeof v === 'object' ? Object.keys(v).filter(k => !ephem.has(k)).sort().reduce((a, k) => ((a[k] = stable(v[k])), a), {{}}) : v);
  let hasHead = false, inPcb = true;
  const latest = new Map();
  const lines = String(src || '').replace(/\\r\\n/g, '\\n').replace(/\\r/g, '\\n').replace(/\\n+$/, '').split('\\n');
  for (let i = 0; i < lines.length; i++) {{
    const s = lines[i].trim(), sep = s.indexOf('||');
    if (sep < 0) continue;
    let outer, inner = null;
    try {{
      outer = JSON.parse(s.slice(0, sep));
      let inn = s.slice(sep + 2).trim();
      if (inn.endsWith('|')) inn = inn.slice(0, -1).trim();
      if (inn && inn !== '""') inner = JSON.parse(inn);
    }} catch (e) {{ continue; }}
    const rt = String((outer && outer.type) || '').trim().toUpperCase();
    if (rt === 'DOCHEAD') {{ hasHead = true; inPcb = Boolean(inner && String(inner.docType || '').trim().toUpperCase() === 'PCB'); continue; }}
    if ((hasHead && !inPcb) || !cuTypes.has(rt)) continue;
    const rid = String((outer && outer.id) || ''), k = rt + '\\u0000' + rid, tk = Number((outer && outer.ticket) || 0);
    const prev = latest.get(k);
    if (!prev || tk > prev[0] || (tk === prev[0] && i >= prev[1])) latest.set(k, [tk, i, rt, rid, (inner && typeof inner === 'object' && !Array.isArray(inner)) ? inner : null]);
  }}
  const canon = Array.from(latest.values())
    .filter(x => x[4] !== null && (x[2] === 'VIA' || x[2] === 'PAD' || x[2] === 'POUR' || isCuLayer(x[4].layerId)))
    .sort((a, b) => (a[2] < b[2] ? -1 : a[2] > b[2] ? 1 : (a[3] < b[3] ? -1 : a[3] > b[3] ? 1 : 0)))
    .map(x => [x[2], x[3], stable(x[4])]);
  return await _sha256Hex(JSON.stringify(canon));
}};
if (typeof eda !== 'undefined' && eda && eda.sys_FileManager && typeof eda.sys_FileManager.getDocumentSource === 'function') {{
  const _liveSrc = (await eda.sys_FileManager.getDocumentSource()) || '';
  const _actualFullHash = await _sha256Hex(_liveSrc);
  const _fullMismatch = Boolean(_expectedFullHash && _actualFullHash && _actualFullHash !== _expectedFullHash);
  if (_expectedCopperHash && (!_expectedFullHash || _fullMismatch)) {{
    const _actualCopperHash = await _computeCopperHash(_liveSrc);
    if (_actualCopperHash && _actualCopperHash !== _expectedCopperHash) {{
      return {{ ok: false, aborted: true, conflict: 'OPTIMISTIC_LOCK_CONFLICT', expectedFullHash: _expectedFullHash, actualFullHash: _actualFullHash, expectedCopperHash: _expectedCopperHash, actualCopperHash: _actualCopperHash }};
    }}
  }} else if (_fullMismatch) {{
    return {{ ok: false, aborted: true, conflict: 'OPTIMISTIC_LOCK_CONFLICT', expectedFullHash: _expectedFullHash, actualFullHash: _actualFullHash, expectedCopperHash: _expectedCopperHash }};
  }}
}}
""".strip()

    indented = "\n".join(f"    {ln}" for ln in js_body.splitlines())
    return f"""
{hash_guard_js}
const _txGroupName = {gname_json};
const _hasCmdGroup = Boolean(typeof eda !== 'undefined' && eda && eda.pcb_Document && typeof eda.pcb_Document.beginCommandGroup === 'function' && typeof eda.pcb_Document.commitCommandGroup === 'function');
let _txOpen = false;
let _txGroupId = _txGroupName;
if (_hasCmdGroup) {{
  try {{
    const _begRes = await eda.pcb_Document.beginCommandGroup(_txGroupName);
    if (typeof _begRes === 'string' && _begRes.trim()) {{
      _txGroupId = _begRes.trim();
    }} else if (_begRes && typeof _begRes === 'object' && typeof _begRes.groupId === 'string' && _begRes.groupId.trim()) {{
      _txGroupId = _begRes.groupId.trim();
    }}
    _txOpen = true;
  }} catch (_begErr) {{
    _txOpen = false;
  }}
}}
try {{
  const _txResult = await (async () => {{
{indented}
  }})();
  if (_txOpen) {{
    if (_txResult && _txResult.rollback === true && typeof eda.pcb_Document.rollbackCommandGroup === 'function') {{
      try {{ await eda.pcb_Document.rollbackCommandGroup(_txGroupId); }} catch (_eRb) {{ try {{ await eda.pcb_Document.rollbackCommandGroup(); }} catch (_eRb2) {{}} }}
    }} else {{
      try {{ await eda.pcb_Document.commitCommandGroup(_txGroupId); }} catch (_eCm) {{ try {{ await eda.pcb_Document.commitCommandGroup(); }} catch (_eCm2) {{}} }}
    }}
    _txOpen = false;
  }}
  return _txResult;
}} catch (_txErr) {{
  if (_txOpen && typeof eda !== 'undefined' && eda && eda.pcb_Document && typeof eda.pcb_Document.rollbackCommandGroup === 'function') {{
    try {{ await eda.pcb_Document.rollbackCommandGroup(_txGroupId); }} catch (_rbErr) {{ try {{ await eda.pcb_Document.rollbackCommandGroup(); }} catch (_rbErr2) {{}} }}
    _txOpen = false;
  }}
  throw _txErr;
}}
""".strip()


# ---------------------------------------------------------------------------
# 3. Geometric Centerline Readback Consistency & Minimal Reconcile Plan
# ---------------------------------------------------------------------------


def _expected_segment_to_linestring(seg: dict[str, Any]) -> tuple[LineString | None, list[dict[str, Any]]]:
    net = str(seg.get("net") or seg.get("net_name") or "").strip()
    layer = int(seg.get("layer", seg.get("layer_id", 1)) or 1)
    width = float(seg.get("width_mil", 8.0) or 8.0)
    raw_pts = seg.get("points") if "points" in seg else seg.get("coords")
    if isinstance(raw_pts, (list, tuple)) and len(raw_pts) >= 2:
        pts = [(float(p[0]), float(p[1])) for p in raw_pts]
        ls = LineString(pts)
        atomic = [
            {"net": net, "layer": layer, "start_x": round(pts[i][0], 4), "start_y": round(pts[i][1], 4), "end_x": round(pts[i + 1][0], 4), "end_y": round(pts[i + 1][1], 4), "width_mil": round(width, 4)}
            for i in range(len(pts) - 1) if math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) > 1e-4
        ]
        return (ls if ls.length > 1e-6 else None), atomic

    sx, sy, ex, ey = float(seg["start_x"]), float(seg["start_y"]), float(seg["end_x"]), float(seg["end_y"])
    if seg.get("angle") is not None and abs(float(seg["angle"])) > 1e-6:
        ls = LineString([(sx, sy)] + _sample_arc(sx, sy, ex, ey, float(seg["angle"]), segments=24))
    else:
        ls = LineString([(sx, sy), (ex, ey)])
    norm = {"net": net, "layer": layer, "start_x": round(sx, 4), "start_y": round(sy, 4), "end_x": round(ex, 4), "end_y": round(ey, 4), "width_mil": round(width, 4)}
    if seg.get("angle") is not None:
        norm["angle"] = round(float(seg["angle"]), 4)
    return (ls if ls.length > 1e-6 else None), [norm]


def _iter_linestrings(g: Any) -> list[LineString]:
    if g is None or g.is_empty:
        return []
    if g.geom_type == "LineString":
        return [g]
    out: list[LineString] = []
    for sub in getattr(g, "geoms", ()):
        out.extend(_iter_linestrings(sub))
    return out


def _extract_uncovered_subsegments(geom: LineString, readback_union: Any, base_meta: dict[str, Any], tol_mil: float) -> list[dict[str, Any]]:
    diff = geom.difference(readback_union) if (readback_union is not None and not readback_union.is_empty) else geom
    parts = [p for p in _iter_linestrings(diff) if p.length > tol_mil * 0.5]
    if not parts:
        return []
    total_len = float(geom.length)
    out: list[dict[str, Any]] = []
    for part in parts:
        coords = list(part.coords)
        if len(coords) >= 2 and total_len > 1e-6:
            d0, d1 = float(geom.project(Point(coords[0]))), float(geom.project(Point(coords[-1])))
            lo, hi = min(d0, d1), max(d0, d1)
            ext = substring(geom, max(0.0, lo - tol_mil) if lo > 1e-3 else lo, min(total_len, hi + tol_mil) if hi < total_len - 1e-3 else hi)
            if ext.geom_type == "LineString" and len(ext.coords) >= 2:
                coords = list(ext.coords)
        for (x0, y0), (x1, y1) in zip(coords, coords[1:]):
            if math.hypot(x1 - x0, y1 - y0) > max(tol_mil * 0.5, 0.5):
                out.append({"net": base_meta["net"], "layer": base_meta["layer"], "start_x": round(x0, 4), "start_y": round(y0, 4), "end_x": round(x1, 4), "end_y": round(y1, 4), "width_mil": base_meta["width_mil"]})
    return out


def verify_centerline_readback_consistency(
    expected_segments: list[dict[str, Any]],
    readback_doc: PcbDocument,
    *,
    tol_mil: float = 1.5,
    min_coverage_ratio: float = 0.96,
) -> dict[str, Any]:
    """Verify geometric centerline coverage in `readback_doc`, invariant to collinear merges."""
    tol = max(0.1, float(tol_mil))
    buckets: dict[tuple[str, int], list[Any]] = {}
    for ln in readback_doc.lines.values():
        if math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) > 1e-6:
            buckets.setdefault((ln.net_name.strip().upper(), int(ln.layer_id)), []).append(
                LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).buffer(tol, cap_style="round", join_style="round")
            )
    for arc in readback_doc.arcs.values():
        ls = arc_to_linestring(arc, segments=24)
        if ls.length > 1e-6:
            buckets.setdefault((arc.net_name.strip().upper(), int(arc.layer_id)), []).append(
                ls.buffer(tol, cap_style="round", join_style="round")
            )
    unions = {k: unary_union(v) for k, v in buckets.items()}

    per_segment: list[dict[str, Any]] = []
    missing_segments: list[dict[str, Any]] = []
    affected_nets: set[str] = set()
    covered_count = 0
    for idx, raw_seg in enumerate(expected_segments):
        net = str(raw_seg.get("net") or raw_seg.get("net_name") or "").strip()
        layer = int(raw_seg.get("layer", raw_seg.get("layer_id", 1)) or 1)
        geom, norm_atomic = _expected_segment_to_linestring(raw_seg)
        if geom is None:
            covered_count += 1
            per_segment.append({"index": idx, "net": net, "layer": layer, "covered_ratio": 1.0, "passed": True})
            continue
        rb_u = unions.get((net.upper(), layer))
        ratio = 0.0 if (rb_u is None or rb_u.is_empty) else min(1.0, float(geom.intersection(rb_u).length) / float(geom.length))
        seg_ok = ratio >= float(min_coverage_ratio)
        if seg_ok:
            covered_count += 1
        else:
            affected_nets.add(net)
            if ratio < 0.05:
                missing_segments.extend(norm_atomic)
            else:
                reconciled = _extract_uncovered_subsegments(geom, rb_u, norm_atomic[0], tol)
                missing_segments.extend(reconciled if reconciled else norm_atomic)
        per_segment.append({"index": idx, "net": net, "layer": layer, "length_mil": round(float(geom.length), 3), "covered_ratio": round(ratio, 4), "passed": seg_ok})

    passed = len(missing_segments) == 0
    return {
        "passed": passed, "expected_count": len(expected_segments),
        "covered_count": covered_count, "dropped_count": len(expected_segments) - covered_count,
        "tol_mil": tol, "min_coverage_ratio": float(min_coverage_ratio), "segments": per_segment,
        "reconcile_plan": {"action": "none" if passed else "rewrite_missing_segments", "affected_nets": sorted(affected_nets), "missing_segments": missing_segments},
        "summary": (
            f"Centerline readback PASSED: {covered_count}/{len(expected_segments)} segments covered (tol={tol} mil)."
            if passed
            else f"Centerline readback FAILED: {len(expected_segments) - covered_count}/{len(expected_segments)} dropped/truncated; {len(missing_segments)} reconcile segment(s)."
        ),
    }
