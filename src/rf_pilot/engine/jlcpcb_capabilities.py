"""Official JLCPCB (jlcpcb.com / jlc.com) PCB Manufacturing Capabilities Loader & Classifier.

Loads `src/rf_pilot/data/jlcpcb_capabilities.yaml` (via pure-Python YAML parser) and provides
deterministic classification separating Vias (`VIA`) from Plated Through-Hole Pads (`PAD`):
- 4L/6L+ Vias: recognizes `0.30/0.40 mm` (`0.05 mm` annular ring, standard free), `0.25/0.35 mm`,
  `0.20/0.30 mm`, and `0.15/0.25 mm` (`min_via_annular_ring_mm: 0.05`, `0.048 mm` rounding tol).
- PTH Pads: enforces stricter solderability/drill-wander annular rings (`>= 0.15 mm` 2L, `>= 0.13 mm` 4L+).
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.parser import MIL_TO_MM, PadPrimitive, PcbDocument
from .pitfall_memory import parse_yaml_document

CAPABILITIES_YAML_PATH = Path(__file__).resolve().parents[1] / "data" / "jlcpcb_capabilities.yaml"
_DEFAULT_TOL_MM = 0.002
_DEFAULT_PRESET_TOL_MM = 0.005


def _sf(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except (TypeError, ValueError):
        return default


@lru_cache(maxsize=1)
def load_jlcpcb_capabilities() -> dict[str, Any]:
    """Load and cache the official JLCPCB capabilities table from YAML."""
    if not CAPABILITIES_YAML_PATH.is_file():
        raise FileNotFoundError(f"Missing JLCPCB capabilities YAML: {CAPABILITIES_YAML_PATH}")
    data = parse_yaml_document(CAPABILITIES_YAML_PATH.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "layer_tiers" not in data:
        raise ValueError(f"Invalid JLCPCB capabilities schema in {CAPABILITIES_YAML_PATH}")
    return data


def resolve_layer_tier(layer_count: int) -> str:
    """Map physical copper layer count to JLCPCB tier key (`2L`, `4L`, `6L_PLUS`)."""
    n = int(layer_count) if layer_count else 2
    return "2L" if n <= 2 else ("4L" if n <= 4 else "6L_PLUS")


def get_layer_tier_capabilities(layer_count: int) -> dict[str, Any]:
    """Return the capability dictionary for `layer_count` (`2L`, `4L`, or `6L_PLUS`)."""
    tiers = load_jlcpcb_capabilities().get("layer_tiers") or {}
    key = resolve_layer_tier(layer_count)
    tier = tiers.get(key)
    if not isinstance(tier, dict):
        raise KeyError(f"Layer tier '{key}' missing from JLCPCB capabilities YAML")
    return tier


def _match_via_preset(drill_mm: float, pad_mm: float, presets: list[dict[str, Any]], tol_mm: float) -> dict[str, Any] | None:
    best, best_err = None, float("inf")
    for p in presets:
        if not isinstance(p, dict):
            continue
        err = max(abs(drill_mm - _sf(p.get("drill_mm"))), abs(pad_mm - _sf(p.get("pad_mm"))))
        if err <= tol_mm and err < best_err:
            best, best_err = p, err
    return best


def _verdict(
    base: dict[str, Any], *, legal: bool, standard_free: bool, tier: str, severity: str, reason: str,
    matched_preset: str | None = None,
) -> dict[str, Any]:
    return {
        **base, "legal": legal, "standard_free": standard_free, "tier": tier,
        "severity": severity, "matched_preset": matched_preset, "reason": reason,
    }


def classify_via_against_jlcpcb(
    drill_mm: float,
    pad_mm: float,
    layer_count: int = 2,
    *,
    via_type: str = "NORMAL",
) -> dict[str, Any]:
    """Classify a PCB via (`drill_mm`, `pad_mm`) against JLCPCB 2L/4L/6L+ capabilities."""
    caps = load_jlcpcb_capabilities()
    tol = _sf(caps.get("rounding_tolerance_mm"), _DEFAULT_TOL_MM)
    preset_tol = _sf(caps.get("preset_match_tolerance_mm"), _DEFAULT_PRESET_TOL_MM)
    tier_key = resolve_layer_tier(layer_count)
    via_spec = get_layer_tier_capabilities(layer_count)["via"]

    d_mm, p_mm = _sf(drill_mm), _sf(pad_mm)
    annular_mm = 0.5 * (p_mm - d_mm)
    min_ring = _sf(via_spec.get("min_annular_ring_mm"), 0.05)
    std_ring = _sf(via_spec.get("standard_min_annular_ring_mm"), min_ring)
    rec_ring = _sf(via_spec.get("recommended_annular_ring_mm"), std_ring)
    std_drill, std_pad = _sf(via_spec.get("standard_min_drill_mm"), 0.30), _sf(via_spec.get("standard_min_pad_mm"), 0.40)
    adv_drill, adv_pad = _sf(via_spec.get("advanced_min_drill_mm"), 0.15), _sf(via_spec.get("advanced_min_pad_mm"), 0.25)

    vt_u = str(via_type or "NORMAL").strip().upper()
    if vt_u in ("BLIND", "BURIED", "MICROVIA") and tier_key == "6L_PLUS" and "blind_buried_laser_min_drill_mm" in via_spec:
        adv_drill = min(adv_drill, _sf(via_spec.get("blind_buried_laser_min_drill_mm"), 0.075))
        min_ring = max(min_ring, _sf(via_spec.get("blind_buried_laser_min_annular_ring_mm"), 0.075))

    base: dict[str, Any] = {
        "kind": "via", "layer_count": int(layer_count), "layer_tier": tier_key, "via_type": vt_u,
        "drill_mm": round(d_mm, 4), "pad_mm": round(p_mm, 4), "annular_ring_mm": round(annular_mm, 4),
        "min_annular_ring_mm": min_ring, "recommended_annular_ring_mm": rec_ring, "min_drill_mm": adv_drill,
    }
    if d_mm <= 0.0:
        return _verdict(base, legal=False, standard_free=False, tier="INVALID", severity="CRITICAL",
                        reason=f"Invalid via drill diameter ({d_mm:.4f} mm <= 0)")
    if p_mm <= d_mm + 1e-6:
        return _verdict(base, legal=False, standard_free=False, tier="DRILL_BREAKOUT", severity="CRITICAL",
                        reason=f"Via drill breakout: pad OD {p_mm:.3f} mm <= drill ID {d_mm:.3f} mm (ring {annular_mm:.4f} mm <= 0)")
    if annular_mm < min_ring - tol:
        return _verdict(base, legal=False, standard_free=False, tier="UNMANUFACTURABLE", severity="CRITICAL",
                        reason=f"Via annular ring {annular_mm:.4f} mm < JLCPCB {tier_key} hard floor {min_ring:.3f} mm (tol {min_ring - tol:.3f} mm)")
    if d_mm < adv_drill - tol or p_mm < adv_pad - tol:
        return _verdict(base, legal=False, standard_free=False, tier="UNMANUFACTURABLE", severity="CRITICAL",
                        reason=f"Via {d_mm:.3f}/{p_mm:.3f} mm below JLCPCB {tier_key} minimum capability {adv_drill:.2f}/{adv_pad:.2f} mm")

    matched = _match_via_preset(d_mm, p_mm, list(via_spec.get("legal_presets_mm") or []), preset_tol)
    if matched is not None:
        preset_str = f"{_sf(matched['drill_mm']):.2f}/{_sf(matched['pad_mm']):.2f} mm"
        is_std = str(matched.get("tier") or "") == "standard_free"
        return _verdict(
            base, legal=True, standard_free=is_std,
            tier="STANDARD_FREE" if is_std else "ADVANCED_PAID",
            severity="OK" if is_std else "INFO",
            matched_preset=preset_str,
            reason=str(matched.get("note") or f"Matches JLCPCB {tier_key} preset {preset_str}"),
        )

    if d_mm >= std_drill - tol and p_mm >= std_pad - tol and annular_mm >= std_ring - tol:
        return _verdict(base, legal=True, standard_free=True, tier="STANDARD_FREE", severity="OK",
                        reason=f"Via {d_mm:.3f}/{p_mm:.3f} mm meets JLCPCB {tier_key} standard free capability")
    return _verdict(base, legal=True, standard_free=False, tier="ADVANCED_PAID", severity="INFO",
                    reason=f"Via {d_mm:.3f}/{p_mm:.3f} mm within JLCPCB {tier_key} advanced/paid capability")


def classify_pth_against_jlcpcb(
    drill_mm: float,
    pad_mm: float,
    layer_count: int = 2,
) -> dict[str, Any]:
    """Classify a Plated Through-Hole (PTH) pad (`drill_mm`, `pad_mm`) against JLCPCB rules."""
    caps = load_jlcpcb_capabilities()
    tol = _sf(caps.get("rounding_tolerance_mm"), _DEFAULT_TOL_MM)
    tier_key = resolve_layer_tier(layer_count)
    pth_spec = get_layer_tier_capabilities(layer_count)["pth_pad"]

    d_mm, p_mm = _sf(drill_mm), _sf(pad_mm)
    annular_mm = 0.5 * (p_mm - d_mm)
    hard_floor = _sf(pth_spec.get("hard_floor_annular_ring_mm"), 0.075)
    min_ring = _sf(pth_spec.get("min_annular_ring_mm"), 0.15 if tier_key == "2L" else 0.13)
    rec_ring = _sf(pth_spec.get("recommended_annular_ring_mm"), 0.20 if tier_key == "2L" else 0.15)
    min_drill = _sf(pth_spec.get("min_drill_mm"), 0.20)

    base: dict[str, Any] = {
        "kind": "pth_pad", "layer_count": int(layer_count), "layer_tier": tier_key,
        "drill_mm": round(d_mm, 4), "pad_mm": round(p_mm, 4), "annular_ring_mm": round(annular_mm, 4),
        "hard_floor_annular_ring_mm": hard_floor, "min_annular_ring_mm": min_ring,
        "recommended_annular_ring_mm": rec_ring, "min_drill_mm": min_drill,
    }
    if d_mm <= 0.0:
        return _verdict(base, legal=False, standard_free=False, tier="INVALID", severity="CRITICAL",
                        reason=f"Invalid PTH drill diameter ({d_mm:.4f} mm <= 0)")
    if p_mm <= d_mm + 1e-6:
        return _verdict(base, legal=False, standard_free=False, tier="DRILL_BREAKOUT", severity="CRITICAL",
                        reason=f"PTH pad drill breakout: pad {p_mm:.3f} mm <= drill {d_mm:.3f} mm (ring {annular_mm:.4f} mm <= 0)")
    if annular_mm < hard_floor - tol:
        return _verdict(base, legal=False, standard_free=False, tier="UNMANUFACTURABLE", severity="CRITICAL",
                        reason=f"PTH pad annular ring {annular_mm:.4f} mm < JLCPCB hard floor {hard_floor:.3f} mm")
    if d_mm < min_drill - tol:
        return _verdict(base, legal=False, standard_free=False, tier="UNMANUFACTURABLE", severity="CRITICAL",
                        reason=f"PTH drill {d_mm:.3f} mm < JLCPCB minimum PTH drill {min_drill:.2f} mm")
    if annular_mm < min_ring - tol:
        return _verdict(base, legal=False, standard_free=False, tier="BELOW_JLC_PTH_STANDARD", severity="WARNING",
                        reason=f"PTH pad annular ring {annular_mm:.4f} mm < JLCPCB {tier_key} PTH standard {min_ring:.3f} mm")
    if annular_mm < rec_ring - tol:
        return _verdict(base, legal=True, standard_free=True, tier="MINIMUM_CAPABILITY", severity="INFO",
                        reason=f"PTH pad annular ring {annular_mm:.4f} mm meets {min_ring:.2f} mm floor (< recommended {rec_ring:.2f} mm)")
    return _verdict(base, legal=True, standard_free=True, tier="STANDARD_FREE", severity="OK",
                    reason=f"PTH pad annular ring {annular_mm:.3f} mm meets JLCPCB {tier_key} recommended spec")


def _extract_pth_pad_dims_mm(pad: PadPrimitive) -> tuple[float, float] | None:
    """Return `(drill_mm, pad_mm)` representing the tightest annular ring axis of a PTH pad."""
    raw = pad.raw if isinstance(pad.raw, dict) else {}
    if raw.get("plated") is False:
        return None
    hole = pad.hole
    if not isinstance(hole, dict):
        return None
    hw_mil, hh_mil = _sf(hole.get("width")), _sf(hole.get("height"))
    if hw_mil <= 0.1 and hh_mil <= 0.1:
        return None
    dp = pad.default_pad
    if not isinstance(dp, dict) or str(dp.get("padType") or "").strip().upper() in ("NO_PAD", "NPTH", "HOLE"):
        return None
    pw_mil, ph_mil = _sf(dp.get("width")), _sf(dp.get("height"))
    if pw_mil <= 0.1 or ph_mil <= 0.1:
        return None
    hw_mm, hh_mm, pw_mm, ph_mm = hw_mil * MIL_TO_MM, hh_mil * MIL_TO_MM, pw_mil * MIL_TO_MM, ph_mil * MIL_TO_MM
    if str(hole.get("holeType") or "ROUND").strip().upper() == "SLOT" and hw_mm > 0.0 and hh_mm > 0.0:
        p_lo, p_hi = min(pw_mm, ph_mm), max(pw_mm, ph_mm)
        h_lo, h_hi = min(hw_mm, hh_mm), max(hw_mm, hh_mm)
        # Mechanical peg/shield slots exported with zero-margin on pad/hole boundary (e.g. 67x32/67x32 or 46x46/96x47)
        if abs(p_lo - h_lo) <= 0.03 and (abs(p_hi - h_hi) <= 0.03 or p_lo == p_hi):
            return None
        return (h_lo, p_lo) if (p_lo - h_lo) <= (p_hi - h_hi) else (h_hi, p_hi)
    d_mm, p_mm = max(hw_mm, hh_mm), min(pw_mm, ph_mm)
    if abs(p_mm - d_mm) <= 0.02 and not (pad.net_name or "").strip():
        return None
    return d_mm, p_mm


def audit_jlcpcb_via_and_pth_rules(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
) -> list[dict[str, Any]]:
    """Audit all VIA and PTH PAD primitives separately against official JLCPCB capabilities."""
    layer_count = len(doc.copper_layer_ids() or [1, 2])
    tier_key = resolve_layer_tier(layer_count)
    p2c = pad_to_comp or {}
    findings: list[dict[str, Any]] = []

    bad_vias = [
        (via, v) for via in doc.vias.values()
        if (via.hole_diameter > 0.0 or via.via_diameter > 0.0)
        and not (v := classify_via_against_jlcpcb(via.hole_diameter * MIL_TO_MM, via.via_diameter * MIL_TO_MM, layer_count, via_type=via.via_type))["legal"]
    ]
    if bad_vias:
        bad_vias.sort(key=lambda item: item[1]["annular_ring_mm"])
        w_via, w_ver = bad_vias[0]
        locs = [(round(v.center_x, 1), round(v.center_y, 1)) for v, _ in bad_vias[:15]]
        findings.append({
            "code": "VIA_DRILL_BREAKOUT" if any(v["tier"] == "DRILL_BREAKOUT" for _, v in bad_vias) else "VIA_ANNULAR_RING_VIOLATION",
            "severity": "CRITICAL", "confidence": "CONFIRMED", "category": "dfm_manufacturability",
            "message": (
                f"JLCPCB {tier_key} 过孔工艺违规：检测到 {len(bad_vias)} 颗不满足硬性制造下限的过孔"
                f"（最差孔径/焊盘 {w_ver['drill_mm']:.3f}/{w_ver['pad_mm']:.3f} mm，"
                f"单边焊环 {w_ver['annular_ring_mm']:.4f} mm < {w_ver['min_annular_ring_mm']:.3f} mm）@ {locs[:4]} mil"
            ),
            "net_name": w_via.net_name or "", "location_mil": locs[0],
            "metrics": {
                "layer_tier": tier_key, "layer_count": layer_count, "violation_count": len(bad_vias),
                "worst_drill_mm": w_ver["drill_mm"], "worst_pad_mm": w_ver["pad_mm"],
                "worst_annular_ring_mm": w_ver["annular_ring_mm"], "min_annular_ring_mm": w_ver["min_annular_ring_mm"],
                "tier": w_ver["tier"], "via_locations_mil": locs,
            },
        })

    crit_pths: list[tuple[PadPrimitive, dict[str, Any], str]] = []
    warn_pths: list[tuple[PadPrimitive, dict[str, Any], str]] = []
    for pad in doc.pads.values():
        if (dims := _extract_pth_pad_dims_mm(pad)) is None:
            continue
        if not (verdict := classify_pth_against_jlcpcb(dims[0], dims[1], layer_count))["legal"]:
            cid = p2c.get(pad.id, "")
            entry = (pad, verdict, (doc.components[cid].designator or cid) if cid in doc.components else "")
            (crit_pths if verdict["severity"] == "CRITICAL" else warn_pths).append(entry)
    for bucket, sev, code in (
        (crit_pths, "CRITICAL", "PTH_PAD_ANNULAR_RING_VIOLATION"),
        (warn_pths, "WARNING", "PTH_PAD_ANNULAR_RING_WARNING"),
    ):
        if not bucket:
            continue
        bucket.sort(key=lambda item: item[1]["annular_ring_mm"])
        w_pad, w_ver, _ = bucket[0]
        des_list = sorted({d for _, _, d in bucket if d})[:15]
        refs = [f"{d}.{p.num}" if (d and p.num) else (d or str(p.num or p.id)) for p, _, d in bucket[:10]]
        lim = w_ver["hard_floor_annular_ring_mm"] if sev == "CRITICAL" else w_ver["min_annular_ring_mm"]
        findings.append({
            "code": code, "severity": sev, "confidence": "CONFIRMED", "category": "dfm_manufacturability",
            "message": (
                f"JLCPCB {tier_key} 插件焊盘 (PTH) 焊环不足：共 {len(bucket)} 个通孔焊盘 ({', '.join(refs[:5])}) "
                f"最小单边焊环仅 {w_ver['annular_ring_mm']:.3f} mm < {lim:.3f} mm "
                f"(孔径 {w_ver['drill_mm']:.3f} mm / 焊盘 {w_ver['pad_mm']:.3f} mm)"
            ),
            "designators": des_list, "net_name": w_pad.net_name or "",
            "location_mil": (round(w_pad.center_x, 1), round(w_pad.center_y, 1)),
            "metrics": {
                "layer_tier": tier_key, "layer_count": layer_count, "violation_count": len(bucket),
                "worst_drill_mm": w_ver["drill_mm"], "worst_pad_mm": w_ver["pad_mm"],
                "worst_annular_ring_mm": w_ver["annular_ring_mm"], "min_annular_ring_mm": lim,
                "tier": w_ver["tier"], "pad_refs": refs,
            },
        })
    return findings
