"""Post-Mutation Safety & Blast-Radius Guard for EasyEDA PCB/Schematic Mutations.

Provides three deterministic defensive invariants embedded directly inside existing
mutation executors & `self_heal.py` (zero new MCP tools):

1. Full-Board Pad-Net Blast-Radius Guard (`snapshot_pad_nets`, `verify_pad_net_blast_radius`,
   `rollback_project_dir_from_backup`):
   Snapshots every `(DESIGNATOR, PIN) -> NET` assignment before & after mutation and detects
   any unauthorized drift on untouched components (e.g. modifying U4 accidentally shifting
   nets on D3/D4/R8/R9), triggering atomic rollback from backup when violated.

2. ERC / DRC / Preflight Signature-Level Set Diff (`extract_drc_signatures`,
   `extract_erc_signatures`, `extract_preflight_signatures`, `diff_diagnostic_signatures`):
   Compares diagnostic multisets by canonical structural signature instead of raw counts,
   catching masked regressions where total error count drops (e.g. 2 -> 1) while a brand-new
   error signature was silently introduced.

3. Same-Package Pad-Geometry Compatibility Pre-Check (`extract_component_pad_geometry`,
   `check_pad_geometry_compatibility`):
   Compares normalized local pad centers `(cx, cy)`, dimensions `(w, h)`, hole type, and pin
   numbering across 0°/90°/180°/270° rotations before same-package component cutover,
   distinguishing mechanical pad-geometry mismatch from same-outline pin-order permutation.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, field
import math
from pathlib import Path
import re
import shutil
from typing import Any, Iterable

from ..eprj3.geometry import pad_to_geometry
from ..eprj3.parser import MIL_TO_MM, MM_TO_MIL, ComponentPrimitive, PadPrimitive, PcbDocument, pad_belongs_to_comp_id

__all__ = [
    "PadGeomSpec",
    "PadNetSnapshot",
    "snapshot_pad_nets",
    "verify_pad_net_blast_radius",
    "rollback_project_dir_from_backup",
    "extract_drc_signatures",
    "extract_erc_signatures",
    "extract_preflight_signatures",
    "diff_diagnostic_signatures",
    "extract_component_pad_geometry",
    "check_pad_geometry_compatibility",
    "precheck_bom_swap_pad_geometry",
    "derive_authorized_designators_from_reshape",
    "derive_authorized_pin_nets_from_reshape",
    "evaluate_reshape_mutation_guard",
]


@dataclass(frozen=True)
class PadNetSnapshot:
    """Immutable full-board `(DESIGNATOR_UPPER, PIN_STR) -> NET` connectivity snapshot."""

    pad_nets: dict[tuple[str, str], str] = field(default_factory=dict)
    designators: frozenset[str] = field(default_factory=frozenset)
    pad_count: int = 0


@dataclass(frozen=True)
class PadGeomSpec:
    """Component-local normalized pad geometry (units: mil, centered at pad-cloud centroid)."""

    pin: str
    cx_mil: float
    cy_mil: float
    width_mil: float
    height_mil: float
    is_th: bool = False
    layer_id: int = 1


# ---------------------------------------------------------------------------
# 1. Full-Board Pad-Net Blast-Radius Guard & Atomic Rollback
# ---------------------------------------------------------------------------


def _build_comp_prefix_buckets(doc: PcbDocument) -> dict[str, list[ComponentPrimitive]]:
    buckets: dict[str, list[ComponentPrimitive]] = defaultdict(list)
    for comp in doc.components.values():
        if len(comp.id) >= 4:
            buckets[comp.id[:4]].append(comp)
        else:
            buckets[""].append(comp)
    for lst in buckets.values():
        lst.sort(key=lambda c: len(c.id), reverse=True)
    return buckets


def _find_pad_owner(pad_id: str, buckets: dict[str, list[ComponentPrimitive]]) -> ComponentPrimitive | None:
    if len(pad_id) >= 4:
        for comp in buckets.get(pad_id[:4], ()):
            if pad_belongs_to_comp_id(pad_id, comp.id):
                return comp
    for comp in buckets.get("", ()):
        if pad_belongs_to_comp_id(pad_id, comp.id):
            return comp
    return None


def snapshot_pad_nets(doc: PcbDocument) -> PadNetSnapshot:
    """Capture an O(N) deterministic full-board `(DESIGNATOR, PIN) -> NET` map."""
    buckets = _build_comp_prefix_buckets(doc)
    net_sets: dict[tuple[str, str], set[str]] = {}
    des_set: set[str] = set()

    for comp in doc.components.values():
        des = (comp.designator or "").strip().upper()
        if des and not des.startswith("={"):
            des_set.add(des)

    pad_seen = 0
    for pad in doc.pads.values():
        owner = _find_pad_owner(pad.id, buckets)
        if owner is None:
            continue
        des = (owner.designator or "").strip().upper()
        if not des or des.startswith("={"):
            continue
        des_set.add(des)
        pin = str(pad.num if pad.num not in (None, "") else pad.id).strip()
        key = (des, pin)
        bucket = net_sets.setdefault(key, set())
        net = (pad.net_name or "").strip()
        if net:
            bucket.add(net)
        pad_seen += 1

    # Merge explicit component_pin_nets (covers PAD_NET records on components with/without PAD primitives)
    for cid, pin_map in doc.component_pin_nets.items():
        comp = doc.components.get(cid)
        if comp is None:
            continue
        des = (comp.designator or "").strip().upper()
        if not des or des.startswith("={"):
            continue
        des_set.add(des)
        for pin_raw, net_raw in pin_map.items():
            pin = str(pin_raw).strip()
            if not pin:
                continue
            key = (des, pin)
            bucket = net_sets.setdefault(key, set())
            net = (net_raw or "").strip()
            if net:
                bucket.add(net)

    flat: dict[tuple[str, str], str] = {
        k: "|".join(sorted(v)) if v else ""
        for k, v in sorted(net_sets.items())
    }
    return PadNetSnapshot(
        pad_nets=flat,
        designators=frozenset(des_set),
        pad_count=max(pad_seen, len(flat)),
    )


def verify_pad_net_blast_radius(
    before: PadNetSnapshot,
    after: PadNetSnapshot,
    *,
    authorized_designators: Iterable[str] | None = None,
    authorized_pin_nets: Iterable[tuple[str, str]] | None = None,
    authorized_nets: Iterable[str] | None = None,
    allow_new_designators: bool = True,
    allow_removed_designators: Iterable[str] | None = None,
) -> dict[str, Any]:
    """Compare full-board pad-to-net snapshots and flag any unauthorized collateral drift."""
    auth_des = {str(d).strip().upper() for d in (authorized_designators or ()) if str(d).strip()}
    auth_pins = {
        (str(d).strip().upper(), str(p).strip())
        for d, p in (authorized_pin_nets or ())
        if str(d).strip() and str(p).strip()
    }
    auth_nets = {str(n).strip().upper() for n in (authorized_nets or ()) if str(n).strip()}
    allow_rm = {str(d).strip().upper() for d in (allow_removed_designators or ()) if str(d).strip()} | auth_des

    added_des = after.designators - before.designators
    unauth_removed = sorted((before.designators - after.designators) - allow_rm)

    authorized_changes: list[dict[str, Any]] = []
    unauthorized_drifts: list[dict[str, Any]] = []

    all_keys = sorted(set(before.pad_nets.keys()) | set(after.pad_nets.keys()))
    for des, pin in all_keys:
        b_net = before.pad_nets.get((des, pin), "")
        a_net = after.pad_nets.get((des, pin), "")
        if b_net == a_net:
            continue
        is_authorized = (
            (des in auth_des)
            or ((des, pin) in auth_pins)
            or (allow_new_designators and des in added_des)
            or (des in allow_rm and des not in after.designators)
            or (
                bool(auth_nets)
                and bool(b_net)
                and bool(a_net)
                and (b_net.upper() in auth_nets)
                and (a_net.upper() in auth_nets)
            )
        )
        entry = {
            "designator": des,
            "pin": pin,
            "before_net": b_net,
            "after_net": a_net,
        }
        if is_authorized:
            authorized_changes.append(entry)
        else:
            unauthorized_drifts.append(entry)

    unauth_des = sorted({d["designator"] for d in unauthorized_drifts} | set(unauth_removed))
    passed = (len(unauthorized_drifts) == 0) and (len(unauth_removed) == 0)
    summary = (
        f"Verified {len(all_keys)} pad-net mappings: 0 unauthorized drifts "
        f"({len(authorized_changes)} authorized change(s))."
        if passed
        else (
            f"BLAST-RADIUS VIOLATION: {len(unauthorized_drifts)} unauthorized pad-net drift(s) "
            f"and {len(unauth_removed)} unauthorized removed component(s) across {unauth_des[:10]}."
        )
    )
    return {
        "passed": passed,
        "checked_pad_count": len(all_keys),
        "authorized_designators": sorted(auth_des),
        "authorized_pin_nets": [list(pair) for pair in sorted(auth_pins)],
        "authorized_changes_count": len(authorized_changes),
        "authorized_changes": authorized_changes[:40],
        "unauthorized_drift_count": len(unauthorized_drifts),
        "unauthorized_designators": unauth_des,
        "unauthorized_drifts": unauthorized_drifts[:60],
        "unauthorized_removed_components": unauth_removed,
        "added_designators": sorted(added_des),
        "summary": summary,
    }


def rollback_project_dir_from_backup(target_dir: str | Path, backup_dir: str | Path) -> bool:
    """Atomically restore `target_dir` from `backup_dir` (dir, `.eprj3`, or `.epcb2`) without touching `backup_dir`."""
    tgt = Path(target_dir)
    bak = Path(backup_dir)
    if not bak.exists():
        return False
    if bak.is_file() and bak.suffix.lower() == ".eprj3":
        bak = bak.parent
    elif bak.is_file() and bak.suffix.lower() == ".epcb2":
        if tgt.is_dir():
            if bak.parent.name.lower() == "pcb" and any(bak.parent.parent.glob("*.eprj3")):
                bak = bak.parent.parent
            else:
                # Standalone .epcb2 source restored into target_dir
                existing_epcbs = sorted(tgt.rglob("*.epcb2"))
                dest_file = existing_epcbs[0] if existing_epcbs else (tgt / bak.name)
                dest_file.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(bak, dest_file)
                return True
        else:
            tgt.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(bak, tgt)
            return True
    tmp_dir = tgt.parent / f"_{tgt.name}_rollback_tmp"
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir)
    shutil.copytree(bak, tmp_dir)
    if tgt.exists():
        shutil.rmtree(tgt)
    shutil.move(str(tmp_dir), str(tgt))
    return True


# ---------------------------------------------------------------------------
# 2. ERC / DRC / Preflight Signature-Level Set Diff
# ---------------------------------------------------------------------------


def _quantize_xy(node: dict[str, Any], grid_mil: float = 10.0) -> str:
    x = node.get("x") if node.get("x") is not None else node.get("centerX")
    y = node.get("y") if node.get("y") is not None else node.get("centerY")
    if isinstance(x, (int, float)) and isinstance(y, (int, float)):
        qx = int(round(float(x) / grid_mil) * grid_mil)
        qy = int(round(float(y) / grid_mil) * grid_mil)
        return f"@{qx},{qy}"
    loc = node.get("location_mil")
    if isinstance(loc, (list, tuple)) and len(loc) >= 2:
        try:
            qx = int(round(float(loc[0]) / grid_mil) * grid_mil)
            qy = int(round(float(loc[1]) / grid_mil) * grid_mil)
            return f"@{qx},{qy}"
        except (ValueError, TypeError):
            return ""
    return ""


def _norm_token(val: Any) -> str:
    s = re.sub(r"\s+", " ", str(val or "").strip())
    return s[:80]


def _extract_leaf_entities(leaf: dict[str, Any]) -> str:
    tokens: list[str] = []
    for key in ("net", "net1", "net2", "netName", "designator", "obj1", "obj2", "object1", "object2", "name", "title"):
        v = leaf.get(key)
        if isinstance(v, str) and v.strip():
            tokens.append(_norm_token(v))
        elif isinstance(v, dict):
            sub_v = v.get("name") or v.get("designator") or v.get("net") or v.get("primitiveType")
            if sub_v:
                tokens.append(_norm_token(sub_v))
    for key in ("nets", "designators", "objects", "primitives"):
        arr = leaf.get(key)
        if isinstance(arr, list):
            for el in arr[:6]:
                if isinstance(el, str) and el.strip():
                    tokens.append(_norm_token(el))
                elif isinstance(el, dict):
                    sub_v = el.get("name") or el.get("designator") or el.get("net")
                    if sub_v:
                        tokens.append(_norm_token(sub_v))
    if not tokens and leaf.get("message"):
        tokens.append(_norm_token(leaf["message"]))
    return ",".join(sorted(set(tokens)))


def extract_drc_signatures(drc_detail: Any) -> Counter[str]:
    """Extract canonical multiset signatures from EasyEDA Pro `drcDetail` (or `NativeDrcResult.raw`)."""
    sigs: Counter[str] = Counter()
    if isinstance(drc_detail, dict) and "drcDetail" in drc_detail:
        drc_detail = drc_detail.get("drcDetail")
    if not isinstance(drc_detail, list):
        return sigs

    def _emit_leaf(cat: str, sub: str, leaf: Any) -> None:
        if isinstance(leaf, dict):
            layer = _norm_token(leaf.get("layer") or leaf.get("layerName") or leaf.get("layerId") or "")
            ent = _extract_leaf_entities(leaf)
            xy = _quantize_xy(leaf)
            parts = [p for p in (cat, sub, f"L={layer}" if layer else "", ent, xy) if p]
            sigs["|".join(parts) if parts else "DRC|UNKNOWN"] += 1
        else:
            parts = [p for p in (cat, sub, _norm_token(leaf)) if p]
            sigs["|".join(parts) if parts else "DRC|UNKNOWN"] += 1

    for cat_node in drc_detail:
        if not isinstance(cat_node, dict):
            _emit_leaf("DRC", "", cat_node)
            continue
        cat_name = _norm_token(cat_node.get("name") or cat_node.get("rule") or cat_node.get("ruleName") or "DRC")
        sub_list = cat_node.get("list")
        if isinstance(sub_list, list):
            for sub_node in sub_list:
                if isinstance(sub_node, dict) and isinstance(sub_node.get("list"), list):
                    sub_name = _norm_token(sub_node.get("name") or sub_node.get("ruleName") or "")
                    for leaf in sub_node["list"]:
                        _emit_leaf(cat_name, sub_name, leaf)
                else:
                    _emit_leaf(cat_name, "", sub_node)
        else:
            _emit_leaf(cat_name, "", cat_node)
    return sigs


def extract_erc_signatures(erc_detail: Any) -> Counter[str]:
    """Extract canonical multiset signatures from EasyEDA Pro `ercDetail` or `NativeErcResult.violations`."""
    sigs: Counter[str] = Counter()
    if isinstance(erc_detail, dict):
        if "violations" in erc_detail:
            erc_detail = erc_detail.get("violations")
        elif "detail" in erc_detail:
            erc_detail = erc_detail.get("detail")
    if not isinstance(erc_detail, list):
        return sigs

    for item in erc_detail:
        if not isinstance(item, dict):
            continue
        vtype = _norm_token(item.get("type") or "warn").lower()
        rule = _norm_token(item.get("rule") or item.get("name") or "UNKNOWN_RULE")
        prims = item.get("primitives") if isinstance(item.get("primitives"), list) else []
        if prims:
            for p in prims:
                pname = _norm_token(p.get("name") or p.get("primitiveId") or "") if isinstance(p, dict) else _norm_token(p)
                sigs[f"{vtype}|{rule}|{pname}" if pname else f"{vtype}|{rule}"] += 1
        else:
            cnt = max(1, int(item.get("count") or 1))
            sigs[f"{vtype}|{rule}"] += cnt
    return sigs


def extract_preflight_signatures(
    findings: Iterable[Any],
    *,
    severities: tuple[str, ...] = ("CRITICAL", "WARNING"),
) -> Counter[str]:
    """Extract canonical multiset signatures from preflight audit findings (`CRITICAL`/`WARNING`)."""
    allow_sev = {s.upper() for s in severities}
    sigs: Counter[str] = Counter()
    for f in findings:
        if isinstance(f, dict):
            sev = str(f.get("severity") or "").upper()
            code = str(f.get("code") or "")
            net = str(f.get("net_name") or "").strip().upper()
            des_list = sorted({str(d).strip().upper() for d in (f.get("designators") or []) if str(d).strip()})
            xy = _quantize_xy(f)
        else:
            sev = str(getattr(f, "severity", "") or "").upper()
            code = str(getattr(f, "code", "") or "")
            net = str(getattr(f, "net_name", "") or "").strip().upper()
            des_list = sorted({str(d).strip().upper() for d in (getattr(f, "designators", None) or []) if str(d).strip()})
            loc = getattr(f, "location_mil", None)
            xy = _quantize_xy({"location_mil": loc}) if loc else ""
        if sev not in allow_sev or not code:
            continue
        parts = [sev, code]
        if net:
            parts.append(f"NET={net}")
        if des_list:
            parts.append(f"DES={','.join(des_list[:4])}")
        if xy:
            parts.append(xy)
        sigs["|".join(parts)] += 1
    return sigs


def diff_diagnostic_signatures(
    before_sigs: Counter[str],
    after_sigs: Counter[str],
    *,
    kind: str = "DRC",
) -> dict[str, Any]:
    """Compute multiset difference catching newly introduced signatures even when total count drops."""
    introduced_c = after_sigs - before_sigs
    resolved_c = before_sigs - after_sigs
    persisted_c = before_sigs & after_sigs

    before_cnt = int(sum(before_sigs.values()))
    after_cnt = int(sum(after_sigs.values()))
    intro_cnt = int(sum(introduced_c.values()))
    res_cnt = int(sum(resolved_c.values()))
    pers_cnt = int(sum(persisted_c.values()))
    masked_reg = (intro_cnt > 0) and (after_cnt <= before_cnt)

    introduced_list = [sig for sig, n in sorted(introduced_c.items()) for _ in range(n)]
    resolved_list = [sig for sig, n in sorted(resolved_c.items()) for _ in range(n)]
    return {
        "kind": kind,
        "passed": intro_cnt == 0,
        "before_count": before_cnt,
        "after_count": after_cnt,
        "net_delta": after_cnt - before_cnt,
        "introduced_count": intro_cnt,
        "resolved_count": res_cnt,
        "persisted_count": pers_cnt,
        "regression_detected": intro_cnt > 0,
        "masked_regression": masked_reg,
        "introduced_signatures": introduced_list[:50],
        "resolved_signatures": resolved_list[:50],
        "summary": (
            f"{kind} signature diff: {before_cnt} -> {after_cnt} "
            f"(resolved={res_cnt}, introduced={intro_cnt}, persisted={pers_cnt})"
            + (" [MASKED REGRESSION: total count did not rise, but new error signature(s) appeared!]" if masked_reg else "")
        ),
    }


# ---------------------------------------------------------------------------
# 3. Same-Package Pad-Geometry Compatibility Pre-Check
# ---------------------------------------------------------------------------


def _pad_wh_mil(pad: PadPrimitive) -> tuple[float, float]:
    dp = pad.default_pad
    if isinstance(dp, dict):
        w = float(dp.get("width", 0.0) or 0.0)
        h = float(dp.get("height", 0.0) or 0.0)
        if w > 0.1 and h > 0.1:
            return w, h
    x0, y0, x1, y1 = pad_to_geometry(pad).bounds
    return max(x1 - x0, 1.0), max(y1 - y0, 1.0)


def _rotate_xy(x: float, y: float, angle_deg: float) -> tuple[float, float]:
    rad = math.radians(angle_deg)
    c, s = math.cos(rad), math.sin(rad)
    return x * c - y * s, x * s + y * c


def _normalize_pad_specs(specs: list[PadGeomSpec]) -> list[PadGeomSpec]:
    if not specs:
        return []
    mx = sum(p.cx_mil for p in specs) / len(specs)
    my = sum(p.cy_mil for p in specs) / len(specs)
    return [
        PadGeomSpec(
            pin=str(p.pin).strip(),
            cx_mil=round(p.cx_mil - mx, 3),
            cy_mil=round(p.cy_mil - my, 3),
            width_mil=round(p.width_mil, 3),
            height_mil=round(p.height_mil, 3),
            is_th=bool(p.is_th),
            layer_id=int(p.layer_id),
        )
        for p in specs
    ]


def _coerce_pad_specs(raw_pads: Iterable[PadGeomSpec | dict[str, Any]]) -> list[PadGeomSpec]:
    out: list[PadGeomSpec] = []
    for idx, item in enumerate(raw_pads, start=1):
        if isinstance(item, PadGeomSpec):
            out.append(item)
            continue
        pin = str(item.get("pin") or item.get("num") or item.get("number") or idx).strip()
        if "cx_mil" in item or "cy_mil" in item:
            cx, cy = float(item.get("cx_mil", 0.0)), float(item.get("cy_mil", 0.0))
        elif "cx_mm" in item or "cy_mm" in item:
            cx, cy = float(item.get("cx_mm", 0.0)) * MM_TO_MIL, float(item.get("cy_mm", 0.0)) * MM_TO_MIL
        else:
            cx, cy = float(item.get("x", 0.0)), float(item.get("y", 0.0))
        if "width_mil" in item or "height_mil" in item:
            w, h = float(item.get("width_mil", 20.0)), float(item.get("height_mil", 20.0))
        elif "width_mm" in item or "height_mm" in item:
            w, h = float(item.get("width_mm", 0.5)) * MM_TO_MIL, float(item.get("height_mm", 0.5)) * MM_TO_MIL
        else:
            w, h = float(item.get("width", 20.0)), float(item.get("height", 20.0))
        out.append(
            PadGeomSpec(
                pin=pin,
                cx_mil=cx,
                cy_mil=cy,
                width_mil=w,
                height_mil=h,
                is_th=bool(item.get("is_th") or item.get("hole")),
                layer_id=int(item.get("layer_id") or (12 if item.get("is_th") else 1)),
            )
        )
    return _normalize_pad_specs(out)


def extract_component_pad_geometry(doc: PcbDocument, designator_or_cid: str) -> list[PadGeomSpec]:
    """Extract component-local, centroid-centered pad geometry for a board component."""
    key = str(designator_or_cid or "").strip()
    key_u = key.upper()
    comp = doc.components.get(key) or next(
        (c for c in doc.components.values() if (c.designator or "").strip().upper() == key_u),
        None,
    )
    if comp is None:
        return []
    raw_specs: list[PadGeomSpec] = []
    for pad in doc.pads.values():
        if not pad_belongs_to_comp_id(pad.id, comp.id):
            continue
        dx, dy = float(pad.center_x) - float(comp.x), float(pad.center_y) - float(comp.y)
        lx, ly = _rotate_xy(dx, dy, -float(comp.angle))
        w, h = _pad_wh_mil(pad)
        rel_ang = (float(pad.pad_angle) - float(comp.angle)) % 180.0
        if 45.0 <= rel_ang <= 135.0:
            w, h = h, w
        is_th = bool(pad.hole) or int(pad.layer_id) == 12
        raw_specs.append(
            PadGeomSpec(
                pin=str(pad.num if pad.num not in (None, "") else pad.id).strip(),
                cx_mil=lx,
                cy_mil=ly,
                width_mil=w,
                height_mil=h,
                is_th=is_th,
                layer_id=int(pad.layer_id),
            )
        )
    return _normalize_pad_specs(raw_specs)


def _best_geometric_silhouette_error(
    src: list[PadGeomSpec],
    tgt: list[PadGeomSpec],
    rot_deg: float,
) -> float:
    """Nearest-neighbor Hausdorff-like max center delta ignoring pin numbers (for permutation detection)."""
    if len(src) != len(tgt) or not src:
        return float("inf")
    rot_tgt = [_rotate_xy(p.cx_mil, p.cy_mil, rot_deg) for p in tgt]
    used: set[int] = set()
    worst = 0.0
    for sp in sorted(src, key=lambda p: (p.cx_mil, p.cy_mil, p.pin)):
        best_i, best_d = -1, float("inf")
        for idx, (tx, ty) in enumerate(rot_tgt):
            if idx in used:
                continue
            d = math.hypot(sp.cx_mil - tx, sp.cy_mil - ty)
            if d < best_d:
                best_d, best_i = d, idx
        if best_i < 0:
            return float("inf")
        used.add(best_i)
        worst = max(worst, best_d)
    return worst


def check_pad_geometry_compatibility(
    source_pads: Iterable[PadGeomSpec | dict[str, Any]],
    target_pads: Iterable[PadGeomSpec | dict[str, Any]],
    *,
    center_tol_mil: float = 4.0,
    size_tol_mil: float = 6.0,
    size_tol_ratio: float = 0.35,
    check_rotations: bool = True,
) -> dict[str, Any]:
    """Verify whether two footprints are physically and pin-for-pin drop-in compatible."""
    src = _coerce_pad_specs(source_pads)
    tgt = _coerce_pad_specs(target_pads)
    if not src or not tgt:
        return {
            "compatible": False,
            "reason": "MISSING_PAD_GEOMETRY",
            "pin_count_source": len(src),
            "pin_count_target": len(tgt),
            "mismatches": [{"kind": "missing_pads", "detail": "Source or target footprint has 0 pads."}],
            "summary": "Pad-geometry compatibility check failed: missing pad geometry.",
        }

    src_by_pin: dict[str, list[PadGeomSpec]] = defaultdict(list)
    tgt_by_pin: dict[str, list[PadGeomSpec]] = defaultdict(list)
    for p in src:
        src_by_pin[p.pin].append(p)
    for p in tgt:
        tgt_by_pin[p.pin].append(p)

    rotations = (0.0, 90.0, 180.0, 270.0) if check_rotations else (0.0,)
    best_eval: tuple[int, float, float, float, list[dict[str, Any]]] | None = None

    for rot in rotations:
        mismatches: list[dict[str, Any]] = []
        max_cd = 0.0
        max_sd = 0.0

        if len(src) != len(tgt):
            mismatches.append({
                "kind": "pad_count_mismatch",
                "source_count": len(src),
                "target_count": len(tgt),
            })

        missing_pins = sorted(set(src_by_pin) - set(tgt_by_pin))
        extra_pins = sorted(set(tgt_by_pin) - set(src_by_pin))
        if missing_pins or extra_pins:
            mismatches.append({
                "kind": "pin_number_set_mismatch",
                "missing_in_target": missing_pins,
                "extra_in_target": extra_pins,
            })

        for pin in sorted(set(src_by_pin) & set(tgt_by_pin)):
            s_list = src_by_pin[pin]
            t_list = tgt_by_pin[pin]
            if len(s_list) != len(t_list):
                mismatches.append({
                    "kind": "pin_multiplicity_mismatch",
                    "pin": pin,
                    "source_pads": len(s_list),
                    "target_pads": len(t_list),
                })
            t_rot = []
            for tp in t_list:
                rx, ry = _rotate_xy(tp.cx_mil, tp.cy_mil, rot)
                rw, rh = (tp.height_mil, tp.width_mil) if int(rot) in (90, 270) else (tp.width_mil, tp.height_mil)
                t_rot.append((rx, ry, rw, rh, tp.is_th))
            used_t: set[int] = set()
            for sp in s_list:
                best_ti, best_d = -1, float("inf")
                for ti, (rx, ry, _rw, _rh, _th) in enumerate(t_rot):
                    if ti in used_t:
                        continue
                    d = math.hypot(sp.cx_mil - rx, sp.cy_mil - ry)
                    if d < best_d:
                        best_d, best_ti = d, ti
                if best_ti < 0:
                    continue
                used_t.add(best_ti)
                rx, ry, rw, rh, t_th = t_rot[best_ti]
                dw, dh = abs(sp.width_mil - rw), abs(sp.height_mil - rh)
                sd = max(dw, dh)
                max_cd = max(max_cd, best_d)
                max_sd = max(max_sd, sd)
                w_lim = max(size_tol_mil, size_tol_ratio * max(sp.width_mil, rw))
                h_lim = max(size_tol_mil, size_tol_ratio * max(sp.height_mil, rh))
                if sp.is_th != t_th:
                    mismatches.append({"kind": "mount_type_mismatch", "pin": pin, "source_th": sp.is_th, "target_th": t_th})
                if best_d > center_tol_mil:
                    mismatches.append({
                        "kind": "pad_center_mismatch",
                        "pin": pin,
                        "center_delta_mil": round(best_d, 2),
                        "center_delta_mm": round(best_d * MIL_TO_MM, 3),
                        "tolerance_mil": center_tol_mil,
                    })
                if dw > w_lim or dh > h_lim:
                    mismatches.append({
                        "kind": "pad_size_mismatch",
                        "pin": pin,
                        "source_wh_mil": [sp.width_mil, sp.height_mil],
                        "target_wh_mil": [rw, rh],
                        "delta_wh_mil": [round(dw, 2), round(dh, 2)],
                    })

        cand = (len(mismatches), max_cd, max_sd, rot, mismatches)
        if best_eval is None or cand[:3] < best_eval[:3]:
            best_eval = cand

    assert best_eval is not None
    n_mis, max_cd, max_sd, best_rot, mismatches = best_eval
    compatible = n_mis == 0

    reason = "COMPATIBLE"
    if not compatible:
        # Distinguish same-outline pin-order permutation from mechanical geometry incompatibility
        best_sil = min(_best_geometric_silhouette_error(src, tgt, r) for r in rotations)
        if len(src) == len(tgt) and best_sil <= center_tol_mil and any(m["kind"] == "pad_center_mismatch" for m in mismatches):
            reason = "PIN_ORDER_PERMUTATION"
        else:
            reason = "PAD_GEOMETRY_MISMATCH"

    summary = (
        f"Drop-in pad-geometry compatible ({len(src)} pads, best_rot={best_rot:g}°, "
        f"max_center_delta={max_cd:.2f} mil, max_size_delta={max_sd:.2f} mil)."
        if compatible
        else (
            f"{reason}: {n_mis} pad-geometry mismatch(es) across {len(src)} vs {len(tgt)} pads "
            f"(best_rot={best_rot:g}°, max_center_delta={max_cd:.2f} mil, max_size_delta={max_sd:.2f} mil)."
        )
    )
    return {
        "compatible": compatible,
        "reason": reason,
        "best_rotation_deg": best_rot,
        "rotation_compensation_deg": best_rot if compatible else None,
        "pin_count_source": len(src),
        "pin_count_target": len(tgt),
        "max_center_delta_mil": round(max_cd, 2),
        "max_center_delta_mm": round(max_cd * MIL_TO_MM, 3),
        "max_size_delta_mil": round(max_sd, 2),
        "mismatches": mismatches[:30],
        "summary": summary,
    }


def precheck_bom_swap_pad_geometry(
    doc: PcbDocument,
    designator: str,
    target_footprint_pads: Iterable[PadGeomSpec | dict[str, Any]] | None,
    *,
    center_tol_mil: float = 4.0,
) -> dict[str, Any] | None:
    """Optional pre-swap pad-geometry gate when a BOM swap supplies target footprint pad specs."""
    if not target_footprint_pads:
        return None
    src_pads = extract_component_pad_geometry(doc, designator)
    if not src_pads:
        return None
    return check_pad_geometry_compatibility(src_pads, target_footprint_pads, center_tol_mil=center_tol_mil)


# ---------------------------------------------------------------------------
# 4. Reshape Executor Integration Helper
# ---------------------------------------------------------------------------


def derive_authorized_designators_from_reshape(
    executed_items: list[dict[str, Any]],
    selected_items: list[dict[str, Any]],
) -> set[str]:
    """Infer the exact minimal set of components authorized to experience pad-net edits."""
    auth: set[str] = set()
    sel_by_id = {str(it.get("item_id")): it for it in selected_items}
    for ex in executed_items:
        mode = str(ex.get("execution_mode") or "")
        src_it = sel_by_id.get(str(ex.get("item_id"))) or {}
        params = dict(src_it.get("params") or {})
        if mode == "bom_3way_sync":
            des = str(ex.get("designator") or params.get("designator") or "").strip().upper()
            if des:
                auth.add(des)
        elif mode == "gpio_remap":
            mcu = str(ex.get("mcu") or params.get("mcu") or params.get("mcu_designator") or "").strip().upper()
            if mcu:
                auth.add(mcu)
        elif mode == "sch_primitive_patch":
            new_des = str(ex.get("designator") or "").strip().upper()
            if new_des:
                auth.add(new_des)
            # Only authorize anchor_designator when a VCAP pin net binding explicitly targeted it
            anchor = str(params.get("anchor_designator") or "").strip().upper()
            net_a = str(params.get("net_a") or "").strip().upper()
            if anchor and net_a.startswith(f"{anchor}_VCAP_"):
                auth.add(anchor)
    return auth


def derive_authorized_pin_nets_from_reshape(
    executed_items: list[dict[str, Any]],
    selected_items: list[dict[str, Any]],
) -> set[tuple[str, str]]:
    """Infer pin-level `(DESIGNATOR_UPPER, PIN_STR)` authorizations for surgical net-split & pot tie-off ops."""
    auth_pins: set[tuple[str, str]] = set()
    sel_by_id = {str(it.get("item_id")): it for it in selected_items}
    for ex in executed_items:
        src_it = sel_by_id.get(str(ex.get("item_id"))) or {}
        params = dict(src_it.get("params") or {})
        for source in (ex, params):
            raw_pins = source.get("authorized_pin_nets") or source.get("downstream_pins")
            if isinstance(raw_pins, (list, tuple)):
                for item in raw_pins:
                    if isinstance(item, dict):
                        d, p = item.get("designator"), item.get("pin")
                    elif isinstance(item, (list, tuple)) and len(item) >= 2:
                        d, p = item[0], item[1]
                    else:
                        continue
                    if str(d or "").strip() and str(p or "").strip():
                        auth_pins.add((str(d).strip().upper(), str(p).strip()))
            for br in (source.get("branches") or []):
                if isinstance(br, dict):
                    for item in (br.get("downstream_pins") or []):
                        if isinstance(item, dict):
                            d, p = item.get("designator"), item.get("pin")
                        elif isinstance(item, (list, tuple)) and len(item) >= 2:
                            d, p = item[0], item[1]
                        else:
                            continue
                        if str(d or "").strip() and str(p or "").strip():
                            auth_pins.add((str(d).strip().upper(), str(p).strip()))
        # Potentiometer floating terminal tie-off authorizes ONLY the targeted pin
        op = str(ex.get("op") or params.get("op") or "").strip().lower()
        if op == "tie_floating_pot_terminal":
            des_p = str(ex.get("designator") or params.get("designator") or "").strip().upper()
            pin_p = str(ex.get("floating_pin") or params.get("floating_pin") or "").strip()
            if des_p and pin_p:
                auth_pins.add((des_p, pin_p))
    return auth_pins


def evaluate_reshape_mutation_guard(
    before_snap: PadNetSnapshot,
    after_doc: PcbDocument,
    executed_items: list[dict[str, Any]],
    selected_items: list[dict[str, Any]],
    before_findings: Iterable[Any],
    after_findings: Iterable[Any],
    *,
    patched_proj_dir: str | Path | None = None,
    backup_proj_dir: str | Path | None = None,
    auto_rollback: bool = True,
) -> dict[str, Any]:
    """Run unified post-reshape blast-radius + preflight signature diff (and atomic rollback on violation)."""
    auth_des = derive_authorized_designators_from_reshape(executed_items, selected_items)
    auth_pins = derive_authorized_pin_nets_from_reshape(executed_items, selected_items)
    after_snap = snapshot_pad_nets(after_doc)
    blast = verify_pad_net_blast_radius(
        before_snap,
        after_snap,
        authorized_designators=auth_des,
        authorized_pin_nets=auth_pins,
        allow_new_designators=True,
    )
    pf_sig_diff = diff_diagnostic_signatures(
        extract_preflight_signatures(before_findings),
        extract_preflight_signatures(after_findings),
        kind="PREFLIGHT",
    )
    rolled_back = False
    if (not blast["passed"]) and auto_rollback and patched_proj_dir is not None and backup_proj_dir is not None:
        rolled_back = rollback_project_dir_from_backup(patched_proj_dir, backup_proj_dir)

    return {
        "passed": bool(blast["passed"]),
        "rolled_back": rolled_back,
        "blast_radius": blast,
        "preflight_signature_diff": pf_sig_diff,
    }
