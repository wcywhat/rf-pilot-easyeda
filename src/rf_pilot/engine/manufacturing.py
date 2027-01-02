"""One-Click JLCPCB Manufacturing Pack Exporter (`export_manufacturing_pack`).

Provides a production-grade pre-fabrication safety gate and manufacturing bundle exporter:
1. Pre-Fab Safety Gate:
   - Runs 81-rule deterministic `run_preflight_audit(doc)` and offline Shapely foreign-copper
     clearance audit (`_offline_clearance_violation_points`).
   - When `run_lceda_export=True` and EasyEDA Pro (`lceda-pro`) is installed, runs official
     `format validate` on `.epcb2` (and `.esch2` if present) plus native headless DRC
     (`run_native_drc`, copper pours rebuilt and saved in a temporary copy; source untouched).
   - Blocks fab export (`status="BLOCKED_BY_DRC"`, writing zero outputs) unless `force=True`
     whenever PCB format errors > 0, native DRC clearance or connection errors > 0,
     component bodies overlap (rule #81), native DRC was attempted
     but did not complete, or (when native DRC did not run) offline Shapely clearance
     violations > 0.
2. Deterministic Offline Production Deliverables (always generated when gate passes or `force=True`):
   - `bom_jlcpcb_smt.csv` (`utf-8-sig`): grouped JLCPCB SMT BOM skipping DNP/NC/fiducials/holes.
   - `cpl_jlcpcb_smt.csv` (`utf-8-sig`): JLCPCB Pick-and-Place coordinates in `mm` relative to
     board outline bottom-left `(min_x, min_y)`, Top/Bottom layer, `[0, 360)` rotation.
   - `fab_notes.md`: concise JLCPCB fabrication specification sheet with board dimensions,
     stackup, controlled impedance constraints, observed DFM minimums, SMT Basic/Extended
     breakdown, DRC sign-off table, and live vs offline Gerber status.
3. Live Official EasyEDA Pro (`lceda-pro`) Export (when available and `.eprj3` exists):
   - Opens `.eprj3` headlessly (`try ... finally: close_session(sid)`), activates PCB tab, and
     exports official `Gerber_<proj_name>.zip` (verified with `zipfile.ZipFile`),
     `PickAndPlace_official.csv`, `BOM_official.csv`, and optional `<proj_name>.step`.
"""

from __future__ import annotations

import logging
import subprocess

import base64
import csv
import gzip
import io
import json
import re
import shutil
import tempfile
import time
import zipfile
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from rf_pilot.eda.lceda_cli import (
    _OFFLINE_VERIFIED_JLCPCB_CATALOG,
    LcedaCli,
    detect_lceda_executable,
)
from rf_pilot.eprj3.parser import (
    MIL_TO_MM,
    ComponentPrimitive,
    PcbDocument,
    find_epcb2_files,
    parse_epcb2,
)
from rf_pilot.physics.impedance import solve_width_for_impedance_mil
from rf_pilot.physics.stackups import StackupResolution, resolve_stackup_with_source
from .constraints import BoardConstraintSet, extract_board_constraints
from .fixer import _board_bounds_polygon
from .preflight import PreflightReport, run_preflight_audit
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import classify_component_role, is_component_dnp
from .self_heal import _offline_clearance_violation_points, sanitize_v3_schema_files


_CATALOG_BY_LCSC: dict[str, dict[str, Any]] = {
    str(item["lcsc_id"]).upper(): dict(item) for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG
}

_DNP_FALSY_VALUES: frozenset[str] = frozenset(
    {
        "NO",
        "FALSE",
        "0",
        "N",
        "DNP",
        "NC",
        "N/C",
        "DNS",
        "DNI",
        "NF",
        "NM",
        "NO FIT",
        "NOFIT",
        "NOT POPULATED",
        "DO NOT POPULATE",
        "NOT MOUNTED",
        "不贴",
        "空贴",
        "不焊",
        "不焊接",
        "预留",
    }
)

_DNP_PREFIXES: tuple[str, ...] = (
    "DNP ",
    "DNP_",
    "DNP-",
    "NC ",
    "NC_",
    "NC-",
    "DNS ",
    "DNI ",
    "DO NOT POPULATE",
    "NOT MOUNTED",
    "不贴",
    "不焊",
    "空贴",
)

_MECH_DES_EXACT_RE = re.compile(
    r"^(FID|FIDUCIAL|MARK|MH|MTG|MOUNT|HOLE|MP|NPTH|PTH|LOGO|FRAME)\d*$",
    re.IGNORECASE,
)

_MECH_HOLE_DES_RE = re.compile(r"^H\d+$", re.IGNORECASE)
_MECH_TP_DES_RE = re.compile(r"^(TP|TEST)\d*$", re.IGNORECASE)

_MECH_FP_KEYWORDS: tuple[str, ...] = (
    "FIDUCIAL",
    "MARKPOINT",
    "MOUNTING_HOLE",
    "MOUNTINGHOLE",
    "MOUNT_HOLE",
    "MOUNTHOLE",
    "MTHOLE",
    "TESTPOINT",
    "TEST_POINT",
    "TP-",
    "NPTH",
)

_HOLE_HINT_KEYWORDS: tuple[str, ...] = (
    "HOLE",
    "MOUNT",
    "FIDUCIAL",
    "MARK",
    "M2",
    "M2.5",
    "M3",
    "M4",
    "M5",
    "NPTH",
    "STANDOFF",
)

_LCSC_ID_RE = re.compile(r"^C[1-9]\d{1,9}$")

_JS_FILE_SERIALIZER = """
const __rfpFileToPayload = async (f) => {
  if (!f) return null;
  const meta = {
    name: String(f.name || ''),
    size: Number(f.size || 0),
    type: String(f.type || ''),
    encoding: 'base64',
    data: ''
  };
  if (typeof f.arrayBuffer === 'function') {
    const ab = await f.arrayBuffer();
    const bytes = new Uint8Array(ab);
    const chunks = [];
    const CHUNK = 8192;
    for (let i = 0; i < bytes.length; i += CHUNK) {
      chunks.push(String.fromCharCode.apply(null, bytes.subarray(i, i + CHUNK)));
    }
    meta.data = btoa(chunks.join(''));
    meta.byteLength = bytes.length;
    return meta;
  }
  if (typeof FileReader !== 'undefined') {
    meta.data = await new Promise((resolve, reject) => {
      const fr = new FileReader();
      fr.onload = () => {
        const s = String(fr.result || '');
        const idx = s.indexOf(',');
        resolve(idx >= 0 ? s.slice(idx + 1) : s);
      };
      fr.onerror = () => reject(fr.error || new Error('FileReader failed'));
      fr.readAsDataURL(f);
    });
    return meta;
  }
  if (typeof f.text === 'function') {
    meta.encoding = 'utf8';
    meta.data = await f.text();
    return meta;
  }
  if (typeof f === 'string') {
    meta.encoding = 'utf8';
    meta.data = f;
    return meta;
  }
  return meta;
};
"""


@dataclass(frozen=True)
class _ResolvedProjectPaths:
    project_name: str
    safe_project_name: str
    project_dir: Path | None
    eprj3_path: Path | None
    pcb_file: Path
    sch_files: list[Path]


def _sanitize_slug(name: str) -> str:
    slug = re.sub(r"[^\w\-.]+", "_", str(name or "").strip()).strip("._")
    return slug or "pcb_project"


def _natural_des_key(des: str) -> tuple[str, int, str]:
    m = re.match(r"^([A-Za-z_]+)(\d+)(.*)$", des.strip())
    if m:
        return (m.group(1).upper(), int(m.group(2)), m.group(3))
    return (des.strip().upper(), 0, "")


def _clean_attr(comp: ComponentPrimitive, *keys: str) -> str:
    for k in keys:
        raw = comp.attrs.get(k)
        if raw is None:
            continue
        s = str(raw).strip()
        if s and not s.startswith("={"):
            return s
    return ""


def _resolve_project_paths(project_path: str | Path) -> _ResolvedProjectPaths:
    p = Path(project_path)
    if not p.exists():
        raise FileNotFoundError(f"Project path does not exist: {p}")

    proj_dir: Path | None = None
    eprj3_path: Path | None = None
    pcb_file: Path
    sch_files: list[Path] = []

    if p.is_dir():
        proj_dir = p
        eprj3_matches = sorted(p.glob("*.eprj3"))
        eprj3_path = eprj3_matches[0] if eprj3_matches else None
        pcb_file = find_epcb2_files(p)[0]
        sch_files = sorted(p.rglob("*.esch2"))
        project_name = eprj3_path.stem if eprj3_path is not None else p.name
    elif p.suffix.lower() == ".eprj3":
        proj_dir = p.parent
        eprj3_path = p
        pcb_file = find_epcb2_files(proj_dir)[0]
        sch_files = sorted(proj_dir.rglob("*.esch2"))
        project_name = p.stem
    else:
        pcb_file = find_epcb2_files(p)[0]
        parent = pcb_file.parent
        if parent.name.lower() == "pcb" and parent.parent.is_dir():
            cand_dir = parent.parent
            eprj3_matches = sorted(cand_dir.glob("*.eprj3"))
            if eprj3_matches:
                proj_dir = cand_dir
                eprj3_path = eprj3_matches[0]
                sch_files = sorted(cand_dir.rglob("*.esch2"))
        elif parent.is_dir():
            eprj3_matches = sorted(parent.glob("*.eprj3"))
            if eprj3_matches:
                proj_dir = parent
                eprj3_path = eprj3_matches[0]
                sch_files = sorted(parent.rglob("*.esch2"))
        project_name = (
            eprj3_path.stem
            if eprj3_path is not None
            else (proj_dir.name if proj_dir is not None else pcb_file.stem)
        )

    return _ResolvedProjectPaths(
        project_name=project_name,
        safe_project_name=_sanitize_slug(project_name),
        project_dir=proj_dir,
        eprj3_path=eprj3_path,
        pcb_file=pcb_file,
        sch_files=sch_files,
    )


def _is_dnp_component(comp: ComponentPrimitive) -> bool:
    """Return True if component is marked DNP / NC / not mounted / excluded from BOM."""
    if is_component_dnp(comp):
        return True
    for key in ("Add into BOM", "BOM", "Mounted", "Mount Type", "Value", "Comment", "Supplier Part"):
        raw = comp.attrs.get(key)
        if raw is None:
            continue
        s = str(raw).strip().upper()
        if not s or s.startswith("={"):
            continue
        if s in _DNP_FALSY_VALUES or s.startswith(_DNP_PREFIXES):
            return True
    return False


def _is_non_bom_mechanical(comp: ComponentPrimitive, role: str) -> bool:
    """Return True for fiducials, mounting holes, testpoints, and mechanical-only items."""
    des = (comp.designator or "").strip()
    des_u = des.upper()
    if _MECH_DES_EXACT_RE.match(des_u):
        return True

    meta_blob = " ".join(
        str(comp.attrs.get(k) or "")
        for k in ("FootprintName", "Supplier Footprint", "Package", "Value", "DeviceName", "Description")
    ).upper()

    if any(kw in meta_blob for kw in _MECH_FP_KEYWORDS):
        return True

    if _MECH_HOLE_DES_RE.match(des_u) and any(kw in meta_blob for kw in _HOLE_HINT_KEYWORDS):
        return True

    if role == "testpoint_or_jumper":
        if _MECH_TP_DES_RE.match(des_u):
            return True
        if any(kw in meta_blob for kw in ("TESTPOINT", "TP-", "FIDUCIAL", "HOLE", "MOUNT", "MARK", "LOGO")):
            return True

    return False


def _extract_lcsc_id(comp: ComponentPrimitive) -> str:
    raw = _clean_attr(comp, "Supplier Part", "JLCPCB Part #", "LCSC Part", "LCSC Part #").upper()
    return raw if _LCSC_ID_RE.match(raw) else ""


def _classify_jlcpcb_part_class(comp: ComponentPrimitive, lcsc_id: str) -> str:
    """Classify part as 'Basic Part', 'Extended Part', or '' (unassigned)."""
    pcls = _clean_attr(comp, "JLCPCB Part Class", "Part Class")
    if pcls:
        low = pcls.lower()
        if "basic" in low or "基础" in low:
            return "Basic Part"
        if "extended" in low or "扩展" in low:
            return "Extended Part"
    if lcsc_id:
        cat = _CATALOG_BY_LCSC.get(lcsc_id.upper())
        if cat is not None:
            return "Basic Part" if cat.get("is_basic_part") else "Extended Part"
        return "Extended Part"
    return ""


def _format_rotation_deg(angle: float) -> str:
    rot = float(angle) % 360.0
    if abs(rot) < 1e-6 or abs(rot - 360.0) < 1e-6:
        rot = 0.0
    if abs(rot - round(rot)) < 1e-4:
        return str(int(round(rot)) % 360)
    return f"{rot:.2f}".rstrip("0").rstrip(".")


def _format_mm(val_mm: float) -> str:
    if abs(val_mm) < 1e-9:
        val_mm = 0.0
    return f"{val_mm:.4f}mm"


def _write_jlcpcb_bom_and_cpl(
    doc: PcbDocument,
    out_dir: Path,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Deterministically generate `bom_jlcpcb_smt.csv` and `cpl_jlcpcb_smt.csv` (`utf-8-sig`)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    bom_path = out_dir / "bom_jlcpcb_smt.csv"
    cpl_path = out_dir / "cpl_jlcpcb_smt.csv"

    comp_pins, _ = _build_comp_net_maps(doc)
    board_poly = _board_bounds_polygon(doc)
    if board_poly is not None and not board_poly.is_empty:
        origin_x_mil, origin_y_mil = float(board_poly.bounds[0]), float(board_poly.bounds[1])
    else:
        origin_x_mil, origin_y_mil = 0.0, 0.0

    # Grouped BOM map: (comment, footprint, lcsc_id) -> {"designators": [...], "classes": set(), "mpns": [...]}
    grouped: dict[tuple[str, str, str], dict[str, Any]] = {}
    cpl_rows: list[list[str]] = []

    skipped_dnp: list[str] = []
    skipped_mech: list[str] = []
    missing_lcsc: list[str] = []

    populated_cnt = 0
    lcsc_cnt = 0
    basic_part_cnt = 0
    extended_part_cnt = 0
    unassigned_part_cnt = 0
    top_cnt = 0
    bottom_cnt = 0

    for cid, comp in sorted(doc.components.items(), key=lambda kv: _natural_des_key(kv[1].designator or kv[0])):
        des = (comp.designator or "").strip()
        if not des or des.startswith("={"):
            continue
        role = classify_component_role(doc, cid, comp_pins)
        if _is_non_bom_mechanical(comp, role):
            skipped_mech.append(des)
            continue
        if _is_dnp_component(comp):
            skipped_dnp.append(des)
            continue

        val_s = _clean_attr(comp, "Value")
        v_rat = _clean_attr(comp, "Voltage Rating")
        mpn_s = _clean_attr(comp, "Manufacturer Part", "MPN")
        comment = val_s or mpn_s or _extract_device_name(comp) or des
        if role == "capacitor" and v_rat and v_rat.upper() not in comment.upper():
            comment = f"{comment} {v_rat}".strip()

        fp_s = _clean_attr(comp, "Supplier Footprint", "Package", "FootprintName")
        lcsc_id = _extract_lcsc_id(comp)
        part_class = _classify_jlcpcb_part_class(comp, lcsc_id)

        populated_cnt += 1
        if lcsc_id:
            lcsc_cnt += 1
        else:
            missing_lcsc.append(des)

        if part_class == "Basic Part":
            basic_part_cnt += 1
        elif part_class == "Extended Part":
            extended_part_cnt += 1
        else:
            unassigned_part_cnt += 1

        gkey = (comment, fp_s, lcsc_id)
        bucket = grouped.setdefault(gkey, {"designators": [], "classes": set(), "mpns": []})
        bucket["designators"].append(des)
        if part_class:
            bucket["classes"].add(part_class)
        if mpn_s and mpn_s not in bucket["mpns"]:
            bucket["mpns"].append(mpn_s)

        # CPL row (coordinates in mm relative to board outline bottom-left)
        x_mm = (float(comp.x) - origin_x_mil) * MIL_TO_MM
        y_mm = (float(comp.y) - origin_y_mil) * MIL_TO_MM
        if comp.layer_id == 2:
            layer_str = "Bottom"
            bottom_cnt += 1
        else:
            layer_str = "Top"
            top_cnt += 1
        rot_str = _format_rotation_deg(comp.angle)
        cpl_rows.append([des, _format_mm(x_mm), _format_mm(y_mm), layer_str, rot_str])

    unique_basic_rows = 0
    unique_extended_rows = 0
    unique_unassigned_rows = 0

    with bom_path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "Comment",
                "Designator",
                "Footprint",
                "JLCPCB Part #",
                "JLCPCB Part Class",
                "Manufacturer Part",
            ]
        )
        for (comment, fp_s, lcsc_id), bucket in sorted(
            grouped.items(),
            key=lambda kv: _natural_des_key(sorted(kv[1]["designators"], key=_natural_des_key)[0]),
        ):
            des_sorted = sorted(bucket["designators"], key=_natural_des_key)
            classes = bucket["classes"]
            if "Basic Part" in classes:
                row_class = "Basic Part"
                unique_basic_rows += 1
            elif "Extended Part" in classes:
                row_class = "Extended Part"
                unique_extended_rows += 1
            else:
                row_class = ""
                unique_unassigned_rows += 1
            row_mpn = bucket["mpns"][0] if bucket["mpns"] else ""
            writer.writerow([comment, ",".join(des_sorted), fp_s, lcsc_id, row_class, row_mpn])

    with cpl_path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        writer.writerows(cpl_rows)

    bom_summary: dict[str, Any] = {
        "path": str(bom_path),
        "total_populated_parts": populated_cnt,
        "grouped_bom_rows": len(grouped),
        "lcsc_matched_parts": lcsc_cnt,
        "basic_part_count": basic_part_cnt,
        "extended_part_count": extended_part_cnt,
        "unassigned_part_count": unassigned_part_cnt,
        "unique_basic_rows": unique_basic_rows,
        "unique_extended_rows": unique_extended_rows,
        "unique_unassigned_rows": unique_unassigned_rows,
        "estimated_extended_feeder_fee_usd": round(unique_extended_rows * 3.0, 2),
        "missing_lcsc_designators": missing_lcsc,
        "skipped_dnp_designators": skipped_dnp,
        "skipped_mechanical_designators": skipped_mech,
    }
    cpl_summary: dict[str, Any] = {
        "path": str(cpl_path),
        "total_placed_parts": len(cpl_rows),
        "top_part_count": top_cnt,
        "bottom_part_count": bottom_cnt,
        "origin_mil": [round(origin_x_mil, 4), round(origin_y_mil, 4)],
        "origin_mm": [round(origin_x_mil * MIL_TO_MM, 4), round(origin_y_mil * MIL_TO_MM, 4)],
        "skipped_dnp_designators": skipped_dnp,
        "skipped_mechanical_designators": skipped_mech,
    }
    return bom_summary, cpl_summary


def _collect_board_fab_metrics(
    doc: PcbDocument,
    stackup_res: StackupResolution,
    cset: BoardConstraintSet,
) -> dict[str, Any]:
    """Collect deterministic mechanical, stackup, impedance, and DFM minimum metrics."""
    copper_ids = doc.copper_layer_ids() or [1, 2]
    copper_set = set(copper_ids)
    copper_names = [
        f"L{lid} ({doc.layers[lid].layer_name})" if lid in doc.layers else f"L{lid}"
        for lid in copper_ids
    ]

    width_mil = 0.0
    height_mil = 0.0
    if cset.board_bounds_mil is not None:
        bx0, by0, bx1, by1 = cset.board_bounds_mil
        width_mil = max(0.0, float(bx1) - float(bx0))
        height_mil = max(0.0, float(by1) - float(by0))
    width_mm = width_mil * MIL_TO_MM
    height_mm = height_mil * MIL_TO_MM
    area_cm2 = (width_mm * height_mm) / 100.0

    trace_widths = [
        float(ln.width)
        for ln in doc.lines.values()
        if ln.layer_id in copper_set and float(ln.width) > 0.0
    ] + [
        float(arc.width)
        for arc in doc.arcs.values()
        if arc.layer_id in copper_set and float(arc.width) > 0.0
    ]
    min_trace_mil = min(trace_widths) if trace_widths else None

    via_drills = [float(v.hole_diameter) for v in doc.vias.values() if float(v.hole_diameter) > 0.0]
    via_ods = [float(v.via_diameter) for v in doc.vias.values() if float(v.via_diameter) > 0.0]
    via_rings = [
        max(0.0, 0.5 * (float(v.via_diameter) - float(v.hole_diameter)))
        for v in doc.vias.values()
        if float(v.via_diameter) > 0.0 and float(v.hole_diameter) > 0.0
    ]
    min_drill_mil = min(via_drills) if via_drills else None
    min_via_od_mil = min(via_ods) if via_ods else None
    min_annular_mil = min(via_rings) if via_rings else None

    # Reference 50 Ohm microstrip width on outer layer using resolved stackup
    ref_50_w_mil: float | None = None
    try:
        imp_res = solve_width_for_impedance_mil(50.0, stackup_res.stackup, freq_ghz=2.45)
        ref_50_w_mil = round(float(imp_res.width_mil), 2)
    except Exception:
        ref_50_w_mil = None

    return {
        "board_width_mil": round(width_mil, 2),
        "board_height_mil": round(height_mil, 2),
        "board_width_mm": round(width_mm, 3),
        "board_height_mm": round(height_mm, 3),
        "board_area_cm2": round(area_cm2, 2),
        "copper_layer_count": len(copper_ids),
        "copper_layer_ids": copper_ids,
        "copper_layer_names": copper_names,
        "stackup_name": stackup_res.stackup.name,
        "stackup_source": stackup_res.source,
        "stackup_warning": stackup_res.warning,
        "board_thickness_mm": stackup_res.stackup.board_thickness_mm,
        "outer_copper_mm": round(stackup_res.stackup.outer_copper_mm, 4),
        "inner_copper_mm": round(stackup_res.stackup.inner_copper_mm, 4),
        "prepreg_h_mm": round(stackup_res.stackup.prepreg_h_mm, 4),
        "er": stackup_res.stackup.er,
        "loss_tangent": stackup_res.stackup.loss_tangent,
        "ref_50ohm_width_mil": ref_50_w_mil,
        "ref_50ohm_width_mm": round(ref_50_w_mil * MIL_TO_MM, 4) if ref_50_w_mil is not None else None,
        "min_trace_width_mil": round(min_trace_mil, 3) if min_trace_mil is not None else None,
        "min_trace_width_mm": round(min_trace_mil * MIL_TO_MM, 4) if min_trace_mil is not None else None,
        "min_via_drill_mil": round(min_drill_mil, 3) if min_drill_mil is not None else None,
        "min_via_drill_mm": round(min_drill_mil * MIL_TO_MM, 4) if min_drill_mil is not None else None,
        "min_via_od_mil": round(min_via_od_mil, 3) if min_via_od_mil is not None else None,
        "min_via_od_mm": round(min_via_od_mil * MIL_TO_MM, 4) if min_via_od_mil is not None else None,
        "min_annular_ring_mil": round(min_annular_mil, 3) if min_annular_mil is not None else None,
        "min_annular_ring_mm": round(min_annular_mil * MIL_TO_MM, 4) if min_annular_mil is not None else None,
        "track_count": len(doc.lines) + len(doc.arcs),
        "via_count": len(doc.vias),
        "pad_count": len(doc.pads),
        "pour_count": len(doc.pours),
        "diff_pair_count": len(cset.diff_pairs),
        "high_speed_nets": list(cset.high_speed_nets),
        "antenna_keepout_count": len(cset.antenna_keepout_polys),
    }


def _write_fab_notes_md(
    out_path: Path,
    *,
    project_name: str,
    doc: PcbDocument,
    stackup_res: StackupResolution,
    cset: BoardConstraintSet,
    board_summary: dict[str, Any],
    bom_summary: dict[str, Any],
    cpl_summary: dict[str, Any],
    gate_summary: dict[str, Any],
    gerber_exported: bool,
    gerber_zip_path: Path | None,
    gerber_files: list[str],
    live_attempted: bool,
    live_errors: dict[str, str],
    artifacts: dict[str, str | None],
) -> None:
    """Render concise, production-ready JLCPCB `fab_notes.md` specification sheet."""
    now_utc = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    st = stackup_res.stackup

    lines: list[str] = [
        f"# JLCPCB Manufacturing Specification — `{project_name}`",
        "",
        f"- **Generated**: {now_utc}",
    ]
    if gerber_exported and gerber_zip_path is not None:
        lines.append(
            f"- **Gerber Status**: **LIVE EasyEDA Pro Official Export** (`{gerber_zip_path.name}`, {len(gerber_files)} files verified in ZIP archive)"
        )
    else:
        offline_reason = live_errors.get("gerber") or live_errors.get("session") or (
            "Offline-only mode (`run_lceda_export=False`, no `lceda-pro` executable detected, or standalone `.epcb2` without `.eprj3`)."
        )
        lines.append(
            f"- **Gerber Status**: **OFFLINE-ONLY** (Deterministic BOM, CPL & Fab Notes generated; Gerber ZIP not generated — {offline_reason})"
        )

    if gate_summary.get("forced_override"):
        lines.append(
            f"- **Safety Gate Override**: `force=True` bypassed pre-fab gate block ({'; '.join(gate_summary.get('blocking_reasons') or [])}). **Engineer manual review REQUIRED before fab release!**"
        )
    else:
        lines.append("- **Safety Gate Status**: **PASSED** (0 PCB format errors, 0 clearance/short violations)")

    lines.extend(
        [
            "",
            "## 1. Board Outline & Mechanical Specifications",
            "",
            "| Parameter | Value |",
            "| --- | --- |",
            f"| Board Dimensions | **{board_summary['board_width_mm']:.2f} mm × {board_summary['board_height_mm']:.2f} mm** ({board_summary['board_width_mil']:.1f} × {board_summary['board_height_mil']:.1f} mil) |",
            f"| Board Area | {board_summary['board_area_cm2']:.2f} cm² |",
            f"| CPL Origin (Bottom-Left) | ({cpl_summary['origin_mm'][0]:.3f} mm, {cpl_summary['origin_mm'][1]:.3f} mm) / ({cpl_summary['origin_mil'][0]:.1f}, {cpl_summary['origin_mil'][1]:.1f}) mil |",
            f"| Copper Layer Count | **{board_summary['copper_layer_count']} Layers** ({', '.join(board_summary['copper_layer_names'])}) |",
            f"| Nominal Board Thickness | {st.board_thickness_mm:.2f} mm |",
            f"| Outer / Inner Copper | {st.outer_copper_mm:.4f} mm (~{st.outer_copper_mm / 0.035:.1f} oz) / {st.inner_copper_mm:.4f} mm (~{st.inner_copper_mm / 0.035:.1f} oz) |",
            "| Surface Finish | ENIG (Immersion Gold) recommended for RF/fine-pitch, or Lead-Free HASL |",
            "| Solder Mask / Silkscreen | Green / White (or JLCPCB standard) |",
            "",
            "## 2. Stackup Specification (`LAYER_PHYS` / JLCPCB Preset)",
            "",
            f"- **Resolved Stackup**: `{st.name}` (source: `{stackup_res.source}`)",
            f"- **L1–L2 Dielectric**: `H = {st.prepreg_h_mm:.4f} mm` ({st.prepreg_h_mil:.2f} mil), `Er = {st.er}`, `Df = {st.loss_tangent}`, Material: `{st.material_code}`",
        ]
    )
    if stackup_res.warning:
        lines.append(f"- **Stackup Notice**: {stackup_res.warning}")

    if doc.layer_phys:
        lines.extend(
            [
                "",
                "| Z-Order | Layer ID | Layer Name | Type | Material | Thickness (mm) | Er | Df |",
                "| --- | --- | --- | --- | --- | --- | --- | --- |",
            ]
        )
        for lp in sorted(doc.layer_phys.values(), key=lambda x: (x.z_index, x.layer_id)):
            linfo = doc.layers.get(lp.layer_id)
            lname = linfo.layer_name if linfo else f"Layer{lp.layer_id}"
            ltype = linfo.layer_type if linfo else "-"
            er_s = f"{lp.permittivity:.3g}" if lp.permittivity is not None else "-"
            df_s = f"{lp.loss_tangent:.4g}" if lp.loss_tangent is not None else "-"
            lines.append(
                f"| {lp.z_index} | {lp.layer_id} | {lname} | {ltype} | {lp.material or '-'} | {lp.thickness_mil * MIL_TO_MM:.4f} | {er_s} | {df_s} |"
            )

    lines.extend(["", "## 3. Controlled Impedance & High-Speed Constraints (`BoardConstraintSet`)", ""])
    if board_summary["ref_50ohm_width_mil"] is not None:
        lines.append(
            f"- **50 Ω Single-Ended Microstrip Reference (Outer Layer)**: `W ≈ {board_summary['ref_50ohm_width_mil']:.2f} mil` ({board_summary['ref_50ohm_width_mm']:.4f} mm)"
        )
    if cset.high_speed_nets:
        lines.append(f"- **Single-Ended RF / High-Speed Nets**: {', '.join(f'`{n}`' for n in cset.high_speed_nets)}")
    if cset.antenna_keepout_polys:
        lines.append(f"- **All-Layer Antenna Keepout Zones (`PROHIBIT`)**: {len(cset.antenna_keepout_polys)} region(s)")

    if cset.diff_pairs:
        lines.extend(
            [
                "",
                "| Differential Pair | Target Zdiff (Ω) | Solved W (mil / mm) | Solved S (mil / mm) | Est. Zdiff (Ω) | Layer | Max Skew (mil) |",
                "| --- | --- | --- | --- | --- | --- | --- |",
            ]
        )
        for dp in cset.diff_pairs:
            lines.append(
                f"| `{dp.pos_net}` / `{dp.neg_net}` | {dp.target_zdiff_ohm:.0f} | "
                f"{dp.width_mil:.2f} / {dp.width_mil * MIL_TO_MM:.4f} | "
                f"{dp.spacing_mil:.2f} / {dp.spacing_mil * MIL_TO_MM:.4f} | "
                f"{dp.est_zdiff_ohm:.1f} | L{dp.preferred_layer} | {dp.max_skew_mil:.1f} |"
            )
    else:
        lines.append("- **Differential Pairs**: None detected on board.")

    if cset.power_min_widths_mil:
        lines.extend(
            [
                "",
                "**Power Trunk Constraints (IPC-2152)**:",
                "",
                "| Power Net | Design Current (A) | Min Trace Width (mil / mm) | Min Parallel Vias |",
                "| --- | --- | --- | --- |",
            ]
        )
        for pnet, pw in sorted(cset.power_min_widths_mil.items()):
            amp = cset.power_currents_amp.get(pnet, 0.0)
            nv = cset.power_min_vias.get(pnet, 1)
            lines.append(f"| `{pnet}` | {amp:.2f} A | {pw:.1f} mil ({pw * MIL_TO_MM:.3f} mm) | {nv} |")

    min_tr_s = (
        f"{board_summary['min_trace_width_mil']:.2f} mil ({board_summary['min_trace_width_mm']:.4f} mm)"
        if board_summary["min_trace_width_mil"] is not None
        else "N/A (no copper tracks)"
    )
    min_dr_s = (
        f"{board_summary['min_via_drill_mil']:.2f} mil ({board_summary['min_via_drill_mm']:.4f} mm)"
        if board_summary["min_via_drill_mil"] is not None
        else "N/A (no vias)"
    )
    min_od_s = (
        f"{board_summary['min_via_od_mil']:.2f} mil ({board_summary['min_via_od_mm']:.4f} mm)"
        if board_summary["min_via_od_mil"] is not None
        else "N/A"
    )
    min_ar_s = (
        f"{board_summary['min_annular_ring_mil']:.2f} mil ({board_summary['min_annular_ring_mm']:.4f} mm)"
        if board_summary["min_annular_ring_mil"] is not None
        else "N/A"
    )

    lines.extend(
        [
            "",
            "## 4. Observed DFM Minimums & Geometry Summary",
            "",
            "| Metric | Observed Value | JLCPCB Standard Capability |",
            "| --- | --- | --- |",
            f"| Min Copper Trace Width | {min_tr_s} | >= 3.5 mil (0.09 mm) 4L+ / >= 5.0 mil (0.127 mm) 2L |",
            f"| Min Via Drill Diameter | {min_dr_s} | >= 0.15 mm (5.9 mil) 4L+ / >= 0.30 mm (11.8 mil) 2L |",
            f"| Min Via Outer Diameter | {min_od_s} | >= 0.25 mm (9.8 mil) 4L+ / >= 0.45 mm (17.7 mil) 2L |",
            f"| Min Via Annular Ring | {min_ar_s} | >= 0.05 mm (2.0 mil) |",
            f"| Primitive Counts | {board_summary['track_count']} tracks/arcs, {board_summary['via_count']} vias, {board_summary['pad_count']} pads, {board_summary['pour_count']} pours | - |",
            "",
            "## 5. JLCPCB SMT Assembly Summary (Basic vs Extended)",
            "",
            "| Metric | Count |",
            "| --- | --- |",
            f"| Total Populated Components | {bom_summary['total_populated_parts']} ({cpl_summary['top_part_count']} Top / {cpl_summary['bottom_part_count']} Bottom) |",
            f"| Grouped BOM Line Items | {bom_summary['grouped_bom_rows']} |",
            f"| JLCPCB **Basic Parts** | **{bom_summary['basic_part_count']} pcs** ({bom_summary['unique_basic_rows']} unique SKU(s), USD 0.00 feeder fee) |",
            f"| JLCPCB **Extended Parts** | **{bom_summary['extended_part_count']} pcs** ({bom_summary['unique_extended_rows']} unique SKU(s), est. USD {bom_summary['estimated_extended_feeder_fee_usd']:.2f} setup fee) |",
            f"| Unassigned / Missing LCSC Part # | {bom_summary['unassigned_part_count']} pcs ({len(bom_summary['missing_lcsc_designators'])} missing LCSC) |",
            f"| Skipped DNP / NC Components | {len(bom_summary['skipped_dnp_designators'])} ({', '.join(bom_summary['skipped_dnp_designators']) or 'None'}) |",
            f"| Skipped Mechanical / Fiducial / Holes | {len(bom_summary['skipped_mechanical_designators'])} ({', '.join(bom_summary['skipped_mechanical_designators']) or 'None'}) |",
        ]
    )
    if bom_summary["missing_lcsc_designators"]:
        lines.append(
            f"- **Action Required (Missing LCSC Part #)**: {', '.join(bom_summary['missing_lcsc_designators'])}"
        )

    pcb_fmt_status = (
        "OFFLINE"
        if gate_summary["pcb_format_ok"] is None
        else ("PASS" if gate_summary["pcb_format_errors"] == 0 else f"FAIL ({gate_summary['pcb_format_errors']} errors)")
    )
    sch_fmt_status = (
        "N/A"
        if gate_summary["sch_format_ok"] is None
        else ("PASS" if gate_summary["sch_format_errors"] == 0 else f"FAIL ({gate_summary['sch_format_errors']} errors)")
    )
    if not gate_summary["drc_ran"]:
        drc_status = "OFFLINE (not run)"
    elif gate_summary["drc_clearance"] > 0:
        drc_status = f"FAIL ({gate_summary['drc_clearance']} clearance / {gate_summary['drc_total']} total)"
    elif gate_summary["drc_passed"]:
        drc_status = "PASS (0 errors)"
    else:
        drc_status = f"PASS_CLEARANCE_0 ({gate_summary['drc_total']} non-clearance items: {gate_summary['drc_by_category']})"

    off_clr_status = (
        "PASS (0 violations)"
        if gate_summary["offline_clearance_count"] == 0
        else f"FAIL ({gate_summary['offline_clearance_count']} violations)"
    )
    pf_status = (
        "READY (0 confirmed critical)"
        if gate_summary["preflight_bringup_ready"]
        else f"REVIEW ({gate_summary['preflight_confirmed_critical_count']} critical, {gate_summary['preflight_warning_count']} warnings)"
    )

    lines.extend(
        [
            "",
            "## 6. Pre-Fab DRC & Format Sign-Off",
            "",
            "| Verification Check | Status | Details |",
            "| --- | --- | --- |",
            f"| EasyEDA `.epcb2` Format Validate | {pcb_fmt_status} | errors={gate_summary['pcb_format_errors']} |",
            f"| EasyEDA `.esch2` Format Validate | {sch_fmt_status} | errors={gate_summary['sch_format_errors']} |",
            f"| EasyEDA Pro Native DRC | {drc_status} | clearance={gate_summary['drc_clearance']}, total={gate_summary['drc_total']} |",
            f"| Offline Shapely Clearance Audit | {off_clr_status} | foreign-copper threshold=5.8 mil |",
            f"| 81-Rule Deterministic Pre-Flight | {pf_status} | total_findings={gate_summary['preflight_total_findings']} |",
            "",
            "## 7. Exported Deliverables",
            "",
        ]
    )

    for label, key in (
        ("JLCPCB SMT BOM (Deterministic)", "bom_jlcpcb_smt_csv"),
        ("JLCPCB SMT CPL (Deterministic)", "cpl_jlcpcb_smt_csv"),
        ("Manufacturing Specification Sheet", "fab_notes_md"),
        ("Official EasyEDA Pro Gerber Archive", "gerber_zip"),
        ("Official EasyEDA Pro Pick-and-Place", "pick_and_place_official_csv"),
        ("Official EasyEDA Pro BOM", "bom_official_csv"),
        ("Official EasyEDA Pro 3D STEP Model", "step_3d"),
    ):
        val = artifacts.get(key)
        if val:
            lines.append(f"- **{label}**: `{Path(val).name}`")
        else:
            lines.append(f"- **{label}**: _Not generated_")

    if gerber_files:
        lines.extend(["", "### Gerber Archive Contents", ""])
        for gf in gerber_files:
            lines.append(f"- `{gf}`")

    if live_attempted and live_errors:
        lines.extend(["", "### EasyEDA Pro Live Export Notices", ""])
        for k, msg in sorted(live_errors.items()):
            lines.append(f"- `{k}`: {msg}")

    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def _decode_js_file_payload(payload: dict[str, Any] | None) -> bytes | None:
    if not isinstance(payload, dict):
        return None
    data = payload.get("data")
    if not isinstance(data, str) or not data:
        return None
    enc = str(payload.get("encoding") or "base64").lower()
    if enc == "base64":
        return base64.b64decode(data)
    return data.encode("utf-8-sig")


def _export_live_lceda_artifacts(
    cli: LcedaCli,
    eprj3_path: Path,
    out_dir: Path,
    safe_project_name: str,
    *,
    include_3d_step: bool = False,
    load_retries: int = 20,
) -> dict[str, Any]:
    """Open `.eprj3` headlessly in EasyEDA Pro and export Gerber ZIP, official CPL, BOM, and optional STEP."""
    result: dict[str, Any] = {
        "gerber_zip_path": None,
        "gerber_files": [],
        "gerber_size_bytes": 0,
        "pick_and_place_official_path": None,
        "bom_official_path": None,
        "step_3d_path": None,
        "errors": {},
    }

    sid = cli.open_project(eprj3_path, headless=True)
    try:
        pcbs: list[dict[str, Any]] = []
        last_probe: dict[str, Any] = {}
        for _ in range(load_retries):
            last_probe = cli.invoke(
                sid,
                "const pcbs = await eda.dmt_Pcb.getAllPcbsInfo(); return { pcbs: pcbs || [] };",
                timeout=30,
            )
            pcbs = (last_probe.get("value") or {}).get("pcbs") or []
            if pcbs:
                break
            time.sleep(1.0)

        if not pcbs:
            result["errors"]["session"] = f"Project loaded without any PCB document: {last_probe}"
            return result

        pcb_uuid = str(pcbs[0]["uuid"])
        open_res = cli.invoke(
            sid,
            (
                f"const tabId = await eda.dmt_EditorControl.openDocument({json.dumps(pcb_uuid)});\n"
                "await new Promise(r => setTimeout(r, 1200));\n"
                "return { ok: true, tabId: tabId || null };"
            ),
            timeout=45,
        )
        if not open_res.get("ok"):
            result["errors"]["open_pcb"] = f"Failed to open PCB document tab: {open_res.get('error') or open_res}"
            return result

        # 1. Gerber ZIP (retry once after settle on transient cold-start null/empty response)
        gerber_base = f"Gerber_{safe_project_name}"
        g_js = (
            _JS_FILE_SERIALIZER
            + f"""
            const gf = await eda.pcb_ManufactureData.getGerberFile({json.dumps(gerber_base)});
            if (!gf) return {{ ok: false, error: 'getGerberFile returned undefined/null' }};
            return {{ ok: true, file: await __rfpFileToPayload(gf) }};
            """
        )
        for _g_try in range(2):
            if _g_try > 0:
                time.sleep(2.0)
            result["errors"].pop("gerber", None)
            try:
                g_res = cli.invoke(sid, g_js, timeout=90)
                g_val = g_res.get("value") or {}
                if not g_res.get("ok") or not g_val.get("ok"):
                    result["errors"]["gerber"] = str(g_val.get("error") or g_res.get("error") or g_res)
                else:
                    raw_zip = _decode_js_file_payload(g_val.get("file"))
                    if not raw_zip:
                        result["errors"]["gerber"] = "getGerberFile produced an empty payload"
                    else:
                        try:
                            with zipfile.ZipFile(io.BytesIO(raw_zip), "r") as zf:
                                bad_member = zf.testzip()
                                if bad_member is not None:
                                    raise zipfile.BadZipFile(f"Corrupt ZIP entry: {bad_member}")
                                gerber_names = list(zf.namelist())
                        except zipfile.BadZipFile as zexc:
                            result["errors"]["gerber"] = f"Invalid Gerber ZIP archive: {zexc}"
                        else:
                            gerber_zip_path = out_dir / f"{gerber_base}.zip"
                            gerber_zip_path.write_bytes(raw_zip)
                            result["gerber_zip_path"] = gerber_zip_path
                            result["gerber_files"] = gerber_names
                            result["gerber_size_bytes"] = len(raw_zip)
                            break
            except Exception as exc:
                result["errors"]["gerber"] = f"{type(exc).__name__}: {exc}"

        # 2. Official Pick-and-Place CSV
        try:
            pnp_js = (
                _JS_FILE_SERIALIZER
                + """
                const pf = await eda.pcb_ManufactureData.getPickAndPlaceFile('PickAndPlace_official', 'csv', 'mm');
                if (!pf) return { ok: false, error: 'getPickAndPlaceFile returned undefined/null' };
                return { ok: true, file: await __rfpFileToPayload(pf) };
                """
            )
            pnp_res = cli.invoke(sid, pnp_js, timeout=50)
            pnp_val = pnp_res.get("value") or {}
            if not pnp_res.get("ok") or not pnp_val.get("ok"):
                result["errors"]["pick_and_place"] = str(pnp_val.get("error") or pnp_res.get("error") or pnp_res)
            else:
                raw_pnp = _decode_js_file_payload(pnp_val.get("file"))
                if raw_pnp:
                    pnp_path = out_dir / "PickAndPlace_official.csv"
                    pnp_path.write_bytes(raw_pnp)
                    result["pick_and_place_official_path"] = pnp_path
                else:
                    result["errors"]["pick_and_place"] = "getPickAndPlaceFile produced an empty payload"
        except Exception as exc:
            result["errors"]["pick_and_place"] = f"{type(exc).__name__}: {exc}"

        # 3. Official BOM CSV
        try:
            bom_js = (
                _JS_FILE_SERIALIZER
                + """
                const bf = await eda.pcb_ManufactureData.getBomFile('BOM_official', 'csv');
                if (!bf) return { ok: false, error: 'getBomFile returned undefined/null' };
                return { ok: true, file: await __rfpFileToPayload(bf) };
                """
            )
            bom_res = cli.invoke(sid, bom_js, timeout=50)
            bom_val = bom_res.get("value") or {}
            if not bom_res.get("ok") or not bom_val.get("ok"):
                result["errors"]["bom_official"] = str(bom_val.get("error") or bom_res.get("error") or bom_res)
            else:
                raw_bom = _decode_js_file_payload(bom_val.get("file"))
                if raw_bom:
                    bom_path = out_dir / "BOM_official.csv"
                    bom_path.write_bytes(raw_bom)
                    result["bom_official_path"] = bom_path
                else:
                    result["errors"]["bom_official"] = "getBomFile produced an empty payload"
        except Exception as exc:
            result["errors"]["bom_official"] = f"{type(exc).__name__}: {exc}"

        # 4. Optional 3D STEP model
        if include_3d_step:
            try:
                step_js = (
                    _JS_FILE_SERIALIZER
                    + f"""
                    const sf = await eda.pcb_ManufactureData.get3DFile({json.dumps(safe_project_name)}, 'step');
                    if (!sf) return {{ ok: false, error: 'get3DFile returned undefined/null' }};
                    // `invoke` results are capped at 8 MiB and real-board STEP text exceeds that: gzip it first
                    if (typeof CompressionStream === 'undefined' || typeof sf.stream !== 'function') {{
                      return {{ ok: true, file: await __rfpFileToPayload(sf) }};
                    }}
                    const reader = sf.stream().pipeThrough(new CompressionStream('gzip')).getReader();
                    const parts = [];
                    for (let r = await reader.read(); !r.done; r = await reader.read()) parts.push(r.value);
                    return {{ ok: true, gzip: true, file: await __rfpFileToPayload(new Blob(parts)) }};
                    """
                )
                step_res = cli.invoke(sid, step_js, timeout=90)
                step_val = step_res.get("value") or {}
                if not step_res.get("ok") or not step_val.get("ok"):
                    result["errors"]["step_3d"] = str(step_val.get("error") or step_res.get("error") or step_res)
                else:
                    raw_step = _decode_js_file_payload(step_val.get("file"))
                    if raw_step and step_val.get("gzip"):
                        raw_step = gzip.decompress(raw_step)
                    if raw_step:
                        step_path = out_dir / f"{safe_project_name}.step"
                        step_path.write_bytes(raw_step)
                        result["step_3d_path"] = step_path
                    else:
                        result["errors"]["step_3d"] = "get3DFile produced an empty payload"
            except Exception as exc:
                result["errors"]["step_3d"] = f"{type(exc).__name__}: {exc}"

    finally:
        try:
            cli.close_session(sid, destroy=True)
        except (OSError, RuntimeError, TimeoutError, ValueError, subprocess.SubprocessError) as exc:  # cleanup: best-effort session teardown
            logging.getLogger(__name__).debug("close_session(%s) cleanup warning: %s", sid, exc)

    return result


def export_manufacturing_pack(
    project_path: str | Path,
    output_dir: str | Path = "output/manufacturing_pack",
    *,
    force: bool = False,
    run_lceda_export: bool = True,
    include_3d_step: bool = False,
    run_cam_audit: bool = True,
    include_bringup_checklist: bool = True,
) -> dict[str, Any]:
    """Run Pre-Fab Safety Gate and export a complete JLCPCB manufacturing pack.

    EasyEDA works on a temporary copy whose copper pours are rebuilt first: a project saved with unfilled pours
    would otherwise yield Gerbers WITHOUT its ground planes. The source project is never modified.
    When `run_cam_audit=True`, the exported Gerber/Excellon pack (or an `.epcb2` CAM projection when no Gerber
    was produced) is audited for post-drill copper necks, mask-vs-silk collisions and a flipped bottom view.
    When `include_bringup_checklist=True`, emits `BRINGUP_CHECKLIST.md` alongside the pack.
    """
    resolved = _resolve_project_paths(project_path)
    live = resolved
    with tempfile.TemporaryDirectory(prefix="rfpilot_mfg_", ignore_cleanup_errors=True) as tmp:
        if run_lceda_export and detect_lceda_executable() is not None and resolved.eprj3_path and resolved.project_dir:
            root, work = resolved.project_dir, Path(tmp) / (resolved.project_dir.resolve().name or "project")
            shutil.copytree(root, work)
            live = replace(
                resolved,
                project_dir=work,
                eprj3_path=work / resolved.eprj3_path.relative_to(root),
                pcb_file=work / resolved.pcb_file.relative_to(root),
                sch_files=[work / sf.relative_to(root) for sf in resolved.sch_files],
            )
            sanitize_v3_schema_files(None, live.pcb_file)
            for sf in live.sch_files:
                sanitize_v3_schema_files(sf, None)
        res = _export_pack(
            project_path, resolved, live, Path(output_dir), force=force, run_lceda_export=run_lceda_export, include_3d_step=include_3d_step
        )
    if run_cam_audit and isinstance(res, dict) and res.get("ok"):
        from .cam_gerber_audit import attach_cam_audit_to_pack_result

        attach_cam_audit_to_pack_result(res, project_path, Path(output_dir))
    if include_bringup_checklist and isinstance(res, dict) and res.get("ok"):
        from rf_pilot.report.bringup_checklist import generate_bringup_checklist

        bu_out = Path(output_dir) / "BRINGUP_CHECKLIST.md"
        bu = generate_bringup_checklist(parse_epcb2(resolved.pcb_file), output_path=bu_out)
        res["bringup_checklist_path"] = bu.get("output_path")
        res.setdefault("artifacts", {})["bringup_checklist_md"] = bu.get("output_path")
    return res


def _export_pack(
    project_path: str | Path,
    resolved: _ResolvedProjectPaths,
    live: _ResolvedProjectPaths,
    out_dir: Path,
    *,
    force: bool,
    run_lceda_export: bool,
    include_3d_step: bool,
) -> dict[str, Any]:
    """Gate + export; `live` is the scratch copy EasyEDA may rewrite, `resolved` the untouched source."""

    doc = parse_epcb2(resolved.pcb_file)
    pf_report: PreflightReport = run_preflight_audit(doc)
    offline_clr_hits = _offline_clearance_violation_points(doc)
    offline_clearance_count = len(offline_clr_hits)

    # 1. Pre-Fab Safety Gate (Format Validate + Native DRC when lceda-pro is available)
    lceda_exe = detect_lceda_executable() if run_lceda_export else None
    cli: LcedaCli | None = LcedaCli(lceda_exe) if lceda_exe is not None else None

    pcb_format_ok: bool | None = None
    pcb_format_errors = 0
    sch_format_ok: bool | None = None
    sch_format_errors = 0
    drc_ran = False
    drc_passed = False
    drc_clearance = 0
    drc_total = 0
    drc_by_category: dict[str, int] = {}
    drc_summary = ""
    gate_errors: dict[str, str] = {}

    if cli is not None:
        try:
            fv_pcb = cli.format_validate(live.pcb_file)
            pcb_format_ok = bool(fv_pcb.ok)
            pcb_format_errors = int(fv_pcb.error_count)
        except Exception as exc:
            pcb_format_ok = False
            pcb_format_errors = 1
            gate_errors["pcb_format_validate"] = f"{type(exc).__name__}: {exc}"

        if live.sch_files:
            sch_ok_all = True
            for sf in live.sch_files:
                try:
                    fv_sch = cli.format_validate(sf)
                    sch_format_errors += int(fv_sch.error_count)
                    if not fv_sch.ok:
                        sch_ok_all = False
                except Exception as exc:
                    sch_ok_all = False
                    sch_format_errors += 1
                    gate_errors[f"sch_format_validate:{sf.name}"] = f"{type(exc).__name__}: {exc}"
            sch_format_ok = sch_ok_all

        if live.eprj3_path is not None and pcb_format_errors == 0:
            try:
                drc_res = cli.run_native_drc(
                    live.eprj3_path,
                    headless=True,
                    rebuild_copper=True,
                    save_after_rebuild=True,
                )
                drc_ran = bool(drc_res.ran)
                drc_passed = bool(drc_res.passed)
                drc_clearance = int(drc_res.clearance_error_count)
                drc_total = int(drc_res.total_leaf_errors)
                drc_by_category = dict(drc_res.by_category)
                drc_summary = str(drc_res.summary)
            except Exception as exc:
                gate_errors["native_drc"] = f"{type(exc).__name__}: {exc}"

    blocked_reasons: list[str] = []
    if pcb_format_errors > 0:
        blocked_reasons.append(f"PCB format validation reported {pcb_format_errors} error(s)")
    if drc_clearance > 0:
        blocked_reasons.append(f"EasyEDA Pro native DRC reported {drc_clearance} clearance error(s)")
    drc_connection = int(drc_by_category.get("Connection Error", 0))
    if drc_connection > 0:
        blocked_reasons.append(f"EasyEDA Pro native DRC reported {drc_connection} unconnected net error(s)")
    body_overlaps = ["/".join(f.designators) for f in pf_report.findings if f.code == "COMPONENT_BODY_OVERLAP"]
    if body_overlaps:
        blocked_reasons.append(f"{len(body_overlaps)} component body overlap(s) cannot be assembled: {', '.join(body_overlaps[:10])}")
    if cli is not None and resolved.eprj3_path is not None and pcb_format_errors == 0 and not drc_ran:
        why = gate_errors.get("native_drc") or drc_summary or "no result"
        blocked_reasons.append(f"EasyEDA Pro native DRC did not complete ({why})")
    if not drc_ran and offline_clearance_count > 0:
        blocked_reasons.append(
            f"Offline Shapely clearance audit detected {offline_clearance_count} foreign-copper clearance violation(s)"
        )

    gate_summary: dict[str, Any] = {
        "passed": len(blocked_reasons) == 0,
        "forced_override": bool(force and len(blocked_reasons) > 0),
        "pcb_format_ok": pcb_format_ok,
        "pcb_format_errors": pcb_format_errors,
        "sch_format_ok": sch_format_ok,
        "sch_format_errors": sch_format_errors,
        "drc_ran": drc_ran,
        "drc_passed": drc_passed,
        "drc_clearance": drc_clearance,
        "drc_connection": drc_connection,
        "component_body_overlaps": body_overlaps,
        "drc_total": drc_total,
        "drc_by_category": drc_by_category,
        "drc_summary": drc_summary,
        "offline_clearance_count": offline_clearance_count,
        "offline_clearance_hits": [
            {"x_mil": x, "y_mil": y, "net": net} for x, y, net in offline_clr_hits[:25]
        ],
        "preflight_bringup_ready": pf_report.bringup_ready,
        "preflight_confirmed_critical_count": pf_report.confirmed_critical_count,
        "preflight_warning_count": sum(1 for f in pf_report.findings if f.severity == "WARNING"),
        "preflight_total_findings": len(pf_report.findings),
        "preflight_findings_preview": [
            {
                "code": f.code,
                "severity": f.severity,
                "confidence": f.confidence,
                "message": f.message,
            }
            for f in pf_report.findings[:20]
        ],
        "blocking_reasons": blocked_reasons,
        "gate_errors": gate_errors,
    }

    if not force and blocked_reasons:
        return {
            "ok": False,
            "status": "BLOCKED_BY_DRC",
            "exported": False,
            "project_name": resolved.project_name,
            "project_path": str(Path(project_path)),
            "output_dir": str(out_dir),
            "force": False,
            "reason": "; ".join(blocked_reasons),
            "gate_summary": gate_summary,
            "artifacts": {},
        }

    # 2. Deterministic Offline Production Deliverables (BOM + CPL)
    out_dir.mkdir(parents=True, exist_ok=True)
    bom_summary, cpl_summary = _write_jlcpcb_bom_and_cpl(doc, out_dir)
    stackup_res = resolve_stackup_with_source(doc)
    cset = extract_board_constraints(doc)
    board_summary = _collect_board_fab_metrics(doc, stackup_res, cset)

    # 3. Live Official EasyEDA Pro Gerber / Official CPL / Official BOM / Optional 3D STEP
    live_attempted = False
    live_errors: dict[str, str] = dict(gate_errors)
    gerber_zip_path: Path | None = None
    gerber_files: list[str] = []
    gerber_size_bytes = 0
    pnp_official_path: Path | None = None
    bom_official_path: Path | None = None
    step_3d_path: Path | None = None

    if cli is not None and resolved.eprj3_path is not None:
        live_attempted = True
        try:
            live_res = _export_live_lceda_artifacts(
                cli,
                live.eprj3_path,
                out_dir,
                resolved.safe_project_name,
                include_3d_step=include_3d_step,
            )
            gerber_zip_path = live_res["gerber_zip_path"]
            gerber_files = list(live_res["gerber_files"])
            gerber_size_bytes = int(live_res["gerber_size_bytes"])
            pnp_official_path = live_res["pick_and_place_official_path"]
            bom_official_path = live_res["bom_official_path"]
            step_3d_path = live_res["step_3d_path"]
            live_errors.update(live_res["errors"])
        except Exception as exc:
            live_errors["session"] = f"{type(exc).__name__}: {exc}"

    gerber_exported = gerber_zip_path is not None and gerber_zip_path.is_file() and len(gerber_files) > 0

    fab_notes_path = out_dir / "fab_notes.md"
    artifacts: dict[str, str | None] = {
        "bom_jlcpcb_smt_csv": bom_summary["path"],
        "cpl_jlcpcb_smt_csv": cpl_summary["path"],
        "fab_notes_md": str(fab_notes_path),
        "gerber_zip": str(gerber_zip_path) if gerber_zip_path is not None else None,
        "pick_and_place_official_csv": str(pnp_official_path) if pnp_official_path is not None else None,
        "bom_official_csv": str(bom_official_path) if bom_official_path is not None else None,
        "step_3d": str(step_3d_path) if step_3d_path is not None else None,
    }

    _write_fab_notes_md(
        fab_notes_path,
        project_name=resolved.project_name,
        doc=doc,
        stackup_res=stackup_res,
        cset=cset,
        board_summary=board_summary,
        bom_summary=bom_summary,
        cpl_summary=cpl_summary,
        gate_summary=gate_summary,
        gerber_exported=gerber_exported,
        gerber_zip_path=gerber_zip_path,
        gerber_files=gerber_files,
        live_attempted=live_attempted,
        live_errors=live_errors,
        artifacts=artifacts,
    )

    if gerber_exported:
        status = "EXPORTED_LIVE"
    elif live_attempted and live_errors:
        status = "EXPORTED_WITH_WARNINGS"
    else:
        status = "EXPORTED_OFFLINE"

    return {
        "ok": True,
        "status": status,
        "exported": True,
        "forced_override": bool(force and blocked_reasons),
        "project_name": resolved.project_name,
        "project_path": str(Path(project_path)),
        "output_dir": str(out_dir),
        "lceda_used": live_attempted,
        "gerber_exported": gerber_exported,
        "gerber_zip_path": str(gerber_zip_path) if gerber_zip_path is not None else None,
        "gerber_size_bytes": gerber_size_bytes,
        "gerber_files": gerber_files,
        "gate_summary": gate_summary,
        "bom_summary": bom_summary,
        "cpl_summary": cpl_summary,
        "board_summary": board_summary,
        "artifacts": artifacts,
        "lceda_errors": live_errors,
    }
