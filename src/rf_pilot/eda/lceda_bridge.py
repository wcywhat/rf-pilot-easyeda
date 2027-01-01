"""EasyEDA Pro (lceda-pro v4.1.70+) CLI bridge, session lifecycle & result models.

Split out of `eda/lceda_cli.py` to keep process management, executable discovery,
and result dataclasses isolated from DRC/ERC, LCSC search, and live canvas syncing.
"""

from __future__ import annotations

import base64
import copy
import io
import json
import logging
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import zipfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

_LOG = logging.getLogger(__name__)


@dataclass
class FormatValidationResult:
    ok: bool
    error_count: int
    warning_count: int
    info_count: int
    by_code: dict[str, int] = field(default_factory=dict)
    problems: list[dict[str, Any]] = field(default_factory=list)
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class NativeDrcResult:
    ran: bool
    passed: bool
    summary: str
    clearance_error_count: int = 0
    total_leaf_errors: int = 0
    by_category: dict[str, int] = field(default_factory=dict)
    raw: Any = None


@dataclass
class NativeErcResult:
    ran: bool
    passed: bool
    summary: str
    error_count: int = 0
    warning_count: int = 0
    sheet_count: int = 0
    strict_zero_warnings: bool = False
    by_rule: dict[str, int] = field(default_factory=dict)
    violations: list[dict[str, Any]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class ActiveSnapshotResult:
    session_id: str
    window_title: str
    project_name: str
    pcb_name: str
    pcb_uuid: str
    snapshot_path: str
    has_embedded_libraries: bool
    native_drc: NativeDrcResult
    cache_hit: bool = False
    timing_breakdown_ms: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if isinstance(d.get("native_drc"), dict):
            d["native_drc"].pop("raw", None)
        return d


@dataclass
class HighlightResult:
    ok: bool
    session_id: str
    window_title: str
    pcb_name: str
    selected_count: int
    matched_designators: list[str] = field(default_factory=list)
    matched_nets: list[str] = field(default_factory=list)
    marker_count: int = 0
    viewport_region_mil: dict[str, float] | None = None
    toast_shown: bool = False
    summary: str = ""
    timing_breakdown_ms: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def mil_to_sch_units(mil: float) -> float:
    """Convert PCB mil coordinates into EasyEDA schematic 0.01-inch (10 mil) units."""
    return round(float(mil) / 10.0, 2)


def sch_units_to_mil(sch_units: float) -> float:
    """Convert EasyEDA schematic 0.01-inch (10 mil) units into mil."""
    return round(float(sch_units) * 10.0, 2)


@dataclass
class ActiveProjectSnapshotResult:
    session_id: str
    window_title: str
    project_name: str
    pcb_name: str
    pcb_uuid: str
    snapshot_path: str
    pcb_snapshot_path: str
    has_embedded_libraries: bool
    schematic_pages: list[dict[str, Any]] = field(default_factory=list)
    boards: list[dict[str, Any]] = field(default_factory=list)
    native_drc: NativeDrcResult | None = None
    cache_hit: bool = False
    timing_breakdown_ms: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if isinstance(d.get("native_drc"), dict):
            d["native_drc"].pop("raw", None)
        return d


def _merge_epru_libs_with_live_pcb(epru_text: str, live_pcb_source: str) -> str:
    """Keep SYMBOL/FOOTPRINT/DEVICE/SCH_PAGE/SCHEMATIC/BOARD/CONFIG blocks from .epru and replace PCB block with live in-memory buffer."""
    if not live_pcb_source.strip():
        return epru_text
    kept: list[str] = []
    keep_block = True
    for raw_line in epru_text.splitlines():
        s = raw_line.strip()
        head, sep, tail = s.partition("||")
        if sep and '"DOCHEAD"' in head:
            is_dochead = False
            try:
                is_dochead = json.loads(head).get("type") == "DOCHEAD"
            except json.JSONDecodeError:
                is_dochead = False
            if is_dochead:
                inner_s = tail.rstrip("|").strip()
                doc_type = ""
                try:
                    doc_type = str(json.loads(inner_s).get("docType", ""))
                except json.JSONDecodeError:
                    doc_type = ""
                keep_block = doc_type in (
                    "SYMBOL",
                    "FOOTPRINT",
                    "DEVICE",
                    "SCH",
                    "SCH_PAGE",
                    "SCHEMATIC",
                    "BOARD",
                    "CONFIG",
                    "PROJECT_CONFIG",
                )
        if keep_block:
            kept.append(raw_line)
    kept.append(live_pcb_source.rstrip("\n"))
    return "\n".join(kept) + "\n"


def _derive_drc_passed(
    drc_detail: Any,
    *,
    explicit_drc_ok: Any = None,
) -> tuple[bool, dict[str, int], int]:
    """Derive `(passed, by_category, total_leaf_errors)` from single-pass `pcb_Drc.check(true, false, true)`."""
    if isinstance(drc_detail, bool):
        return drc_detail, {}, (0 if drc_detail else 1)
    if isinstance(drc_detail, list):
        by_cat, total_leaf = _flatten_drc_categories(drc_detail)
        if explicit_drc_ok is False:
            return False, by_cat, total_leaf
        return (total_leaf == 0), by_cat, total_leaf
    if isinstance(explicit_drc_ok, bool):
        return explicit_drc_ok, {}, (0 if explicit_drc_ok else 1)
    return False, {}, 0


def _format_fallback_pad_lines(fallback_pads: Any) -> list[str]:
    """Serialize live `pcb_PrimitivePad` samples into V3 `PAD` lines preserving real shape, size, and hole."""
    if not isinstance(fallback_pads, list):
        return []
    shape_alias = {
        "RECTANGLE": "RECT",
        "RECT": "RECT",
        "ELLIPSE": "ELLIPSE",
        "CIRCLE": "ELLIPSE",
        "ROUND": "ELLIPSE",
        "OVAL": "OVAL",
        "OBLONG": "OVAL",
        "NGON": "NGON",
        "REGULAR_POLYGON": "NGON",
        "POLYGON": "RECT",
    }
    lines: list[str] = []
    base_t = 900000
    for idx_p, fp in enumerate(fallback_pads):
        if not isinstance(fp, dict):
            continue
        pid = str(fp.get("id") or f"live_pad_{idx_p}")
        layer_id = int(fp.get("layer") or 1)
        pad_raw = fp.get("padRaw") if isinstance(fp.get("padRaw"), list) else None
        raw_shape = str(fp.get("padShape") or fp.get("shape") or "").strip().upper()
        w = float(fp.get("width") or 0.0)
        h = float(fp.get("height") or 0.0)
        corner_r = float(fp.get("cornerRadius") or 0.0)
        if pad_raw and len(pad_raw) >= 2:
            if not raw_shape:
                raw_shape = str(pad_raw[0] or "").strip().upper()
            if w <= 0.0 and raw_shape != "POLYGON":
                try:
                    w = float(pad_raw[1])
                except (TypeError, ValueError):
                    w = 0.0
            if h <= 0.0 and raw_shape != "POLYGON":
                try:
                    h = float(pad_raw[1]) if raw_shape in ("NGON", "REGULAR_POLYGON") else float(pad_raw[2] if len(pad_raw) >= 3 else w)
                except (TypeError, ValueError):
                    h = w
            if corner_r <= 0.0 and raw_shape in ("RECT", "RECTANGLE") and len(pad_raw) >= 4:
                try:
                    corner_r = float(pad_raw[3])
                except (TypeError, ValueError):
                    corner_r = 0.0

        hole_raw = fp.get("holeRaw") if isinstance(fp.get("holeRaw"), list) else None
        hole_type = str(fp.get("holeType") or "").strip().upper()
        hole_dia = float(fp.get("holeDiameter") or fp.get("holeSize") or 0.0)
        hole_len = float(fp.get("holeLength") or 0.0)
        if hole_raw and len(hole_raw) >= 2:
            if not hole_type:
                hole_type = str(hole_raw[0] or "").strip().upper()
            if hole_dia <= 0.0:
                try:
                    hole_dia = float(hole_raw[1])
                except (TypeError, ValueError):
                    hole_dia = 0.0
            if hole_len <= 0.0 and len(hole_raw) >= 3:
                try:
                    hole_len = float(hole_raw[2])
                except (TypeError, ValueError):
                    hole_len = 0.0

        is_th = (layer_id == 12) or (hole_dia > 0.0)
        norm_shape = shape_alias.get(raw_shape, "ELLIPSE" if is_th else "RECT")
        if w <= 0.0 and h > 0.0:
            w = h
        if h <= 0.0 and w > 0.0:
            h = w
        if w <= 0.0 or h <= 0.0:
            fallback_dim = round(max(hole_dia + 16.0, 40.0), 4) if is_th else 20.0
            w = w if w > 0.0 else fallback_dim
            h = h if h > 0.0 else fallback_dim

        default_pad: dict[str, Any] = {"padType": norm_shape, "width": round(w, 4), "height": round(h, 4)}
        if corner_r > 0.0:
            default_pad["radius"] = round(corner_r, 4)

        inner_obj: dict[str, Any] = {
            "netName": str(fp.get("net") or ""),
            "layerId": layer_id,
            "num": str(fp.get("num") or ""),
            "centerX": float(fp.get("x") or 0.0),
            "centerY": float(fp.get("y") or 0.0),
            "padAngle": float(fp.get("rot") or 0.0),
            "defaultPad": default_pad,
        }
        if hole_dia > 0.0:
            norm_hole_type = hole_type if hole_type in ("ROUND", "SLOT") else ("SLOT" if hole_len > hole_dia else "ROUND")
            h_width = round(hole_dia, 4)
            h_height = round(hole_len if hole_len > hole_dia else hole_dia, 4)
            inner_obj["hole"] = {
                "holeType": norm_hole_type,
                "width": h_width,
                "height": h_height,
            }

        outer = json.dumps({"type": "PAD", "ticket": base_t + idx_p, "id": pid}, separators=(",", ":"))
        inner = json.dumps(inner_obj, separators=(",", ":"))
        lines.append(f"{outer}||{inner}|")
    return lines


_JS_FETCH_ARCHIVE_HELPER = """
const _readArchiveFile = async (pf) => {
  if (!pf || !pf.arrayBuffer) return null;
  const ab = await pf.arrayBuffer();
  const bytes = new Uint8Array(ab);
  const chunks = [];
  for (let i = 0; i < bytes.length; i += 8192) {
    chunks.push(String.fromCharCode.apply(null, bytes.subarray(i, i + 8192)));
  }
  return btoa(chunks.join(''));
};
const _fetchProjectArchive = async (proj) => {
  let b64 = null, name = null, source = null;
  if (proj && proj.uuid && eda.sys_FileManager && eda.sys_FileManager.getProjectFileByProjectUuid) {
    try {
      const pf = await eda.sys_FileManager.getProjectFileByProjectUuid(String(proj.uuid), undefined, undefined, 'epro2');
      const enc = await _readArchiveFile(pf);
      if (enc) { b64 = enc; name = (pf && pf.name) || null; source = 'getProjectFileByProjectUuid'; }
    } catch (e) {}
  }
  if (!b64 && eda.sys_FileManager && eda.sys_FileManager.getProjectFile) {
    try {
      const pf2 = await eda.sys_FileManager.getProjectFile(undefined, undefined, 'epro2');
      const enc2 = await _readArchiveFile(pf2);
      if (enc2) { b64 = enc2; name = (pf2 && pf2.name) || null; source = 'getProjectFile'; }
    } catch (e) {}
  }
  return { b64, name, source };
};
"""

_JS_FALLBACK_PADS_HELPER = """
const _extractFallbackPads = async () => {
  const out = [];
  try {
    const rawPads = await eda.pcb_PrimitivePad.getAll();
    if (!Array.isArray(rawPads)) return out;
    for (const p of rawPads.slice(0, 4000)) {
      const padTuple = p.getState_Pad ? p.getState_Pad() : null;
      let shape = '', w = 0, h = 0, corner = 0;
      if (Array.isArray(padTuple) && padTuple.length >= 2) {
        shape = String(padTuple[0] || '').toUpperCase();
        if (shape === 'NGON') { w = Number(padTuple[1]) || 0; h = w; }
        else if (shape !== 'POLYGON') {
          w = Number(padTuple[1]) || 0;
          h = Number(padTuple[2]) || w;
          if (padTuple.length >= 4 && Number.isFinite(Number(padTuple[3]))) corner = Number(padTuple[3]);
        }
      }
      if (!(w > 0) && p.getState_Width) w = Number(p.getState_Width()) || 0;
      if (!(h > 0) && p.getState_Height) h = Number(p.getState_Height()) || 0;
      if (!shape && p.getState_PadShape) shape = String(p.getState_PadShape() || '').toUpperCase();
      if (!shape && p.getState_PadType) {
        const pt = p.getState_PadType();
        if (typeof pt === 'string' && isNaN(Number(pt))) shape = pt.toUpperCase();
      }
      const holeTuple = p.getState_Hole ? p.getState_Hole() : null;
      let holeType = '', holeDia = 0, holeLen = 0;
      if (Array.isArray(holeTuple) && holeTuple.length >= 2) {
        holeType = String(holeTuple[0] || '').toUpperCase();
        holeDia = Number(holeTuple[1]) || 0;
        if (holeTuple.length >= 3) holeLen = Number(holeTuple[2]) || 0;
      } else if (p.getState_HoleSize) {
        const hs = p.getState_HoleSize();
        if (Array.isArray(hs)) { holeDia = Number(hs[0]) || 0; holeLen = Number(hs[1]) || 0; }
        else { holeDia = Number(hs) || 0; }
        if (holeDia > 0) holeType = holeLen > holeDia ? 'SLOT' : 'ROUND';
      }
      out.push({
        id: p.getState_PrimitiveId ? p.getState_PrimitiveId() : '',
        net: p.getState_Net ? p.getState_Net() : '',
        layer: p.getState_Layer ? p.getState_Layer() : 1,
        num: p.getState_PadNumber ? String(p.getState_PadNumber()) : '',
        x: p.getState_X ? Number(p.getState_X()) : 0,
        y: p.getState_Y ? Number(p.getState_Y()) : 0,
        rot: p.getState_Rotation ? Number(p.getState_Rotation()) : 0,
        padShape: shape,
        width: w,
        height: h,
        cornerRadius: corner,
        holeType,
        holeDiameter: holeDia,
        holeLength: holeLen,
        padRaw: Array.isArray(padTuple) ? padTuple : null,
        holeRaw: Array.isArray(holeTuple) ? holeTuple : null
      });
    }
  } catch (e) {}
  return out;
};
"""

_JS_DRC_LEAF_HELPER = """
const _drcPassedFromDetail = (det) => {
  if (typeof det === 'boolean') return det;
  if (!Array.isArray(det)) return false;
  let tot = 0;
  for (const c of det) {
    if (!c || typeof c !== 'object') continue;
    for (const sub of (Array.isArray(c.list) ? c.list : [])) {
      tot += (sub && typeof sub === 'object' && Array.isArray(sub.list)) ? sub.list.length : 1;
    }
  }
  return tot === 0;
};
"""


def _materialize_pcb_snapshot_file(
    out_path: Path,
    safe_slug: str,
    b64_data: Any,
    live_src: str,
    fallback_pads: Any,
    *,
    require_live_on_fallback: bool = True,
) -> tuple[Path, bool, bytes]:
    """Unpack saved `.epro2` archive in memory and ALWAYS overlay `livePcbSource` to preserve unsaved edits."""
    has_libs = False
    snapshot_file = out_path / f"{safe_slug}.epcb2"
    if isinstance(b64_data, str) and b64_data:
        try:
            raw_zip = base64.b64decode(b64_data)
            with zipfile.ZipFile(io.BytesIO(raw_zip), "r") as zf:
                epru_entry = next((n for n in zf.namelist() if n.lower().endswith(".epru")), None)
                if epru_entry:
                    epru_text = zf.read(epru_entry).decode("utf-8", errors="replace")
                    merged = _merge_epru_libs_with_live_pcb(epru_text, live_src) if live_src.strip() else epru_text
                    snapshot_file = out_path / f"{safe_slug}.epru"
                    snap_bytes = merged.encode("utf-8")
                    snapshot_file.write_bytes(snap_bytes)
                    return snapshot_file, True, snap_bytes
                epcb2_entry = next((n for n in zf.namelist() if n.lower().endswith(".epcb2")), None)
                if epcb2_entry:
                    epcb2_text = zf.read(epcb2_entry).decode("utf-8", errors="replace")
                    merged = _merge_epru_libs_with_live_pcb(epcb2_text, live_src) if live_src.strip() else epcb2_text
                    snap_bytes = merged.encode("utf-8")
                    snapshot_file.write_bytes(snap_bytes)
                    return snapshot_file, True, snap_bytes
        except (ValueError, OSError, zipfile.BadZipFile) as exc:
            _LOG.debug("Archive unpack fallback to live PCB source: %s", exc)
            has_libs = False

    if not live_src.strip():
        if require_live_on_fallback:
            raise RuntimeError("嘉立创EDA 返回了空的活跃 PCB 文档内容。")
        return snapshot_file, has_libs, b""

    extra_pad_lines: list[str] = []
    if '"docType":"FOOTPRINT"' not in live_src:
        extra_pad_lines = _format_fallback_pad_lines(fallback_pads)
    full_text = live_src.rstrip("\n") + ("\n" + "\n".join(extra_pad_lines) if extra_pad_lines else "") + "\n"
    snap_bytes = full_text.encode("utf-8")
    snapshot_file.write_bytes(snap_bytes)
    return snapshot_file, has_libs, snap_bytes


def _normalize_viewport_region_mil(
    vp: dict[str, Any] | None,
    focus_xy: tuple[float, float] | None = None,
    *,
    focus_span_mil: float | None = None,
    scale_ratio: float | None = None,
) -> dict[str, float] | None:
    """Convert EasyEDA V4.1 `zoomTo` 10-mil viewport boxes into true mil coordinates (idempotent if already in mil)."""
    if not isinstance(vp, dict):
        return None
    try:
        left = float(vp["left"])
        right = float(vp["right"])
        top = float(vp["top"])
        bottom = float(vp["bottom"])
    except (KeyError, TypeError, ValueError):
        return {k: float(v) for k, v in vp.items() if isinstance(v, (int, float))}

    mul = 1.0
    if focus_xy is not None:
        fx, fy = float(focus_xy[0]), float(focus_xy[1])
        if math.isfinite(fx) and math.isfinite(fy):
            mx = 0.5 * (left + right)
            my = 0.5 * (top + bottom)
            if math.hypot(fx, fy) > 5.0:
                d_raw = math.hypot(mx - fx, my - fy)
                d_10 = math.hypot(mx * 10.0 - fx, my * 10.0 - fy)
                if d_10 < d_raw * 0.25:
                    mul = 10.0
            else:
                w_raw = abs(right - left)
                exp_w = max(
                    float(focus_span_mil or 200.0),
                    (11000.0 / max(float(scale_ratio), 1.0)) if scale_ratio else 200.0,
                )
                if w_raw > 0.0 and abs(w_raw * 10.0 - exp_w) < abs(w_raw - exp_w):
                    mul = 10.0
    else:
        w_raw = abs(right - left)
        h_raw = abs(top - bottom)
        if 0.0 < w_raw < 15.0 and 0.0 < h_raw < 15.0:
            mul = 10.0
    return {
        "left": round(left * mul, 2),
        "right": round(right * mul, 2),
        "top": round(top * mul, 2),
        "bottom": round(bottom * mul, 2),
    }


def _flatten_drc_categories(drc_detail: Any) -> tuple[dict[str, int], int]:
    """Flatten EasyEDA Pro nested DRC error groups into category -> leaf error count."""
    by_cat: dict[str, int] = {}
    total = 0
    if not isinstance(drc_detail, list):
        return by_cat, total
    for cat in drc_detail:
        if not isinstance(cat, dict):
            continue
        cat_name = str(cat.get("name") or "Unknown")
        cat_count = 0
        for sub in cat.get("list") or []:
            if isinstance(sub, dict) and isinstance(sub.get("list"), list):
                cat_count += len(sub["list"])
            else:
                cat_count += 1
        by_cat[cat_name] = by_cat.get(cat_name, 0) + cat_count
        total += cat_count
    return by_cat, total


def _summarize_erc_detail(erc_detail: Any) -> tuple[int, int, dict[str, int], list[dict[str, Any]]]:
    """Summarize EasyEDA Pro native `eda.sch_Drc.check(true, false, true)` ERC violation array."""
    err_cnt = 0
    warn_cnt = 0
    by_rule: dict[str, int] = {}
    violations: list[dict[str, Any]] = []
    if not isinstance(erc_detail, list):
        return err_cnt, warn_cnt, by_rule, violations
    for item in erc_detail:
        if not isinstance(item, dict):
            continue
        vtype = str(item.get("type") or "warn").lower()
        rule = str(item.get("rule") or "UNKNOWN_RULE")
        prims = item.get("primitives") if isinstance(item.get("primitives"), list) else []
        count = max(1, len(prims))
        if "err" in vtype:
            err_cnt += count
        else:
            warn_cnt += count
        by_rule[rule] = by_rule.get(rule, 0) + count
        names = [str(p.get("name") or p.get("primitiveId") or "") for p in prims if isinstance(p, dict)]
        violations.append(
            {
                "type": vtype,
                "rule": rule,
                "count": count,
                "primitives": [n for n in names if n][:12],
            }
        )
    return err_cnt, warn_cnt, by_rule, violations


_EXE_CACHE_LOCK = threading.Lock()
_EXE_CACHE: dict[tuple[str | None, str | None], Path | None] = {}

_SESSION_CACHE_TTL_SEC: float = 15.0
_SESSION_CACHE_LOCK = threading.Lock()
_SESSION_CACHE: dict[tuple[str, str], dict[str, Any]] = {}
_SESSION_TITLE_CACHE: dict[str, tuple[float, str]] = {}

_LIVE_SNAPSHOT_CACHE_TTL_SEC: float = 60.0
_LIVE_SNAPSHOT_CACHE_LOCK = threading.Lock()
_LIVE_SNAPSHOT_CACHE: dict[tuple[str, bool], dict[str, Any]] = {}
_LIVE_PROJECT_SNAPSHOT_CACHE: dict[tuple[str, bool], dict[str, Any]] = {}

_MUTATING_JS_MARKERS = (
    ".create(",
    ".modify(",
    ".delete(",
    ".save(",
    "importChanges(",
    "rebuildAllCopperRegions(",
    "setDocumentSource(",
    "createNetFlag(",
)

_SESSION_DEAD_MARKERS = (
    "session",
    "not found",
    "not alive",
    "closed",
    "dead",
    "econnrefused",
    "disconnect",
    "no such",
    "empty stdout",
    "expired",
    "unavailable",
    "broken pipe",
    "cannot connect",
)


def clear_lceda_executable_cache() -> None:
    """Clear the process-level cache for `detect_lceda_executable()`."""
    with _EXE_CACHE_LOCK:
        _EXE_CACHE.clear()


def invalidate_session_cache(session_id: str | None = None) -> None:
    """Invalidate the 15-second process-level active GUI session cache."""
    with _SESSION_CACHE_LOCK:
        if session_id is None:
            _SESSION_CACHE.clear()
            _SESSION_TITLE_CACHE.clear()
        else:
            sid = str(session_id)
            _SESSION_CACHE.clear()
            _SESSION_TITLE_CACHE.pop(sid, None)


def invalidate_live_snapshot_cache(session_id: str | None = None) -> None:
    """Invalidate the 60-second process-level live snapshot cache (all or for a specific session_id)."""
    with _LIVE_SNAPSHOT_CACHE_LOCK:
        if session_id is None:
            _LIVE_SNAPSHOT_CACHE.clear()
            _LIVE_PROJECT_SNAPSHOT_CACHE.clear()
        else:
            sid = str(session_id)
            for cache in (_LIVE_SNAPSHOT_CACHE, _LIVE_PROJECT_SNAPSHOT_CACHE):
                for k in [key for key in cache if key[0] == sid]:
                    cache.pop(k, None)


def _cli_cache_key(cli: Any) -> tuple[str, str, int]:
    exe = getattr(cli, "executable", "")
    ls_fn = getattr(type(cli), "list_sessions", None)
    return (type(cli).__qualname__, str(exe or ""), id(ls_fn))


def get_cached_session_title(session_id: str, ttl_sec: float = _SESSION_CACHE_TTL_SEC) -> str:
    """Return cached window title for `session_id` in O(1) without spawning `session list`."""
    sid = str(session_id)
    now = time.monotonic()
    with _SESSION_CACHE_LOCK:
        entry = _SESSION_TITLE_CACHE.get(sid)
        if entry is not None and (now - entry[0]) <= ttl_sec:
            return entry[1]
    return ""


def _record_session_titles(sessions: list[dict[str, Any]]) -> None:
    now = time.monotonic()
    for s in sessions:
        if not isinstance(s, dict) or s.get("status") != "alive":
            continue
        sid = str(s.get("sessionId") or "").strip()
        title = str(s.get("title") or s.get("windowTitle") or "").strip()
        if sid and title:
            _SESSION_TITLE_CACHE[sid] = (now, title)


def get_cached_sessions(
    cli: Any,
    *,
    force_refresh: bool = False,
    ttl_sec: float = _SESSION_CACHE_TTL_SEC,
) -> tuple[list[dict[str, Any]], bool]:
    """Return `(sessions, from_cache)` using the 15-second process-level TTL cache."""
    ckey = _cli_cache_key(cli)
    now = time.monotonic()
    if not force_refresh and ttl_sec > 0:
        with _SESSION_CACHE_LOCK:
            entry = _SESSION_CACHE.get(ckey)
            if entry is not None and (now - entry["ts"]) <= ttl_sec:
                return list(entry["sessions"]), True

    sessions = list(cli.list_sessions() or [])
    alive = [s for s in sessions if isinstance(s, dict) and s.get("status") == "alive"]
    with _SESSION_CACHE_LOCK:
        _record_session_titles(sessions)
        if alive:
            _SESSION_CACHE[ckey] = {"ts": time.monotonic(), "sessions": list(sessions)}
    return sessions, False


def _is_session_dead_error(err: Any) -> bool:
    """Return True if an exception or `invoke()` response indicates the target session is dead/disconnected."""
    if isinstance(err, dict):
        if err.get("ok"):
            return False
        text = json.dumps(err, ensure_ascii=False).lower()
    else:
        text = str(err or "").lower()
    return any(tok in text for tok in _SESSION_DEAD_MARKERS)


def pick_alive_gui_session(
    cli: Any,
    session_id: str | None = None,
    *,
    force_refresh: bool = False,
) -> tuple[dict[str, Any] | None, str | None]:
    """Select an alive non-headless GUI session (reusing 15s session cache); returns `(session, error_detail)`."""
    try:
        sessions, from_cache = get_cached_sessions(cli, force_refresh=force_refresh)
    except Exception as exc:
        return None, f"Unable to query EasyEDA sessions: {exc}"

    def _select(raw_list: list[dict[str, Any]]) -> dict[str, Any] | None:
        alive = [s for s in raw_list if isinstance(s, dict) and s.get("status") == "alive"]
        if session_id:
            return next((s for s in alive if str(s.get("sessionId")) == str(session_id)), None)
        gui_user = [s for s in alive if not s.get("headless", False) and s.get("origin") == "user"]
        gui_any = [s for s in alive if not s.get("headless", False)]
        return (gui_user or gui_any or [None])[0]

    chosen = _select(sessions)
    if chosen is None and from_cache:
        try:
            sessions, _ = get_cached_sessions(cli, force_refresh=True)
            chosen = _select(sessions)
        except Exception as exc:
            return None, f"Unable to query EasyEDA sessions: {exc}"
    if chosen is None:
        if session_id:
            return None, f"Requested EasyEDA session '{session_id}' is not alive."
        return None, "No live EasyEDA GUI window is currently open. Open EasyEDA (v4.1.70+) first or pass an offline project_path."
    return chosen, None


def invoke_gui_session_fast(
    cli: Any,
    session_id: str | None,
    js: str,
    *,
    timeout: int = 50,
) -> tuple[str, str, dict[str, Any] | None, str | None]:
    """Invoke JS skipping `list_sessions()` when `session_id` is explicit; reuse 15s GUI cache when omitted."""
    if session_id is not None and str(session_id).strip():
        sid = str(session_id).strip()
        title = get_cached_session_title(sid)
        try:
            inv = cli.invoke(sid, js, timeout=timeout)
        except Exception as exc:
            if _is_session_dead_error(exc):
                invalidate_session_cache(sid)
                _, err_msg = pick_alive_gui_session(cli, session_id=sid, force_refresh=True)
                if err_msg:
                    return sid, title, None, err_msg
            return sid, title, None, f"EasyEDA invoke failed: {exc}"
        if isinstance(inv, dict) and not inv.get("ok") and _is_session_dead_error(inv):
            invalidate_session_cache(sid)
            _, err_msg = pick_alive_gui_session(cli, session_id=sid, force_refresh=True)
            if err_msg:
                return sid, title, None, err_msg
        return sid, title, inv, None

    chosen, err_msg = pick_alive_gui_session(cli, session_id=None, force_refresh=False)
    if chosen is None:
        return "", "", None, err_msg
    sid, title = str(chosen["sessionId"]), str(chosen.get("title") or chosen.get("windowTitle") or "")
    try:
        inv = cli.invoke(sid, js, timeout=timeout)
    except Exception as exc:
        if _is_session_dead_error(exc):
            invalidate_session_cache(sid)
            invalidate_live_snapshot_cache(sid)
            chosen2, err2 = pick_alive_gui_session(cli, session_id=None, force_refresh=True)
            if chosen2 is not None and str(chosen2["sessionId"]) != sid:
                sid2, title2 = str(chosen2["sessionId"]), str(chosen2.get("title") or chosen2.get("windowTitle") or "")
                try:
                    return sid2, title2, cli.invoke(sid2, js, timeout=timeout), None
                except Exception as exc2:
                    return sid2, title2, None, f"EasyEDA invoke failed: {exc2}"
            return sid, title, None, err2 or f"EasyEDA invoke failed: {exc}"
        return sid, title, None, f"EasyEDA invoke failed: {exc}"
    if isinstance(inv, dict) and not inv.get("ok") and _is_session_dead_error(inv):
        invalidate_session_cache(sid)
        invalidate_live_snapshot_cache(sid)
        chosen2, _ = pick_alive_gui_session(cli, session_id=None, force_refresh=True)
        if chosen2 is not None and str(chosen2["sessionId"]) != sid:
            sid2, title2 = str(chosen2["sessionId"]), str(chosen2.get("title") or chosen2.get("windowTitle") or "")
            try:
                return sid2, title2, cli.invoke(sid2, js, timeout=timeout), None
            except Exception as exc2:
                return sid2, title2, None, f"EasyEDA invoke failed: {exc2}"
    return sid, title, inv, None


def _get_cached_pcb_snapshot(
    cli: Any,
    session_id: str,
    run_drc: bool,
    output_dir: str | Path,
    *,
    ttl_sec: float = _LIVE_SNAPSHOT_CACHE_TTL_SEC,
    session_resolve_ms: float = 0.0,
    expected_window_title: str = "",
    reuse_any_cached: bool = False,
) -> ActiveSnapshotResult | None:
    """Return a materialized `ActiveSnapshotResult` on 60s cache hit, or None on miss."""
    if ttl_sec <= 0:
        return None
    t0 = time.perf_counter()
    cand_keys = [(str(session_id), bool(run_drc))]
    if reuse_any_cached and not run_drc:
        cand_keys.append((str(session_id), True))
    exe_key = _cli_cache_key(cli)
    exp_title = str(expected_window_title or "").strip()
    entry: dict[str, Any] | None = None
    proj_fallback: dict[str, Any] | None = None
    with _LIVE_SNAPSHOT_CACHE_LOCK:
        for ckey in cand_keys:
            cand = _LIVE_SNAPSHOT_CACHE.get(ckey)
            if cand is None or cand.get("cli_key") != exe_key:
                continue
            if (time.monotonic() - float(cand.get("timestamp") or 0.0)) > float(ttl_sec):
                _LIVE_SNAPSHOT_CACHE.pop(ckey, None)
                continue
            base_res_c: ActiveSnapshotResult = cand["snapshot_result"]
            if exp_title and base_res_c.window_title and exp_title != base_res_c.window_title:
                for cache in (_LIVE_SNAPSHOT_CACHE, _LIVE_PROJECT_SNAPSHOT_CACHE):
                    for k in [key for key in cache if key[0] == str(session_id)]:
                        cache.pop(k, None)
                return None
            entry = cand
            break
        if entry is None and reuse_any_cached:
            for ckey in cand_keys:
                pcand = _LIVE_PROJECT_SNAPSHOT_CACHE.get(ckey)
                if pcand is None or pcand.get("cli_key") != exe_key:
                    continue
                if (time.monotonic() - float(pcand.get("timestamp") or 0.0)) > float(ttl_sec):
                    _LIVE_PROJECT_SNAPSHOT_CACHE.pop(ckey, None)
                    continue
                if not pcand.get("pcb_bytes") or not pcand.get("pcb_filename"):
                    continue
                pres_c: ActiveProjectSnapshotResult = pcand["snapshot_result"]
                if exp_title and pres_c.window_title and exp_title != pres_c.window_title:
                    for cache in (_LIVE_SNAPSHOT_CACHE, _LIVE_PROJECT_SNAPSHOT_CACHE):
                        for k in [key for key in cache if key[0] == str(session_id)]:
                            cache.pop(k, None)
                    return None
                proj_fallback = pcand
                break
        if entry is None and proj_fallback is None:
            return None
        if entry is not None:
            base_res = entry["snapshot_result"]
            snap_bytes = entry["snapshot_bytes"]
            snap_filename = entry["snapshot_filename"]
            src_path_str = entry["snapshot_path"]
        else:
            pres_fb: ActiveProjectSnapshotResult = proj_fallback["snapshot_result"]
            base_res = ActiveSnapshotResult(
                session_id=pres_fb.session_id,
                window_title=pres_fb.window_title,
                project_name=pres_fb.project_name,
                pcb_name=pres_fb.pcb_name,
                pcb_uuid=pres_fb.pcb_uuid,
                snapshot_path=pres_fb.pcb_snapshot_path,
                has_embedded_libraries=pres_fb.has_embedded_libraries,
                native_drc=copy.deepcopy(pres_fb.native_drc),
            )
            snap_bytes = proj_fallback["pcb_bytes"]
            snap_filename = proj_fallback["pcb_filename"]
            src_path_str = pres_fb.pcb_snapshot_path

    out_path = Path(output_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    dest_file = out_path / snap_filename
    src_path = Path(src_path_str) if src_path_str else dest_file
    if not dest_file.is_file() or dest_file.resolve() != src_path.resolve() or dest_file.stat().st_size != len(snap_bytes):
        dest_file.write_bytes(snap_bytes)

    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    return ActiveSnapshotResult(
        session_id=base_res.session_id,
        window_title=base_res.window_title,
        project_name=base_res.project_name,
        pcb_name=base_res.pcb_name,
        pcb_uuid=base_res.pcb_uuid,
        snapshot_path=str(dest_file),
        has_embedded_libraries=base_res.has_embedded_libraries,
        native_drc=copy.deepcopy(base_res.native_drc),
        cache_hit=True,
        timing_breakdown_ms={
            "session_resolve_ms": round(session_resolve_ms, 2),
            "cache_materialize_ms": elapsed_ms,
            "invoke_ms": 0.0,
            "total_ms": round(session_resolve_ms + elapsed_ms, 2),
        },
    )


def _store_cached_pcb_snapshot(
    cli: Any,
    session_id: str,
    run_drc: bool,
    *,
    project_uuid: str,
    result: ActiveSnapshotResult,
    snapshot_bytes: bytes,
) -> None:
    ckey = (str(session_id), bool(run_drc))
    with _LIVE_SNAPSHOT_CACHE_LOCK:
        _LIVE_SNAPSHOT_CACHE[ckey] = {
            "cli_key": _cli_cache_key(cli),
            "session_id": str(session_id),
            "run_drc": bool(run_drc),
            "project_uuid": str(project_uuid or ""),
            "pcb_uuid": str(result.pcb_uuid or ""),
            "timestamp": time.monotonic(),
            "snapshot_result": copy.deepcopy(result),
            "snapshot_filename": Path(result.snapshot_path).name,
            "snapshot_bytes": snapshot_bytes,
            "snapshot_path": result.snapshot_path,
        }


def _get_cached_project_snapshot(
    cli: Any,
    session_id: str,
    run_drc: bool,
    output_dir: str | Path,
    *,
    ttl_sec: float = _LIVE_SNAPSHOT_CACHE_TTL_SEC,
    session_resolve_ms: float = 0.0,
    allow_pcb_snapshot_reuse: bool = False,
    expected_window_title: str = "",
    reuse_any_cached: bool = False,
) -> ActiveProjectSnapshotResult | None:
    """Return a materialized `ActiveProjectSnapshotResult` on 60s cache hit, or None on miss."""
    if ttl_sec <= 0:
        return None
    t0 = time.perf_counter()
    candidate_keys = [(str(session_id), bool(run_drc))]
    if not run_drc:
        candidate_keys.append((str(session_id), True))
    exe_key = _cli_cache_key(cli)
    exp_title = str(expected_window_title or "").strip()
    entry: dict[str, Any] | None = None
    pcb_cross_entry: dict[str, Any] | None = None
    with _LIVE_SNAPSHOT_CACHE_LOCK:
        for ckey in candidate_keys:
            cand = _LIVE_PROJECT_SNAPSHOT_CACHE.get(ckey)
            if cand is None or cand.get("cli_key") != exe_key:
                continue
            if (time.monotonic() - float(cand.get("timestamp") or 0.0)) > float(ttl_sec):
                _LIVE_PROJECT_SNAPSHOT_CACHE.pop(ckey, None)
                continue
            cand_res: ActiveProjectSnapshotResult = cand["snapshot_result"]
            if exp_title and cand_res.window_title and exp_title != cand_res.window_title:
                for cache in (_LIVE_SNAPSHOT_CACHE, _LIVE_PROJECT_SNAPSHOT_CACHE):
                    for k in [key for key in cache if key[0] == str(session_id)]:
                        cache.pop(k, None)
                return None
            entry = cand
            break
        if entry is None and allow_pcb_snapshot_reuse:
            for ckey in candidate_keys:
                cand_pcb = _LIVE_SNAPSHOT_CACHE.get(ckey)
                if cand_pcb is None or cand_pcb.get("cli_key") != exe_key:
                    continue
                if (time.monotonic() - float(cand_pcb.get("timestamp") or 0.0)) > float(ttl_sec):
                    _LIVE_SNAPSHOT_CACHE.pop(ckey, None)
                    continue
                pcb_res_cand: ActiveSnapshotResult = cand_pcb["snapshot_result"]
                if exp_title and pcb_res_cand.window_title and exp_title != pcb_res_cand.window_title:
                    for cache in (_LIVE_SNAPSHOT_CACHE, _LIVE_PROJECT_SNAPSHOT_CACHE):
                        for k in [key for key in cache if key[0] == str(session_id)]:
                            cache.pop(k, None)
                    return None
                cand_fname = str(cand_pcb.get("snapshot_filename") or "").lower()
                cand_bytes = cand_pcb.get("snapshot_bytes") or b""
                has_embedded_sch = cand_fname.endswith(".epru") and (
                    b'"docType":"SCH_PAGE"' in cand_bytes or b'"docType":"SCH"' in cand_bytes
                )
                if pcb_res_cand.has_embedded_libraries and has_embedded_sch:
                    pcb_cross_entry = cand_pcb
                    break
        if entry is not None:
            pcb_bytes: bytes | None = entry.get("pcb_bytes")
            pcb_filename: str = entry.get("pcb_filename", "")
            sch_files: list[tuple[int, str, bytes]] = list(entry.get("sch_files") or [])
            base_res: ActiveProjectSnapshotResult = entry["snapshot_result"]
        elif pcb_cross_entry is not None:
            cross_bytes: bytes = pcb_cross_entry["snapshot_bytes"]
            cross_filename: str = pcb_cross_entry["snapshot_filename"]
            cross_src_path: str = pcb_cross_entry["snapshot_path"]
            cross_res: ActiveSnapshotResult = pcb_cross_entry["snapshot_result"]
        else:
            return None

    out_path = Path(output_dir)
    out_path.mkdir(parents=True, exist_ok=True)
    if pcb_cross_entry is not None and entry is None:
        dest_pcb = out_path / cross_filename
        src_pcb = Path(cross_src_path)
        if not dest_pcb.is_file() or dest_pcb.resolve() != src_pcb.resolve() or dest_pcb.stat().st_size != len(cross_bytes):
            dest_pcb.write_bytes(cross_bytes)
        elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        return ActiveProjectSnapshotResult(
            session_id=cross_res.session_id,
            window_title=cross_res.window_title,
            project_name=cross_res.project_name,
            pcb_name=cross_res.pcb_name,
            pcb_uuid=cross_res.pcb_uuid,
            snapshot_path=str(dest_pcb),
            pcb_snapshot_path=str(dest_pcb),
            has_embedded_libraries=cross_res.has_embedded_libraries,
            schematic_pages=[],
            boards=[],
            native_drc=copy.deepcopy(cross_res.native_drc),
            cache_hit=True,
            timing_breakdown_ms={
                "session_resolve_ms": round(session_resolve_ms, 2),
                "cache_materialize_ms": elapsed_ms,
                "invoke_ms": 0.0,
                "total_ms": round(session_resolve_ms + elapsed_ms, 2),
            },
        )
    new_pcb_path = ""
    if pcb_bytes is not None and pcb_filename:
        dest_pcb = out_path / pcb_filename
        src_pcb = Path(base_res.pcb_snapshot_path) if base_res.pcb_snapshot_path else None
        if (
            not dest_pcb.is_file()
            or src_pcb is None
            or dest_pcb.resolve() != src_pcb.resolve()
            or dest_pcb.stat().st_size != len(pcb_bytes)
        ):
            dest_pcb.write_bytes(pcb_bytes)
        new_pcb_path = str(dest_pcb)

    new_sch_pages = copy.deepcopy(base_res.schematic_pages)
    for idx_s, fname, fbytes in sch_files:
        dest_sch = out_path / fname
        orig_sch = new_sch_pages[idx_s].get("source_path") if 0 <= idx_s < len(new_sch_pages) else ""
        if (
            not dest_sch.is_file()
            or not orig_sch
            or dest_sch.resolve() != Path(orig_sch).resolve()
            or dest_sch.stat().st_size != len(fbytes)
        ):
            dest_sch.write_bytes(fbytes)
        if 0 <= idx_s < len(new_sch_pages):
            new_sch_pages[idx_s]["source_path"] = str(dest_sch)

    new_snap_path = new_pcb_path or (new_sch_pages[0]["source_path"] if new_sch_pages else base_res.snapshot_path)
    elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 2)
    return ActiveProjectSnapshotResult(
        session_id=base_res.session_id,
        window_title=base_res.window_title,
        project_name=base_res.project_name,
        pcb_name=base_res.pcb_name,
        pcb_uuid=base_res.pcb_uuid,
        snapshot_path=new_snap_path,
        pcb_snapshot_path=new_pcb_path,
        has_embedded_libraries=base_res.has_embedded_libraries,
        schematic_pages=new_sch_pages,
        boards=copy.deepcopy(base_res.boards),
        native_drc=copy.deepcopy(base_res.native_drc),
        cache_hit=True,
        timing_breakdown_ms={
            "session_resolve_ms": round(session_resolve_ms, 2),
            "cache_materialize_ms": elapsed_ms,
            "invoke_ms": 0.0,
            "total_ms": round(session_resolve_ms + elapsed_ms, 2),
        },
    )


def _store_cached_project_snapshot(
    cli: Any,
    session_id: str,
    run_drc: bool,
    *,
    project_uuid: str,
    result: ActiveProjectSnapshotResult,
    pcb_bytes: bytes | None,
    sch_files: list[tuple[int, str, bytes]],
) -> None:
    ckey = (str(session_id), bool(run_drc))
    with _LIVE_SNAPSHOT_CACHE_LOCK:
        _LIVE_PROJECT_SNAPSHOT_CACHE[ckey] = {
            "cli_key": _cli_cache_key(cli),
            "session_id": str(session_id),
            "run_drc": bool(run_drc),
            "project_uuid": str(project_uuid or ""),
            "pcb_uuid": str(result.pcb_uuid or ""),
            "timestamp": time.monotonic(),
            "snapshot_result": copy.deepcopy(result),
            "pcb_filename": Path(result.pcb_snapshot_path).name if result.pcb_snapshot_path else "",
            "pcb_bytes": pcb_bytes,
            "sch_files": list(sch_files),
            "snapshot_path": result.snapshot_path,
        }


def _scan_lceda_executable() -> Path | None:
    """Perform uncached filesystem / PATH / Windows Registry lookup for `lceda-pro`."""
    env_override = os.environ.get("LCEDA_PRO_BIN")
    if env_override and Path(env_override).is_file():
        return Path(env_override)

    for name in ("lceda-pro", "easyeda-pro"):
        found = shutil.which(name)
        if found:
            return Path(found)

    if sys.platform == "win32":
        try:
            import winreg

            reg_roots = [
                (winreg.HKEY_LOCAL_MACHINE, r"SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall"),
                (winreg.HKEY_LOCAL_MACHINE, r"SOFTWARE\WOW6432Node\Microsoft\Windows\CurrentVersion\Uninstall"),
                (winreg.HKEY_CURRENT_USER, r"SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall"),
            ]
            for root, subkey in reg_roots:
                try:
                    with winreg.OpenKey(root, subkey) as k:
                        idx = 0
                        while True:
                            try:
                                name = winreg.EnumKey(k, idx)
                                idx += 1
                            except OSError:
                                break
                            try:
                                with winreg.OpenKey(k, name) as app_key:
                                    disp, _ = winreg.QueryValueEx(app_key, "DisplayName")
                                    if "嘉立创EDA" in str(disp) or "EasyEDA" in str(disp):
                                        loc, _ = winreg.QueryValueEx(app_key, "InstallLocation")
                                        for exe_name in ("lceda-pro.exe", "easyeda-pro.exe"):
                                            cand = Path(str(loc)) / exe_name
                                            if cand.is_file():
                                                return cand
                            except OSError:
                                continue
                except OSError:
                    continue
        except ImportError:
            pass

    return None


def detect_lceda_executable() -> Path | None:
    """Locate lceda-pro or easyeda-pro executable (cached per process by LCEDA_PRO_BIN and PATH)."""
    cache_key = (os.environ.get("LCEDA_PRO_BIN"), os.environ.get("PATH"))
    with _EXE_CACHE_LOCK:
        if cache_key in _EXE_CACHE:
            cached = _EXE_CACHE[cache_key]
            if cached is None or cached.is_file():
                return cached
            _EXE_CACHE.pop(cache_key, None)

    found = _scan_lceda_executable()
    with _EXE_CACHE_LOCK:
        _EXE_CACHE[cache_key] = found
    return found


class _LcedaBridgeMixin:
    """Core process bridge and session lifecycle methods for `LcedaCli`."""

    def __init__(self, executable: str | Path | None = None):
        from . import lceda_cli as _facade
        exe = Path(executable) if executable else _facade.detect_lceda_executable()
        if exe is None or not exe.is_file():
            raise FileNotFoundError(
                "Could not locate lceda-pro / easyeda-pro (v4.1.70+). "
                "Install EasyEDA Pro desktop client or set LCEDA_PRO_BIN."
            )
        self.executable = exe

    def _run_json(self, args: list[str], timeout: int = 45) -> dict[str, Any]:
        proc = subprocess.run(
            [str(self.executable), *args],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout,
        )
        out = proc.stdout.strip()
        if not out:
            raise RuntimeError(
                f"lceda-pro {' '.join(args)} returned empty stdout (rc={proc.returncode}, stderr={proc.stderr.strip()})"
            )
        # Extract last JSON object line in case startup logs precede JSON envelope
        for line in reversed(out.splitlines()):
            s = line.strip()
            if s.startswith("{") and s.endswith("}"):
                return json.loads(s)
        return json.loads(out)

    def doctor(self) -> dict[str, Any]:
        return self._run_json(["doctor"], timeout=20)

    def format_validate(
        self,
        source_file: str | Path,
        lenient: bool = False,
        max_problems: int = 100,
    ) -> FormatValidationResult:
        args = [
            "format",
            "validate",
            "--file",
            str(Path(source_file).resolve()),
            "--max-problems",
            str(max_problems),
        ]
        if lenient:
            args.extend(["--lenient", "true"])
        env = self._run_json(args, timeout=30)
        val = env.get("value") or {}
        summary = val.get("summary") or {}
        return FormatValidationResult(
            ok=bool(env.get("ok")) and bool(val.get("ok")),
            error_count=int(summary.get("error", 0)),
            warning_count=int(summary.get("warning", 0)),
            info_count=int(summary.get("info", 0)),
            by_code=dict(summary.get("byCode") or {}),
            problems=list(val.get("problems") or []),
            raw=env,
        )

    def open_project(self, eprj3_file: str | Path, headless: bool = True) -> str:
        args = ["open", "--path", str(Path(eprj3_file).resolve())]
        if headless:
            args.extend(["--headless", "true"])
        env = self._run_json(args, timeout=60)
        if not env.get("ok"):
            raise RuntimeError(f"Failed to open project: {env}")
        val = env.get("value")
        if isinstance(val, dict):
            sid = val.get("sessionId") or val.get("session") or val.get("id")
        else:
            sid = val
        if not sid:
            raise RuntimeError(f"Could not extract session id from open response: {env}")
        invalidate_session_cache()
        return str(sid)

    def invoke(self, session_id: str, code: str, timeout: int = 45) -> dict[str, Any]:
        is_mutating = any(tok in code for tok in _MUTATING_JS_MARKERS)
        if is_mutating:
            invalidate_live_snapshot_cache(str(session_id))
        try:
            if len(code) > 4000:
                with tempfile.NamedTemporaryFile("w", suffix=".js", encoding="utf-8", delete=False) as f:
                    f.write(code)
                    tmp_path = f.name
                try:
                    return self._run_json(
                        ["invoke", "--session", str(session_id), "--code-file", tmp_path, "--timeout", str(timeout * 1000)],
                        timeout=timeout + 15,
                    )
                finally:
                    try:
                        os.unlink(tmp_path)
                    except OSError:
                        pass
            return self._run_json(
                ["invoke", "--session", str(session_id), "--code", code, "--timeout", str(timeout * 1000)],
                timeout=timeout + 15,
            )
        finally:
            if is_mutating:
                invalidate_live_snapshot_cache(str(session_id))

    def close_session(self, session_id: str, destroy: bool = True) -> dict[str, Any]:
        args = ["session", "close", "--session", str(session_id)]
        if destroy:
            args.extend(["--destroy", "true"])
        try:
            return self._run_json(args, timeout=20)
        finally:
            invalidate_session_cache(str(session_id))
            invalidate_live_snapshot_cache(str(session_id))

    def list_sessions(self) -> list[dict[str, Any]]:
        """List currently running EasyEDA sessions (`lceda-pro session list`)."""
        env = self._run_json(["session", "list"], timeout=15)
        val = env.get("value")
        sessions = list(val) if isinstance(val, list) else []
        with _SESSION_CACHE_LOCK:
            _record_session_titles(sessions)
        return sessions

    def _pick_alive_session(
        self,
        session_id: str | None = None,
        *,
        use_cache: bool = True,
        require_gui: bool = False,
    ) -> dict[str, Any] | None:
        raw_sessions, from_cache = get_cached_sessions(self, force_refresh=not use_cache)
        alive = [s for s in raw_sessions if isinstance(s, dict) and s.get("status") == "alive"]
        if session_id:
            hit = next((s for s in alive if str(s.get("sessionId")) == str(session_id)), None)
            if hit is None and from_cache:
                raw_sessions, _ = get_cached_sessions(self, force_refresh=True)
                alive = [s for s in raw_sessions if isinstance(s, dict) and s.get("status") == "alive"]
                hit = next((s for s in alive if str(s.get("sessionId")) == str(session_id)), None)
            return hit
        gui_user = [s for s in alive if not s.get("headless", False) and s.get("origin") == "user"]
        gui_any = [s for s in alive if not s.get("headless", False)]
        if require_gui:
            return (gui_user or gui_any or [None])[0]
        return (gui_user or gui_any or alive or [None])[0]

    def _invoke_session_fast(
        self,
        session_id: str | None,
        code: str,
        *,
        timeout: int = 45,
        require_gui: bool = False,
    ) -> tuple[str, str, dict[str, Any], float]:
        """Invoke JS skipping `session list` when `session_id` is explicit, or reusing 15s session cache when omitted."""
        t0 = time.perf_counter()
        explicit = bool(session_id is not None and str(session_id).strip())
        if explicit:
            sid = str(session_id).strip()
            title = get_cached_session_title(sid)
            resolve_ms = (time.perf_counter() - t0) * 1000.0
            try:
                res = self.invoke(sid, code, timeout=timeout)
            except Exception as exc:
                if not _is_session_dead_error(exc):
                    raise
                invalidate_session_cache(sid)
                invalidate_live_snapshot_cache(sid)
                alive_list: list[dict[str, Any]] = []
                try:
                    fresh, _ = get_cached_sessions(self, force_refresh=True)
                    alive_list = [s for s in fresh if isinstance(s, dict) and s.get("status") == "alive"]
                except Exception as list_exc:
                    _LOG.debug("session list fallback failed after invoke error: %s", list_exc)
                if not any(str(s.get("sessionId")) == sid for s in alive_list):
                    raise RuntimeError(
                        f"Requested EasyEDA session '{sid}' is not alive. Active sessions: {alive_list}"
                    ) from exc
                raise

            if isinstance(res, dict) and not res.get("ok") and _is_session_dead_error(res):
                invalidate_session_cache(sid)
                invalidate_live_snapshot_cache(sid)
                alive_list = []
                try:
                    fresh, _ = get_cached_sessions(self, force_refresh=True)
                    alive_list = [s for s in fresh if isinstance(s, dict) and s.get("status") == "alive"]
                except Exception as list_exc:
                    _LOG.debug("session list fallback failed after invoke failure: %s", list_exc)
                if not any(str(s.get("sessionId")) == sid for s in alive_list):
                    raise RuntimeError(
                        f"Requested EasyEDA session '{sid}' is not alive. Active sessions: {alive_list}"
                    )
            return sid, title, res, resolve_ms

        raw_sessions, from_cache = get_cached_sessions(self, force_refresh=False)
        alive = [s for s in raw_sessions if isinstance(s, dict) and s.get("status") == "alive"]
        gui_user = [s for s in alive if not s.get("headless", False) and s.get("origin") == "user"]
        gui_any = [s for s in alive if not s.get("headless", False)]
        chosen = (gui_user or gui_any or ([None] if require_gui else (alive or [None])))[0]
        if chosen is None and from_cache:
            raw_sessions, from_cache = get_cached_sessions(self, force_refresh=True)
            alive = [s for s in raw_sessions if isinstance(s, dict) and s.get("status") == "alive"]
            gui_user = [s for s in alive if not s.get("headless", False) and s.get("origin") == "user"]
            gui_any = [s for s in alive if not s.get("headless", False)]
            chosen = (gui_user or gui_any or ([None] if require_gui else (alive or [None])))[0]
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA (V4.1.70+) 中打开目标工程窗口。"
            )

        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or chosen.get("windowTitle") or "")
        resolve_ms = (time.perf_counter() - t0) * 1000.0
        try:
            res = self.invoke(sid, code, timeout=timeout)
        except Exception as exc:
            if not (from_cache and _is_session_dead_error(exc)):
                raise
            invalidate_session_cache(sid)
            invalidate_live_snapshot_cache(sid)
            chosen2 = self._pick_alive_session(None, use_cache=False, require_gui=require_gui)
            if chosen2 is None:
                raise RuntimeError(
                    "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA (V4.1.70+) 中打开目标工程窗口。"
                ) from exc
            sid2 = str(chosen2["sessionId"])
            if sid2 == sid:
                raise
            title2 = str(chosen2.get("title") or chosen2.get("windowTitle") or "")
            res2 = self.invoke(sid2, code, timeout=timeout)
            return sid2, title2, res2, (time.perf_counter() - t0) * 1000.0

        if isinstance(res, dict) and not res.get("ok") and from_cache and _is_session_dead_error(res):
            invalidate_session_cache(sid)
            invalidate_live_snapshot_cache(sid)
            chosen2 = self._pick_alive_session(None, use_cache=False, require_gui=require_gui)
            if chosen2 is not None and str(chosen2["sessionId"]) != sid:
                sid2 = str(chosen2["sessionId"])
                title2 = str(chosen2.get("title") or chosen2.get("windowTitle") or "")
                res2 = self.invoke(sid2, code, timeout=timeout)
                return sid2, title2, res2, (time.perf_counter() - t0) * 1000.0
        return sid, title, res, resolve_ms
