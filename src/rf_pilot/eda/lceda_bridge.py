"""EasyEDA Pro (lceda-pro v4.1.70+) CLI bridge, session lifecycle & result models.

Split out of `eda/lceda_cli.py` to keep process management, executable discovery,
and result dataclasses isolated from DRC/ERC, LCSC search, and live canvas syncing.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any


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

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        if isinstance(d.get("native_drc"), dict):
            d["native_drc"].pop("raw", None)
        return d


def _merge_epru_libs_with_live_pcb(epru_text: str, live_pcb_source: str) -> str:
    """Keep SYMBOL/FOOTPRINT/DEVICE blocks from .epru and replace PCB block with live in-memory buffer."""
    if not live_pcb_source.strip():
        return epru_text
    kept: list[str] = []
    keep_block = True
    for raw_line in epru_text.splitlines():
        s = raw_line.strip()
        if s.startswith('{"type":"DOCHEAD"}') or '"type":"DOCHEAD"' in s[:40]:
            sep = s.find("||")
            doc_type = ""
            if sep != -1:
                inner_s = s[sep + 2 :].rstrip("|").strip()
                try:
                    doc_type = str(json.loads(inner_s).get("docType", ""))
                except json.JSONDecodeError:
                    doc_type = ""
            keep_block = doc_type in ("SYMBOL", "FOOTPRINT", "DEVICE", "SCH_PAGE", "SCHEMATIC")
        if keep_block:
            kept.append(raw_line)
    kept.append(live_pcb_source.rstrip("\n"))
    return "\n".join(kept) + "\n"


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


def detect_lceda_executable() -> Path | None:
    """Locate lceda-pro or easyeda-pro executable without hardcoding user paths."""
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
        return str(sid)

    def invoke(self, session_id: str, code: str, timeout: int = 45) -> dict[str, Any]:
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

    def close_session(self, session_id: str, destroy: bool = True) -> dict[str, Any]:
        args = ["session", "close", "--session", str(session_id)]
        if destroy:
            args.extend(["--destroy", "true"])
        return self._run_json(args, timeout=20)

    def list_sessions(self) -> list[dict[str, Any]]:
        """List currently running EasyEDA sessions (`lceda-pro session list`)."""
        env = self._run_json(["session", "list"], timeout=15)
        val = env.get("value")
        return list(val) if isinstance(val, list) else []

    def _pick_alive_session(self, session_id: str | None = None) -> dict[str, Any] | None:
        sessions = [s for s in self.list_sessions() if s.get("status") == "alive"]
        if session_id:
            return next((s for s in sessions if str(s.get("sessionId")) == str(session_id)), None)
        gui_user = [s for s in sessions if not s.get("headless", False) and s.get("origin") == "user"]
        gui_any = [s for s in sessions if not s.get("headless", False)]
        return (gui_user or gui_any or sessions or [None])[0]
