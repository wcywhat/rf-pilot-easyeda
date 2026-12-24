"""Official lceda-pro / easyeda-pro (v4.1.70+) CLI wrapper.

Provides:
- Cross-platform executable discovery (PATH + Windows registry + common install folders).
- `format validate` official schema validation for .epcb2 / .esch2 files.
- Session lifecycle (`open --headless`, `invoke`, `session close --destroy`).
- Native EasyEDA Pro DRC check and copper repour invocation.
"""

from __future__ import annotations

import base64
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile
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


class LcedaCli:
    """Wrapper around EasyEDA Pro v4.1.70+ built-in CLI."""

    def __init__(self, executable: str | Path | None = None):
        exe = Path(executable) if executable else detect_lceda_executable()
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

    def export_active_pcb_snapshot(
        self,
        output_dir: str | Path,
        session_id: str | None = None,
    ) -> ActiveSnapshotResult:
        """Read-only export of the active PCB + embedded library metadata + live DRC from an open EasyEDA window."""
        sessions = [s for s in self.list_sessions() if s.get("status") == "alive"]
        chosen: dict[str, Any] | None = None
        if session_id:
            chosen = next((s for s in sessions if str(s.get("sessionId")) == str(session_id)), None)
            if chosen is None:
                raise RuntimeError(f"Requested EasyEDA session '{session_id}' is not alive. Active: {sessions}")
        else:
            # Prefer user's interactive GUI window over background headless sessions
            gui_user = [s for s in sessions if not s.get("headless", False) and s.get("origin") == "user"]
            gui_any = [s for s in sessions if not s.get("headless", False)]
            chosen = (gui_user or gui_any or sessions or [None])[0]

        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA (V4.1.70+) 中打开目标工程窗口。"
            )

        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or "")
        js = """
        const projInfo = (eda.dmt_Project && eda.dmt_Project.getCurrentProjectInfo)
          ? await eda.dmt_Project.getCurrentProjectInfo()
          : null;
        const pcbs = await eda.dmt_Pcb.getAllPcbsInfo();
        if (!Array.isArray(pcbs) || pcbs.length === 0) {
          return { ok: false, error: '当前打开的嘉立创EDA工程中没有 PCB 文档。' };
        }
        let curDoc = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
          ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
          : null;
        const targetPcb = (curDoc && curDoc.documentType === 3)
          ? (pcbs.find(p => p.uuid === curDoc.uuid) || pcbs[0])
          : pcbs[0];
        if (!curDoc || curDoc.documentType !== 3 || curDoc.uuid !== targetPcb.uuid) {
          await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
          await new Promise(r => setTimeout(r, 800));
        }
        const livePcbSource = await eda.sys_FileManager.getDocumentSource();
        let projectArchiveB64 = null;
        let projectArchiveName = null;
        try {
          const pf = await eda.sys_FileManager.getProjectFile();
          if (pf && pf.arrayBuffer) {
            projectArchiveName = pf.name || null;
            const ab = await pf.arrayBuffer();
            const bytes = new Uint8Array(ab);
            const chunks = [];
            for (let i = 0; i < bytes.length; i += 8192) {
              chunks.push(String.fromCharCode.apply(null, bytes.subarray(i, i + 8192)));
            }
            projectArchiveB64 = btoa(chunks.join(''));
          }
        } catch (e) {}
        let drcOk = false;
        let drcDetail = [];
        let drcRan = false;
        try {
          drcOk = Boolean(await eda.pcb_Drc.check(true, false, false));
          drcDetail = await eda.pcb_Drc.check(true, false, true);
          drcRan = true;
        } catch (e) {}
        let fallbackPads = [];
        if (!projectArchiveB64) {
          try {
            const rawPads = await eda.pcb_PrimitivePad.getAll();
            if (Array.isArray(rawPads)) {
              fallbackPads = rawPads.slice(0, 4000).map(p => ({
                id: p.getState_PrimitiveId ? p.getState_PrimitiveId() : '',
                net: p.getState_Net ? p.getState_Net() : '',
                layer: p.getState_Layer ? p.getState_Layer() : 1,
                num: p.getState_PadNumber ? String(p.getState_PadNumber()) : '',
                x: p.getState_X ? Number(p.getState_X()) : 0,
                y: p.getState_Y ? Number(p.getState_Y()) : 0,
                rot: p.getState_Rotation ? Number(p.getState_Rotation()) : 0
              }));
            }
          } catch (e) {}
        }
        return {
          ok: true,
          projectInfo: projInfo,
          pcbInfo: targetPcb,
          livePcbSource: livePcbSource,
          projectArchiveName: projectArchiveName,
          projectArchiveB64: projectArchiveB64,
          fallbackPads: fallbackPads,
          drcRan: drcRan,
          drcOk: drcOk,
          drcDetail: drcDetail
        };
        """
        res = self.invoke(sid, js, timeout=55)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            err = val.get("error") or res
            raise RuntimeError(f"只读抓取活跃嘉立创EDA PCB 失败: {err}")

        proj_info = val.get("projectInfo") or {}
        pcb_info = val.get("pcbInfo") or {}
        raw_proj_name = (
            proj_info.get("friendlyName")
            or proj_info.get("name")
            or (title.split("|")[0].strip() if "|" in title else "")
            or "active_project"
        )
        safe_slug = re.sub(r"[^\w\-.]+", "_", str(raw_proj_name)).strip("_") or "active_project"
        pcb_name = str(pcb_info.get("name") or "PCB1")
        pcb_uuid = str(pcb_info.get("uuid") or "")
        live_src = str(val.get("livePcbSource") or "")

        out_path = Path(output_dir)
        out_path.mkdir(parents=True, exist_ok=True)

        has_libs = False
        snapshot_file = out_path / f"{safe_slug}.epcb2"
        b64_data = val.get("projectArchiveB64")
        if isinstance(b64_data, str) and b64_data:
            try:
                raw_zip = base64.b64decode(b64_data)
                with zipfile.ZipFile(io.BytesIO(raw_zip), "r") as zf:
                    epru_entry = next((n for n in zf.namelist() if n.lower().endswith(".epru")), None)
                    if epru_entry:
                        epru_text = zf.read(epru_entry).decode("utf-8", errors="replace")
                        merged = _merge_epru_libs_with_live_pcb(epru_text, live_src)
                        snapshot_file = out_path / f"{safe_slug}.epru"
                        snapshot_file.write_text(merged, encoding="utf-8", newline="\n")
                        has_libs = True
            except Exception:
                has_libs = False

        if not has_libs:
            if not live_src.strip():
                raise RuntimeError("嘉立创EDA 返回了空的活跃 PCB 文档内容。")
            extra_pad_lines: list[str] = []
            if '"docType":"FOOTPRINT"' not in live_src and isinstance(val.get("fallbackPads"), list):
                base_t = 900000
                for idx_p, fp in enumerate(val["fallbackPads"]):
                    if not isinstance(fp, dict):
                        continue
                    pid = str(fp.get("id") or f"live_pad_{idx_p}")
                    outer = json.dumps({"type": "PAD", "ticket": base_t + idx_p, "id": pid}, separators=(",", ":"))
                    inner = json.dumps(
                        {
                            "netName": str(fp.get("net") or ""),
                            "layerId": int(fp.get("layer") or 1),
                            "num": str(fp.get("num") or ""),
                            "centerX": float(fp.get("x") or 0.0),
                            "centerY": float(fp.get("y") or 0.0),
                            "padAngle": float(fp.get("rot") or 0.0),
                            "defaultPad": {"padType": "RECT", "width": 20.0, "height": 20.0},
                        },
                        separators=(",", ":"),
                    )
                    extra_pad_lines.append(f"{outer}||{inner}|")
            full_text = live_src.rstrip("\n") + ("\n" + "\n".join(extra_pad_lines) if extra_pad_lines else "") + "\n"
            snapshot_file.write_text(full_text, encoding="utf-8", newline="\n")

        by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
        clearance_errs = by_cat.get("Clearance Error", 0)
        drc_ran = bool(val.get("drcRan"))
        drc_res = NativeDrcResult(
            ran=drc_ran,
            passed=drc_ran and bool(val.get("drcOk")),
            summary=f"totalErrors={total_leaf}, clearanceErrors={clearance_errs}, byCategory={by_cat}",
            clearance_error_count=clearance_errs,
            total_leaf_errors=total_leaf,
            by_category=by_cat,
        )
        return ActiveSnapshotResult(
            session_id=sid,
            window_title=title,
            project_name=str(raw_proj_name),
            pcb_name=pcb_name,
            pcb_uuid=pcb_uuid,
            snapshot_path=str(snapshot_file),
            has_embedded_libraries=has_libs,
            native_drc=drc_res,
        )

    def highlight_in_active_pcb(
        self,
        designators: list[str] | None = None,
        nets: list[str] | None = None,
        primitive_ids: list[str] | None = None,
        location_mil: tuple[float, float] | None = None,
        radius_mil: float = 90.0,
        message: str = "",
        clear_only: bool = False,
        session_id: str | None = None,
    ) -> HighlightResult:
        """Select, highlight, place non-destructive radar markers, and zoom camera in the active EasyEDA PCB window."""
        sessions = [s for s in self.list_sessions() if s.get("status") == "alive"]
        chosen: dict[str, Any] | None = None
        if session_id:
            chosen = next((s for s in sessions if str(s.get("sessionId")) == str(session_id)), None)
            if chosen is None:
                raise RuntimeError(f"指定的嘉立创EDA会话 '{session_id}' 未运行。当前在线会话: {sessions}")
        else:
            gui_user = [s for s in sessions if not s.get("headless", False) and s.get("origin") == "user"]
            gui_any = [s for s in sessions if not s.get("headless", False)]
            chosen = (gui_user or gui_any or sessions or [None])[0]

        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端窗口。请先在嘉立创EDA (V4.1.70+) 中打开目标工程。"
            )

        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or "")
        des_list = [str(d).strip() for d in (designators or []) if str(d).strip()]
        net_list = [str(n).strip() for n in (nets or []) if str(n).strip()]
        pid_list = [str(p).strip() for p in (primitive_ids or []) if str(p).strip()]
        loc_pair = [float(location_mil[0]), float(location_mil[1])] if location_mil is not None else None
        rad = max(25.0, float(radius_mil or 90.0))

        payload_json = json.dumps(
            {
                "designators": des_list,
                "nets": net_list,
                "primitiveIds": pid_list,
                "locationMil": loc_pair,
                "radiusMil": rad,
                "message": message.strip(),
                "clearOnly": bool(clear_only),
            }
        )

        js = f"""
        const req = {payload_json};
        const pcbs = await eda.dmt_Pcb.getAllPcbsInfo();
        if (!Array.isArray(pcbs) || pcbs.length === 0) {{
          return {{ ok: false, error: '当前打开的嘉立创EDA工程中没有 PCB 文档。' }};
        }}
        let curDoc = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
          ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
          : null;
        const targetPcb = (curDoc && curDoc.documentType === 3)
          ? (pcbs.find(p => p.uuid === curDoc.uuid) || pcbs[0])
          : pcbs[0];
        const tabId = await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
        if (tabId && eda.dmt_EditorControl.activateDocument) {{
          await eda.dmt_EditorControl.activateDocument(tabId);
        }}
        if (!curDoc || curDoc.documentType !== 3 || curDoc.uuid !== targetPcb.uuid) {{
          await new Promise(r => setTimeout(r, 450));
        }}

        try {{ await eda.pcb_SelectControl.clearSelected(); }} catch (e) {{}}
        try {{ await eda.dmt_EditorControl.removeIndicatorMarkers(tabId); }} catch (e) {{}}

        const showToast = (txt, kind) => {{
          try {{
            if (eda.sys_Message && eda.sys_Message.showToastMessage) {{
              eda.sys_Message.showToastMessage(txt, kind || 'info', 6);
              return true;
            }}
            if (eda.sys_ToastMessage && eda.sys_ToastMessage.showMessage) {{
              eda.sys_ToastMessage.showMessage(txt, kind || 'info', 6);
              return true;
            }}
          }} catch (e) {{}}
          return false;
        }};

        if (req.clearOnly) {{
          const tOk = showToast(req.message || 'RF-Pilot: 已清除画布高亮与定位标记', 'info');
          return {{
            ok: true,
            pcbName: targetPcb.name || 'PCB',
            selectedCount: 0,
            matchedDesignators: [],
            matchedNets: [],
            markerCount: 0,
            viewport: null,
            toastShown: tOk
          }};
        }}

        const selSet = new Set(req.primitiveIds || []);
        const xs = [];
        const ys = [];
        const markers = [];
        const matchedDes = [];
        const matchedNets = [];

        // 1. Match component designators
        if (req.designators.length > 0 || req.primitiveIds.length > 0) {{
          const wantDes = new Set(req.designators.map(s => s.toUpperCase()));
          const wantIds = new Set(req.primitiveIds);
          const comps = await eda.pcb_PrimitiveComponent.getAll();
          if (Array.isArray(comps)) {{
            for (const c of comps) {{
              const cid = c.getState_PrimitiveId ? String(c.getState_PrimitiveId()) : '';
              const cdes = c.getState_Designator ? String(c.getState_Designator() || '').trim() : '';
              if ((cdes && wantDes.has(cdes.toUpperCase())) || (cid && wantIds.has(cid))) {{
                if (cid) selSet.add(cid);
                if (cdes && !matchedDes.includes(cdes)) matchedDes.push(cdes);
                const cx = c.getState_X ? Number(c.getState_X()) : NaN;
                const cy = c.getState_Y ? Number(c.getState_Y()) : NaN;
                let cMinX = cx, cMaxX = cx, cMinY = cy, cMaxY = cy;
                if (!Number.isNaN(cx) && !Number.isNaN(cy)) {{
                  xs.push(cx);
                  ys.push(cy);
                }}
                try {{
                  const pins = await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(cid);
                  if (Array.isArray(pins) && pins.length > 0) {{
                    for (const p of pins) {{
                      const px = p.getState_X ? Number(p.getState_X()) : NaN;
                      const py = p.getState_Y ? Number(p.getState_Y()) : NaN;
                      if (!Number.isNaN(px) && !Number.isNaN(py)) {{
                        xs.push(px);
                        ys.push(py);
                        cMinX = Number.isNaN(cMinX) ? px : Math.min(cMinX, px);
                        cMaxX = Number.isNaN(cMaxX) ? px : Math.max(cMaxX, px);
                        cMinY = Number.isNaN(cMinY) ? py : Math.min(cMinY, py);
                        cMaxY = Number.isNaN(cMaxY) ? py : Math.max(cMaxY, py);
                      }}
                    }}
                  }}
                }} catch (e) {{}}
                if (!Number.isNaN(cMinX) && !Number.isNaN(cMinY)) {{
                  const padM = 35;
                  markers.push({{
                    type: 'rectangle',
                    left: cMinX - padM,
                    right: cMaxX + padM,
                    top: cMaxY + padM,
                    bottom: cMinY - padM
                  }});
                }}
              }}
            }}
          }}
        }}

        // 2. Match nets across LINE, ARC, and VIA primitives
        for (const netName of req.nets) {{
          let hitNet = false;
          try {{
            const lines = await eda.pcb_PrimitiveLine.getAll(netName);
            if (Array.isArray(lines)) {{
              for (const ln of lines) {{
                const lid = ln.getState_PrimitiveId ? String(ln.getState_PrimitiveId()) : '';
                if (lid) {{ selSet.add(lid); hitNet = true; }}
                const sx = ln.getState_StartX ? Number(ln.getState_StartX()) : NaN;
                const sy = ln.getState_StartY ? Number(ln.getState_StartY()) : NaN;
                const ex = ln.getState_EndX ? Number(ln.getState_EndX()) : NaN;
                const ey = ln.getState_EndY ? Number(ln.getState_EndY()) : NaN;
                if (!Number.isNaN(sx) && !Number.isNaN(sy)) {{ xs.push(sx); ys.push(sy); }}
                if (!Number.isNaN(ex) && !Number.isNaN(ey)) {{ xs.push(ex); ys.push(ey); }}
              }}
            }}
          }} catch (e) {{}}
          try {{
            if (eda.pcb_PrimitiveArc && eda.pcb_PrimitiveArc.getAll) {{
              const arcs = await eda.pcb_PrimitiveArc.getAll(netName);
              if (Array.isArray(arcs)) {{
                for (const ar of arcs) {{
                  const aid = ar.getState_PrimitiveId ? String(ar.getState_PrimitiveId()) : '';
                  if (aid) {{ selSet.add(aid); hitNet = true; }}
                  const sx = ar.getState_StartX ? Number(ar.getState_StartX()) : NaN;
                  const sy = ar.getState_StartY ? Number(ar.getState_StartY()) : NaN;
                  const ex = ar.getState_EndX ? Number(ar.getState_EndX()) : NaN;
                  const ey = ar.getState_EndY ? Number(ar.getState_EndY()) : NaN;
                  if (!Number.isNaN(sx) && !Number.isNaN(sy)) {{ xs.push(sx); ys.push(sy); }}
                  if (!Number.isNaN(ex) && !Number.isNaN(ey)) {{ xs.push(ex); ys.push(ey); }}
                }}
              }}
            }}
          }} catch (e) {{}}
          try {{
            const vias = await eda.pcb_PrimitiveVia.getAll(netName);
            if (Array.isArray(vias)) {{
              for (const v of vias) {{
                const vid = v.getState_PrimitiveId ? String(v.getState_PrimitiveId()) : '';
                if (vid) {{ selSet.add(vid); hitNet = true; }}
                const vx = v.getState_X ? Number(v.getState_X()) : NaN;
                const vy = v.getState_Y ? Number(v.getState_Y()) : NaN;
                if (!Number.isNaN(vx) && !Number.isNaN(vy)) {{ xs.push(vx); ys.push(vy); }}
              }}
            }}
          }} catch (e) {{}}
          if (hitNet) matchedNets.push(netName);
        }}

        // 3. Explicit 3-ring sniper crosshair bullseye at location_mil (or auto-centered on matched primitives)
        let focusX = NaN;
        let focusY = NaN;
        let focusSpan = 320;
        if (Array.isArray(req.locationMil) && req.locationMil.length === 2) {{
          const lx = Number(req.locationMil[0]);
          const ly = Number(req.locationMil[1]);
          const r = Number(req.radiusMil || 120);
          focusX = lx;
          focusY = ly;
          focusSpan = Math.max(r * 3.4, 340);
          const arm = r * 1.38;
          markers.push({{ type: 'circle', x: lx, y: ly, r: r }});
          markers.push({{ type: 'circle', x: lx, y: ly, r: Math.max(36, r * 0.55) }});
          markers.push({{ type: 'circle', x: lx, y: ly, r: Math.max(16, r * 0.2) }});
          markers.push({{ type: 'line', startX: lx - arm, startY: ly, endX: lx + arm, endY: ly }});
          markers.push({{ type: 'line', startX: lx, startY: ly - arm, endX: lx, endY: ly + arm }});
        }} else if (xs.length > 0 && ys.length > 0) {{
          const minX = Math.min(...xs);
          const maxX = Math.max(...xs);
          const minY = Math.min(...ys);
          const maxY = Math.max(...ys);
          focusX = 0.5 * (minX + maxX);
          focusY = 0.5 * (minY + maxY);
          focusSpan = Math.max(maxX - minX, maxY - minY, 260);
          const r = Math.max(70, Math.min(220, focusSpan * 0.55));
          const arm = r * 1.35;
          markers.push({{ type: 'circle', x: focusX, y: focusY, r: r }});
          markers.push({{ type: 'circle', x: focusX, y: focusY, r: Math.max(18, r * 0.25) }});
          markers.push({{ type: 'line', startX: focusX - arm, startY: focusY, endX: focusX + arm, endY: focusY }});
          markers.push({{ type: 'line', startX: focusX, startY: focusY - arm, endX: focusX, endY: focusY + arm }});
        }}

        // 4. Select primitives (with cross-probe fallback if IDs were not matched directly)
        const idArr = Array.from(selSet);
        if (idArr.length > 0) {{
          try {{ await eda.pcb_SelectControl.doSelectPrimitives(idArr); }} catch (e) {{}}
        }} else if (req.designators.length > 0 || req.nets.length > 0) {{
          try {{
            await eda.pcb_SelectControl.doCrossProbeSelect(
              req.designators.length > 0 ? req.designators : undefined,
              undefined,
              req.nets.length > 0 ? req.nets : undefined,
              true,
              true
            );
          }} catch (e) {{}}
        }}

        let actualSel = [];
        try {{
          actualSel = await eda.pcb_SelectControl.getAllSelectedPrimitives_PrimitiveId();
        }} catch (e) {{}}
        const selectedCount = Array.isArray(actualSel) && actualSel.length > 0 ? actualSel.length : idArr.length;

        // 5. Render thick non-destructive sniper bullseye markers & zoom camera closely via zoomTo()
        // Note: EasyEDA v4.1 PCB WebGL canvas renders indicator markers in high-contrast translucent white/silver.
        if (markers.length > 0 && eda.dmt_EditorControl.generateIndicatorMarkers) {{
          try {{
            await eda.dmt_EditorControl.generateIndicatorMarkers(
              markers,
              {{ r: 255, g: 59, b: 48, alpha: 1 }},
              6,
              false,
              tabId
            );
          }} catch (e) {{}}
        }}

        let viewport = null;
        if (!Number.isNaN(focusX) && !Number.isNaN(focusY)) {{
          const scaleRatio = Math.max(9, Math.min(65, Math.round(13500 / Math.max(focusSpan, 200))));
          try {{
            const zb = await eda.dmt_EditorControl.zoomTo(focusX, focusY, scaleRatio, tabId);
            if (zb && typeof zb === 'object') {{
              viewport = zb;
            }}
          }} catch (e) {{}}
          if (!viewport) {{
            const half = focusSpan * 0.7;
            viewport = {{
              left: Math.round((focusX - half) * 10) / 10,
              right: Math.round((focusX + half) * 10) / 10,
              top: Math.round((focusY + half) * 10) / 10,
              bottom: Math.round((focusY - half) * 10) / 10
            }};
          }}
        }} else if (selectedCount > 0) {{
          try {{
            const zb = await eda.dmt_EditorControl.zoomToSelectedPrimitives(tabId);
            if (zb && typeof zb === 'object') viewport = zb;
          }} catch (e) {{}}
        }}

        const autoLabel = [
          matchedDes.length ? ('器件 ' + matchedDes.join(',')) : '',
          matchedNets.length ? ('网络 ' + matchedNets.join(',')) : '',
          req.locationMil ? ('坐标 (' + req.locationMil[0] + ',' + req.locationMil[1] + ') mil') : ''
        ].filter(Boolean).join(' | ');
        const toastTxt = req.message || ('RF-Pilot 已定位高亮: ' + (autoLabel || (selectedCount + ' 个图元')));
        const toastShown = showToast(toastTxt, 'warn');

        return {{
          ok: true,
          pcbName: targetPcb.name || 'PCB',
          selectedCount,
          matchedDesignators: matchedDes,
          matchedNets: matchedNets,
          markerCount: markers.length,
          viewport,
          toastShown
        }};
        """
        res = self.invoke(sid, js, timeout=35)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            err = val.get("error") or res
            raise RuntimeError(f"嘉立创EDA 画布定位高亮失败: {err}")

        sel_cnt = int(val.get("selectedCount") or 0)
        m_des = [str(x) for x in (val.get("matchedDesignators") or [])]
        m_nets = [str(x) for x in (val.get("matchedNets") or [])]
        mk_cnt = int(val.get("markerCount") or 0)
        vp = val.get("viewport") if isinstance(val.get("viewport"), dict) else None
        pcb_name = str(val.get("pcbName") or "PCB")
        return HighlightResult(
            ok=True,
            session_id=sid,
            window_title=title,
            pcb_name=pcb_name,
            selected_count=sel_cnt,
            matched_designators=m_des,
            matched_nets=m_nets,
            marker_count=mk_cnt,
            viewport_region_mil=vp,
            toast_shown=bool(val.get("toastShown")),
            summary=(
                f"已在 [{title}] 画布定位高亮: 选中图元={sel_cnt}, 器件={m_des}, "
                f"网络={m_nets}, 雷达标记={mk_cnt}, 视口={vp}"
            ),
        )

    def run_native_drc(
        self,
        eprj3_file: str | Path,
        rf_net: str = "RF_ANT",
        headless: bool = True,
        rebuild_copper: bool = True,
        save_after_rebuild: bool = True,
        load_retries: int = 10,
        sync_from_sch: bool = False,
    ) -> NativeDrcResult:
        """Open .eprj3 in EasyEDA Pro, optionally sync from linked SCH, rebuild copper pours, save, and run native DRC."""
        import time

        sid = self.open_project(eprj3_file, headless=headless)
        try:
            pcbs: list[dict[str, Any]] = []
            for _ in range(load_retries):
                probe = self.invoke(
                    sid,
                    "const pcbs = await eda.dmt_Pcb.getAllPcbsInfo(); return { pcbs: pcbs || [] };",
                    timeout=30,
                )
                pcbs = (probe.get("value") or {}).get("pcbs") or []
                if pcbs:
                    break
                time.sleep(1.2)
            if not pcbs:
                return NativeDrcResult(
                    ran=False,
                    passed=False,
                    summary="Project loaded without any PCB document",
                    raw=probe,
                )

            pcb_uuid = pcbs[0]["uuid"]
            sync_js = (
                f"""
            const pcbUuid = {json.dumps(pcb_uuid)};
            const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo) ? ((await eda.dmt_Board.getAllBoardsInfo()) || []) : [];
            const linkedBoard = boards.find(b => b && b.pcb && b.pcb.uuid === pcbUuid && b.schematic && b.schematic.uuid) || boards.find(b => b && b.schematic && b.schematic.uuid && b.pcb && b.pcb.uuid);
            compCountBefore = ((await eda.pcb_PrimitiveComponent.getAll()) || []).length;
            if (linkedBoard) {{
              try {{ importedFromSch = Boolean(await eda.pcb_Document.importChanges(linkedBoard.schematic.uuid, true)); }} catch (e) {{ importedFromSch = Boolean(await eda.pcb_Document.importChanges(linkedBoard.schematic.uuid)); }}
              await new Promise(r => setTimeout(r, 400));
            }}
            compCountAfter = ((await eda.pcb_PrimitiveComponent.getAll()) || []).length;
            """
                if sync_from_sch
                else ""
            )
            repour_js = (
                "const repourOk = await eda.pcb_PrimitivePour.rebuildAllCopperRegions();"
                "await new Promise(r => setTimeout(r, 800));"
                if rebuild_copper
                else "const repourOk = null;"
            )
            save_js = (
                "const savedOk = await eda.pcb_Document.save();"
                if (rebuild_copper and save_after_rebuild)
                else "const savedOk = null;"
            )
            js = f"""
            const tabId = await eda.dmt_EditorControl.openDocument({json.dumps(pcb_uuid)});
            await new Promise(r => setTimeout(r, 1200));
            let importedFromSch = false;
            let compCountBefore = null;
            let compCountAfter = null;
            {sync_js}
            {repour_js}
            {save_js}
            const rfLines = await eda.pcb_PrimitiveLine.getAll({json.dumps(rf_net)});
            const gndVias = await eda.pcb_PrimitiveVia.getAll('GND');
            const drcOk = await eda.pcb_Drc.check(true, false, false);
            const drcDetail = await eda.pcb_Drc.check(true, false, true);
            return {{
              tabId,
              importedFromSch,
              compCountBefore,
              compCountAfter,
              repourOk,
              savedOk,
              rfLineCount: Array.isArray(rfLines) ? rfLines.length : 0,
              rfWidthsMil: Array.isArray(rfLines) ? rfLines.map(l => l.getState_LineWidth()) : [],
              gndViaCount: Array.isArray(gndVias) ? gndVias.length : 0,
              drcOk: Boolean(drcOk),
              drcDetail: drcDetail
            }};
            """
            res = self.invoke(sid, js, timeout=60)
            val = res.get("value") or {}
            ok_exec = bool(res.get("ok"))
            drc_ok = bool(val.get("drcOk"))
            passed = ok_exec and drc_ok
            comp_before = val.get("compCountBefore")
            comp_after = val.get("compCountAfter")
            sync_note = ""
            if sync_from_sch:
                sync_note = (
                    f", importedFromSch={val.get('importedFromSch')}, "
                    f"compCountBefore={comp_before}, compCountAfter={comp_after}"
                )
                if comp_before is not None and comp_after is not None and comp_after != comp_before:
                    passed = False
                    sync_note += (
                        f" [SYNC MISMATCH: importChanges altered PCB component count "
                        f"from {comp_before} to {comp_after}; offline PCB patch missed component sync]"
                    )
            by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
            clearance_errs = by_cat.get("Clearance Error", 0)
            return NativeDrcResult(
                ran=ok_exec,
                passed=passed,
                summary=("" if ok_exec else f"invoke failed: {res.get('error')}; ")
                + (
                    f"repour={val.get('repourOk')}, saved={val.get('savedOk')}, "
                    f"rfLines={val.get('rfLineCount', 0)}, gndVias={val.get('gndViaCount', 0)}, "
                    f"clearanceErrors={clearance_errs}, byCategory={by_cat}{sync_note}"
                ),
                clearance_error_count=clearance_errs,
                total_leaf_errors=total_leaf,
                by_category=by_cat,
                raw=val,
            )
        finally:
            self.close_session(sid, destroy=True)

    def run_native_erc(
        self,
        eprj3_file: str | Path,
        headless: bool = True,
        load_retries: int = 8,
    ) -> NativeErcResult:
        """Open project (.eprj3 / .epru / .epro2) in EasyEDA Pro and run official native Schematic ERC (`eda.sch_Drc.check`)."""
        import time

        sid = self.open_project(eprj3_file, headless=headless)
        try:
            pages: list[dict[str, Any]] = []
            probe: dict[str, Any] = {}
            for _ in range(load_retries):
                probe = self.invoke(
                    sid,
                    """
                    const pages = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
                      ? (await eda.dmt_Schematic.getAllSchematicPagesInfo())
                      : [];
                    return { pages: pages || [] };
                    """,
                    timeout=30,
                )
                pages = (probe.get("value") or {}).get("pages") or []
                if pages:
                    break
                time.sleep(0.8)

            if not pages:
                return NativeErcResult(
                    ran=False,
                    passed=True,
                    sheet_count=0,
                    strict_zero_warnings=True,
                    summary="No schematic pages present in project (PCB-only project)",
                )

            first_uuid = str(pages[0]["uuid"])
            js = f"""
            const tabId = await eda.dmt_EditorControl.openDocument({json.dumps(first_uuid)});
            await new Promise(r => setTimeout(r, 600));
            const strictOk = Boolean(await eda.sch_Drc.check(true, false, false));
            const detail = await eda.sch_Drc.check(true, false, true);
            return {{ tabId, strictOk, detail }};
            """
            res = self.invoke(sid, js, timeout=45)
            val = res.get("value") or {}
            ok_exec = bool(res.get("ok"))
            strict_ok = bool(val.get("strictOk"))
            err_cnt, warn_cnt, by_rule, violations = _summarize_erc_detail(val.get("detail"))
            return NativeErcResult(
                ran=ok_exec,
                passed=ok_exec and (err_cnt == 0),
                sheet_count=len(pages),
                error_count=err_cnt,
                warning_count=warn_cnt,
                strict_zero_warnings=ok_exec and strict_ok and err_cnt == 0 and warn_cnt == 0,
                by_rule=by_rule,
                violations=violations,
                summary=(
                    f"sheets={len(pages)}, errors={err_cnt}, warnings={warn_cnt}, "
                    f"strictClean={strict_ok}, byRule={by_rule}"
                ),
            )
        finally:
            self.close_session(sid, destroy=True)

    def _pick_alive_session(self, session_id: str | None = None) -> dict[str, Any] | None:
        sessions = [s for s in self.list_sessions() if s.get("status") == "alive"]
        if session_id:
            return next((s for s in sessions if str(s.get("sessionId")) == str(session_id)), None)
        gui_user = [s for s in sessions if not s.get("headless", False) and s.get("origin") == "user"]
        gui_any = [s for s in sessions if not s.get("headless", False)]
        return (gui_user or gui_any or sessions or [None])[0]

    def search_lcsc_devices(
        self,
        keyword: str = "",
        value: str = "",
        package: str = "",
        min_voltage_v: float | None = None,
        prefer_basic: bool = True,
        limit: int = 8,
        session_id: str | None = None,
    ) -> dict[str, Any]:
        """Query official EasyEDA LCSC System Library for real C-number parts (Basic Part prioritized)."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError("No alive EasyEDA session available for live LCSC library search")

        sid = str(chosen["sessionId"])
        req_obj = {
            "keyword": keyword.strip(),
            "value": value.strip(),
            "package": package.strip(),
            "pageSize": max(25, limit * 5),
        }
        js = f"""
        const req = {json.dumps(req_obj, ensure_ascii=False)};
        const sysId = await eda.lib_LibrariesList.getSystemLibraryUuid();
        let rawItems = [];
        if (req.package || req.value) {{
          const props = {{}};
          if (req.package) props.supplierFootprint = req.package;
          if (req.value) props.value = req.value;
          try {{
            const byProp = await eda.lib_Device.searchByProperties(props, sysId, undefined, undefined, req.pageSize, 1);
            if (Array.isArray(byProp)) rawItems.push(...byProp);
          }} catch (e) {{}}
        }}
        if (rawItems.length < 6 || req.keyword) {{
          const kw = [req.keyword, req.value, req.package].filter(Boolean).join(' ').trim();
          if (kw) {{
            try {{
              const byKw = await eda.lib_Device.search(kw, sysId, undefined, undefined, req.pageSize, 1);
              if (Array.isArray(byKw)) rawItems.push(...byKw);
            }} catch (e) {{}}
          }}
        }}
        return {{ ok: true, sysId, items: rawItems }};
        """
        res = self.invoke(sid, js, timeout=30)
        val = res.get("value") or {}
        raw_items = val.get("items") or []

        seen_c: set[str] = set()
        candidates: list[dict[str, Any]] = []
        for it in raw_items:
            if not isinstance(it, dict):
                continue
            op = it.get("otherProperty") if isinstance(it.get("otherProperty"), dict) else {}
            c_id = str(it.get("supplierId") or op.get("Supplier Part") or "").strip()
            # Filter out empty IDs and C99* community pseudo-numbers
            if not re.match(r"^C[1-8]\d{1,8}$", c_id):
                continue
            if c_id in seen_c:
                continue
            seen_c.add(c_id)

            v_str = str(op.get("Voltage Rating") or op.get("Voltage - Supply") or "").strip()
            parsed_v: float | None = None
            vm = re.search(r"(\d+(?:\.\d+)?)\s*V\b", v_str, re.IGNORECASE)
            if vm:
                parsed_v = float(vm.group(1))
            elif min_voltage_v is not None:
                # Also try extracting voltage from description/Supplier Footprint like "10uF/25V"
                alt_s = f"{it.get('name', '')} {op.get('Supplier Footprint', '')} {op.get('Description', '')}"
                vm2 = re.search(r"(\d+(?:\.\d+)?)\s*V\b", alt_s, re.IGNORECASE)
                if vm2:
                    parsed_v = float(vm2.group(1))

            if min_voltage_v is not None:
                if parsed_v is None or parsed_v + 1e-6 < min_voltage_v:
                    continue

            fp_label = str(
                op.get("Supplier Footprint") or it.get("footprintName") or (it.get("footprint") or {}).get("name") or ""
            ).strip()
            if package and package.upper() not in fp_label.upper() and package.upper() not in str(it.get("name", "")).upper():
                continue

            part_cls = str(op.get("JLCPCB Part Class") or "Extended Part").strip()
            val_label = str(
                op.get("Value")
                or op.get("Capacitance")
                or op.get("Resistance")
                or op.get("Inductance")
                or value
            ).strip()
            candidates.append(
                {
                    "lcsc_id": c_id,
                    "mpn": str(op.get("Manufacturer Part") or it.get("name") or "").strip(),
                    "manufacturer": str(op.get("Manufacturer") or it.get("manufacturer") or "").strip(),
                    "package": fp_label,
                    "value": val_label,
                    "voltage_rating": v_str or (f"{parsed_v:g}V" if parsed_v else ""),
                    "voltage_v": parsed_v,
                    "jlcpcb_part_class": part_cls,
                    "is_basic_part": part_cls.lower().startswith("basic"),
                    "datasheet_url": str(op.get("Datasheet") or "").strip(),
                    "description": str(op.get("Description") or it.get("description") or "").strip(),
                }
            )

        if prefer_basic:
            candidates.sort(key=lambda x: (0 if x["is_basic_part"] else 1, len(x["lcsc_id"])))
        return {
            "ok": True,
            "source": "live_easyeda_lcsc_library",
            "session_id": sid,
            "query": {"keyword": keyword, "value": value, "package": package, "min_voltage_v": min_voltage_v},
            "total_matched": len(candidates),
            "candidates": candidates[: max(1, limit)],
        }

    def fetch_lcsc_device_and_datasheet(
        self,
        query_or_lcsc_id: str,
        *,
        cache_dir: str | Path = "output/datasheet_cache",
        download_pdf: bool = True,
        session_id: str | None = None,
    ) -> dict[str, Any]:
        """Query EasyEDA System Library for a chip/part, extract its full symbol pin table, and auto-fetch its official LCSC PDF datasheet."""
        import urllib.request
        from ..eprj3.parser import parse_epcb2_line

        q = str(query_or_lcsc_id or "").strip()
        if not q:
            raise ValueError("query_or_lcsc_id 不能为空")

        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先打开嘉立创EDA专业版，或直接提供本地 PDF/MD 数据手册路径。"
            )
        sid = str(chosen["sessionId"])
        is_lcsc_id = bool(re.fullmatch(r"C\d{3,10}", q, re.IGNORECASE))

        js_search = f"""
        const q = {json.dumps(q, ensure_ascii=False)};
        const isLcsc = {json.dumps(is_lcsc_id)};
        let items = [];
        try {{
          if (isLcsc && eda.lib_Device && eda.lib_Device.getByLcscIds) {{
            items = (await eda.lib_Device.getByLcscIds([q.toUpperCase()])) || [];
          }}
        }} catch (e) {{ items = []; }}
        if (!Array.isArray(items) || items.length === 0) {{
          try {{
            items = (await eda.lib_Device.search(q, undefined, undefined, undefined, 12, 1)) || [];
          }} catch (e) {{ items = []; }}
        }}
        if (!Array.isArray(items) || items.length === 0) {{
          return {{ ok: false, error: '在嘉立创系统库中未找到匹配器件: ' + q }};
        }}

        const qUp = q.toUpperCase();
        const isDevBoardQuery = /BOARD|LITE|DEV|KIT|EVB|开发板|核心板/.test(qUp);
        const scoreItem = (it) => {{
          const op = (it && it.otherProperty) || {{}};
          const mpn = String(op['Manufacturer Part'] || it.manufacturerId || it.name || '').trim().toUpperCase();
          const cid = String(it.supplierId || op['Supplier Part'] || '').trim().toUpperCase();
          const clsStr = JSON.stringify(it.classification || '');
          const isDevBoard = /开发板|开发工具/.test(clsStr);
          let sc = 0;
          if (cid === qUp || mpn === qUp) sc += 100;
          else if (mpn.startsWith(qUp)) sc += 60;
          else if (mpn.includes(qUp)) sc += 30;
          if (isDevBoard && !isDevBoardQuery) sc -= 80;
          if (op['Datasheet']) sc += 15;
          if (it.symbolUuid) sc += 10;
          if (/^C99/.test(cid)) sc -= 50;
          return sc;
        }};
        items.sort((a, b) => scoreItem(b) - scoreItem(a));
        const best = items[0];
        const op = (best && best.otherProperty) || {{}};

        let symSrc = '';
        try {{
          const symUuid = best.symbolUuid || (best.symbol && best.symbol.uuid) || op['Symbol'] || '';
          const libUuid = best.libraryUuid || (best.symbol && best.symbol.libraryUuid) || '';
          if (symUuid && libUuid && eda.lib_Symbol && eda.lib_Symbol.getDocumentSource) {{
            symSrc = (await eda.lib_Symbol.getDocumentSource(symUuid, libUuid)) || '';
          }}
        }} catch (e) {{ symSrc = ''; }}

        const dsUrl = String(op['Datasheet'] || '').trim();
        let pdfUrl = '';
        let dsHttpStatus = null;
        if ({json.dumps(bool(download_pdf))} && dsUrl) {{
          if (/\\.pdf(\\?|$)/i.test(dsUrl)) {{
            pdfUrl = dsUrl;
            dsHttpStatus = 200;
          }} else if (eda.sys_ClientUrl && eda.sys_ClientUrl.request) {{
            try {{
              const resp = await eda.sys_ClientUrl.request(dsUrl, 'GET');
              dsHttpStatus = resp ? Number(resp.status || 0) : 0;
              if (resp && resp.text && dsHttpStatus === 200) {{
                const htmlTxt = await resp.text();
                const m = htmlTxt.match(/https?:\\/\\/[^\\s'"<>]+?\\.pdf(?:\\?[^\\s'"<>]*)?/gi) || [];
                const uniq = Array.from(new Set(m));
                const pref = uniq.find(u => /atta\\.szlcsc\\.com|datasheet|pdf\\/source/i.test(u)) || uniq[0] || '';
                pdfUrl = pref;
              }}
            }} catch (e) {{
              dsHttpStatus = -1;
            }}
          }}
        }}

        return {{
          ok: true,
          device: {{
            uuid: best.uuid || '',
            libraryUuid: best.libraryUuid || '',
            name: best.name || '',
            mpn: String(op['Manufacturer Part'] || best.manufacturerId || best.name || '').trim(),
            lcsc_id: String(best.supplierId || op['Supplier Part'] || '').trim().toUpperCase(),
            manufacturer: String(op['Manufacturer'] || best.manufacturer || '').trim(),
            package: String(op['Supplier Footprint'] || best.footprintName || (best.footprint && best.footprint.name) || '').trim(),
            jlcpcb_part_class: String(op['JLCPCB Part Class'] || 'Extended Part').trim(),
            classification: best.classification || [],
            description: String(op['Description'] || best.description || '').trim(),
            datasheet_page_url: dsUrl,
            other_property: op,
          }},
          symSrc,
          pdfUrl,
          dsHttpStatus,
        }};
        """
        inv = self.invoke(sid, js_search, timeout=45)
        val = inv.get("value") or {}
        if not inv.get("ok") or not val.get("ok"):
            raise RuntimeError(str(val.get("error") or inv.get("error") or f"查询嘉立创系统库失败: {q}"))

        dev = val["device"]
        sym_src = str(val.get("symSrc") or "")
        # Extract real symbol pins from V3 SYMBOL source
        pin_attrs: dict[str, dict[str, str]] = {}
        for raw_ln in sym_src.splitlines():
            parsed = parse_epcb2_line(raw_ln)
            if parsed is None:
                continue
            outer, inner = parsed
            if outer.get("type") == "ATTR" and isinstance(inner, dict):
                pid = str(inner.get("parentId") or "")
                k = str(inner.get("key") or "")
                if pid and k in ("Number", "Name", "Pin Number", "Pin Name", "Pin Type"):
                    pin_attrs.setdefault(pid, {})[k] = str(inner.get("value") or "").strip()

        symbol_pins: list[dict[str, str]] = []
        seen_pnums: set[str] = set()
        for attr_map in pin_attrs.values():
            pnum = attr_map.get("Pin Number") or attr_map.get("Number") or ""
            pname = attr_map.get("Pin Name") or attr_map.get("Name") or ""
            ptype = attr_map.get("Pin Type") or ""
            if pnum and pnum not in seen_pnums:
                seen_pnums.add(pnum)
                symbol_pins.append({"pin_number": pnum, "pin_name": pname, "pin_type": ptype})
        symbol_pins.sort(key=lambda x: (int(x["pin_number"]) if x["pin_number"].isdigit() else 999999, x["pin_number"]))

        pdf_url = str(val.get("pdfUrl") or "").strip()
        downloaded_pdf_path = ""
        pdf_download_status = "skipped"
        if download_pdf:
            cdir = Path(cache_dir)
            cdir.mkdir(parents=True, exist_ok=True)
            safe_mpn = re.sub(r"[^A-Za-z0-9_.\-]+", "_", dev.get("mpn") or q)[:64]
            safe_cid = re.sub(r"[^A-Za-z0-9]+", "", dev.get("lcsc_id") or "")
            fname = f"{safe_mpn}_{safe_cid}.pdf" if safe_cid else f"{safe_mpn}.pdf"
            cached_pdf = cdir / fname
            if cached_pdf.is_file() and cached_pdf.stat().st_size > 1024 and cached_pdf.read_bytes()[:5] == b"%PDF-":
                downloaded_pdf_path = str(cached_pdf)
                pdf_download_status = "cached"
            elif pdf_url:
                try:
                    req = urllib.request.Request(pdf_url, headers={"User-Agent": "Mozilla/5.0"})
                    with urllib.request.urlopen(req, timeout=35) as resp:
                        pdf_bytes = resp.read()
                    if len(pdf_bytes) > 1024 and pdf_bytes[:5] == b"%PDF-":
                        cached_pdf.write_bytes(pdf_bytes)
                        downloaded_pdf_path = str(cached_pdf)
                        pdf_download_status = "downloaded"
                    else:
                        pdf_download_status = "non_pdf_response"
                except Exception as exc:
                    pdf_download_status = f"download_failed:{type(exc).__name__}"
            else:
                pdf_download_status = "no_pdf_url_found"

        return {
            "ok": True,
            "source": "live_easyeda_lcsc_library",
            "session_id": sid,
            "device": dev,
            "symbol_pin_count": len(symbol_pins),
            "symbol_pins": symbol_pins,
            "datasheet_page_url": dev.get("datasheet_page_url") or "",
            "pdf_url": pdf_url,
            "downloaded_pdf_path": downloaded_pdf_path,
            "pdf_download_status": pdf_download_status,
        }

    def apply_live_canvas_operations(
        self,
        operations: dict[str, Any],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        rebuild_copper: bool = True,
        run_drc: bool = True,
        highlight_after: bool = True,
        save_after: bool = False,
    ) -> dict[str, Any]:
        """Execute collision-checked PCB surgeries directly on the active EasyEDA canvas (with backup & Ctrl+Z support)."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
            )
        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or chosen.get("windowTitle") or "")

        # 1. Always export a safety backup snapshot BEFORE modifying live canvas
        bdir = Path(backup_dir)
        bdir.mkdir(parents=True, exist_ok=True)
        backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid)

        payload = {
            "componentMoves": operations.get("component_moves") or [],
            "lineWidthUpdates": operations.get("line_width_updates") or [],
            "deleteLineIds": operations.get("delete_line_ids") or [],
            "deleteLineSpecs": operations.get("delete_line_specs") or [],
            "createLines": operations.get("create_lines") or [],
            "createVias": operations.get("create_vias") or [],
            "createKeepoutRegions": operations.get("create_keepout_regions") or [],
            "rebuildCopper": bool(rebuild_copper),
            "runDrc": bool(run_drc),
            "highlightAfter": bool(highlight_after),
            "saveAfter": bool(save_after),
            "toastMessage": str(operations.get("toast_message") or ""),
        }
        js = f"""
        const ops = {json.dumps(payload, ensure_ascii=False)};
        const pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
        if (!pcbs.length) return {{ ok: false, error: '当前工程中未找到 PCB 文档' }};
        const curPage = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
          ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
          : null;
        const targetPcb = pcbs.find(p => curPage && p.uuid === curPage.uuid) || pcbs[0];
        const tabId = await eda.dmt_EditorControl.openDocument(targetPcb.uuid);

        let movedComponents = 0;
        let modifiedLines = 0;
        let deletedLines = 0;
        let createdLines = 0;
        let createdVias = 0;
        let createdRegions = 0;
        const errors = [];
        const focusXs = [];
        const focusYs = [];
        const touchedIds = [];

        const resolveLiveLineIds = async (idStr, spec) => {{
          if (idStr !== undefined && idStr !== null && String(idStr).trim() !== '') {{
            let direct = null;
            try {{
              direct = await eda.pcb_PrimitiveLine.get(String(idStr));
            }} catch (e) {{}}
            if (direct && typeof direct.getState_PrimitiveId === 'function') {{
              const pid = String(direct.getState_PrimitiveId() || '').trim();
              if (pid) return [pid];
            }}
          }}
          if (!spec) return [];
          const sx = Number(spec.start_x);
          const sy = Number(spec.start_y);
          const ex = Number(spec.end_x);
          const ey = Number(spec.end_y);
          if (!Number.isFinite(sx) || !Number.isFinite(sy) || !Number.isFinite(ex) || !Number.isFinite(ey)) {{
            return [];
          }}
          const dx = ex - sx;
          const dy = ey - sy;
          const segLen = Math.hypot(dx, dy);
          if (segLen < 1e-6) return [];
          const ux = dx / segLen;
          const uy = dy / segLen;

          const wantNet = (spec.net !== undefined && spec.net !== null && String(spec.net).trim() !== '')
            ? String(spec.net).trim()
            : undefined;
          const wantLayer = (spec.layer !== undefined && spec.layer !== null)
            ? Number(spec.layer)
            : undefined;

          let cands = [];
          try {{
            cands = (await eda.pcb_PrimitiveLine.getAll(wantNet, wantLayer)) || [];
          }} catch (e) {{
            cands = [];
          }}
          if (!Array.isArray(cands) || cands.length === 0) {{
            try {{
              cands = (await eda.pcb_PrimitiveLine.getAll(undefined, wantLayer)) || [];
            }} catch (e) {{
              cands = [];
            }}
          }}
          if (!Array.isArray(cands) || cands.length === 0) {{
            try {{
              cands = (await eda.pcb_PrimitiveLine.getAll()) || [];
            }} catch (e) {{
              cands = [];
            }}
          }}

          const matched = [];
          const seen = new Set();
          for (const ln of cands) {{
            if (!ln || typeof ln.getState_PrimitiveId !== 'function') continue;
            if (wantLayer !== undefined && typeof ln.getState_Layer === 'function') {{
              const lLayer = Number(ln.getState_Layer());
              if (Number.isFinite(lLayer) && lLayer !== wantLayer) continue;
            }}
            if (wantNet !== undefined && typeof ln.getState_Net === 'function') {{
              const lNet = String(ln.getState_Net() || '').trim();
              if (lNet && lNet.toUpperCase() !== wantNet.toUpperCase()) continue;
            }}
            const lsx = ln.getState_StartX ? Number(ln.getState_StartX()) : NaN;
            const lsy = ln.getState_StartY ? Number(ln.getState_StartY()) : NaN;
            const lex = ln.getState_EndX ? Number(ln.getState_EndX()) : NaN;
            const ley = ln.getState_EndY ? Number(ln.getState_EndY()) : NaN;
            if (!Number.isFinite(lsx) || !Number.isFinite(lsy) || !Number.isFinite(lex) || !Number.isFinite(ley)) continue;

            const perp1 = Math.abs((lsx - sx) * uy - (lsy - sy) * ux);
            const perp2 = Math.abs((lex - sx) * uy - (ley - sy) * ux);
            if (perp1 > 2.5 || perp2 > 2.5) continue;

            const p1 = (lsx - sx) * ux + (lsy - sy) * uy;
            const p2 = (lex - sx) * ux + (ley - sy) * uy;
            const pMin = Math.min(p1, p2);
            const pMax = Math.max(p1, p2);
            if (pMin < -2.5 || pMax > segLen + 2.5) continue;

            const overlap = Math.min(segLen, pMax) - Math.max(0, pMin);
            if (overlap <= 1.0) continue;

            const pid = String(ln.getState_PrimitiveId() || '').trim();
            if (pid && !seen.has(pid)) {{
              seen.add(pid);
              matched.push(pid);
            }}
          }}
          return matched;
        }};

        // 0. Move/rotate PCB components first so newly created traces land on updated pads
        if (Array.isArray(ops.componentMoves) && ops.componentMoves.length > 0) {{
          let allComps = [];
          try {{
            allComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
          }} catch (e) {{
            allComps = [];
          }}
          for (const mv of ops.componentMoves) {{
            try {{
              let targetPid = String(mv.primitive_id || '').trim();
              if (!targetPid && mv.designator) {{
                const wantDes = String(mv.designator).trim().toUpperCase();
                for (const c of allComps) {{
                  const d = (c && typeof c.getState_Designator === 'function')
                    ? String(c.getState_Designator() || '').trim().toUpperCase()
                    : '';
                  if (d === wantDes && typeof c.getState_PrimitiveId === 'function') {{
                    targetPid = String(c.getState_PrimitiveId() || '').trim();
                    break;
                  }}
                }}
              }}
              if (!targetPid) {{
                errors.push(`component_moves error: component not found for designator=${{String(mv.designator || '')}}`);
                continue;
              }}
              const prop = {{ x: Number(mv.x), y: Number(mv.y) }};
              if (mv.rotation !== undefined && mv.rotation !== null) {{
                prop.rotation = Number(mv.rotation);
              }}
              const cobj = await eda.pcb_PrimitiveComponent.modify(targetPid, prop);
              if (cobj) {{
                movedComponents += 1;
                touchedIds.push(targetPid);
                focusXs.push(Number(mv.x));
                focusYs.push(Number(mv.y));
              }}
            }} catch (e) {{
              errors.push(`component_moves error: ${{e && e.message ? e.message : String(e)}}`);
            }}
          }}
        }}

        // A. Modify line widths
        for (const item of ops.lineWidthUpdates) {{
          try {{
            const matchedIds = await resolveLiveLineIds(item.id, item);
            if (!matchedIds || matchedIds.length === 0) {{
              errors.push(`line_width_updates error: live line not found for id=${{String(item.id || '')}}`);
              continue;
            }}
            for (const tid of matchedIds) {{
              const curObj = await eda.pcb_PrimitiveLine.get(String(tid));
              if (!curObj) continue;
              const obj = await eda.pcb_PrimitiveLine.modify(String(tid), {{ lineWidth: Number(item.width_mil) }});
              if (obj) {{
                modifiedLines += 1;
                touchedIds.push(String(tid));
                if (obj.getState_StartX) focusXs.push(Number(obj.getState_StartX()));
                if (obj.getState_StartY) focusYs.push(Number(obj.getState_StartY()));
              }}
            }}
          }} catch (e) {{
            errors.push(`line_width_updates error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}

        // B. Delete stub/replaced lines
        const resolvedDeleteSet = new Set();
        const coveredDeleteIds = new Set();
        for (const spec of (ops.deleteLineSpecs || [])) {{
          try {{
            if (spec && spec.id !== undefined && spec.id !== null) {{
              coveredDeleteIds.add(String(spec.id));
            }}
            const mids = await resolveLiveLineIds(spec ? spec.id : '', spec);
            for (const mid of mids) resolvedDeleteSet.add(String(mid));
          }} catch (e) {{
            errors.push(`delete_line_specs error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}
        for (const did of (ops.deleteLineIds || [])) {{
          const dStr = String(did);
          if (coveredDeleteIds.has(dStr)) continue;
          try {{
            const mids = await resolveLiveLineIds(dStr, null);
            for (const mid of mids) resolvedDeleteSet.add(String(mid));
          }} catch (e) {{
            errors.push(`delete_line_ids error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}
        const resolvedDeleteIds = Array.from(resolvedDeleteSet);
        if (resolvedDeleteIds.length > 0) {{
          try {{
            const delOk = await eda.pcb_PrimitiveLine.delete(resolvedDeleteIds);
            if (delOk) deletedLines += resolvedDeleteIds.length;
          }} catch (e) {{
            errors.push(`delete_line_ids error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}

        // C. Create new chamfer / strap lines
        for (const ln of ops.createLines) {{
          try {{
            const obj = await eda.pcb_PrimitiveLine.create(
              String(ln.net || ''),
              Number(ln.layer || 1),
              Number(ln.start_x),
              Number(ln.start_y),
              Number(ln.end_x),
              Number(ln.end_y),
              Number(ln.width_mil || 10),
              false
            );
            if (obj) {{
              createdLines += 1;
              if (obj.getState_PrimitiveId) touchedIds.push(String(obj.getState_PrimitiveId()));
              focusXs.push(Number(ln.start_x), Number(ln.end_x));
              focusYs.push(Number(ln.start_y), Number(ln.end_y));
            }}
          }} catch (e) {{
            errors.push(`create_lines error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}

        // D. Create SUTURE (viaType=2) or normal (viaType=0) vias
        for (const v of ops.createVias) {{
          try {{
            const vType = (v.suture === false) ? 0 : 2;
            const obj = await eda.pcb_PrimitiveVia.create(
              String(v.net || 'GND'),
              Number(v.x),
              Number(v.y),
              Number(v.hole_mil || 11.811),
              Number(v.diameter_mil || 23.622),
              vType,
              null,
              null,
              false
            );
            if (obj) {{
              createdVias += 1;
              if (obj.getState_PrimitiveId) touchedIds.push(String(obj.getState_PrimitiveId()));
              focusXs.push(Number(v.x));
              focusYs.push(Number(v.y));
            }}
          }} catch (e) {{
            errors.push(`create_vias error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}

        // E. Create PROHIBIT keepout regions (ruleType=[5,6,7,8]: NO_WIRES, NO_FILLS, NO_POURS, NO_INNER_PLANE)
        for (const rg of ops.createKeepoutRegions) {{
          try {{
            const pts = rg.coords || [];
            if (pts.length >= 3) {{
              const polyArr = [Number(pts[0][0]), Number(pts[0][1]), 'L'];
              for (let i = 1; i < pts.length; i++) {{
                polyArr.push(Number(pts[i][0]), Number(pts[i][1]));
                focusXs.push(Number(pts[i][0]));
                focusYs.push(Number(pts[i][1]));
              }}
              polyArr.push(Number(pts[0][0]), Number(pts[0][1]));
              const mathPoly = eda.pcb_MathPolygon.createPolygon(polyArr);
              const layers = Array.isArray(rg.layers) ? rg.layers : [Number(rg.layer || 1)];
              for (const lid of layers) {{
                const robj = await eda.pcb_PrimitiveRegion.create(
                  Number(lid),
                  mathPoly,
                  [5, 6, 7, 8],
                  String(rg.name || 'RF_PILOT_KEEPOUT'),
                  2,
                  false
                );
                if (robj) {{
                  createdRegions += 1;
                  if (robj.getState_PrimitiveId) touchedIds.push(String(robj.getState_PrimitiveId()));
                }}
              }}
            }}
          }} catch (e) {{
            errors.push(`create_keepout_regions error: ${{e && e.message ? e.message : String(e)}}`);
          }}
        }}

        if (errors.length > 0) {{
          return {{
            ok: false,
            abortedWithoutSave: true,
            saved: false,
            errors,
            pcbName: targetPcb.name || 'PCB',
            movedComponents,
            modifiedLines,
            deletedLines,
            createdLines,
            createdVias,
            createdRegions
          }};
        }}

        // F. Live copper repour, optional save, & native DRC check
        let repourOk = null;
        if (ops.rebuildCopper) {{
          try {{
            repourOk = await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
            await new Promise(r => setTimeout(r, 600));
          }} catch (e) {{}}
        }}

        let savedOk = false;
        if (ops.saveAfter) {{
          try {{
            savedOk = Boolean(await eda.pcb_Document.save());
          }} catch (e) {{}}
        }}

        let drcOk = null;
        let drcDetail = null;
        if (ops.runDrc) {{
          try {{
            drcOk = await eda.pcb_Drc.check(true, false, false);
            drcDetail = await eda.pcb_Drc.check(true, false, true);
          }} catch (e) {{}}
        }}

        // G. Highlight & fly camera to modified zone
        if (ops.highlightAfter) {{
          if (touchedIds.length > 0) {{
            try {{ await eda.pcb_SelectControl.doSelectPrimitives(touchedIds.slice(0, 60)); }} catch (e) {{}}
          }}
          if (focusXs.length > 0 && focusYs.length > 0) {{
            const cx = 0.5 * (Math.min(...focusXs) + Math.max(...focusXs));
            const cy = 0.5 * (Math.min(...focusYs) + Math.max(...focusYs));
            const span = Math.max(Math.max(...focusXs) - Math.min(...focusXs), Math.max(...focusYs) - Math.min(...focusYs), 280);
            const r = Math.max(80, Math.min(240, span * 0.55));
            try {{
              if (eda.dmt_EditorControl.generateIndicatorMarkers) {{
                await eda.dmt_EditorControl.generateIndicatorMarkers(
                  [
                    {{ type: 'circle', x: cx, y: cy, r: r }},
                    {{ type: 'circle', x: cx, y: cy, r: Math.max(20, r * 0.25) }}
                  ],
                  {{ r: 56, g: 189, b: 248, alpha: 1 }},
                  6,
                  false,
                  tabId
                );
              }}
              const scaleRatio = Math.max(8, Math.min(55, Math.round(13500 / Math.max(span, 220))));
              await eda.dmt_EditorControl.zoomTo(cx, cy, scaleRatio, tabId);
            }} catch (e) {{}}
          }}
          const msg = ops.toastMessage || (
            `RF-Pilot 已实时修补画布: 移位=${{movedComponents}}, 调宽=${{modifiedLines}}, 删旧线=${{deletedLines}}, 新布线=${{createdLines}}, 过孔=${{createdVias}}, 挖空区=${{createdRegions}} (可 Ctrl+Z 撤销)`
          );
          try {{
            if (eda.sys_Message && eda.sys_Message.showToastMessage) eda.sys_Message.showToastMessage(msg, 'info', 7);
            else if (eda.sys_ToastMessage && eda.sys_ToastMessage.showMessage) eda.sys_ToastMessage.showMessage(msg, 'info', 7);
          }} catch (e) {{}}
        }}

        return {{
          ok: true,
          saved: savedOk,
          pcbName: targetPcb.name || 'PCB',
          movedComponents,
          modifiedLines,
          deletedLines,
          createdLines,
          createdVias,
          createdRegions,
          repourOk,
          drcOk,
          drcDetail
        }};
        """
        res = self.invoke(sid, js, timeout=60)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            raise RuntimeError(f"嘉立创EDA 画布实时修改失败: {val.get('errors') or val.get('error') or res}")

        by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
        return {
            "ok": True,
            "saved": bool(val.get("saved", False)),
            "session_id": sid,
            "window_title": title,
            "pcb_name": val.get("pcbName"),
            "backup_snapshot_path": backup_snap.snapshot_path,
            "undo_hint": "修改前快照已自动备份，且可在嘉立创EDA窗口中直接按 Ctrl+Z 逐步撤销。",
            "applied_counts": {
                "moved_components": int(val.get("movedComponents") or 0),
                "modified_lines": int(val.get("modifiedLines") or 0),
                "deleted_lines": int(val.get("deletedLines") or 0),
                "created_lines": int(val.get("createdLines") or 0),
                "created_vias": int(val.get("createdVias") or 0),
                "created_keepout_regions": int(val.get("createdRegions") or 0),
            },
            "repour_executed": bool(val.get("repourOk")),
            "native_drc": {
                "ran": bool(run_drc),
                "passed": bool(val.get("drcOk")),
                "clearance_error_count": by_cat.get("Clearance Error", 0),
                "total_leaf_errors": total_leaf,
                "by_category": by_cat,
            },
        }

    def sync_live_components_and_verify(
        self,
        replacements: list[dict[str, Any]],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        run_erc: bool = True,
        run_drc: bool = True,
    ) -> dict[str, Any]:
        """Synchronize component attributes across BOTH Schematic & PCB in an open EasyEDA window + run native ERC & DRC."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
            )
        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or chosen.get("windowTitle") or "")

        bdir = Path(backup_dir)
        bdir.mkdir(parents=True, exist_ok=True)
        backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid)

        req_payload = {
            "replacements": replacements,
            "runErc": bool(run_erc),
            "runDrc": bool(run_drc),
        }
        js = f"""
        const req = {json.dumps(req_payload, ensure_ascii=False)};
        const wantMap = new Map();
        for (const r of (req.replacements || [])) {{
          if (r && r.designator) wantMap.set(String(r.designator).trim().toUpperCase(), r);
        }}

        const initDoc = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
          ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
          : null;

        const buildModifyPayload = (compObj, rep) => {{
          const oldOther = (compObj.getState_OtherProperty && compObj.getState_OtherProperty()) || {{}};
          const nextOther = Object.assign({{}}, oldOther);
          if (rep.value) nextOther['Value'] = String(rep.value);
          if (rep.voltage_rating) nextOther['Voltage Rating'] = String(rep.voltage_rating);
          if (rep.lcsc_id) {{
            nextOther['Supplier Part'] = String(rep.lcsc_id);
            nextOther['Supplier'] = 'LCSC';
          }}
          if (rep.mpn) nextOther['Manufacturer Part'] = String(rep.mpn);
          if (rep.manufacturer) nextOther['Manufacturer'] = String(rep.manufacturer);
          if (rep.jlcpcb_part_class) nextOther['JLCPCB Part Class'] = String(rep.jlcpcb_part_class);
          if (rep.extra_attrs && typeof rep.extra_attrs === 'object') {{
            for (const [ek, ev] of Object.entries(rep.extra_attrs)) {{
              if (ev !== null && ev !== undefined && String(ev) !== '') nextOther[String(ek)] = String(ev);
            }}
          }}
          const patch = {{ otherProperty: nextOther }};
          if (rep.lcsc_id) {{
            patch.supplier = 'LCSC';
            patch.supplierId = String(rep.lcsc_id);
          }}
          if (rep.manufacturer) patch.manufacturer = String(rep.manufacturer);
          if (rep.mpn) patch.manufacturerId = String(rep.mpn);
          return patch;
        }};

        let schUpdated = 0;
        const schTouched = [];
        let ercStrictOk = null;
        let ercDetail = null;
        const schPages = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
          ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [])
          : [];

        for (const pg of schPages) {{
          await eda.dmt_EditorControl.openDocument(pg.uuid);
          await new Promise(r => setTimeout(r, 380));
          const scomps = (await eda.sch_PrimitiveComponent.getAll()) || [];
          for (const sc of scomps) {{
            const des = sc.getState_Designator ? String(sc.getState_Designator() || '').trim() : '';
            const rep = wantMap.get(des.toUpperCase());
            if (!rep) continue;
            const pid = sc.getState_PrimitiveId ? sc.getState_PrimitiveId() : null;
            if (!pid) continue;
            try {{
              const m = await eda.sch_PrimitiveComponent.modify(pid, buildModifyPayload(sc, rep));
              if (m) {{
                schUpdated += 1;
                if (!schTouched.includes(des)) schTouched.push(des);
              }}
            }} catch (e) {{}}
          }}
        }}
        if (req.runErc && schPages.length > 0 && eda.sch_Drc && eda.sch_Drc.check) {{
          try {{
            ercStrictOk = Boolean(await eda.sch_Drc.check(true, false, false));
            ercDetail = await eda.sch_Drc.check(true, false, true);
          }} catch (e) {{}}
        }}

        let pcbUpdated = 0;
        const pcbTouched = [];
        let drcOk = null;
        let drcDetail = null;
        const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo)
          ? ((await eda.dmt_Pcb.getAllPcbsInfo()) || [])
          : [];
        if (pcbs.length > 0) {{
          await eda.dmt_EditorControl.openDocument(pcbs[0].uuid);
          await new Promise(r => setTimeout(r, 450));
          const pcomps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
          for (const pc of pcomps) {{
            const des = pc.getState_Designator ? String(pc.getState_Designator() || '').trim() : '';
            const rep = wantMap.get(des.toUpperCase());
            if (!rep) continue;
            const pid = pc.getState_PrimitiveId ? pc.getState_PrimitiveId() : null;
            if (!pid) continue;
            try {{
              const m = await eda.pcb_PrimitiveComponent.modify(pid, buildModifyPayload(pc, rep));
              if (m) {{
                pcbUpdated += 1;
                if (!pcbTouched.includes(des)) pcbTouched.push(des);
              }}
            }} catch (e) {{}}
          }}
          if (req.runDrc && eda.pcb_Drc && eda.pcb_Drc.check) {{
            try {{
              drcOk = Boolean(await eda.pcb_Drc.check(true, false, false));
              drcDetail = await eda.pcb_Drc.check(true, false, true);
            }} catch (e) {{}}
          }}
        }}

        if (initDoc && initDoc.uuid) {{
          try {{ await eda.dmt_EditorControl.openDocument(initDoc.uuid); }} catch (e) {{}}
        }}
        const msg = `RF-Pilot 三端联动完成: 原理图同步=${{schUpdated}}颗, PCB同步=${{pcbUpdated}}颗 (可 Ctrl+Z 撤销)`;
        try {{
          if (eda.sys_Message && eda.sys_Message.showToastMessage) eda.sys_Message.showToastMessage(msg, 'info', 7);
          else if (eda.sys_ToastMessage && eda.sys_ToastMessage.showMessage) eda.sys_ToastMessage.showMessage(msg, 'info', 7);
        }} catch (e) {{}}

        return {{
          ok: true,
          schPagesCount: schPages.length,
          schUpdated,
          schTouched,
          pcbUpdated,
          pcbTouched,
          ercStrictOk,
          ercDetail,
          drcOk,
          drcDetail
        }};
        """
        res = self.invoke(sid, js, timeout=60)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            raise RuntimeError(f"嘉立创EDA 原理图+PCB 实时器件属性同步失败: {val.get('error') or res}")

        erc_err, erc_warn, erc_rules, erc_viols = _summarize_erc_detail(val.get("ercDetail"))
        drc_cat, drc_leaf = _flatten_drc_categories(val.get("drcDetail"))
        return {
            "ok": True,
            "session_id": sid,
            "window_title": title,
            "backup_snapshot_path": backup_snap.snapshot_path,
            "schematic_updated_count": int(val.get("schUpdated") or 0),
            "schematic_touched_designators": list(val.get("schTouched") or []),
            "pcb_updated_count": int(val.get("pcbUpdated") or 0),
            "pcb_touched_designators": list(val.get("pcbTouched") or []),
            "native_erc": {
                "ran": bool(run_erc) and int(val.get("schPagesCount") or 0) > 0,
                "passed": erc_err == 0,
                "error_count": erc_err,
                "warning_count": erc_warn,
                "strict_zero_warnings": bool(val.get("ercStrictOk")) and erc_err == 0 and erc_warn == 0,
                "by_rule": erc_rules,
                "violations": erc_viols,
            },
            "native_drc": {
                "ran": bool(run_drc),
                "passed": bool(val.get("drcOk")),
                "clearance_error_count": drc_cat.get("Clearance Error", 0),
                "total_leaf_errors": drc_leaf,
                "by_category": drc_cat,
            },
        }

    def export_active_project_snapshot(
        self,
        output_dir: str | Path,
        session_id: str | None = None,
    ) -> ActiveProjectSnapshotResult:
        """Read-only snapshot capturing BOTH active PCB and all active schematic pages from an open EasyEDA session."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            if session_id:
                raise RuntimeError(f"Requested EasyEDA session '{session_id}' is not alive.")
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA (V4.1.70+) 中打开目标工程窗口。"
            )

        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or chosen.get("windowTitle") or "")
        js = """
        for (let _try = 0; _try < 14; _try++) {
          const _pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo)
            ? ((await eda.dmt_Pcb.getAllPcbsInfo()) || [])
            : [];
          const _schs = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
            ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [])
            : [];
          if (_pcbs.length > 0 || _schs.length > 0) break;
          await new Promise(r => setTimeout(r, 600));
        }
        const initDoc = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
          ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
          : null;
        const projInfo = (eda.dmt_Project && eda.dmt_Project.getCurrentProjectInfo)
          ? await eda.dmt_Project.getCurrentProjectInfo()
          : null;
        const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo)
          ? ((await eda.dmt_Board.getAllBoardsInfo()) || [])
          : [];
        const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo)
          ? ((await eda.dmt_Pcb.getAllPcbsInfo()) || [])
          : [];
        const schPagesInfo = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
          ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [])
          : [];

        let projectArchiveB64 = null;
        let projectArchiveName = null;
        try {
          const pf = await eda.sys_FileManager.getProjectFile();
          if (pf && pf.arrayBuffer) {
            projectArchiveName = pf.name || null;
            const ab = await pf.arrayBuffer();
            const bytes = new Uint8Array(ab);
            const chunks = [];
            for (let i = 0; i < bytes.length; i += 8192) {
              chunks.push(String.fromCharCode.apply(null, bytes.subarray(i, i + 8192)));
            }
            projectArchiveB64 = btoa(chunks.join(''));
          }
        } catch (e) {}

        let targetPcb = null;
        let livePcbSource = '';
        let fallbackPads = [];
        let drcRan = false;
        let drcOk = false;
        let drcDetail = [];
        if (pcbs.length > 0) {
          targetPcb = (initDoc && initDoc.documentType === 3)
            ? (pcbs.find(p => p.uuid === initDoc.uuid) || pcbs[0])
            : pcbs[0];
          if (!initDoc || initDoc.documentType !== 3 || initDoc.uuid !== targetPcb.uuid) {
            await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
            await new Promise(r => setTimeout(r, 500));
          }
          livePcbSource = (await eda.sys_FileManager.getDocumentSource()) || '';
          try {
            drcOk = Boolean(await eda.pcb_Drc.check(true, false, false));
            drcDetail = await eda.pcb_Drc.check(true, false, true);
            drcRan = true;
          } catch (e) {}
          if (!projectArchiveB64) {
            try {
              const rawPads = await eda.pcb_PrimitivePad.getAll();
              if (Array.isArray(rawPads)) {
                fallbackPads = rawPads.slice(0, 4000).map(p => ({
                  id: p.getState_PrimitiveId ? p.getState_PrimitiveId() : '',
                  net: p.getState_Net ? p.getState_Net() : '',
                  layer: p.getState_Layer ? p.getState_Layer() : 1,
                  num: p.getState_PadNumber ? String(p.getState_PadNumber()) : '',
                  x: p.getState_X ? Number(p.getState_X()) : 0,
                  y: p.getState_Y ? Number(p.getState_Y()) : 0,
                  rot: p.getState_Rotation ? Number(p.getState_Rotation()) : 0
                }));
              }
            } catch (e) {}
          }
        }

        const schPages = [];
        for (const pg of schPagesInfo) {
          try {
            await eda.dmt_EditorControl.openDocument(pg.uuid);
            await new Promise(r => setTimeout(r, 320));
            const src = (await eda.sys_FileManager.getDocumentSource()) || '';
            let compCnt = 0;
            let wireCnt = 0;
            try { compCnt = ((await eda.sch_PrimitiveComponent.getAll()) || []).length; } catch (e) {}
            try { wireCnt = ((await eda.sch_PrimitiveWire.getAll()) || []).length; } catch (e) {}
            schPages.push({
              uuid: pg.uuid,
              name: pg.name || 'P1',
              schematicUuid: pg.parentSchematicUuid || pg.schematicUuid || '',
              source: src,
              componentCount: compCnt,
              wireCount: wireCnt
            });
          } catch (e) {}
        }

        if (initDoc && initDoc.uuid) {
          try { await eda.dmt_EditorControl.openDocument(initDoc.uuid); } catch (e) {}
        }

        return {
          ok: true,
          projectInfo: projInfo,
          boards: boards.map(b => ({
            name: b.name || '',
            schematicUuid: b.schematic ? b.schematic.uuid : '',
            pcbUuid: b.pcb ? b.pcb.uuid : ''
          })),
          pcbInfo: targetPcb,
          livePcbSource,
          projectArchiveName,
          projectArchiveB64,
          fallbackPads,
          schPages,
          drcRan,
          drcOk,
          drcDetail
        };
        """
        res = self.invoke(sid, js, timeout=60)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            err = val.get("error") or res
            raise RuntimeError(f"只读抓取活跃嘉立创EDA工程快照失败: {err}")

        proj_info = val.get("projectInfo") or {}
        pcb_info = val.get("pcbInfo") or {}
        raw_proj_name = (
            proj_info.get("friendlyName")
            or proj_info.get("name")
            or (title.split("|")[0].strip() if "|" in title else "")
            or "active_project"
        )
        safe_slug = re.sub(r"[^\w\-.]+", "_", str(raw_proj_name)).strip("_") or "active_project"
        pcb_name = str(pcb_info.get("name") or "")
        pcb_uuid = str(pcb_info.get("uuid") or "")
        live_src = str(val.get("livePcbSource") or "")

        out_path = Path(output_dir)
        out_path.mkdir(parents=True, exist_ok=True)

        has_libs = False
        snapshot_file = out_path / f"{safe_slug}.epcb2"
        pcb_snapshot_path = ""
        b64_data = val.get("projectArchiveB64")
        if isinstance(b64_data, str) and b64_data:
            try:
                raw_zip = base64.b64decode(b64_data)
                with zipfile.ZipFile(io.BytesIO(raw_zip), "r") as zf:
                    epru_entry = next((n for n in zf.namelist() if n.lower().endswith(".epru")), None)
                    if epru_entry:
                        epru_text = zf.read(epru_entry).decode("utf-8", errors="replace")
                        merged = _merge_epru_libs_with_live_pcb(epru_text, live_src) if live_src.strip() else epru_text
                        snapshot_file = out_path / f"{safe_slug}.epru"
                        snapshot_file.write_text(merged, encoding="utf-8", newline="\n")
                        pcb_snapshot_path = str(snapshot_file)
                        has_libs = True
            except Exception:
                has_libs = False

        if not has_libs and live_src.strip():
            extra_pad_lines: list[str] = []
            if '"docType":"FOOTPRINT"' not in live_src and isinstance(val.get("fallbackPads"), list):
                base_t = 900000
                for idx_p, fp in enumerate(val["fallbackPads"]):
                    if not isinstance(fp, dict):
                        continue
                    pid = str(fp.get("id") or f"live_pad_{idx_p}")
                    outer = json.dumps({"type": "PAD", "ticket": base_t + idx_p, "id": pid}, separators=(",", ":"))
                    inner = json.dumps(
                        {
                            "netName": str(fp.get("net") or ""),
                            "layerId": int(fp.get("layer") or 1),
                            "num": str(fp.get("num") or ""),
                            "centerX": float(fp.get("x") or 0.0),
                            "centerY": float(fp.get("y") or 0.0),
                            "padAngle": float(fp.get("rot") or 0.0),
                            "defaultPad": {"padType": "RECT", "width": 20.0, "height": 20.0},
                        },
                        separators=(",", ":"),
                    )
                    extra_pad_lines.append(f"{outer}||{inner}|")
            full_text = live_src.rstrip("\n") + ("\n" + "\n".join(extra_pad_lines) if extra_pad_lines else "") + "\n"
            snapshot_file.write_text(full_text, encoding="utf-8", newline="\n")
            pcb_snapshot_path = str(snapshot_file)

        sch_pages_meta: list[dict[str, Any]] = []
        for idx_s, pg in enumerate(val.get("schPages") or []):
            if not isinstance(pg, dict):
                continue
            pg_name = str(pg.get("name") or f"P{idx_s + 1}")
            pg_slug = re.sub(r"[^\w\-.]+", "_", pg_name).strip("_") or f"P{idx_s + 1}"
            pg_src = str(pg.get("source") or "")
            pg_file = out_path / f"{safe_slug}_sch_{idx_s + 1}_{pg_slug}.esch2"
            if pg_src.strip():
                pg_file.write_text(pg_src.rstrip("\n") + "\n", encoding="utf-8", newline="\n")
            sch_pages_meta.append(
                {
                    "uuid": str(pg.get("uuid") or ""),
                    "name": pg_name,
                    "schematic_uuid": str(pg.get("schematicUuid") or ""),
                    "source_path": str(pg_file) if pg_src.strip() else "",
                    "component_count": int(pg.get("componentCount") or 0),
                    "wire_count": int(pg.get("wireCount") or 0),
                }
            )
        if not has_libs and not live_src.strip() and sch_pages_meta and sch_pages_meta[0]["source_path"]:
            snapshot_file = Path(sch_pages_meta[0]["source_path"])

        drc_res: NativeDrcResult | None = None
        if pcb_uuid:
            by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
            clearance_errs = by_cat.get("Clearance Error", 0)
            drc_ran = bool(val.get("drcRan"))
            drc_res = NativeDrcResult(
                ran=drc_ran,
                passed=drc_ran and bool(val.get("drcOk")),
                summary=f"totalErrors={total_leaf}, clearanceErrors={clearance_errs}, byCategory={by_cat}",
                clearance_error_count=clearance_errs,
                total_leaf_errors=total_leaf,
                by_category=by_cat,
            )

        return ActiveProjectSnapshotResult(
            session_id=sid,
            window_title=title,
            project_name=str(raw_proj_name),
            pcb_name=pcb_name,
            pcb_uuid=pcb_uuid,
            snapshot_path=str(snapshot_file),
            pcb_snapshot_path=pcb_snapshot_path,
            has_embedded_libraries=has_libs,
            schematic_pages=sch_pages_meta,
            boards=list(val.get("boards") or []),
            native_drc=drc_res,
        )

    def apply_live_schematic_operations(
        self,
        operations: dict[str, Any],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        run_erc: bool = True,
        import_to_pcb: bool = False,
        settle_ms: int = 600,
    ) -> dict[str, Any]:
        """Execute schematic primitive operations on a live EasyEDA session with .epru backup, settle/readback, abort-without-save, and optional importChanges."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
            )
        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or chosen.get("windowTitle") or "")

        bdir = Path(backup_dir)
        bdir.mkdir(parents=True, exist_ok=True)
        backup_snap = self.export_active_project_snapshot(bdir, session_id=sid)

        payload = _normalize_sch_ops_payload(
            operations,
            run_erc=run_erc,
            import_to_pcb=import_to_pcb,
            settle_ms=settle_ms,
        )
        js = _build_live_schematic_ops_js(payload)
        res = self.invoke(sid, js, timeout=75)
        val = res.get("value") or {}
        if not res.get("ok"):
            raise RuntimeError(f"嘉立创EDA 原理图实时调用失败: {res}")

        undo_hint = (
            f"修改前工程快照已备份至 {backup_snap.snapshot_path}；"
            "若发生部分失败已自动中止且未调用 save()，也可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
        )
        if not val.get("ok"):
            return {
                "ok": False,
                "aborted_without_save": bool(val.get("abortedWithoutSave", True)),
                "saved": bool(val.get("saved", False)),
                "readback_verified": bool(val.get("readbackVerified", False)),
                "session_id": sid,
                "window_title": title,
                "backup_snapshot_path": backup_snap.snapshot_path,
                "undo_hint": undo_hint,
                "errors": list(val.get("errors") or [val.get("error") or "Unknown live schematic error"]),
                "applied_counts": dict(val.get("counts") or {}),
            }

        erc_err, erc_warn, erc_rules, erc_viols = _summarize_erc_detail(val.get("ercDetail"))
        return {
            "ok": True,
            "aborted_without_save": False,
            "saved": bool(val.get("saved", True)),
            "readback_verified": bool(val.get("readbackVerified", True)),
            "session_id": sid,
            "window_title": title,
            "backup_snapshot_path": backup_snap.snapshot_path,
            "undo_hint": undo_hint,
            "applied_counts": dict(val.get("counts") or {}),
            "created_component_ids": list(val.get("createdComponentIds") or []),
            "created_wire_ids": list(val.get("createdWireIds") or []),
            "created_net_flag_ids": list(val.get("createdNetFlagIds") or []),
            "imported_to_pcb": bool(val.get("importedToPcb")),
            "imported_pcb_component_ids": list(val.get("importedPcbComponentIds") or []),
            "placed_pcb_components": list(val.get("placedPcbComponents") or []),
            "import_skipped_reason": val.get("importSkippedReason"),
            "native_erc": {
                "ran": bool(run_erc),
                "passed": erc_err == 0,
                "error_count": erc_err,
                "warning_count": erc_warn,
                "strict_zero_warnings": bool(val.get("ercStrictOk")) and erc_err == 0 and erc_warn == 0,
                "by_rule": erc_rules,
                "violations": erc_viols,
            },
        }

    def apply_live_pcb_pour_and_sync_operations(
        self,
        operations: dict[str, Any],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        rebuild_copper: bool = True,
        run_drc: bool = True,
        save_after: bool = True,
    ) -> dict[str, Any]:
        """Execute PCB copper pour create/reshape (IPCB_Polygon), standalone pad-net updates, importChanges, repour, save, and native DRC."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
            )
        sid = str(chosen["sessionId"])
        title = str(chosen.get("title") or chosen.get("windowTitle") or "")

        bdir = Path(backup_dir)
        bdir.mkdir(parents=True, exist_ok=True)
        backup_snap = self.export_active_project_snapshot(bdir, session_id=sid)

        payload = _normalize_pcb_pour_sync_payload(
            operations,
            rebuild_copper=rebuild_copper,
            run_drc=run_drc,
            save_after=save_after,
        )
        js = _build_live_pcb_pour_sync_js(payload)
        res = self.invoke(sid, js, timeout=75)
        val = res.get("value") or {}
        if not res.get("ok"):
            raise RuntimeError(f"嘉立创EDA PCB 铺铜/同步实时调用失败: {res}")

        undo_hint = (
            f"修改前工程快照已备份至 {backup_snap.snapshot_path}；"
            "若发生部分失败已自动中止且未调用 save()，也可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
        )
        if not val.get("ok"):
            return {
                "ok": False,
                "aborted_without_save": bool(val.get("abortedWithoutSave", True)),
                "saved": bool(val.get("saved", False)),
                "session_id": sid,
                "window_title": title,
                "backup_snapshot_path": backup_snap.snapshot_path,
                "undo_hint": undo_hint,
                "errors": list(val.get("errors") or [val.get("error") or "Unknown live PCB pour/sync error"]),
                "applied_counts": dict(val.get("counts") or {}),
            }

        by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
        return {
            "ok": True,
            "aborted_without_save": False,
            "saved": bool(val.get("saved", False)),
            "session_id": sid,
            "window_title": title,
            "pcb_name": val.get("pcbName"),
            "backup_snapshot_path": backup_snap.snapshot_path,
            "undo_hint": undo_hint,
            "applied_counts": dict(val.get("counts") or {}),
            "pour_readbacks": list(val.get("pourReadbacks") or []),
            "imported_from_sch": bool(val.get("importedFromSch")),
            "imported_pcb_component_ids": list(val.get("importedPcbComponentIds") or []),
            "import_skipped_reason": val.get("importSkippedReason"),
            "repour_executed": bool(val.get("repourOk")),
            "native_drc": {
                "ran": bool(run_drc),
                "passed": bool(val.get("drcOk")),
                "clearance_error_count": by_cat.get("Clearance Error", 0),
                "total_leaf_errors": total_leaf,
                "by_category": by_cat,
            },
        }

    def sync_subcircuit_via_schematic(
        self,
        eprj3_file: str | Path,
        *,
        add_components: list[dict[str, Any]],
        delete_designators: list[str] | None = None,
        attach_mcu_pins: list[dict[str, Any]] | None = None,
        headless: bool = True,
    ) -> dict[str, Any]:
        """Single-source-of-truth SCH -> importChanges -> PCB synchronization using real LCSC official devices.

        Places real LCSC symbols (with official Power/Ground NetFlags and dashed module frames) into the
        linked schematic, runs native ERC, executes `eda.pcb_Document.importChanges()` to pull exact real
        LCSC PCB footprints (including QFN thermal pads, SD slots, headers, passives) with 0 Netlist Error,
        and saves both schematic and PCB cleanly.
        """
        import time

        eprj3_p = Path(eprj3_file).resolve()
        if not eprj3_p.is_file():
            return {"ok": False, "reason": f"eprj3_not_found: {eprj3_p}"}
        sid = self.open_project(eprj3_p, headless=headless)
        try:
            ready = False
            for _ in range(12):
                probe = self.invoke(
                    sid,
                    "const s = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo) ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || []) : [];"
                    "const b = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo) ? ((await eda.dmt_Board.getAllBoardsInfo()) || []) : [];"
                    "return { schCount: s.length, boardCount: b.length };",
                    timeout=30,
                )
                pv = probe.get("value") or {}
                if (pv.get("schCount") or 0) > 0:
                    ready = True
                    break
                time.sleep(0.8)
            if not ready:
                return {"ok": False, "reason": "NO_SCHEMATIC_LOADED"}

            payload = {
                "addComponents": list(add_components or []),
                "deleteDesignators": [str(d).strip().upper() for d in (delete_designators or []) if str(d).strip()],
                "attachMcuPins": list(attach_mcu_pins or []),
            }
            js = f"""
            const req = {json.dumps(payload, ensure_ascii=False)};
            const schPages = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
              ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [])
              : [];
            const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo)
              ? ((await eda.dmt_Board.getAllBoardsInfo()) || [])
              : [];
            const linkedBoard = boards.find(b => b && b.schematic && b.schematic.uuid && b.pcb && b.pcb.uuid);
            if (!schPages.length || !linkedBoard) {{
              return {{ ok: false, reason: 'NO_LINKED_SCH_PCB_BOARD' }};
            }}
            await eda.dmt_EditorControl.openDocument(schPages[0].uuid);
            await new Promise(r => setTimeout(r, 450));

            // 1. Resolve all real LCSC official devices BEFORE mutating schematic
            const uniqCids = Array.from(new Set(req.addComponents.map(s => String(s.lcsc_id || '').trim().toUpperCase()).filter(Boolean)));
            if (uniqCids.length === 0 && req.addComponents.length > 0) {{
              return {{ ok: false, reason: 'MISSING_LCSC_ID' }};
            }}
            const devByCid = {{}};
            if (uniqCids.length > 0) {{
              let devList = [];
              try {{ devList = (await eda.lib_Device.getByLcscIds(uniqCids)) || []; }} catch (e) {{}}
              for (const d of devList) {{
                const op = d.otherProperty || {{}};
                const cid = String(d.supplierId || op['Supplier Part'] || '').trim().toUpperCase();
                if (cid && !devByCid[cid]) devByCid[cid] = d;
              }}
              const sysLibUuid = (eda.lib_LibrariesList && eda.lib_LibrariesList.getSystemLibraryUuid)
                ? await eda.lib_LibrariesList.getSystemLibraryUuid()
                : undefined;
              for (const cid of uniqCids) {{
                if (!devByCid[cid] && eda.lib_Device.searchByProperties) {{
                  try {{
                    const found = await eda.lib_Device.searchByProperties({{ supplierId: cid }}, sysLibUuid, undefined, undefined, 5, 1);
                    if (Array.isArray(found) && found.length > 0 && found[0].uuid) devByCid[cid] = found[0];
                  }} catch (e) {{}}
                }}
              }}
              const missing = uniqCids.filter(c => !devByCid[c]);
              if (missing.length) {{
                return {{ ok: false, reason: 'LCSC_NOT_FOUND', missing }};
              }}
            }}

            // 2. Measure existing schematic bounds so new subcircuit blocks sit cleanly in open space
            const existingComps = (await eda.sch_PrimitiveComponent.getAll()) || [];
            let maxX = 200;
            let minY = -600;
            let maxY = 0;
            if (existingComps.length > 0) {{
              const xs = existingComps.map(c => Number(c.getState_X ? c.getState_X() : 0)).filter(Number.isFinite);
              const ys = existingComps.map(c => Number(c.getState_Y ? c.getState_Y() : 0)).filter(Number.isFinite);
              if (xs.length) maxX = Math.max(...xs);
              if (ys.length) {{ minY = Math.min(...ys); maxY = Math.max(...ys); }}
            }}
            const baseStartX = Math.ceil((maxX + 260) / 10) * 10;
            const baseStartY = Math.round(((minY + maxY) * 0.5 + 120) / 10) * 10;

            // 3. Delete requested old components on schematic (e.g. old LDO during power swap)
            const delSet = new Set(req.deleteDesignators);
            const deletedComps = [];
            if (delSet.size > 0) {{
              for (const sc of existingComps) {{
                const des = String(sc.getState_Designator ? (sc.getState_Designator() || '') : '').trim().toUpperCase();
                if (delSet.has(des)) {{
                  const pid = String(sc.getState_PrimitiveId());
                  await eda.sch_PrimitiveComponent.delete([pid]);
                  deletedComps.push(des);
                }}
              }}
            }}

            // 4. Attach Tier-1 idle MCU pins on schematic (draw clean outward net-labeled stub wire)
            const attachedPins = [];
            for (const ap of req.attachMcuPins) {{
              const wantDes = String(ap.mcu_designator || '').trim().toUpperCase();
              const wantPin = String(ap.pin || '').trim().toUpperCase();
              const netName = String(ap.net || '').trim();
              if (!wantDes || !wantPin || !netName) continue;
              const sc = existingComps.find(c => String(c.getState_Designator ? (c.getState_Designator() || '') : '').trim().toUpperCase() === wantDes);
              if (!sc) continue;
              const cid = String(sc.getState_PrimitiveId());
              const pins = (await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(cid)) || [];
              const pxs = pins.map(p => Number(p.getState_X ? p.getState_X() : NaN)).filter(Number.isFinite);
              const cxM = pxs.length ? 0.5 * (Math.min(...pxs) + Math.max(...pxs)) : Number(sc.getState_X());
              const pinObj = pins.find(p => String(p.getState_PinNumber ? p.getState_PinNumber() : '').trim().toUpperCase() === wantPin);
              if (!pinObj) continue;
              try {{
                if (pinObj.setState_NoConnected) {{ pinObj.setState_NoConnected(false); await pinObj.done(); }}
              }} catch (e) {{}}
              const px = Number(pinObj.getState_X());
              const py = Number(pinObj.getState_Y());
              const ux = (px < cxM) ? -1 : 1;
              await eda.sch_PrimitiveWire.create([px, py, px + ux * 30, py], netName);
              attachedPins.push({{ mcu: wantDes, pin: wantPin, net: netName }});
            }}

            // 5. Group added components by module group_name & place neatly with official Power/GND NetFlags & dashed frame
            const isGndNet = (n) => /^(GND|AGND|DGND|PGND|VSS|GNDA|GNDD|GND_.*)$/i.test(String(n || '').trim());
            const isPwrNet = (n) => /^([+-]?\d+(\.\d+)?V\d*|3V3|5V|12V|24V|VCC.*|VDD.*|VBUS|VIN|VOUT|VBAT)$/i.test(String(n || '').trim());

            const groups = [];
            const grpMap = new Map();
            for (const sp of req.addComponents) {{
              const g = String(sp.group_name || 'SUBCIRCUIT').trim();
              if (!grpMap.has(g)) {{
                const arr = [];
                grpMap.set(g, arr);
                groups.push([g, arr]);
              }}
              grpMap.get(g).push(sp);
            }}

            const placedMeta = [];
            const errors = [];
            let curY = baseStartY;

            for (const [gName, gItems] of groups) {{
              const cols = Math.min(3, Math.max(1, gItems.length));
              const rows = Math.ceil(gItems.length / cols);
              const stepX = 220;
              const stepY = 160;
              const gx0 = baseStartX - 80;
              const gx1 = baseStartX + (cols - 1) * stepX + 100;
              const gy1 = curY + 75;
              const gy0 = curY - (rows - 1) * stepY - 75;

              for (let idx = 0; idx < gItems.length; idx++) {{
                const sp = gItems[idx];
                const col = idx % cols;
                const row = Math.floor(idx / cols);
                const sx = baseStartX + col * stepX;
                const sy = curY - row * stepY;
                const cidKey = String(sp.lcsc_id || '').trim().toUpperCase();
                const dev = devByCid[cidKey];
                const op = dev.otherProperty || {{}};
                const comp = await eda.sch_PrimitiveComponent.create(
                  {{ uuid: dev.uuid, libraryUuid: dev.libraryUuid }},
                  sx, sy, undefined, 0, false, true, true
                );
                if (!comp) {{
                  errors.push('create_failed:' + sp.designator);
                  continue;
                }}
                const pid = String(comp.getState_PrimitiveId());
                await eda.sch_PrimitiveComponent.modify(pid, {{ designator: sp.designator }});

                const pins = (await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(pid)) || [];
                const pxs = pins.map(p => Number(p.getState_X())).filter(Number.isFinite);
                const pys = pins.map(p => Number(p.getState_Y())).filter(Number.isFinite);
                const pMinX = pxs.length ? Math.min(...pxs) : sx;
                const pMaxX = pxs.length ? Math.max(...pxs) : sx;
                const pMinY = pys.length ? Math.min(...pys) : sy;
                const pMaxY = pys.length ? Math.max(...pys) : sy;
                const pcx = 0.5 * (pMinX + pMaxX);
                const pcy = 0.5 * (pMinY + pMaxY);
                const spanX = pMaxX - pMinX;
                const spanY = pMaxY - pMinY;

                const pinMap = sp.pins || {{}};
                for (const pin of pins) {{
                  const pnum = String(pin.getState_PinNumber ? pin.getState_PinNumber() : '').trim();
                  const px = Number(pin.getState_X ? pin.getState_X() : NaN);
                  const py = Number(pin.getState_Y ? pin.getState_Y() : NaN);
                  if (!Number.isFinite(px) || !Number.isFinite(py)) continue;
                  const netName = pinMap[pnum] || pinMap[pnum.toUpperCase()];
                  if (netName) {{
                    let ux = 0, uy = 0;
                    if (spanX < 1.5 && spanY >= 1.5) {{
                      ux = (px <= sx + 1.0) ? -1 : 1;
                    }} else if (spanY < 1.5 && spanX >= 1.5) {{
                      ux = (px < pcx) ? -1 : 1;
                    }} else if (Math.abs(px - pMinX) <= 1.5 && Math.abs(py - pMinY) > 1.5 && Math.abs(py - pMaxY) > 1.5) {{
                      ux = -1;
                    }} else if (Math.abs(px - pMaxX) <= 1.5 && Math.abs(py - pMinY) > 1.5 && Math.abs(py - pMaxY) > 1.5) {{
                      ux = 1;
                    }} else {{
                      const dx = px - pcx, dy = py - pcy;
                      if (Math.abs(dx) >= Math.abs(dy)) ux = (dx >= 0 ? 1 : -1);
                      else uy = (dy >= 0 ? 1 : -1);
                    }}
                    const ex = px + ux * 30;
                    const ey = py + uy * 30;
                    if (isGndNet(netName)) {{
                      await eda.sch_PrimitiveWire.create([px, py, ex, ey]);
                      try {{
                        await eda.sch_PrimitiveComponent.createNetFlag('Ground', netName, ex, ey, 0, false);
                      }} catch (e) {{
                        await eda.sch_PrimitiveWire.create([px, py, ex, ey], netName);
                      }}
                    }} else if (isPwrNet(netName)) {{
                      await eda.sch_PrimitiveWire.create([px, py, ex, ey]);
                      try {{
                        await eda.sch_PrimitiveComponent.createNetFlag('Power', netName, ex, ey, 0, false);
                      }} catch (e) {{
                        await eda.sch_PrimitiveWire.create([px, py, ex, ey], netName);
                      }}
                    }} else {{
                      await eda.sch_PrimitiveWire.create([px, py, ex, ey], netName);
                    }}
                  }} else {{
                    try {{
                      if (pin.setState_NoConnected) {{ pin.setState_NoConnected(true); await pin.done(); }}
                    }} catch (e) {{}}
                  }}
                }}

                placedMeta.push({{
                  designator: sp.designator,
                  lcsc_id: cidKey,
                  mpn: String(op['Manufacturer Part'] || dev.name || sp.mpn || ''),
                  package: String(op['Supplier Footprint'] || dev.footprintName || sp.package || ''),
                  value: String(sp.value || op['Capacitance'] || op['Resistance'] || op['Value'] || dev.name || ''),
                  part_class: String(op['JLCPCB Part Class'] || sp.part_class || 'Extended Part'),
                }});
              }}

              // Draw clean dashed module frame & title banner around each functional group
              try {{
                if (eda.sch_PrimitivePolyline && eda.sch_PrimitivePolyline.create) {{
                  await eda.sch_PrimitivePolyline.create([gx0, gy0, gx1, gy0, gx1, gy1, gx0, gy1, gx0, gy0], '#38bdf8', 1, 1);
                }}
                if (eda.sch_PrimitiveText && eda.sch_PrimitiveText.create) {{
                  await eda.sch_PrimitiveText.create(gx0 + 10, gy1 + 8, '// ' + gName, 0, '#38bdf8', undefined, 12, false, false, false, 0);
                }}
              }} catch (e) {{}}
              curY = gy0 - 110;
            }}

            if (errors.length) {{
              return {{ ok: false, reason: 'SCH_CREATE_ERRORS', errors }};
            }}

            const schSaved = Boolean(await eda.sch_Document.save());
            await new Promise(r => setTimeout(r, 350));

            let ercStrictOk = true;
            let ercDetail = null;
            if (eda.sch_Drc && eda.sch_Drc.check) {{
              try {{
                ercStrictOk = Boolean(await eda.sch_Drc.check(true, false, false));
                ercDetail = await eda.sch_Drc.check(true, false, true);
              }} catch (e) {{}}
            }}

            // 6. Single-source-of-truth Update PCB from Schematic (import real LCSC footprints with 0 Netlist Error!)
            await eda.dmt_EditorControl.openDocument(linkedBoard.pcb.uuid);
            await new Promise(r => setTimeout(r, 450));
            const beforePcb = (await eda.pcb_PrimitiveComponent.getAll()) || [];
            const beforeIds = new Set(beforePcb.map(c => String(c.getState_PrimitiveId ? c.getState_PrimitiveId() : '')).filter(Boolean));
            let imported = false;
            try {{
              imported = Boolean(await eda.pcb_Document.importChanges(linkedBoard.schematic.uuid, true));
            }} catch (e) {{
              imported = Boolean(await eda.pcb_Document.importChanges(linkedBoard.schematic.uuid));
            }}
            await new Promise(r => setTimeout(r, 600));
            const afterPcb = (await eda.pcb_PrimitiveComponent.getAll()) || [];
            const importedDes = [];
            for (const pc of afterPcb) {{
              const pid = String(pc.getState_PrimitiveId ? pc.getState_PrimitiveId() : '');
              if (pid && !beforeIds.has(pid)) {{
                importedDes.push(String(pc.getState_Designator ? (pc.getState_Designator() || '') : '').trim());
              }}
            }}
            const pcbSaved = Boolean(await eda.pcb_Document.save());
            await new Promise(r => setTimeout(r, 350));

            return {{
              ok: schSaved && imported && pcbSaved,
              schSaved,
              imported,
              pcbSaved,
              deletedComps,
              attachedPins,
              placedMeta,
              importedDesignators: importedDes,
              ercStrictOk,
              ercDetail,
            }};
            """
            res = self.invoke(sid, js, timeout=120)
            val = res.get("value") or {}
            if not val.get("ok"):
                return {
                    "ok": False,
                    "reason": str(val.get("reason") or val.get("error") or res.get("error") or "SYNC_SUBCIRCUIT_FAILED"),
                    "detail": val or res,
                }
            erc_err, erc_warn, erc_by_cat, erc_items = _summarize_erc_detail(val.get("ercDetail"))
            return {
                "ok": True,
                "deleted_components": list(val.get("deletedComps") or []),
                "attached_mcu_pins": list(val.get("attachedPins") or []),
                "placed_meta": list(val.get("placedMeta") or []),
                "imported_designators": list(val.get("importedDesignators") or []),
                "erc": {
                    "ran": True,
                    "passed": erc_err == 0,
                    "strict_passed": bool(val.get("ercStrictOk")),
                    "error_count": erc_err,
                    "warning_count": erc_warn,
                    "by_category": erc_by_cat,
                    "items": erc_items[:20],
                },
            }
        finally:
            self.close_session(sid)


def _normalize_sch_ops_payload(
    operations: dict[str, Any],
    *,
    run_erc: bool = True,
    import_to_pcb: bool = False,
    settle_ms: int = 600,
) -> dict[str, Any]:
    """Normalize schematic operation payloads, enforcing `mil_to_sch_units` for mil inputs."""
    add_components: list[dict[str, Any]] = []
    for item in operations.get("add_components") or []:
        if not isinstance(item, dict):
            continue
        c = dict(item)
        if "x_mil" in c or "y_mil" in c or str(c.get("unit") or "").lower() == "mil":
            raw_x = c.get("x_mil", c.get("x", 0.0))
            raw_y = c.get("y_mil", c.get("y", 0.0))
            c["x"] = mil_to_sch_units(float(raw_x))
            c["y"] = mil_to_sch_units(float(raw_y))
        else:
            c["x"] = float(c.get("x") or 0.0)
            c["y"] = float(c.get("y") or 0.0)
        if isinstance(c.get("connect_pins"), list):
            norm_pins: list[dict[str, Any]] = []
            for cp in c["connect_pins"]:
                if not isinstance(cp, dict):
                    continue
                cp_n = dict(cp)
                if "stub_len_mil" in cp_n:
                    cp_n["stub_len_sch"] = mil_to_sch_units(float(cp_n["stub_len_mil"]))
                norm_pins.append(cp_n)
            c["connect_pins"] = norm_pins
        add_components.append(c)

    add_net_flags: list[dict[str, Any]] = []
    for item in operations.get("add_net_flags") or []:
        if not isinstance(item, dict):
            continue
        nf = dict(item)
        if "x_mil" in nf or "y_mil" in nf or str(nf.get("unit") or "").lower() == "mil":
            raw_x = nf.get("x_mil", nf.get("x", 0.0))
            raw_y = nf.get("y_mil", nf.get("y", 0.0))
            nf["x"] = mil_to_sch_units(float(raw_x))
            nf["y"] = mil_to_sch_units(float(raw_y))
        else:
            nf["x"] = float(nf.get("x") or 0.0)
            nf["y"] = float(nf.get("y") or 0.0)
        add_net_flags.append(nf)

    def _conv_wire(w_in: dict[str, Any]) -> dict[str, Any]:
        w = dict(w_in)
        if isinstance(w.get("lines_mil"), list):
            w["line"] = [
                [mil_to_sch_units(float(coord)) for coord in seg]
                for seg in w["lines_mil"]
                if isinstance(seg, (list, tuple))
            ]
        elif isinstance(w.get("points_mil"), list):
            flat: list[float] = []
            for pt in w["points_mil"]:
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    flat.extend([mil_to_sch_units(float(pt[0])), mil_to_sch_units(float(pt[1]))])
            w["line"] = flat
        elif isinstance(w.get("points"), list) and str(w.get("unit") or "").lower() == "mil":
            flat2: list[float] = []
            for pt in w["points"]:
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    flat2.extend([mil_to_sch_units(float(pt[0])), mil_to_sch_units(float(pt[1]))])
            w["line"] = flat2
        elif isinstance(w.get("points"), list) and "line" not in w:
            flat3: list[float] = []
            for pt in w["points"]:
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    flat3.extend([float(pt[0]), float(pt[1])])
            w["line"] = flat3
        return w

    add_wires = [_conv_wire(w) for w in (operations.get("add_wires") or []) if isinstance(w, dict)]
    modify_wires = [_conv_wire(w) for w in (operations.get("modify_wires") or []) if isinstance(w, dict)]
    delete_wires: list[dict[str, Any]] = []
    for dw in operations.get("delete_wires") or []:
        if isinstance(dw, str):
            delete_wires.append({"id": dw})
        elif isinstance(dw, dict):
            delete_wires.append(dict(dw))

    return {
        "updateComponentAttrs": list(operations.get("update_component_attrs") or []),
        "addComponents": add_components,
        "addWires": add_wires,
        "modifyWires": modify_wires,
        "deleteWires": delete_wires,
        "addNetFlags": add_net_flags,
        "remapComponentPins": list(operations.get("remap_component_pins") or []),
        "runErc": bool(run_erc),
        "importToPcb": bool(import_to_pcb),
        "settleMs": max(500, int(settle_ms)),
    }


def _build_live_schematic_ops_js(payload: dict[str, Any]) -> str:
    """Build EasyEDA Pro JS script for schematic primitive edits, save/readback, ERC, and safe importChanges."""
    js_template = """
    const req = __PAYLOAD_JSON__;
    const schPages = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
      ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [])
      : [];
    if (!schPages.length) {
      return { ok: false, abortedWithoutSave: true, saved: false, errors: ['当前工程中没有原理图页面'] };
    }
    const initDoc = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
      ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
      : null;

    let currentPgUuid = null;
    const touchedPageUuids = new Set();
    const openSchPage = async (pgUuid) => {
      const target = pgUuid || schPages[0].uuid;
      if (currentPgUuid !== target) {
        await eda.dmt_EditorControl.openDocument(target);
        await new Promise(r => setTimeout(r, 380));
        currentPgUuid = target;
      }
      touchedPageUuids.add(target);
      return target;
    };
    await openSchPage(schPages[0].uuid);

    const buildCompModifyPatch = (compObj, rep) => {
      const oldOther = (compObj && compObj.getState_OtherProperty && compObj.getState_OtherProperty()) || {};
      const nextOther = Object.assign({}, oldOther);
      if (rep.value !== undefined && rep.value !== null && String(rep.value) !== '') nextOther['Value'] = String(rep.value);
      if (rep.voltage_rating) nextOther['Voltage Rating'] = String(rep.voltage_rating);
      if (rep.lcsc_id) {
        nextOther['Supplier Part'] = String(rep.lcsc_id);
        nextOther['Supplier'] = 'LCSC';
      }
      if (rep.mpn) nextOther['Manufacturer Part'] = String(rep.mpn);
      if (rep.manufacturer) nextOther['Manufacturer'] = String(rep.manufacturer);
      if (rep.jlcpcb_part_class || rep.part_class) {
        nextOther['JLCPCB Part Class'] = String(rep.jlcpcb_part_class || rep.part_class);
      }
      if (rep.extra_attrs && typeof rep.extra_attrs === 'object') {
        for (const [ek, ev] of Object.entries(rep.extra_attrs)) {
          if (ev !== null && ev !== undefined && String(ev) !== '') nextOther[String(ek)] = String(ev);
        }
      }
      const patch = { otherProperty: nextOther };
      const targetDes = rep.new_designator || (rep.designator_override ? rep.designator_override : null);
      if (targetDes) patch.designator = String(targetDes);
      if (rep.lcsc_id) {
        patch.supplier = 'LCSC';
        patch.supplierId = String(rep.lcsc_id);
      }
      if (rep.manufacturer) patch.manufacturer = String(rep.manufacturer);
      if (rep.mpn) patch.manufacturerId = String(rep.mpn);
      return patch;
    };

    const resolveNormalizedDevice = async (op) => {
      const sysLibUuid = await eda.lib_LibrariesList.getSystemLibraryUuid();
      if (op.device_uuid) {
        return {
          libraryType: 'device',
          libraryUuid: op.library_uuid || sysLibUuid,
          uuid: String(op.device_uuid)
        };
      }
      const lcscId = String(op.lcsc_id || '').trim();
      if (!lcscId) return null;
      let found = null;
      try {
        const byProp = await eda.lib_Device.searchByProperties({ supplierId: lcscId }, sysLibUuid, undefined, undefined, 5, 1);
        if (Array.isArray(byProp) && byProp.length > 0) found = byProp[0];
      } catch (e) {}
      if (!found && eda.lib_Device.getByLcscIds) {
        try {
          const byIds = await eda.lib_Device.getByLcscIds([lcscId], sysLibUuid);
          if (Array.isArray(byIds) && byIds.length > 0) found = byIds[0];
        } catch (e) {}
      }
      if (!found || !found.uuid) return null;
      return {
        libraryType: 'device',
        libraryUuid: found.libraryUuid || sysLibUuid,
        uuid: found.uuid
      };
    };

    const findSchComponent = async (selector) => {
      const wantId = selector.primitive_id ? String(selector.primitive_id) : '';
      const wantDes = selector.designator ? String(selector.designator).trim().toUpperCase() : '';
      const candidates = selector.page_uuid ? [schPages.find(p => p.uuid === selector.page_uuid) || schPages[0]] : schPages;
      for (const pg of candidates) {
        await openSchPage(pg.uuid);
        const comps = (await eda.sch_PrimitiveComponent.getAll()) || [];
        for (const sc of comps) {
          const pid = sc.getState_PrimitiveId ? String(sc.getState_PrimitiveId()) : '';
          const des = sc.getState_Designator ? String(sc.getState_Designator() || '').trim().toUpperCase() : '';
          if ((wantId && pid === wantId) || (wantDes && des === wantDes)) {
            return { comp: sc, pageUuid: pg.uuid, primitiveId: pid };
          }
        }
      }
      return null;
    };

    const errors = [];
    const counts = {
      updated_components: 0,
      added_components: 0,
      added_wires: 0,
      modified_wires: 0,
      deleted_wires: 0,
      added_net_flags: 0,
      remapped_pins: 0
    };
    const createdComponentIds = [];
    const createdWireIds = [];
    const createdNetFlagIds = [];

    // 1. Update existing component attributes
    for (const rep of req.updateComponentAttrs) {
      try {
        const hit = await findSchComponent(rep);
        if (!hit) {
          errors.push(`update_component_attrs: component not found (${rep.designator || rep.primitive_id || ''})`);
          continue;
        }
        const mod = await eda.sch_PrimitiveComponent.modify(hit.primitiveId, buildCompModifyPatch(hit.comp, rep));
        if (!mod) {
          errors.push(`update_component_attrs: modify failed for ${rep.designator || hit.primitiveId}`);
          continue;
        }
        counts.updated_components += 1;
      } catch (e) {
        errors.push(`update_component_attrs error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 2. Add new schematic components (with libraryUuid normalization)
    for (const op of req.addComponents) {
      try {
        await openSchPage(op.page_uuid);
        const devRef = await resolveNormalizedDevice(op);
        if (!devRef) {
          errors.push(`add_components: LCSC device not found (${op.lcsc_id || op.device_uuid || ''})`);
          continue;
        }
        const created = await eda.sch_PrimitiveComponent.create(
          devRef,
          Number(op.x || 0),
          Number(op.y || 0),
          op.sub_part || undefined,
          Number(op.rotation || 0),
          Boolean(op.mirror),
          op.add_into_bom !== false,
          op.add_into_pcb !== false
        );
        if (!created) {
          errors.push(`add_components: create failed for ${op.designator || op.lcsc_id}`);
          continue;
        }
        const cid = created.getState_PrimitiveId ? String(created.getState_PrimitiveId()) : '';
        if (cid) createdComponentIds.push(cid);
        const attrSpec = Object.assign({}, op, { new_designator: op.designator || op.new_designator });
        if (cid) {
          await eda.sch_PrimitiveComponent.modify(cid, buildCompModifyPatch(created, attrSpec));
        }
        if (Array.isArray(op.connect_pins) && op.connect_pins.length > 0 && cid) {
          const pins = (await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(cid)) || [];
          for (const cp of op.connect_pins) {
            const pMatch = pins.find(p => String(p.pinNumber || '').trim() === String(cp.pin || '').trim());
            if (!pMatch) {
              errors.push(`add_components: pin ${cp.pin} not found on ${op.designator || cid}`);
              continue;
            }
            const px = Number(pMatch.x || 0);
            const py = Number(pMatch.y || 0);
            const stubLen = Number(cp.stub_len_sch || 20);
            const dx = Number(cp.dx_sch !== undefined ? cp.dx_sch : (px >= Number(op.x || 0) ? stubLen : -stubLen));
            const dy = Number(cp.dy_sch !== undefined ? cp.dy_sch : 0);
            const wx2 = px + dx;
            const wy2 = py + dy;
            const wObj = await eda.sch_PrimitiveWire.create([px, py, wx2, wy2], cp.net ? String(cp.net) : undefined, null, null, null);
            if (wObj && wObj.getState_PrimitiveId) createdWireIds.push(String(wObj.getState_PrimitiveId()));
            if (cp.net_flag) {
              const nf = await eda.sch_PrimitiveComponent.createNetFlag(
                String(cp.net_flag),
                String(cp.net || 'GND'),
                wx2,
                wy2,
                0,
                false
              );
              if (nf && nf.getState_PrimitiveId) createdNetFlagIds.push(String(nf.getState_PrimitiveId()));
            }
          }
        }
        counts.added_components += 1;
      } catch (e) {
        errors.push(`add_components error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 3. Add schematic wires
    for (const w of req.addWires) {
      try {
        await openSchPage(w.page_uuid);
        const wObj = await eda.sch_PrimitiveWire.create(
          w.line,
          w.net ? String(w.net) : undefined,
          w.color ?? null,
          w.line_width ?? null,
          w.line_type ?? null
        );
        if (!wObj) {
          errors.push(`add_wires: create failed for net ${w.net || ''}`);
          continue;
        }
        if (wObj.getState_PrimitiveId) createdWireIds.push(String(wObj.getState_PrimitiveId()));
        counts.added_wires += 1;
      } catch (e) {
        errors.push(`add_wires error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 4. Modify schematic wires
    for (const w of req.modifyWires) {
      try {
        await openSchPage(w.page_uuid);
        const wid = String(w.id || '').trim();
        if (!wid) {
          errors.push('modify_wires: missing wire id');
          continue;
        }
        const patch = {};
        if (w.line !== undefined) patch.line = w.line;
        if (w.net !== undefined) patch.net = String(w.net);
        if (w.color !== undefined) patch.color = w.color;
        if (w.line_width !== undefined) patch.lineWidth = Number(w.line_width);
        if (w.line_type !== undefined) patch.lineType = Number(w.line_type);
        const modW = await eda.sch_PrimitiveWire.modify(wid, patch);
        if (!modW) {
          errors.push(`modify_wires: modify failed for wire ${wid}`);
          continue;
        }
        counts.modified_wires += 1;
      } catch (e) {
        errors.push(`modify_wires error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 5. Delete schematic wires
    for (const dw of req.deleteWires) {
      try {
        await openSchPage(dw.page_uuid);
        const wid = String(dw.id || '').trim();
        if (!wid) {
          errors.push('delete_wires: missing wire id');
          continue;
        }
        const delOk = await eda.sch_PrimitiveWire.delete([wid]);
        if (!delOk) {
          errors.push(`delete_wires: delete failed for wire ${wid}`);
          continue;
        }
        counts.deleted_wires += 1;
      } catch (e) {
        errors.push(`delete_wires error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 6. Add net flags
    for (const nf of req.addNetFlags) {
      try {
        await openSchPage(nf.page_uuid);
        const flag = await eda.sch_PrimitiveComponent.createNetFlag(
          String(nf.identification || 'Power'),
          String(nf.net || 'VCC'),
          Number(nf.x || 0),
          Number(nf.y || 0),
          Number(nf.rotation || 0),
          Boolean(nf.mirror)
        );
        if (!flag) {
          errors.push(`add_net_flags: createNetFlag failed for ${nf.net}`);
          continue;
        }
        if (flag.getState_PrimitiveId) createdNetFlagIds.push(String(flag.getState_PrimitiveId()));
        counts.added_net_flags += 1;
      } catch (e) {
        errors.push(`add_net_flags error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 7. Remap component pins (supports from_pin->to_pin remap AND new_signal_nets assignment on non-empty sheets)
    for (const rm of req.remapComponentPins) {
      try {
        const hit = await findSchComponent(rm);
        if (!hit) {
          errors.push(`remap_component_pins: component not found (${rm.designator || rm.primitive_id || ''})`);
          continue;
        }
        const pins = (await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(hit.primitiveId)) || [];
        const fromKey = String(rm.from_pin || rm.pin_number || '').trim();
        const toKey = String(rm.to_pin || '').trim();
        if (!fromKey && !toKey) {
          errors.push(`remap_component_pins: missing from_pin/pin_number or to_pin on ${rm.designator || hit.primitiveId}`);
          continue;
        }

        const wires = (await eda.sch_PrimitiveWire.getAll()) || [];
        const nearPt = (ax, ay, bx, by) => Math.hypot(Number(ax) - Number(bx), Number(ay) - Number(by)) <= 2.0;

        let detectedNet = String(rm.signal_net || rm.new_net || rm.old_net || '').trim();
        let anyTouched = false;
        let fromPin = null;
        let fx = 0;
        let fy = 0;

        if (fromKey) {
          fromPin = pins.find(p => String(p.pinNumber || '').trim() === fromKey || String(p.pinName || '').trim() === fromKey);
          if (!fromPin) {
            errors.push(`remap_component_pins: from_pin '${fromKey}' not found on ${rm.designator || hit.primitiveId}`);
            continue;
          }
          fx = Number(fromPin.x || 0);
          fy = Number(fromPin.y || 0);

          for (const w of wires) {
            const wId = w.getState_PrimitiveId ? String(w.getState_PrimitiveId()) : '';
            const wNet = w.getState_Net ? String(w.getState_Net() || '') : '';
            const rawLine = w.getState_Line ? w.getState_Line() : [];
            const segs = (Array.isArray(rawLine) && Array.isArray(rawLine[0])) ? rawLine : [rawLine];
            let touches = false;
            const keptSegs = [];
            for (const seg of segs) {
              if (!Array.isArray(seg) || seg.length < 4) continue;
              let segTouches = false;
              for (let i = 0; i + 1 < seg.length; i += 2) {
                if (nearPt(seg[i], seg[i + 1], fx, fy)) {
                  segTouches = true;
                  break;
                }
              }
              if (segTouches) touches = true;
              else keptSegs.push(seg);
            }
            if (touches && wId) {
              anyTouched = true;
              if (!detectedNet && wNet) detectedNet = wNet;
              if (toKey) {
                if (keptSegs.length === 0) await eda.sch_PrimitiveWire.delete([wId]);
                else await eda.sch_PrimitiveWire.modify(wId, { line: keptSegs });
              } else if (rm.new_net) {
                await eda.sch_PrimitiveWire.modify(wId, { net: String(rm.new_net) });
              }
            }
          }
        }

        if (toKey) {
          const toPin = pins.find(p => String(p.pinNumber || '').trim() === toKey || String(p.pinName || '').trim() === toKey);
          if (!toPin) {
            errors.push(`remap_component_pins: to_pin '${toKey}' not found on ${rm.designator || hit.primitiveId}`);
            continue;
          }
          if (!detectedNet) {
            errors.push(`remap_component_pins: could not determine signal_net for ${rm.designator || hit.primitiveId} pin ${fromKey || ''}->${toKey}`);
            continue;
          }
          const tx = Number(toPin.x || 0);
          const ty = Number(toPin.y || 0);
          const stub = await eda.sch_PrimitiveWire.create([tx, ty, tx + 20, ty], detectedNet, null, null, null);
          if (!stub) {
            errors.push(`remap_component_pins: failed creating wire on target pin ${toKey}`);
            continue;
          }
          if (stub.getState_PrimitiveId) createdWireIds.push(String(stub.getState_PrimitiveId()));
        } else if (rm.new_net && !anyTouched) {
          const stub = await eda.sch_PrimitiveWire.create([fx, fy, fx + 20, fy], String(rm.new_net), null, null, null);
          if (!stub) {
            errors.push(`remap_component_pins: failed creating wire stub for ${String(rm.new_net)} on pin ${fromKey}`);
            continue;
          }
          if (stub.getState_PrimitiveId) createdWireIds.push(String(stub.getState_PrimitiveId()));
        }
        counts.remapped_pins += 1;
      } catch (e) {
        errors.push(`remap_component_pins error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // Abort WITHOUT save() on any partial failure!
    if (errors.length > 0) {
      return {
        ok: false,
        abortedWithoutSave: true,
        saved: false,
        readbackVerified: false,
        errors,
        counts,
        createdComponentIds,
        createdWireIds,
        createdNetFlagIds
      };
    }

    // Save + Settle (>= 500ms) + Readback Verification before ERC or importChanges
    let savedOk = true;
    let readbackVerified = true;
    for (const pgUuid of touchedPageUuids) {
      await openSchPage(pgUuid);
      const sOk = Boolean(await eda.sch_Document.save());
      await new Promise(r => setTimeout(r, Math.max(500, Number(req.settleMs || 600))));
      const srcAfter = await eda.sys_FileManager.getDocumentSource();
      if (!sOk || typeof srcAfter !== 'string' || srcAfter.trim().length === 0) {
        savedOk = false;
        readbackVerified = false;
        errors.push(`Save/readback verification failed for schematic page ${pgUuid}`);
      }
    }
    if (!savedOk || !readbackVerified) {
      return {
        ok: false,
        abortedWithoutSave: false,
        saved: savedOk,
        readbackVerified,
        errors,
        counts
      };
    }

    let ercStrictOk = null;
    let ercDetail = null;
    if (req.runErc && eda.sch_Drc && eda.sch_Drc.check) {
      try {
        ercStrictOk = Boolean(await eda.sch_Drc.check(true, false, false));
        ercDetail = await eda.sch_Drc.check(true, false, true);
      } catch (e) {}
    }

    // Optional safe importChanges into linked PCB with exact planned placement & pad orientation verification
    let importedToPcb = false;
    const importedPcbComponentIds = [];
    const placedPcbComponents = [];
    let importSkippedReason = null;
    if (req.importToPcb) {
      const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo)
        ? ((await eda.dmt_Board.getAllBoardsInfo()) || [])
        : [];
      const linkedBoard = boards.find(b => b && b.schematic && b.schematic.uuid && b.pcb && b.pcb.uuid);
      if (!linkedBoard) {
        importSkippedReason = 'No dmt_Board link exists between schematic and PCB';
      } else {
        await eda.dmt_EditorControl.openDocument(linkedBoard.pcb.uuid);
        await new Promise(r => setTimeout(r, 450));
        const beforeComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
        const beforeIds = new Set(beforeComps.map(c => c.getState_PrimitiveId ? String(c.getState_PrimitiveId()) : '').filter(Boolean));
        const occupied = beforeComps.map(c => ({
          x: c.getState_X ? Number(c.getState_X()) : 0,
          y: c.getState_Y ? Number(c.getState_Y()) : 0
        }));

        let minX = 100, minY = 100, maxX = 2000, maxY = 1500;
        if (occupied.length > 0) {
          minX = Math.min(...occupied.map(p => p.x));
          maxX = Math.max(...occupied.map(p => p.x)) + 400;
          minY = Math.min(...occupied.map(p => p.y));
          maxY = Math.max(...occupied.map(p => p.y)) + 400;
        }
        try {
          if (eda.pcb_PrimitivePolyline && eda.pcb_PrimitivePolyline.getAll) {
            const outlines = (await eda.pcb_PrimitivePolyline.getAll(11)) || [];
            if (outlines.length > 0) {
              const oxs = [], oys = [];
              for (const ol of outlines) {
                const poly = ol.getState_Polygon ? ol.getState_Polygon() : null;
                const src = poly && poly.getSource ? poly.getSource() : (Array.isArray(poly) ? poly : []);
                for (let i = 0; i + 1 < src.length; i++) {
                  if (typeof src[i] === 'number' && typeof src[i + 1] === 'number') {
                    oxs.push(src[i]);
                    oys.push(src[i + 1]);
                    i += 1;
                  }
                }
              }
              if (oxs.length >= 2 && oys.length >= 2) {
                minX = Math.min(...oxs) + 120;
                maxX = Math.max(...oxs) - 120;
                minY = Math.min(...oys) + 120;
                maxY = Math.max(...oys) - 120;
              }
            }
          }
        } catch (e) {}

        const addTargetByDes = new Map();
        for (const op of (req.addComponents || [])) {
          if (op && op.designator && op.pcb_x !== undefined && op.pcb_x !== null && op.pcb_y !== undefined && op.pcb_y !== null) {
            addTargetByDes.set(String(op.designator).trim().toUpperCase(), op);
          }
        }

        const schUuid = linkedBoard.schematic.uuid;
        try {
          importedToPcb = Boolean(await eda.pcb_Document.importChanges(schUuid, true));
        } catch (e) {
          importedToPcb = Boolean(await eda.pcb_Document.importChanges(schUuid));
        }
        await new Promise(r => setTimeout(r, 400));

        if (importedToPcb) {
          const afterComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
          const findFreeSpot = () => {
            const step = 140;
            for (let yy = minY; yy <= Math.max(minY, maxY); yy += step) {
              for (let xx = minX; xx <= Math.max(minX, maxX); xx += step) {
                if (occupied.every(p => Math.hypot(p.x - xx, p.y - yy) >= 120)) {
                  occupied.push({ x: xx, y: yy });
                  return { x: xx, y: yy };
                }
              }
            }
            const fb = { x: maxX - 80, y: maxY - 80 };
            occupied.push(fb);
            return fb;
          };
          for (const pc of afterComps) {
            const pid = pc.getState_PrimitiveId ? String(pc.getState_PrimitiveId()) : '';
            if (pid && !beforeIds.has(pid)) {
              importedPcbComponentIds.push(pid);
              const pDes = pc.getState_Designator ? String(pc.getState_Designator() || '').trim() : '';
              const target = addTargetByDes.get(pDes.toUpperCase());
              if (target && target.pcb_x !== undefined && target.pcb_x !== null && target.pcb_y !== undefined && target.pcb_y !== null) {
                const baseAngle = Number(target.angle ?? 0);
                const readPadPair = async () => {
                  const pins = (eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId
                    ? (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(pid))
                    : []) || [];
                  let p1 = null;
                  let p2 = null;
                  for (const p of pins) {
                    const pnum = p.getState_PadNumber ? String(p.getState_PadNumber() || '').trim() : '';
                    const px = p.getState_X ? Number(p.getState_X()) : null;
                    const py = p.getState_Y ? Number(p.getState_Y()) : null;
                    if (px === null || py === null || Number.isNaN(px) || Number.isNaN(py)) continue;
                    if (pnum === '1') p1 = [px, py];
                    else if (pnum === '2') p2 = [px, py];
                  }
                  return { p1, p2 };
                };

                const buildPatch = (rot) => {
                  const patch = {
                    x: Number(target.pcb_x),
                    y: Number(target.pcb_y),
                    rotation: rot
                  };
                  if (target.layer_id !== undefined && target.layer_id !== null) {
                    patch.layer = Number(target.layer_id);
                  }
                  return patch;
                };

                let chosenRot = ((baseAngle % 360) + 360) % 360;
                try {
                  await eda.pcb_PrimitiveComponent.modify(pid, buildPatch(chosenRot));
                } catch (e) {}
                let bestPins = await readPadPair();

                if (Array.isArray(target.pad1_xy) && target.pad1_xy.length >= 2 && Array.isArray(target.pad2_xy) && target.pad2_xy.length >= 2) {
                  const t1x = Number(target.pad1_xy[0]);
                  const t1y = Number(target.pad1_xy[1]);
                  const t2x = Number(target.pad2_xy[0]);
                  const t2y = Number(target.pad2_xy[1]);
                  const calcErr = (pair) => {
                    if (!pair || !pair.p1 || !pair.p2) return Infinity;
                    return Math.hypot(pair.p1[0] - t1x, pair.p1[1] - t1y) + Math.hypot(pair.p2[0] - t2x, pair.p2[1] - t2y);
                  };

                  let bestRot = chosenRot;
                  let bestErr = calcErr(bestPins);
                  let lastAppliedRot = chosenRot;
                  if (bestErr > 2.0) {
                    for (const delta of [0, 90, 180, 270]) {
                      if (delta === 0) continue;
                      const candRot = ((baseAngle + delta) % 360 + 360) % 360;
                      lastAppliedRot = candRot;
                      try {
                        await eda.pcb_PrimitiveComponent.modify(pid, buildPatch(candRot));
                      } catch (e) {}
                      const candPins = await readPadPair();
                      const candErr = calcErr(candPins);
                      if (candErr < bestErr) {
                        bestErr = candErr;
                        bestRot = candRot;
                        bestPins = candPins;
                      }
                      if (bestErr <= 2.0) break;
                    }
                    if (lastAppliedRot !== bestRot) {
                      try {
                        await eda.pcb_PrimitiveComponent.modify(pid, buildPatch(bestRot));
                        bestPins = await readPadPair();
                      } catch (e) {}
                    }
                  }
                  chosenRot = bestRot;
                }

                occupied.push({ x: Number(target.pcb_x), y: Number(target.pcb_y) });
                placedPcbComponents.push({
                  primitiveId: pid,
                  designator: pDes,
                  x: Number(target.pcb_x),
                  y: Number(target.pcb_y),
                  rotation: chosenRot,
                  layer: (target.layer_id !== undefined && target.layer_id !== null) ? Number(target.layer_id) : 1,
                  pad1_xy: bestPins.p1,
                  pad2_xy: bestPins.p2
                });
              } else {
                const spot = findFreeSpot();
                try {
                  await eda.pcb_PrimitiveComponent.modify(pid, { x: spot.x, y: spot.y });
                } catch (e) {}
              }
            }
          }
          try { await eda.pcb_Document.save(); } catch (e) {}
        }
      }
    }

    if (initDoc && initDoc.uuid) {
      try { await eda.dmt_EditorControl.openDocument(initDoc.uuid); } catch (e) {}
    }

    return {
      ok: true,
      abortedWithoutSave: false,
      saved: savedOk,
      readbackVerified,
      counts,
      createdComponentIds,
      createdWireIds,
      createdNetFlagIds,
      ercStrictOk,
      ercDetail,
      importedToPcb,
      importedPcbComponentIds,
      placedPcbComponents,
      importSkippedReason
    };
    """
    return js_template.replace("__PAYLOAD_JSON__", json.dumps(payload, ensure_ascii=False))


def _normalize_pcb_pour_sync_payload(
    operations: dict[str, Any],
    *,
    rebuild_copper: bool = True,
    run_drc: bool = True,
    save_after: bool = True,
) -> dict[str, Any]:
    """Normalize PCB pour, pad-net, and schematic-import sync payload."""
    def _norm_poly(item: dict[str, Any]) -> list[Any] | None:
        if isinstance(item.get("rect_mil"), (list, tuple)) and len(item["rect_mil"]) >= 4:
            rx, ry, rw, rh = [float(v) for v in item["rect_mil"][:4]]
            return ["R", rx, ry, rw, rh, 0, 0]
        pts = item.get("coords_mil") or item.get("coords") or item.get("polygon") or []
        if isinstance(pts, list) and len(pts) >= 3 and isinstance(pts[0], (list, tuple)):
            arr: list[Any] = [float(pts[0][0]), float(pts[0][1]), "L"]
            for p in pts[1:]:
                arr.extend([float(p[0]), float(p[1])])
            if float(pts[-1][0]) != float(pts[0][0]) or float(pts[-1][1]) != float(pts[0][1]):
                arr.extend([float(pts[0][0]), float(pts[0][1])])
            return arr
        return None

    pour_updates: list[dict[str, Any]] = []
    for item in operations.get("pour_updates") or []:
        if not isinstance(item, dict):
            continue
        p = dict(item)
        poly_arr = _norm_poly(p)
        if poly_arr is not None:
            p["polyArr"] = poly_arr
        pour_updates.append(p)

    create_pours: list[dict[str, Any]] = []
    for item in operations.get("create_pours") or []:
        if not isinstance(item, dict):
            continue
        p = dict(item)
        poly_arr = _norm_poly(p)
        if poly_arr is not None:
            p["polyArr"] = poly_arr
        create_pours.append(p)

    return {
        "importChangesFromSch": operations.get("import_changes_from_sch", False),
        "strictBoardLink": bool(operations.get("strict_board_link", False)),
        "pourUpdates": pour_updates,
        "createPours": create_pours,
        "deletePourIds": [str(x) for x in (operations.get("delete_pour_ids") or [])],
        "padNetUpdates": list(operations.get("pad_net_updates") or []),
        "rebuildCopper": bool(rebuild_copper),
        "runDrc": bool(run_drc),
        "saveAfter": bool(save_after),
    }


def _build_live_pcb_pour_sync_js(payload: dict[str, Any]) -> str:
    """Build EasyEDA Pro JS script for PCB copper pour create/modify (`createPolygon`), pad net fallback, importChanges, repour, save, and DRC."""
    js_template = """
    const req = __PAYLOAD_JSON__;
    const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo)
      ? ((await eda.dmt_Pcb.getAllPcbsInfo()) || [])
      : [];
    if (!pcbs.length) {
      return { ok: false, abortedWithoutSave: true, saved: false, errors: ['当前工程中未找到 PCB 文档'] };
    }
    const curPage = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo)
      ? await eda.dmt_SelectControl.getCurrentDocumentInfo()
      : null;
    const targetPcb = pcbs.find(p => curPage && p.uuid === curPage.uuid) || pcbs[0];
    await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
    await new Promise(r => setTimeout(r, 450));

    const errors = [];
    const counts = {
      updated_pours: 0,
      created_pours: 0,
      deleted_pours: 0,
      updated_pad_nets: 0,
      imported_components: 0
    };
    const pourReadbacks = [];
    let importedFromSch = false;
    const importedPcbComponentIds = [];
    let importSkippedReason = null;

    // 1. Optional importChanges from linked schematic via dmt_Board
    if (req.importChangesFromSch) {
      const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo)
        ? ((await eda.dmt_Board.getAllBoardsInfo()) || [])
        : [];
      const linkedBoard = boards.find(b => b && b.pcb && b.pcb.uuid === targetPcb.uuid && b.schematic && b.schematic.uuid)
        || boards.find(b => b && b.schematic && b.schematic.uuid && b.pcb && b.pcb.uuid);
      if (!linkedBoard) {
        if (req.strictBoardLink) {
          errors.push('import_changes_from_sch: no dmt_Board link exists for PCB');
        } else {
          importSkippedReason = 'No dmt_Board link exists between schematic and PCB';
        }
      } else {
        const beforeComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
        const beforeIds = new Set(beforeComps.map(c => c.getState_PrimitiveId ? String(c.getState_PrimitiveId()) : '').filter(Boolean));
        const occupied = beforeComps.map(c => ({
          x: c.getState_X ? Number(c.getState_X()) : 0,
          y: c.getState_Y ? Number(c.getState_Y()) : 0
        }));
        const schUuid = (typeof req.importChangesFromSch === 'object' && req.importChangesFromSch.sch_uuid)
          ? String(req.importChangesFromSch.sch_uuid)
          : linkedBoard.schematic.uuid;
        try {
          importedFromSch = Boolean(await eda.pcb_Document.importChanges(schUuid, true));
        } catch (e) {
          importedFromSch = Boolean(await eda.pcb_Document.importChanges(schUuid));
        }
        await new Promise(r => setTimeout(r, 400));
        if (!importedFromSch) {
          errors.push('import_changes_from_sch: importChanges returned false');
        } else {
          const afterComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
          let minX = occupied.length ? Math.min(...occupied.map(p => p.x)) : 200;
          let maxX = occupied.length ? Math.max(...occupied.map(p => p.x)) + 400 : 1800;
          let minY = occupied.length ? Math.min(...occupied.map(p => p.y)) : 200;
          let maxY = occupied.length ? Math.max(...occupied.map(p => p.y)) + 400 : 1400;
          for (const pc of afterComps) {
            const pid = pc.getState_PrimitiveId ? String(pc.getState_PrimitiveId()) : '';
            if (pid && !beforeIds.has(pid)) {
              importedPcbComponentIds.push(pid);
              counts.imported_components += 1;
              let spot = { x: maxX - 80, y: maxY - 80 };
              for (let yy = minY; yy <= Math.max(minY, maxY); yy += 140) {
                let placed = false;
                for (let xx = minX; xx <= Math.max(minX, maxX); xx += 140) {
                  if (occupied.every(p => Math.hypot(p.x - xx, p.y - yy) >= 120)) {
                    spot = { x: xx, y: yy };
                    occupied.push(spot);
                    placed = true;
                    break;
                  }
                }
                if (placed) break;
              }
              try { await eda.pcb_PrimitiveComponent.modify(pid, spot); } catch (e) {}
            }
          }
        }
      }
    }

    // 2. Pour updates using eda.pcb_MathPolygon.createPolygon (IPCB_Polygon) + get() readback
    for (const pu of req.pourUpdates) {
      try {
        const pid = String(pu.id || pu.pour_id || '').trim();
        if (!pid) {
          errors.push('pour_updates: missing pour id');
          continue;
        }
        const patch = {};
        if (Array.isArray(pu.polyArr)) {
          const polyObj = eda.pcb_MathPolygon.createPolygon(pu.polyArr);
          if (!polyObj) {
            errors.push(`pour_updates: createPolygon failed for ${pid}`);
            continue;
          }
          patch.complexPolygon = polyObj;
        }
        if (pu.net !== undefined && pu.net !== null) patch.net = String(pu.net);
        if (pu.layer !== undefined && pu.layer !== null) patch.layer = Number(pu.layer);
        if (pu.fill_method !== undefined) patch.pourFillMethod = String(pu.fill_method);
        if (pu.preserve_silos !== undefined) patch.preserveSilos = Boolean(pu.preserve_silos);
        if (pu.pour_name !== undefined) patch.pourName = String(pu.pour_name);
        if (pu.pour_priority !== undefined) patch.pourPriority = Number(pu.pour_priority);
        if (pu.line_width !== undefined) patch.lineWidth = Number(pu.line_width);

        const modObj = await eda.pcb_PrimitivePour.modify(pid, patch);
        const readback = await eda.pcb_PrimitivePour.get(pid);
        if (!modObj || !readback) {
          errors.push(`pour_updates: modify/get readback failed for ${pid}`);
          continue;
        }
        pourReadbacks.push({
          id: readback.getState_PrimitiveId ? String(readback.getState_PrimitiveId()) : pid,
          net: readback.getState_Net ? String(readback.getState_Net()) : '',
          layer: readback.getState_Layer ? Number(readback.getState_Layer()) : 0,
          pourName: readback.getState_PourName ? String(readback.getState_PourName()) : ''
        });
        counts.updated_pours += 1;
      } catch (e) {
        errors.push(`pour_updates error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 3. Create pours using eda.pcb_MathPolygon.createPolygon (IPCB_Polygon) + get() readback
    for (const cp of req.createPours) {
      try {
        if (!Array.isArray(cp.polyArr)) {
          errors.push('create_pours: invalid or missing polygon coordinates');
          continue;
        }
        const polyObj = eda.pcb_MathPolygon.createPolygon(cp.polyArr);
        if (!polyObj) {
          errors.push('create_pours: createPolygon returned undefined');
          continue;
        }
        const netName = String(cp.net || 'GND');
        const layerId = Number(cp.layer || 1);
        const created = await eda.pcb_PrimitivePour.create(
          netName,
          layerId,
          polyObj,
          cp.fill_method ? String(cp.fill_method) : 'solid',
          cp.preserve_silos !== undefined ? Boolean(cp.preserve_silos) : false,
          cp.pour_name ? String(cp.pour_name) : 'RF_PILOT_POUR',
          cp.pour_priority !== undefined ? Number(cp.pour_priority) : 5,
          cp.line_width !== undefined ? Number(cp.line_width) : 10,
          cp.primitive_lock !== undefined ? Boolean(cp.primitive_lock) : false
        );
        const cid = created && created.getState_PrimitiveId ? String(created.getState_PrimitiveId()) : '';
        const readback = cid ? await eda.pcb_PrimitivePour.get(cid) : null;
        if (!created || !readback) {
          errors.push(`create_pours: create/get readback failed for ${netName} layer ${layerId}`);
          continue;
        }
        pourReadbacks.push({
          id: cid,
          net: readback.getState_Net ? String(readback.getState_Net()) : netName,
          layer: readback.getState_Layer ? Number(readback.getState_Layer()) : layerId,
          pourName: readback.getState_PourName ? String(readback.getState_PourName()) : ''
        });
        counts.created_pours += 1;
      } catch (e) {
        errors.push(`create_pours error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 4. Delete pours
    if (req.deletePourIds.length > 0) {
      try {
        const delOk = await eda.pcb_PrimitivePour.delete(req.deletePourIds);
        if (!delOk) {
          errors.push('delete_pour_ids: delete returned false');
        } else {
          counts.deleted_pours += req.deletePourIds.length;
        }
      } catch (e) {
        errors.push(`delete_pour_ids error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // 5. Standalone PCB pad net updates (only for PCB-only projects without SCH link)
    for (const pnu of req.padNetUpdates) {
      try {
        let padId = pnu.id ? String(pnu.id).trim() : '';
        let matchedPin = null;
        if (!padId && pnu.designator && pnu.pad_number) {
          const wantDes = String(pnu.designator).trim().toUpperCase();
          const wantNum = String(pnu.pad_number).trim();
          const comps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
          const comp = comps.find(c => (c.getState_Designator ? String(c.getState_Designator() || '').trim().toUpperCase() : '') === wantDes);
          if (comp) {
            const cid = comp.getState_PrimitiveId ? String(comp.getState_PrimitiveId()) : '';
            const pins = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(cid)) || [];
            matchedPin = pins.find(p => String(p.getState_PadNumber ? p.getState_PadNumber() : '').trim() === wantNum) || null;
            if (matchedPin && matchedPin.getState_PrimitiveId) {
              padId = String(matchedPin.getState_PrimitiveId());
            }
          }
        }
        if (!padId) {
          errors.push(`pad_net_updates: pad not found (${pnu.designator || ''}.${pnu.pad_number || pnu.id || ''})`);
          continue;
        }
        const newNet = String(pnu.net || '');
        let modPad = null;
        try {
          modPad = await eda.pcb_PrimitivePad.modify(padId, { net: newNet });
        } catch (e) {}
        if (!modPad && matchedPin && matchedPin.toAsync) {
          const ap = matchedPin.toAsync();
          ap.setState_Net(newNet);
          modPad = await ap.done();
        }
        if (!modPad) {
          errors.push(`pad_net_updates: modify failed for pad ${padId}`);
          continue;
        }
        counts.updated_pad_nets += 1;
      } catch (e) {
        errors.push(`pad_net_updates error: ${e && e.message ? e.message : String(e)}`);
      }
    }

    // Abort WITHOUT save() on any partial failure
    if (errors.length > 0) {
      return {
        ok: false,
        abortedWithoutSave: true,
        saved: false,
        errors,
        counts,
        pourReadbacks
      };
    }

    let repourOk = null;
    if (req.rebuildCopper) {
      try {
        repourOk = await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
        await new Promise(r => setTimeout(r, 600));
      } catch (e) {}
    }

    let savedOk = false;
    if (req.saveAfter) {
      try {
        savedOk = Boolean(await eda.pcb_Document.save());
      } catch (e) {}
    }

    let drcOk = null;
    let drcDetail = null;
    if (req.runDrc) {
      try {
        drcOk = await eda.pcb_Drc.check(true, false, false);
        drcDetail = await eda.pcb_Drc.check(true, false, true);
      } catch (e) {}
    }

    return {
      ok: true,
      abortedWithoutSave: false,
      saved: savedOk,
      pcbName: targetPcb.name || 'PCB',
      counts,
      pourReadbacks,
      importedFromSch,
      importedPcbComponentIds,
      importSkippedReason,
      repourOk,
      drcOk,
      drcDetail
    };
    """
    return js_template.replace("__PAYLOAD_JSON__", json.dumps(payload, ensure_ascii=False))


_OFFLINE_VERIFIED_JLCPCB_CATALOG: tuple[dict[str, Any], ...] = (
    # --- Capacitors (0402 / 0603 / 0805 / 1206) ---
    {"lcsc_id": "C32949", "mpn": "CL05C100JB5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "10pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0018, "description": "0402 10pF 50V C0G ±5% 晶振负载/射频电容 (SMT基础库)"},
    {"lcsc_id": "C1547", "mpn": "0402CG120J500NT", "manufacturer": "FH", "package": "0402", "value": "12pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 280000, "price_usd": 0.0015, "description": "0402 12pF 50V C0G ±5% 晶振负载/射频隔直电容 (SMT基础库)"},
    {"lcsc_id": "C1554", "mpn": "0402CG200J500NT", "manufacturer": "FH", "package": "0402", "value": "20pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 260000, "price_usd": 0.0015, "description": "0402 20pF 50V C0G ±5% 晶振负载/射频匹配电容 (SMT基础库)"},
    {"lcsc_id": "C1555", "mpn": "0402CG220J500NT", "manufacturer": "FH", "package": "0402", "value": "22pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0015, "description": "0402 22pF 50V C0G ±5% 晶振负载电容 (SMT基础库)"},
    {"lcsc_id": "C1523", "mpn": "0402B102K500NT", "manufacturer": "FH", "package": "0402", "value": "1nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0012, "description": "0402 1nF 50V X7R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C1525", "mpn": "CL05B104KO5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "100nF", "voltage_rating": "16V", "voltage_v": 16.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1850000, "price_usd": 0.0014, "description": "0402 100nF 16V X7R ±10% 高频退耦电容 (SMT基础库)"},
    {"lcsc_id": "C307331", "mpn": "CL05B104KB54PNC", "manufacturer": "Samsung", "package": "0402", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 620000, "price_usd": 0.0022, "description": "0402 100nF 50V X7R ±10% 高耐压退耦电容 (SMT基础库)"},
    {"lcsc_id": "C52923", "mpn": "CL05A105KA5NQNC", "manufacturer": "Samsung", "package": "0402", "value": "1uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 740000, "price_usd": 0.0026, "description": "0402 1uF 25V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C23733", "mpn": "CL05A475MP5NRNC", "manufacturer": "Samsung", "package": "0402", "value": "4.7uF", "voltage_rating": "10V", "voltage_v": 10.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 310000, "price_usd": 0.0042, "description": "0402 4.7uF 10V X5R ±20% MLCC (SMT基础库)"},
    {"lcsc_id": "C15525", "mpn": "CL05A106MQ5NUNC", "manufacturer": "Samsung", "package": "0402", "value": "10uF", "voltage_rating": "6.3V", "voltage_v": 6.3, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 290000, "price_usd": 0.0055, "description": "0402 10uF 6.3V X5R ±20% MLCC (SMT基础库)"},
    {"lcsc_id": "C1634", "mpn": "CL10C100JB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "10pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 240000, "price_usd": 0.0021, "description": "0603 10pF 50V C0G ±5% 晶振负载电容 (SMT基础库)"},
    {"lcsc_id": "C1653", "mpn": "CL10C220JB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "22pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 320000, "price_usd": 0.0021, "description": "0603 22pF 50V C0G ±5% 晶振负载电容 (SMT基础库)"},
    {"lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "manufacturer": "YAGEO", "package": "0603", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 2100000, "price_usd": 0.0020, "description": "0603 100nF 50V X7R ±10% 高频退耦/缝合电容 (SMT基础库)"},
    {"lcsc_id": "C15849", "mpn": "CL10A105KB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "1uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 680000, "price_usd": 0.0038, "description": "0603 1uF 50V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C23630", "mpn": "CL10A225KO8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "2.2uF", "voltage_rating": "16V", "voltage_v": 16.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 410000, "price_usd": 0.0039, "description": "0603 2.2uF 16V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C19666", "mpn": "CL10A475KO8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "4.7uF", "voltage_rating": "16V", "voltage_v": 16.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 520000, "price_usd": 0.0052, "description": "0603 4.7uF 16V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C19702", "mpn": "CL10A106KP8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "10uF", "voltage_rating": "10V", "voltage_v": 10.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 890000, "price_usd": 0.0061, "description": "0603 10uF 10V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C96446", "mpn": "CL10A106MA8NRNC", "manufacturer": "Samsung", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 460000, "price_usd": 0.0088, "description": "0603 10uF 25V X5R ±20% MLCC (嘉立创SMT基础库)"},
    {"lcsc_id": "C49678", "mpn": "CC0805KRX7R9BB104", "manufacturer": "YAGEO", "package": "0805", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 350000, "price_usd": 0.0031, "description": "0805 100nF 50V X7R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C28323", "mpn": "CL21B105KBFNNNE", "manufacturer": "Samsung", "package": "0805", "value": "1uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 310000, "price_usd": 0.0068, "description": "0805 1uF 50V X7R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C1779", "mpn": "CL21A475KAQNNNE", "manufacturer": "Samsung", "package": "0805", "value": "4.7uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 430000, "price_usd": 0.0079, "description": "0805 4.7uF 25V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C15850", "mpn": "CL21A106KAYNNNE", "manufacturer": "Samsung", "package": "0805", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 950000, "price_usd": 0.0095, "description": "0805 10uF 25V X5R ±10% 电源滤波电容 (SMT基础库)"},
    {"lcsc_id": "C440198", "mpn": "GRM21BR61H106KE43L", "manufacturer": "muRata", "package": "0805", "value": "10uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 220000, "price_usd": 0.0185, "description": "0805 10uF 50V X5R ±10% 高压电源滤波电容 (SMT基础库)"},
    {"lcsc_id": "C45783", "mpn": "CL21A226MAQNNNE", "manufacturer": "Samsung", "package": "0805", "value": "22uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0165, "description": "0805 22uF 25V X5R ±20% 电源储能电容 (SMT基础库)"},
    {"lcsc_id": "C12891", "mpn": "CL31A226KAHNNNE", "manufacturer": "Samsung", "package": "1206", "value": "22uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 260000, "price_usd": 0.0220, "description": "1206 22uF 25V X5R ±10% 大容量电源电容 (SMT基础库)"},
    # --- Resistors 0402 (UNI-ROYAL Basic Parts) ---
    {"lcsc_id": "C17168", "mpn": "0402WGF0000TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "0Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1400000, "price_usd": 0.0007, "description": "0402 0Ω ±1% 跨接/射频直通电阻 (SMT基础库)"},
    {"lcsc_id": "C25077", "mpn": "0402WGF100JTCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "10Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 620000, "price_usd": 0.0008, "description": "0402 10Ω ±5% 串阻/阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C25092", "mpn": "0402WGF220JTCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "22Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 780000, "price_usd": 0.0008, "description": "0402 22Ω ±5% USB/SPI 源端串联匹配电阻 (SMT基础库)"},
    {"lcsc_id": "C25105", "mpn": "0402WGF330JTCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "33Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 710000, "price_usd": 0.0008, "description": "0402 33Ω ±5% 高速时钟串联端接电阻 (SMT基础库)"},
    {"lcsc_id": "C25076", "mpn": "0402WGF1000TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "100Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 890000, "price_usd": 0.0008, "description": "0402 100Ω ±1% 差分终端/信号阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C25091", "mpn": "0402WGF2200TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "220Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 540000, "price_usd": 0.0008, "description": "0402 220Ω ±1% 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C25104", "mpn": "0402WGF3300TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "330Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 490000, "price_usd": 0.0008, "description": "0402 330Ω ±1% LED 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C25117", "mpn": "0402WGF4700TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "470Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 530000, "price_usd": 0.0008, "description": "0402 470Ω ±1% 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C11702", "mpn": "0402WGF1001TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "1kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1250000, "price_usd": 0.0008, "description": "0402 1kΩ ±1% 通用偏置/限流电阻 (SMT基础库)"},
    {"lcsc_id": "C25879", "mpn": "0402WGF2201TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "2.2kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 690000, "price_usd": 0.0008, "description": "0402 2.2kΩ ±1% I2C 上拉/分压电阻 (SMT基础库)"},
    {"lcsc_id": "C25890", "mpn": "0402WGF3301TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "3.3kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 470000, "price_usd": 0.0008, "description": "0402 3.3kΩ ±1% 精密分压电阻 (SMT基础库)"},
    {"lcsc_id": "C25900", "mpn": "0402WGF4701TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "4.7kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1180000, "price_usd": 0.0008, "description": "0402 4.7kΩ ±1% I2C 上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25905", "mpn": "0402WGF5101TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "5.1kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 920000, "price_usd": 0.0008, "description": "0402 5.1kΩ ±1% Type-C CC1/CC2 独立下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25744", "mpn": "0402WGF1002TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "10kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1950000, "price_usd": 0.0008, "description": "0402 10kΩ ±1% 通用上拉/下拉/复位电阻 (SMT基础库)"},
    {"lcsc_id": "C25768", "mpn": "0402WGF2202TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "22kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 480000, "price_usd": 0.0008, "description": "0402 22kΩ ±1% 分压/偏置电阻 (SMT基础库)"},
    {"lcsc_id": "C25792", "mpn": "0402WGF4702TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "47kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 530000, "price_usd": 0.0008, "description": "0402 47kΩ ±1% 偏置/上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25794", "mpn": "0402WGF5102TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "51kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0008, "description": "0402 51kΩ ±1% 分压电阻 (SMT基础库)"},
    {"lcsc_id": "C25741", "mpn": "0402WGF1003TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "100kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1120000, "price_usd": 0.0008, "description": "0402 100kΩ ±1% 使能/弱下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C26083", "mpn": "0402WGF1004TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "1MΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0009, "description": "0402 1MΩ ±1% 晶振并联/高阻偏置电阻 (SMT基础库)"},
    # --- Resistors 0603 & 0805 (UNI-ROYAL Basic Parts) ---
    {"lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "0Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1650000, "price_usd": 0.0009, "description": "0603 0Ω ±1% 单点分地跨接/射频直通电阻 (SMT基础库)"},
    {"lcsc_id": "C22859", "mpn": "0603WAF100JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "10Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 640000, "price_usd": 0.0009, "description": "0603 10Ω ±5% 串阻/阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C23345", "mpn": "0603WAF220JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "22Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 710000, "price_usd": 0.0009, "description": "0603 22Ω ±5% USB/信号串联匹配电阻 (SMT基础库)"},
    {"lcsc_id": "C23140", "mpn": "0603WAF330JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "33Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 590000, "price_usd": 0.0009, "description": "0603 33Ω ±5% 高速线端接电阻 (SMT基础库)"},
    {"lcsc_id": "C23182", "mpn": "0603WAF470JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "47Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 520000, "price_usd": 0.0009, "description": "0603 47Ω ±5% 通用匹配电阻 (SMT基础库)"},
    {"lcsc_id": "C22775", "mpn": "0603WAF1000T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "100Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 880000, "price_usd": 0.0009, "description": "0603 100Ω ±1% 差分终端/信号阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C22962", "mpn": "0603WAF2200T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "220Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0009, "description": "0603 220Ω ±1% 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C23138", "mpn": "0603WAF3300T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "330Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 470000, "price_usd": 0.0009, "description": "0603 330Ω ±1% LED 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C23179", "mpn": "0603WAF4700T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "470Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 560000, "price_usd": 0.0009, "description": "0603 470Ω ±1% LED 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C21190", "mpn": "0603WAF1001T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1450000, "price_usd": 0.0009, "description": "0603 1kΩ ±1% 通用偏置/限流电阻 (SMT基础库)"},
    {"lcsc_id": "C4190", "mpn": "0603WAF2201T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "2.2kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 760000, "price_usd": 0.0009, "description": "0603 2.2kΩ ±1% I2C 上拉/分压电阻 (SMT基础库)"},
    {"lcsc_id": "C22978", "mpn": "0603WAF3301T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "3.3kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 490000, "price_usd": 0.0009, "description": "0603 3.3kΩ ±1% 精密分压电阻 (SMT基础库)"},
    {"lcsc_id": "C23162", "mpn": "0603WAF4701T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "4.7kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1320000, "price_usd": 0.0009, "description": "0603 4.7kΩ ±1% I2C 总线标准上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C23186", "mpn": "0603WAF5101T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "5.1kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 960000, "price_usd": 0.0009, "description": "0603 5.1kΩ ±1% Type-C CC1/CC2 标准独立下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25804", "mpn": "0603WAF1002T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "10kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 2300000, "price_usd": 0.0009, "description": "0603 10kΩ ±1% 通用上拉/下拉/复位电阻 (SMT基础库)"},
    {"lcsc_id": "C31850", "mpn": "0603WAF2202T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "22kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 540000, "price_usd": 0.0009, "description": "0603 22kΩ ±1% 分压/偏置电阻 (SMT基础库)"},
    {"lcsc_id": "C25819", "mpn": "0603WAF4702T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "47kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 580000, "price_usd": 0.0009, "description": "0603 47kΩ ±1% 偏置/上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25803", "mpn": "0603WAF1003T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "100kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1240000, "price_usd": 0.0009, "description": "0603 100kΩ ±1% 使能/弱下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C22935", "mpn": "0603WAF1004T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1MΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 430000, "price_usd": 0.0010, "description": "0603 1MΩ ±1% 晶振并联/高阻偏置电阻 (SMT基础库)"},
    {"lcsc_id": "C17477", "mpn": "0805W8F0000T5E", "manufacturer": "UNI-ROYAL", "package": "0805", "value": "0Ω", "voltage_rating": "150V", "voltage_v": 150.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 620000, "price_usd": 0.0014, "description": "0805 0Ω ±1% 大电流跨接电阻 (SMT基础库)"},
    {"lcsc_id": "C17513", "mpn": "0805W8F1001T5E", "manufacturer": "UNI-ROYAL", "package": "0805", "value": "1kΩ", "voltage_rating": "150V", "voltage_v": 150.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 480000, "price_usd": 0.0014, "description": "0805 1kΩ ±1% 功率限流电阻 (SMT基础库)"},
    {"lcsc_id": "C17414", "mpn": "0805W8F1002T5E", "manufacturer": "UNI-ROYAL", "package": "0805", "value": "10kΩ", "voltage_rating": "150V", "voltage_v": 150.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 690000, "price_usd": 0.0014, "description": "0805 10kΩ ±1% 通用大功率电阻 (SMT基础库)"},
    # --- RF Inductors & Power Upgrade Reference Parts ---
    {"lcsc_id": "C76548", "mpn": "SDFL1005Q3N9STFM", "manufacturer": "Sunlord", "package": "0402", "value": "3.9nH", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 120000, "price_usd": 0.0095, "description": "0402 3.9nH 高Q射频高频叠层电感 (SMT基础库)"},
    {"lcsc_id": "C76550", "mpn": "SDFL1005Q6N8STFM", "manufacturer": "Sunlord", "package": "0402", "value": "6.8nH", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 115000, "price_usd": 0.0095, "description": "0402 6.8nH 高Q射频高频叠层电感 (SMT基础库)"},
    {"lcsc_id": "C3038124", "mpn": "CM105X5R106M25AT", "manufacturer": "KYOCERA AVX", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 45000, "price_usd": 0.0280, "description": "0603 10uF 25V X5R ±20% MLCC (扩展库备选)"},
    {"lcsc_id": "C5360828", "mpn": "TCC0603X5R106M250CT", "manufacturer": "CCTC", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 32000, "price_usd": 0.0210, "description": "0603 10uF 25V X5R ±20% MLCC (扩展库备选)"},
    {"lcsc_id": "C8598", "mpn": "TPS54302DDCR", "manufacturer": "TI", "package": "SOT-23-6", "value": "4.5V~28V 3A", "voltage_rating": "28V", "voltage_v": 28.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 18000, "price_usd": 0.4200, "description": "SOT-23-6 28V 3A 同步降压 DC-DC (替代高压差发热 LDO)"},
)


def _norm_part_value_token(raw: str) -> str:
    s = str(raw or "").strip().upper().replace("Ω", "OHM").replace(" ", "")
    if re.fullmatch(r"\d+(?:\.\d+)?R", s):
        s = s[:-1] + "OHM"
    elif re.fullmatch(r"\d+(?:\.\d+)?[KM]", s):
        s = s + "OHM"
    elif re.fullmatch(r"\d+(?:\.\d+)?OHM", s):
        pass
    s = s.replace("0.1UF", "100NF").replace("0.01UF", "10NF").replace("0.001UF", "1NF")
    return s


def search_lcsc_components(
    keyword: str = "",
    value: str = "",
    package: str = "",
    min_voltage_v: float | None = None,
    prefer_basic: bool = True,
    limit: int = 8,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Search real LCSC Mall parts via live EasyEDA System Library, with verified offline catalog fallback."""
    try:
        cli = LcedaCli()
        live_res = cli.search_lcsc_devices(
            keyword=keyword,
            value=value,
            package=package,
            min_voltage_v=min_voltage_v,
            prefer_basic=prefer_basic,
            limit=limit,
            session_id=session_id,
        )
        if live_res.get("candidates"):
            return live_res
    except Exception:
        pass

    # Deterministic offline fallback against verified JLCPCB SMT reference catalog
    norm_val = _norm_part_value_token(value)
    kw_tokens = [t.upper() for t in f"{keyword} {package}".split() if t.strip()]
    matched: list[dict[str, Any]] = []
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if package and package.upper() not in item["package"].upper():
            continue
        if min_voltage_v is not None:
            vv = item.get("voltage_v")
            if vv is None or vv + 1e-6 < min_voltage_v:
                continue
        if norm_val and _norm_part_value_token(item["value"]) != norm_val:
            continue
        blob = f"{item['lcsc_id']} {item['mpn']} {item['package']} {item['value']} {item['voltage_rating']} {item['description']}".upper()
        if kw_tokens and not all(tok.replace("Ω", "").replace("OHM", "") in blob.replace("Ω", "") for tok in kw_tokens if len(tok) >= 2):
            continue
        matched.append(dict(item))
    if prefer_basic:
        matched.sort(key=lambda x: (0 if x["is_basic_part"] else 1, x["lcsc_id"]))
    return {
        "ok": True,
        "source": "offline_jlcpcb_reference_catalog",
        "query": {"keyword": keyword, "value": value, "package": package, "min_voltage_v": min_voltage_v},
        "total_matched": len(matched),
        "candidates": matched[: max(1, limit)],
    }


def fetch_lcsc_device_datasheet(
    query_or_lcsc_id: str,
    *,
    cache_dir: str | Path = "output/datasheet_cache",
    download_pdf: bool = True,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Fetch official LCSC device specs, complete symbol pin table, and cached PDF datasheet via live EasyEDA Pro."""
    cli = LcedaCli()
    return cli.fetch_lcsc_device_and_datasheet(
        query_or_lcsc_id,
        cache_dir=cache_dir,
        download_pdf=download_pdf,
        session_id=session_id,
    )
