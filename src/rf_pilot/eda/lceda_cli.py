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
    ) -> NativeDrcResult:
        """Open .eprj3 in EasyEDA Pro, optionally rebuild all copper pours, save, and run native DRC."""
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
            {repour_js}
            {save_js}
            const rfLines = await eda.pcb_PrimitiveLine.getAll({json.dumps(rf_net)});
            const gndVias = await eda.pcb_PrimitiveVia.getAll('GND');
            const drcOk = await eda.pcb_Drc.check(true, false, false);
            const drcDetail = await eda.pcb_Drc.check(true, false, true);
            return {{
              tabId,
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
            by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
            clearance_errs = by_cat.get("Clearance Error", 0)
            return NativeDrcResult(
                ran=ok_exec,
                passed=ok_exec and drc_ok,
                summary=(
                    f"repour={val.get('repourOk')}, saved={val.get('savedOk')}, "
                    f"rfLines={val.get('rfLineCount', 0)}, gndVias={val.get('gndViaCount', 0)}, "
                    f"clearanceErrors={clearance_errs}, byCategory={by_cat}"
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

    def apply_live_canvas_operations(
        self,
        operations: dict[str, Any],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        rebuild_copper: bool = True,
        run_drc: bool = True,
        highlight_after: bool = True,
    ) -> dict[str, Any]:
        """Execute collision-checked PCB surgeries directly on the active EasyEDA canvas (with backup & Ctrl+Z support)."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
            )
        sid = str(chosen["sessionId"])
        title = str(chosen.get("windowTitle") or "")

        # 1. Always export a safety backup snapshot BEFORE modifying live canvas
        bdir = Path(backup_dir)
        bdir.mkdir(parents=True, exist_ok=True)
        backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid)

        payload = {
            "lineWidthUpdates": operations.get("line_width_updates") or [],
            "deleteLineIds": operations.get("delete_line_ids") or [],
            "createLines": operations.get("create_lines") or [],
            "createVias": operations.get("create_vias") or [],
            "createKeepoutRegions": operations.get("create_keepout_regions") or [],
            "rebuildCopper": bool(rebuild_copper),
            "runDrc": bool(run_drc),
            "highlightAfter": bool(highlight_after),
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

        let modifiedLines = 0;
        let deletedLines = 0;
        let createdLines = 0;
        let createdVias = 0;
        let createdRegions = 0;
        const focusXs = [];
        const focusYs = [];
        const touchedIds = [];

        // A. Modify line widths
        for (const item of ops.lineWidthUpdates) {{
          try {{
            const obj = await eda.pcb_PrimitiveLine.modify(String(item.id), {{ lineWidth: Number(item.width_mil) }});
            if (obj) {{
              modifiedLines += 1;
              touchedIds.push(String(item.id));
              if (obj.getState_StartX) focusXs.push(Number(obj.getState_StartX()));
              if (obj.getState_StartY) focusYs.push(Number(obj.getState_StartY()));
            }}
          }} catch (e) {{}}
        }}

        // B. Delete stub/replaced lines
        if (ops.deleteLineIds.length > 0) {{
          try {{
            const delOk = await eda.pcb_PrimitiveLine.delete(ops.deleteLineIds.map(String));
            if (delOk) deletedLines += ops.deleteLineIds.length;
          }} catch (e) {{}}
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
          }} catch (e) {{}}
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
          }} catch (e) {{}}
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
          }} catch (e) {{}}
        }}

        // F. Live copper repour & native DRC check
        let repourOk = null;
        if (ops.rebuildCopper) {{
          try {{
            repourOk = await eda.pcb_PrimitivePour.rebuildAllCopperRegions();
            await new Promise(r => setTimeout(r, 600));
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
            `RF-Pilot 已实时修补画布: 调宽=${{modifiedLines}}, 新线=${{createdLines}}, 过孔=${{createdVias}}, 挖空区=${{createdRegions}} (可 Ctrl+Z 撤销)`
          );
          try {{
            if (eda.sys_Message && eda.sys_Message.showToastMessage) eda.sys_Message.showToastMessage(msg, 'info', 7);
            else if (eda.sys_ToastMessage && eda.sys_ToastMessage.showMessage) eda.sys_ToastMessage.showMessage(msg, 'info', 7);
          }} catch (e) {{}}
        }}

        return {{
          ok: true,
          pcbName: targetPcb.name || 'PCB',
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
            raise RuntimeError(f"嘉立创EDA 画布实时修改失败: {val.get('error') or res}")

        by_cat, total_leaf = _flatten_drc_categories(val.get("drcDetail"))
        return {
            "ok": True,
            "session_id": sid,
            "window_title": title,
            "pcb_name": val.get("pcbName"),
            "backup_snapshot_path": backup_snap.snapshot_path,
            "undo_hint": "修改前快照已自动备份，且可在嘉立创EDA窗口中直接按 Ctrl+Z 逐步撤销。",
            "applied_counts": {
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


_OFFLINE_VERIFIED_JLCPCB_CATALOG: tuple[dict[str, Any], ...] = (
    {"lcsc_id": "C96446", "mpn": "CL21A106KAYNNNE", "manufacturer": "Samsung", "package": "0805", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0805 10uF 25V X5R ±10% MLCC (嘉立创SMT基础库)"},
    {"lcsc_id": "C3038124", "mpn": "CM105X5R106M25AT", "manufacturer": "KYOCERA AVX", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "jlcpcb_part_class": "Extended Part", "is_basic_part": False, "description": "0603 10uF 25V X5R ±20% MLCC (原位替换0603低压10uF)"},
    {"lcsc_id": "C5360828", "mpn": "TCC0603X5R106M250CT", "manufacturer": "CCTC", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "jlcpcb_part_class": "Extended Part", "is_basic_part": False, "description": "0603 10uF 25V X5R ±20% MLCC"},
    {"lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "manufacturer": "YAGEO", "package": "0603", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0603 100nF 50V X7R ±10% 高频退耦/缝合电容 (SMT基础库)"},
    {"lcsc_id": "C1525", "mpn": "CL05B104KO5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "100nF", "voltage_rating": "16V", "voltage_v": 16.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 100nF 16V X7R ±10% 高频退耦电容 (SMT基础库)"},
    {"lcsc_id": "C307331", "mpn": "CL05B104KP5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "100nF", "voltage_rating": "10V", "voltage_v": 10.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 100nF 10V X7R ±10% (SMT基础库)"},
    {"lcsc_id": "C1554", "mpn": "CL05C180JB5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "18pF", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 18pF 50V C0G 晶振负载/射频匹配电容 (SMT基础库)"},
    {"lcsc_id": "C1547", "mpn": "CL05C120JB5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "12pF", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 12pF 50V C0G 晶振负载/射频隔直电容 (SMT基础库)"},
    {"lcsc_id": "C25905", "mpn": "0603WAF5101T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "5.1kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0603 5.1kΩ ±1% Type-C CC1/CC2 标准独立下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25794", "mpn": "0402WGF5101TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "5.1kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 5.1kΩ ±1% Type-C CC1/CC2 标准独立下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25890", "mpn": "0603WAF4701T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "4.7kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0603 4.7kΩ ±1% I2C 总线标准上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "0Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0603 0Ω 单点分地跨接/射频直通电阻 (SMT基础库)"},
    {"lcsc_id": "C76548", "mpn": "SDFL1005Q3N9STFM", "manufacturer": "Sunlord", "package": "0402", "value": "3.9nH", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 3.9nH 高Q射频高频叠层电感 (SMT基础库)"},
    {"lcsc_id": "C76550", "mpn": "SDFL1005Q6N8STFM", "manufacturer": "Sunlord", "package": "0402", "value": "6.8nH", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "is_basic_part": True, "description": "0402 6.8nH 高Q射频高频叠层电感 (SMT基础库)"},
    {"lcsc_id": "C8598", "mpn": "TPS54302DDCR", "manufacturer": "TI", "package": "SOT-23-6", "value": "4.5V~28V 3A", "voltage_rating": "28V", "voltage_v": 28.0, "jlcpcb_part_class": "Extended Part", "is_basic_part": False, "description": "SOT-23-6 28V 3A 同步降压 DC-DC (替代高压差发热 LDO)"},
)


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
    kw_tokens = [t.upper() for t in f"{keyword} {value} {package}".split() if t.strip()]
    matched: list[dict[str, Any]] = []
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if package and package.upper() not in item["package"].upper():
            continue
        if min_voltage_v is not None:
            vv = item.get("voltage_v")
            if vv is None or vv + 1e-6 < min_voltage_v:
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
