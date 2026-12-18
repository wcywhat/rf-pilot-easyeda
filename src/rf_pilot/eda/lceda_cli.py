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
