"""Live EasyEDA Workspace Project Puller & Universal Wild-Board Archive Stager.

Single-responsibility module (keeping `lceda_cli.py` zero-bloat):
- `list_workspace_projects(session_id=None)`: Read-only enumeration of all teams, folders, and
  projects in an open user GUI EasyEDA window; returns `LIVE_EASYEDA_WINDOW_NOT_OPEN` cleanly
  when no GUI window is open.
- `pull_workspace_project(project_name_or_uuid="", *, output_dir=..., list_only=False, session_id=None)`:
  Pulls a target project from the user's EasyEDA workspace into an isolated local `.eprj3` folder
  WITHOUT calling `openProject()` over another active project (never discarding unsaved user edits!).
- `prepare_wild_board_archive(archive_or_path, output_dir)`: Universal unpacker & V2/V3 converter
  for OSHWHub / GitHub / `online-projects-backup/*.zip` / `.epro2` / `.epro` / `.eprj3` / `.epcb2`
  archives, isolating multi-PCB logs so `parse_epcb2` parses 100% of wild boards cleanly.
"""

from __future__ import annotations

import base64
import io
import json
import logging
import subprocess
import re
import shutil
import tempfile
import threading
import time
import urllib.parse
import zipfile
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from rf_pilot.eda.lceda_bridge import invoke_gui_session_fast
from rf_pilot.eda.lceda_cli import LcedaCli, _merge_epru_libs_with_live_pcb, detect_lceda_executable
from rf_pilot.eprj3.parser import PcbDocument, find_epcb2_files, parse_epcb2, parse_epcb2_line


def _sanitize_slug(name: str, fallback: str = "wild_project") -> str:
    cleaned = re.sub(r'[<>:"/\\|?*\x00-\x1f]+', "_", str(name or "").strip())
    cleaned = re.sub(r"\s+", "_", cleaned).strip("._ ")
    return cleaned or fallback


def _live_window_not_open_error(
    detail: str = "No live EasyEDA GUI window is currently open. Open EasyEDA (v4.1.70+) first or pass an offline project_path.",
    session_id: str | None = None,
) -> dict[str, Any]:
    return {
        "ok": False,
        "status": "LIVE_EASYEDA_WINDOW_NOT_OPEN",
        "error_code": "LIVE_EASYEDA_WINDOW_NOT_OPEN",
        "error": detail,
        "recovery_hint": (
            "No live EasyEDA GUI session is currently open. Ask the user to open EasyEDA and call "
            "`inspect_active_easyeda()` to verify `session_id`, or pass an offline local `project_path`."
        ),
        "session_id": session_id,
        "project_count": 0,
        "projects": [],
    }


def _invoke_gui_session(
    cli: Any,
    session_id: str | None,
    js: str,
    *,
    timeout: int = 50,
) -> tuple[str, str, dict[str, Any] | None, dict[str, Any] | None]:
    sid, title, inv, err_msg = invoke_gui_session_fast(cli, session_id, js, timeout=timeout)
    if err_msg is not None:
        return sid, title, None, _live_window_not_open_error(err_msg, session_id=sid or session_id)
    return sid, title, inv, None


def list_workspace_projects(session_id: str | None = None, *, _cli: Any = None) -> dict[str, Any]:
    """Connect to an alive user GUI EasyEDA session and enumerate all teams, folders, and projects read-only."""
    try:
        cli = _cli if _cli is not None else LcedaCli()
    except FileNotFoundError as exc:
        return _live_window_not_open_error(str(exc), session_id=session_id)

    js = """
    const CHUNK = 8;
    const runBatched = async (items, fn) => {
      const out = [];
      for (let i = 0; i < items.length; i += CHUNK) {
        const part = await Promise.all(items.slice(i, i + CHUNK).map(fn));
        for (const r of part) out.push(r);
      }
      return out;
    };
    const curProj = (eda.dmt_Project && eda.dmt_Project.getCurrentProjectInfo)
      ? (await eda.dmt_Project.getCurrentProjectInfo())
      : null;
    const curUuid = curProj && curProj.uuid ? String(curProj.uuid) : '';
    const curName = curProj ? String(curProj.friendlyName || curProj.name || '') : '';

    let teams = [];
    if (eda.dmt_Team && eda.dmt_Team.getAllTeamsInfo) {
      try { teams = (await eda.dmt_Team.getAllTeamsInfo()) || []; } catch (e) { teams = []; }
    }
    if ((!Array.isArray(teams) || teams.length === 0) && eda.dmt_Team && eda.dmt_Team.getCurrentTeamInfo) {
      try {
        const ct = await eda.dmt_Team.getCurrentTeamInfo();
        if (ct) teams = [ct];
      } catch (e) {}
    }

    const queue = [];
    const seen = new Set();
    const enqueue = (pUuid, teamName, teamUuid, folderName, folderUuid) => {
      const uid = String(pUuid || '').trim();
      if (!uid || seen.has(uid)) return;
      seen.add(uid);
      queue.push({ uid, teamName: String(teamName || 'Personal'), teamUuid: String(teamUuid || ''), folderName: String(folderName || ''), folderUuid: String(folderUuid || '') });
    };

    for (const team of (teams || [])) {
      if (!team || !team.uuid) continue;
      const tUuid = String(team.uuid);
      const tName = String(team.name || 'Personal');
      const [rootUuids, folderUuids] = await Promise.all([
        (async () => { try { return (await eda.dmt_Project.getAllProjectsUuid(tUuid)) || []; } catch (e) { return []; } })(),
        (async () => {
          if (!(eda.dmt_Folder && eda.dmt_Folder.getAllFoldersUuid)) return [];
          try { return (await eda.dmt_Folder.getAllFoldersUuid(tUuid)) || []; } catch (e) { return []; }
        })()
      ]);
      for (const pUuid of rootUuids) enqueue(pUuid, tName, tUuid, '', '');

      const folderRows = await runBatched(folderUuids.filter(Boolean), async (fUuid) => {
        let fName = String(fUuid);
        if (eda.dmt_Folder && eda.dmt_Folder.getFolderInfo) {
          try { const fi = await eda.dmt_Folder.getFolderInfo(tUuid, fUuid); if (fi && fi.name) fName = String(fi.name); } catch (e) {}
        }
        let fp = [];
        try { fp = (await eda.dmt_Project.getAllProjectsUuid(tUuid, fUuid)) || []; } catch (e) { fp = []; }
        if (!Array.isArray(fp) || fp.length === 0) {
          try { fp = (await eda.dmt_Project.getAllProjectsUuid(undefined, fUuid)) || []; } catch (e) {}
        }
        return { fUuid: String(fUuid), fName, fp: Array.isArray(fp) ? fp : [] };
      });
      for (const row of folderRows) {
        for (const pUuid of row.fp) enqueue(pUuid, tName, tUuid, row.fName, row.fUuid);
      }
    }

    const projects = await runBatched(queue, async (item) => {
      let info = null;
      try { info = await eda.dmt_Project.getProjectInfo(item.uid); } catch (e) { info = null; }
      const rawName = String((info && info.name) || (info && info.friendlyName) || item.uid);
      const friendlyName = String((info && info.friendlyName) || (info && info.name) || rawName);
      return {
        uuid: item.uid,
        name: rawName,
        friendly_name: friendlyName,
        team: item.teamName,
        team_uuid: String(item.teamUuid || (info && info.teamUuid) || ''),
        folder: item.folderName,
        folder_uuid: String(item.folderUuid || (info && info.folderUuid) || ''),
        is_active: Boolean(curUuid && item.uid === curUuid)
      };
    });

    if (curUuid && !seen.has(curUuid)) {
      projects.push({
        uuid: curUuid,
        name: String(curProj.name || curName || curUuid),
        friendly_name: String(curName || curProj.name || curUuid),
        team: 'Local/Active',
        team_uuid: String(curProj.teamUuid || ''),
        folder: '',
        folder_uuid: String(curProj.folderUuid || ''),
        is_active: true
      });
    }

    return { ok: true, currentProjectUuid: curUuid, currentProjectName: curName, projects };
    """
    sid, title, inv, err_resp = _invoke_gui_session(cli, session_id, js, timeout=50)
    if err_resp is not None or inv is None:
        return err_resp or _live_window_not_open_error(session_id=session_id)

    val = inv.get("value") if isinstance(inv.get("value"), dict) else {}
    if not inv.get("ok") or not val.get("ok"):
        return _live_window_not_open_error(
            f"EasyEDA workspace enumeration returned error: {val.get('error') or inv}",
            session_id=sid,
        )

    projects = list(val.get("projects") or [])
    return {
        "ok": True,
        "status": "OK",
        "session_id": sid,
        "window_title": title,
        "current_project_uuid": str(val.get("currentProjectUuid") or ""),
        "current_project_name": str(val.get("currentProjectName") or ""),
        "project_count": len(projects),
        "projects": projects,
    }


def _match_workspace_project(
    projects: list[dict[str, Any]],
    query: str,
) -> dict[str, Any] | None:
    """Match a project deterministically: exact UUID -> exact friendly_name/name -> case-insensitive substring."""
    q = query.strip()
    q_low = q.lower()
    if not q_low:
        return None

    for p in projects:
        if str(p.get("uuid") or "").strip().lower() == q_low:
            return p

    for p in projects:
        fn = str(p.get("friendly_name") or "").strip().lower()
        nm = str(p.get("name") or "").strip().lower()
        if q_low in (fn, nm):
            return p

    for p in projects:
        fn = str(p.get("friendly_name") or "").strip().lower()
        nm = str(p.get("name") or "").strip().lower()
        uid = str(p.get("uuid") or "").strip().lower()
        if q_low in fn or q_low in nm or q_low in uid:
            return p

    return None


def _materialize_pulled_epro2(
    b64_str: str,
    out_root: Path,
    safe_slug: str,
    *,
    sid: str,
    target_uuid: str,
    target_name: str,
    is_current_open: bool,
    live_pcb_src: str,
) -> dict[str, Any]:
    """Unpack pulled `.epro2` bytes directly in memory when V3 `.epru`/`.epcb2` is inside; fallback to V2 converter."""
    raw_bytes = base64.b64decode(b64_str)
    project_dir = out_root / safe_slug / _sanitize_slug(target_name, fallback=safe_slug)
    prep: dict[str, Any] | None = None
    try:
        with zipfile.ZipFile(io.BytesIO(raw_bytes), "r") as zf:
            if project_dir.exists():
                shutil.rmtree(project_dir)
            mem = _extract_v3_zip_in_memory(zf, project_dir, fallback_title=target_name)
            if mem is not None:
                _, _, _, anomalies = mem
                primary_pcb, _, parsed_doc, pcb_anoms = _select_and_normalize_primary_pcb(project_dir)
                esch2_files = sorted(project_dir.rglob("*.esch2"))
                resolved_epcb2 = ""
                if primary_pcb is not None:
                    found = find_epcb2_files(project_dir)
                    resolved_epcb2 = str(found[0].resolve()) if found else str(primary_pcb.resolve())
                prep = {
                    "ok": True,
                    "local_project_path": str(project_dir.resolve()),
                    "epcb2_path": resolved_epcb2,
                    "esch2_paths": [str(p.resolve()) for p in esch2_files],
                    "copper_layers": parsed_doc.copper_layer_ids() if parsed_doc is not None else [],
                    "component_count": len(parsed_doc.components) if parsed_doc is not None else 0,
                    "anomalies": [*anomalies, *pcb_anoms],
                }
    except (zipfile.BadZipFile, OSError, ValueError) as exc:
        logging.getLogger(__name__).debug("In-memory epro2 unpack fallback: %s", exc)
        prep = None

    if prep is None:
        archive_dir = out_root / "_pulled_archive"
        archive_dir.mkdir(parents=True, exist_ok=True)
        archive_file = archive_dir / f"{safe_slug}.epro2"
        archive_file.write_bytes(raw_bytes)
        prep = prepare_wild_board_archive(archive_file, out_root / safe_slug)
        if not prep.get("ok"):
            return prep

    epcb2_str = str(prep.get("epcb2_path") or "")
    if is_current_open and live_pcb_src.strip() and epcb2_str and Path(epcb2_str).is_file():
        epcb2_p = Path(epcb2_str)
        merged_txt = _merge_epru_libs_with_live_pcb(epcb2_p.read_text(encoding="utf-8", errors="replace"), live_pcb_src)
        epcb2_p.write_text(merged_txt, encoding="utf-8", newline="\n")
        doc = parse_epcb2(epcb2_p)
        prep["copper_layers"] = doc.copper_layer_ids()
        prep["component_count"] = len(doc.components)

    return {
        "ok": True,
        "status": "PULLED",
        "session_id": sid,
        "project_uuid": target_uuid,
        "project_name": target_name,
        "local_project_path": prep["local_project_path"],
        "epcb2_path": prep["epcb2_path"],
        "esch2_paths": prep["esch2_paths"],
        "copper_layers": prep["copper_layers"],
        "component_count": prep["component_count"],
        "preserved_active_tab": True,
    }


_JS_EXPORT_HELPERS = """
const _fileToB64 = async (pf) => {
  if (!pf || !pf.arrayBuffer) return null;
  const ab = await pf.arrayBuffer();
  const bytes = new Uint8Array(ab);
  const chunks = [];
  for (let i = 0; i < bytes.length; i += 8192) chunks.push(String.fromCharCode.apply(null, bytes.subarray(i, i + 8192)));
  return btoa(chunks.join(''));
};
const _exportProj = async (targetUuid, fileName, isCurrentOpen) => {
  let archiveB64 = null, archiveName = null, exportErr = '';
  if (eda.sys_FileManager && eda.sys_FileManager.getProjectFileByProjectUuid) {
    try {
      const pf = await eda.sys_FileManager.getProjectFileByProjectUuid(targetUuid, fileName, undefined, 'epro2');
      if (pf) { archiveName = pf.name || (fileName ? (fileName + '.epro2') : null); archiveB64 = await _fileToB64(pf); }
    } catch (e) { exportErr = String(e && e.message ? e.message : e); }
  }
  if (!archiveB64 && isCurrentOpen && eda.sys_FileManager && eda.sys_FileManager.getProjectFile) {
    try {
      const pf2 = await eda.sys_FileManager.getProjectFile(fileName, undefined, 'epro2');
      if (pf2) { archiveName = pf2.name || (fileName ? (fileName + '.epro2') : null); archiveB64 = await _fileToB64(pf2); }
    } catch (e) { if (!exportErr) exportErr = String(e && e.message ? e.message : e); }
  }
  let livePcbSource = '';
  if (isCurrentOpen) {
    try {
      const initDoc = (eda.dmt_SelectControl && eda.dmt_SelectControl.getCurrentDocumentInfo) ? (await eda.dmt_SelectControl.getCurrentDocumentInfo()) : null;
      const pcbs = (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo) ? ((await eda.dmt_Pcb.getAllPcbsInfo()) || []) : [];
      if (pcbs.length > 0) {
        const targetPcb = (initDoc && initDoc.documentType === 3) ? (pcbs.find(p => p.uuid === initDoc.uuid) || pcbs[0]) : pcbs[0];
        if (!initDoc || initDoc.documentType !== 3 || initDoc.uuid !== targetPcb.uuid) {
          await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
          await new Promise(r => setTimeout(r, 400));
        }
        livePcbSource = (await eda.sys_FileManager.getDocumentSource()) || '';
        if (initDoc && initDoc.uuid && initDoc.uuid !== targetPcb.uuid) await eda.dmt_EditorControl.openDocument(initDoc.uuid);
      }
    } catch (e) {}
  }
  return { archiveB64, archiveName, livePcbSource, exportErr };
};
"""


def _fallback_live_snapshot_pull(
    cli: Any, sid: str, target_uuid: str, target_name: str, out_root: Path, safe_slug: str
) -> dict[str, Any]:
    snap_dir = out_root / safe_slug
    snap = cli.export_active_project_snapshot(snap_dir, session_id=sid)
    epcb2_path = snap.pcb_snapshot_path or (snap.snapshot_path if snap.snapshot_path.endswith((".epcb2", ".epru")) else "")
    esch2_paths = [p["source_path"] for p in snap.schematic_pages if p.get("source_path")]
    doc = parse_epcb2(epcb2_path) if (epcb2_path and Path(epcb2_path).is_file()) else None
    return {
        "ok": True,
        "status": "PULLED",
        "session_id": sid,
        "project_uuid": target_uuid,
        "project_name": target_name,
        "local_project_path": str(snap_dir.resolve()),
        "epcb2_path": str(Path(epcb2_path).resolve()) if epcb2_path else "",
        "esch2_paths": [str(Path(p).resolve()) for p in esch2_paths],
        "copper_layers": doc.copper_layer_ids() if doc is not None else [],
        "component_count": len(doc.components) if doc is not None else 0,
        "preserved_active_tab": True,
    }


def pull_workspace_project(
    project_name_or_uuid: str = "",
    *,
    output_dir: str | Path = "output/pulled_workspace_project",
    list_only: bool = False,
    session_id: str | None = None,
) -> dict[str, Any]:
    """List or pull a workspace project into an isolated local folder without discarding unsaved user edits."""
    query = str(project_name_or_uuid or "").strip()
    if list_only or not query:
        return list_workspace_projects(session_id=session_id)

    try:
        cli = LcedaCli()
    except FileNotFoundError as exc:
        return _live_window_not_open_error(str(exc), session_id=session_id)

    out_root = Path(output_dir)
    # FAST-PATH: Check getCurrentProjectInfo() BEFORE enumerating the entire account!
    js_fast_cur = _JS_EXPORT_HELPERS + f"""
    const qLow = {json.dumps(query.lower(), ensure_ascii=False)};
    const curProj = (eda.dmt_Project && eda.dmt_Project.getCurrentProjectInfo) ? (await eda.dmt_Project.getCurrentProjectInfo()) : null;
    if (!curProj || !curProj.uuid) return {{ ok: true, matchedCurrent: false }};
    const curUuid = String(curProj.uuid).trim();
    const curName = String(curProj.friendlyName || curProj.name || curUuid).trim();
    const rawName = String(curProj.name || '').trim();
    if (curUuid.toLowerCase() !== qLow && curName.toLowerCase() !== qLow && rawName.toLowerCase() !== qLow) {{
      return {{ ok: true, matchedCurrent: false, currentProjectUuid: curUuid, currentProjectName: curName }};
    }}
    const exp = await _exportProj(curUuid, undefined, true);
    return Object.assign({{ ok: true, matchedCurrent: true, isCurrentOpen: true, projectUuid: curUuid, projectName: curName }}, exp);
    """
    fast_sid, _, fast_inv, fast_err = _invoke_gui_session(cli, session_id, js_fast_cur, timeout=60)
    if fast_err is not None:
        return fast_err
    fast_val = fast_inv.get("value") if isinstance(fast_inv, dict) and isinstance(fast_inv.get("value"), dict) else {}
    if isinstance(fast_inv, dict) and fast_inv.get("ok") and fast_val.get("matchedCurrent") is True:
        cur_uuid = str(fast_val.get("projectUuid") or query)
        cur_name = str(fast_val.get("projectName") or query)
        safe_slug = _sanitize_slug(cur_name, fallback="pulled_project")
        out_root.mkdir(parents=True, exist_ok=True)
        b64_fast = fast_val.get("archiveB64")
        if isinstance(b64_fast, str) and b64_fast:
            return _materialize_pulled_epro2(
                b64_fast, out_root, safe_slug, sid=fast_sid, target_uuid=cur_uuid, target_name=cur_name,
                is_current_open=True, live_pcb_src=str(fast_val.get("livePcbSource") or ""),
            )
        return _fallback_live_snapshot_pull(cli, fast_sid, cur_uuid, cur_name, out_root, safe_slug)

    listing = list_workspace_projects(session_id=fast_sid or session_id, _cli=cli)
    if not listing.get("ok"):
        return listing

    projects = list(listing.get("projects") or [])
    matched = _match_workspace_project(projects, query)
    if matched is None:
        return {
            "ok": False,
            "status": "PROJECT_NOT_FOUND",
            "error_code": "FILE_NOT_FOUND",
            "error": f"Workspace project '{query}' was not found among {len(projects)} enumerated project(s).",
            "recovery_hint": (
                "Call `pull_workspace_project(list_only=True)` to inspect exact workspace project names and UUIDs, "
                "or pass a local `project_path`."
            ),
            "session_id": listing.get("session_id"),
            "available_projects": [
                {"uuid": p.get("uuid"), "friendly_name": p.get("friendly_name"), "name": p.get("name"), "team": p.get("team"), "folder": p.get("folder")}
                for p in projects[:50]
            ],
        }

    sid = str(listing["session_id"])
    target_uuid = str(matched["uuid"])
    target_name = str(matched.get("friendly_name") or matched.get("name") or target_uuid)
    safe_slug = _sanitize_slug(target_name, fallback="pulled_project")
    out_root.mkdir(parents=True, exist_ok=True)

    # CRITICAL SAFETY INVARIANT: NEVER call eda.dmt_Project.openProject() over another active project!
    req_json = json.dumps({"targetUuid": target_uuid, "fileName": safe_slug}, ensure_ascii=False)
    js_export = _JS_EXPORT_HELPERS + f"""
    const req = {req_json};
    const curProj = (eda.dmt_Project && eda.dmt_Project.getCurrentProjectInfo) ? (await eda.dmt_Project.getCurrentProjectInfo()) : null;
    const isCurrentOpen = Boolean(curProj && curProj.uuid && String(curProj.uuid) === req.targetUuid);
    const exp = await _exportProj(req.targetUuid, req.fileName, isCurrentOpen);
    return Object.assign({{ ok: Boolean(exp.archiveB64 || isCurrentOpen), isCurrentOpen }}, exp);
    """

    inv = cli.invoke(sid, js_export, timeout=60)
    val = inv.get("value") if isinstance(inv.get("value"), dict) else {}
    b64_str = val.get("archiveB64")
    is_current_open = bool(val.get("isCurrentOpen"))
    live_pcb_src = str(val.get("livePcbSource") or "")

    if isinstance(b64_str, str) and b64_str:
        return _materialize_pulled_epro2(
            b64_str, out_root, safe_slug, sid=sid, target_uuid=target_uuid, target_name=target_name,
            is_current_open=is_current_open, live_pcb_src=live_pcb_src,
        )

    if is_current_open:
        return _fallback_live_snapshot_pull(cli, sid, target_uuid, target_name, out_root, safe_slug)

    return {
        "ok": False,
        "status": "EXPORT_BLOCKED",
        "error_code": "EXPORT_PERMISSION_OR_UNSAVED_GUARD",
        "error": (
            f"Could not export non-active project '{target_name}' ({target_uuid}) via getProjectFileByProjectUuid "
            f"({val.get('exportErr') or 'returned empty archive'}), and refused to call openProject() to protect "
            f"any unsaved edits in the currently open project."
        ),
        "recovery_hint": (
            "Save your current work in EasyEDA and switch to the target project manually, then call "
            "`pull_workspace_project` or `inspect_active_easyeda()`."
        ),
        "session_id": sid,
    }


def _is_v3_dochead_text(text: str) -> bool:
    """Return True if text begins with EasyEDA V3 `outer||inner|` DOCHEAD log lines."""
    for ln in text.splitlines()[:40]:
        s = ln.strip()
        if not s:
            continue
        if "||" in s and '"DOCHEAD"' in s:
            return True
        if parse_epcb2_line(s) is not None:
            return True
    return False


def _extract_v3_zip_in_memory(
    zf: zipfile.ZipFile,
    project_dir: Path,
    *,
    fallback_title: str = "",
) -> tuple[str, str, str, list[str]] | None:
    """Unpack a V3 `.epro2`/`.zip` archive directly in memory via Python `zipfile` without spawning `lceda-pro`."""
    infos = [m for m in zf.infolist() if not m.is_dir() and not m.filename.endswith("/")]
    project_name = fallback_title
    for meta_name in ("project2.json", "project.json"):
        meta_m = next((m for m in infos if Path(m.filename).name.lower() == meta_name), None)
        if meta_m is not None:
            try:
                m_obj = json.loads(zf.read(meta_m).decode("utf-8", errors="replace"))
                if isinstance(m_obj, dict) and m_obj.get("title"):
                    project_name = str(m_obj["title"]).strip()
                    break
            except (OSError, json.JSONDecodeError, ValueError, TypeError) as exc:
                logging.getLogger(__name__).warning("Failed reading archive title metadata from %s: %s", meta_m.filename, exc)

    eprj3_m = sorted((m for m in infos if m.filename.lower().endswith(".eprj3")), key=lambda m: m.filename)
    epcb2_m = sorted((m for m in infos if m.filename.lower().endswith(".epcb2")), key=lambda m: m.filename)
    if eprj3_m or epcb2_m:
        anchor = eprj3_m[0] if eprj3_m else epcb2_m[0]
        anchor_parts = [pt for pt in Path(anchor.filename).parts if pt not in ("", ".", "..")]
        prefix = anchor_parts[:-1]
        if not eprj3_m and prefix and prefix[-1].lower() == "pcb":
            prefix = prefix[:-1]
        dest_resolved = project_dir.resolve()
        dest_resolved.mkdir(parents=True, exist_ok=True)
        for m in infos:
            parts = [pt for pt in Path(m.filename).parts if pt not in ("", ".", "..")]
            if not parts or (prefix and parts[: len(prefix)] != prefix):
                continue
            rel = parts[len(prefix) :]
            if not rel:
                continue
            target = (dest_resolved / Path(*rel)).resolve()
            if not str(target).startswith(str(dest_resolved)):
                continue
            target.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(m, "r") as src_f, target.open("wb") as dst_f:
                shutil.copyfileobj(src_f, dst_f)
        return project_name, "eprj3_zip", "zip_extract", []

    epru_m = sorted((m for m in infos if m.filename.lower().endswith(".epru")), key=lambda m: m.filename)
    if epru_m:
        epru_text = zf.read(epru_m[0]).decode("utf-8", errors="replace")
        if _is_v3_dochead_text(epru_text):
            unpack_info = _unpack_v3_epru_text_to_eprj3_dir(epru_text, project_dir, project_title=project_name)
            return project_name, "epro2_v3", "python_v3_unpack", list(unpack_info["anomalies"])
    return None


def _find_template_eprj3_dir() -> Path | None:
    """Locate an existing minimal `.eprj3` directory in `cases/` to host headless `lceda-pro` conversion."""
    repo_root = Path(__file__).resolve().parents[3]
    cases_dir = repo_root / "cases"
    if cases_dir.is_dir():
        for name in ("esp32_2g4_4layer", "lora_subg_split_gnd", "usb_hs_diff_4layer", "full_board_reshape_4layer"):
            cand = cases_dir / name
            if cand.is_dir() and any(cand.glob("*.eprj3")):
                return cand
        for cand in sorted(cases_dir.iterdir()):
            if cand.is_dir() and any(cand.glob("*.eprj3")):
                return cand
    return None


def _convert_archive_via_headless_lceda(archive_path: Path, target_dir: Path) -> Path:
    """Convert an older V2 `.epro2`/`.epro`/`.zip` (or V3 archive) into a V3 `.eprj3` folder via headless `lceda-pro`."""
    exe = detect_lceda_executable()
    if exe is None:
        raise FileNotFoundError(
            "Cannot convert legacy V2 .epro2/.epcb archive because `lceda-pro` (v4.1.70+) is not installed."
        )
    cli = LcedaCli(exe)
    tmpl_dir = _find_template_eprj3_dir()

    target_dir.mkdir(parents=True, exist_ok=True)
    serve_dir = archive_path.parent.resolve()
    encoded_name = urllib.parse.quote(archive_path.name)

    class _QuietLoopbackHandler(SimpleHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

    handler_cls = partial(_QuietLoopbackHandler, directory=str(serve_dir))
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), handler_cls)
    port = int(httpd.server_address[1])
    srv_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    srv_thread.start()

    try:
        with tempfile.TemporaryDirectory(prefix="rfpilot_import_host_") as td:
            td_path = Path(td)
            host_proj = td_path / "host_proj"
            if tmpl_dir is not None:
                shutil.copytree(tmpl_dir, host_proj)
                host_eprj3 = next(host_proj.glob("*.eprj3"))
            else:
                host_proj.mkdir(parents=True, exist_ok=True)
                (host_proj / "pcb").mkdir(exist_ok=True)
                host_eprj3 = host_proj / "host.eprj3"
                host_eprj3.write_text(
                    json.dumps({"name": "host", "format": "folder", "profile": {"boards": {}, "pcbs": {}}}, indent=2),
                    encoding="utf-8",
                )

            import_stage = td_path / "imported_eprj3"
            import_stage.mkdir(parents=True, exist_ok=True)
            sid = cli.open_project(host_eprj3, headless=True)
            try:
                js = f"""
                const url = 'http://127.0.0.1:{port}/{encoded_name}';
                const resp = await eda.sys_ClientUrl.request(url, 'GET');
                const ab = await resp.arrayBuffer();
                const file = new File([ab], {json.dumps(archive_path.name)}, {{ type: 'application/octet-stream' }});
                let info = null;
                let lastErr = '';
                for (const fType of ['JLCEDA Pro', 'EasyEDA Pro', 'JLCEDA', 'EasyEDA']) {{
                  try {{
                    info = await eda.sys_FileManager.importProjectByProjectFile(
                      file,
                      fType,
                      undefined,
                      {{ operation: 'Offline Client Local Path', folderPath: {json.dumps(str(import_stage))} }}
                    );
                    if (info) break;
                  }} catch (e) {{
                    lastErr = String(e && e.message ? e.message : e);
                  }}
                }}
                if (info) {{
                  return {{ ok: true, mode: 'offline_local_path', info }};
                }}

                // Fallback for environments where Offline Client Local Path is unsupported:
                // import into New Project -> openProject -> waitForReady -> getDocumentSource
                let teams = [];
                try {{ teams = (await eda.dmt_Team.getAllTeamsInfo()) || []; }} catch (e) {{}}
                const teamUuid = (teams[0] && teams[0].uuid) || '';
                let newInfo = null;
                if (teamUuid) {{
                  try {{
                    newInfo = await eda.sys_FileManager.importProjectByProjectFile(
                      file,
                      'JLCEDA Pro',
                      undefined,
                      {{
                        operation: 'New Project',
                        newProjectOwnerTeamUuid: teamUuid,
                        newProjectFriendlyName: 'rfpilot_tmp_conv_' + Date.now()
                      }}
                    );
                  }} catch (e) {{
                    lastErr = String(e && e.message ? e.message : e);
                  }}
                }}
                if (!newInfo || !newInfo.uuid) {{
                  return {{ ok: false, error: lastErr || 'importProjectByProjectFile returned undefined' }};
                }}
                await eda.dmt_Project.openProject(newInfo.uuid);
                if (eda.dmt_Project.waitForReady) {{
                  await eda.dmt_Project.waitForReady(newInfo.uuid, 30000);
                }} else {{
                  await new Promise(r => setTimeout(r, 1500));
                }}
                const pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
                const pcbSources = [];
                for (const p of pcbs) {{
                  await eda.dmt_EditorControl.openDocument(p.uuid);
                  await new Promise(r => setTimeout(r, 450));
                  const src = (await eda.sys_FileManager.getDocumentSource()) || '';
                  const fps = (eda.sys_FileManager.getDocumentFootprintSources)
                    ? ((await eda.sys_FileManager.getDocumentFootprintSources()) || [])
                    : [];
                  pcbSources.push({{ name: p.name || 'PCB1', uuid: p.uuid, source: src, footprints: fps }});
                }}
                const schPages = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo)
                  ? ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [])
                  : [];
                const schSources = [];
                for (const pg of schPages) {{
                  await eda.dmt_EditorControl.openDocument(pg.uuid);
                  await new Promise(r => setTimeout(r, 350));
                  const ssrc = (await eda.sys_FileManager.getDocumentSource()) || '';
                  schSources.push({{ name: pg.name || 'P1', uuid: pg.uuid, source: ssrc }});
                }}
                return {{ ok: true, mode: 'get_document_source', pcbSources, schSources }};
                """
                res = cli.invoke(sid, js, timeout=75)
                val = res.get("value") if isinstance(res.get("value"), dict) else {}
                if not res.get("ok") or not val.get("ok"):
                    raise RuntimeError(f"Headless lceda-pro conversion failed: {val.get('error') or res}")

                if val.get("mode") == "offline_local_path":
                    eprj3_hits = sorted(import_stage.rglob("*.eprj3"))
                    created_root = eprj3_hits[0].parent if eprj3_hits else import_stage
                    if target_dir.exists():
                        shutil.rmtree(target_dir)
                    shutil.copytree(created_root, target_dir)
                    return target_dir

                # Materialize get_document_source fallback into target_dir
                (target_dir / "pcb").mkdir(parents=True, exist_ok=True)
                for idx_p, p_item in enumerate(val.get("pcbSources") or [], 1):
                    p_name = _sanitize_slug(p_item.get("name") or f"PCB{idx_p}", fallback=f"PCB{idx_p}")
                    fp_blocks = [
                        str(fp.get("documentSource") or "").rstrip("\n")
                        for fp in (p_item.get("footprints") or [])
                        if isinstance(fp, dict) and str(fp.get("documentSource") or "").strip()
                    ]
                    body = "\n".join([*fp_blocks, str(p_item.get("source") or "").rstrip("\n")]).strip("\n") + "\n"
                    (target_dir / "pcb" / f"{p_name}.epcb2").write_text(body, encoding="utf-8", newline="\n")

                sch_items = val.get("schSources") or []
                if sch_items:
                    (target_dir / "sch" / "Schematic1").mkdir(parents=True, exist_ok=True)
                    for idx_s, s_item in enumerate(sch_items, 1):
                        s_name = _sanitize_slug(s_item.get("name") or f"P{idx_s}", fallback=f"P{idx_s}")
                        s_src = str(s_item.get("source") or "").rstrip("\n") + "\n"
                        (target_dir / "sch" / "Schematic1" / f"{s_name}.esch2").write_text(
                            s_src, encoding="utf-8", newline="\n"
                        )

                slug = _sanitize_slug(archive_path.stem)
                (target_dir / f"{slug}.eprj3").write_text(
                    json.dumps({"name": slug, "format": "folder"}, indent=2, ensure_ascii=False) + "\n",
                    encoding="utf-8",
                )
                return target_dir
            finally:
                try:
                    cli.close_session(sid, destroy=True)
                except (OSError, RuntimeError, TimeoutError, ValueError, subprocess.SubprocessError) as exc:  # cleanup: best-effort session teardown
                    logging.getLogger(__name__).debug("close_session(%s) cleanup warning: %s", sid, exc)
    finally:
        httpd.shutdown()


def _unpack_v3_epru_to_eprj3_dir(
    epru_path: Path,
    project_dir: Path,
    *,
    project_title: str = "",
) -> dict[str, Any]:
    """Deterministically unpack a monolithic V3 `.epru` file into an `.eprj3` folder."""
    return _unpack_v3_epru_text_to_eprj3_dir(
        epru_path.read_text(encoding="utf-8", errors="replace"),
        project_dir,
        project_title=project_title or epru_path.stem,
    )


def _unpack_v3_epru_text_to_eprj3_dir(
    epru_text: str,
    project_dir: Path,
    *,
    project_title: str = "",
) -> dict[str, Any]:
    """Deterministically unpack in-memory V3 `.epru` log text into an `.eprj3` folder (`pcb/*.epcb2`, `sch/.../*.esch2`)."""
    raw_lines = epru_text.splitlines()

    blocks: list[tuple[str, str, list[str]]] = []
    deleted_docs: set[tuple[str, str]] = set()
    doc_titles: dict[tuple[str, str], str] = {}
    doc_boards: dict[tuple[str, str], str] = {}

    cur_dt = ""
    cur_uuid = ""
    cur_lines: list[str] = []

    for ln in raw_lines:
        parsed = parse_epcb2_line(ln)
        if parsed is None:
            continue
        outer, inner = parsed
        rtype = str(outer.get("type") or "")
        if rtype == "DOCHEAD" and isinstance(inner, dict):
            if cur_dt and cur_lines:
                blocks.append((cur_dt, cur_uuid, cur_lines))
            cur_dt = str(inner.get("docType") or "")
            cur_uuid = str(inner.get("uuid") or cur_dt)
            cur_lines = [ln]
            continue

        if not cur_dt:
            continue
        cur_lines.append(ln)
        if rtype == "DELETE_DOC":
            if isinstance(inner, dict) and inner.get("isDelete"):
                deleted_docs.add((cur_dt, cur_uuid))
            elif isinstance(inner, dict) and inner.get("isDelete") is False:
                deleted_docs.discard((cur_dt, cur_uuid))
        elif rtype == "META" and isinstance(inner, dict):
            t_val = str(inner.get("title") or inner.get("name") or "").strip()
            if t_val:
                doc_titles[(cur_dt, cur_uuid)] = t_val
            b_val = str(inner.get("board") or "").strip()
            if b_val:
                doc_boards[(cur_dt, cur_uuid)] = b_val

    if cur_dt and cur_lines:
        blocks.append((cur_dt, cur_uuid, cur_lines))

    lib_lines: list[str] = []
    config_lines: list[str] = []
    boards_by_uuid: dict[str, str] = {}
    sch_by_uuid: dict[str, str] = {}
    pcbs_by_uuid: dict[str, list[str]] = {}
    sch_pages_by_uuid: dict[str, list[str]] = {}

    for dt, uid, blines in blocks:
        if (dt, uid) in deleted_docs:
            continue
        if dt in ("SYMBOL", "FOOTPRINT", "DEVICE"):
            lib_lines.extend(blines)
        elif dt in ("BOARD", "CONFIG", "PROJECT_CONFIG"):
            config_lines.extend(blines)
            if dt == "BOARD":
                boards_by_uuid[uid] = doc_titles.get((dt, uid), "Board1")
        elif dt in ("SCH", "SCHEMATIC"):
            sch_by_uuid[uid] = doc_titles.get((dt, uid), "Schematic1")
        elif dt == "PCB":
            pcbs_by_uuid.setdefault(uid, []).extend(blines)
        elif dt == "SCH_PAGE":
            sch_pages_by_uuid.setdefault(uid, []).extend(blines)

    project_dir.mkdir(parents=True, exist_ok=True)
    pcb_dir = project_dir / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)

    used_pcb_names: set[str] = set()
    pcb_manifest_entries: dict[str, dict[str, Any]] = {}
    for idx_p, (p_uuid, p_lines) in enumerate(pcbs_by_uuid.items(), 1):
        raw_title = doc_titles.get(("PCB", p_uuid)) or f"PCB{idx_p}"
        base_name = _sanitize_slug(raw_title, fallback=f"PCB{idx_p}")
        cand_name = base_name
        suffix_i = 2
        while cand_name.lower() in used_pcb_names:
            cand_name = f"{base_name}_{suffix_i}"
            suffix_i += 1
        used_pcb_names.add(cand_name.lower())

        epcb2_file = pcb_dir / f"{cand_name}.epcb2"
        epcb2_file.write_text("\n".join([*lib_lines, *p_lines]) + "\n", encoding="utf-8", newline="\n")
        pcb_manifest_entries[p_uuid] = {
            "uuid": p_uuid,
            "title": cand_name,
            "board": doc_boards.get(("PCB", p_uuid), next(iter(boards_by_uuid), "")),
            "zIndex": None,
            "parent_uuid": "",
            "source": "",
        }

    sch_manifest_sheets: dict[str, dict[str, Any]] = {}
    primary_sch_uuid = next(iter(sch_by_uuid), "sch_default_0001")
    primary_sch_title = _sanitize_slug(sch_by_uuid.get(primary_sch_uuid, "Schematic1"), fallback="Schematic1")
    if sch_pages_by_uuid:
        sch_folder = project_dir / "sch" / primary_sch_title
        sch_folder.mkdir(parents=True, exist_ok=True)
        used_page_names: set[str] = set()
        for idx_s, (s_uuid, s_lines) in enumerate(sch_pages_by_uuid.items(), 1):
            raw_stitle = doc_titles.get(("SCH_PAGE", s_uuid)) or f"P{idx_s}"
            base_sname = _sanitize_slug(raw_stitle, fallback=f"P{idx_s}")
            cand_sname = base_sname
            suffix_s = 2
            while cand_sname.lower() in used_page_names:
                cand_sname = f"{base_sname}_{suffix_s}"
                suffix_s += 1
            used_page_names.add(cand_sname.lower())

            esch2_file = sch_folder / f"{cand_sname}.esch2"
            esch2_file.write_text("\n".join([*lib_lines, *s_lines]) + "\n", encoding="utf-8", newline="\n")
            sch_manifest_sheets[s_uuid] = {
                "uuid": s_uuid,
                "title": cand_sname,
                "schematic_uuid": primary_sch_uuid,
                "zIndex": idx_s,
                "source": "",
            }

    slug = _sanitize_slug(project_title, fallback="project")
    now_str = time.strftime("%Y-%m-%d %H:%M:%S")
    eprj3_payload = {
        "name": project_title or slug,
        "created_at": now_str,
        "updated_at": now_str,
        "archive": False,
        "cbb_project": 0,
        "ticket": 1,
        "g_ticket": 1,
        "boards": [],
        "pcb_count": len(pcbs_by_uuid),
        "format": "folder",
        "config": "\n".join(config_lines),
        "profile": {
            "boards": {
                b_uid: {"uuid": b_uid, "title": b_title, "zIndex": idx_b}
                for idx_b, (b_uid, b_title) in enumerate(boards_by_uuid.items(), 1)
            },
            "schematics": (
                {
                    primary_sch_uuid: {
                        "uuid": primary_sch_uuid,
                        "name": primary_sch_title,
                        "board": next(iter(boards_by_uuid), ""),
                        "source": "",
                    }
                }
                if sch_pages_by_uuid
                else {}
            ),
            "sheets": sch_manifest_sheets,
            "pcbs": pcb_manifest_entries,
        },
    }
    eprj3_file = project_dir / f"{slug}.eprj3"
    eprj3_file.write_text(json.dumps(eprj3_payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    anomalies: list[str] = []
    if len(pcbs_by_uuid) > 1:
        anomalies.append(f"multi_pcb_project_split({len(pcbs_by_uuid)}_pcbs)")
    if deleted_docs:
        anomalies.append(f"deleted_docs_filtered({len(deleted_docs)})")
    if not pcbs_by_uuid:
        anomalies.append("no_pcb_document_in_archive")

    return {
        "eprj3_path": eprj3_file,
        "distinct_pcb_count": len(pcbs_by_uuid),
        "deleted_doc_count": len(deleted_docs),
        "anomalies": anomalies,
    }


def _select_and_normalize_primary_pcb(
    project_dir: Path,
) -> tuple[Path | None, list[Path], PcbDocument | None, list[str]]:
    """Select the primary populated `.epcb2` and move secondary/scratch `.epcb2` variants into `pcb_variants/`.

    Guarantees `find_epcb2_files(project_dir)[0]` always resolves to the main populated board rather than
    an alphabetically earlier sub-module reuse block or empty scratch PCB.
    """
    anomalies: list[str] = []
    pcb_dir = project_dir / "pcb"
    candidates = sorted(pcb_dir.glob("*.epcb2")) if pcb_dir.is_dir() else sorted(project_dir.rglob("*.epcb2"))
    if not candidates:
        return None, [], None, ["no_epcb2_found"]

    scored: list[tuple[tuple[int, int, int, int], Path, PcbDocument]] = []
    for cand in candidates:
        try:
            doc = parse_epcb2(cand)
            routed_cnt = len(doc.lines) + len(doc.arcs) + len(doc.vias)
            comp_cnt = len(doc.components)
            pad_cnt = len(doc.pads)
            rank = (
                1 if routed_cnt > 0 else 0,
                comp_cnt,
                routed_cnt,
                pad_cnt,
            )
            scored.append((rank, cand, doc))
        except Exception as exc:
            anomalies.append(f"pcb_parse_error({cand.name}:{type(exc).__name__})")

    if not scored:
        return None, [], None, anomalies

    scored.sort(key=lambda item: item[0], reverse=True)
    _, best_path, best_doc = scored[0]

    secondary_paths: list[Path] = []
    if len(scored) > 1 and pcb_dir.is_dir() and best_path.parent == pcb_dir:
        variants_dir = project_dir / "pcb_variants"
        variants_dir.mkdir(parents=True, exist_ok=True)
        for _, other_path, _ in scored[1:]:
            if other_path.parent == pcb_dir:
                dest = variants_dir / other_path.name
                shutil.move(str(other_path), str(dest))
                secondary_paths.append(dest)
            else:
                secondary_paths.append(other_path)

    if len(best_doc.components) == 0 and len(best_doc.lines) == 0 and len(best_doc.pads) == 0:
        anomalies.append("empty_pcb_placeholder_no_primitives")
    elif len(best_doc.components) > 0 and len(best_doc.lines) == 0 and len(best_doc.arcs) == 0:
        anomalies.append("unrouted_ratsnest_only_zero_traces")
    elif len(best_doc.components) == 0 and (len(best_doc.lines) > 0 or len(best_doc.pads) > 0):
        anomalies.append("copper_only_art_or_antenna_zero_bom_components")
    if not best_doc.layer_phys:
        anomalies.append("layer_phys_omitted_cloud_default_stackup")

    return best_path, secondary_paths, best_doc, anomalies


def _collect_net_count(doc: PcbDocument | None) -> int:
    if doc is None:
        return 0
    nets: set[str] = set()
    for ln in doc.lines.values():
        if ln.net_name:
            nets.add(ln.net_name)
    for arc in doc.arcs.values():
        if arc.net_name:
            nets.add(arc.net_name)
    for via in doc.vias.values():
        if via.net_name:
            nets.add(via.net_name)
    for pad in doc.pads.values():
        if pad.net_name:
            nets.add(pad.net_name)
    for pour in doc.pours.values():
        if pour.net_name:
            nets.add(pour.net_name)
    return len(nets)


def prepare_wild_board_archive(
    archive_or_path: str | Path,
    output_dir: str | Path,
    *,
    prefer_headless_lceda: bool | None = None,
) -> dict[str, Any]:
    """Universal loader/unpacker/converter for `.epro2`, backup `.zip`, `.eprj3`, `.epru`, and `.epcb2` wild boards."""
    src = Path(archive_or_path)
    if not src.exists():
        return {
            "ok": False,
            "status": "FILE_NOT_FOUND",
            "error_code": "FILE_NOT_FOUND",
            "error": f"Archive or project path does not exist: {src}",
            "recovery_hint": "Verify `archive_or_path` points to an existing `.epro2`, `.zip`, `.eprj3`, `.epru`, or `.epcb2` path.",
        }

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)

    anomalies: list[str] = []
    source_format = "unknown"
    conversion_method = "direct_copy"
    project_name = src.stem if src.is_file() else src.name
    project_dir = out_root / _sanitize_slug(project_name, fallback="wild_board")
    if project_dir.exists():
        shutil.rmtree(project_dir)

    # Case A: Directory or `.eprj3` manifest pointing to a folder project
    if src.is_dir() or (src.is_file() and src.suffix.lower() == ".eprj3"):
        src_folder = src if src.is_dir() else src.parent
        source_format = "eprj3_dir"
        shutil.copytree(src_folder, project_dir)
        eprj3_cands = sorted(project_dir.glob("*.eprj3"))
        if eprj3_cands:
            try:
                meta = json.loads(eprj3_cands[0].read_text(encoding="utf-8", errors="replace"))
                if isinstance(meta, dict) and meta.get("name"):
                    project_name = str(meta["name"])
            except (OSError, json.JSONDecodeError, ValueError, TypeError) as exc:
                logging.getLogger(__name__).warning("Failed reading project metadata from %s: %s", eprj3_cands[0], exc)

    # Case B: ZIP-based EasyEDA Pro archives (`.epro2`, `.epro`, backup `.zip`)
    elif src.is_file() and (src.suffix.lower() in (".epro2", ".epro", ".zip") or zipfile.is_zipfile(src)):
        mem_result: tuple[str, str, str, list[str]] | None = None
        has_v2_or_epru = False
        with zipfile.ZipFile(src, "r") as zf:
            names_low = [m.filename.lower() for m in zf.infolist() if not m.is_dir()]
            has_v2_or_epru = any(n.endswith((".epcb", ".epru")) for n in names_low)
            if prefer_headless_lceda is not True:
                mem_result = _extract_v3_zip_in_memory(zf, project_dir, fallback_title=project_name)

        if mem_result is not None:
            project_name, src_fmt, conversion_method, mem_anoms = mem_result
            source_format = "backup_zip_v3" if (src_fmt == "epro2_v3" and src.suffix.lower() == ".zip") else src_fmt
            anomalies.extend(mem_anoms)
        elif prefer_headless_lceda is True and detect_lceda_executable() is not None:
            source_format = "backup_zip_v3" if src.suffix.lower() == ".zip" else "epro2_v3"
            try:
                _convert_archive_via_headless_lceda(src, project_dir)
                conversion_method = "headless_lceda_import"
            except Exception as exc:
                anomalies.append(f"headless_import_fallback_to_python({type(exc).__name__})")
                with zipfile.ZipFile(src, "r") as zf:
                    fb = _extract_v3_zip_in_memory(zf, project_dir, fallback_title=project_name)
                if fb is None:
                    return {
                        "ok": False,
                        "status": "CONVERSION_FAILED",
                        "error_code": "ARCHIVE_CONVERSION_FAILED",
                        "error": str(exc),
                        "source_path": str(src.resolve()),
                        "source_format": source_format,
                    }
                project_name, _, conversion_method, fb_anoms = fb
                anomalies.extend(fb_anoms)
        elif has_v2_or_epru or prefer_headless_lceda is not False:
            source_format = "epro2_v2_converted"
            conversion_method = "headless_lceda_import"
            try:
                _convert_archive_via_headless_lceda(src, project_dir)
                anomalies.append("v2_archive_converted_via_headless_lceda")
            except Exception as exc:
                return {
                    "ok": False,
                    "status": "CONVERSION_FAILED",
                    "error_code": "LCEDA_CLI_UNAVAILABLE" if isinstance(exc, FileNotFoundError) else "ARCHIVE_CONVERSION_FAILED",
                    "error": str(exc),
                    "source_path": str(src.resolve()),
                    "source_format": source_format,
                }
        else:
            return {
                "ok": False,
                "status": "UNSUPPORTED_ARCHIVE",
                "error_code": "UNSUPPORTED_ARCHIVE",
                "error": f"Archive {src} contains neither V3 (.eprj3/.epcb2/.epru) nor V2 (.epcb) EasyEDA PCB files.",
                "source_path": str(src.resolve()),
            }

    # Case C: Standalone V3 `.epru` log file
    elif src.is_file() and src.suffix.lower() == ".epru":
        source_format = "epru_file"
        conversion_method = "python_v3_unpack"
        unpack_info = _unpack_v3_epru_to_eprj3_dir(src, project_dir, project_title=project_name)
        anomalies.extend(unpack_info["anomalies"])

    # Case D: Standalone V3 `.epcb2` file
    elif src.is_file() and src.suffix.lower() == ".epcb2":
        source_format = "epcb2_file"
        conversion_method = "direct_copy"
        (project_dir / "pcb").mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, project_dir / "pcb" / src.name)
        # Copy companion library / schematic folders if `src` came from an `.eprj3` tree
        maybe_root = src.parent.parent if src.parent.name.lower() == "pcb" else None
        if maybe_root and maybe_root.is_dir():
            for sub in ("library", "sch"):
                if (maybe_root / sub).is_dir():
                    shutil.copytree(maybe_root / sub, project_dir / sub)
            for eprj3_f in maybe_root.glob("*.eprj3"):
                shutil.copy2(eprj3_f, project_dir / eprj3_f.name)

    else:
        return {
            "ok": False,
            "status": "UNSUPPORTED_FORMAT",
            "error_code": "UNSUPPORTED_FORMAT",
            "error": f"Unsupported board file format: {src}",
            "source_path": str(src.resolve()),
        }

    primary_pcb, secondary_pcbs, parsed_doc, pcb_anomalies = _select_and_normalize_primary_pcb(project_dir)
    for item in pcb_anomalies:
        if item not in anomalies:
            anomalies.append(item)

    esch2_files = sorted(project_dir.rglob("*.esch2"))
    eprj3_files = sorted(project_dir.glob("*.eprj3"))

    copper_layers = parsed_doc.copper_layer_ids() if parsed_doc is not None else []
    comp_count = len(parsed_doc.components) if parsed_doc is not None else 0
    pad_count = len(parsed_doc.pads) if parsed_doc is not None else 0
    line_count = len(parsed_doc.lines) if parsed_doc is not None else 0
    via_count = len(parsed_doc.vias) if parsed_doc is not None else 0
    pour_count = len(parsed_doc.pours) if parsed_doc is not None else 0
    net_count = _collect_net_count(parsed_doc)

    # Verify `find_epcb2_files(project_dir)` agrees on primary PCB when present
    resolved_epcb2 = ""
    if primary_pcb is not None:
        found = find_epcb2_files(project_dir)
        resolved_epcb2 = str(found[0].resolve()) if found else str(primary_pcb.resolve())

    return {
        "ok": True,
        "status": "PREPARED",
        "source_path": str(src.resolve()),
        "source_format": source_format,
        "conversion_method": conversion_method,
        "project_name": project_name,
        "local_project_path": str(project_dir.resolve()),
        "eprj3_path": str(eprj3_files[0].resolve()) if eprj3_files else "",
        "epcb2_path": resolved_epcb2,
        "secondary_epcb2_paths": [str(p.resolve()) for p in secondary_pcbs],
        "esch2_paths": [str(p.resolve()) for p in esch2_files],
        "copper_layers": copper_layers,
        "layer_count": len(copper_layers),
        "component_count": comp_count,
        "pad_count": pad_count,
        "line_count": line_count,
        "via_count": via_count,
        "pour_count": pour_count,
        "net_count": net_count,
        "anomalies": anomalies,
    }
