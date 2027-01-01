"""Live EasyEDA Pro active canvas snapshot, camera highlight & PCB edit sync mixin.

Split out of `eda/lceda_cli.py`.
"""

from __future__ import annotations

import json
import re
import time
from pathlib import Path
from typing import Any

from .lceda_bridge import (
    ActiveProjectSnapshotResult,
    ActiveSnapshotResult,
    HighlightResult,
    NativeDrcResult,
    _JS_DRC_LEAF_HELPER,
    _JS_FALLBACK_PADS_HELPER,
    _JS_FETCH_ARCHIVE_HELPER,
    _LIVE_SNAPSHOT_CACHE_TTL_SEC,
    _derive_drc_passed,
    _get_cached_pcb_snapshot,
    _get_cached_project_snapshot,
    _materialize_pcb_snapshot_file,
    _normalize_viewport_region_mil,
    _store_cached_pcb_snapshot,
    _store_cached_project_snapshot,
    _summarize_erc_detail,
    get_cached_session_title,
    invalidate_live_snapshot_cache,
)


class _LcedaLiveCanvasMixin:
    """Mixin providing active window capture, radar highlighting, and live PCB edits."""

    def export_active_pcb_snapshot(
        self,
        output_dir: str | Path,
        session_id: str | None = None,
        run_drc: bool = True,
        force_refresh: bool = False,
        ttl_sec: float = _LIVE_SNAPSHOT_CACHE_TTL_SEC,
        reuse_any_cached: bool = False,
    ) -> ActiveSnapshotResult:
        """Read-only export of the active PCB + embedded library metadata + optional single-pass live DRC."""
        t_total0 = time.perf_counter()
        t_res0 = time.perf_counter()
        explicit_sid = bool(session_id is not None and str(session_id).strip())
        if explicit_sid:
            target_sid = str(session_id).strip()
            expected_title = get_cached_session_title(target_sid)
        else:
            chosen = self._pick_alive_session(None, use_cache=True)
            if chosen is None:
                raise RuntimeError(
                    "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA (V4.1.70+) 中打开目标工程窗口。"
                )
            target_sid = str(chosen["sessionId"])
            expected_title = str(chosen.get("title") or chosen.get("windowTitle") or "")
        pre_resolve_ms = (time.perf_counter() - t_res0) * 1000.0

        if not force_refresh:
            cached = _get_cached_pcb_snapshot(
                self,
                target_sid,
                bool(run_drc),
                output_dir,
                ttl_sec=ttl_sec,
                session_resolve_ms=pre_resolve_ms,
                expected_window_title=expected_title,
                reuse_any_cached=bool(reuse_any_cached),
            )
            if cached is not None:
                return cached

        run_drc_js = "true" if run_drc else "false"
        js = (
            _JS_FETCH_ARCHIVE_HELPER
            + _JS_FALLBACK_PADS_HELPER
            + _JS_DRC_LEAF_HELPER
            + f"""
        const curProj = (eda.dmt_Project && eda.dmt_Project.getCurrentProjectInfo)
          ? await eda.dmt_Project.getCurrentProjectInfo()
          : null;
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
        if (!curDoc || curDoc.documentType !== 3 || curDoc.uuid !== targetPcb.uuid) {{
          await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
          await new Promise(r => setTimeout(r, 800));
        }}
        const livePcbSource = await eda.sys_FileManager.getDocumentSource();
        const arch = await _fetchProjectArchive(curProj);
        let drcOk = false;
        let drcDetail = [];
        let drcRan = false;
        if ({run_drc_js}) {{
          try {{
            drcDetail = await eda.pcb_Drc.check(true, false, true);
            drcOk = _drcPassedFromDetail(drcDetail);
            drcRan = true;
          }} catch (e) {{}}
        }}
        const fallbackPads = arch.b64 ? [] : (await _extractFallbackPads());
        return {{
          ok: true,
          projectInfo: curProj,
          pcbInfo: targetPcb,
          livePcbSource: livePcbSource,
          projectArchiveName: arch.name,
          projectArchiveB64: arch.b64,
          projectArchiveSource: arch.source,
          fallbackPads: fallbackPads,
          drcRan: drcRan,
          drcOk: drcOk,
          drcDetail: drcDetail
        }};
        """
        )
        t_inv0 = time.perf_counter()
        sid, title, res, invoke_resolve_ms = self._invoke_session_fast(
            target_sid if explicit_sid else None,
            js,
            timeout=55,
        )
        invoke_ms = max(0.0, (time.perf_counter() - t_inv0) * 1000.0 - invoke_resolve_ms)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            err = val.get("error") or res
            raise RuntimeError(f"只读抓取活跃嘉立创EDA PCB 失败: {err}")

        t_unpack0 = time.perf_counter()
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
        proj_uuid = str(proj_info.get("uuid") or "")
        live_src = str(val.get("livePcbSource") or "")

        out_path = Path(output_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        snapshot_file, has_libs, snap_bytes = _materialize_pcb_snapshot_file(
            out_path,
            safe_slug,
            val.get("projectArchiveB64"),
            live_src,
            val.get("fallbackPads"),
            require_live_on_fallback=True,
        )
        unpack_ms = (time.perf_counter() - t_unpack0) * 1000.0

        drc_ran = bool(val.get("drcRan"))
        if drc_ran:
            drc_passed, by_cat, total_leaf = _derive_drc_passed(
                val.get("drcDetail"),
                explicit_drc_ok=val.get("drcOk"),
            )
        else:
            drc_passed, by_cat, total_leaf = False, {}, 0
        clearance_errs = by_cat.get("Clearance Error", 0)
        drc_res = NativeDrcResult(
            ran=drc_ran,
            passed=drc_ran and drc_passed,
            summary=(
                f"totalErrors={total_leaf}, clearanceErrors={clearance_errs}, byCategory={by_cat}"
                if drc_ran
                else ("native DRC invocation failed" if run_drc else "skipped (run_drc=False)")
            ),
            clearance_error_count=clearance_errs,
            total_leaf_errors=total_leaf,
            by_category=by_cat,
        )
        total_ms = (time.perf_counter() - t_total0) * 1000.0
        result = ActiveSnapshotResult(
            session_id=sid,
            window_title=title,
            project_name=str(raw_proj_name),
            pcb_name=pcb_name,
            pcb_uuid=pcb_uuid,
            snapshot_path=str(snapshot_file),
            has_embedded_libraries=has_libs,
            native_drc=drc_res,
            cache_hit=False,
            timing_breakdown_ms={
                "session_resolve_ms": round(pre_resolve_ms + invoke_resolve_ms, 2),
                "invoke_ms": round(invoke_ms, 2),
                "unpack_merge_ms": round(unpack_ms, 2),
                "total_ms": round(total_ms, 2),
            },
        )
        # Never poison the `(sid, True)` cache with a transient failed DRC invocation
        if not (run_drc and not drc_ran):
            _store_cached_pcb_snapshot(
                self,
                sid,
                bool(run_drc),
                project_uuid=proj_uuid,
                result=result,
                snapshot_bytes=snap_bytes,
            )
        return result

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
        t_total0 = time.perf_counter()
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
        let usedScaleRatio = null;
        if (!Number.isNaN(focusX) && !Number.isNaN(focusY)) {{
          const scaleRatio = Math.max(9, Math.min(65, Math.round(13500 / Math.max(focusSpan, 200))));
          usedScaleRatio = scaleRatio;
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
        const toastTxt = req.message || (
          'RF-Pilot: 无损临时雷达定位（未改动铜皮，支持一键清除或 Ctrl+Z）'
          + (autoLabel ? (' — ' + autoLabel) : (' — ' + selectedCount + ' 个图元'))
        );
        const toastShown = showToast(toastTxt, 'warn');

        return {{
          ok: true,
          pcbName: targetPcb.name || 'PCB',
          selectedCount,
          matchedDesignators: matchedDes,
          matchedNets: matchedNets,
          markerCount: markers.length,
          viewport,
          focusMil: (!Number.isNaN(focusX) && !Number.isNaN(focusY)) ? [focusX, focusY] : null,
          focusSpanMil: focusSpan,
          scaleRatio: usedScaleRatio,
          toastShown
        }};
        """
        t_inv0 = time.perf_counter()
        sid, title, res, resolve_ms = self._invoke_session_fast(session_id, js, timeout=35)
        invoke_ms = max(0.0, (time.perf_counter() - t_inv0) * 1000.0 - resolve_ms)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            err = val.get("error") or res
            raise RuntimeError(f"嘉立创EDA 画布定位高亮失败: {err}")

        sel_cnt = int(val.get("selectedCount") or 0)
        m_des = [str(x) for x in (val.get("matchedDesignators") or [])]
        m_nets = [str(x) for x in (val.get("matchedNets") or [])]
        mk_cnt = int(val.get("markerCount") or 0)
        raw_focus = val.get("focusMil")
        focus_xy: tuple[float, float] | None = (
            (float(raw_focus[0]), float(raw_focus[1]))
            if isinstance(raw_focus, list) and len(raw_focus) >= 2
            else (
                (float(location_mil[0]), float(location_mil[1]))
                if location_mil is not None
                else None
            )
        )
        vp = _normalize_viewport_region_mil(
            val.get("viewport") if isinstance(val.get("viewport"), dict) else None,
            focus_xy,
            focus_span_mil=val.get("focusSpanMil"),
            scale_ratio=val.get("scaleRatio"),
        )
        pcb_name = str(val.get("pcbName") or "PCB")
        total_ms = (time.perf_counter() - t_total0) * 1000.0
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
            timing_breakdown_ms={
                "session_resolve_ms": round(resolve_ms, 2),
                "lceda_ipc_ms": round(invoke_ms, 2),
                "total_ms": round(total_ms, 2),
            },
        )

    def apply_live_canvas_operations(
        self,
        operations: dict[str, Any],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        rebuild_copper: bool = True,
        run_drc: bool = True,
        highlight_after: bool = True,
        save_after: bool = False,
        use_command_group: bool = True,
        enforce_optimistic_lock: bool = True,
        verify_centerline_readback: bool = False,
        existing_backup_path: str | Path | None = None,
    ) -> dict[str, Any]:
        """Execute collision-checked PCB surgeries directly on the active EasyEDA canvas (with backup, dual-hash lock & CommandGroup rollback)."""
        from ..engine.live_tx_guard import (
            compute_pcb_source_double_hash,
            verify_centerline_readback_consistency,
            wrap_live_js_command_group,
        )
        from .lceda_live_helpers import (
            JS_CREATE_VIA_SAFE_HELPER,
            JS_EXECUTE_EXTENDED_PCB_OPS_SNIPPET,
            JS_MODIFY_PADS_AND_NPTH_CLEANUP_HELPER,
        )

        explicit_sid = bool(session_id is not None and str(session_id).strip())
        if explicit_sid:
            sid = str(session_id).strip()
            title = get_cached_session_title(sid)
        else:
            chosen = self._pick_alive_session(None, use_cache=True)
            if chosen is None:
                raise RuntimeError(
                    "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
                )
            sid = str(chosen["sessionId"])
            title = str(chosen.get("title") or chosen.get("windowTitle") or "")

        # 1. Reuse existing backup from unified transaction or export 1 fresh safety backup (run_drc=False)
        bdir = Path(backup_dir)
        bdir.mkdir(parents=True, exist_ok=True)
        if existing_backup_path:
            backup_path_str = str(existing_backup_path)
        else:
            invalidate_live_snapshot_cache(sid)
            try:
                backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid, run_drc=False, force_refresh=False)
            except TypeError:
                backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid)
            backup_path_str = str(backup_snap.snapshot_path)
            if not title:
                title = get_cached_session_title(sid) or str(getattr(backup_snap, "window_title", "") or "")

        backup_hashes: dict[str, str] | None = None
        if enforce_optimistic_lock and backup_path_str:
            snap_p = Path(backup_path_str)
            if snap_p.is_file() and snap_p.suffix.lower() == ".epcb2":
                backup_hashes = compute_pcb_source_double_hash(snap_p)

        payload = {
            "componentMoves": operations.get("component_moves") or [],
            "lineWidthUpdates": operations.get("line_width_updates") or [],
            "deleteLineIds": operations.get("delete_line_ids") or [],
            "deleteLineSpecs": operations.get("delete_line_specs") or [],
            "deleteViaSpecs": operations.get("delete_via_specs") or [],
            "deleteArcSpecs": operations.get("delete_arc_specs") or [],
            "modifyPads": operations.get("modify_pads") or [],
            "createLines": operations.get("create_lines") or [],
            "createVias": operations.get("create_vias") or [],
            "createKeepoutRegions": operations.get("create_keepout_regions") or [],
            "pourUpdates": operations.get("pour_updates") or [],
            "createPours": operations.get("create_pours") or [],
            "deletePourIds": [str(x) for x in (operations.get("delete_pour_ids") or [])],
            "padNetUpdates": operations.get("pad_net_updates") or [],
            "rebuildCopper": bool(rebuild_copper),
            "runDrc": bool(run_drc),
            "highlightAfter": bool(highlight_after),
            "saveAfter": bool(save_after),
            "captureReadback": bool(verify_centerline_readback and (operations.get("create_lines") or [])),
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

        __EXTENDED_PCB_OPS__

        // C. Create new chamfer / strap / trimmed / bypass lines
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

        // D. Create SUTURE (viaType=2) or normal (viaType=0) vias via safe compatibility wrapper
        for (const v of ops.createVias) {{
          try {{
            const obj = await _createViaCompat(v);
            if (obj) {{
              createdVias += 1;
              if (obj.getState_PrimitiveId) touchedIds.push(String(obj.getState_PrimitiveId()));
              focusXs.push(Number(v.x));
              focusYs.push(Number(v.y));
            }} else {{
              errors.push(`create_vias: create returned empty for (${{v.x}}, ${{v.y}}) net=${{v.net || 'GND'}}`);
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
            rollback: true,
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
            drcDetail = await eda.pcb_Drc.check(true, false, true);
            drcOk = (typeof drcDetail === 'boolean')
              ? drcDetail
              : (Array.isArray(drcDetail) && drcDetail.every(c => !c || !Array.isArray(c.list) || c.list.every(s => s && Array.isArray(s.list) && s.list.length === 0)));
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

        let readbackSource = '';
        if (ops.captureReadback && eda.sys_FileManager && eda.sys_FileManager.getDocumentSource) {{
          try {{ readbackSource = (await eda.sys_FileManager.getDocumentSource()) || ''; }} catch (e) {{}}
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
          modifiedPads,
          deletedVias,
          deletedArcs,
          updatedPours,
          createdPours,
          deletedPours,
          updatedPadNets,
          repourOk,
          drcOk,
          drcDetail,
          readbackSource
        }};
        """
        js = (
            JS_CREATE_VIA_SAFE_HELPER
            + JS_MODIFY_PADS_AND_NPTH_CLEANUP_HELPER
            + js.replace("__EXTENDED_PCB_OPS__", JS_EXECUTE_EXTENDED_PCB_OPS_SNIPPET)
        )
        if use_command_group or backup_hashes is not None:
            js = wrap_live_js_command_group(
                js,
                group_name="rf_pilot_live_ops",
                expected_full_hash=(backup_hashes or {}).get("full_sha256"),
                expected_copper_hash=(backup_hashes or {}).get("copper_sha256"),
            )
        try:
            sid, inv_title, res, _ = self._invoke_session_fast(sid, js, timeout=90)
        finally:
            invalidate_live_snapshot_cache(sid)
        if not title and inv_title:
            title = inv_title
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            if val.get("conflict") == "OPTIMISTIC_LOCK_CONFLICT":
                raise RuntimeError(
                    f"嘉立创EDA 画布并发乐观锁冲突（备份后画布铜层已变化，已自动中止防覆盖）: {val}"
                )
            raise RuntimeError(f"嘉立创EDA 画布实时修改失败: {val.get('errors') or val.get('error') or res}")

        drc_passed, by_cat, total_leaf = _derive_drc_passed(
            val.get("drcDetail"),
            explicit_drc_ok=val.get("drcOk"),
        )
        readback_report: dict[str, Any] | None = None
        if verify_centerline_readback and operations.get("create_lines") and val.get("readbackSource"):
            from ..eprj3.parser import parse_epcb2

            rb_file = bdir / "_live_readback_verify.epcb2"
            rb_file.write_text(str(val["readbackSource"]), encoding="utf-8")
            readback_report = verify_centerline_readback_consistency(
                list(operations.get("create_lines") or []),
                parse_epcb2(rb_file),
            )
        return {
            "ok": True,
            "saved": bool(val.get("saved", False)),
            "session_id": sid,
            "window_title": title,
            "pcb_name": val.get("pcbName"),
            "backup_snapshot_path": backup_path_str,
            "backup_hashes": backup_hashes,
            "command_group_wrapped": bool(use_command_group or backup_hashes is not None),
            "centerline_readback": readback_report,
            "undo_hint": "修改前快照已自动备份，且已包裹 CommandGroup 原子事务（可一键 Ctrl+Z 撤销）。",
            "applied_counts": {
                "moved_components": int(val.get("movedComponents") or 0),
                "modified_lines": int(val.get("modifiedLines") or 0),
                "deleted_lines": int(val.get("deletedLines") or 0),
                "created_lines": int(val.get("createdLines") or 0),
                "created_vias": int(val.get("createdVias") or 0),
                "created_keepout_regions": int(val.get("createdRegions") or 0),
                "modified_pads": int(val.get("modifiedPads") or 0),
                "deleted_vias": int(val.get("deletedVias") or 0),
                "deleted_arcs": int(val.get("deletedArcs") or 0),
                "updated_pours": int(val.get("updatedPours") or 0),
                "created_pours": int(val.get("createdPours") or 0),
                "deleted_pours": int(val.get("deletedPours") or 0),
                "updated_pad_nets": int(val.get("updatedPadNets") or 0),
            },
            "repour_executed": bool(val.get("repourOk")),
            "native_drc": {
                "ran": bool(run_drc),
                "passed": bool(run_drc) and drc_passed,
                "clearance_error_count": by_cat.get("Clearance Error", 0),
                "total_leaf_errors": total_leaf,
                "by_category": by_cat,
            },
        }

    def sync_native_rules_to_live_canvas(
        self,
        doc: Any,
        *,
        constraint_set: Any = None,
        rules_yaml_path: str | Path | None = None,
        session_id: str | None = None,
    ) -> dict[str, Any]:
        """Push BoardConstraintSet + optional rfpilot.rules.yaml into active EasyEDA native rules & verify readback."""
        from ..engine.live_tx_guard import build_native_rules_sync_payload, verify_native_rules_readback

        payload = build_native_rules_sync_payload(doc, constraint_set=constraint_set, rules_yaml_path=rules_yaml_path)
        sid, title, res, _ = self._invoke_session_fast(session_id, payload["js_apply_rules"], timeout=45)
        val = res.get("value") or {}
        if not res.get("ok") or not isinstance(val, dict):
            raise RuntimeError(f"嘉立创EDA 原生规则同步失败: {res}")
        rb_check = verify_native_rules_readback(payload, val.get("readback") or {})
        return {
            "ok": bool(val.get("ok")) and bool(rb_check.get("passed")),
            "session_id": sid,
            "window_title": title,
            "applied": val.get("applied") or {},
            "errors": val.get("errors") or [],
            "readback_verification": rb_check,
        }

    def sync_live_components_and_verify(
        self,
        replacements: list[dict[str, Any]],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        run_erc: bool = True,
        run_drc: bool = True,
        existing_backup_path: str | Path | None = None,
    ) -> dict[str, Any]:
        """Synchronize component attributes across BOTH Schematic & PCB in an open EasyEDA window + run native ERC & DRC."""
        explicit_sid = bool(session_id is not None and str(session_id).strip())
        if explicit_sid:
            sid = str(session_id).strip()
            title = get_cached_session_title(sid)
        else:
            chosen = self._pick_alive_session(None, use_cache=True)
            if chosen is None:
                raise RuntimeError(
                    "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA中打开目标工程窗口。"
                )
            sid = str(chosen["sessionId"])
            title = str(chosen.get("title") or chosen.get("windowTitle") or "")

        if existing_backup_path:
            backup_path_str = str(existing_backup_path)
        else:
            invalidate_live_snapshot_cache(sid)
            bdir = Path(backup_dir)
            bdir.mkdir(parents=True, exist_ok=True)
            try:
                backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid, run_drc=False, force_refresh=False)
            except TypeError:
                backup_snap = self.export_active_pcb_snapshot(bdir, session_id=sid)
            backup_path_str = str(backup_snap.snapshot_path)
            if not title:
                title = get_cached_session_title(sid) or str(getattr(backup_snap, "window_title", "") or "")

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
              drcDetail = await eda.pcb_Drc.check(true, false, true);
              drcOk = (typeof drcDetail === 'boolean')
                ? drcDetail
                : (Array.isArray(drcDetail) && drcDetail.every(c => !c || !Array.isArray(c.list) || c.list.every(s => s && Array.isArray(s.list) && s.list.length === 0)));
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
        try:
            sid, inv_title, res, _ = self._invoke_session_fast(sid, js, timeout=90)
        finally:
            invalidate_live_snapshot_cache(sid)
        if not title and inv_title:
            title = inv_title
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            raise RuntimeError(f"嘉立创EDA 原理图+PCB 实时器件属性同步失败: {val.get('error') or res}")

        erc_err, erc_warn, erc_rules, erc_viols = _summarize_erc_detail(val.get("ercDetail"))
        drc_passed, drc_cat, drc_leaf = _derive_drc_passed(
            val.get("drcDetail"),
            explicit_drc_ok=val.get("drcOk"),
        )
        return {
            "ok": True,
            "session_id": sid,
            "window_title": title,
            "backup_snapshot_path": backup_path_str,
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
                "passed": bool(run_drc) and drc_passed,
                "clearance_error_count": drc_cat.get("Clearance Error", 0),
                "total_leaf_errors": drc_leaf,
                "by_category": drc_cat,
            },
        }

    def export_active_project_snapshot(
        self,
        output_dir: str | Path,
        session_id: str | None = None,
        run_drc: bool = True,
        force_refresh: bool = False,
        ttl_sec: float = _LIVE_SNAPSHOT_CACHE_TTL_SEC,
        allow_pcb_snapshot_reuse: bool = False,
        reuse_any_cached: bool = False,
    ) -> ActiveProjectSnapshotResult:
        """Read-only snapshot capturing BOTH active PCB and all active schematic pages from an open EasyEDA session."""
        t_total0 = time.perf_counter()
        t_res0 = time.perf_counter()
        explicit_sid = bool(session_id is not None and str(session_id).strip())
        if explicit_sid:
            target_sid = str(session_id).strip()
            expected_title = get_cached_session_title(target_sid)
        else:
            chosen = self._pick_alive_session(None, use_cache=True)
            if chosen is None:
                raise RuntimeError(
                    "未检测到正在运行的嘉立创EDA客户端会话。请先在嘉立创EDA (V4.1.70+) 中打开目标工程窗口。"
                )
            target_sid = str(chosen["sessionId"])
            expected_title = str(chosen.get("title") or chosen.get("windowTitle") or "")
        pre_resolve_ms = (time.perf_counter() - t_res0) * 1000.0

        if not force_refresh:
            cached = _get_cached_project_snapshot(
                self,
                target_sid,
                bool(run_drc),
                output_dir,
                ttl_sec=ttl_sec,
                session_resolve_ms=pre_resolve_ms,
                allow_pcb_snapshot_reuse=allow_pcb_snapshot_reuse,
                expected_window_title=expected_title,
                reuse_any_cached=bool(reuse_any_cached),
            )
            if cached is not None:
                return cached

        run_drc_js = "true" if run_drc else "false"
        js = (
            _JS_FETCH_ARCHIVE_HELPER
            + _JS_FALLBACK_PADS_HELPER
            + _JS_DRC_LEAF_HELPER
            + f"""
        for (let _try = 0; _try < 30; _try++) {{
          let _pcbs = [];
          let _schs = [];
          let _bds = [];
          try {{
            if (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo) _pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
          }} catch (_eP) {{ _pcbs = []; }}
          try {{
            if (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo) _schs = (await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [];
          }} catch (_eS) {{ _schs = []; }}
          try {{
            if (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo) _bds = (await eda.dmt_Board.getAllBoardsInfo()) || [];
          }} catch (_eB) {{ _bds = []; }}
          const _expectsPcb = Array.isArray(_bds) && _bds.some(b => b && b.pcb && b.pcb.uuid);
          if (Array.isArray(_pcbs) && _pcbs.length > 0 && ((Array.isArray(_schs) && _schs.length > 0) || _try >= 4)) break;
          if (!_expectsPcb && Array.isArray(_schs) && _schs.length > 0 && _try >= 6) break;
          await new Promise(r => setTimeout(r, 600));
        }}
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

        const arch = await _fetchProjectArchive(projInfo);

        let targetPcb = null;
        let livePcbSource = '';
        let fallbackPads = [];
        let drcRan = false;
        let drcOk = false;
        let drcDetail = [];
        if (pcbs.length > 0) {{
          targetPcb = (initDoc && initDoc.documentType === 3)
            ? (pcbs.find(p => p.uuid === initDoc.uuid) || pcbs[0])
            : pcbs[0];
          if (!initDoc || initDoc.documentType !== 3 || initDoc.uuid !== targetPcb.uuid) {{
            await eda.dmt_EditorControl.openDocument(targetPcb.uuid);
            await new Promise(r => setTimeout(r, 500));
          }}
          livePcbSource = (await eda.sys_FileManager.getDocumentSource()) || '';
          if ({run_drc_js}) {{
            try {{
              drcDetail = await eda.pcb_Drc.check(true, false, true);
              drcOk = _drcPassedFromDetail(drcDetail);
              drcRan = true;
            }} catch (e) {{}}
          }}
          if (!arch.b64) {{
            fallbackPads = await _extractFallbackPads();
          }}
        }}

        const schPages = [];
        for (const pg of schPagesInfo) {{
          try {{
            await eda.dmt_EditorControl.openDocument(pg.uuid);
            await new Promise(r => setTimeout(r, 320));
            const src = (await eda.sys_FileManager.getDocumentSource()) || '';
            let compCnt = 0;
            let wireCnt = 0;
            try {{ compCnt = ((await eda.sch_PrimitiveComponent.getAll()) || []).length; }} catch (e) {{}}
            try {{ wireCnt = ((await eda.sch_PrimitiveWire.getAll()) || []).length; }} catch (e) {{}}
            schPages.push({{
              uuid: pg.uuid,
              name: pg.name || 'P1',
              schematicUuid: pg.parentSchematicUuid || pg.schematicUuid || '',
              source: src,
              componentCount: compCnt,
              wireCount: wireCnt
            }});
          }} catch (e) {{}}
        }}

        if (initDoc && initDoc.uuid) {{
          try {{ await eda.dmt_EditorControl.openDocument(initDoc.uuid); }} catch (e) {{}}
        }}

        return {{
          ok: true,
          projectInfo: projInfo,
          boards: boards.map(b => ({{
            name: b.name || '',
            schematicUuid: b.schematic ? b.schematic.uuid : '',
            pcbUuid: b.pcb ? b.pcb.uuid : ''
          }})),
          pcbInfo: targetPcb,
          livePcbSource,
          projectArchiveName: arch.name,
          projectArchiveB64: arch.b64,
          fallbackPads,
          schPages,
          drcRan,
          drcOk,
          drcDetail
        }};
        """
        )
        t_inv0 = time.perf_counter()
        sid, title, res, invoke_resolve_ms = self._invoke_session_fast(
            target_sid if explicit_sid else None,
            js,
            timeout=90,
        )
        invoke_ms = max(0.0, (time.perf_counter() - t_inv0) * 1000.0 - invoke_resolve_ms)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok"):
            err = val.get("error") or res
            raise RuntimeError(f"只读抓取活跃嘉立创EDA工程快照失败: {err}")

        t_unpack0 = time.perf_counter()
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
        proj_uuid = str(proj_info.get("uuid") or "")
        live_src = str(val.get("livePcbSource") or "")

        out_path = Path(output_dir)
        out_path.mkdir(parents=True, exist_ok=True)
        snapshot_file, has_libs, pcb_bytes = _materialize_pcb_snapshot_file(
            out_path,
            safe_slug,
            val.get("projectArchiveB64"),
            live_src,
            val.get("fallbackPads"),
            require_live_on_fallback=False,
        )
        pcb_snapshot_path = str(snapshot_file) if (has_libs or live_src.strip()) else ""

        sch_pages_meta: list[dict[str, Any]] = []
        sch_files_cache: list[tuple[int, str, bytes]] = []
        for idx_s, pg in enumerate(val.get("schPages") or []):
            if not isinstance(pg, dict):
                continue
            pg_name = str(pg.get("name") or f"P{idx_s + 1}")
            pg_slug = re.sub(r"[^\w\-.]+", "_", pg_name).strip("_") or f"P{idx_s + 1}"
            pg_src = str(pg.get("source") or "")
            pg_file = out_path / f"{safe_slug}_sch_{idx_s + 1}_{pg_slug}.esch2"
            if pg_src.strip():
                pg_bytes = (pg_src.rstrip("\n") + "\n").encode("utf-8")
                pg_file.write_bytes(pg_bytes)
                sch_files_cache.append((len(sch_pages_meta), pg_file.name, pg_bytes))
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
        unpack_ms = (time.perf_counter() - t_unpack0) * 1000.0

        drc_res: NativeDrcResult | None = None
        if pcb_uuid:
            drc_ran = bool(val.get("drcRan"))
            if drc_ran:
                drc_passed, by_cat, total_leaf = _derive_drc_passed(
                    val.get("drcDetail"),
                    explicit_drc_ok=val.get("drcOk"),
                )
            else:
                drc_passed, by_cat, total_leaf = False, {}, 0
            clearance_errs = by_cat.get("Clearance Error", 0)
            drc_res = NativeDrcResult(
                ran=drc_ran,
                passed=drc_ran and drc_passed,
                summary=(
                    f"totalErrors={total_leaf}, clearanceErrors={clearance_errs}, byCategory={by_cat}"
                    if drc_ran
                    else ("native DRC invocation failed" if run_drc else "skipped (run_drc=False)")
                ),
                clearance_error_count=clearance_errs,
                total_leaf_errors=total_leaf,
                by_category=by_cat,
            )

        total_ms = (time.perf_counter() - t_total0) * 1000.0
        result = ActiveProjectSnapshotResult(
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
            cache_hit=False,
            timing_breakdown_ms={
                "session_resolve_ms": round(pre_resolve_ms + invoke_resolve_ms, 2),
                "invoke_ms": round(invoke_ms, 2),
                "unpack_merge_ms": round(unpack_ms, 2),
                "total_ms": round(total_ms, 2),
            },
        )
        drc_failed_when_requested = bool(pcb_uuid and run_drc and (drc_res is None or not drc_res.ran))
        if not drc_failed_when_requested:
            _store_cached_project_snapshot(
                self,
                sid,
                bool(run_drc),
                project_uuid=proj_uuid,
                result=result,
                pcb_bytes=pcb_bytes if pcb_snapshot_path else None,
                sch_files=sch_files_cache,
            )
        return result
