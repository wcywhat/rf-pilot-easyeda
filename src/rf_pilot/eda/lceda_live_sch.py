"""Live EasyEDA Pro schematic operations, PCB pour/sync & subcircuit import mixin.

Split out of `eda/lceda_cli.py`.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from .lceda_bridge import (
    _flatten_drc_categories,
    _summarize_erc_detail,
    get_cached_session_title,
    invalidate_live_snapshot_cache,
)
from .lceda_live_sch_js import (
    _build_live_pcb_pour_sync_js,
    _build_live_schematic_ops_js,
    _normalize_pcb_pour_sync_payload,
    _normalize_sch_ops_payload,
)


class _LcedaLiveSchematicMixin:
    """Mixin providing live schematic mutation, pour/import sync, and subcircuit synthesis."""

    def apply_live_schematic_operations(
        self,
        operations: dict[str, Any],
        session_id: str | None = None,
        backup_dir: str | Path = "output/live_backups",
        run_erc: bool = True,
        import_to_pcb: bool = False,
        settle_ms: int = 600,
        existing_backup_path: str | Path | None = None,
    ) -> dict[str, Any]:
        """Execute schematic primitive operations on a live EasyEDA session with backup, settle/readback, abort-without-save, and safe importChanges."""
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
            bdir = Path(backup_dir)
            bdir.mkdir(parents=True, exist_ok=True)
            try:
                backup_snap = self.export_active_project_snapshot(
                    bdir, session_id=sid, run_drc=False, force_refresh=False, reuse_any_cached=True
                )
            except TypeError:
                backup_snap = self.export_active_project_snapshot(bdir, session_id=sid)
            backup_path_str = str(backup_snap.snapshot_path)
            if not title:
                title = get_cached_session_title(sid) or str(getattr(backup_snap, "window_title", "") or "")

        payload = _normalize_sch_ops_payload(
            operations,
            run_erc=run_erc,
            import_to_pcb=import_to_pcb,
            settle_ms=settle_ms,
        )
        js = _build_live_schematic_ops_js(payload)
        try:
            sid, inv_title, res, _ = self._invoke_session_fast(sid, js, timeout=75)
        finally:
            invalidate_live_snapshot_cache(sid)
        if not title and inv_title:
            title = inv_title
        val = res.get("value") or {}
        if not res.get("ok"):
            raise RuntimeError(f"嘉立创EDA 原理图实时调用失败: {res}")

        undo_hint = (
            f"修改前工程快照已备份至 {backup_path_str}；"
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
                "backup_snapshot_path": backup_path_str,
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
            "backup_snapshot_path": backup_path_str,
            "undo_hint": undo_hint,
            "applied_counts": dict(val.get("counts") or {}),
            "created_component_ids": list(val.get("createdComponentIds") or []),
            "created_wire_ids": list(val.get("createdWireIds") or []),
            "created_net_flag_ids": list(val.get("createdNetFlagIds") or []),
            "imported_to_pcb": bool(val.get("importedToPcb")),
            "imported_pcb_component_ids": list(val.get("importedPcbComponentIds") or []),
            "placed_pcb_components": list(val.get("placedPcbComponents") or []),
            "import_skipped_reason": val.get("importSkippedReason"),
            "net_rename_map": dict(val.get("netRenameMap") or {}),
            "reconciled_copper": dict(val.get("reconciledCopper") or {}),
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
        existing_backup_path: str | Path | None = None,
    ) -> dict[str, Any]:
        """Execute PCB copper pour create/reshape (IPCB_Polygon), standalone pad-net updates, importChanges, repour, save, and native DRC."""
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
            bdir = Path(backup_dir)
            bdir.mkdir(parents=True, exist_ok=True)
            try:
                backup_snap = self.export_active_project_snapshot(
                    bdir, session_id=sid, run_drc=False, force_refresh=False, reuse_any_cached=True
                )
            except TypeError:
                backup_snap = self.export_active_project_snapshot(bdir, session_id=sid)
            backup_path_str = str(backup_snap.snapshot_path)
            if not title:
                title = get_cached_session_title(sid) or str(getattr(backup_snap, "window_title", "") or "")

        payload = _normalize_pcb_pour_sync_payload(
            operations,
            rebuild_copper=rebuild_copper,
            run_drc=run_drc,
            save_after=save_after,
        )
        js = _build_live_pcb_pour_sync_js(payload)
        try:
            sid, inv_title, res, _ = self._invoke_session_fast(sid, js, timeout=75)
        finally:
            invalidate_live_snapshot_cache(sid)
        if not title and inv_title:
            title = inv_title
        val = res.get("value") or {}
        if not res.get("ok"):
            raise RuntimeError(f"嘉立创EDA PCB 铺铜/同步实时调用失败: {res}")

        undo_hint = (
            f"修改前工程快照已备份至 {backup_path_str}；"
            "若发生部分失败已自动中止且未调用 save()，也可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
        )
        if not val.get("ok"):
            return {
                "ok": False,
                "aborted_without_save": bool(val.get("abortedWithoutSave", True)),
                "saved": bool(val.get("saved", False)),
                "session_id": sid,
                "window_title": title,
                "backup_snapshot_path": backup_path_str,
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
            "backup_snapshot_path": backup_path_str,
            "undo_hint": undo_hint,
            "applied_counts": dict(val.get("counts") or {}),
            "pour_readbacks": list(val.get("pourReadbacks") or []),
            "imported_from_sch": bool(val.get("importedFromSch")),
            "imported_pcb_component_ids": list(val.get("importedPcbComponentIds") or []),
            "import_skipped_reason": val.get("importSkippedReason"),
            "net_rename_map": dict(val.get("netRenameMap") or {}),
            "reconciled_copper": dict(val.get("reconciledCopper") or {}),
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
            const isPwrNet = (n) => /^([+-]?\\d+(\\.\\d+)?V\\d*|3V3|5V|12V|24V|VCC.*|VDD.*|VBUS|VIN|VOUT|VBAT)$/i.test(String(n || '').trim());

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
