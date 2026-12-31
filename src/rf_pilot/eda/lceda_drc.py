"""Native EasyEDA Pro headless repour, PCB DRC & Schematic ERC runner mixin.

Split out of `eda/lceda_cli.py`.
"""

from __future__ import annotations

import json
import tempfile
from pathlib import Path
from typing import Any

from .lceda_bridge import (
    NativeDrcResult,
    NativeErcResult,
    _derive_drc_passed,
    _summarize_erc_detail,
)


class _LcedaDrcMixin:
    """Mixin providing native EasyEDA Pro PCB DRC and Schematic ERC checks."""

    def run_native_drc(
        self,
        eprj3_file: str | Path,
        rf_net: str = "RF_ANT",
        headless: bool = True,
        rebuild_copper: bool = True,
        save_after_rebuild: bool = True,
        load_retries: int = 20,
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
            try {{ srcBeforeImport = (eda.sys_FileManager && eda.sys_FileManager.getDocumentSource) ? String(await eda.sys_FileManager.getDocumentSource() || '') : ''; }} catch (e) {{ srcBeforeImport = ''; }}
            if (linkedBoard) {{
              try {{ importedFromSch = Boolean(await eda.pcb_Document.importChanges(linkedBoard.schematic.uuid, true)); }} catch (e) {{ importedFromSch = Boolean(await eda.pcb_Document.importChanges(linkedBoard.schematic.uuid)); }}
              await new Promise(r => setTimeout(r, 400));
            }}
            compCountAfter = ((await eda.pcb_PrimitiveComponent.getAll()) || []).length;
            try {{ srcAfterImport = (eda.sys_FileManager && eda.sys_FileManager.getDocumentSource) ? String(await eda.sys_FileManager.getDocumentSource() || '') : ''; }} catch (e) {{ srcAfterImport = ''; }}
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
            let srcBeforeImport = '';
            let srcAfterImport = '';
            {sync_js}
            {repour_js}
            {save_js}
            const rfLines = await eda.pcb_PrimitiveLine.getAll({json.dumps(rf_net)});
            const gndVias = await eda.pcb_PrimitiveVia.getAll('GND');
            const drcDetail = await eda.pcb_Drc.check(true, false, true);
            const _drcLeaf = (det) => {{
              if (typeof det === 'boolean') return det ? 0 : 1;
              if (!Array.isArray(det)) return -1;
              let tot = 0;
              for (const c of det) {{
                if (!c || typeof c !== 'object') continue;
                for (const sub of (Array.isArray(c.list) ? c.list : [])) {{
                  tot += (sub && typeof sub === 'object' && Array.isArray(sub.list)) ? sub.list.length : 1;
                }}
              }}
              return tot;
            }};
            const drcOk = (typeof drcDetail === 'boolean') ? drcDetail : (_drcLeaf(drcDetail) === 0);
            return {{
              tabId,
              importedFromSch,
              compCountBefore,
              compCountAfter,
              srcBeforeImport,
              srcAfterImport,
              repourOk,
              savedOk,
              rfLineCount: Array.isArray(rfLines) ? rfLines.length : 0,
              rfWidthsMil: Array.isArray(rfLines) ? rfLines.map(l => l.getState_LineWidth()) : [],
              gndViaCount: Array.isArray(gndVias) ? gndVias.length : 0,
              drcOk: Boolean(drcOk),
              drcDetail: drcDetail
            }};
            """
            res = self.invoke(sid, js, timeout=90)
            val = res.get("value") or {}
            ok_exec = bool(res.get("ok"))
            drc_ok, by_cat, total_leaf = _derive_drc_passed(
                val.get("drcDetail"),
                explicit_drc_ok=val.get("drcOk"),
            )
            passed = ok_exec and drc_ok
            unrouted_errs = sum(
                int(v)
                for k, v in by_cat.items()
                if any(tok in k.lower() for tok in ("unrouted", "ratline", "飞线", "incomplete"))
            )
            if unrouted_errs > 0:
                passed = False
            comp_before = val.get("compCountBefore")
            comp_after = val.get("compCountAfter")
            src_before = str(val.pop("srcBeforeImport", "") or "")
            src_after = str(val.pop("srcAfterImport", "") or "")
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
                if src_before.strip() and src_after.strip():
                    from ..eprj3.parser import parse_epcb2
                    from ..engine.mutation_guard import snapshot_pad_nets, verify_pad_net_blast_radius

                    with tempfile.TemporaryDirectory(prefix="rf_pilot_sync_chk_") as td:
                        p_before = Path(td) / "before.epcb2"
                        p_after = Path(td) / "after.epcb2"
                        p_before.write_text(src_before, encoding="utf-8")
                        p_after.write_text(src_after, encoding="utf-8")
                        doc_b = parse_epcb2(p_before)
                        doc_a = parse_epcb2(p_after)
                        blast = verify_pad_net_blast_radius(
                            snapshot_pad_nets(doc_b),
                            snapshot_pad_nets(doc_a),
                            allow_new_designators=False,
                        )
                        fp_b = {
                            c.designator.strip().upper(): str(c.attrs.get("Footprint") or "")
                            for c in doc_b.components.values()
                            if c.designator
                        }
                        fp_a = {
                            c.designator.strip().upper(): str(c.attrs.get("Footprint") or "")
                            for c in doc_a.components.values()
                            if c.designator
                        }
                        changed_fps = sorted(d for d in (set(fp_b) & set(fp_a)) if fp_b[d] != fp_a[d])
                        changed_des = sorted(set(fp_b) ^ set(fp_a))
                        val["sync_pad_net_diff"] = blast
                        val["changed_footprints"] = changed_fps
                        val["changed_designators"] = changed_des
                        if not blast["passed"] or changed_fps or changed_des:
                            passed = False
                            sync_note += (
                                f" [SYNC PAD/FP DRIFT: padDrifts={blast['unauthorized_drift_count']}, "
                                f"changedFootprints={changed_fps[:8]}, changedDesignators={changed_des[:8]}]"
                            )
            if unrouted_errs > 0:
                sync_note += f" [UNROUTED NETS: {unrouted_errs}]"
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
        load_retries: int = 20,
    ) -> NativeErcResult:
        """Open project (.eprj3 / .epru / .epro2) in EasyEDA Pro and run official native Schematic ERC (`eda.sch_Drc.check`)."""
        import time

        sid = self.open_project(eprj3_file, headless=headless)
        try:
            pages: list[dict[str, Any]] = []
            probe: dict[str, Any] = {}
            for _try in range(load_retries):
                probe = self.invoke(
                    sid,
                    """
                    let pages = [];
                    let pcbs = [];
                    let boards = [];
                    try {
                      if (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo) {
                        pages = (await eda.dmt_Schematic.getAllSchematicPagesInfo()) || [];
                      }
                    } catch (e) { pages = []; }
                    try {
                      if (eda.dmt_Pcb && eda.dmt_Pcb.getAllPcbsInfo) {
                        pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
                      }
                    } catch (e) { pcbs = []; }
                    try {
                      if (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo) {
                        boards = (await eda.dmt_Board.getAllBoardsInfo()) || [];
                      }
                    } catch (e) { boards = []; }
                    const expectsSch = Array.isArray(boards) && boards.some(b => b && b.schematic && b.schematic.uuid);
                    return { pages, pcbCount: Array.isArray(pcbs) ? pcbs.length : 0, expectsSch };
                    """,
                    timeout=30,
                )
                pv = probe.get("value") or {}
                pages = pv.get("pages") or []
                if pages:
                    break
                if int(pv.get("pcbCount") or 0) > 0 and not bool(pv.get("expectsSch")) and _try >= 5:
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
            res = self.invoke(sid, js, timeout=75)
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
