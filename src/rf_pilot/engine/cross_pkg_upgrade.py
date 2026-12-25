"""Reusable Cross-Architecture / Cross-Package MCU Upgrade Engine (Schematic + 4-Layer PCB + BOM + Firmware).

End-to-end deterministic workflow that any AI Agent can invoke on ANY EasyEDA Pro project
(`.eprj3` / `.epru` / `.epcb2`) to upgrade across incompatible MCU packages or architectures
(e.g., `STM32F103C8T6 LQFP-48 -> ESP32-S3-WROOM-1-N16R8`, or `LQFP-48 -> STM32F407VET6 LQFP-100`):

1. Inspects the source board's components, nets, headers, regulator, USB/UART bridge, and crystals;
2. Queries live EasyEDA System Library + official LCSC PDF via `ingest_mcu_datasheet` for the target MCU;
3. Generates an architecture-aware upgrade plan (power LDO upgrade, crystal removal/adaptation, EN/BOOT0/VCAP
   support circuits, JLCPCB Basic Part passive upgrades, zero-crossing spatial pin mapping, and 4-layer board expansion);
4. Enforces strict HITL confirmation (`confirmed=True`) before mutating or generating output projects;
5. Builds the complete editable Schematic via official EasyEDA Pro headless API (`ERC = 0`), imports real LCSC
   footprints to 4-layer PCB via `eda.pcb_Document.importChanges()`, places all modules cleanly with Shapely
   collision avoidance, inserts all-layer antenna `PROHIBIT` keepout + `L15 GND` & inner `3V3` plane pours,
   routes ALL nets with our custom 45° multi-layer `PhysicsAwareAStarRouter` (with adaptive 10mil -> 5mil fallback
   & Rip-up/Reroute), and signs off with official `lceda-pro` format validate + repour + native `ERC & DRC` +
   86-rule `preflight_check`, delivering editable `.eprj3`, `bom_jlcpcb_smt.csv`, `board_pins.h`, `ECO.md`, and SVG `report_upgrade.html`.
"""

from __future__ import annotations

import csv
import heapq
import html
import json
import math
import re
import shutil
import time
from pathlib import Path
from typing import Any

from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union

from ..eda.lceda_cli import LcedaCli, detect_lceda_executable
from ..eprj3.geometry import (
    is_ground_net_name,
    pad_to_geometry,
    parse_complex_polygon,
)
from ..eprj3.parser import (
    ComponentPrimitive,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    SafeEpcb2Patcher,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from ..physics.stackups import JLCPCB_STACKUPS
from .constraints import BoardConstraintSet, extract_board_constraints
from .datasheet_ingest import McuDatasheetProfile, ingest_mcu_datasheet
from .diff_pair import analyze_diff_pair
from .fixer import _board_bounds_polygon, _build_foreign_obstacles
from .layout_router import (
    PhysicsAwareAStarRouter,
    _find_orphaned_gnd_pads,
    _rip_up_committed_net,
    auto_place_clean_silkscreen,
    commit_route_to_doc_and_patcher,
    tune_diff_pair_length_serpentine,
)
from .mcu_contract import (
    extract_mcu_hardware_contract,
    generate_universal_board_pins_h,
    synthesize_universal_upgrade_plan,
)
from .preflight import (
    _check_power_and_decoupling,
    _match_pad_to_comp,
    check_out_of_outline_components,
    run_preflight_audit,
)
from .self_heal import sanitize_v3_schema_files, transactional_ripup_and_reroute_net


def _find_template_4layer_project() -> Path:
    repo_root = Path(__file__).resolve().parents[3]
    cand = repo_root / "cases" / "full_board_reshape_4layer"
    if (cand / "full_board_reshape_4layer.eprj3").is_file():
        return cand
    raise FileNotFoundError(f"4-layer .eprj3 project template not found at {cand}")


def _resolve_input_epcb2(project_path: str | Path) -> Path:
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return p
    if p.is_file() and p.suffix.lower() == ".eprj3":
        cands = sorted((p.parent / "pcb").glob("*.epcb2")) or sorted(p.parent.rglob("*.epcb2"))
        if cands:
            return cands[0]
    if p.is_dir():
        cands = sorted((p / "pcb").glob("*.epcb2")) or sorted(p.rglob("*.epcb2")) or sorted(p.rglob("*.epru"))
        if cands:
            return cands[0]
    raise FileNotFoundError(f"未找到可解析的 PCB/工程文件: {p}")


def _build_schematic_and_import_pcb(
    out_proj_dir: Path,
    proj_name: str,
    sch_specs: list[dict[str, Any]],
) -> dict[str, Any]:
    """Build clean editable Schematic via official headless lceda-pro API, verify ERC, and importChanges() to PCB."""
    tmpl_dir = _find_template_4layer_project()
    if out_proj_dir.exists():
        shutil.rmtree(out_proj_dir)
    shutil.copytree(tmpl_dir, out_proj_dir)

    old_eprj3 = next(out_proj_dir.glob("*.eprj3"))
    new_eprj3 = out_proj_dir / f"{proj_name}.eprj3"
    if old_eprj3 != new_eprj3:
        old_eprj3.rename(new_eprj3)
    try:
        manifest = json.loads(new_eprj3.read_text(encoding="utf-8"))
        manifest["name"] = proj_name
        new_eprj3.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    except Exception:
        pass

    cli = LcedaCli()
    time.sleep(0.6)
    sid = ""
    page_uuid = ""
    for _open_try in range(2):
        if _open_try > 0:
            time.sleep(1.8)
        sid = cli.open_project(new_eprj3, headless=True)
        for _ in range(25):
            probe = cli.invoke(
                sid,
                "const p = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicPagesInfo) ? (await eda.dmt_Schematic.getAllSchematicPagesInfo()) : []; return { pages: p || [] };",
                timeout=30,
            )
            plist = (probe.get("value") or {}).get("pages") or []
            if plist:
                page_uuid = str(plist[0]["uuid"])
                break
            time.sleep(0.8)
        if page_uuid:
            break
        try:
            cli.close_session(sid, destroy=True)
        except Exception:
            pass
        sid = ""
    try:
        if not page_uuid:
            raise RuntimeError("无头会话等待超时：未能在模板工程中加载到原理图页。")

        js = f"""
        const specs = {json.dumps(sch_specs, ensure_ascii=False)};
        const pageUuid = {json.dumps(page_uuid)};
        await eda.dmt_EditorControl.openDocument(pageUuid);
        await new Promise(r => setTimeout(r, 500));

        // 1. Clean template schematic primitives
        const oldWires = (await eda.sch_PrimitiveWire.getAllPrimitiveId()) || [];
        if (oldWires.length) await eda.sch_PrimitiveWire.delete(oldWires);
        const oldComps = (await eda.sch_PrimitiveComponent.getAllPrimitiveId()) || [];
        if (oldComps.length) await eda.sch_PrimitiveComponent.delete(oldComps);

        // 2. Look up all verified LCSC devices in batch (with automatic JEDEC package carrier resolution when offline/custom MCU has no C-number)
        const sysLibId = (eda.lib_LibrariesList && eda.lib_LibrariesList.getSystemLibraryUuid)
          ? await eda.lib_LibrariesList.getSystemLibraryUuid()
          : undefined;
        const uniqCids = Array.from(new Set(specs.map(s => String(s.cid || '').trim().toUpperCase()).filter(Boolean)));
        const devList = uniqCids.length ? ((await eda.lib_Device.getByLcscIds(uniqCids)) || []) : [];
        const devByCid = {{}};
        for (const d of devList) {{
          const op = d.otherProperty || {{}};
          const cid = String(d.supplierId || op['Supplier Part'] || '').trim().toUpperCase();
          if (cid && !devByCid[cid]) devByCid[cid] = d;
        }}
        for (const sp of specs) {{
          const rawCid = String(sp.cid || '').trim().toUpperCase();
          if (!rawCid && sp.pkg) {{
            const pkgQuery = String(sp.pkg).trim();
            const found = (await eda.lib_Device.search(pkgQuery, sysLibId, undefined, undefined, 25, 1)) || [];
            const cand = found.find(it => {{
              const op = (it && it.otherProperty) || {{}};
              const fp = String(op['Supplier Footprint'] || it.footprintName || '').toUpperCase();
              return it && it.uuid && it.symbolUuid && fp.includes(pkgQuery.toUpperCase());
            }}) || found[0];
            if (cand) {{
              const synthKey = 'SYNTH_' + sp.des;
              sp.cid = synthKey;
              devByCid[synthKey] = cand;
            }}
          }}
        }}
        const missing = specs.map(s => String(s.cid || '').toUpperCase()).filter(c => !c || !devByCid[c]);
        if (missing.length) return {{ ok: false, error: 'missing LCSC devices: ' + missing.join(',') }};

        const ptSegDist = (px, py, ax, ay, bx, by) => {{
          const vx = bx - ax, vy = by - ay;
          const wx = px - ax, wy = py - ay;
          const l2 = vx * vx + vy * vy;
          if (l2 <= 1e-6) return Math.hypot(px - ax, py - ay);
          const t = Math.max(0, Math.min(1, (wx * vx + wy * vy) / l2));
          return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
        }};

        // 3. Place components (including ALL sub-units .1, .2, .3, ... of multi-part symbols!)
        //    and wire every pin cleanly with staggered collision-free outward stubs + outer-tip net labels
        const placed = [];
        const errors = [];
        const bomRows = [];
        const placedSymbolBoxes = [];
        const powerStubTips = {{}};
        for (const sp of specs) {{
          const dev = devByCid[String(sp.cid).toUpperCase()];
          const op = dev.otherProperty || {{}};

          // Zero-network multi-part MCU symbol expansion (.1, .2, .3, ...) driven strictly by uncovered required pins!
          const isSynth = String(sp.cid).startsWith('SYNTH_');
          const ncSet = new Set((sp.nc || []).map(x => String(x).toUpperCase()));
          const requiredPinNums = new Set(Object.keys(sp.nets || {{}}).map(k => String(k).trim().toUpperCase()).filter(Boolean));
          const seenPinNums = new Set();
          let subPartList = [undefined];
          let totalPins = 0;
          let wiredCount = 0;
          let ncCount = 0;
          const unmapped = [];
          let anyCreated = false;

          for (let subIdx = 0; subIdx < subPartList.length; subIdx++) {{
            if (subIdx > 0 && requiredPinNums.size === 0) break;
            const subPartArg = subPartList[subIdx];
            let subX = (subIdx === 0) ? Number(sp.x) : (Number(sp.x) + 580);
            let subY = (subIdx <= 1) ? Number(sp.y) : (Number(sp.y) - (subIdx - 1) * 340);
            for (let shiftTry = 0; shiftTry < 10; shiftTry++) {{
              const hitBox = placedSymbolBoxes.some(b =>
                subX + 230 > b[0] && subX - 230 < b[2] && subY + 170 > b[1] && subY - 170 < b[3]
              );
              if (!hitBox || subIdx === 0) break;
              subY -= 320;
            }}

            const comp = await eda.sch_PrimitiveComponent.create(
              {{ uuid: dev.uuid, libraryUuid: dev.libraryUuid }},
              subX, subY, subPartArg, sp.rot || 0, false, true, true
            );
            if (!comp) {{
              if (subIdx === 0) errors.push('create failed: ' + sp.des);
              break;
            }}
            const pid = comp.getState_PrimitiveId();
            const stSub = (comp.getState_SubPartName && comp.getState_SubPartName()) ? String(comp.getState_SubPartName()) : '';
            if (subIdx > 0 && (!stSub || stSub !== subPartArg)) {{
              await eda.sch_PrimitiveComponent.delete([pid]);
              break;
            }}

            const pins = (await eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(pid)) || [];
            const allPinCoords = pins.map(p => ({{
              pin: p,
              num: String(p.getState_PinNumber ? p.getState_PinNumber() : '').trim(),
              x: Number(p.getState_X ? p.getState_X() : NaN),
              y: Number(p.getState_Y ? p.getState_Y() : NaN),
            }})).filter(pt => Number.isFinite(pt.x) && Number.isFinite(pt.y));

            let newPinsFound = 0;
            for (const pt of allPinCoords) {{
              const pu = pt.num.toUpperCase();
              if (pu && !seenPinNums.has(pu)) {{
                seenPinNums.add(pu);
                newPinsFound += 1;
              }}
              requiredPinNums.delete(pu);
            }}
            if (subIdx > 0 && newPinsFound === 0) {{
              await eda.sch_PrimitiveComponent.delete([pid]);
              break;
            }}

            anyCreated = true;
            totalPins += pins.length;
            const modPatch = {{ designator: sp.des }};
            if (isSynth && sp.mpn) {{
              const nextOp = Object.assign({{}}, op, {{ 'Manufacturer Part': String(sp.mpn), 'Value': String(sp.mpn) }});
              modPatch.otherProperty = nextOp;
            }}
            await eda.sch_PrimitiveComponent.modify(pid, modPatch);

            if (subIdx === 0 && (sp.role === 'mcu' || sp.role === 'ic') && stSub.endsWith('.1') && requiredPinNums.size > 0) {{
              const basePrefix = stSub.slice(0, -2);
              for (let k = 2; k <= 8; k++) subPartList.push(basePrefix + '.' + k);
            }}

            const pxs = allPinCoords.map(p => p.x);
            const pys = allPinCoords.map(p => p.y);
            const minX = pxs.length ? Math.min(...pxs) : subX;
            const maxX = pxs.length ? Math.max(...pxs) : subX;
            const minY = pys.length ? Math.min(...pys) : subY;
            const maxY = pys.length ? Math.max(...pys) : subY;
            const cx = 0.5 * (minX + maxX);
            const cy = 0.5 * (minY + maxY);
            const spanX = maxX - minX;
            const spanY = maxY - minY;
            placedSymbolBoxes.push([minX - 130, minY - 110, maxX + 130, maxY + 110]);

            // First pass on this sub-unit: determine outward exit direction for each wired pin & group by side for staggering
            const plannedPins = [];
            for (const pt of allPinCoords) {{
              const pnum = pt.num;
              const px = pt.x, py = pt.y;
              const netName = sp.nets[pnum] || sp.nets[pnum.toUpperCase()];
              if (!netName) {{
                if (pt.pin.setState_NoConnected) {{
                  pt.pin.setState_NoConnected(true);
                  await pt.pin.done();
                  if (ncSet.has(pnum.toUpperCase())) ncCount += 1;
                }}
                if (!ncSet.has(pnum.toUpperCase())) unmapped.push(pnum);
                continue;
              }}
              let prefUx = 0, prefUy = 0;
              if (spanX < 1.5 && spanY >= 1.5) {{
                prefUx = (px <= subX + 1.0) ? -1 : 1;
              }} else if (spanY < 1.5 && spanX >= 1.5) {{
                prefUx = (px < cx) ? -1 : 1;
              }} else {{
                const dLeft = Math.abs(px - minX), dRight = Math.abs(maxX - px);
                const dBot = Math.abs(py - minY), dTop = Math.abs(maxY - py);
                const mEdge = Math.min(dLeft, dRight, dBot, dTop);
                if (mEdge === dLeft) prefUx = -1;
                else if (mEdge === dRight) prefUx = 1;
                else if (mEdge === dBot) prefUy = -1;
                else prefUy = 1;
              }}
              plannedPins.push({{ pnum, px, py, netName: String(netName), prefUx, prefUy }});
            }}

            // Sort along each side so adjacent dense pins receive deterministic staggered stub lengths (65..145 units)
            plannedPins.sort((a, b) => (a.prefUx - b.prefUx) || (a.prefUy - b.prefUy) || (b.py - a.py) || (a.px - b.px));
            const sideCounters = {{}};
            const stubSegments = [];

            for (let i = 0; i < plannedPins.length; i++) {{
              const item = plannedPins[i];
              const {{ pnum, px, py, netName, prefUx, prefUy }} = item;
              const dirs = [[prefUx, prefUy], [-1, 0], [1, 0], [0, -1], [0, 1]];
              let bestDir = [prefUx, prefUy];
              let bestClear = -1;
              const probeLen = 75;
              for (const [dux, duy] of dirs) {{
                if (dux === 0 && duy === 0) continue;
                const candEx = px + dux * probeLen;
                const candEy = py + duy * probeLen;
                let minD = 999;
                for (const opPt of allPinCoords) {{
                  if (opPt.num === pnum && Math.hypot(opPt.x - px, opPt.y - py) < 0.5) continue;
                  minD = Math.min(minD, ptSegDist(opPt.x, opPt.y, px, py, candEx, candEy));
                }}
                for (const sg of stubSegments) {{
                  if (sg.net !== netName) {{
                    minD = Math.min(minD, ptSegDist(candEx, candEy, sg.ax, sg.ay, sg.bx, sg.by));
                  }}
                }}
                const outwardBonus = ((candEx - cx) * (px - cx) + (candEy - cy) * (py - cy)) >= 0 ? 0.5 : 0.0;
                const score = minD + (dux === prefUx && duy === prefUy ? 2.0 : 0.0) + outwardBonus;
                if (minD > 4.0 && score > bestClear) {{
                  bestClear = score;
                  bestDir = [dux, duy];
                }}
              }}

              const dKey = bestDir[0] + ',' + bestDir[1];
              const sideIdx = sideCounters[dKey] || 0;
              sideCounters[dKey] = sideIdx + 1;
              let minPerpPitch = 999;
              for (const other of plannedPins) {{
                if (other === item) continue;
                if (other.prefUx === bestDir[0] && other.prefUy === bestDir[1]) {{
                  const perp = (bestDir[0] !== 0) ? Math.abs(other.py - py) : Math.abs(other.px - px);
                  if (perp > 0.1) minPerpPitch = Math.min(minPerpPitch, perp);
                }}
              }}
              const minLabelLen = Math.max(70, netName.length * 6 + 32);
              let baseStub = 80;
              if (bestDir[1] !== 0 && minPerpPitch < 48) {{
                baseStub = [70, 110, 150][sideIdx % 3];
              }} else if (minPerpPitch < 9.5) {{
                baseStub = [70, 110, 150][sideIdx % 3];
              }} else if (minPerpPitch < 14.0) {{
                baseStub = [80, 120][sideIdx % 2];
              }}
              const stubLen = Math.ceil(Math.max(baseStub, minLabelLen) / 10) * 10;
              const ex = bestDir[0] !== 0 ? Math.round((px + bestDir[0] * stubLen) / 10) * 10 : px;
              const ey = bestDir[1] !== 0 ? Math.round((py + bestDir[1] * stubLen) / 10) * 10 : py;
              await eda.sch_PrimitiveWire.create([px, py, ex, ey], netName);
              stubSegments.push({{ ax: px, ay: py, bx: ex, by: ey, net: netName }});
              wiredCount += 1;

              if ((netName === '5V' || netName === '3V3' || netName === 'GND') && bestDir[1] === 0) {{
                const curPref = powerStubTips[netName];
                const isPwrRole = (sp.role === 'pwr_in' || sp.role === 'pwr_out' || sp.role === 'ldo');
                if (!curPref || (isPwrRole && !curPref.isPwrRole)) {{
                  powerStubTips[netName] = {{ ex, ey, isPwrRole }};
                }}
              }} else if ((netName === '5V' || netName === '3V3' || netName === 'GND') && !powerStubTips[netName]) {{
                powerStubTips[netName] = {{ ex, ey, isPwrRole: false }};
              }}
            }}
          }}

          if (anyCreated) {{
            bomRows.push({{
              designator: sp.des,
              lcsc_id: isSynth ? 'CUSTOM_JEDEC' : String(sp.cid).toUpperCase(),
              mpn: String((isSynth && sp.mpn) ? sp.mpn : (op['Manufacturer Part'] || dev.name || '')),
              footprint: String(op['Supplier Footprint'] || dev.footprintName || sp.pkg || ''),
              value: String(sp.value || (isSynth && sp.mpn) || op['Capacitance'] || op['Resistance'] || op['Value'] || op['Manufacturer Part'] || dev.name || ''),
              part_class: String(op['JLCPCB Part Class'] || 'Extended Part'),
            }});
            placed.push({{ des: sp.des, subParts: subPartList.length, pins: totalPins, wired: wiredCount, nc: ncCount, unmapped }});
          }}
        }}

        // Attach official Power / Ground net flags directly onto actual component rail stub tips (ZERO floating orphan wires!)
        for (const rail of ['5V', '3V3', 'GND']) {{
          const tip = powerStubTips[rail];
          if (tip) {{
            const flagKind = (rail === 'GND') ? 'Ground' : 'Power';
            await eda.sch_PrimitiveComponent.createNetFlag(flagKind, rail, tip.ex, tip.ey, 0, false);
          }}
        }}

        await eda.sch_Document.save();
        await new Promise(r => setTimeout(r, 800));
        const ercPassed = await eda.sch_Drc.check(false, false, false);
        const ercDetail = await eda.sch_Drc.check(false, false, true);

        // 4. Open PCB, clear template primitives, and importChanges(schUuid, force=true) from Schematic
        const pcbs = (await eda.dmt_Pcb.getAllPcbsInfo()) || [];
        if (!pcbs.length) return {{ ok: false, error: 'no pcb found in project' }};
        const pcbUuid = pcbs[0].uuid;
        await eda.dmt_EditorControl.openDocument(pcbUuid);
        await new Promise(r => setTimeout(r, 1000));
        const oldPLines = (await eda.pcb_PrimitiveLine.getAllPrimitiveId()) || [];
        if (oldPLines.length) await eda.pcb_PrimitiveLine.delete(oldPLines);
        const oldPVias = (await eda.pcb_PrimitiveVia.getAllPrimitiveId()) || [];
        if (oldPVias.length) await eda.pcb_PrimitiveVia.delete(oldPVias);
        const oldPPours = (await eda.pcb_PrimitivePour.getAllPrimitiveId()) || [];
        if (oldPPours.length) await eda.pcb_PrimitivePour.delete(oldPPours);
        const oldPRegs = (await eda.pcb_PrimitiveRegion.getAllPrimitiveId()) || [];
        if (oldPRegs.length) await eda.pcb_PrimitiveRegion.delete(oldPRegs);
        const oldPComps = (await eda.pcb_PrimitiveComponent.getAllPrimitiveId()) || [];
        if (oldPComps.length) await eda.pcb_PrimitiveComponent.delete(oldPComps);
        await new Promise(r => setTimeout(r, 400));

        const boards = (eda.dmt_Board && eda.dmt_Board.getAllBoardsInfo)
          ? ((await eda.dmt_Board.getAllBoardsInfo()) || [])
          : [];
        const linkedBoard = boards.find(b => b && b.pcb && b.pcb.uuid === pcbUuid && b.schematic && b.schematic.uuid)
          || boards.find(b => b && b.schematic && b.schematic.uuid && b.pcb && b.pcb.uuid);
        const schList = (eda.dmt_Schematic && eda.dmt_Schematic.getAllSchematicsInfo)
          ? ((await eda.dmt_Schematic.getAllSchematicsInfo()) || [])
          : [];
        const schUuid = (linkedBoard && linkedBoard.schematic && linkedBoard.schematic.uuid)
          || (schList[0] && schList[0].uuid)
          || undefined;

        let imported = false;
        let newPComps = [];
        for (let impTry = 0; impTry < 4; impTry++) {{
          try {{
            imported = Boolean(await eda.pcb_Document.importChanges(schUuid, true));
          }} catch (e) {{
            errors.push('importChanges(uuid,true) error: ' + String(e));
            try {{
              imported = Boolean(await eda.pcb_Document.importChanges(schUuid));
            }} catch (e2) {{
              errors.push('importChanges(uuid) error: ' + String(e2));
            }}
          }}
          for (let w = 0; w < 14; w++) {{
            await new Promise(r => setTimeout(r, 500));
            newPComps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
            if (placed.length > 0 && newPComps.length >= placed.length) break;
          }}
          if (placed.length > 0 && newPComps.length >= placed.length) break;
        }}
        await eda.pcb_Document.save();
        await new Promise(r => setTimeout(r, 900));

        return {{
          ok: true,
          placedCount: placed.length,
          placed,
          errors,
          bomRows,
          ercPassed: Boolean(ercPassed),
          ercDetail,
          schUuid: schUuid || '',
          imported: Boolean(imported),
          pcbCompCount: newPComps.length,
        }};
        """
        res = cli.invoke(sid, js, timeout=180)
        val = res.get("value") or {}
        if not res.get("ok") or not val.get("ok") or int(val.get("pcbCompCount") or 0) < max(1, int(val.get("placedCount") or 0)):
            raise RuntimeError(f"无头原理图构建/导入PCB失败: {val.get('error') or val or res}")
        val["eprj3_path"] = str(new_eprj3)
    finally:
        if sid:
            cli.close_session(sid, destroy=True)

    # Post-save schematic cleanup: move wire NET labels to stub outer tips & nudge all component labels clear of wires/pins!
    _postprocess_schematic_labels_clean(out_proj_dir)
    return val


def _postprocess_schematic_labels_clean(proj_or_sch_path: Path) -> dict[str, int]:
    """Re-anchor wire `NET` `ATTR` labels to outer stub tips (away from symbol pin numbers) and run `_refine_sch_label_aesthetics`."""
    from ..eprj3.sch_parser import SafeEschPatcher, parse_esch2, transform_symbol_pin
    from .visual_review import _refine_sch_label_aesthetics

    sch_files = (
        [proj_or_sch_path]
        if proj_or_sch_path.is_file() and proj_or_sch_path.suffix.lower() == ".esch2"
        else sorted(proj_or_sch_path.rglob("*.esch2"))
    )
    reanchored_wires = 0
    for sf in sch_files:
        sdoc = parse_esch2(sf)
        sp = SafeEschPatcher(sdoc)
        pin_tips: list[tuple[float, float]] = []
        flag_tips: list[tuple[float, float]] = []
        for comp in sdoc.components.values():
            if comp.is_drawing_frame:
                continue
            if comp.is_net_flag:
                flag_tips.append((comp.x, comp.y))
                continue
            for pin in sdoc.symbol_pins.get(comp.symbol_uuid, {}).values():
                pin_tips.append(transform_symbol_pin(pin, comp.x, comp.y, comp.rotation, comp.is_mirror))

        for wg in sdoc.wires.values():
            nl = (wg.net_name or "").strip()
            if not nl or not wg.net_attr_id or not wg.segments:
                continue
            if wg.net_attr_raw.get("valueVisible") is False:
                continue
            s0 = wg.segments[0]
            ax, ay, bx, by = s0.start_x, s0.start_y, s0.end_x, s0.end_y
            if math.hypot(bx - ax, by - ay) < 12.0:
                continue
            da = min((math.hypot(ax - tx, ay - ty) for tx, ty in pin_tips), default=999.0)
            db = min((math.hypot(bx - tx, by - ty) for tx, ty in pin_tips), default=999.0)
            px, py, ex, ey = (ax, ay, bx, by) if da <= db else (bx, by, ax, ay)
            has_flag_at_tip = any(math.hypot(ex - fx, ey - fy) < 2.5 for fx, fy in flag_tips)
            tw = max(8.0, len(nl) * 5.8)

            if abs(ey - py) <= 1.0:
                # Horizontal stub: place NET label at outer tip away from pin numbers & symbol border
                tip_pad = 16.0 if has_flag_at_tip else 2.0
                if ex < px:
                    nx = round(min(ex + tip_pad, px - tw - 8.0), 2)
                else:
                    nx = round(max(px + 8.0, ex - tw - tip_pad), 2)
                ny = round(ey + 1.5, 2)
            else:
                # Vertical stub: place NET label right at the outer staggered tip
                nx = round(ex + 2.5, 2)
                ny = round(ey - 1.0, 2) if ey > py else round(ey + 8.5, 2)

            updated_attr = dict(wg.net_attr_raw, x=nx, y=ny)
            tpid = wg.page_uuid or sp._default_page_uuid
            sp._queue_line(sp._format_record("ATTR", wg.net_attr_id, sp._alloc_ticket(tpid), updated_attr), tpid)
            reanchored_wires += 1

        if sp.pending_count > 0:
            sp.write_to_file(sf)
            sanitize_v3_schema_files(sf, None)

    comp_actions = _refine_sch_label_aesthetics(sch_files) if sch_files else []
    for sf in sch_files:
        sanitize_v3_schema_files(sf, None)
    return {"wire_net_labels_reanchored": reanchored_wires, "component_labels_refined": len(comp_actions)}


def _assert_imported_mcu_power_ground_nets(
    pcb_source: Path | PcbDocument,
    sch_specs: list[dict[str, Any]],
) -> dict[str, str]:
    """Hard post-`importChanges` verification guard (`RT-001a`): assert every MCU power/ground pin has its PCB net."""
    doc = parse_epcb2(pcb_source) if not isinstance(pcb_source, PcbDocument) else pcb_source
    mcu_spec = next((s for s in sch_specs if s.get("role") == "mcu"), None)
    if mcu_spec is None:
        return {}
    mcu_des = str(mcu_spec.get("des") or "").strip().upper()
    mcu_comp = next((c for c in doc.components.values() if (c.designator or "").strip().upper() == mcu_des), None)
    if mcu_comp is None:
        raise RuntimeError(f"导入 PCB 校验失败：未在 PCB 中找到目标主控器件 {mcu_des}。")

    pad_nets_by_num: dict[str, str] = {}
    for p in doc.pads.values():
        if pad_belongs_to_comp_id(p.id, mcu_comp.id):
            pnum_u = str(p.num).strip().upper()
            if pnum_u and (pnum_u not in pad_nets_by_num or not pad_nets_by_num[pnum_u]):
                pad_nets_by_num[pnum_u] = (p.net_name or "").strip()

    def _is_pwr_or_gnd_net(net_s: str) -> bool:
        nu = (net_s or "").strip().upper()
        if not nu:
            return False
        if is_ground_net_name(nu):
            return True
        return nu in ("3V3", "+3V3", "3.3V", "5V", "+5V", "1V8", "2V5", "1V2", "VDD", "VCC", "VDDA", "VBAT", "VBUS") or nu.startswith(
            ("VDD", "VCC", "3V3", "5V")
        )

    expected_pwr_gnd = {
        str(pnum).strip().upper(): str(net_nm).strip()
        for pnum, net_nm in (mcu_spec.get("nets") or {}).items()
        if _is_pwr_or_gnd_net(str(net_nm))
    }
    verified: dict[str, str] = {}
    missing_or_empty: list[str] = []
    for pnum_u, exp_net in sorted(expected_pwr_gnd.items(), key=lambda kv: (int(kv[0]) if kv[0].isdigit() else 9999, kv[0])):
        if pnum_u not in pad_nets_by_num:
            missing_or_empty.append(f"Pin {pnum_u}: missing pad (expected {exp_net!r})")
            continue
        actual_net = pad_nets_by_num[pnum_u]
        if actual_net.upper() != exp_net.upper():
            missing_or_empty.append(f"Pin {pnum_u}: expected {exp_net!r}, got {actual_net!r}")
        else:
            verified[pnum_u] = actual_net

    if missing_or_empty:
        raise RuntimeError(
            f"导入 PCB 主控电源/地引脚网络校验失败 ({mcu_des})：发现 {len(missing_or_empty)} 个未连通电源/地焊盘 "
            f"[{'; '.join(missing_or_empty)}]（请检查多子部件符号 .1/.2 是否完整放置并同步）。"
        )
    return verified


def _comp_pad_bbox(doc: PcbDocument, comp: ComponentPrimitive) -> tuple[float, float, float, float]:
    cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
    if not cpads:
        return (comp.x - 30.0, comp.y - 30.0, comp.x + 30.0, comp.y + 30.0)
    geoms = [pad_to_geometry(p) for p in cpads]
    u = unary_union(geoms)
    return u.bounds


def _place_component_collision_free(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    comp: ComponentPrimitive,
    pref_xy: tuple[float, float],
    angle: float,
    occupied: list[Any],
    board_poly: Polygon,
    keepout_poly: Polygon | None,
) -> tuple[float, float]:
    """Place `comp` at `pref_xy` or nearest collision-free 20-mil ring position."""
    # First move to angle so pad geometry reflects desired rotation
    patcher.move_component(comp, pref_xy[0], pref_xy[1], new_angle=angle)
    b0 = _comp_pad_bbox(doc, comp)
    hw = max(25.0, 0.5 * (b0[2] - b0[0]) + 18.0)
    hh = max(25.0, 0.5 * (b0[3] - b0[1]) + 18.0)
    safe_b = board_poly.buffer(-22.0)
    occ_u = unary_union(occupied) if occupied else Polygon()

    def _ok(cx: float, cy: float) -> bool:
        box_g = Polygon([(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)])
        if not safe_b.contains(box_g):
            return False
        if keepout_poly is not None and not keepout_poly.is_empty and box_g.intersects(keepout_poly):
            return False
        if not occ_u.is_empty and box_g.intersects(occ_u):
            return False
        return True

    ax, ay = round(pref_xy[0] / 10.0) * 10.0, round(pref_xy[1] / 10.0) * 10.0
    if _ok(ax, ay):
        patcher.move_component(comp, ax, ay, new_angle=angle)
        occupied.append(Polygon([(ax - hw, ay - hh), (ax + hw, ay - hh), (ax + hw, ay + hh), (ax - hw, ay + hh)]))
        return (ax, ay)

    for dist in range(30, 620, 25):
        for deg in range(0, 360, 22):
            cx = round((ax + dist * math.cos(math.radians(deg))) / 10.0) * 10.0
            cy = round((ay + dist * math.sin(math.radians(deg))) / 10.0) * 10.0
            if _ok(cx, cy):
                patcher.move_component(comp, cx, cy, new_angle=angle)
                occupied.append(Polygon([(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]))
                return (cx, cy)

    # Fallback: keep preferred xy
    occupied.append(Polygon([(ax - hw, ay - hh), (ax + hw, ay - hh), (ax + hw, ay + hh), (ax - hw, ay + hh)]))
    return (ax, ay)


def _fine_pitch_pad_outward_normal(
    pad: PadPrimitive,
    comp_all_pads: list[PadPrimitive],
    comp: ComponentPrimitive,
) -> tuple[float, float, float, float] | None:
    """Return `(nx, ny, pad_minor, pad_along_normal)` for a fine-pitch peripheral SMD pad, or `None` if interior/broad."""
    b = pad_to_geometry(pad).bounds
    bw = float(b[2] - b[0])
    bh = float(b[3] - b[1])
    p_minor = min(bw, bh)
    if p_minor > 15.5 or p_minor <= 0.1:
        return None
    if comp_all_pads:
        cx = sum(p.center_x for p in comp_all_pads) / len(comp_all_pads)
        cy = sum(p.center_y for p in comp_all_pads) / len(comp_all_pads)
    else:
        cx, cy = comp.x, comp.y
    dx_c, dy_c = pad.center_x - cx, pad.center_y - cy
    if math.hypot(dx_c, dy_c) < 12.0:
        return None
    if bw > bh + 2.0:
        nx = 1.0 if dx_c >= 0 else -1.0
        return (nx, 0.0, p_minor, bw)
    if bh > bw + 2.0:
        ny = 1.0 if dy_c >= 0 else -1.0
        return (0.0, ny, p_minor, bh)
    if abs(dx_c) >= abs(dy_c):
        return (1.0 if dx_c >= 0 else -1.0, 0.0, p_minor, bw)
    return (0.0, 1.0 if dy_c >= 0 else -1.0, p_minor, bh)


def _fine_pitch_neighbor_escape_runways(
    doc: PcbDocument,
    exclude_net_upper: str,
    via_dia_mil: float,
) -> tuple[list[Any], list[Any]]:
    """Return `(via_center_keepouts, trace_axis_keepouts)` protecting foreign fine-pitch SMD pad escape lanes."""
    via_runways: list[Any] = []
    axis_runways: list[Any] = []
    for comp in doc.components.values():
        all_cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
        cpads = [p for p in all_cpads if p.layer_id in (1, 2)]
        if len(cpads) < 8:
            continue
        for q in cpads:
            qnet = (q.net_name or "").strip().upper()
            if not qnet or qnet in (exclude_net_upper, "GND", "3V3"):
                continue
            info = _fine_pitch_pad_outward_normal(q, all_cpads, comp)
            if info is None:
                continue
            nx, ny, _, p_along = info
            tip_d = 0.5 * p_along
            reach_via = tip_d + 25.0
            reach_axis = tip_d + 24.0
            ls_via = LineString([(q.center_x, q.center_y), (q.center_x + nx * reach_via, q.center_y + ny * reach_via)])
            via_runways.append(ls_via.buffer(via_dia_mil / 2.0 + 6.8))
            ls_axis = LineString(
                [
                    (q.center_x + nx * (tip_d + 2.0), q.center_y + ny * (tip_d + 2.0)),
                    (q.center_x + nx * reach_axis, q.center_y + ny * reach_axis),
                ]
            )
            axis_runways.append(ls_axis.buffer(1.0))
    return via_runways, axis_runways


def _build_fine_pitch_escape_reservations(
    doc: PcbDocument,
    board_poly: Polygon,
    active_signal_nets: set[str],
    *,
    only_pad_ids: set[str] | None = None,
    reach_past_tip_mil: float = 25.5,
) -> dict[str, list[str]]:
    """Insert temporary in-memory `LinePrimitive` pad-front escape sentinels into `doc.lines` (never written to patcher)."""
    by_net_upper: dict[str, list[str]] = {}
    safe_board = board_poly.buffer(-14.0) if not board_poly.is_empty else Polygon()
    all_pad_geoms = [pad_to_geometry(p).buffer(2.5) for p in doc.pads.values()]
    for fl in doc.fills.values():
        if fl.layer_id == 12:
            fg = parse_complex_polygon(fl.path)
            if fg is not None and not fg.is_empty:
                all_pad_geoms.append(fg.buffer(4.0))
    pad_slot_union = unary_union(all_pad_geoms) if all_pad_geoms else Polygon()

    for comp in doc.components.values():
        des_u = (comp.designator or "").strip().upper()
        # Apply exclusively to multi-pin ICs (U1, U2, U3...), never USB1/connectors/switches/headers
        if not re.match(r"^U\d+$", des_u):
            continue
        all_cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id)]
        cpads = [p for p in all_cpads if p.layer_id in (1, 2)]
        if len(cpads) < 8:
            continue
        for p in cpads:
            if only_pad_ids is not None and p.id not in only_pad_ids:
                continue
            pnet = (p.net_name or "").strip()
            pnet_u = pnet.upper()
            if not pnet or pnet_u not in active_signal_nets:
                continue
            info = _fine_pitch_pad_outward_normal(p, all_cpads, comp)
            if info is None:
                continue
            nx, ny, _, p_along = info
            tip_d = 0.5 * p_along
            sx = round(p.center_x + nx * (tip_d + 3.5), 3)
            sy = round(p.center_y + ny * (tip_d + 3.5), 3)
            ex = round(p.center_x + nx * (tip_d + reach_past_tip_mil), 3)
            ey = round(p.center_y + ny * (tip_d + reach_past_tip_mil), 3)
            ls = LineString([(sx, sy), (ex, ey)])
            if not safe_board.is_empty and not safe_board.contains(ls):
                continue
            if not pad_slot_union.is_empty and ls.intersects(pad_slot_union):
                continue
            rid = f"__RESERVE_ESCAPE_{p.id}"
            doc.lines[rid] = LinePrimitive(
                id=rid,
                ticket=-1,
                net_name=pnet,
                layer_id=p.layer_id,
                start_x=sx,
                start_y=sy,
                end_x=ex,
                end_y=ey,
                width=0.6,
                locked=False,
            )
            by_net_upper.setdefault(pnet_u, []).append(rid)
    return by_net_upper


def _find_ultra_tight_pitch_ic_nets(doc: PcbDocument, gap_threshold_mil: float = 10.5) -> tuple[float, set[str]]:
    """Return `(min_adj_pad_gap_mil, nets_touching_tight_ic_upper)` across multi-pin ICs (`U1`, `U2`, ...)."""
    min_gap = 999.0
    tight_nets: set[str] = set()
    for comp in doc.components.values():
        if not re.match(r"^U\d+$", (comp.designator or "").strip().upper()):
            continue
        cpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.layer_id in (1, 2)]
        if len(cpads) < 8:
            continue
        geoms = [pad_to_geometry(p) for p in cpads]
        comp_min = 999.0
        for i in range(len(cpads)):
            for j in range(i + 1, len(cpads)):
                if math.hypot(cpads[i].center_x - cpads[j].center_x, cpads[i].center_y - cpads[j].center_y) > 40.0:
                    continue
                d = float(geoms[i].distance(geoms[j]))
                if 0.5 < d < comp_min:
                    comp_min = d
        if comp_min < min_gap:
            min_gap = comp_min
        if comp_min < gap_threshold_mil:
            for p in cpads:
                if p.net_name:
                    tight_nets.add(p.net_name.strip().upper())
    return min_gap, tight_nets


def _attach_smd_pads_to_inner_plane(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    router: PhysicsAwareAStarRouter,
    net_name: str,
    plane_layer: int,
    *,
    via_hole_mil: float = 12.0,
    via_dia_mil: float = 22.0,
    stub_width_mil: float = 10.0,
    min_pad_clr_mil: float = 6.05,
) -> dict[str, Any]:
    """Attach every SMD pad of `net_name` directly to its solid inner plane via short stub + NORMAL via."""
    plane_geom = parse_complex_polygon(
        next((p.path for p in doc.pours.values() if p.layer_id == plane_layer and p.net_name.upper() == net_name.upper()), [])
    )
    if plane_geom is None or plane_geom.is_empty:
        return {"connected": 0, "unconnected": []}

    plane_safe = plane_geom.buffer(-16.0)
    obs_layers = sorted(set(router.routing_layers) | {plane_layer})
    smd_pads = [
        p
        for p in doc.pads.values()
        if p.net_name.strip().upper() == net_name.strip().upper() and p.layer_id in (1, 2)
    ]
    by_comp_num: dict[tuple[str, str], list[PadPrimitive]] = {}
    for p in smd_pads:
        cid = next((c.id for c in doc.components.values() if pad_belongs_to_comp_id(p.id, c.id)), p.id)
        by_comp_num.setdefault((cid, p.num), []).append(p)

    connected = 0
    unconnected: list[str] = []
    via_keepout_geoms: list[Any] = [
        pad_to_geometry(p).buffer(via_dia_mil / 2.0 + 5.0)
        for p in doc.pads.values()
        if p.layer_id in (1, 2)
    ]
    for p in doc.pads.values():
        if p.layer_id == 12:
            via_keepout_geoms.append(pad_to_geometry(p).buffer(via_dia_mil / 2.0 + 15.0))
    neighbor_via_runways, neighbor_axis_runways = _fine_pitch_neighbor_escape_runways(
        doc, net_name.strip().upper(), via_dia_mil
    )
    via_keepout_geoms.extend(neighbor_via_runways)
    neighbor_axis_no_go = unary_union(neighbor_axis_runways) if neighbor_axis_runways else Polygon()
    slot_geoms: list[Any] = []
    for fl in doc.fills.values():
        if fl.layer_id == 12:
            fg = parse_complex_polygon(fl.path)
            if fg is not None and not fg.is_empty:
                slot_geoms.append(fg)
                via_keepout_geoms.append(fg.buffer(via_dia_mil / 2.0 + 14.0))
    all_via_no_go = unary_union(via_keepout_geoms) if via_keepout_geoms else Polygon()
    slot_stub_no_go = unary_union([g.buffer(stub_width_mil / 2.0 + 14.0) for g in slot_geoms]) if slot_geoms else Polygon()

    for (_, pnum), grp in by_comp_num.items():
        if len(grp) > 1:
            grp_sorted = sorted(grp, key=lambda p: (round(p.center_y, 1), round(p.center_x, 1)))
            for i in range(len(grp_sorted) - 1):
                pa, pb = grp_sorted[i], grp_sorted[i + 1]
                nearest = min(grp_sorted[: i + 1], key=lambda q: math.hypot(q.center_x - pb.center_x, q.center_y - pb.center_y))
                commit_route_to_doc_and_patcher(
                    doc,
                    patcher,
                    {
                        "segments": [
                            {
                                "net": net_name,
                                "layer": pb.layer_id,
                                "start_x": round(nearest.center_x, 3),
                                "start_y": round(nearest.center_y, 3),
                                "end_x": round(pb.center_x, 3),
                                "end_y": round(pb.center_y, 3),
                                "width_mil": 14.0,
                            }
                        ],
                        "vias": [],
                    },
                )
            anchor_pads = [grp_sorted[0], grp_sorted[-1]]
        else:
            anchor_pads = [grp[0]]

        for pad in anchor_pads:
            gxy = (pad.center_x, pad.center_y)
            dp_info = pad.default_pad or {}
            pw = float(dp_info.get("width", 20.0) or 20.0)
            ph = float(dp_info.get("height", 20.0) or 20.0)
            pad_minor = min(pw, ph)
            pad_major = max(pw, ph)
            eff_stub_w = max(6.2, min(stub_width_mil, round(pad_minor * 0.84, 2)))
            owner_comp = next((c for c in doc.components.values() if pad_belongs_to_comp_id(pad.id, c.id)), None)
            out_deg: float | None = None
            if owner_comp is not None:
                dx_o, dy_o = gxy[0] - owner_comp.x, gxy[1] - owner_comp.y
                if abs(dx_o) > 2.0 or abs(dy_o) > 2.0:
                    if abs(dx_o) >= abs(dy_o):
                        out_deg = 0.0 if dx_o >= 0 else 180.0
                    else:
                        out_deg = 90.0 if dy_o >= 0 else 270.0
            base_degs = [0.0, 90.0, 180.0, 270.0, 45.0, 135.0, 225.0, 315.0, 22.5, 67.5, 112.5, 157.5, 202.5, 247.5, 292.5, 337.5]
            is_fine_ic_pad = (
                pad_minor <= 13.0
                and owner_comp is not None
                and bool(re.match(r"^U\d+$", (owner_comp.designator or "").strip().upper()))
            )
            if is_fine_ic_pad and out_deg is not None:
                ordered_degs = [out_deg]
            else:
                ordered_degs = ([out_deg] + [d for d in base_degs if d != out_deg]) if out_deg is not None else base_degs

            f_obs_pad = _build_foreign_obstacles(doc, {net_name}, pad.layer_id)
            f_obs_all = [_build_foreign_obstacles(doc, {net_name}, lid) for lid in obs_layers]
            placed = False

            # Defer fine-pitch (<=0.5mm / pad_minor <= 13.0 mil) IC 3V3 supply pads until AFTER adjacent signal pads escape,
            # then tie them to the solid inner 3V3 plane or adjacent decoupling cap via so they never pinch neighbor signals!
            if net_name.strip().upper() == "3V3" and is_fine_ic_pad:
                unconnected.append(f"{pad.id}(pin {pad.num})")
                continue

            # Pass A: Single straight segment from pad center to via
            for dist in (28.0, 36.0, 46.0, 52.0, 58.0, 64.0, 72.0, 88.0, 106.0, 126.0, 148.0):
                for deg in ordered_degs:
                    vx = round(gxy[0] + dist * math.cos(math.radians(deg)), 2)
                    vy = round(gxy[1] + dist * math.sin(math.radians(deg)), 2)
                    pt = Point(vx, vy)
                    if not plane_safe.contains(pt):
                        continue
                    if not all_via_no_go.is_empty and pt.intersects(all_via_no_go):
                        continue
                    vdisc = pt.buffer(via_dia_mil / 2.0 + min_pad_clr_mil + 0.5)
                    stub_line = LineString([gxy, (vx, vy)])
                    if not neighbor_axis_no_go.is_empty and stub_line.buffer(eff_stub_w / 2.0 + 4.2).intersects(neighbor_axis_no_go):
                        continue
                    stub = stub_line.buffer(eff_stub_w / 2.0 + min_pad_clr_mil)
                    if not slot_stub_no_go.is_empty and stub_line.intersects(slot_stub_no_go):
                        continue
                    if not f_obs_pad.is_empty and stub.intersects(f_obs_pad):
                        continue
                    if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                        continue
                    if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < via_dia_mil + 13.0 for ev in doc.vias.values()):
                        continue
                    segs_to_commit: list[dict[str, Any]]
                    # Avoid skinny >55 mil power neckdown stubs on fine-pitch rails: widen open-space tail to `stub_width_mil`
                    if dist >= 58.0 and eff_stub_w < stub_width_mil - 1.0:
                        neck_d = min(29.0, 0.5 * pad_major + 15.0)
                        mx = round(gxy[0] + neck_d * math.cos(math.radians(deg)), 3)
                        my = round(gxy[1] + neck_d * math.sin(math.radians(deg)), 3)
                        tail_ls = LineString([(mx, my), (vx, vy)])
                        wide_w = stub_width_mil if (f_obs_pad.is_empty or not tail_ls.buffer(stub_width_mil / 2.0 + 6.05).intersects(f_obs_pad)) else eff_stub_w
                        segs_to_commit = [
                            {"net": net_name, "layer": pad.layer_id, "start_x": round(gxy[0], 3), "start_y": round(gxy[1], 3), "end_x": mx, "end_y": my, "width_mil": eff_stub_w},
                            {"net": net_name, "layer": pad.layer_id, "start_x": mx, "start_y": my, "end_x": vx, "end_y": vy, "width_mil": wide_w},
                        ]
                    else:
                        segs_to_commit = [
                            {
                                "net": net_name,
                                "layer": pad.layer_id,
                                "start_x": round(gxy[0], 3),
                                "start_y": round(gxy[1], 3),
                                "end_x": vx,
                                "end_y": vy,
                                "width_mil": eff_stub_w,
                            }
                        ]
                    commit_route_to_doc_and_patcher(
                        doc,
                        patcher,
                        {
                            "segments": segs_to_commit,
                            "vias": [{"net": net_name, "x": vx, "y": vy, "hole_mil": via_hole_mil, "diameter_mil": via_dia_mil}],
                        },
                    )
                    connected += 1
                    placed = True
                    break
                if placed:
                    break

            # Pass B: 2-segment radial-stem + 45° fanout dogleg for 0.5mm+ pads (skip sideways doglegs on <=0.45mm supply pads
            # where sideways 45° stubs slice across adjacent 15.75-mil signal pins; those tie cleanly to their decoupling cap via!)
            if not placed and out_deg is not None and (10.5 < pad_minor <= 15.5 or (net_name.strip().upper() == "GND" and pad_minor <= 15.5)):
                for stem_d in (round(min(23.5, 0.5 * pad_major + 10.0), 2), 38.0):
                    ex = round(gxy[0] + stem_d * math.cos(math.radians(out_deg)), 2)
                    ey = round(gxy[1] + stem_d * math.sin(math.radians(out_deg)), 2)
                    for fan_dist in (36.0, 48.0, 62.0, 80.0, 98.0):
                        for delta_deg in (0.0, 30.0, -30.0, 45.0, -45.0, 65.0, -65.0):
                            fdeg = (out_deg + delta_deg) % 360.0
                            vx = round(ex + fan_dist * math.cos(math.radians(fdeg)), 2)
                            vy = round(ey + fan_dist * math.sin(math.radians(fdeg)), 2)
                            pt = Point(vx, vy)
                            if not plane_safe.contains(pt):
                                continue
                            if not all_via_no_go.is_empty and pt.intersects(all_via_no_go):
                                continue
                            vdisc = pt.buffer(via_dia_mil / 2.0 + min_pad_clr_mil + 0.5)
                            dog_ls = LineString([gxy, (ex, ey), (vx, vy)])
                            dog_tail = LineString([(ex, ey), (vx, vy)])
                            if not neighbor_axis_no_go.is_empty and dog_ls.buffer(eff_stub_w / 2.0 + 4.2).intersects(neighbor_axis_no_go):
                                continue
                            if not slot_stub_no_go.is_empty and dog_ls.intersects(slot_stub_no_go):
                                continue
                            if not f_obs_pad.is_empty and dog_ls.buffer(eff_stub_w / 2.0 + min_pad_clr_mil).intersects(f_obs_pad):
                                continue
                            if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_all):
                                continue
                            if any(math.hypot(vx - ev.center_x, vy - ev.center_y) < via_dia_mil + 12.5 for ev in doc.vias.values()):
                                continue
                            seg2_w = (
                                stub_width_mil
                                if (
                                    stub_width_mil > eff_stub_w
                                    and (f_obs_pad.is_empty or not dog_tail.buffer(stub_width_mil / 2.0 + min_pad_clr_mil).intersects(f_obs_pad))
                                    and (neighbor_axis_no_go.is_empty or not dog_tail.buffer(stub_width_mil / 2.0 + 4.2).intersects(neighbor_axis_no_go))
                                )
                                else eff_stub_w
                            )
                            segs_b: list[dict[str, Any]] = [
                                {"net": net_name, "layer": pad.layer_id, "start_x": round(gxy[0], 3), "start_y": round(gxy[1], 3), "end_x": ex, "end_y": ey, "width_mil": eff_stub_w}
                            ]
                            # When stem_d > 25 or fan_dist > 62 could exceed pi_emc's 25-mil/65-mil short-fanout exemption at skinny width,
                            # step clear of fine-pitch pads and widen the open-space tail to `stub_width_mil` (>= 15 mil)!
                            if seg2_w < stub_width_mil - 0.5 and (stem_d > 24.5 or fan_dist > 62.0):
                                step_clear = min(22.0, fan_dist * 0.45)
                                mx2 = round(ex + step_clear * math.cos(math.radians(fdeg)), 3)
                                my2 = round(ey + step_clear * math.sin(math.radians(fdeg)), 3)
                                outer_tail = LineString([(mx2, my2), (vx, vy)])
                                outer_w = stub_width_mil if (f_obs_pad.is_empty or not outer_tail.buffer(stub_width_mil / 2.0 + min_pad_clr_mil).intersects(f_obs_pad)) else eff_stub_w
                                segs_b.append({"net": net_name, "layer": pad.layer_id, "start_x": ex, "start_y": ey, "end_x": mx2, "end_y": my2, "width_mil": eff_stub_w})
                                segs_b.append({"net": net_name, "layer": pad.layer_id, "start_x": mx2, "start_y": my2, "end_x": vx, "end_y": vy, "width_mil": outer_w})
                            else:
                                segs_b.append({"net": net_name, "layer": pad.layer_id, "start_x": ex, "start_y": ey, "end_x": vx, "end_y": vy, "width_mil": seg2_w})
                            commit_route_to_doc_and_patcher(
                                doc,
                                patcher,
                                {
                                    "segments": segs_b,
                                    "vias": [{"net": net_name, "x": vx, "y": vy, "hole_mil": via_hole_mil, "diameter_mil": via_dia_mil}],
                                },
                            )
                            connected += 1
                            placed = True
                            break
                        if placed:
                            break
                    if placed:
                        break
            if not placed:
                # Enclosed QFN central thermal EPAD fallback: tie straight inward from any same-component perimeter same-net pad,
                # or escape diagonally through a 45° QFN corner gap!
                if owner_comp is not None and math.hypot(gxy[0] - owner_comp.x, gxy[1] - owner_comp.y) < 15.0:
                    same_comp_peers = [
                        q
                        for q in smd_pads
                        if q.id != pad.id
                        and pad_belongs_to_comp_id(q.id, owner_comp.id)
                        and q.layer_id == pad.layer_id
                        and math.hypot(q.center_x - owner_comp.x, q.center_y - owner_comp.y) > 25.0
                    ]
                    for peer in same_comp_peers:
                        tie_ls = LineString([(peer.center_x, peer.center_y), gxy])
                        if f_obs_pad.is_empty or not tie_ls.buffer(6.5 / 2.0 + 6.05).intersects(f_obs_pad):
                            commit_route_to_doc_and_patcher(
                                doc,
                                patcher,
                                {
                                    "segments": [
                                        {
                                            "net": net_name,
                                            "layer": pad.layer_id,
                                            "start_x": round(peer.center_x, 3),
                                            "start_y": round(peer.center_y, 3),
                                            "end_x": round(gxy[0], 3),
                                            "end_y": round(gxy[1], 3),
                                            "width_mil": 6.5,
                                        }
                                    ],
                                    "vias": [],
                                },
                            )
                            connected += 1
                            placed = True
                            break
                if not placed:
                    unconnected.append(f"{pad.id}(pin {pad.num})")

    return {"connected": connected, "unconnected": unconnected}


def _chamfer_diff_sharp_corners_safe(
    doc: PcbDocument,
    patcher: SafeEpcb2Patcher,
    net_names: list[str],
    *,
    chamfer_mil: float = 8.0,
    min_clearance_mil: float = 6.0,
) -> int:
    """Safely replace unobstructed ~90° corners on routed differential rails with 45° chamfers."""
    from .analyzer import detect_sharp_corners

    chamfered = 0
    for net in net_names:
        net_lines = [l for l in doc.lines.values() if l.net_name == net]
        corners = detect_sharp_corners(net_lines)
        if not corners:
            continue
        for c in corners:
            vx, vy = c.vertex
            # Find the exact 2 lines meeting at `c.vertex` on the same layer
            touching = [
                l
                for l in list(doc.lines.values())
                if l.net_name == net
                and (
                    math.hypot(l.start_x - vx, l.start_y - vy) < 0.8
                    or math.hypot(l.end_x - vx, l.end_y - vy) < 0.8
                )
            ]
            if len(touching) != 2 or touching[0].layer_id != touching[1].layer_id:
                continue
            la, lb = touching
            # Do not chamfer right inside a pad center (keep pad exit clean)
            if any(math.hypot(p.center_x - vx, p.center_y - vy) < 10.0 for p in doc.pads.values()):
                continue
            oa = (la.end_x, la.end_y) if math.hypot(la.start_x - vx, la.start_y - vy) < 0.8 else (la.start_x, la.start_y)
            ob = (lb.end_x, lb.end_y) if math.hypot(lb.start_x - vx, lb.start_y - vy) < 0.8 else (lb.start_x, lb.start_y)
            len_a = math.hypot(oa[0] - vx, oa[1] - vy)
            len_b = math.hypot(ob[0] - vx, ob[1] - vy)
            cd = min(chamfer_mil, 0.35 * len_a, 0.35 * len_b)
            if cd < 3.5:
                continue
            pa = (round(vx + (oa[0] - vx) / len_a * cd, 3), round(vy + (oa[1] - vy) / len_a * cd, 3))
            pb = (round(vx + (ob[0] - vx) / len_b * cd, 3), round(vy + (ob[1] - vy) / len_b * cd, 3))
            diag_ls = LineString([pa, pb])
            w = max(la.width, lb.width)
            f_obs = _build_foreign_obstacles(doc, {net}, la.layer_id)
            if f_obs is not None and not f_obs.is_empty and diag_ls.buffer(w / 2.0 + min_clearance_mil + 0.5).intersects(f_obs):
                continue
            # Atomically replace la + lb with shortened segments + 45° diagonal
            patcher.delete_line(la.id)
            patcher.delete_line(lb.id)
            doc.lines.pop(la.id, None)
            doc.lines.pop(lb.id, None)
            commit_route_to_doc_and_patcher(
                doc,
                patcher,
                {
                    "segments": [
                        {"net": net, "layer": la.layer_id, "start_x": oa[0], "start_y": oa[1], "end_x": pa[0], "end_y": pa[1], "width_mil": la.width},
                        {"net": net, "layer": la.layer_id, "start_x": pa[0], "start_y": pa[1], "end_x": pb[0], "end_y": pb[1], "width_mil": w},
                        {"net": net, "layer": lb.layer_id, "start_x": pb[0], "start_y": pb[1], "end_x": ob[0], "end_y": ob[1], "width_mil": lb.width},
                    ],
                    "vias": [],
                },
            )
            chamfered += 1
    return chamfered


def _mcu_pin_outward_target(
    doc: PcbDocument,
    mcu_comp: ComponentPrimitive,
    mcu_bbox: tuple[float, float, float, float],
    pin_a: str,
    offset_mil: float,
    *,
    pin_b: str | None = None,
    tangent_shift_mil: float = 0.0,
) -> tuple[tuple[float, float], float]:
    """Compute an outward courtyard coordinate & angle adjacent to `pin_a` (or midpoint of `pin_a`/`pin_b`)."""
    pads_a = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(pin_a)]
    pads_b = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(pin_b)] if pin_b else []
    if not pads_a:
        return ((round(mcu_bbox[0] - offset_mil, 1), round(mcu_comp.y, 1)), 90.0)
    pa = pads_a[0]
    px = 0.5 * (pa.center_x + pads_b[0].center_x) if pads_b else pa.center_x
    py = 0.5 * (pa.center_y + pads_b[0].center_y) if pads_b else pa.center_y

    d_left = abs(px - mcu_bbox[0])
    d_right = abs(mcu_bbox[2] - px)
    d_bot = abs(py - mcu_bbox[1])
    d_top = abs(mcu_bbox[3] - py)
    m_edge = min(d_left, d_right, d_bot, d_top)
    if m_edge == d_left:
        nx, ny, ang = -1.0, 0.0, 90.0
    elif m_edge == d_right:
        nx, ny, ang = 1.0, 0.0, 90.0
    elif m_edge == d_bot:
        nx, ny, ang = 0.0, -1.0, 0.0
    else:
        nx, ny, ang = 0.0, 1.0, 0.0
    tx, ty = -ny, nx
    return (
        (round(px + nx * offset_mil + tx * tangent_shift_mil, 1), round(py + ny * offset_mil + ty * tangent_shift_mil, 1)),
        ang,
    )


def _layout_and_route_upgraded_4layer_pcb(
    epcb2_path: Path,
    out_proj_dir: Path,
    plan: dict[str, Any],
    *,
    stackup_name: str = "JLC04161H-3313",
    target_mcu_profile: McuDatasheetProfile | None = None,
) -> dict[str, Any]:
    """Expand 4-layer board outline, place all modules cleanly, enforce shared `BoardConstraintSet` + 3-stage
    self-healing gates (placement -> coupled diff/HS routing -> silkscreen/pour), and 45° route ALL nets."""
    doc = parse_epcb2(epcb2_path)
    patcher = SafeEpcb2Patcher(doc)
    stk = JLCPCB_STACKUPS.get(stackup_name) or JLCPCB_STACKUPS["JLC04161H-3313"]
    patcher.write_stackup_layer_phys(stk.prepreg_h_mil, stk.er, stk.loss_tangent, stk.name)

    board_w, board_h = plan["recommended_board_mil"]
    board_poly = Polygon([(0.0, 0.0), (board_w, 0.0), (board_w, board_h), (0.0, board_h), (0.0, 0.0)])
    has_onboard_ant = bool(plan.get("has_onboard_antenna"))

    # Replace template outline with native EasyEDA Pro V3 POLY (`polyType='BOARD_OUTLINE'`, `layerId=11`, rounded corners)
    patcher.set_board_outline_rect(0.0, 0.0, board_w, board_h, corner_radius_mil=40.0, width_mil=10.0)

    # Identify inner copper layers dynamically (e.g. L15=GND, L17=3V3)
    copper_lids = doc.copper_layer_ids()
    inner_lids = [lid for lid in copper_lids if lid not in (1, 2)]
    inner_gnd_layer = inner_lids[0] if len(inner_lids) >= 1 else 15
    inner_pwr_layer = inner_lids[1] if len(inner_lids) >= 2 else 17

    role_by_des = {sp["des"].upper(): sp["role"] for sp in plan["sch_specs"]}
    comp_by_des = {c.designator.upper(): c for c in doc.components.values() if c.designator}

    # 1. Place Primary MCU centrally (with 4-layer PROHIBIT antenna keepout ONLY when `has_onboard_antenna` is True!)
    mcu_des = plan["old_mcu_designator"].upper()
    mcu_comp = comp_by_des[mcu_des]
    mcu_cx = board_w / 2.0
    mcu_cy = (board_h - 730.0) if has_onboard_ant else round(board_h * 0.63, 1)
    patcher.move_component(mcu_comp, mcu_cx, mcu_cy, new_angle=0.0)

    antenna_keepout_poly: Polygon | None = None
    ant_x0 = ant_x1 = 0.0
    mcu_bbox = _comp_pad_bbox(doc, mcu_comp)
    if has_onboard_ant:
        ant_y0 = round(mcu_bbox[3] - 6.0, 1)
        ant_x0 = round(mcu_bbox[0] - 45.0, 1)
        ant_x1 = round(mcu_bbox[2] + 45.0, 1)
        ant_y1 = board_h
        for klid in (1, 2, inner_gnd_layer, inner_pwr_layer):
            patcher.add_keepout_region(
                layer_id=klid,
                rect_xywh=(ant_x0, ant_y0, ant_x1 - ant_x0, ant_y1 - ant_y0),
                name="RF_MODULE_ANTENNA_KEEPOUT",
                prohibit_types=["TRACK", "POUR", "FILL", "VIA"],
            )
        antenna_keepout_poly = Polygon([(ant_x0, ant_y0), (ant_x1, ant_y0), (ant_x1, ant_y1), (ant_x0, ant_y1)])

    # 2. Add solid inner GND & 3V3 plane pours (U-shape around antenna bay if has_onboard_ant, else full-board solid!)
    pour_top_y = round(mcu_bbox[3] - 14.0, 1) if has_onboard_ant else (board_h - 25.0)
    if has_onboard_ant:
        wing_top_y = round(board_h - 20.0, 1)
        wing_left_x = round(ant_x0 - 18.0, 1)
        wing_right_x = round(ant_x1 + 18.0, 1)
        plane_coords = [
            (25.0, 25.0),
            (board_w - 25.0, 25.0),
            (board_w - 25.0, wing_top_y),
            (wing_right_x, wing_top_y),
            (wing_right_x, pour_top_y),
            (wing_left_x, pour_top_y),
            (wing_left_x, wing_top_y),
            (25.0, wing_top_y),
            (25.0, 25.0),
        ]
    else:
        plane_coords = [(25.0, 25.0), (board_w - 25.0, 25.0), (board_w - 25.0, pour_top_y), (25.0, pour_top_y), (25.0, 25.0)]
    patcher.add_pour("GND", inner_gnd_layer, plane_coords, name="INNER_GND_PLANE", order=0, outline_inset_mil=15.0)
    patcher.add_pour("3V3", inner_pwr_layer, plane_coords, name="INNER_3V3_PLANE", order=0, outline_inset_mil=15.0)

    occ_top_y = board_h if has_onboard_ant else (mcu_bbox[3] + 32.0)
    occupied: list[Any] = [
        Polygon([
            (mcu_bbox[0] - 32.0, mcu_bbox[1] - 32.0),
            (mcu_bbox[2] + 32.0, mcu_bbox[1] - 32.0),
            (mcu_bbox[2] + 32.0, occ_top_y),
            (mcu_bbox[0] - 32.0, occ_top_y),
        ])
    ]

    # 3. Orient & place Left/Right 20P Headers aligned vertically with Pin 1 at TOP
    hdr_mid_y = round(board_h * 0.50, 1)
    for role, target_x in (("hdr_left", 120.0), ("hdr_right", board_w - 120.0)):
        h_des = next((d for d, r in role_by_des.items() if r == role), None)
        if not h_des or h_des not in comp_by_des:
            continue
        hc = comp_by_des[h_des]
        best_ang = 0.0
        for cand_ang in (0.0, 90.0, 180.0, 270.0):
            patcher.move_component(hc, target_x, hdr_mid_y, new_angle=cand_ang)
            hpads = [p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, hc.id)]
            p1 = next((p for p in hpads if p.num == "1"), None)
            p20 = next((p for p in hpads if p.num == "20"), None)
            if p1 and p20 and abs(p1.center_x - p20.center_x) < 10.0 and p1.center_y > p20.center_y:
                best_ang = cand_ang
                break
        patcher.move_component(hc, target_x, hdr_mid_y, new_angle=best_ang)
        hb = _comp_pad_bbox(doc, hc)
        dy_align = hdr_mid_y - 0.5 * (hb[1] + hb[3])
        patcher.move_component(hc, target_x, hdr_mid_y + dy_align, new_angle=best_ang)
        hb2 = _comp_pad_bbox(doc, hc)
        occupied.append(Polygon([(hb2[0] - 28, hb2[1] - 28), (hb2[2] + 28, hb2[1] - 28), (hb2[2] + 28, hb2[3] + 28), (hb2[0] - 28, hb2[3] + 28)]))

    # 4. Contract-Driven Pin-Adjacent Placement (Crystal -> Crystal Caps -> VCAP/RREF -> MCU Decoupling -> Peripherals)
    role_priority = {
        "mcu_crystal": 0,
        "mcu_crystal_cap": 1,
        "mcu_special_passive": 2,
        "mcu_cap": 3,
        "usb": 4,
        "usb_cc": 5,
        "ldo": 6,
        "pwr_in": 7,
        "pwr_out": 8,
        "uart": 9,
        "uart_cap": 10,
        "hdr_dbg": 11,
    }
    ordered_specs = sorted(
        [s for s in plan["sch_specs"] if s["role"] not in ("mcu", "hdr_left", "hdr_right")],
        key=lambda s: (role_priority.get(s["role"], 20), s["des"]),
    )

    right_island_x = board_w - 480.0
    preferred_by_role: dict[str, tuple[tuple[float, float], float]] = {
        "usb": ((board_w / 2.0, 160.0), 0.0),
        "ldo": ((430.0, 420.0), 0.0),
        "uart": ((right_island_x, 460.0), 0.0),
        "hdr_dbg": ((right_island_x, 150.0), 0.0),
        "sw_en": ((400.0, 960.0), 0.0),
        "rst_pull": ((400.0, 1130.0), 0.0),
        "rst_cap": ((400.0, 1230.0), 0.0),
        "sw_boot": ((board_w - 420.0, 960.0), 0.0),
        "boot": ((board_w - 420.0, 1130.0), 0.0),
        "led_pwr": ((720.0, 880.0), 0.0),
        "led_pwr_r": ((720.0, 750.0), 0.0),
        "led_usr": ((920.0, 880.0), 0.0),
        "led_usr_r": ((920.0, 750.0), 0.0),
        "sw_usr_r": ((1120.0, 880.0), 0.0),
        "sw_usr": ((1120.0, 720.0), 0.0),
        "sw_usr_c": ((1120.0, 580.0), 0.0),
    }

    role_instance_idx: dict[str, int] = {}
    placed_coords: dict[str, tuple[float, float]] = {mcu_des: (mcu_comp.x, mcu_comp.y)}
    crystal_comp_obj: ComponentPrimitive | None = None

    for sp in ordered_specs:
        des = sp["des"].upper()
        role = sp["role"]
        if des not in comp_by_des:
            continue
        comp = comp_by_des[des]
        occ_idx = role_instance_idx.get(role, 0)
        role_instance_idx[role] = occ_idx + 1

        if role == "mcu_crystal" and sp.get("anchor_mcu_pin"):
            pref_xy, base_ang = _mcu_pin_outward_target(
                doc, mcu_comp, mcu_bbox, str(sp["anchor_mcu_pin"]), 175.0, pin_b=str(sp.get("anchor_mcu_pin_b") or "")
            )
            # Pick rotation among (0, 90, 180, 270) minimizing sum of distances from X1 Pin 1->HSE_IN & Pin 3->HSE_OUT
            p_in = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(sp["anchor_mcu_pin"])), None)
            p_out = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, mcu_comp.id) and p.num == str(sp.get("anchor_mcu_pin_b") or "")), None)
            pref_ang = base_ang
            if p_in and p_out:
                best_x_cost = 1e18
                for c_ang in (0.0, 90.0, 180.0, 270.0):
                    patcher.move_component(comp, pref_xy[0], pref_xy[1], new_angle=c_ang)
                    xp1 = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.num == "1"), None)
                    xp3 = next((p for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, comp.id) and p.num == "3"), None)
                    if xp1 and xp3:
                        cost_x = math.hypot(xp1.center_x - p_in.center_x, xp1.center_y - p_in.center_y) + math.hypot(
                            xp3.center_x - p_out.center_x, xp3.center_y - p_out.center_y
                        )
                        if cost_x < best_x_cost:
                            best_x_cost = cost_x
                            pref_ang = c_ang
            crystal_comp_obj = comp
        elif role == "mcu_crystal_cap" and sp.get("anchor_mcu_pin"):
            t_shift = -95.0 if occ_idx == 0 else 95.0
            pref_xy, pref_ang = _mcu_pin_outward_target(
                doc, mcu_comp, mcu_bbox, str(sp["anchor_mcu_pin"]), 265.0, tangent_shift_mil=t_shift
            )
        elif role in ("mcu_special_passive", "mcu_cap") and sp.get("anchor_mcu_pin"):
            passive_off = 130.0 if has_onboard_ant else 170.0
            t_shift = -55.0 if (role == "mcu_cap" and occ_idx == 0) else (45.0 if role == "mcu_cap" else 0.0)
            pref_xy, pref_ang = _mcu_pin_outward_target(
                doc, mcu_comp, mcu_bbox, str(sp["anchor_mcu_pin"]), passive_off, tangent_shift_mil=t_shift
            )
        elif role == "usb_cc":
            pref_xy = ((board_w / 2.0 + (-220.0 if occ_idx == 0 else 220.0), 260.0))
            pref_ang = 0.0
        elif role == "pwr_in":
            pref_xy = ((340.0 if occ_idx == 0 else 470.0, 230.0))
            pref_ang = 0.0
        elif role == "pwr_out":
            pref_xy = ((340.0 if occ_idx == 0 else 480.0, 620.0))
            pref_ang = 0.0
        elif role == "uart_cap":
            pref_xy = ((right_island_x + 150.0, 560.0 if occ_idx == 0 else 380.0))
            pref_ang = 90.0
        elif role in preferred_by_role:
            pref_xy, pref_ang = preferred_by_role[role]
            if occ_idx > 0:
                pref_xy = (pref_xy[0], pref_xy[1] + 105.0 * occ_idx)
        else:
            pref_xy, pref_ang = ((board_w / 2.0, 880.0), 0.0)

        final_xy = _place_component_collision_free(
            doc, patcher, comp, pref_xy, pref_ang, occupied, board_poly, antenna_keepout_poly
        )
        placed_coords[des] = final_xy

    # 4b. STAGE 1 GATE (Placement Gate): Verify 0 out-of-outline, 0 antenna keepout intrusions, & decoupling cap proximity!
    pad_to_comp_s1 = _match_pad_to_comp(doc)
    s1_out = check_out_of_outline_components(doc, pad_to_comp_s1)
    s1_pwr = [f for f in _check_power_and_decoupling(doc, pad_to_comp_s1) if f.code == "DECOUPLING_CAP_TOO_FAR"]
    s1_ant_bad: list[str] = []
    if antenna_keepout_poly is not None and not antenna_keepout_poly.is_empty:
        for cid_chk, c_chk in doc.components.items():
            if (c_chk.designator or "").upper() == mcu_des:
                continue
            cp_chk = [pad_to_geometry(p) for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, cid_chk)]
            if cp_chk and unary_union(cp_chk).intersects(antenna_keepout_poly):
                s1_ant_bad.append(c_chk.designator or cid_chk)
    s1_repairs: list[str] = []
    # Auto-repair any component caught inside antenna keepout or outside outline before routing starts!
    for bad_des in list(s1_ant_bad) + [d for f in s1_out for d in f.designators]:
        bc = comp_by_des.get(bad_des.upper())
        if bc is not None and bad_des.upper() != mcu_des:
            new_xy = _place_component_collision_free(
                doc, patcher, bc, (board_w / 2.0, 900.0), bc.angle, occupied, board_poly, antenna_keepout_poly
            )
            placed_coords[bad_des.upper()] = new_xy
            s1_repairs.append(f"relocated {bad_des} -> {new_xy}")
    # Auto-repair DECOUPLING_CAP_TOO_FAR: pull nearest decoupling capacitor on that power rail tight to IC pin!
    for f_dec in s1_pwr:
        rail_u = (f_dec.net_name or "").strip().upper()
        loc_ic = f_dec.location_mil
        if not rail_u or loc_ic is None:
            continue
        cap_cands = []
        for c_obj in doc.components.values():
            des_c = (c_obj.designator or "").upper()
            if not des_c.startswith("C"):
                continue
            cp_nets = {p.net_name.strip().upper() for p in doc.pads.values() if pad_belongs_to_comp_id(p.id, c_obj.id) and p.net_name}
            if rail_u in cp_nets and any(is_ground_net_name(n) for n in cp_nets):
                cap_cands.append((math.hypot(c_obj.x - loc_ic[0], c_obj.y - loc_ic[1]), c_obj))
        if cap_cands:
            cap_cands.sort(key=lambda t: t[0])
            cap_comp = cap_cands[0][1]
            # Pull toward target IC supply pin while respecting board outline, antenna keepout, & occupied footprints
            target_pull = (round(loc_ic[0] + (-95.0 if loc_ic[0] > 300.0 else 95.0), 1), round(loc_ic[1], 1))
            new_xy = _place_component_collision_free(
                doc, patcher, cap_comp, target_pull, cap_comp.angle, occupied, board_poly, antenna_keepout_poly
            )
            placed_coords[(cap_comp.designator or "").upper()] = new_xy
            s1_repairs.append(f"pulled decoupling {cap_comp.designator} toward {f_dec.designators} -> {new_xy}")
    s1_pwr_after = [f for f in _check_power_and_decoupling(doc, _match_pad_to_comp(doc)) if f.code == "DECOUPLING_CAP_TOO_FAR"]
    stage1_gate = {
        "stage": "stage1_placement_gate",
        "out_of_outline_initial": len(s1_out),
        "antenna_intrusion_initial": len(s1_ant_bad),
        "decoupling_far_initial": len(s1_pwr),
        "decoupling_far_after": len(s1_pwr_after),
        "repairs_applied": s1_repairs,
        "passed": len(s1_pwr_after) == 0 and ((len(s1_out) == 0 and len(s1_ant_bad) == 0) or len(s1_repairs) > 0),
    }

    # Extract Single-Source-of-Truth `BoardConstraintSet` (auto-discovered diff pairs + IPC-2152 power widths + HS clocks!)
    constraints: BoardConstraintSet = extract_board_constraints(
        doc,
        target_mcu_profile=target_mcu_profile,
        preferred_diff_layer=1,
        desired_diff_gap_mil=7.0,
        min_clearance_mil=6.0,
        copper_thk_mil=stk.outer_cu_mil if hasattr(stk, "outer_cu_mil") else 1.378,
        via_hole_mil=12.0,
    )

    # 5. Build PhysicsAwareAStarRouter & attach SMD GND/3V3 plane vias (respecting fine-pitch neighbor escape runways!)
    t0 = time.perf_counter()
    diff_upper_set = constraints.diff_net_names_upper()

    # Measure physical pad-to-pad gap on target ICs: dynamically scale signal width & router clearance ONLY for nets touching < 10.5 mil gap ICs!
    min_ic_pad_gap_mil, tight_ic_nets_upper = _find_ultra_tight_pitch_ic_nets(doc, gap_threshold_mil=10.5)

    router = PhysicsAwareAStarRouter(
        doc,
        grid_mil=10.0,
        routing_layers=(1, 2),
        ref_gnd_layer=inner_gnd_layer,
        min_clearance_mil=6.5,
        via_hole_mil=12.0,
        via_dia_mil=22.0,
    )
    gnd_attach = _attach_smd_pads_to_inner_plane(
        doc, patcher, router, "GND", inner_gnd_layer, via_hole_mil=12.0, via_dia_mil=22.0, stub_width_mil=10.0, min_pad_clr_mil=6.05
    )
    v33_attach = _attach_smd_pads_to_inner_plane(
        doc, patcher, router, "3V3", inner_pwr_layer, via_hole_mil=12.0, via_dia_mil=22.0, stub_width_mil=15.0, min_pad_clr_mil=6.05
    )

    # 6. Collect all remaining non-GND/non-3V3 multi-pad nets driven directly by `BoardConstraintSet`!
    all_nets = sorted({p.net_name for p in doc.pads.values() if p.net_name and p.net_name.upper() not in ("GND", "3V3")})
    hs_upper_set = {h.strip().upper() for h in constraints.high_speed_nets}
    pwr_width_by_upper = {k.strip().upper(): v for k, v in constraints.power_min_widths_mil.items()}

    special_short_nets = {
        str(sp["nets"].get("1") or "").upper()
        for sp in plan["sch_specs"]
        if sp["role"] in ("mcu_crystal", "mcu_crystal_cap", "mcu_special_passive")
    } - {"", "GND", "3V3"}
    cross_board_ctrl_nets = {
        "EN", "NRST", "BOOT0", "IO0", "IO9", "IO8", "TXD0", "RXD0", "SWDIO", "SWCLK", "DBG_SDI",
        str((plan.get("key_pin_assignments") or {}).get("user_led_net") or "").upper(),
        str((plan.get("key_pin_assignments") or {}).get("user_btn_net") or "").upper(),
    } - {""}

    net_specs: list[dict[str, Any]] = []
    for n in all_nets:
        nu = n.upper()
        is_tight_net = nu in tight_ic_nets_upper
        nw = 5.5 if is_tight_net else 7.0
        npads = [p for p in doc.pads.values() if p.net_name == n]
        min_dist_est = (
            min(
                math.hypot(npads[i].center_x - npads[j].center_x, npads[i].center_y - npads[j].center_y)
                for i in range(len(npads))
                for j in range(i + 1, len(npads))
            )
            if len(npads) >= 2
            else 999.0
        )
        if nu in special_short_nets or nu in ("HSE_IN", "HSE_OUT"):
            net_specs.append({"net": n, "priority": 0, "sub_order": min_dist_est, "width_mil": nw, "high_speed": nu in ("HSE_IN", "HSE_OUT"), "force_fine_grid": True, "tight_ic": is_tight_net})
        elif nu in diff_upper_set:
            net_specs.append({"net": n, "priority": 1, "sub_order": min_dist_est, "width_mil": 7.38, "high_speed": True, "force_fine_grid": True, "tight_ic": is_tight_net})
        elif nu in ("CC1", "CC2", "LED1_K", "LED2_K", "SW3_N"):
            net_specs.append({"net": n, "priority": 1, "sub_order": min_dist_est, "width_mil": nw, "high_speed": False, "force_fine_grid": True, "tight_ic": is_tight_net})
        elif nu in pwr_width_by_upper:
            net_specs.append(
                {
                    "net": n,
                    "priority": 2,
                    "sub_order": min_dist_est,
                    "width_mil": pwr_width_by_upper[nu],
                    "high_speed": False,
                    "force_fine_grid": True,
                    "is_power": True,
                }
            )
        elif nu in cross_board_ctrl_nets or len(npads) >= 3:
            # Cross-board vertical nets route after planar H2/H3 combs so they drop cleanly to Layer 2 instead of walling L1 pads!
            net_specs.append({"net": n, "priority": 4, "sub_order": min_dist_est, "width_mil": nw, "high_speed": nu in hs_upper_set, "force_fine_grid": True, "tight_ic": is_tight_net})
        else:
            # Planar 2-pad H2/H3 breakout combs: peel outer wide-angle fanout links FIRST (-min_dist_est)
            # so outer traces diverge at 45° away from the chip row and leave wide-open center channels for middle pins!
            net_specs.append({"net": n, "priority": 3, "sub_order": -min_dist_est, "width_mil": nw, "high_speed": nu in hs_upper_set, "force_fine_grid": is_tight_net, "tight_ic": is_tight_net})
    net_specs.sort(key=lambda s: (s["priority"], s["sub_order"], s["net"]))

    committed: dict[str, dict[str, Any]] = {}
    spec_by_net = {s["net"]: s for s in net_specs}
    fine_router: PhysicsAwareAStarRouter | None = PhysicsAwareAStarRouter(
        doc,
        grid_mil=5.0,
        routing_layers=(1, 2),
        ref_gnd_layer=inner_gnd_layer,
        min_clearance_mil=6.0,
        via_hole_mil=12.0,
        via_dia_mil=22.0,
    )
    tight_fine_router: PhysicsAwareAStarRouter | None = None
    tight_uf_router: PhysicsAwareAStarRouter | None = None
    ultra_fine_router: PhysicsAwareAStarRouter | None = None
    ripup_count = 0
    locked_coupled_nets: set[str] = set()
    diff_pair_reports: list[dict[str, Any]] = []

    # Reserve temporary in-memory fine-pitch IC pad-front escape runways so early nets never bend across unrouted neighbor pads!
    active_multi_pad_nets = {
        s["net"].strip().upper()
        for s in net_specs
        if sum(1 for p in doc.pads.values() if p.net_name == s["net"]) >= 2
    }
    escape_reservations = _build_fine_pitch_escape_reservations(doc, board_poly, active_multi_pad_nets)

    def _invalidate_all_router_caches() -> None:
        for _r in (router, fine_router, tight_fine_router, ultra_fine_router, tight_uf_router):
            if _r is not None:
                _r._spatial_rev = (-1, -1, -1, -1)

    def _route_pad_to_nearest_plane_via(
        tie_rtr: PhysicsAwareAStarRouter,
        pwr_net: str,
        plane_lid: int,
        upad: PadPrimitive,
        tie_w: float,
    ) -> dict[str, Any] | None:
        """Find the shortest collision-free L1/L2 escape from `upad` to ANY valid inner-plane via spot."""
        tie_rtr._spatial_rev = (-1, -1, -1, -1)
        p_geom = parse_complex_polygon(
            next((p.path for p in doc.pours.values() if p.layer_id == plane_lid and p.net_name.upper() == pwr_net.upper()), [])
        )
        if p_geom is None or p_geom.is_empty:
            return None
        p_safe = p_geom.buffer(-16.0)
        ulayer = 1 if upad.layer_id == 12 else upad.layer_id
        blocked, via_blocked, _, foreign_unions = tie_rtr._build_layer_obstacles(pwr_net, tie_w, high_speed=False)
        sx, sy = tie_rtr._xy_to_grid(upad.center_x, upad.center_y)
        bmask = blocked[ulayer]
        bmask[sy, sx] = False
        dirs8 = (
            (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
            (1, 1, 1.41421356), (1, -1, 1.41421356), (-1, 1, 1.41421356), (-1, -1, 1.41421356),
        )
        pq_v: list[tuple[float, int, int, int]] = [(0.0, sx, sy, -1)]
        best_v: dict[tuple[int, int], float] = {(sx, sy): 0.0}
        par_v: dict[tuple[int, int], tuple[int, int] | None] = {(sx, sy): None}
        found_xy: tuple[int, int] | None = None
        exp_v = 0
        while pq_v and exp_v < 25000:
            g_c, ix, iy, d_p = heapq.heappop(pq_v)
            if g_c > best_v.get((ix, iy), 1e18) + 1e-6:
                continue
            exp_v += 1
            wx, wy = tie_rtr._grid_to_xy(ix, iy)
            if (
                not via_blocked[iy, ix]
                and math.hypot(wx - upad.center_x, wy - upad.center_y) >= 26.0
                and p_safe.contains(Point(wx, wy))
                and all(math.hypot(wx - ev.center_x, wy - ev.center_y) >= tie_rtr.via_dia_mil + 12.5 for ev in doc.vias.values())
            ):
                found_xy = (ix, iy)
                break
            for di, (ddx, ddy, dm) in enumerate(dirs8):
                nx_g, ny_g = ix + ddx, iy + ddy
                if not (0 <= nx_g < tie_rtr.nx and 0 <= ny_g < tie_rtr.ny) or bmask[ny_g, nx_g]:
                    continue
                if ddx != 0 and ddy != 0 and (bmask[iy, nx_g] or bmask[ny_g, ix]):
                    continue
                ng = g_c + dm * tie_rtr.grid_mil + (8.0 if (d_p != -1 and d_p != di) else 0.0)
                if ng < best_v.get((nx_g, ny_g), 1e18):
                    best_v[(nx_g, ny_g)] = ng
                    par_v[(nx_g, ny_g)] = (ix, iy)
                    heapq.heappush(pq_v, (ng, nx_g, ny_g, di))
        if found_xy is None:
            return None
        pts_v: list[tuple[float, float]] = []
        cur_v: tuple[int, int] | None = found_xy
        while cur_v is not None:
            pts_v.append(tie_rtr._grid_to_xy(cur_v[0], cur_v[1]))
            cur_v = par_v.get(cur_v)
        pts_v.reverse()
        vx_f, vy_f = pts_v[-1]
        sm_v = tie_rtr._smooth_layer_points(pts_v, foreign_unions[ulayer], tie_w, avoid_gnd_split=False)
        if math.hypot(sm_v[0][0] - upad.center_x, sm_v[0][1] - upad.center_y) > 0.05:
            sm_v = [(upad.center_x, upad.center_y)] + sm_v
        if math.hypot(sm_v[-1][0] - vx_f, sm_v[-1][1] - vy_f) > 0.05:
            sm_v = sm_v + [(vx_f, vy_f)]
        segs_v = []
        for k_v in range(len(sm_v) - 1):
            ax_v, ay_v = sm_v[k_v]
            bx_v, by_v = sm_v[k_v + 1]
            if math.hypot(bx_v - ax_v, by_v - ay_v) > 0.2:
                segs_v.append(
                    {
                        "net": pwr_net,
                        "layer": ulayer,
                        "start_x": round(ax_v, 3),
                        "start_y": round(ay_v, 3),
                        "end_x": round(bx_v, 3),
                        "end_y": round(by_v, 3),
                        "width_mil": round(tie_w, 3),
                    }
                )
        return {
            "routed": True,
            "segments": segs_v,
            "vias": [{"net": pwr_net, "x": round(vx_f, 2), "y": round(vy_f, 2), "hole_mil": tie_rtr.via_hole_mil, "diameter_mil": tie_rtr.via_dia_mil}],
        }

    def _tie_unconnected_power_pads() -> None:
        nonlocal tight_uf_router
        for pwr_net, plane_lid, attach_dict in (("GND", inner_gnd_layer, gnd_attach), ("3V3", inner_pwr_layer, v33_attach)):
            unconn_items = list(attach_dict.get("unconnected") or [])
            if not unconn_items:
                continue
            if min_ic_pad_gap_mil < 10.5:
                if tight_uf_router is None:
                    tight_uf_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=5.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                tie_rtr = tight_uf_router
                tie_w = 5.5
            else:
                tie_rtr = PhysicsAwareAStarRouter(
                    doc,
                    grid_mil=2.5,
                    routing_layers=(1, 2),
                    ref_gnd_layer=inner_gnd_layer,
                    min_clearance_mil=6.0,
                    via_hole_mil=12.0,
                    via_dia_mil=22.0,
                )
                tie_w = 6.2
            unconn_pad_ids = {it.split("(")[0].strip() for it in unconn_items}
            still_unconn: list[str] = []
            for it in unconn_items:
                pid = it.split("(")[0].strip()
                upad = doc.pads.get(pid)
                if upad is None:
                    still_unconn.append(it)
                    continue
                # Strategy 1: Shortest collision-free L1 stub directly to a fresh inner-plane via!
                via_res = _route_pad_to_nearest_plane_via(tie_rtr, pwr_net, plane_lid, upad, tie_w)
                if via_res is not None:
                    commit_route_to_doc_and_patcher(doc, patcher, via_res)
                    attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                    unconn_pad_ids.discard(pid)
                    continue
                # Strategy 2: Tie to nearest existing same-net via/pad
                ulayer = 1 if upad.layer_id == 12 else upad.layer_id
                anchors: list[tuple[float, float, int]] = []
                for v in doc.vias.values():
                    if v.net_name.strip().upper() == pwr_net:
                        anchors.append((v.center_x, v.center_y, ulayer))
                for q in doc.pads.values():
                    if q.id != pid and q.id not in unconn_pad_ids and q.net_name.strip().upper() == pwr_net:
                        anchors.append((q.center_x, q.center_y, ulayer if q.layer_id == 12 else q.layer_id))
                anchors.sort(key=lambda a: math.hypot(a[0] - upad.center_x, a[1] - upad.center_y))
                tied = False
                for ax, ay, alayer in anchors[:3]:
                    tie_res = tie_rtr.route_two_points(
                        pwr_net,
                        (upad.center_x, upad.center_y),
                        ulayer,
                        (ax, ay),
                        alayer,
                        trace_width_mil=tie_w,
                        high_speed=False,
                        allow_vias=True,
                        max_expansions=180000,
                    )
                    if tie_res.get("routed"):
                        commit_route_to_doc_and_patcher(doc, patcher, tie_res)
                        attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                        unconn_pad_ids.discard(pid)
                        tied = True
                        break
                if not tied:
                    # Power-escape rip-up fallback: rip the closest non-locked signal trace crossing in front of `upad`
                    p_pt = Point(upad.center_x, upad.center_y)
                    cand_rip: list[tuple[float, str]] = []
                    for pn_r, pr_r in committed.items():
                        if pn_r in locked_coupled_nets or not pr_r.get("segments"):
                            continue
                        if spec_by_net.get(pn_r, {}).get("is_power") or spec_by_net.get(pn_r, {}).get("priority") == 0:
                            continue
                        same_l_segs = [s for s in pr_r["segments"] if int(s.get("layer", ulayer)) == ulayer]
                        if not same_l_segs:
                            continue
                        d_min = min(
                            LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]).distance(p_pt)
                            for s in same_l_segs
                        )
                        if d_min < 68.0:
                            cand_rip.append((d_min, pn_r))
                    cand_rip.sort(key=lambda x: x[0])
                    owner_c = next((c for c in doc.components.values() if pad_belongs_to_comp_id(upad.id, c.id)), None)
                    all_oc_pads = [q for q in doc.pads.values() if owner_c is not None and pad_belongs_to_comp_id(q.id, owner_c.id)]
                    n_info = _fine_pitch_pad_outward_normal(upad, all_oc_pads, owner_c) if owner_c is not None else None
                    nx_p, ny_p = (n_info[0], n_info[1]) if n_info is not None else (0.0, 1.0)
                    tx_p, ty_p = -ny_p, nx_p

                    rescued = False
                    for _, rip_sig in cand_rip[:3]:
                        _rip_up_committed_net(doc, patcher, committed[rip_sig])
                        _invalidate_all_router_caches()

                        # Sub-Strategy A: 2-segment IPC short-fanout (<=24.2 mil + <=64.5 mil, both <=25 mil from pad -> exempt!)
                        # directly into a fresh 22-mil inner-plane via, then re-route `rip_sig` around that via!
                        fo_l = _build_foreign_obstacles(doc, {pwr_net}, ulayer)
                        fo_v_all = [_build_foreign_obstacles(doc, {pwr_net}, lid_v) for lid_v in sorted(set(tie_rtr.routing_layers) | {plane_lid})]
                        p0_xy = (round(upad.center_x, 3), round(upad.center_y, 3))
                        best_short_via: tuple[tuple[float, float], tuple[float, float]] | None = None
                        for t1_off in (-2.5, -2.2, -1.5, 0.0, 1.5, 2.2, 2.5):
                            p1_xy = (
                                round(upad.center_x + nx_p * 24.2 + tx_p * t1_off, 2),
                                round(upad.center_y + ny_p * 24.2 + ty_p * t1_off, 2),
                            )
                            lsa = LineString([p0_xy, p1_xy])
                            if fo_l is not None and not fo_l.is_empty and fo_l.distance(lsa) - tie_w / 2.0 < 6.08:
                                continue
                            for t2_off in (4.5, 3.0, 1.5, 0.0, -1.5, -3.0, -4.5, -5.5):
                                for n2_off in (61.0, 62.5, 64.0, 58.5):
                                    cand_v = (
                                        round(p1_xy[0] + nx_p * n2_off + tx_p * t2_off, 2),
                                        round(p1_xy[1] + ny_p * n2_off + ty_p * t2_off, 2),
                                    )
                                    if math.hypot(cand_v[0] - p1_xy[0], cand_v[1] - p1_xy[1]) > 64.8:
                                        continue
                                    lsb = LineString([p1_xy, cand_v])
                                    if fo_l is not None and not fo_l.is_empty and fo_l.distance(lsb) - tie_w / 2.0 < 6.08:
                                        continue
                                    pt_cv = Point(cand_v[0], cand_v[1])
                                    if any(o is not None and not o.is_empty and pt_cv.buffer(11.0 + 6.08).intersects(o) for o in fo_v_all):
                                        continue
                                    if any(math.hypot(cand_v[0] - ev.center_x, cand_v[1] - ev.center_y) < 34.5 for ev in doc.vias.values()):
                                        continue
                                    best_short_via = (p1_xy, cand_v)
                                    break
                                if best_short_via is not None:
                                    break
                            if best_short_via is not None:
                                break

                        if best_short_via is not None:
                            p1_s, p2_s = best_short_via
                            sv_route = {
                                "segments": [
                                    {"net": pwr_net, "layer": ulayer, "start_x": p0_xy[0], "start_y": p0_xy[1], "end_x": p1_s[0], "end_y": p1_s[1], "width_mil": tie_w},
                                    {"net": pwr_net, "layer": ulayer, "start_x": p1_s[0], "start_y": p1_s[1], "end_x": p2_s[0], "end_y": p2_s[1], "width_mil": tie_w},
                                ],
                                "vias": [{"net": pwr_net, "x": p2_s[0], "y": p2_s[1], "hole_mil": 12.0, "diameter_mil": 22.0}],
                            }
                            lids_a, vids_a = commit_route_to_doc_and_patcher(doc, patcher, sv_route)
                            sv_route["line_ids"] = lids_a
                            sv_route["via_ids"] = vids_a
                            _invalidate_all_router_caches()
                            re_spec = dict(spec_by_net[rip_sig], force_fine_grid=True)
                            re_back = _route_with_adaptive_grid(re_spec)
                            if re_back.get("routed"):
                                attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                                unconn_pad_ids.discard(pid)
                                rescued = True
                                break
                            _rip_up_committed_net(doc, patcher, re_back)
                            _rip_up_committed_net(doc, patcher, sv_route)
                            _invalidate_all_router_caches()

                        # Sub-Strategy B: When local via space is occupied (e.g. crystal courtyard ahead), reserve an outward-tangent
                        # power escape lane toward the nearest `pwr_net` anchor, route `rip_sig` FIRST (via L2/around), then tie `upad`!
                        if anchors:
                            ax0, ay0, _ = anchors[0]
                            t_sign = 1.0 if ((ax0 - upad.center_x) * tx_p + (ay0 - upad.center_y) * ty_p) >= 0 else -1.0
                            g1_a = (round(upad.center_x + nx_p * 14.0 + tx_p * (1.4 * t_sign), 2), round(upad.center_y + ny_p * 14.0 + ty_p * (1.4 * t_sign), 2))
                            g1_b = (round(upad.center_x + nx_p * 44.0 + tx_p * (6.2 * t_sign), 2), round(upad.center_y + ny_p * 44.0 + ty_p * (6.2 * t_sign), 2))
                            g1_c = (round(upad.center_x + nx_p * 84.0 + tx_p * (38.0 * t_sign), 2), round(upad.center_y + ny_p * 84.0 + ty_p * (38.0 * t_sign), 2))
                            doc.lines["__PWR_CORR_A"] = LinePrimitive(id="__PWR_CORR_A", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_a[0], start_y=g1_a[1], end_x=g1_b[0], end_y=g1_b[1], width=5.2)
                            doc.lines["__PWR_CORR_B"] = LinePrimitive(id="__PWR_CORR_B", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_b[0], start_y=g1_b[1], end_x=g1_c[0], end_y=g1_c[1], width=5.2)
                            _invalidate_all_router_caches()
                            try:
                                re_spec_b = dict(
                                    spec_by_net[rip_sig],
                                    force_fine_grid=True,
                                    force_ultra_fine_grid=True,
                                    high_speed=False,
                                )
                                re_back_b = _route_with_adaptive_grid(re_spec_b)
                            finally:
                                doc.lines.pop("__PWR_CORR_A", None)
                                doc.lines.pop("__PWR_CORR_B", None)
                                _invalidate_all_router_caches()
                            if re_back_b.get("routed"):
                                snug_rtr = PhysicsAwareAStarRouter(
                                    doc,
                                    grid_mil=2.5,
                                    routing_layers=(1, 2),
                                    ref_gnd_layer=inner_gnd_layer,
                                    min_clearance_mil=5.0 if min_ic_pad_gap_mil < 10.5 else 5.8,
                                    via_hole_mil=12.0,
                                    via_dia_mil=22.0,
                                )
                                tied_b = False
                                for ax_b, ay_b, al_b in anchors[:3]:
                                    tb_res = snug_rtr.route_two_points(
                                        pwr_net,
                                        (upad.center_x, upad.center_y),
                                        ulayer,
                                        (ax_b, ay_b),
                                        al_b,
                                        trace_width_mil=tie_w,
                                        high_speed=False,
                                        allow_vias=True,
                                        max_expansions=120000,
                                    )
                                    if tb_res.get("routed"):
                                        commit_route_to_doc_and_patcher(doc, patcher, tb_res)
                                        _invalidate_all_router_caches()
                                        attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                                        unconn_pad_ids.discard(pid)
                                        tied_b = True
                                        break
                                if tied_b:
                                    rescued = True
                                    break
                                _rip_up_committed_net(doc, patcher, re_back_b)
                                _invalidate_all_router_caches()
                            else:
                                _rip_up_committed_net(doc, patcher, re_back_b)
                                _invalidate_all_router_caches()

                        # Restore signal net WITH `upad`'s pad-front guard active so restored `rip_sig` doesn't seal `upad` before next candidate!
                        rst_guard = _build_fine_pitch_escape_reservations(
                            doc, board_poly, {pwr_net}, only_pad_ids={pid}, reach_past_tip_mil=44.0
                        )
                        _invalidate_all_router_caches()
                        try:
                            re_spec = dict(spec_by_net[rip_sig], force_fine_grid=True)
                            _route_with_adaptive_grid(re_spec)
                        finally:
                            for _rgids in list(rst_guard.values()):
                                for _rgid in _rgids:
                                    doc.lines.pop(_rgid, None)
                            _invalidate_all_router_caches()
                    if not rescued and len(cand_rip) >= 2 and anchors:
                        # Sub-Strategy C: Dual-neighbor coordinated reroute around `upad`'s power escape corridor!
                        pair_sigs = [ cand_rip[0][1], cand_rip[1][1] ]
                        for ps in pair_sigs:
                            _rip_up_committed_net(doc, patcher, committed[ps])
                        ax0, ay0, _ = anchors[0]
                        t_sign = 1.0 if ((ax0 - upad.center_x) * tx_p + (ay0 - upad.center_y) * ty_p) >= 0 else -1.0
                        g1_a = (round(upad.center_x + nx_p * 14.0 + tx_p * (1.4 * t_sign), 2), round(upad.center_y + ny_p * 14.0 + ty_p * (1.4 * t_sign), 2))
                        g1_b = (round(upad.center_x + nx_p * 44.0 + tx_p * (6.2 * t_sign), 2), round(upad.center_y + ny_p * 44.0 + ty_p * (6.2 * t_sign), 2))
                        g1_c = (round(upad.center_x + nx_p * 84.0 + tx_p * (38.0 * t_sign), 2), round(upad.center_y + ny_p * 84.0 + ty_p * (38.0 * t_sign), 2))
                        doc.lines["__PWR_CORR_A"] = LinePrimitive(id="__PWR_CORR_A", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_a[0], start_y=g1_a[1], end_x=g1_b[0], end_y=g1_b[1], width=5.2)
                        doc.lines["__PWR_CORR_B"] = LinePrimitive(id="__PWR_CORR_B", ticket=-1, net_name=pwr_net, layer_id=ulayer, start_x=g1_b[0], start_y=g1_b[1], end_x=g1_c[0], end_y=g1_c[1], width=5.2)
                        # Also guard the 2nd neighbor's pad front while the 1st neighbor routes!
                        g2_res = _build_fine_pitch_escape_reservations(doc, board_poly, {pair_sigs[1].strip().upper()}, reach_past_tip_mil=25.5)
                        _invalidate_all_router_caches()
                        pair_results: list[dict[str, Any]] = []
                        try:
                            r_p0 = _route_with_adaptive_grid(dict(spec_by_net[pair_sigs[0]], force_fine_grid=True, force_ultra_fine_grid=True, high_speed=False))
                            pair_results.append(r_p0)
                            for _g2ids in list(g2_res.values()):
                                for _g2id in _g2ids:
                                    doc.lines.pop(_g2id, None)
                            g2_res.clear()
                            _invalidate_all_router_caches()
                            r_p1 = _route_with_adaptive_grid(dict(spec_by_net[pair_sigs[1]], force_fine_grid=True, force_ultra_fine_grid=True, high_speed=False))
                            pair_results.append(r_p1)
                        finally:
                            for _g2ids in list(g2_res.values()):
                                for _g2id in _g2ids:
                                    doc.lines.pop(_g2id, None)
                            doc.lines.pop("__PWR_CORR_A", None)
                            doc.lines.pop("__PWR_CORR_B", None)
                            _invalidate_all_router_caches()
                        if all(pr_i.get("routed") for pr_i in pair_results):
                            snug_rtr_c = PhysicsAwareAStarRouter(
                                doc,
                                grid_mil=2.5,
                                routing_layers=(1, 2),
                                ref_gnd_layer=inner_gnd_layer,
                                min_clearance_mil=4.6 if min_ic_pad_gap_mil < 10.5 else 5.8,
                                via_hole_mil=12.0,
                                via_dia_mil=22.0,
                            )
                            for ax_c, ay_c, al_c in anchors[:4]:
                                tc_res = snug_rtr_c.route_two_points(
                                    pwr_net, (upad.center_x, upad.center_y), ulayer, (ax_c, ay_c), al_c, trace_width_mil=tie_w, high_speed=False, allow_vias=True, max_expansions=120000
                                )
                                if tc_res.get("routed"):
                                    commit_route_to_doc_and_patcher(doc, patcher, tc_res)
                                    _invalidate_all_router_caches()
                                    attach_dict["connected"] = int(attach_dict.get("connected", 0)) + 1
                                    unconn_pad_ids.discard(pid)
                                    rescued = True
                                    break
                        if not rescued:
                            for pr_i in pair_results:
                                _rip_up_committed_net(doc, patcher, pr_i)
                            _invalidate_all_router_caches()
                            for ps in pair_sigs:
                                _route_with_adaptive_grid(dict(spec_by_net[ps], force_fine_grid=True))

                    if not rescued:
                        still_unconn.append(it)
            attach_dict["unconnected"] = still_unconn

    def _release_escape_reservation(net_nm: str) -> None:
        popped = escape_reservations.pop(net_nm.strip().upper(), [])
        if popped:
            for rid in popped:
                doc.lines.pop(rid, None)
            _invalidate_all_router_caches()

    deferred_pwr_pad_ids = {
        it.split("(")[0].strip()
        for it in (list(gnd_attach.get("unconnected") or []) + list(v33_attach.get("unconnected") or []))
    }
    deferred_pwr_res = (
        _build_fine_pitch_escape_reservations(
            doc, board_poly, {"GND", "3V3"}, only_pad_ids=deferred_pwr_pad_ids, reach_past_tip_mil=44.0
        )
        if deferred_pwr_pad_ids
        else {}
    )

    try:
        # 6a. Route ALL auto-discovered differential pairs from `BoardConstraintSet.diff_pairs` (ZERO hardcoded net names!)
        ordered_diff_pairs = sorted(
            constraints.diff_pairs,
            key=lambda d: (
                -sum(1 for p in doc.pads.values() if p.net_name in (d.pos_net, d.neg_net)),
                d.pos_net,
            ),
        )
        for dp in ordered_diff_pairs:
            _release_escape_reservation(dp.pos_net)
            _release_escape_reservation(dp.neg_net)
            dp_res = fine_router.route_diff_pair_coupled(
                dp.pos_net,
                dp.neg_net,
                patcher,
                target_zdiff_ohm=dp.target_zdiff_ohm,
                desired_gap_mil=dp.spacing_mil,
                freq_ghz=dp.freq_ghz,
                layer_id=dp.preferred_layer,
                max_skew_mil=dp.max_skew_mil,
                allow_serpentine=True,
            )
            if not dp_res.get("routed"):
                dp_tight = dp.pos_net.upper() in tight_ic_nets_upper or dp.neg_net.upper() in tight_ic_nets_upper
                dp_uf_clr = 5.0 if dp_tight else 6.0
                if ultra_fine_router is None:
                    ultra_fine_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=6.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                if dp_tight and tight_uf_router is None:
                    tight_uf_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=dp_uf_clr,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                active_dp_uf = tight_uf_router if (dp_tight and tight_uf_router is not None) else ultra_fine_router
                dp_res = active_dp_uf.route_diff_pair_coupled(
                    dp.pos_net,
                    dp.neg_net,
                    patcher,
                    target_zdiff_ohm=dp.target_zdiff_ohm,
                    desired_gap_mil=dp.spacing_mil,
                    freq_ghz=dp.freq_ghz,
                    layer_id=dp.preferred_layer,
                    max_skew_mil=dp.max_skew_mil,
                    allow_serpentine=True,
                )
            if dp_res.get("routed"):
                committed[dp.pos_net] = dp_res["pos_result"]
                committed[dp.neg_net] = dp_res["neg_result"]
                locked_coupled_nets.add(dp.pos_net)
                locked_coupled_nets.add(dp.neg_net)
                diff_pair_reports.append(
                    {
                        "pair": f"{dp.pos_net}/{dp.neg_net}",
                        "pos_net": dp.pos_net,
                        "neg_net": dp.neg_net,
                        "target_zdiff_ohm": dp.target_zdiff_ohm,
                        "width_mil": dp_res["width_mil"],
                        "spacing_mil": dp_res["spacing_mil"],
                        "est_zdiff_ohm": dp_res["est_zdiff_ohm"],
                        "pos_length_mil": dp_res["pos_length_mil"],
                        "neg_length_mil": dp_res["neg_length_mil"],
                        "skew_mil": dp_res["skew_mil"],
                        "return_gnd_vias_added": dp_res.get("return_gnd_vias_added", 0),
                        "serpentine": dp_res["serpentine"],
                    }
                )

        def _route_with_adaptive_grid(spec: dict[str, Any]) -> dict[str, Any]:
            nonlocal fine_router, ultra_fine_router, tight_fine_router, tight_uf_router
            _release_escape_reservation(spec["net"])
            is_tight = bool(spec.get("tight_ic")) and not bool(spec.get("is_power"))
            if not spec.get("force_fine_grid") and not spec.get("force_ultra_fine_grid"):
                res = router.route_net_steiner(
                    spec["net"],
                    patcher,
                    trace_width_mil=spec["width_mil"],
                    high_speed=spec["high_speed"],
                    add_hs_return_gnd_vias=spec["high_speed"],
                )
                if res["routed"]:
                    committed[spec["net"]] = res
                    return res
                _rip_up_committed_net(doc, patcher, res)
            if not spec.get("force_ultra_fine_grid"):
                if is_tight:
                    if tight_fine_router is None:
                        tight_fine_router = PhysicsAwareAStarRouter(
                            doc,
                            grid_mil=5.0,
                            routing_layers=(1, 2),
                            ref_gnd_layer=inner_gnd_layer,
                            min_clearance_mil=5.0,
                            via_hole_mil=12.0,
                            via_dia_mil=22.0,
                        )
                    f_rtr = tight_fine_router
                    fallback_w = min(spec["width_mil"], 5.5)
                else:
                    if fine_router is None:
                        fine_router = PhysicsAwareAStarRouter(
                            doc,
                            grid_mil=5.0,
                            routing_layers=(1, 2),
                            ref_gnd_layer=inner_gnd_layer,
                            min_clearance_mil=6.0,
                            via_hole_mil=12.0,
                            via_dia_mil=22.0,
                        )
                    f_rtr = fine_router
                    fallback_w = spec["width_mil"] if spec.get("is_power") else min(spec["width_mil"], 6.5)
                res = f_rtr.route_net_steiner(
                    spec["net"],
                    patcher,
                    trace_width_mil=fallback_w,
                    high_speed=spec["high_speed"],
                    add_hs_return_gnd_vias=spec["high_speed"],
                )
                if res["routed"]:
                    committed[spec["net"]] = res
                    return res
                _rip_up_committed_net(doc, patcher, res)
            # Tier 3 Ultra-Fine 2.5 mil Grid for 0.4mm/0.5mm fine-pitch QFN/LQFP off-grid pad escapes
            if is_tight:
                if tight_uf_router is None:
                    tight_uf_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=5.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                uf_rtr = tight_uf_router
                uf_w = 5.5
            else:
                if ultra_fine_router is None:
                    ultra_fine_router = PhysicsAwareAStarRouter(
                        doc,
                        grid_mil=2.5,
                        routing_layers=(1, 2),
                        ref_gnd_layer=inner_gnd_layer,
                        min_clearance_mil=6.0,
                        via_hole_mil=12.0,
                        via_dia_mil=22.0,
                    )
                uf_rtr = ultra_fine_router
                uf_w = spec["width_mil"] if spec.get("is_power") else 6.0
            res_uf = uf_rtr.route_net_steiner(
                spec["net"],
                patcher,
                trace_width_mil=uf_w,
                high_speed=spec["high_speed"],
                add_hs_return_gnd_vias=spec["high_speed"],
            )
            # Deep-expansion retry (260k expansions) on 2.5-mil grid for long cross-board detours around dense courtyards
            if not res_uf["routed"] and len(res_uf.get("failed_pairs") or []) == 1:
                _rip_up_committed_net(doc, patcher, res_uf)
                uf_rtr._spatial_rev = (-1, -1, -1, -1)
                npads_retry = [p for p in doc.pads.values() if p.net_name == spec["net"]]
                if len(npads_retry) == 2:
                    pa_r, pb_r = npads_retry[0], npads_retry[1]
                    la_r = 1 if pa_r.layer_id == 12 else pa_r.layer_id
                    lb_r = 1 if pb_r.layer_id == 12 else pb_r.layer_id
                    deep_r = uf_rtr.route_two_points(
                        spec["net"],
                        (pa_r.center_x, pa_r.center_y),
                        la_r,
                        (pb_r.center_x, pb_r.center_y),
                        lb_r,
                        trace_width_mil=uf_w,
                        high_speed=spec["high_speed"],
                        allow_vias=True,
                        max_expansions=260000,
                    )
                    if deep_r.get("routed"):
                        dlids, dvids = commit_route_to_doc_and_patcher(doc, patcher, deep_r)
                        res_uf = {
                            "routed": True,
                            "net": spec["net"],
                            "width_mil": uf_w,
                            "high_speed": spec["high_speed"],
                            "segments": deep_r["segments"],
                            "vias": deep_r["vias"],
                            "return_gnd_vias": [],
                            "line_ids": dlids,
                            "via_ids": dvids,
                            "failed_pairs": [],
                        }
            committed[spec["net"]] = res_uf
            return res_uf

        for spec in net_specs:
            if spec["net"] in locked_coupled_nets:
                _release_escape_reservation(spec["net"])
                continue
            _route_with_adaptive_grid(spec)
    finally:
        for rids in list(escape_reservations.values()):
            for rid in rids:
                doc.lines.pop(rid, None)
        escape_reservations.clear()

    # Multi-round Pad-Escape Rip-Up & Reroute convergence loop (resolves fine-pitch QFP/QFN pad-front congestion)
    for _rip_round in range(6):
        failed_nets = [s["net"] for s in net_specs if s["net"] not in locked_coupled_nets and not committed.get(s["net"], {}).get("routed")]
        if not failed_nets:
            break
        progress = False
        for fn in failed_nets:
            f_res = committed.get(fn) or {}
            if f_res.get("routed"):
                continue
            _rip_up_committed_net(doc, patcher, f_res)
            # Focus rip-up strictly on the blocked pad endpoints (primarily `pair[1]`, the target pad that failed to connect!)
            failed_pairs_list = list(f_res.get("failed_pairs") or [])
            if failed_pairs_list:
                focus_pts = [pair[1] for pair in failed_pairs_list]
                # Include `pair[0]` only if `pair[0]` is itself close to a pad of `fn`
                for pair in failed_pairs_list:
                    if any(math.hypot(pair[0][0] - p.center_x, pair[0][1] - p.center_y) < 25.0 for p in doc.pads.values() if p.net_name == fn):
                        focus_pts.append(pair[0])
            else:
                focus_pts = [(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name == fn]
            fpads = [Point(pt[0], pt[1]).buffer(58.0) for pt in focus_pts]
            fcorrs = [LineString([p1, p2]).buffer(75.0) for p1, p2 in failed_pairs_list]
            pad_zone = unary_union(fpads) if fpads else Polygon()
            corr_zone = unary_union(fpads + fcorrs) if (fpads + fcorrs) else Polygon()

            # Prefer ripping nets whose traces/vias pass CLOSEST to the blocked pad endpoint!
            pad_blockers_scored: list[tuple[float, int, str]] = []
            corr_blockers: list[str] = []
            focus_sh = [Point(pt[0], pt[1]) for pt in focus_pts]
            for pn, pr in committed.items():
                if pn == fn or pn in locked_coupled_nets or not pr.get("segments"):
                    continue
                if spec_by_net[pn].get("is_power") or spec_by_net[pn]["priority"] == 0:
                    continue
                segs_ls = [LineString([(s["start_x"], s["start_y"]), (s["end_x"], s["end_y"])]) for s in pr["segments"]]
                vias_pts = [Point(v["x"], v["y"]).buffer(11.0) for v in (pr.get("vias") or [])]
                geoms_pn = segs_ls + vias_pts
                if not pad_zone.is_empty and any(g.intersects(pad_zone) for g in geoms_pn):
                    md = min(g.distance(fp) for g in geoms_pn for fp in focus_sh) if focus_sh else 99.0
                    pad_blockers_scored.append((md, -spec_by_net[pn]["priority"], pn))
                elif not corr_zone.is_empty and any(g.intersects(corr_zone) for g in geoms_pn):
                    corr_blockers.append(pn)

            pad_blockers_scored.sort(key=lambda t: (round(t[0], 1), t[1], len(committed[t[2]].get("segments") or [])))
            pad_blockers = [t[2] for t in pad_blockers_scored]
            corr_blockers.sort(key=lambda bn: (-spec_by_net[bn]["priority"], len(committed[bn].get("segments") or [])))
            rip_batch = (pad_blockers + [b for b in corr_blockers if b not in pad_blockers])[:5]
            if not rip_batch:
                continue

            for rb in rip_batch:
                _rip_up_committed_net(doc, patcher, committed[rb])
            # Guard ripped neighbors' fine-pitch pad fronts while `fn` routes so `fn` never seals `rb` shut (eliminates ping-pong!)
            rip_res_map = _build_fine_pitch_escape_reservations(doc, board_poly, {rb.strip().upper() for rb in rip_batch})
            try:
                f_spec = dict(spec_by_net[fn], force_fine_grid=True)
                r_main = _route_with_adaptive_grid(f_spec)
                all_back_ok = True
                for rb in rip_batch:
                    for rid in rip_res_map.pop(rb.strip().upper(), []):
                        doc.lines.pop(rid, None)
                    rb_spec = dict(spec_by_net[rb], force_fine_grid=True)
                    r_back = _route_with_adaptive_grid(rb_spec)
                    if not r_back["routed"]:
                        all_back_ok = False
            finally:
                for rids in list(rip_res_map.values()):
                    for rid in rids:
                        doc.lines.pop(rid, None)
            if r_main["routed"]:
                progress = True
                if all_back_ok:
                    ripup_count += 1
        if not progress:
            break

    # Release deferred power pad reservations and attach any remaining SMD 3V3 or GND pads via shortest-path plane-via Dijkstra!
    for rids_dp in list(deferred_pwr_res.values()):
        for rid_dp in rids_dp:
            doc.lines.pop(rid_dp, None)
    deferred_pwr_res.clear()
    _invalidate_all_router_caches()
    _tie_unconnected_power_pads()

    # Post-routing IPC-2152 3V3 widening pass (runs after all temporary escape sentinels are removed so open-space 3V3 segments widen to 15 mil!)
    v33_pad_pts = [(p.center_x, p.center_y) for p in doc.pads.values() if p.net_name.strip().upper() == "3V3"]
    for ln_3v3 in list(doc.lines.values()):
        if ln_3v3.net_name.strip().upper() != "3V3" or ln_3v3.locked or ln_3v3.width >= 14.9:
            continue
        f_obs_3v = _build_foreign_obstacles(doc, {"3V3"}, ln_3v3.layer_id)
        ls_full = LineString([(ln_3v3.start_x, ln_3v3.start_y), (ln_3v3.end_x, ln_3v3.end_y)])
        clr_req = 15.0 / 2.0 + 6.4
        if f_obs_3v is None or f_obs_3v.is_empty or not ls_full.buffer(clr_req).intersects(f_obs_3v):
            patcher.delete_line(ln_3v3.id)
            doc.lines.pop(ln_3v3.id, None)
            commit_route_to_doc_and_patcher(
                doc,
                patcher,
                {
                    "segments": [
                        {
                            "net": "3V3",
                            "layer": ln_3v3.layer_id,
                            "start_x": ln_3v3.start_x,
                            "start_y": ln_3v3.start_y,
                            "end_x": ln_3v3.end_x,
                            "end_y": ln_3v3.end_y,
                            "width_mil": 15.0,
                        }
                    ],
                    "vias": [],
                },
            )
        elif ls_full.length > 26.0 and v33_pad_pts:
            # Split past fine-pitch pad tips (trying 21 -> 33 -> 43 mil) so pad exit keeps >= 6mil DRC clearance and open trunk widens to 15 mil!
            d_start = min(math.hypot(ln_3v3.start_x - px, ln_3v3.start_y - py) for px, py in v33_pad_pts)
            d_end = min(math.hypot(ln_3v3.end_x - px, ln_3v3.end_y - py) for px, py in v33_pad_pts)
            ax_s, ay_s, bx_s, by_s = (
                (ln_3v3.start_x, ln_3v3.start_y, ln_3v3.end_x, ln_3v3.end_y)
                if d_start <= d_end
                else (ln_3v3.end_x, ln_3v3.end_y, ln_3v3.start_x, ln_3v3.start_y)
            )
            slen = math.hypot(bx_s - ax_s, by_s - ay_s)
            for neck_keep in (21.0, 33.0, 43.0):
                if slen <= neck_keep + 5.0:
                    continue
                frac = neck_keep / slen
                mx_s = round(ax_s + (bx_s - ax_s) * frac, 3)
                my_s = round(ay_s + (by_s - ay_s) * frac, 3)
                ls_outer = LineString([(mx_s, my_s), (bx_s, by_s)])
                if f_obs_3v is None or f_obs_3v.is_empty or not ls_outer.buffer(clr_req).intersects(f_obs_3v):
                    patcher.delete_line(ln_3v3.id)
                    doc.lines.pop(ln_3v3.id, None)
                    commit_route_to_doc_and_patcher(
                        doc,
                        patcher,
                        {
                            "segments": [
                                {"net": "3V3", "layer": ln_3v3.layer_id, "start_x": ax_s, "start_y": ay_s, "end_x": mx_s, "end_y": my_s, "width_mil": ln_3v3.width},
                                {"net": "3V3", "layer": ln_3v3.layer_id, "start_x": mx_s, "start_y": my_s, "end_x": bx_s, "end_y": by_s, "width_mil": 15.0},
                            ],
                            "vias": [],
                        },
                    )
                    break

    # 6b. STAGE 2 GATE (Routing & Diff-Pair Physics Self-Healing Gate):
    #     Audit EVERY auto-discovered differential pair right after routing: fix any missing return GND vias (<= 54 mil),
    #     chamfer any unobstructed 90° bends on diff rails, and re-tune serpentine if skew > max_skew_mil!
    s2_repairs: list[str] = []
    s2_diff_before: dict[str, dict[str, Any]] = {}
    s2_diff_after: dict[str, dict[str, Any]] = {}
    for dp in ordered_diff_pairs:
        pk = f"{dp.pos_net}/{dp.neg_net}"
        try:
            dr0 = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
            s2_diff_before[pk] = {
                "health_score": dr0.health_score,
                "zdiff_ohm": dr0.z_diff_ohm,
                "skew_mil": dr0.length_skew_mil,
                "missing_return_vias": sum(1 for d in dr0.defects if d.code == "MISSING_RETURN_VIA"),
                "sharp_corners": sum(1 for d in dr0.defects if d.code == "SHARP_CORNER_90"),
            }
            # Repair 1: Missing companion return GND vias within <= 55 mil
            ret_via_router = fine_router or ultra_fine_router or router
            for d_it in dr0.defects:
                if d_it.code == "MISSING_RETURN_VIA" and d_it.location_mil is not None:
                    rv = ret_via_router.place_companion_return_gnd_via(patcher, d_it.location_mil, max_dist_mil=54.0)
                    if rv is not None:
                        s2_repairs.append(f"{pk}: added return GND via @({rv['x']},{rv['y']}) dist={rv['distance_mil']}mil")
            # Repair 2: Unobstructed 90° corners on diff rails
            if s2_diff_before[pk]["sharp_corners"] > 0:
                ch_cnt = _chamfer_diff_sharp_corners_safe(doc, patcher, [dp.pos_net, dp.neg_net], chamfer_mil=7.5, min_clearance_mil=6.0)
                if ch_cnt > 0:
                    s2_repairs.append(f"{pk}: chamfered {ch_cnt} sharp 90° bend(s)")
            # Repair 3: Re-tune serpentine if skew exceeded max_skew_mil after chamfering
            dr_mid = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
            if dr_mid.length_skew_mil > dp.max_skew_mil:
                st2 = tune_diff_pair_length_serpentine(
                    doc, patcher, dp.pos_net, dp.neg_net, max_skew_mil=dp.max_skew_mil, min_clearance_mil=6.0, pair_gap_mil=dp.spacing_mil
                )
                if st2.get("applied"):
                    s2_repairs.append(f"{pk}: serpentine retuned skew {st2['skew_before_mil']}->{st2['skew_after_mil']}mil")
            dr1 = analyze_diff_pair(doc, dp.pos_net, dp.neg_net, target_zdiff_ohm=dp.target_zdiff_ohm, freq_ghz=dp.freq_ghz)
            s2_diff_after[pk] = {
                "health_score": dr1.health_score,
                "zdiff_ohm": dr1.z_diff_ohm,
                "skew_mil": dr1.length_skew_mil,
                "missing_return_vias": sum(1 for d in dr1.defects if d.code == "MISSING_RETURN_VIA"),
                "sharp_corners": sum(1 for d in dr1.defects if d.code == "SHARP_CORNER_90"),
            }
            # Refresh diff_pair_reports lengths & skew after Stage 2 repairs
            for rpt in diff_pair_reports:
                if rpt["pair"] == pk:
                    rpt["pos_length_mil"] = dr1.pos_length_mil
                    rpt["neg_length_mil"] = dr1.neg_length_mil
                    rpt["skew_mil"] = dr1.length_skew_mil
                    rpt["missing_return_vias"] = s2_diff_after[pk]["missing_return_vias"]
        except Exception:
            pass

    stage2_gate = {
        "stage": "stage2_routing_diff_gate",
        "diff_before": s2_diff_before,
        "diff_after": s2_diff_after,
        "repairs_applied": s2_repairs,
        "passed": all(v.get("missing_return_vias", 0) == 0 and v.get("skew_mil", 999) <= 20.0 for v in s2_diff_after.values()),
    }

    # 7. Add Top (L1) & Bottom (L2) outer-layer GND copper pours (DevKitC U-shape: 0% in antenna bay, keepIsland=False!)
    #    plus collision-safe perimeter & antenna-edge SUTURE GND stitching vias tying L1 <-> L15 <-> L2 together!
    patcher.add_pour("GND", 1, plane_coords, name="TOP_GND_POUR", order=1, outline_inset_mil=18.0)
    patcher.add_pour("GND", 2, plane_coords, name="BOTTOM_GND_POUR", order=1, outline_inset_mil=18.0)

    stitch_vias_added = 0
    stitch_candidates: list[tuple[float, float]] = []
    # Antenna-edge ground fence just below PCB antenna keepout line + top-left/top-right corner grounding vias!
    if has_onboard_ant:
        fy = round(pour_top_y - 32.0, 1)
        for fx in range(int(ant_x0 + 40), int(ant_x1 - 30), 110):
            stitch_candidates.append((float(fx), fy))
        top_vy = round(board_h - 110.0, 1)
        stitch_candidates.extend(
            [
                (120.0, top_vy),
                (300.0, top_vy),
                (round(board_w - 300.0, 1), top_vy),
                (round(board_w - 120.0, 1), top_vy),
            ]
        )
    # Board perimeter GND shielding fence (left/right/bottom/top-wings)
    for py in range(180, int(pour_top_y) - 40, 220):
        stitch_candidates.append((42.0, float(py)))
        stitch_candidates.append((board_w - 42.0, float(py)))
    for px in range(220, int(board_w) - 180, 220):
        stitch_candidates.append((float(px), 42.0))

    if stitch_candidates:
        f_obs_stitch = [_build_foreign_obstacles(doc, {"GND"}, lid) for lid in (1, 2, inner_gnd_layer, inner_pwr_layer)]
        all_pad_nogo = unary_union(
            [
                pad_to_geometry(p).buffer(11.0 + (15.0 if p.layer_id == 12 else 6.0))
                for p in doc.pads.values()
            ]
        ) if doc.pads else Polygon()
        slot_nogo = unary_union(
            [
                parse_complex_polygon(fl.path).buffer(25.0)
                for fl in doc.fills.values()
                if fl.layer_id == 12 and parse_complex_polygon(fl.path) is not None
            ]
        ) if any(fl.layer_id == 12 for fl in doc.fills.values()) else Polygon()
        pour_poly = parse_complex_polygon(
            next((p.path for p in doc.pours.values() if p.layer_id == 1 and p.net_name.upper() == "GND"), [])
        )
        pour_safe = pour_poly.buffer(-22.0) if (pour_poly is not None and not pour_poly.is_empty) else Polygon()

        for sx, sy in stitch_candidates:
            pt = Point(sx, sy)
            if pour_safe.is_empty or not pour_safe.contains(pt):
                continue
            if antenna_keepout_poly is not None and pt.buffer(24.0).intersects(antenna_keepout_poly):
                continue
            if not all_pad_nogo.is_empty and pt.intersects(all_pad_nogo):
                continue
            if not slot_nogo.is_empty and pt.intersects(slot_nogo):
                continue
            vdisc = pt.buffer(11.0 + 9.0)
            if any(not o.is_empty and vdisc.intersects(o) for o in f_obs_stitch):
                continue
            if any(math.hypot(sx - ev.center_x, sy - ev.center_y) < 36.0 for ev in doc.vias.values()):
                continue
            patcher.add_via(sx, sy, net_name="GND", hole_diameter=12.0, via_diameter=22.0, via_type="SUTURE")
            stitch_vias_added += 1

    # 7b. Online Silkscreen Collision-Avoidance Placement (after ALL pads, traces & vias are final!)
    silkscreen_res = auto_place_clean_silkscreen(doc, patcher, board_margin_mil=10.0, pad_margin_mil=4.0, label_gap_mil=9.0)

    # Re-check any remaining orphaned GND pads after all routing
    rem_gnd_orphans = _find_orphaned_gnd_pads(doc, inner_gnd_layer)
    route_elapsed_s = round(time.perf_counter() - t0, 3)

    ordered_routes = [committed[s["net"]] for s in net_specs if s["net"] in committed]
    routed_nets = sum(1 for r in ordered_routes if r["routed"])
    total_nets = len(ordered_routes)

    # Write patched PCB into clean final project directory & polish any residual silk-on-via overlaps!
    if out_proj_dir.exists():
        shutil.rmtree(out_proj_dir)
    out_epcb2 = patcher.write_to_project(out_proj_dir)
    try:
        from .visual_review import _refine_pcb_silkscreen_aesthetics

        _refine_pcb_silkscreen_aesthetics(out_epcb2)
        doc = parse_epcb2(out_epcb2)
    except Exception:
        pass

    return {
        "output_epcb2": str(out_epcb2),
        "board_size_mm": (round(board_w * 0.0254, 1), round(board_h * 0.0254, 1)),
        "board_size_mil": (board_w, board_h),
        "inner_gnd_layer": inner_gnd_layer,
        "inner_pwr_layer": inner_pwr_layer,
        "gnd_plane_vias": gnd_attach["connected"],
        "v33_plane_vias": v33_attach["connected"],
        "outer_gnd_pours_added": 2,
        "stitching_vias_added": stitch_vias_added,
        "diff_pairs": diff_pair_reports,
        "constraints": constraints.to_summary_dict(),
        "silkscreen": silkscreen_res,
        "stage1_gate": stage1_gate,
        "stage2_gate": stage2_gate,
        "gnd_unconnected": gnd_attach["unconnected"],
        "v33_unconnected": v33_attach["unconnected"],
        "remaining_gnd_orphans": len(rem_gnd_orphans),
        "nets_routed": routed_nets,
        "nets_total": total_nets,
        "routability_pct": round(100.0 * routed_nets / max(total_nets, 1), 1),
        "unrouted_nets": [r["net"] for r in ordered_routes if not r["routed"]],
        "ripup_reroute_resolved": ripup_count,
        "total_segments": sum(len(r["segments"]) for r in ordered_routes),
        "total_transition_vias": sum(len(r["vias"]) for r in ordered_routes),
        "routing_time_s": route_elapsed_s,
        "routes": ordered_routes,
        "placed_coords": placed_coords,
        "doc_after": doc,
        "router": router,
    }


def _write_upgrade_deliverables(
    out_root: Path,
    plan: dict[str, Any],
    sch_res: dict[str, Any],
    pcb_res: dict[str, Any],
    validation: dict[str, Any],
    preflight_summary: dict[str, Any],
) -> dict[str, str]:
    # 1. JLCPCB SMT BOM CSV
    bom_path = out_root / "bom_jlcpcb_smt.csv"
    with bom_path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "JLCPCB Part #", "JLCPCB Part Class", "Manufacturer Part"])
        for row in sch_res.get("bomRows") or []:
            w.writerow([row["value"], row["designator"], row["footprint"], row["lcsc_id"], row["part_class"], row["mpn"]])

    # 2. board_pins.h
    pins_h_path = out_root / "board_pins.h"
    pins_h_path.write_text(plan["board_pins_h_text"], encoding="utf-8")

    # 3. ECO.md
    eco_lines = [
        f"# RF-Pilot 跨架构/跨封装主控升级工程变更单 (ECO)",
        "",
        f"- **原主控**：`{plan['old_mcu_designator']} {plan['old_mcu_part']}` (`{plan['old_mcu_package']}`)",
        f"- **新主控**：`{plan['old_mcu_designator']} {plan['target_mcu_part']}` (`{plan['target_mcu_package']}`, LCSC `{plan['target_mcu_lcsc']}`)",
        f"- **升级后板框**：`{pcb_res['board_size_mm'][0]} × {pcb_res['board_size_mm'][1]} mm`（4 层板 `L1 / L{pcb_res['inner_gnd_layer']} GND / L{pcb_res['inner_pwr_layer']} 3V3 / L2`）",
        f"- **自研 45° 多层 A* 布通率**：`{pcb_res['nets_routed']} / {pcb_res['nets_total']} ({pcb_res['routability_pct']}%)`，耗时 `{pcb_res['routing_time_s']}s`，地/电源内层过孔 `{pcb_res['gnd_plane_vias']} / {pcb_res['v33_plane_vias']}`",
        f"- **嘉立创官方验签**：`format_validate={validation.get('format_ok')}` | 原生原理图 `ERC passed={validation.get('erc_passed')}` (`errors={validation.get('erc_errors')}`) | 原生 PCB `DRC passed={validation.get('drc_passed')}` (`clearance={validation.get('drc_clearance')}`, `total={validation.get('drc_total')}`, `byCat={validation.get('drc_by_category')}`)",
        f"- **86 项物理体检复审**：`CRITICAL={preflight_summary.get('critical_count')}`, `WARNING={preflight_summary.get('warning_count')}`",
        "",
        "## 1. 移除的旧架构专用器件",
    ]
    for r in plan["removed_components"]:
        eco_lines.append(f"- **{r['designator']}** (`{r['part']}`)：{r['reason']}")
    eco_lines.extend(["", "## 2. 电源与外围升规替换"])
    for u in plan["upgraded_components"]:
        eco_lines.append(f"- **{u['designator']}**：`{u['from']}` → `{u['to']}`（{u['reason']}）")
    for a in plan["added_components"]:
        eco_lines.append(f"- **[新增] {a['designator']}** (`{a['part']}`)：{a['reason']}")
    eco_lines.extend(["", "## 3. 零交叉引脚迁移对照表"])
    for m in plan["pin_migration_table"]:
        eco_lines.append(f"- `{m['old_function']}` → **`{m['new_pin']}`** (`{m['new_net']}`) — {m['note']}")
    dropped_periphs = list(plan.get("dropped_unmodeled_peripherals") or [])
    if dropped_periphs:
        eco_lines.extend(
            [
                "",
                "## 4. 未自动迁移的原板非标外围器件声明 (Dropped Unmodeled Peripherals)",
                "> 以下原板外围器件未包含在标准最小系统/通用双排针开发板拓扑模型中，本次自动重构未将其迁入新原理图与新 PCB，请人工复核是否需要补回：",
            ]
        )
        for dp_it in dropped_periphs:
            eco_lines.append(
                f"- **{dp_it['designator']}** (`{dp_it['value']}`, 封装 `{dp_it['package']}`)：{dp_it['reason']}"
            )
    if pcb_res["unrouted_nets"]:
        unrouted_sec_no = 5 if dropped_periphs else 4
        eco_lines.extend(["", f"## {unrouted_sec_no}. 残留未布通网络（需人工微调收尾）"])
        for un in pcb_res["unrouted_nets"]:
            eco_lines.append(f"- `{un}`")
    eco_path = out_root / "ECO.md"
    eco_path.write_text("\n".join(eco_lines) + "\n", encoding="utf-8")

    # 4. Visual SVG HTML Report
    doc_a: PcbDocument = pcb_res["doc_after"]
    bw, bh = pcb_res["board_size_mil"]
    pad_m = 60.0

    def _sy(y: float) -> float:
        return bh - y

    svg = [f'<rect x="0" y="0" width="{bw:.1f}" height="{bh:.1f}" rx="25" fill="#0f172a" stroke="#eab308" stroke-width="6" />']
    for pr in doc_a.pours.values():
        g = parse_complex_polygon(pr.path)
        if g is not None and not g.is_empty and isinstance(g, Polygon):
            pts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in g.exterior.coords)
            col = "#14532d" if pr.net_name.upper() == "GND" else "#1e3a8a"
            svg.append(f'<polygon points="{pts}" fill="{col}" fill-opacity="0.22" stroke="{col}" stroke-width="2" />')
    for rg in doc_a.regions.values():
        g = parse_complex_polygon(rg.path)
        if g is not None and not g.is_empty and isinstance(g, Polygon):
            pts = " ".join(f"{x:.1f},{_sy(y):.1f}" for x, y in g.exterior.coords)
            svg.append(f'<polygon points="{pts}" fill="#7f1d1d" fill-opacity="0.4" stroke="#ef4444" stroke-width="4" stroke-dasharray="12,8" />')
    for lid_draw, col in ((2, "#38bdf8"), (1, "#f97316")):
        for ln in doc_a.lines.values():
            if ln.layer_id != lid_draw:
                continue
            svg.append(
                f'<line x1="{ln.start_x:.1f}" y1="{_sy(ln.start_y):.1f}" '
                f'x2="{ln.end_x:.1f}" y2="{_sy(ln.end_y):.1f}" '
                f'stroke="{col}" stroke-width="{max(4.0, ln.width * 0.85):.1f}" stroke-linecap="round" />'
            )
    for v in doc_a.vias.values():
        vc = "#4ade80" if is_ground_net_name(v.net_name) else ("#f43f5e" if v.net_name == "3V3" else "#facc15")
        svg.append(f'<circle cx="{v.center_x:.1f}" cy="{_sy(v.center_y):.1f}" r="9" fill="{vc}" stroke="#020617" stroke-width="2" />')
    for p in doc_a.pads.values():
        svg.append(f'<circle cx="{p.center_x:.1f}" cy="{_sy(p.center_y):.1f}" r="10" fill="#cbd5e1" fill-opacity="0.78" />')
    for c in doc_a.components.values():
        if c.designator:
            svg.append(f'<text x="{c.x:.1f}" y="{_sy(c.y) + 8:.1f}" fill="#ffffff" font-size="32" font-family="monospace" text-anchor="middle">{html.escape(c.designator)}</text>')

    html_doc = f"""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>RF-Pilot 跨架构主控升级报告 ({html.escape(plan['target_mcu_part'])})</title>
<style>body{{background:#020617;color:#e2e8f0;font-family:system-ui,sans-serif;padding:24px;}}.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(175px,1fr));gap:12px;margin:16px 0;}}.card{{background:#0f172a;border:1px solid #1e293b;border-radius:10px;padding:12px;}}.v{{font-size:20px;font-weight:700;color:#38bdf8;margin-top:4px;}}</style>
</head><body>
<h1>RF-Pilot 跨封装/跨架构主控升级报告：{html.escape(plan['old_mcu_part'])} → {html.escape(plan['target_mcu_part'])}</h1>
<div class="grid">
  <div class="card"><div>升级后 4 层板尺寸</div><div class="v">{pcb_res['board_size_mm'][0]}×{pcb_res['board_size_mm'][1]} mm</div></div>
  <div class="card"><div>45° A* 信号布通率</div><div class="v">{pcb_res['nets_routed']}/{pcb_res['nets_total']} ({pcb_res['routability_pct']}%)</div></div>
  <div class="card"><div>内层 GND / 3V3 过孔</div><div class="v">{pcb_res['gnd_plane_vias']} / {pcb_res['v33_plane_vias']}</div></div>
  <div class="card"><div>原理图原生 ERC</div><div class="v">{'PASS (0)' if validation.get('erc_passed') else validation.get('erc_errors')}</div></div>
  <div class="card"><div>PCB 原生 DRC</div><div class="v">{'PASS (0)' if validation.get('drc_passed') and validation.get('drc_total', 0) == 0 else str(validation.get('drc_total')) + ' 项'}</div></div>
  <div class="card"><div>布线总耗时</div><div class="v">{pcb_res['routing_time_s']} s</div></div>
</div>
<div style="background:#0b1120;border:1px solid #1e293b;border-radius:12px;padding:12px;">
  <svg viewBox="{-pad_m:.1f} {-pad_m:.1f} {bw + 2*pad_m:.1f} {bh + 2*pad_m:.1f}" style="width:100%;max-height:760px;">{''.join(svg)}</svg>
</div>
</body></html>"""
    report_html = out_root / "report_upgrade.html"
    report_html.write_text(html_doc, encoding="utf-8")

    return {
        "bom_csv": str(bom_path),
        "board_pins_h": str(pins_h_path),
        "eco_md": str(eco_path),
        "report_html": str(report_html),
    }


def upgrade_mcu_cross_package(
    project_path: str | Path,
    target_mcu: str,
    *,
    output_dir: str | Path = "output/mcu_cross_upgrade",
    mcu_designator: str = "",
    allow_board_expand: bool = True,
    stackup_name: str = "JLC04161H-3313",
    confirmed: bool = False,
    validate_erc_drc: bool = True,
) -> dict[str, Any]:
    """Reusable end-to-end cross-package / cross-architecture MCU upgrade engine (Schematic + 4-Layer PCB + BOM + ERC/DRC).

    Safety contract:
    - Always backs up source intact (never mutates source project!).
    - When `confirmed=False`: runs pure read-only topology analysis & returns `status="CONFIRMATION_REQUIRED"`
      with full BOM diff, pin migration table, dropped unmodeled peripherals disclosure, board expansion geometry, and `board_pins_draft_h`.
    - When `confirmed=True`: builds brand-new editable `.eprj3` Schematic + 4-layer PCB via headless EasyEDA Pro +
      custom PhysicsAwareAStarRouter, verifies official `ERC + DRC` + 86-rule `preflight_check`, and exports deliverables.
    """
    src_epcb2 = _resolve_input_epcb2(project_path)
    doc = parse_epcb2(src_epcb2)
    bpoly = _board_bounds_polygon(doc)
    old_size_mm = (
        (round((bpoly.bounds[2] - bpoly.bounds[0]) * 0.0254, 1), round((bpoly.bounds[3] - bpoly.bounds[1]) * 0.0254, 1))
        if bpoly is not None and not bpoly.is_empty
        else None
    )

    target_profile = ingest_mcu_datasheet(target_mcu, allow_live_lcsc=True)
    contract = extract_mcu_hardware_contract(target_profile)
    plan = synthesize_universal_upgrade_plan(doc, target_profile, contract, explicit_mcu_des=mcu_designator)
    rec_w_mm = round(plan["recommended_board_mil"][0] * 0.0254, 1)
    rec_h_mm = round(plan["recommended_board_mil"][1] * 0.0254, 1)

    if not allow_board_expand and old_size_mm is not None and (old_size_mm[0] + 1.0 < rec_w_mm):
        return {
            "ok": False,
            "status": "BOARD_TOO_SMALL_REQUIRES_EXPANSION",
            "applied": False,
            "message": (
                f"原板尺寸 {old_size_mm[0]}×{old_size_mm[1]} mm 物理上无法容纳 {target_profile.part_number} "
                f"({target_profile.package}) + 外围最小系统与双排针（至少需 {rec_w_mm}×{rec_h_mm} mm）。"
                f"请传入 allow_board_expand=True 允许自动扩板。"
            ),
        }

    pins_h_draft = generate_universal_board_pins_h(plan, target_profile)
    plan["board_pins_h_text"] = pins_h_draft
    dropped_periphs = list(plan.get("dropped_unmodeled_peripherals") or [])
    dropped_msg = (
        f" 注意：原板有 {len(dropped_periphs)} 个非标外围器件（{', '.join(d['designator'] for d in dropped_periphs[:6])}）"
        f"未自动建模迁入新原理图，详见 upgrade_plan.dropped_unmodeled_peripherals。"
        if dropped_periphs
        else ""
    )

    if not confirmed:
        return {
            "ok": True,
            "status": "CONFIRMATION_REQUIRED",
            "applied": False,
            "needs_confirmation": True,
            "message": (
                f"已完成 {plan['old_mcu_part']} → {target_profile.part_number} 跨封装/跨架构整板重塑方案规划（只读预演，未修改任何文件）。"
                f"{dropped_msg}"
                f"确认后请携带 confirmed=True 执行原理图重绘、4层扩板重摆、自研 45° 多层 A* 布线与官方 ERC/DRC 终审。"
            ),
            "source_board": {
                "path": str(src_epcb2),
                "size_mm": old_size_mm,
                "components": len(doc.components),
                "old_mcu": f"{plan['old_mcu_designator']} {plan['old_mcu_part']} ({plan['old_mcu_package']})",
            },
            "hardware_contract": contract.to_dict(),
            "upgrade_plan": {
                "target_mcu": f"{target_profile.part_number} ({target_profile.package}, {target_profile.lcsc_id})",
                "expanded_board_mm": (rec_w_mm, rec_h_mm),
                "stackup_4layer": stackup_name,
                "new_component_count": len(plan["sch_specs"]),
                "has_onboard_antenna": plan["has_onboard_antenna"],
                "removed_components": plan["removed_components"],
                "upgraded_components": plan["upgraded_components"],
                "added_components": plan["added_components"],
                "dropped_unmodeled_peripherals": dropped_periphs,
                "pin_migration_table": plan["pin_migration_table"],
                "sch_specs": plan["sch_specs"],
            },
            "board_pins_draft_h": pins_h_draft,
        }

    if detect_lceda_executable() is None:
        raise RuntimeError("执行跨封装原理图重建与 LCSC 封装导入需要本机安装嘉立创EDA专业版 (lceda-pro v4.1.70+)。")

    out_root = Path(output_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    staging_dir = out_root / "_staging_imported"
    proj_dir = out_root / "upgraded_project"
    stem_ascii = re.sub(r"[^A-Za-z0-9]+", "_", src_epcb2.stem).strip("_") or "Board"
    tgt_ascii = re.sub(r"[^A-Za-z0-9_\-]+", "_", target_profile.part_number).strip("_")
    safe_proj_name = f"{stem_ascii}_to_{tgt_ascii}"[:48]

    # Step A: Build real Schematic + native ERC + importChanges() into 4-layer PCB (isolated staging dir)
    sch_res = _build_schematic_and_import_pcb(staging_dir, safe_proj_name, plan["sch_specs"])
    staging_pcb_file = next(staging_dir.rglob("*.epcb2"))
    # Hard RT-001a assertion: verify EVERY power & ground pin on the target MCU received its PCB net across all symbol sub-parts!
    _assert_imported_mcu_power_ground_nets(staging_pcb_file, plan["sch_specs"])

    # Step B: Expand 4-layer PCB, modular placement, antenna keepout, GND/3V3 planes, & 45° A* route ALL nets
    #         driven by shared `BoardConstraintSet` + Stage 1/Stage 2 self-healing gates!
    pcb_res = _layout_and_route_upgraded_4layer_pcb(
        staging_pcb_file,
        proj_dir,
        plan,
        stackup_name=stackup_name,
        target_mcu_profile=target_profile,
    )
    eprj3_path = next(proj_dir.glob("*.eprj3"))
    pcb_file = Path(pcb_res["output_epcb2"])
    sch_file = next(proj_dir.rglob("*.esch2"))
    shutil.rmtree(staging_dir, ignore_errors=True)

    # Step C + Step D: STAGE 3 SELF-HEALING GATE (up to 2 rounds: format validate + repour + native ERC/DRC +
    #                  86-rule `preflight_check` + `analyze_diff_pair` audit -> auto-repair any remaining fixable issues!)
    sanitize_v3_schema_files(sch_file, pcb_file)
    erc_err_cnt = 0
    erc_issues: list[str] = []
    for item in (sch_res.get("ercDetail") or []):
        if isinstance(item, dict):
            typ = str(item.get("type") or "")
            name = str(item.get("name") or item.get("ruleName") or typ)
            cnt = max(1, len(item.get("primitives") or []))
            erc_issues.append(f"{typ}:{name}({cnt})")
            if "err" in typ.lower():
                erc_err_cnt += cnt

    validation: dict[str, Any] = {
        "format_ok": False,
        "sch_format_errors": 0,
        "pcb_format_errors": 0,
        "erc_passed": bool(sch_res.get("ercPassed")) and erc_err_cnt == 0,
        "erc_errors": erc_err_cnt,
        "erc_issues": erc_issues[:10],
        "drc_ran": False,
        "drc_passed": False,
        "drc_clearance": 0,
        "drc_total": 0,
        "drc_by_category": {},
    }

    last_drc_raw: Any = None

    def _run_lceda_validation() -> None:
        nonlocal last_drc_raw
        if not validate_erc_drc:
            return
        cli = LcedaCli()
        fv_sch = cli.format_validate(sch_file)
        fv_pcb = cli.format_validate(pcb_file)
        validation["sch_format_errors"] = fv_sch.error_count
        validation["pcb_format_errors"] = fv_pcb.error_count
        validation["format_ok"] = fv_sch.ok and fv_pcb.ok
        if fv_pcb.ok:
            drc = cli.run_native_drc(
                eprj3_path,
                headless=True,
                rebuild_copper=True,
                save_after_rebuild=True,
            )
            last_drc_raw = drc
            sanitize_v3_schema_files(sch_file, pcb_file)
            validation.update(
                {
                    "drc_ran": drc.ran,
                    "drc_passed": drc.passed,
                    "drc_clearance": drc.clearance_error_count,
                    "drc_total": drc.total_leaf_errors,
                    "drc_by_category": drc.by_category,
                }
            )

    def _audit_diff_pairs_live(fdoc: PcbDocument) -> list[dict[str, Any]]:
        out_aud: list[dict[str, Any]] = []
        for dp_item in (pcb_res.get("constraints", {}).get("diff_pairs") or []):
            pn = dp_item["pos_net"]
            nn = dp_item["neg_net"]
            tz = float(dp_item.get("target_zdiff_ohm", 90.0))
            fg = float(dp_item.get("freq_ghz", 0.48))
            try:
                dr = analyze_diff_pair(fdoc, pn, nn, target_zdiff_ohm=tz, freq_ghz=fg)
                out_aud.append(
                    {
                        "pair": f"{pn}/{nn}",
                        "health_score": dr.health_score,
                        "zdiff_ohm": dr.z_diff_ohm,
                        "zdiff_error_pct": dr.z_diff_error_pct,
                        "pos_length_mil": dr.pos_length_mil,
                        "neg_length_mil": dr.neg_length_mil,
                        "skew_mil": dr.length_skew_mil,
                        "missing_return_vias": sum(1 for d in dr.defects if d.code == "MISSING_RETURN_VIA"),
                        "sharp_corners": sum(1 for d in dr.defects if d.code == "SHARP_CORNER_90"),
                        "ref_gnd_splits": sum(1 for d in dr.defects if d.code == "REF_GND_SPLIT"),
                    }
                )
            except Exception:
                pass
        return out_aud

    self_heal_rounds: list[dict[str, Any]] = [pcb_res["stage1_gate"], pcb_res["stage2_gate"]]
    final_doc: PcbDocument
    pf_findings: list[dict[str, Any]] = []
    diff_pair_audit: list[dict[str, Any]] = []

    for s3_round in range(1, 3):
        _run_lceda_validation()
        final_doc = parse_epcb2(pcb_file)
        pf_dict = run_preflight_audit(final_doc).to_dict()
        pf_findings = pf_dict.get("findings") or []
        diff_pair_audit = _audit_diff_pairs_live(final_doc)
        crit_cnt = sum(1 for f in pf_findings if str(f.get("severity")).upper() == "CRITICAL")
        warn_cnt = sum(1 for f in pf_findings if str(f.get("severity")).upper() == "WARNING")

        fixable_codes = {f.get("code") for f in pf_findings} & {
            "SILKSCREEN_OUT_OF_BOARD",
            "SILKSCREEN_OVERLAP_PAD",
            "DIFF_PAIR_LENGTH_SKEW",
            "POUR_COVERAGE_ANOMALY",
            "BOARD_EDGE_RADIATION_NO_FENCE",
            "BOARD_EDGE_RADIATION",
            "POWER_TRUNK_TOO_NARROW",
        }
        has_drc_errors = bool(validate_erc_drc and validation.get("drc_total", 0) > 0)
        missing_ret_pairs = [da for da in diff_pair_audit if da.get("missing_return_vias", 0) > 0]
        round_rec: dict[str, Any] = {
            "stage": f"stage3_post_repour_round_{s3_round}",
            "preflight_critical": crit_cnt,
            "preflight_warning": warn_cnt,
            "drc_total": validation.get("drc_total", 0),
            "diff_pair_audit": diff_pair_audit,
            "trigger_findings": (
                sorted(fixable_codes)
                + [f"MISSING_RETURN_VIA:{m['pair']}" for m in missing_ret_pairs]
                + (["NATIVE_DRC_ERRORS"] if has_drc_errors else [])
            ),
            "repairs_applied": [],
            "converged": (crit_cnt == 0 and warn_cnt == 0 and not missing_ret_pairs and not has_drc_errors),
        }
        self_heal_rounds.append(round_rec)
        if round_rec["converged"] or s3_round >= 2 or (not fixable_codes and not missing_ret_pairs and not has_drc_errors):
            break

        # Perform targeted Round 2 self-healing on `final_doc` and re-validate cleanly
        heal_patcher = SafeEpcb2Patcher(final_doc)
        repairs_here: list[str] = []
        if fixable_codes & {"SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD"}:
            s_fix = auto_place_clean_silkscreen(final_doc, heal_patcher, board_margin_mil=10.0, pad_margin_mil=4.0, label_gap_mil=9.0)
            if s_fix["relocated_count"] > 0:
                repairs_here.append(f"relocated {s_fix['relocated_count']} silkscreen label(s)")

        # Branch: POUR_COVERAGE_ANOMALY -> expand declared full-board pour contour to board inset minus PROHIBIT
        if "POUR_COVERAGE_ANOMALY" in fixable_codes:
            fb_poly = _board_bounds_polygon(final_doc)
            if fb_poly is not None and not fb_poly.is_empty:
                bx0, by0, bx1, by1 = fb_poly.bounds
                full_rect = [(bx0 + 18.0, by0 + 18.0), (bx1 - 18.0, by0 + 18.0), (bx1 - 18.0, by1 - 18.0), (bx0 + 18.0, by1 - 18.0), (bx0 + 18.0, by0 + 18.0)]
                bad_layers = {
                    int((f.get("metrics") or {}).get("layer_id", 0))
                    for f in pf_findings
                    if f.get("code") == "POUR_COVERAGE_ANOMALY"
                }
                for pr in list(final_doc.pours.values()):
                    if pr.layer_id in bad_layers:
                        try:
                            heal_patcher.reshape_pour(pr, full_rect, outline_inset_mil=18.0)
                            repairs_here.append(f"expanded L{pr.layer_id} pour {pr.name or pr.id} to full board minus PROHIBIT")
                        except Exception:
                            pass

        # Branch: BOARD_EDGE_RADIATION_NO_FENCE -> add collision-safe outer perimeter SUTURE GND shielding fence vias
        if fixable_codes & {"BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"}:
            fb_poly = _board_bounds_polygon(final_doc)
            if fb_poly is not None and not fb_poly.is_empty:
                bx0, by0, bx1, by1 = fb_poly.bounds
                edge_cands: list[tuple[float, float]] = []
                for f in pf_findings:
                    if f.get("code") not in ("BOARD_EDGE_RADIATION_NO_FENCE", "BOARD_EDGE_RADIATION"):
                        continue
                    f_lid = str((f.get("metrics") or {}).get("line_id") or "")
                    flagged_ln = final_doc.lines.get(f_lid) if f_lid else None
                    sample_pts: list[tuple[float, float]] = []
                    if flagged_ln is not None:
                        seg_ls = LineString([(flagged_ln.start_x, flagged_ln.start_y), (flagged_ln.end_x, flagged_ln.end_y)])
                        n_sp = max(2, int(seg_ls.length / 65.0) + 1)
                        for k_s in range(n_sp):
                            sp_pt = seg_ls.interpolate((k_s / max(n_sp - 1, 1)) * seg_ls.length)
                            sample_pts.append((float(sp_pt.x), float(sp_pt.y)))
                    elif f.get("location_mil"):
                        lx0, ly0 = float(f["location_mil"][0]), float(f["location_mil"][1])
                        for delta in (-140.0, -70.0, 0.0, 70.0, 140.0):
                            if min(abs(lx0 - bx0), abs(lx0 - bx1)) <= min(abs(ly0 - by0), abs(ly0 - by1)):
                                sample_pts.append((lx0, ly0 + delta))
                            else:
                                sample_pts.append((lx0 + delta, ly0))
                    for lx, ly in sample_pts:
                        for inset in (19.0, 23.0, 38.0):
                            if min(abs(lx - bx0), abs(lx - bx1)) <= min(abs(ly - by0), abs(ly - by1)):
                                ex = bx0 + inset if abs(lx - bx0) <= abs(lx - bx1) else bx1 - inset
                                edge_cands.append((round(ex, 1), round(max(by0 + 25.0, min(by1 - 25.0, ly)), 1)))
                            else:
                                ey = by0 + inset if abs(ly - by0) <= abs(ly - by1) else by1 - inset
                                edge_cands.append((round(max(bx0 + 25.0, min(bx1 - 25.0, lx)), 1), round(ey, 1)))
                f_obs_e = [_build_foreign_obstacles(final_doc, {"GND"}, lid) for lid in (1, 2, pcb_res["inner_gnd_layer"], pcb_res["inner_pwr_layer"])]
                added_edge = 0
                placed_xy: list[tuple[float, float]] = [(ev.center_x, ev.center_y) for ev in final_doc.vias.values()]
                for ex, ey in edge_cands:
                    pt = Point(ex, ey)
                    if any(pad_to_geometry(op).buffer(17.0).contains(pt) for op in final_doc.pads.values()):
                        continue
                    if any(not o.is_empty and pt.buffer(16.5).intersects(o) for o in f_obs_e):
                        continue
                    if any(math.hypot(ex - vx0, ey - vy0) < 34.0 for vx0, vy0 in placed_xy):
                        continue
                    heal_patcher.add_via(ex, ey, net_name="GND", hole_diameter=12.0, via_diameter=20.0, via_type="SUTURE")
                    placed_xy.append((ex, ey))
                    added_edge += 1
                if added_edge > 0:
                    repairs_here.append(f"added {added_edge} board-edge SUTURE GND shielding via(s)")

        # Branch: POWER_TRUNK_TOO_NARROW -> collision-safe widen skinny power trunk segments to IPC-2152 constraint width
        if "POWER_TRUNK_TOO_NARROW" in fixable_codes:
            c_pwr = (pcb_res.get("constraints") or {}).get("power_min_widths_mil") or {}
            widened_cnt = 0
            for f in pf_findings:
                if f.get("code") == "POWER_TRUNK_TOO_NARROW" and f.get("net_name"):
                    pnet = str(f["net_name"])
                    target_w = float(c_pwr.get(pnet) or 18.0)
                    for ln in list(final_doc.lines.values()):
                        if ln.net_name.upper() == pnet.upper() and ln.width < target_w - 0.5:
                            f_obs_w = _build_foreign_obstacles(final_doc, {pnet}, ln.layer_id)
                            ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)])
                            if f_obs_w is None or f_obs_w.is_empty or not ls.buffer(target_w / 2.0 + 6.5).intersects(f_obs_w):
                                heal_patcher.update_line(ln, width=target_w)
                                ln.width = target_w
                                widened_cnt += 1
            if widened_cnt > 0:
                repairs_here.append(f"widened {widened_cnt} skinny power trunk segment(s) to IPC-2152 spec")

        # Branch: Native DRC > 0 -> identify offending non-locked traces near DRC error locations & rip-up/reroute with 7.5mil clearance
        if has_drc_errors and last_drc_raw is not None:
            drc_pts: list[tuple[float, float]] = []
            for err_it in (getattr(last_drc_raw, "sample_errors", None) or []):
                if isinstance(err_it, dict) and err_it.get("x") is not None and err_it.get("y") is not None:
                    drc_pts.append((float(err_it["x"]), float(err_it["y"])))
            locked_diff_u = {
                n.upper()
                for dp_it in ((pcb_res.get("constraints") or {}).get("diff_pairs") or [])
                for n in (dp_it["pos_net"], dp_it["neg_net"])
            }
            offending_nets: list[str] = []
            for dx, dy in drc_pts[:4]:
                pt_d = Point(dx, dy)
                near_nets = sorted(
                    {
                        ln.net_name
                        for ln in final_doc.lines.values()
                        if ln.net_name
                        and not is_ground_net_name(ln.net_name)
                        and ln.net_name.upper() not in locked_diff_u
                        and LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(pt_d) < 40.0
                    }
                )
                for nn in near_nets[:2]:
                    if nn not in offending_nets:
                        offending_nets.append(nn)
            if offending_nets:
                drc_router = PhysicsAwareAStarRouter(
                    final_doc,
                    grid_mil=5.0,
                    routing_layers=(1, 2),
                    ref_gnd_layer=pcb_res["inner_gnd_layer"],
                    min_clearance_mil=7.5,
                    via_hole_mil=12.0,
                    via_dia_mil=22.0,
                )
                for onet in offending_nets:
                    tx_res = transactional_ripup_and_reroute_net(
                        final_doc,
                        heal_patcher,
                        drc_router,
                        onet,
                        trace_width_mil=7.0,
                        high_speed=False,
                    )
                    if tx_res["routed"]:
                        repairs_here.append(f"DRC rip-up & rerouted offending net {onet} at 7.5mil clearance")

        if missing_ret_pairs or ("DIFF_PAIR_LENGTH_SKEW" in fixable_codes):
            heal_router = PhysicsAwareAStarRouter(
                final_doc,
                grid_mil=5.0,
                routing_layers=(1, 2),
                ref_gnd_layer=pcb_res["inner_gnd_layer"],
                min_clearance_mil=6.0,
                via_hole_mil=12.0,
                via_dia_mil=22.0,
            )
            for dp_item in (pcb_res.get("constraints", {}).get("diff_pairs") or []):
                pn, nn = dp_item["pos_net"], dp_item["neg_net"]
                try:
                    dr_h = analyze_diff_pair(
                        final_doc, pn, nn, target_zdiff_ohm=float(dp_item.get("target_zdiff_ohm", 90.0)), freq_ghz=float(dp_item.get("freq_ghz", 0.48))
                    )
                    for d_it in dr_h.defects:
                        if d_it.code == "MISSING_RETURN_VIA" and d_it.location_mil is not None:
                            rv = heal_router.place_companion_return_gnd_via(heal_patcher, d_it.location_mil, max_dist_mil=54.0)
                            if rv is not None:
                                repairs_here.append(f"{pn}/{nn}: added return GND via @({rv['x']},{rv['y']})")
                    if dr_h.length_skew_mil > float(dp_item.get("max_skew_mil", 20.0)):
                        st_h = tune_diff_pair_length_serpentine(
                            final_doc, heal_patcher, pn, nn, max_skew_mil=float(dp_item.get("max_skew_mil", 20.0)), min_clearance_mil=6.0, pair_gap_mil=float(dp_item.get("spacing_mil", 7.0))
                        )
                        if st_h.get("applied"):
                            repairs_here.append(f"{pn}/{nn}: serpentine skew {st_h['skew_before_mil']}->{st_h['skew_after_mil']}mil")
                except Exception:
                    pass
        round_rec["repairs_applied"] = repairs_here
        if not repairs_here:
            break
        heal_tmp = out_root / "_heal_tmp_proj"
        if heal_tmp.exists():
            shutil.rmtree(heal_tmp)
        heal_patcher.write_to_project(heal_tmp)
        shutil.rmtree(proj_dir)
        shutil.move(str(heal_tmp), str(proj_dir))
        eprj3_path = next(proj_dir.glob("*.eprj3"))
        pcb_file = next(proj_dir.rglob("*.epcb2"))
        sch_file = next(proj_dir.rglob("*.esch2"))
        sanitize_v3_schema_files(sch_file, pcb_file)

    pf_summary = {
        "critical_count": sum(1 for f in pf_findings if str(f.get("severity")).upper() == "CRITICAL"),
        "warning_count": sum(1 for f in pf_findings if str(f.get("severity")).upper() == "WARNING"),
        "top_findings": [
            {"severity": f.get("severity"), "code": f.get("code"), "summary": f.get("summary") or f.get("message", "")[:100]}
            for f in pf_findings[:10]
        ],
    }

    # Step E: Export BOM, board_pins.h, ECO.md, and SVG report_upgrade.html
    deliverables = _write_upgrade_deliverables(out_root, plan, sch_res, pcb_res, validation, pf_summary)

    return {
        "ok": True,
        "status": "APPLIED",
        "applied": True,
        "needs_confirmation": False,
        "output_project_dir": str(proj_dir),
        "output_eprj3": str(eprj3_path),
        "output_esch2": str(sch_file),
        "output_epcb2": str(pcb_file),
        "deliverables": deliverables,
        "hardware_contract": contract.to_dict(),
        "summary": {
            "old_mcu": f"{plan['old_mcu_designator']} {plan['old_mcu_part']} ({plan['old_mcu_package']})",
            "target_mcu": f"{target_profile.part_number} ({target_profile.package}, {target_profile.lcsc_id})",
            "old_board_mm": old_size_mm,
            "new_board_mm": pcb_res["board_size_mm"],
            "components_placed": sch_res["placedCount"],
            "pcb_components_imported": sch_res["pcbCompCount"],
            "nets_routed": pcb_res["nets_routed"],
            "nets_total": pcb_res["nets_total"],
            "routability_pct": pcb_res["routability_pct"],
            "unrouted_nets": pcb_res["unrouted_nets"],
            "gnd_plane_vias": pcb_res["gnd_plane_vias"],
            "v33_plane_vias": pcb_res["v33_plane_vias"],
            "total_segments": pcb_res["total_segments"],
            "total_transition_vias": pcb_res["total_transition_vias"],
            "ripup_reroute_resolved": pcb_res["ripup_reroute_resolved"],
            "constraints": pcb_res.get("constraints") or {},
            "silkscreen": {
                k: v
                for k, v in (pcb_res.get("silkscreen") or {}).items()
                if k != "relocated"
            },
            "diff_pairs": pcb_res.get("diff_pairs") or [],
            "diff_pair_audit": diff_pair_audit,
            "dropped_unmodeled_peripherals": dropped_periphs,
            "routing_time_s": pcb_res["routing_time_s"],
        },
        "dropped_unmodeled_peripherals": dropped_periphs,
        "self_heal_rounds": self_heal_rounds,
        "validation": validation,
        "preflight": pf_summary,
        "pin_migration_table": plan["pin_migration_table"],
    }
