"""Live EasyEDA Pro schematic & PCB-pour JavaScript payload normalizers and script builders.

Split out of `eda/lceda_cli.py`.
"""

from __future__ import annotations

import json
from typing import Any

from .lceda_bridge import mil_to_sch_units
from .lceda_live_helpers import (
    JS_POST_IMPORT_NET_RECONCILE_HELPERS,
    JS_SCH_COORD_AND_PIN_HELPERS,
)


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
__SCH_HELPERS__
__NET_RECONCILE_HELPERS__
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
    const pageFrames = new Map();
    const openSchPage = async (pgUuid) => {
      const target = pgUuid || schPages[0].uuid;
      if (currentPgUuid !== target) {
        await eda.dmt_EditorControl.openDocument(target);
        await new Promise(r => setTimeout(r, 380));
        currentPgUuid = target;
      }
      touchedPageUuids.add(target);
      if (!pageFrames.has(target)) {
        try { pageFrames.set(target, await _measureLiveSchCoordFrame()); } catch (e) {}
      }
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

    // 2. Add new schematic components (with libraryUuid normalization & Y-axis frame alignment)
    for (const op of req.addComponents) {
      try {
        const pgId = await openSchPage(op.page_uuid);
        const frame = pageFrames.get(pgId) || null;
        const devRef = await resolveNormalizedDevice(op);
        if (!devRef) {
          errors.push(`add_components: LCSC device not found (${op.lcsc_id || op.device_uuid || ''})`);
          continue;
        }
        const rawX = Number(op.x || 0);
        const liveY0 = _toLiveSchY(op.y || 0, op.coord_space, frame);
        const [placeX, placeY] = _clampSchToFrame(rawX, liveY0, frame);
        const created = await eda.sch_PrimitiveComponent.create(
          devRef,
          placeX,
          placeY,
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
            const pMatch = pins.find(p => _getSchPinNum(p) === String(cp.pin || '').trim());
            if (!pMatch) {
              errors.push(`add_components: pin ${cp.pin} not found on ${op.designator || cid}`);
              continue;
            }
            const px = _getSchPinX(pMatch);
            const py = _getSchPinY(pMatch);
            const stubLen = Number(cp.stub_len_sch || 20);
            const dx = Number(cp.dx_sch !== undefined ? cp.dx_sch : (px >= placeX ? stubLen : -stubLen));
            const dy = cp.dy_sch !== undefined ? _toLiveSchDy(cp.dy_sch, op.coord_space, frame) : 0;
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
        const pgId = await openSchPage(w.page_uuid);
        const frame = pageFrames.get(pgId) || null;
        const liveLine = _convertWireLineToLive(w.line, w.coord_space, frame);
        const wObj = await eda.sch_PrimitiveWire.create(
          liveLine,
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
        const pgId = await openSchPage(w.page_uuid);
        const frame = pageFrames.get(pgId) || null;
        const wid = String(w.id || '').trim();
        if (!wid) {
          errors.push('modify_wires: missing wire id');
          continue;
        }
        const patch = {};
        if (w.line !== undefined) patch.line = _convertWireLineToLive(w.line, w.coord_space, frame);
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
        const pgId = await openSchPage(nf.page_uuid);
        const frame = pageFrames.get(pgId) || null;
        const nfY = _toLiveSchY(nf.y || 0, nf.coord_space, frame);
        const flag = await eda.sch_PrimitiveComponent.createNetFlag(
          String(nf.identification || 'Power'),
          String(nf.net || 'VCC'),
          Number(nf.x || 0),
          nfY,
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
          fromPin = pins.find(p => _getSchPinNum(p) === fromKey || _getSchPinName(p) === fromKey);
          if (!fromPin) {
            errors.push(`remap_component_pins: from_pin '${fromKey}' not found on ${rm.designator || hit.primitiveId}`);
            continue;
          }
          fx = _getSchPinX(fromPin);
          fy = _getSchPinY(fromPin);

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
          const toPin = pins.find(p => _getSchPinNum(p) === toKey || _getSchPinName(p) === toKey);
          if (!toPin) {
            errors.push(`remap_component_pins: to_pin '${toKey}' not found on ${rm.designator || hit.primitiveId}`);
            continue;
          }
          if (!detectedNet) {
            errors.push(`remap_component_pins: could not determine signal_net for ${rm.designator || hit.primitiveId} pin ${fromKey || ''}->${toKey}`);
            continue;
          }
          const tx = _getSchPinX(toPin);
          const ty = _getSchPinY(toPin);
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

    // Optional safe importChanges into linked PCB with exact planned placement & anonymous net reconciliation
    let importedToPcb = false;
    const importedPcbComponentIds = [];
    const placedPcbComponents = [];
    let importSkippedReason = null;
    let netRenameMap = {};
    let reconciledCopper = { lines: 0, vias: 0, arcs: 0, pours: 0 };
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
        const beforePadSnap = await _snapshotLivePcbPadNets();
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
          // Reconcile EasyEDA anonymous net renames (e.g. $1N6 -> $1N391) across existing PCB copper immediately
          try {
            const exclPins = [];
            for (const rm of (req.remapComponentPins || [])) {
              const d = String(rm.designator || '').trim().toUpperCase();
              if (d && rm.from_pin) exclPins.push(`${d}.${String(rm.from_pin).trim()}`);
              if (d && rm.to_pin) exclPins.push(`${d}.${String(rm.to_pin).trim()}`);
              if (d && rm.pin_number) exclPins.push(`${d}.${String(rm.pin_number).trim()}`);
            }
            const rNet = await _reconcileAnonNetsAfterImport(beforePadSnap, exclPins);
            netRenameMap = rNet.netRenameMap || {};
            reconciledCopper = {
              lines: rNet.reconciledLines || 0,
              vias: rNet.reconciledVias || 0,
              arcs: rNet.reconciledArcs || 0,
              pours: rNet.reconciledPours || 0,
            };
          } catch (e) {}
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
      importSkippedReason,
      netRenameMap,
      reconciledCopper
    };
    """
    raw_js = (
        js_template
        .replace("__PAYLOAD_JSON__", json.dumps(payload, ensure_ascii=False))
        .replace("__SCH_HELPERS__", JS_SCH_COORD_AND_PIN_HELPERS)
        .replace(
            "__NET_RECONCILE_HELPERS__",
            JS_POST_IMPORT_NET_RECONCILE_HELPERS if payload.get("importToPcb") else "",
        )
    )
    return "\n".join(line.strip() for line in raw_js.splitlines() if line.strip())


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
__NET_RECONCILE_HELPERS__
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
    let netRenameMap = {};
    let reconciledCopper = { lines: 0, vias: 0, arcs: 0, pours: 0 };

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
        const beforePadSnap = await _snapshotLivePcbPadNets();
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
          try {
            const rNet = await _reconcileAnonNetsAfterImport(beforePadSnap, []);
            netRenameMap = rNet.netRenameMap || {};
            reconciledCopper = {
              lines: rNet.reconciledLines || 0,
              vias: rNet.reconciledVias || 0,
              arcs: rNet.reconciledArcs || 0,
              pours: rNet.reconciledPours || 0,
            };
          } catch (e) {}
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
      netRenameMap,
      reconciledCopper,
      repourOk,
      drcOk,
      drcDetail
    };
    """
    return (
        js_template
        .replace("__PAYLOAD_JSON__", json.dumps(payload, ensure_ascii=False))
        .replace("__NET_RECONCILE_HELPERS__", JS_POST_IMPORT_NET_RECONCILE_HELPERS)
    )
