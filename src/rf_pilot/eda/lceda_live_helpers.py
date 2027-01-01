"""Unified EasyEDA Pro live-bridge helpers (v4.5.1 live hardening).

Eliminates four real-world live desktop-window failure modes:
1. Mounting-hole NPTH / enlarge-pad live bridge (`modifyPads`) + geometric sweep
   removing copper tracks/arcs/vias plunging into newly converted NPTH drills.
2. Schematic file (`.esch2`, Y-down negative) <-> live EasyEDA API (Y-up positive)
   coordinate normalization + sheet-frame safety clamping + safe pin getter helpers.
3. Post-`importChanges` anonymous net rename reconciliation (`$1N6 -> $1N391`) across
   existing PCB lines/arcs/vias/pours AND queued Python `live_pcb_ops`, plus robust
   numeric `pcb_PrimitiveVia.create` compatibility across EasyEDA Pro versions.
4. Single-backup, single-session, unified PCB-invoke orchestration that avoids
   repeated `lceda-pro` cold starts, redundant backup exports, throwaway pre-backup
   DRCs, and duplicate copper repours.
"""

from __future__ import annotations

import copy
import re
from pathlib import Path
from typing import Any

_ANON_NET_RE = re.compile(r"^\$\d*N\d+$", re.IGNORECASE)

# ---------------------------------------------------------------------------
# 1. JavaScript helper snippets injected into live EasyEDA Pro invocations
# ---------------------------------------------------------------------------

JS_SCH_COORD_AND_PIN_HELPERS = r"""
const _getSchPinNum = (p) => String((p && typeof p.getState_PinNumber === 'function' ? p.getState_PinNumber() : (p && p.pinNumber)) || '').trim();
const _getSchPinName = (p) => String((p && typeof p.getState_PinName === 'function' ? p.getState_PinName() : (p && p.pinName)) || '').trim();
const _getSchPinX = (p) => Number(p && typeof p.getState_X === 'function' ? p.getState_X() : (p && p.x !== undefined ? p.x : 0));
const _getSchPinY = (p) => Number(p && typeof p.getState_Y === 'function' ? p.getState_Y() : (p && p.y !== undefined ? p.y : 0));
const _measureLiveSchCoordFrame = async () => {
  const comps = (await eda.sch_PrimitiveComponent.getAll()) || [];
  const wires = (await eda.sch_PrimitiveWire.getAll()) || [];
  const xs = [], ys = [];
  let posC = 0, negC = 0;
  const rec = (x, y) => {
    if (Number.isFinite(x)) xs.push(x);
    if (Number.isFinite(y)) { ys.push(y); if (y > 1) posC++; else if (y < -1) negC++; }
  };
  for (const c of comps) rec(c && c.getState_X ? Number(c.getState_X()) : NaN, c && c.getState_Y ? Number(c.getState_Y()) : NaN);
  for (const w of wires) {
    const raw = w && w.getState_Line ? w.getState_Line() : [];
    for (const seg of (Array.isArray(raw) && Array.isArray(raw[0]) ? raw : [raw])) {
      if (Array.isArray(seg)) for (let i = 0; i + 1 < seg.length; i += 2) rec(Number(seg[i]), Number(seg[i + 1]));
    }
  }
  const ySign = (negC > posC && posC === 0) ? -1 : 1;
  return {
    ySign,
    minX: xs.length ? Math.min(...xs) : 50,
    maxX: xs.length ? Math.max(...xs) : 1100,
    minY: ys.length ? Math.min(...ys) : (ySign > 0 ? 50 : -750),
    maxY: ys.length ? Math.max(...ys) : (ySign > 0 ? 750 : -50),
    hasPrimitives: (xs.length > 0 && ys.length > 0),
  };
};
const _toLiveSchY = (rawY, coordSpace, frame) => {
  const y = Number(rawY || 0), cs = String(coordSpace || 'auto').toLowerCase();
  if (cs === 'live') return y;
  if (cs === 'file' || cs === 'esch2') return (frame && frame.ySign > 0) ? -y : y;
  return (frame && frame.ySign > 0 && y < -1.0) ? -y : y;
};
const _toLiveSchDy = (rawDy, coordSpace, frame) => {
  const dy = Number(rawDy || 0), cs = String(coordSpace || 'auto').toLowerCase();
  return ((cs === 'file' || cs === 'esch2') && frame && frame.ySign > 0) ? -dy : dy;
};
const _clampSchToFrame = (x, y, frame) => {
  if (!frame || !frame.hasPrimitives) return [x, y];
  let nx = Number(x), ny = Number(y);
  if (frame.ySign > 0 && ny < 20) ny = Math.max(40, Math.min(frame.maxY, Math.abs(ny)));
  if (nx < 20 && frame.minX >= 0) nx = Math.max(40, frame.minX);
  return [nx, ny];
};
const _convertWireLineToLive = (rawLine, coordSpace, frame) => {
  if (!Array.isArray(rawLine)) return rawLine;
  const cf = (a) => a.map((v, i) => (i % 2 === 1 && typeof v === 'number' ? _toLiveSchY(v, coordSpace, frame) : v));
  return (rawLine.length > 0 && Array.isArray(rawLine[0])) ? rawLine.map(s => (Array.isArray(s) ? cf(s) : s)) : cf(rawLine);
};
"""


JS_POST_IMPORT_NET_RECONCILE_HELPERS = r"""
const _isAnonNet = (n) => /^\$\d*N\d+$/i.test(String(n || '').trim());

const _snapshotLivePcbPadNets = async () => {
  const byPinKey = new Map();
  const byCoord = [];
  const comps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
  for (const c of comps) {
    const cid = c && c.getState_PrimitiveId ? String(c.getState_PrimitiveId()) : '';
    const des = c && c.getState_Designator ? String(c.getState_Designator() || '').trim().toUpperCase() : '';
    if (!cid) continue;
    const pins = (eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId
      ? ((await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(cid)) || [])
      : []);
    for (const p of pins) {
      const pnum = p && p.getState_PadNumber ? String(p.getState_PadNumber() || '').trim() : '';
      const pnet = p && p.getState_Net ? String(p.getState_Net() || '').trim() : '';
      const px = p && p.getState_X ? Number(p.getState_X()) : NaN;
      const py = p && p.getState_Y ? Number(p.getState_Y()) : NaN;
      if (des && pnum) byPinKey.set(`${des}.${pnum}`, pnet);
      if (Number.isFinite(px) && Number.isFinite(py)) {
        byCoord.push({ x: px, y: py, net: pnet, key: (des && pnum) ? `${des}.${pnum}` : '' });
      }
    }
  }
  try {
    const allPads = (await eda.pcb_PrimitivePad.getAll()) || [];
    for (const p of allPads) {
      const pid = p && p.getState_PrimitiveId ? String(p.getState_PrimitiveId()) : '';
      const pnet = p && p.getState_Net ? String(p.getState_Net() || '').trim() : '';
      const px = p && p.getState_X ? Number(p.getState_X()) : NaN;
      const py = p && p.getState_Y ? Number(p.getState_Y()) : NaN;
      if (pid && !byPinKey.has(`PAD:${pid}`)) byPinKey.set(`PAD:${pid}`, pnet);
      if (Number.isFinite(px) && Number.isFinite(py)) {
        byCoord.push({ x: px, y: py, net: pnet, key: `PAD:${pid}` });
      }
    }
  } catch (e) {}
  return { byPinKey, byCoord };
};

const _reconcileAnonNetsAfterImport = async (beforeSnap, excludedPinKeys) => {
  const afterSnap = await _snapshotLivePcbPadNets();
  const excl = new Set((excludedPinKeys || []).map(k => String(k || '').trim().toUpperCase()));

  // Track which anonymous nets still have pads AND collect rename votes oldAnonNet -> newNet
  const activeAfterNets = new Set();
  for (const [, netA] of afterSnap.byPinKey.entries()) {
    if (netA) activeAfterNets.add(netA);
  }
  const voteMap = new Map(); // oldNet -> Map<newNet, count>
  for (const [k, oldNet] of beforeSnap.byPinKey.entries()) {
    if (!oldNet || !_isAnonNet(oldNet)) continue;
    if (excl.has(String(k).toUpperCase())) continue;
    const newNet = afterSnap.byPinKey.get(k);
    if (!newNet || newNet === oldNet) continue;
    if (!voteMap.has(oldNet)) voteMap.set(oldNet, new Map());
    const inner = voteMap.get(oldNet);
    inner.set(newNet, (inner.get(newNet) || 0) + 1);
  }

  // Build unambiguous rename map + split candidate set
  const netRenameMap = {};
  const splitAnonNets = new Set();
  for (const [oldNet, targets] of voteMap.entries()) {
    if (targets.size === 1 && !activeAfterNets.has(oldNet)) {
      const onlyTarget = Array.from(targets.keys())[0];
      netRenameMap[oldNet] = onlyTarget;
    } else if (targets.size >= 1) {
      // Pick majority target as fallback, mark split if >1 distinct post-import nets
      let bestN = '';
      let bestC = -1;
      for (const [tn, cnt] of targets.entries()) {
        if (cnt > bestC) { bestC = cnt; bestN = tn; }
      }
      if (targets.size === 1 && bestN) netRenameMap[oldNet] = bestN;
      else if (bestN) {
        splitAnonNets.add(oldNet);
        netRenameMap[oldNet] = bestN;
      }
    }
  }

  const staleAnonNets = new Set(Object.keys(netRenameMap));
  const lines = (await eda.pcb_PrimitiveLine.getAll()) || [];
  const vias = (await eda.pcb_PrimitiveVia.getAll()) || [];
  let arcs = [];
  try {
    if (eda.pcb_PrimitiveArc && eda.pcb_PrimitiveArc.getAll) arcs = (await eda.pcb_PrimitiveArc.getAll()) || [];
  } catch (e) {}
  let pours = [];
  try {
    if (eda.pcb_PrimitivePour && eda.pcb_PrimitivePour.getAll) pours = (await eda.pcb_PrimitivePour.getAll()) || [];
  } catch (e) {}

  // Detect any orphaned anonymous net on copper that vanished completely from all pads
  const collectOrphan = (n) => {
    const ns = String(n || '').trim();
    if (ns && _isAnonNet(ns) && !activeAfterNets.has(ns)) staleAnonNets.add(ns);
  };
  for (const ln of lines) collectOrphan(ln && ln.getState_Net ? ln.getState_Net() : '');
  for (const v of vias) collectOrphan(v && v.getState_Net ? v.getState_Net() : '');
  for (const ar of arcs) collectOrphan(ar && ar.getState_Net ? ar.getState_Net() : '');

  if (staleAnonNets.size === 0) {
    return { netRenameMap: {}, reconciledLines: 0, reconciledVias: 0, reconciledArcs: 0, reconciledPours: 0 };
  }

  // Helper: resolve net by nearest physically touching live pad (used when an anonymous net split or had 0 votes)
  const afterPads = afterSnap.byCoord.filter(p => p.net);
  const nearestPadNet = (pts, maxDistMil) => {
    let bestNet = '';
    let bestD = maxDistMil;
    for (const [px, py] of pts) {
      for (const ap of afterPads) {
        const d = Math.hypot(ap.x - px, ap.y - py);
        if (d <= bestD) {
          bestD = d;
          bestNet = ap.net;
        }
      }
    }
    return bestNet;
  };

  // Connected-island resolution for split or zero-vote orphaned anonymous nets
  const resolveIslandTargetForOldNet = (oldNet) => {
    if (netRenameMap[oldNet] && !splitAnonNets.has(oldNet)) {
      return { uniform: netRenameMap[oldNet], lineTarget: null, viaTarget: null };
    }
    const subLines = [];
    for (const ln of lines) {
      if ((ln && ln.getState_Net ? String(ln.getState_Net() || '').trim() : '') === oldNet) {
        subLines.push({
          id: String(ln.getState_PrimitiveId()),
          sx: Number(ln.getState_StartX()), sy: Number(ln.getState_StartY()),
          ex: Number(ln.getState_EndX()), ey: Number(ln.getState_EndY()),
        });
      }
    }
    const subVias = [];
    for (const v of vias) {
      if ((v && v.getState_Net ? String(v.getState_Net() || '').trim() : '') === oldNet) {
        subVias.push({
          id: String(v.getState_PrimitiveId()),
          x: Number(v.getState_X()), y: Number(v.getState_Y()),
        });
      }
    }
    const nL = subLines.length;
    const nTotal = nL + subVias.length;
    const parent = Array.from({ length: nTotal }, (_, i) => i);
    const find = (i) => { while (parent[i] !== i) { parent[i] = parent[parent[i]]; i = parent[i]; } return i; };
    const unite = (a, b) => { const ra = find(a), rb = find(b); if (ra !== rb) parent[ra] = rb; };
    const ptDistSeg = (px, py, sx, sy, ex, ey) => {
      const dx = ex - sx, dy = ey - sy;
      const l2 = dx * dx + dy * dy;
      if (l2 < 1e-6) return Math.hypot(px - sx, py - sy);
      const t = Math.max(0, Math.min(1, ((px - sx) * dx + (py - sy) * dy) / l2));
      return Math.hypot(px - (sx + t * dx), py - (sy + t * dy));
    };
    for (let i = 0; i < nL; i++) {
      for (let j = i + 1; j < nL; j++) {
        const a = subLines[i], b = subLines[j];
        if (
          Math.min(
            ptDistSeg(a.sx, a.sy, b.sx, b.sy, b.ex, b.ey),
            ptDistSeg(a.ex, a.ey, b.sx, b.sy, b.ex, b.ey),
            ptDistSeg(b.sx, b.sy, a.sx, a.sy, a.ex, a.ey),
            ptDistSeg(b.ex, b.ey, a.sx, a.sy, a.ex, a.ey)
          ) <= 6.0
        ) unite(i, j);
      }
      for (let k = 0; k < subVias.length; k++) {
        const v = subVias[k], a = subLines[i];
        if (ptDistSeg(v.x, v.y, a.sx, a.sy, a.ex, a.ey) <= 16.0) unite(i, nL + k);
      }
    }
    const groups = new Map();
    for (let idx = 0; idx < nTotal; idx++) {
      const r = find(idx);
      if (!groups.has(r)) groups.set(r, []);
      groups.get(r).push(idx);
    }
    const lineTarget = new Map();
    const viaTarget = new Map();
    for (const idxs of groups.values()) {
      const pts = [];
      for (const idx of idxs) {
        if (idx < nL) {
          pts.push([subLines[idx].sx, subLines[idx].sy], [subLines[idx].ex, subLines[idx].ey]);
        } else {
          pts.push([subVias[idx - nL].x, subVias[idx - nL].y]);
        }
      }
      const chosen = nearestPadNet(pts, 28.0) || netRenameMap[oldNet] || '';
      if (!chosen) continue;
      if (!netRenameMap[oldNet]) netRenameMap[oldNet] = chosen;
      for (const idx of idxs) {
        if (idx < nL) lineTarget.set(subLines[idx].id, chosen);
        else viaTarget.set(subVias[idx - nL].id, chosen);
      }
    }
    return { uniform: null, lineTarget, viaTarget };
  };

  const resolvedPlan = new Map();
  for (const oldNet of staleAnonNets) {
    resolvedPlan.set(oldNet, resolveIslandTargetForOldNet(oldNet));
  }

  let reconciledLines = 0;
  let reconciledVias = 0;
  let reconciledArcs = 0;
  let reconciledPours = 0;

  for (const ln of lines) {
    const oldN = ln && ln.getState_Net ? String(ln.getState_Net() || '').trim() : '';
    const plan = resolvedPlan.get(oldN);
    if (!plan) continue;
    const lid = String(ln.getState_PrimitiveId());
    const tgt = plan.uniform || (plan.lineTarget && plan.lineTarget.get(lid)) || '';
    if (tgt && tgt !== oldN) {
      try {
        const m = await eda.pcb_PrimitiveLine.modify(lid, { net: tgt });
        if (m) reconciledLines += 1;
      } catch (e) {}
    }
  }
  for (const v of vias) {
    const oldN = v && v.getState_Net ? String(v.getState_Net() || '').trim() : '';
    const plan = resolvedPlan.get(oldN);
    if (!plan) continue;
    const vid = String(v.getState_PrimitiveId());
    const tgt = plan.uniform || (plan.viaTarget && plan.viaTarget.get(vid)) || '';
    if (tgt && tgt !== oldN) {
      try {
        const m = await eda.pcb_PrimitiveVia.modify(vid, { net: tgt });
        if (m) reconciledVias += 1;
      } catch (e) {}
    }
  }
  for (const ar of arcs) {
    const oldN = ar && ar.getState_Net ? String(ar.getState_Net() || '').trim() : '';
    const tgt = netRenameMap[oldN] || '';
    if (tgt && tgt !== oldN && eda.pcb_PrimitiveArc && eda.pcb_PrimitiveArc.modify) {
      try {
        const aid = String(ar.getState_PrimitiveId());
        const m = await eda.pcb_PrimitiveArc.modify(aid, { net: tgt });
        if (m) reconciledArcs += 1;
      } catch (e) {}
    }
  }
  for (const pr of pours) {
    const oldN = pr && pr.getState_Net ? String(pr.getState_Net() || '').trim() : '';
    const tgt = netRenameMap[oldN] || '';
    if (tgt && tgt !== oldN && eda.pcb_PrimitivePour && eda.pcb_PrimitivePour.modify) {
      try {
        const pid = String(pr.getState_PrimitiveId());
        const m = await eda.pcb_PrimitivePour.modify(pid, { net: tgt });
        if (m) reconciledPours += 1;
      } catch (e) {}
    }
  }

  return { netRenameMap, reconciledLines, reconciledVias, reconciledArcs, reconciledPours };
};
"""


JS_CREATE_VIA_SAFE_HELPER = r"""
const _createViaCompat = async (v) => {
  const net = String(v.net || 'GND');
  const vx = Number(v.x);
  const vy = Number(v.y);
  const hole = Number(v.hole_mil ?? v.drill_mil ?? v.hole_diameter ?? v.hole ?? 11.811);
  const dia = Number(v.diameter_mil ?? v.via_diameter ?? v.outer_mil ?? v.diameter ?? 23.622);
  let wantSuture = false;
  if (v.suture === true) {
    wantSuture = true;
  } else if (v.suture === false) {
    wantSuture = false;
  } else if (v.via_type !== undefined && v.via_type !== null) {
    const vt = String(v.via_type).trim().toUpperCase();
    wantSuture = (vt === '2' || vt === 'SUTURE' || vt === 'STITCH');
  }
  // Never force suture=2 on signal nets (EasyEDA Pro rejects/misbehaves with suture on non-plane nets)
  const isPlaneNet = /^(GND|AGND|DGND|PGND|VSS|GNDA|GNDD|GND_.*|[+-]?\d+(\.\d+)?V\d*|VCC.*|VDD.*|VBUS|VIN|VOUT|VBAT)$/i.test(net);
  const vType = (wantSuture && isPlaneNet) ? 2 : 0;

  const attempts = [
    () => eda.pcb_PrimitiveVia.create(net, vx, vy, hole, dia, vType, undefined, undefined, false),
    () => eda.pcb_PrimitiveVia.create(net, vx, vy, hole, dia, 0),
    () => eda.pcb_PrimitiveVia.create(net, vx, vy, hole, dia),
  ];
  let lastErr = null;
  for (const fn of attempts) {
    try {
      const obj = await fn();
      if (obj && typeof obj.getState_PrimitiveId === 'function') return obj;
    } catch (e) {
      lastErr = e;
    }
  }
  if (lastErr) throw lastErr;
  return null;
};
"""


JS_MODIFY_PADS_AND_NPTH_CLEANUP_HELPER = r"""
const _ptSegDist = (px, py, sx, sy, ex, ey) => {
  const dx = ex - sx;
  const dy = ey - sy;
  const l2 = dx * dx + dy * dy;
  if (l2 < 1e-6) return Math.hypot(px - sx, py - sy);
  const t = Math.max(0, Math.min(1, ((px - sx) * dx + (py - sy) * dy) / l2));
  return Math.hypot(px - (sx + t * dx), py - (sy + t * dy));
};

const _clipSegOutsideCircle = (sx, sy, ex, ey, cx, cy, r) => {
  const dx = ex - sx;
  const dy = ey - sy;
  const a = dx * dx + dy * dy;
  if (a < 1e-6) return [];
  const fx = sx - cx;
  const fy = sy - cy;
  const b = 2 * (fx * dx + fy * dy);
  const c = fx * fx + fy * fy - r * r;
  const disc = b * b - 4 * a * c;
  if (disc <= 0) {
    return (c > 0) ? [[sx, sy, ex, ey]] : [];
  }
  const sq = Math.sqrt(disc);
  const t1 = (-b - sq) / (2 * a);
  const t2 = (-b + sq) / (2 * a);
  const out = [];
  if (t1 > 0.0 && t1 < 1.0) {
    const nx = sx + t1 * dx, ny = sy + t1 * dy;
    if (Math.hypot(nx - sx, ny - sy) >= 8.0) out.push([sx, sy, nx, ny]);
  }
  if (t2 > 0.0 && t2 < 1.0) {
    const nx = sx + t2 * dx, ny = sy + t2 * dy;
    if (Math.hypot(ex - nx, ey - ny) >= 8.0) out.push([nx, ny, ex, ey]);
  }
  if (t1 >= 1.0 || t2 <= 0.0) {
    return [[sx, sy, ex, ey]];
  }
  return out;
};

const _resolveLivePadId = async (mp) => {
  if (mp.pad_id) {
    try {
      const direct = await eda.pcb_PrimitivePad.get(String(mp.pad_id));
      if (direct && direct.getState_PrimitiveId) return String(direct.getState_PrimitiveId());
    } catch (e) {}
  }
  if (mp.designator) {
    const wantDes = String(mp.designator).trim().toUpperCase();
    const wantPin = String(mp.pin || mp.pad_number || '1').trim();
    const comps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
    const comp = comps.find(c => (c.getState_Designator ? String(c.getState_Designator() || '').trim().toUpperCase() : '') === wantDes);
    if (comp) {
      const cid = comp.getState_PrimitiveId ? String(comp.getState_PrimitiveId()) : '';
      const pins = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(cid)) || [];
      const hit = pins.find(p => String(p.getState_PadNumber ? p.getState_PadNumber() : '').trim() === wantPin) || pins[0];
      if (hit && hit.getState_PrimitiveId) return String(hit.getState_PrimitiveId());
    }
  }
  if (Number.isFinite(Number(mp.x)) && Number.isFinite(Number(mp.y))) {
    const tx = Number(mp.x), ty = Number(mp.y);
    let bestId = '';
    let bestD = 12.0;
    const scanPad = (p) => {
      const px = p && p.getState_X ? Number(p.getState_X()) : NaN;
      const py = p && p.getState_Y ? Number(p.getState_Y()) : NaN;
      if (!Number.isFinite(px) || !Number.isFinite(py)) return;
      const d = Math.hypot(px - tx, py - ty);
      if (d < bestD && p.getState_PrimitiveId) {
        bestD = d;
        bestId = String(p.getState_PrimitiveId());
      }
    };
    try {
      const standalones = (await eda.pcb_PrimitivePad.getAll()) || [];
      for (const p of standalones) scanPad(p);
    } catch (e) {}
    if (!bestId) {
      const comps = (await eda.pcb_PrimitiveComponent.getAll()) || [];
      for (const c of comps) {
        const pins = (await eda.pcb_PrimitiveComponent.getAllPinsByPrimitiveId(c.getState_PrimitiveId())) || [];
        for (const p of pins) scanPad(p);
      }
    }
    if (bestId) return bestId;
  }
  return '';
};
"""


JS_EXECUTE_EXTENDED_PCB_OPS_SNIPPET = r"""
        let modifiedPads = 0;
        let deletedVias = 0;
        let deletedArcs = 0;
        let updatedPours = 0;
        let createdPours = 0;
        let deletedPours = 0;
        let updatedPadNets = 0;

        // M1. Modify mounting-hole / PTH pads (enlarge_pad or convert_npth) + live NPTH copper-plunge sweep
        for (const mp of (ops.modifyPads || [])) {
          try {
            const livePid = await _resolveLivePadId(mp);
            if (!livePid) {
              errors.push(`modify_pads: pad not found (${mp.designator || mp.pad_id || ''})`);
              continue;
            }
            const dia = Number(mp.pad_dia_mil || mp.drill_mil || 126);
            const drill = Number(mp.drill_mil || dia);
            const patch = {
              layer: 12,
              metallization: Boolean(mp.plated),
              net: String(mp.net || ''),
              pad: ['ELLIPSE', dia, dia],
              hole: ['ROUND', drill],
            };
            let modP = null;
            try {
              modP = await eda.pcb_PrimitivePad.modify(livePid, patch);
            } catch (e) {
              // Retry without layer override if component pad locks layer
              modP = await eda.pcb_PrimitivePad.modify(livePid, {
                metallization: Boolean(mp.plated),
                net: String(mp.net || ''),
                pad: ['ELLIPSE', dia, dia],
                hole: ['ROUND', drill],
              });
            }
            if (!modP) {
              errors.push(`modify_pads: modify failed for ${livePid}`);
              continue;
            }
            modifiedPads += 1;
            touchedIds.push(livePid);
            if (Number.isFinite(Number(mp.x)) && Number.isFinite(Number(mp.y))) {
              focusXs.push(Number(mp.x));
              focusYs.push(Number(mp.y));
            }

            // Live geometric safety sweep: purge/trim ANY copper lines/arcs/vias plunging into a converted NPTH drill
            if (String(mp.action || '') === 'convert_npth' && Number.isFinite(Number(mp.x)) && Number.isFinite(Number(mp.y))) {
              const cx = Number(mp.x);
              const cy = Number(mp.y);
              const holeR = 0.5 * drill;
              const clr = Math.max(Number(mp.cleanup_clearance_mil || 11.0), 9.0);
              const oldNetU = String(mp.old_net || '').trim().toUpperCase();
              const allLinesNow = (await eda.pcb_PrimitiveLine.getAll()) || [];
              const sweepDelIds = [];
              const sweepTrimLines = [];
              for (const ln of allLinesNow) {
                const lid = ln && ln.getState_PrimitiveId ? String(ln.getState_PrimitiveId()) : '';
                const layer = ln && ln.getState_Layer ? Number(ln.getState_Layer()) : 0;
                if (!lid || (layer !== 1 && layer !== 2 && layer < 15)) continue;
                const lnet = ln && ln.getState_Net ? String(ln.getState_Net() || '').trim() : '';
                const lnetU = lnet.toUpperCase();
                const sx = Number(ln.getState_StartX());
                const sy = Number(ln.getState_StartY());
                const ex = Number(ln.getState_EndX());
                const ey = Number(ln.getState_EndY());
                const lw = ln.getState_LineWidth ? Number(ln.getState_LineWidth()) : 10;
                const exclR = holeR + 0.5 * Math.max(lw, 6) + clr;
                const dist = _ptSegDist(cx, cy, sx, sy, ex, ey);
                if (dist >= exclR) continue;
                if (oldNetU && lnetU !== oldNetU && dist >= holeR + 0.5 * Math.max(lw, 6) + 2.0) continue;
                sweepDelIds.push(lid);
                const kept = _clipSegOutsideCircle(sx, sy, ex, ey, cx, cy, exclR);
                for (const seg of kept) {
                  sweepTrimLines.push({ net: lnet, layer, start_x: seg[0], start_y: seg[1], end_x: seg[2], end_y: seg[3], width_mil: lw });
                }
              }
              if (sweepDelIds.length > 0) {
                const okDel = await eda.pcb_PrimitiveLine.delete(sweepDelIds);
                if (okDel) deletedLines += sweepDelIds.length;
              }
              for (const tl of sweepTrimLines) {
                const nObj = await eda.pcb_PrimitiveLine.create(tl.net, tl.layer, tl.start_x, tl.start_y, tl.end_x, tl.end_y, tl.width_mil, false);
                if (nObj) createdLines += 1;
              }
              const allViasNow = (await eda.pcb_PrimitiveVia.getAll()) || [];
              const sweepViaIds = [];
              for (const v of allViasNow) {
                const vid = v && v.getState_PrimitiveId ? String(v.getState_PrimitiveId()) : '';
                if (!vid) continue;
                const vx = Number(v.getState_X());
                const vy = Number(v.getState_Y());
                const vd = v.getState_Diameter ? Number(v.getState_Diameter()) : 20;
                const vnetU = (v.getState_Net ? String(v.getState_Net() || '') : '').trim().toUpperCase();
                const distV = Math.hypot(vx - cx, vy - cy);
                const exclV = holeR + 0.5 * Math.max(vd, 16) + clr;
                if (distV < exclV && (!oldNetU || vnetU === oldNetU || distV < holeR + 0.5 * vd + 2.0)) {
                  sweepViaIds.push(vid);
                }
              }
              if (sweepViaIds.length > 0) {
                const okV = await eda.pcb_PrimitiveVia.delete(sweepViaIds);
                if (okV) deletedVias += sweepViaIds.length;
              }
              try {
                if (eda.pcb_PrimitiveArc && eda.pcb_PrimitiveArc.getAll && eda.pcb_PrimitiveArc.delete) {
                  const allArcsNow = (await eda.pcb_PrimitiveArc.getAll()) || [];
                  const sweepArcIds = [];
                  for (const ar of allArcsNow) {
                    const aid = ar && ar.getState_PrimitiveId ? String(ar.getState_PrimitiveId()) : '';
                    if (!aid) continue;
                    const ax1 = Number(ar.getState_StartX()), ay1 = Number(ar.getState_StartY());
                    const ax2 = Number(ar.getState_EndX()), ay2 = Number(ar.getState_EndY());
                    if (_ptSegDist(cx, cy, ax1, ay1, ax2, ay2) < holeR + clr) sweepArcIds.push(aid);
                  }
                  if (sweepArcIds.length > 0) {
                    const okA = await eda.pcb_PrimitiveArc.delete(sweepArcIds);
                    if (okA) deletedArcs += sweepArcIds.length;
                  }
                }
              } catch (e) {}
            }
          } catch (e) {
            errors.push(`modify_pads error: ${e && e.message ? e.message : String(e)}`);
          }
        }

        // M2. Explicit deleteViaSpecs & deleteArcSpecs
        if ((ops.deleteViaSpecs || []).length > 0) {
          try {
            const allV = (await eda.pcb_PrimitiveVia.getAll()) || [];
            const delV = new Set();
            for (const sp of ops.deleteViaSpecs) {
              if (sp.id) {
                const hit = allV.find(v => v.getState_PrimitiveId && String(v.getState_PrimitiveId()) === String(sp.id));
                if (hit) { delV.add(String(sp.id)); continue; }
              }
              if (Number.isFinite(Number(sp.x)) && Number.isFinite(Number(sp.y))) {
                const hit2 = allV.find(v => Math.hypot(Number(v.getState_X()) - Number(sp.x), Number(v.getState_Y()) - Number(sp.y)) <= 5.0);
                if (hit2 && hit2.getState_PrimitiveId) delV.add(String(hit2.getState_PrimitiveId()));
              }
            }
            if (delV.size > 0) {
              const ok = await eda.pcb_PrimitiveVia.delete(Array.from(delV));
              if (ok) deletedVias += delV.size;
            }
          } catch (e) {
            errors.push(`delete_via_specs error: ${e && e.message ? e.message : String(e)}`);
          }
        }
        if ((ops.deleteArcSpecs || []).length > 0 && eda.pcb_PrimitiveArc && eda.pcb_PrimitiveArc.getAll && eda.pcb_PrimitiveArc.delete) {
          try {
            const allA = (await eda.pcb_PrimitiveArc.getAll()) || [];
            const delA = new Set();
            for (const sp of ops.deleteArcSpecs) {
              if (sp.id) {
                const hit = allA.find(a => a.getState_PrimitiveId && String(a.getState_PrimitiveId()) === String(sp.id));
                if (hit) { delA.add(String(sp.id)); continue; }
              }
              if (Number.isFinite(Number(sp.start_x)) && Number.isFinite(Number(sp.start_y))) {
                const hit2 = allA.find(a =>
                  Math.hypot(Number(a.getState_StartX()) - Number(sp.start_x), Number(a.getState_StartY()) - Number(sp.start_y)) <= 6.0 &&
                  Math.hypot(Number(a.getState_EndX()) - Number(sp.end_x), Number(a.getState_EndY()) - Number(sp.end_y)) <= 6.0
                );
                if (hit2 && hit2.getState_PrimitiveId) delA.add(String(hit2.getState_PrimitiveId()));
              }
            }
            if (delA.size > 0) {
              const ok = await eda.pcb_PrimitiveArc.delete(Array.from(delA));
              if (ok) deletedArcs += delA.size;
            }
          } catch (e) {
            errors.push(`delete_arc_specs error: ${e && e.message ? e.message : String(e)}`);
          }
        }

        // M3. Unified pour updates/creates/deletes & standalone pad-net updates (1 single PCB invoke!)
        const _normPourPoly = (item) => {
          if (Array.isArray(item.polyArr)) return item.polyArr;
          if (Array.isArray(item.rect_mil) && item.rect_mil.length >= 4) {
            return ['R', Number(item.rect_mil[0]), Number(item.rect_mil[1]), Number(item.rect_mil[2]), Number(item.rect_mil[3]), 0, 0];
          }
          const pts = item.coords_mil || item.coords || item.polygon || [];
          if (Array.isArray(pts) && pts.length >= 3 && Array.isArray(pts[0])) {
            const arr = [Number(pts[0][0]), Number(pts[0][1]), 'L'];
            for (let i = 1; i < pts.length; i++) arr.push(Number(pts[i][0]), Number(pts[i][1]));
            arr.push(Number(pts[0][0]), Number(pts[0][1]));
            return arr;
          }
          return null;
        };
        for (const pu of (ops.pourUpdates || [])) {
          try {
            const pid = String(pu.id || pu.pour_id || '').trim();
            if (!pid) continue;
            const patch = {};
            const pArr = _normPourPoly(pu);
            if (pArr) patch.complexPolygon = eda.pcb_MathPolygon.createPolygon(pArr);
            if (pu.net !== undefined && pu.net !== null) patch.net = String(pu.net);
            if (pu.layer !== undefined && pu.layer !== null) patch.layer = Number(pu.layer);
            if (pu.fill_method !== undefined) patch.pourFillMethod = String(pu.fill_method);
            if (pu.preserve_silos !== undefined) patch.preserveSilos = Boolean(pu.preserve_silos);
            if (pu.pour_name !== undefined) patch.pourName = String(pu.pour_name);
            if (pu.pour_priority !== undefined) patch.pourPriority = Number(pu.pour_priority);
            if (pu.line_width !== undefined) patch.lineWidth = Number(pu.line_width);
            const m = await eda.pcb_PrimitivePour.modify(pid, patch);
            if (m) updatedPours += 1;
          } catch (e) {
            errors.push(`pour_updates error: ${e && e.message ? e.message : String(e)}`);
          }
        }
        for (const cp of (ops.createPours || [])) {
          try {
            const pArr = _normPourPoly(cp);
            if (!pArr) continue;
            const polyObj = eda.pcb_MathPolygon.createPolygon(pArr);
            const c = await eda.pcb_PrimitivePour.create(
              String(cp.net || 'GND'), Number(cp.layer || 1), polyObj,
              cp.fill_method ? String(cp.fill_method) : 'solid',
              cp.preserve_silos !== undefined ? Boolean(cp.preserve_silos) : false,
              cp.pour_name ? String(cp.pour_name) : 'RF_PILOT_POUR',
              cp.pour_priority !== undefined ? Number(cp.pour_priority) : 5,
              cp.line_width !== undefined ? Number(cp.line_width) : 10,
              cp.primitive_lock !== undefined ? Boolean(cp.primitive_lock) : false
            );
            if (c) createdPours += 1;
          } catch (e) {
            errors.push(`create_pours error: ${e && e.message ? e.message : String(e)}`);
          }
        }
        if ((ops.deletePourIds || []).length > 0) {
          try {
            const ok = await eda.pcb_PrimitivePour.delete(ops.deletePourIds);
            if (ok) deletedPours += ops.deletePourIds.length;
          } catch (e) {
            errors.push(`delete_pour_ids error: ${e && e.message ? e.message : String(e)}`);
          }
        }
        for (const pnu of (ops.padNetUpdates || [])) {
          try {
            const livePid = await _resolveLivePadId(pnu);
            if (!livePid) {
              errors.push(`pad_net_updates: pad not found (${pnu.designator || ''}.${pnu.pad_number || pnu.id || ''})`);
              continue;
            }
            const m = await eda.pcb_PrimitivePad.modify(livePid, { net: String(pnu.net || '') });
            if (m) updatedPadNets += 1;
          } catch (e) {
            errors.push(`pad_net_updates error: ${e && e.message ? e.message : String(e)}`);
          }
        }
"""


def collect_dfm_results_live_ops(results: dict[str, Any]) -> dict[str, Any]:
    """Collect structured live PCB operations emitted by `apply_dfm_and_thermal_fix` sub-actions."""
    ops: dict[str, list[Any]] = {
        "modify_pads": [],
        "delete_line_ids": [],
        "delete_line_specs": [],
        "delete_arc_specs": [],
        "delete_via_specs": [],
        "create_lines": [],
        "create_vias": [],
    }
    mh = results.get("fix_broken_mounting_holes")
    if isinstance(mh, dict) and isinstance(mh.get("live_pcb_ops"), dict):
        for k in ops:
            ops[k].extend(mh["live_pcb_ops"].get(k) or [])
    gs = results.get("gnd_stitching")
    if isinstance(gs, dict):
        for vs in gs.get("via_specs") or []:
            ops["create_vias"].append({"net": vs.get("net", "GND"), "x": vs["x"], "y": vs["y"], "suture": True})
        if not gs.get("via_specs"):
            for gx, gy in gs.get("gnd_via_coords") or []:
                ops["create_vias"].append({"net": "GND", "x": gx, "y": gy, "suture": True})
    tv = results.get("thermal_vias")
    if isinstance(tv, dict):
        for v in tv.get("added_via_specs") or []:
            ops["create_vias"].append(dict(v))
    return ops if any(ops.values()) else {}


# ---------------------------------------------------------------------------
# 2. Python helpers: net remapping & unified single-backup live push
# ---------------------------------------------------------------------------

def remap_live_ops_nets(ops: dict[str, Any], net_rename_map: dict[str, str]) -> dict[str, Any]:
    """Return a copy of `ops` with every `net`/`old_net` field remapped via `net_rename_map`."""
    if not net_rename_map or not isinstance(ops, dict):
        return ops
    out = copy.deepcopy(ops)

    def _map_net(val: Any) -> Any:
        if not isinstance(val, str):
            return val
        s = val.strip()
        return net_rename_map.get(s, val)

    for list_key in (
        "line_width_updates",
        "delete_line_specs",
        "create_lines",
        "create_vias",
        "delete_via_specs",
        "delete_arc_specs",
        "pour_updates",
        "create_pours",
        "pad_net_updates",
    ):
        items = out.get(list_key)
        if isinstance(items, list):
            for it in items:
                if isinstance(it, dict):
                    if "net" in it:
                        it["net"] = _map_net(it["net"])
                    if "old_net" in it:
                        it["old_net"] = _map_net(it["old_net"])
    return out


def merge_pcb_and_pour_live_ops(
    live_pcb_ops: dict[str, Any] | None,
    pour_ops: dict[str, Any] | None,
) -> dict[str, Any]:
    """Combine PCB canvas surgery ops and pour/pad-net sync ops into one unified live payload."""
    merged: dict[str, Any] = {}
    for src in (live_pcb_ops or {}, pour_ops or {}):
        if not isinstance(src, dict):
            continue
        for k, v in src.items():
            if isinstance(v, list):
                merged.setdefault(k, []).extend(v)
            elif v not in (None, "", False) and k not in merged:
                merged[k] = v
    return merged


def has_any_live_pcb_ops(ops: dict[str, Any] | None) -> bool:
    if not isinstance(ops, dict):
        return False
    for k, v in ops.items():
        if k in ("toast_message", "strict_board_link"):
            continue
        if isinstance(v, list) and len(v) > 0:
            return True
        if k == "import_changes_from_sch" and v:
            return True
    return False


def _export_backup_compat(
    cli: Any,
    method_name: str,
    bdir: Path,
    session_id: str | None,
) -> Any:
    """Export pre-mutation backup with `run_drc=False, reuse_any_cached=True`, falling back for legacy mocks."""
    fn = getattr(cli, method_name)
    try:
        return fn(bdir, session_id=session_id, run_drc=False, force_refresh=False, reuse_any_cached=True)
    except TypeError:
        try:
            return fn(bdir, session_id=session_id, run_drc=False, force_refresh=False)
        except TypeError:
            return fn(bdir, session_id=session_id)


def execute_unified_live_push(
    cli: Any,
    *,
    session_id: str | None,
    backup_dir: str | Path,
    live_sch_ops: dict[str, Any] | None = None,
    live_pcb_ops: dict[str, Any] | None = None,
    live_pour_sync_ops: dict[str, Any] | None = None,
    rebuild_copper: bool = True,
    run_drc: bool = True,
    save_after: bool = True,
    highlight_after: bool = True,
) -> dict[str, Any]:
    """Execute a complete live SCH + unified PCB push with ONE backup snapshot, ONE repour, ONE DRC.

    - Reuses the 60s cached snapshot (`run_drc=False, reuse_any_cached=True`) so no redundant `lceda-pro`
      archive export or throwaway pre-backup DRC runs before mutation.
    - Passes `existing_backup_path` to downstream calls so backup export executes at most once.
    - Automatically propagates `net_rename_map` (e.g. `$1N6 -> $1N391`) from schematic `importChanges`
      into all queued PCB lines/vias/pours before running the single unified PCB canvas invoke.
    """
    bdir = Path(backup_dir)
    bdir.mkdir(parents=True, exist_ok=True)
    target_sid = str(session_id).strip() if session_id is not None and str(session_id).strip() else None

    has_sch = bool(live_sch_ops) and any(bool(v) for v in (live_sch_ops or {}).values())
    if has_sch:
        pre_snap = _export_backup_compat(cli, "export_active_project_snapshot", bdir, target_sid)
        has_board_link = any(
            isinstance(b, dict) and b.get("schematicUuid") and b.get("pcbUuid")
            for b in (getattr(pre_snap, "boards", None) or [])
        )
        has_sch_pages = bool(getattr(pre_snap, "schematic_pages", None))
    else:
        pre_snap = _export_backup_compat(cli, "export_active_pcb_snapshot", bdir, target_sid)
        has_board_link = False
        has_sch_pages = False

    sid = str(pre_snap.session_id)
    backup_path = str(pre_snap.snapshot_path)

    pour_ops_filtered = dict(live_pour_sync_ops or {})
    if has_board_link and pour_ops_filtered.get("pad_net_updates"):
        pour_ops_filtered["pad_net_updates"] = []

    live_sch_res: dict[str, Any] | None = None
    net_rename_map: dict[str, str] = {}

    if has_sch and has_sch_pages:
        sch_ops = live_sch_ops or {}
        need_import = has_board_link and bool(
            sch_ops.get("add_components")
            or sch_ops.get("remap_component_pins")
            or sch_ops.get("add_wires")
            or sch_ops.get("modify_wires")
            or sch_ops.get("delete_wires")
        )
        try:
            live_sch_res = cli.apply_live_schematic_operations(
                sch_ops,
                session_id=sid,
                backup_dir=bdir,
                existing_backup_path=backup_path,
                run_erc=True,
                import_to_pcb=need_import,
            )
        except (RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
            return {
                "ok": False,
                "stage": "schematic",
                "aborted_without_save": True,
                "session_id": sid,
                "backup_snapshot_path": backup_path,
                "undo_hint": f"修改前工程快照已备份至 {backup_path}；原理图实时操作异常已中止且未调用 save()。",
                "errors": [str(exc)],
            }
        if not live_sch_res.get("ok"):
            return {
                "ok": False,
                "stage": "schematic",
                "aborted_without_save": True,
                "session_id": sid,
                "backup_snapshot_path": live_sch_res.get("backup_snapshot_path") or backup_path,
                "undo_hint": live_sch_res.get("undo_hint"),
                "errors": live_sch_res.get("errors") or ["Live schematic operation failed"],
                "schematic_ops": live_sch_res,
            }
        net_rename_map = dict(live_sch_res.get("net_rename_map") or {})

    merged_pcb = merge_pcb_and_pour_live_ops(live_pcb_ops, pour_ops_filtered)
    if net_rename_map:
        merged_pcb = remap_live_ops_nets(merged_pcb, net_rename_map)

    live_pcb_res: dict[str, Any] | None = None
    if has_any_live_pcb_ops(merged_pcb):
        try:
            live_pcb_res = cli.apply_live_canvas_operations(
                merged_pcb,
                session_id=sid,
                backup_dir=bdir,
                existing_backup_path=backup_path,
                rebuild_copper=rebuild_copper,
                run_drc=run_drc,
                highlight_after=highlight_after,
                save_after=save_after,
            )
        except (RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
            return {
                "ok": False,
                "stage": "pcb",
                "aborted_without_save": True,
                "session_id": sid,
                "backup_snapshot_path": backup_path,
                "undo_hint": (
                    f"修改前工程快照已备份至 {backup_path}；"
                    "PCB 实时画布操作异常已中止且未调用 save()，可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
                ),
                "errors": [str(exc)],
                "schematic_ops": live_sch_res,
            }
        if not live_pcb_res.get("ok"):
            return {
                "ok": False,
                "stage": "pcb",
                "aborted_without_save": bool(live_pcb_res.get("aborted_without_save", True)),
                "session_id": sid,
                "backup_snapshot_path": backup_path,
                "undo_hint": (
                    f"修改前工程快照已备份至 {backup_path}；"
                    "PCB 实时画布修改失败已中止且未调用 save()，可在嘉立创EDA窗口中按 Ctrl+Z 撤销。"
                ),
                "errors": live_pcb_res.get("errors") or ["Live PCB operation failed"],
                "schematic_ops": live_sch_res,
                "pcb_canvas_ops": live_pcb_res,
            }

    return {
        "ok": True,
        "session_id": sid,
        "backup_snapshot_path": backup_path,
        "backup_cache_hit": bool(getattr(pre_snap, "cache_hit", False)),
        "has_dmt_board_link": has_board_link,
        "net_rename_map": net_rename_map,
        "schematic_ops": live_sch_res,
        "pcb_canvas_ops": live_pcb_res,
        "pcb_pour_sync_ops": None,
        "native_erc": (live_sch_res or {}).get("native_erc"),
        "native_drc": (live_pcb_res or {}).get("native_drc"),
    }
