"""Safe append-only V3 `.epcb2` & `.esch2` patcher.

Split out of `eprj3/parser.py` to keep write/patch logic cleanly separated from
read-only parsing (`pcb_reader.py`) and footprint synthesis (`pcb_patcher_footprints.py`).
"""

from __future__ import annotations

import json
import math
import shutil
import time
import uuid
from pathlib import Path
from typing import Any

from .pcb_patcher_footprints import _PassiveAndIcPatcherMixin
from .pcb_reader import (
    ArcPrimitive,
    ComponentPrimitive,
    LayerInfo,
    LayerPhysInfo,
    LinePrimitive,
    PcbDocument,
    PourPrimitive,
    RawRecord,
    RegionPrimitive,
    ViaPrimitive,
    _transform_v3_path,
    pad_belongs_to_comp_id,
    parse_epcb2_line,
)


class SafeEpcb2Patcher(_PassiveAndIcPatcherMixin):
    """Append-only V3 .epcb2 writer that preserves all original log history safely."""

    def __init__(self, doc: PcbDocument):
        self.doc = doc
        self._next_ticket = doc.max_ticket + 1
        self._pending_lines: list[str] = []
        self._pending_lib_blocks: list[tuple[str, str, list[str]]] = []
        self._added_lib_uuids: set[tuple[str, str]] = set()
        self._std_fp_uuids: dict[str, str] = {}
        self._emitted_nets: set[str] = set(doc.net_types.keys())
        self._allocated_unique_ids: set[str] = {
            str(c.attrs.get("Unique ID") or "").strip()
            for c in doc.components.values()
            if str(c.attrs.get("Unique ID") or "").strip()
        }

    def _alloc_ticket(self) -> int:
        t = self._next_ticket
        self._next_ticket += 1
        return t

    @staticmethod
    def _new_id() -> str:
        # Per v4.1.128 TElementId: 16-char lowercase hexadecimal string
        return uuid.uuid4().hex[:16]

    @staticmethod
    def _format_record(rec_type: str, rec_id: str, ticket: int, inner: dict[str, Any] | None) -> str:
        outer_str = json.dumps(
            {"type": rec_type, "ticket": ticket, "id": rec_id},
            separators=(",", ":"),
            ensure_ascii=False,
        )
        if inner is None:
            return f"{outer_str}|||"
        inner_str = json.dumps(inner, separators=(",", ":"), ensure_ascii=False)
        return f"{outer_str}||{inner_str}|"

    def update_line(self, line: LinePrimitive, **updates: Any) -> str:
        payload = dict(line.raw)
        payload.setdefault("partitionId", "")
        payload.setdefault("groupId", 0)
        payload.setdefault("netName", line.net_name)
        payload.setdefault("layerId", line.layer_id)
        payload.setdefault("startX", line.start_x)
        payload.setdefault("startY", line.start_y)
        payload.setdefault("endX", line.end_x)
        payload.setdefault("endY", line.end_y)
        payload.setdefault("width", line.width)
        payload.setdefault("locked", line.locked)
        payload.setdefault("zIndex", -1)
        payload.update(updates)
        rec = self._format_record("LINE", line.id, self._alloc_ticket(), payload)
        self._pending_lines.append(rec)
        return line.id

    def update_arc(self, arc: ArcPrimitive, **updates: Any) -> str:
        payload = dict(arc.raw)
        payload.setdefault("partitionId", "")
        payload.setdefault("groupId", 0)
        payload.setdefault("netName", arc.net_name)
        payload.setdefault("layerId", arc.layer_id)
        payload.setdefault("startX", arc.start_x)
        payload.setdefault("startY", arc.start_y)
        payload.setdefault("endX", arc.end_x)
        payload.setdefault("endY", arc.end_y)
        payload.setdefault("angle", arc.angle)
        payload.setdefault("width", arc.width)
        payload.setdefault("locked", arc.locked)
        payload.setdefault("arcType", arc.arc_type)
        payload.setdefault("zIndex", -1)
        payload.update(updates)
        rec = self._format_record("ARC", arc.id, self._alloc_ticket(), payload)
        self._pending_lines.append(rec)
        return arc.id

    def add_line(
        self,
        net_name: str,
        layer_id: int,
        start_x: float,
        start_y: float,
        end_x: float,
        end_y: float,
        width: float,
    ) -> str:
        rec_id = self._new_id()
        t_val = self._alloc_ticket()
        sx = round(start_x, 4)
        sy = round(start_y, 4)
        ex = round(end_x, 4)
        ey = round(end_y, 4)
        w_val = round(width, 4)
        payload = {
            "partitionId": "",
            "groupId": 0,
            "netName": net_name,
            "layerId": layer_id,
            "startX": sx,
            "startY": sy,
            "endX": ex,
            "endY": ey,
            "width": w_val,
            "locked": False,
            "zIndex": -1,
        }
        self._pending_lines.append(self._format_record("LINE", rec_id, t_val, payload))
        lp = LinePrimitive(
            id=rec_id,
            ticket=t_val,
            net_name=net_name,
            layer_id=layer_id,
            start_x=sx,
            start_y=sy,
            end_x=ex,
            end_y=ey,
            width=w_val,
            locked=False,
            raw=payload,
        )
        if layer_id == 11:
            self.doc.board_outline.append(lp)
        else:
            self.doc.lines[rec_id] = lp
        return rec_id

    def delete_line(self, line_id: str) -> None:
        self._pending_lines.append(self._format_record("LINE", line_id, self._alloc_ticket(), None))

    def delete_arc(self, arc_id: str) -> None:
        self._pending_lines.append(self._format_record("ARC", arc_id, self._alloc_ticket(), None))

    def delete_via(self, via_id: str) -> None:
        self._pending_lines.append(self._format_record("VIA", via_id, self._alloc_ticket(), None))

    def move_component(
        self,
        comp: ComponentPrimitive,
        new_x: float,
        new_y: float,
        new_angle: float | None = None,
    ) -> dict[str, Any]:
        """Relocate/rotate an existing PCB COMPONENT, shift child ATTRs, and update in-memory pad coordinates."""
        old_x, old_y, old_angle = float(comp.x), float(comp.y), float(comp.angle)
        nx = round(float(new_x), 4)
        ny = round(float(new_y), 4)
        target_angle = round(old_angle if new_angle is None else float(new_angle) % 360.0, 4)

        payload = dict(comp.raw)
        payload["x"] = nx
        payload["y"] = ny
        payload["angle"] = target_angle
        payload.setdefault("partitionId", "")
        payload.setdefault("groupId", 0)
        payload.setdefault("layerId", comp.layer_id)
        payload.setdefault("locked", False)
        payload.setdefault("zIndex", -1)
        self._pending_lines.append(self._format_record("COMPONENT", comp.id, self._alloc_ticket(), payload))

        # Update in-memory component & expanded world pad coordinates/rotations
        rad_delta = math.radians(target_angle - old_angle)
        ca, sa = math.cos(rad_delta), math.sin(rad_delta)

        # Keep component silkscreen/designator child ATTR coordinates properly rotated & translated with the body
        for arec in self.doc.compacted_records.values():
            if (
                arec.rec_type == "ATTR"
                and isinstance(arec.data, dict)
                and str(arec.data.get("parentId") or "") == comp.id
                and arec.data.get("x") is not None
                and arec.data.get("y") is not None
            ):
                na = dict(arec.data)
                rx = float(na["x"]) - old_x
                ry = float(na["y"]) - old_y
                na["x"] = round(nx + rx * ca - ry * sa, 4)
                na["y"] = round(ny + rx * sa + ry * ca, 4)
                arec.data = na
                self._pending_lines.append(self._format_record("ATTR", arec.rec_id, self._alloc_ticket(), na))

        comp.x = nx
        comp.y = ny
        comp.angle = target_angle
        comp.raw = payload
        moved_pads = 0
        for pad in self.doc.pads.values():
            if pad_belongs_to_comp_id(pad.id, comp.id):
                rx = pad.center_x - old_x
                ry = pad.center_y - old_y
                pad.center_x = round(nx + rx * ca - ry * sa, 4)
                pad.center_y = round(ny + rx * sa + ry * ca, 4)
                pad.pad_angle = round((pad.pad_angle + (target_angle - old_angle)) % 360.0, 4)
                moved_pads += 1

        # Keep expanded footprint Multi-Layer slot/NPTH FILL coordinates aligned with moved component
        for fl in self.doc.fills.values():
            if pad_belongs_to_comp_id(fl.id, comp.id) and fl.layer_id == 12 and isinstance(fl.raw, dict) and fl.raw.get("path"):
                fl.path = _transform_v3_path(fl.raw.get("path") or [], nx, ny, target_angle, comp.layer_id == 2)

        return {
            "component_id": comp.id,
            "designator": comp.designator,
            "old_x": round(old_x, 4),
            "old_y": round(old_y, 4),
            "old_angle": round(old_angle, 4),
            "new_x": nx,
            "new_y": ny,
            "new_angle": target_angle,
            "moved_pads": moved_pads,
        }

    def set_component_designator_pos(
        self,
        comp: ComponentPrimitive,
        x: float,
        y: float,
        angle: float = 0.0,
        origin: str | None = "LEFT_BOTTOM",
        font_size: float | None = None,
        stroke_width: float | None = None,
    ) -> bool:
        """Explicitly position a component's silkscreen Designator ATTR cleanly inside the board."""
        matching = [
            arec
            for arec in self.doc.compacted_records.values()
            if arec.rec_type == "ATTR"
            and isinstance(arec.data, dict)
            and str(arec.data.get("parentId") or "") == comp.id
            and str(arec.data.get("key") or "") == "Designator"
        ]
        if not matching:
            return False
        matching.sort(
            key=lambda r: (
                1 if isinstance(r.data, dict) and r.data.get("valueVisible") is not False else 0,
                int(getattr(r, "ticket", 0) or 0),
                str(r.rec_id),
            )
        )
        keep_rec = matching[-1]
        for dup_rec in matching[:-1]:
            self._pending_lines.append(self._format_record("ATTR", dup_rec.rec_id, self._alloc_ticket(), None))
            self.doc.compacted_records.pop(("ATTR", dup_rec.rec_id), None)
        na = dict(keep_rec.data)
        na["x"] = round(float(x), 4)
        na["y"] = round(float(y), 4)
        na["angle"] = round(float(angle) % 360.0, 4)
        if font_size is not None:
            na["fontSize"] = round(max(26.0, float(font_size)), 4)
        if stroke_width is not None:
            na["strokeWidth"] = round(max(5.0, float(stroke_width)), 4)
        if origin:
            na["origin"] = origin
        keep_rec.data = na
        self._pending_lines.append(self._format_record("ATTR", keep_rec.rec_id, self._alloc_ticket(), na))
        return True

    def set_board_outline_rect(
        self,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        *,
        corner_radius_mil: float = 40.0,
        width_mil: float = 10.0,
    ) -> str:
        """Replace PCB Board Outline with a native EasyEDA Pro V3 POLY (`polyType='BOARD_OUTLINE'`, `layerId=11`)."""
        # Tombstone any existing L11 LINE/ARC/RECT or BOARD_OUTLINE POLY records
        for (rtype, rid), rec in list(self.doc.compacted_records.items()):
            if not isinstance(rec.data, dict):
                continue
            lid = int(rec.data.get("layerId", 0) or 0)
            is_outline = (lid == 11) or (rtype == "POLY" and str(rec.data.get("polyType") or "") == "BOARD_OUTLINE")
            if not is_outline:
                continue
            if rtype == "LINE":
                self.delete_line(rid)
                self.doc.lines.pop(rid, None)
            elif rtype in ("POLY", "ARC", "RECT"):
                self._pending_lines.append(self._format_record(rtype, rid, self._alloc_ticket(), None))
                if rtype == "ARC":
                    self.doc.arcs.pop(rid, None)
            self.doc.compacted_records.pop((rtype, rid), None)
        self.doc.board_outline.clear()

        lx, rx = round(min(x0, x1), 4), round(max(x0, x1), 4)
        by, ty = round(min(y0, y1), 4), round(max(y0, y1), 4)
        w = round(rx - lx, 4)
        h = round(ty - by, 4)
        cr = round(max(0.0, min(float(corner_radius_mil), min(w, h) * 0.25)), 4)

        rec_id = self._new_id()
        t_val = self._alloc_ticket()
        # EasyEDA V3 "R" rect uses top-left (lx, ty) in Y-up coordinates
        payload = {
            "partitionId": "",
            "groupId": 0,
            "netName": "",
            "layerId": 11,
            "width": round(float(width_mil), 4),
            "path": ["R", lx, ty, w, h, 0, cr],
            "locked": False,
            "zIndex": -1,
            "polyType": "BOARD_OUTLINE",
        }
        self._pending_lines.append(self._format_record("POLY", rec_id, t_val, payload))
        self.doc.compacted_records[("POLY", rec_id)] = RawRecord(
            "PCB", self.doc.doc_uuid, self.doc.client, "POLY", rec_id, t_val, payload, -1
        )
        # Update in-memory doc.board_outline so A* router & preflight immediately use the new boundary
        pts = [(lx, by), (rx, by), (rx, ty), (lx, ty), (lx, by)]
        for i in range(4):
            self.doc.board_outline.append(
                LinePrimitive(
                    id=f"{rec_id}_p0_{i}",
                    ticket=t_val,
                    net_name="",
                    layer_id=11,
                    start_x=pts[i][0],
                    start_y=pts[i][1],
                    end_x=pts[i + 1][0],
                    end_y=pts[i + 1][1],
                    width=float(width_mil),
                    locked=False,
                    raw=payload,
                )
            )
        return rec_id

    @staticmethod
    def _format_dochead(doc_type: str, doc_uuid: str, client: str = "rf_pilot") -> str:
        now_ms = int(time.time() * 1000)
        inner = {
            "docType": doc_type,
            "client": client or "rf_pilot",
            "uuid": doc_uuid,
            "updateTime": now_ms,
            "version": str(now_ms),
            "editVersion": "2.3.0",
            "user": {},
        }
        return f'{{"type":"DOCHEAD"}}||{json.dumps(inner, separators=(",", ":"), ensure_ascii=False)}|'

    def _ensure_net_record(self, net_name: str) -> None:
        n = (net_name or "").strip()
        if not n or n in self._emitted_nets:
            return
        self._emitted_nets.add(n)
        self.doc.net_types.setdefault(n, "")
        rec_id = json.dumps(["NET", n], separators=(",", ":"), ensure_ascii=False)
        self._pending_lines.append(
            self._format_record(
                "NET",
                rec_id,
                self._alloc_ticket(),
                {
                    "netType": None,
                    "specialColor": None,
                    "retLine": True,
                    "differentialName": None,
                    "isPositiveNet": False,
                    "equalLengthGroupName": None,
                },
            )
        )

    def add_via(
        self,
        center_x: float,
        center_y: float,
        net_name: str = "GND",
        hole_diameter: float = 11.811,
        via_diameter: float = 23.622,
        via_type: str = "NORMAL",
    ) -> str:
        """Append a PCB VIA record supporting both NORMAL (power/signal) and SUTURE (stitching) vias."""
        self._ensure_net_record(net_name)
        rec_id = self._new_id()
        vt = str(via_type or "NORMAL").upper()
        t_val = self._alloc_ticket()
        payload = {
            "partitionId": "",
            "groupId": 0,
            "locked": False,
            "zIndex": 1,
            "netName": net_name,
            "ruleName": "default",
            "centerX": round(center_x, 4),
            "centerY": round(center_y, 4),
            "holeDiameter": round(hole_diameter, 4),
            "viaDiameter": round(via_diameter, 4),
            "viaType": vt,
            "topSolderExpansion": None,
            "bottomSolderExpansion": None,
            "unusedInnerLayers": [],
        }
        self._pending_lines.append(self._format_record("VIA", rec_id, t_val, payload))
        self.doc.vias[rec_id] = ViaPrimitive(
            id=rec_id,
            ticket=t_val,
            net_name=net_name,
            center_x=round(center_x, 4),
            center_y=round(center_y, 4),
            hole_diameter=round(hole_diameter, 4),
            via_diameter=round(via_diameter, 4),
            via_type=vt,
            locked=False,
            raw=payload,
        )
        return rec_id

    def update_pad_net(
        self,
        comp_id: str,
        pad_num: str,
        pad_eid: str = "",
        new_net: str = "",
    ) -> str:
        """Append a PAD_NET record (deriving pad_eid from PadPrimitive.id when empty) and sync standalone PAD."""
        pnum_str = str(pad_num).strip()
        resolved_eid = str(pad_eid or "").strip()

        if not resolved_eid:
            # 1) Derive from expanded PadPrimitive.id (`f"{comp.id}{pad_rec.rec_id}"`)
            for pad in self.doc.pads.values():
                if pad_belongs_to_comp_id(pad.id, comp_id) and str(pad.num).strip() == pnum_str:
                    resolved_eid = pad.id[len(comp_id) :]
                    break
        if not resolved_eid:
            # 2) Look up existing PAD_NET records
            for rec in self.doc.compacted_records.values():
                if rec.rec_type == "PAD_NET":
                    try:
                        arr = json.loads(rec.rec_id)
                        if isinstance(arr, list) and len(arr) >= 4 and str(arr[1]) == comp_id and str(arr[2]) == pnum_str:
                            resolved_eid = str(arr[3])
                            break
                    except json.JSONDecodeError:
                        continue
        if not resolved_eid:
            # 3) Look up component's FOOTPRINT pad records
            comp_obj = self.doc.components.get(comp_id)
            fp_uuid = str(comp_obj.attrs.get("Footprint") or "") if comp_obj else ""
            if fp_uuid and fp_uuid in self.doc.footprint_pad_eids:
                resolved_eid = self.doc.footprint_pad_eids[fp_uuid].get(pnum_str, "")
        if not resolved_eid:
            resolved_eid = f"p{pnum_str}"

        if new_net:
            self._ensure_net_record(new_net)

        rec_id = json.dumps(["PAD_NET", comp_id, pnum_str, resolved_eid], separators=(",", ":"), ensure_ascii=False)
        t_val = self._alloc_ticket()
        payload = {
            "partitionId": "",
            "padNet": new_net,
            "padLen": None,
            "propagationDelay": None,
            "attrsMap": {},
        }
        self._pending_lines.append(self._format_record("PAD_NET", rec_id, t_val, payload))

        # Also update standalone PAD record if one exists directly in PCB records
        for cand_pad_id in (resolved_eid, f"{comp_id}{resolved_eid}"):
            if ("PAD", cand_pad_id) in self.doc.compacted_records and cand_pad_id in self.doc.pads:
                pad_obj = self.doc.pads[cand_pad_id]
                pad_payload = dict(pad_obj.raw)
                pad_payload["netName"] = new_net
                self._pending_lines.append(self._format_record("PAD", cand_pad_id, self._alloc_ticket(), pad_payload))
                pad_obj.net_name = new_net

        # Update in-memory PcbDocument state
        self.doc.component_pin_nets.setdefault(comp_id, {})[pnum_str] = new_net
        if comp_id in self.doc.component_pin_meta and pnum_str in self.doc.component_pin_meta[comp_id]:
            self.doc.component_pin_meta[comp_id][pnum_str]["net"] = new_net
        for pad in self.doc.pads.values():
            if (pad.id == f"{comp_id}{resolved_eid}") or (
                pad_belongs_to_comp_id(pad.id, comp_id) and str(pad.num).strip() == pnum_str
            ):
                pad.net_name = new_net
        return rec_id

    def update_via_net(self, via_id: str, new_net: str) -> bool:
        """Reassign an existing PCB VIA record's `netName` cleanly (e.g., via-in-pad net ownership)."""
        v = self.doc.vias.get(via_id)
        if v is None:
            return False
        if new_net:
            self._ensure_net_record(new_net)
        payload = dict(v.raw)
        payload["netName"] = new_net
        self._pending_lines.append(self._format_record("VIA", via_id, self._alloc_ticket(), payload))
        v.net_name = new_net
        v.raw = payload
        return True

    def _clip_pour_polygon(
        self,
        coords: list[tuple[float, float]],
        layer_id: int,
        outline_inset_mil: float = 10.0,
    ) -> list[list[Any]]:
        from shapely.geometry import Polygon
        from .geometry import parse_complex_polygon

        if len(coords) < 3:
            raise ValueError("Pour polygon requires at least 3 vertices")
        poly = Polygon(coords)
        if not poly.is_valid:
            poly = poly.buffer(0)

        board_poly = self._board_outline_polygon()
        if board_poly is not None and not board_poly.is_empty:
            from ..engine.outline_geom import safe_inset_board_polygon

            inset_board = (
                safe_inset_board_polygon(board_poly, max(outline_inset_mil, 0.0))
                if outline_inset_mil > 0
                else board_poly
            )
            if inset_board.is_empty:
                inset_board = board_poly
            poly = poly.intersection(inset_board)

        for rg in self.doc.regions.values():
            if not rg.prohibits_copper_or_plane and str(rg.region_type).upper() != "PROHIBIT":
                continue
            if rg.layer_id not in (layer_id, 0, 12):
                continue
            kg = parse_complex_polygon(rg.path)
            if kg is not None and not kg.is_empty:
                poly = poly.difference(kg)

        if poly.is_empty:
            raise ValueError("Pour polygon became empty after board_outline inset and PROHIBIT keepout clipping")
        if hasattr(poly, "geoms"):
            polys = [g for g in poly.geoms if hasattr(g, "exterior") and not g.is_empty]
            if not polys:
                raise ValueError("Pour polygon produced no valid polygon after clipping")
            poly = max(polys, key=lambda g: g.area)

        def _ring_to_v3(ring_coords: Any) -> list[Any]:
            pts = [(round(float(x), 4), round(float(y), 4)) for x, y in ring_coords]
            if len(pts) >= 2 and (abs(pts[0][0] - pts[-1][0]) > 1e-4 or abs(pts[0][1] - pts[-1][1]) > 1e-4):
                pts.append(pts[0])
            arr: list[Any] = [pts[0][0], pts[0][1], "L"]
            for px_v, py_v in pts[1:]:
                arr.extend([px_v, py_v])
            return arr

        v3_path: list[list[Any]] = [_ring_to_v3(poly.exterior.coords)]
        for interior in poly.interiors:
            v3_path.append(_ring_to_v3(interior.coords))
        return v3_path

    def reshape_pour(
        self,
        pour: PourPrimitive,
        new_coords: list[tuple[float, float]],
        net_name: str | None = None,
        outline_inset_mil: float = 10.0,
    ) -> str:
        """Reshape a POUR polygon (clipped to board_outline inset & PROHIBIT keepouts) and delete stale POURED records."""
        target_net = net_name if net_name is not None else pour.net_name
        if target_net:
            self._ensure_net_record(target_net)
        clipped_path = self._clip_pour_polygon(new_coords, pour.layer_id, outline_inset_mil=outline_inset_mil)

        payload = dict(pour.raw)
        payload.setdefault("partitionId", "")
        payload.setdefault("groupId", 0)
        payload.setdefault("width", 1)
        payload.setdefault("pourType", {"pourType": "SOLID", "fineness": 8})
        payload.setdefault("keepIsland", False)
        payload.setdefault("locked", False)
        payload.setdefault("zIndex", -1)
        payload["netName"] = target_net
        payload["layerId"] = pour.layer_id
        payload["name"] = pour.name
        payload["order"] = pour.order
        payload["path"] = clipped_path

        t_val = self._alloc_ticket()
        self._pending_lines.append(self._format_record("POUR", pour.id, t_val, payload))
        self.doc.pours[pour.id] = PourPrimitive(
            id=pour.id,
            ticket=t_val,
            net_name=target_net,
            layer_id=pour.layer_id,
            name=pour.name,
            order=pour.order,
            path=clipped_path,
            raw=payload,
        )

        # Delete stale POURED records targeting this POUR so offline Shapely checks read the reshaped POUR polygon
        stale_ids = [pd.id for pd in self.doc.poured.values() if pd.target_pour_id == pour.id]
        for pd_id in stale_ids:
            self._pending_lines.append(self._format_record("POURED", pd_id, self._alloc_ticket(), None))
            self.doc.poured.pop(pd_id, None)
        return pour.id

    def add_pour(
        self,
        net_name: str,
        layer_id: int,
        coords: list[tuple[float, float]],
        name: str = "",
        order: int = 0,
        outline_inset_mil: float = 10.0,
    ) -> str:
        """Append a new POUR copper polygon (clipped against board_outline inset & PROHIBIT keepouts)."""
        self._ensure_net_record(net_name)
        clipped_path = self._clip_pour_polygon(coords, layer_id, outline_inset_mil=outline_inset_mil)
        rec_id = self._new_id()
        pour_name = name or f"POUR_{net_name}_{layer_id}"
        t_val = self._alloc_ticket()
        payload = {
            "partitionId": "",
            "groupId": 0,
            "netName": net_name,
            "layerId": layer_id,
            "width": 1,
            "name": pour_name,
            "order": int(order),
            "path": clipped_path,
            "pourType": {"pourType": "SOLID", "fineness": 8},
            "keepIsland": False,
            "locked": False,
            "zIndex": -1,
        }
        self._pending_lines.append(self._format_record("POUR", rec_id, t_val, payload))
        self.doc.pours[rec_id] = PourPrimitive(
            id=rec_id,
            ticket=t_val,
            net_name=net_name,
            layer_id=layer_id,
            name=pour_name,
            order=int(order),
            path=clipped_path,
            raw=payload,
        )
        return rec_id

    def add_stitching_via(
        self,
        center_x: float,
        center_y: float,
        net_name: str = "GND",
        hole_diameter: float = 11.811,  # 0.3 mm standard JLCPCB via
        via_diameter: float = 23.622,  # 0.6 mm outer pad
    ) -> str:
        rec_id = self._new_id()
        payload = {
            "partitionId": "",
            "groupId": 0,
            "locked": False,
            "zIndex": 1,
            "netName": net_name,
            "ruleName": "default",
            "centerX": round(center_x, 4),
            "centerY": round(center_y, 4),
            "holeDiameter": round(hole_diameter, 4),
            "viaDiameter": round(via_diameter, 4),
            "viaType": "SUTURE",  # v4.1.128 EViaType.SUTURE (stitching via)
            "topSolderExpansion": None,
            "bottomSolderExpansion": None,
            "unusedInnerLayers": [],
        }
        self._pending_lines.append(self._format_record("VIA", rec_id, self._alloc_ticket(), payload))
        return rec_id

    def add_keepout_region(
        self,
        layer_id: int,
        rect_xywh: tuple[float, float, float, float],
        name: str = "RF_ANT_KEEPOUT",
        prohibit_types: list[str] | None = None,
    ) -> str:
        rec_id = self._new_id()
        x, y, w, h = rect_xywh
        # Build explicit closed L-polygon so both EasyEDA & Shapely read unambiguously
        poly = [
            round(x, 4),
            round(y, 4),
            "L",
            round(x + w, 4),
            round(y, 4),
            round(x + w, 4),
            round(y + h, 4),
            round(x, 4),
            round(y + h, 4),
            round(x, 4),
            round(y, 4),
        ]
        t_val = self._alloc_ticket()
        ptypes = list(prohibit_types or ["TRACK", "COPPER", "PLANE"])
        payload = {
            "partitionId": "",
            "groupId": 0,
            "locked": False,
            "layerId": layer_id,
            "width": 1,
            "regionType": "PROHIBIT",
            "prohibitType": ptypes,
            "path": [poly],
            "name": name,
        }
        self._pending_lines.append(self._format_record("REGION", rec_id, t_val, payload))
        self.doc.regions[rec_id] = RegionPrimitive(
            id=rec_id,
            ticket=t_val,
            layer_id=layer_id,
            prohibit_types=ptypes,
            path=[poly],
            region_type="PROHIBIT",
            name=name,
            raw=payload,
        )
        return rec_id

    def add_keepout_polygon(
        self,
        layer_id: int,
        coords: list[tuple[float, float]],
        name: str = "MODULE_ANT_KEEPOUT",
        prohibit_types: list[str] | None = None,
    ) -> str:
        """Append a polygonal PROHIBIT keepout REGION (supports rotated module antenna zones)."""
        rec_id = self._new_id()
        pts = list(coords)
        if len(pts) >= 2 and (abs(pts[0][0] - pts[-1][0]) > 1e-4 or abs(pts[0][1] - pts[-1][1]) > 1e-4):
            pts.append(pts[0])
        poly: list[Any] = [round(pts[0][0], 4), round(pts[0][1], 4), "L"]
        for px, py in pts[1:]:
            poly.extend([round(px, 4), round(py, 4)])
        t_val = self._alloc_ticket()
        ptypes = list(prohibit_types or ["TRACK", "COPPER", "PLANE"])
        payload = {
            "partitionId": "",
            "groupId": 0,
            "locked": False,
            "layerId": layer_id,
            "width": 1,
            "regionType": "PROHIBIT",
            "prohibitType": ptypes,
            "path": [poly],
            "name": name,
        }
        self._pending_lines.append(self._format_record("REGION", rec_id, t_val, payload))
        self.doc.regions[rec_id] = RegionPrimitive(
            id=rec_id,
            ticket=t_val,
            layer_id=layer_id,
            prohibit_types=ptypes,
            path=[poly],
            region_type="PROHIBIT",
            name=name,
            raw=payload,
        )
        return rec_id

    def update_component_attrs(self, comp: ComponentPrimitive, attr_updates: dict[str, Any]) -> str:
        """Append a monotonic-ticket PCB COMPONENT record updating component BOM/electrical attributes."""
        payload = dict(comp.raw)
        raw_attrs = payload.get("attrs") if isinstance(payload.get("attrs"), dict) else {}
        merged_attrs: dict[str, str] = {
            str(k): str(v)
            for k, v in raw_attrs.items()
            if v is not None and isinstance(v, (str, int, float))
        }
        for k, v in attr_updates.items():
            if v is not None and str(v) != "":
                merged_attrs[str(k)] = str(v)
        payload["attrs"] = merged_attrs
        payload.setdefault("partitionId", "")
        payload.setdefault("groupId", 0)
        payload.setdefault("layerId", comp.layer_id)
        payload.setdefault("x", comp.x)
        payload.setdefault("y", comp.y)
        payload.setdefault("angle", comp.angle)
        payload.setdefault("locked", False)
        payload.setdefault("zIndex", -1)
        rec = self._format_record("COMPONENT", comp.id, self._alloc_ticket(), payload)
        self._pending_lines.append(rec)
        # Also update any existing PCB child ATTR records (e.g. Value / Supplier Part silkscreen labels)
        for arec in self.doc.compacted_records.values():
            if arec.rec_type != "ATTR" or not isinstance(arec.data, dict):
                continue
            if str(arec.data.get("parentId") or "") != comp.id:
                continue
            akey = str(arec.data.get("key") or "")
            if akey in attr_updates and attr_updates[akey] is not None and str(attr_updates[akey]) != "":
                new_adata = dict(arec.data)
                new_adata["value"] = str(attr_updates[akey])
                self._pending_lines.append(
                    self._format_record("ATTR", arec.rec_id, self._alloc_ticket(), new_adata)
                )
        return comp.id

    def write_stackup_layer_phys(
        self,
        prepreg_h_mil: float,
        er: float,
        loss_tangent: float,
        material_label: str,
        outer_cu_mil: float = 1.378,
        inner_cu_mil: float = 0.598,
        total_board_mil: float = 62.99,
    ) -> list[str]:
        """Persist physical dielectric stackup (SUBSTRATE LAYER + LAYER_PHYS) into .epcb2."""
        copper_ids = self.doc.copper_layer_ids() or [1, 2]
        written_ids: list[str] = []
        n_cu = len(copper_ids)
        if n_cu < 2:
            return written_ids

        # Allocate or reuse substrate layer IDs (50, 51, ...) between consecutive copper layers
        existing_subs = sorted(
            lid for lid, info in self.doc.layers.items() if info.layer_type == "SUBSTRATE"
        )
        sub_ids: list[int] = []
        next_cand = 50
        for idx in range(n_cu - 1):
            if idx < len(existing_subs):
                sub_ids.append(existing_subs[idx])
            else:
                while next_cand in self.doc.layers or next_cand in sub_ids:
                    next_cand += 1
                sub_lid = next_cand
                sub_ids.append(sub_lid)
                sub_lname = f"Dielectric_{idx + 1}_{material_label}"
                lid_json = json.dumps(["LAYER", sub_lid], separators=(",", ":"))
                self._pending_lines.append(
                    self._format_record(
                        "LAYER",
                        lid_json,
                        self._alloc_ticket(),
                        {
                            "layerId": sub_lid,
                            "layerType": "SUBSTRATE",
                            "layerName": sub_lname,
                            "use": True,
                            "show": True,
                            "locked": False,
                            "activeColor": "#808080",
                            "activateTransparency": 1,
                            "inactiveColor": "#404040",
                            "inactiveTransparency": 1,
                        },
                    )
                )
                self.doc.layers[sub_lid] = LayerInfo(
                    layer_id=sub_lid,
                    layer_type="SUBSTRATE",
                    layer_name=sub_lname,
                    used=True,
                    order_index=len(self.doc.layers),
                )

        cu_sum = 2 * outer_cu_mil + max(0, n_cu - 2) * inner_cu_mil
        if n_cu == 2:
            d_heights = [round(max(total_board_mil - cu_sum, prepreg_h_mil), 4)]
        else:
            rem = max(total_board_mil - cu_sum - 2 * prepreg_h_mil, 4.0 * max(1, n_cu - 3))
            mid_each = round(rem / max(1, n_cu - 3), 4)
            d_heights = [round(prepreg_h_mil, 4)] + [mid_each] * (n_cu - 3) + [round(prepreg_h_mil, 4)]

        z_idx = 1
        for i, cu_lid in enumerate(copper_ids):
            cu_th = round(outer_cu_mil if i in (0, n_cu - 1) else inner_cu_mil, 4)
            cu_rec_id = json.dumps(["LAYER_PHYS", cu_lid], separators=(",", ":"))
            self._pending_lines.append(
                self._format_record(
                    "LAYER_PHYS",
                    cu_rec_id,
                    self._alloc_ticket(),
                    {
                        "material": "COPPER",
                        "thickness": cu_th,
                        "permittivity": None,
                        "lossTangent": None,
                        "isKeepIsland": True,
                        "zIndex": z_idx,
                    },
                )
            )
            self.doc.layer_phys[cu_lid] = LayerPhysInfo(
                layer_id=cu_lid,
                material="COPPER",
                thickness_mil=cu_th,
                permittivity=None,
                loss_tangent=None,
                z_index=z_idx,
            )
            written_ids.append(cu_rec_id)
            z_idx += 1

            if i < len(sub_ids):
                sub_lid = sub_ids[i]
                is_outer_pp = i in (0, len(sub_ids) - 1)
                sub_mat = material_label if is_outer_pp else "FR4_CORE"
                sub_er = round(er, 3)
                sub_df = round(loss_tangent, 4)
                sub_rec_id = json.dumps(["LAYER_PHYS", sub_lid], separators=(",", ":"))
                self._pending_lines.append(
                    self._format_record(
                        "LAYER_PHYS",
                        sub_rec_id,
                        self._alloc_ticket(),
                        {
                            "material": sub_mat,
                            "thickness": d_heights[i],
                            "permittivity": sub_er,
                            "lossTangent": sub_df,
                            "isKeepIsland": True,
                            "zIndex": z_idx,
                        },
                    )
                )
                self.doc.layer_phys[sub_lid] = LayerPhysInfo(
                    layer_id=sub_lid,
                    material=sub_mat,
                    thickness_mil=d_heights[i],
                    permittivity=sub_er,
                    loss_tangent=sub_df,
                    z_index=z_idx,
                )
                written_ids.append(sub_rec_id)
                z_idx += 1
        return written_ids

    @property
    def pending_count(self) -> int:
        return len(self._pending_lines) + sum(len(blk[2]) for blk in self._pending_lib_blocks)

    def write_to_project(
        self,
        output_project_dir: str | Path,
        sch_replacements_by_des: dict[str, dict[str, str]] | None = None,
        sch_patchers: Any | None = None,
    ) -> Path:
        """Clone the source .eprj3 project to output_project_dir and append PCB (+ optional SCH) patches cleanly (LF)."""
        src_epcb2 = self.doc.source_path
        out_dir = Path(output_project_dir)

        is_pcb_subdir = src_epcb2.parent.name.lower() == "pcb"
        src_proj_dir = src_epcb2.parent.parent if is_pcb_subdir else src_epcb2.parent
        sibling_exts = {".esch2", ".eprj3", ".elib2", ".efoo2", ".edev2", ".esym2"}
        is_flat_project = (not is_pcb_subdir) and any(
            (sib.is_file() and sib.suffix.lower() in sibling_exts)
            or (sib.is_dir() and sib.name.lower() in ("sch", "library"))
            for sib in src_epcb2.parent.iterdir()
        )
        out_resolved = out_dir.resolve()
        src_resolved = src_proj_dir.resolve()
        if out_resolved == src_resolved:
            raise ValueError(
                f"Refusing to overwrite source project directory: out={out_resolved}, src={src_resolved}"
            )
        if (is_pcb_subdir or is_flat_project) and (
            src_resolved in out_resolved.parents or out_resolved in src_resolved.parents
        ):
            raise ValueError(
                f"Refusing to nest output directory inside/around source project directory: out={out_resolved}, src={src_resolved}"
            )

        # Detect if source lives inside a .eprj3 folder (e.g., <proj>/pcb/PCB1.epcb2)
        if is_pcb_subdir:
            if out_dir.exists():
                shutil.rmtree(out_dir)
            shutil.copytree(src_proj_dir, out_dir)
            target_epcb2 = out_dir / "pcb" / src_epcb2.name
        else:
            out_dir.mkdir(parents=True, exist_ok=True)
            target_epcb2 = out_dir / src_epcb2.name
            shutil.copy2(src_epcb2, target_epcb2)
            # Copy sibling project files when .epcb2 sits at project root (e.g. LAB5)
            sibling_exts = {".esch2", ".eprj3", ".elib2", ".efoo2", ".edev2", ".esym2"}
            src_epcb2_res = src_epcb2.resolve()
            for sib in sorted(src_epcb2.parent.iterdir()):
                if sib.is_file() and sib.suffix.lower() in sibling_exts and sib.resolve() != src_epcb2_res:
                    shutil.copy2(sib, out_dir / sib.name)

        raw_lines = src_epcb2.read_text(encoding="utf-8", errors="replace").splitlines()
        insert_at = self.doc.pcb_block_end_line
        # Guard against source files whose final record before insertion omits closing `|` (or deletion `||` missing 3rd `|`)
        if insert_at > 0:
            prev_ln = raw_lines[insert_at - 1].rstrip()
            if (prev_ln.endswith("||") and not prev_ln.endswith("|||")) or (prev_ln and not prev_ln.endswith("|")):
                raw_lines[insert_at - 1] = prev_ln + "|"
        patched_lines = raw_lines[:insert_at] + self._pending_lines + raw_lines[insert_at:]

        # Insert any newly created FOOTPRINT / DEVICE DOCHEAD blocks before pcb_block_start_line
        if self._pending_lib_blocks:
            existing_lib_keys: set[tuple[str, str]] = set()
            for ln in patched_lines:
                parsed = parse_epcb2_line(ln)
                if parsed and str(parsed[0].get("type", "")) == "DOCHEAD" and isinstance(parsed[1], dict):
                    dt = str(parsed[1].get("docType", ""))
                    du = str(parsed[1].get("uuid", ""))
                    if dt in ("FOOTPRINT", "DEVICE", "SYMBOL") and du:
                        existing_lib_keys.add((dt, du))
            lib_lines: list[str] = []
            for dtype, duuid, blk in self._pending_lib_blocks:
                if (dtype, duuid) not in existing_lib_keys:
                    lib_lines.extend(blk)
                    existing_lib_keys.add((dtype, duuid))
            if lib_lines:
                lib_ins = min(self.doc.pcb_block_start_line, len(patched_lines))
                if lib_ins > 0:
                    prev_ln = patched_lines[lib_ins - 1].rstrip()
                    if (prev_ln.endswith("||") and not prev_ln.endswith("|||")) or (prev_ln and not prev_ln.endswith("|")):
                        patched_lines[lib_ins - 1] = prev_ln + "|"
                patched_lines = patched_lines[:lib_ins] + lib_lines + patched_lines[lib_ins:]

        # Apply attached SafeEschPatcher instance(s) if provided
        if sch_patchers is not None:
            if isinstance(sch_patchers, dict):
                sp_list = list(sch_patchers.values())
            elif isinstance(sch_patchers, (list, tuple, set)):
                sp_list = list(sch_patchers)
            else:
                sp_list = [sch_patchers]

            cloned_eschs = sorted(out_dir.rglob("*.esch2"))
            src_epcb2_res = src_epcb2.resolve()
            for sp in sp_list:
                if not (hasattr(sp, "apply_to_lines") and hasattr(sp, "doc")):
                    continue
                sp_src = Path(sp.doc.source_path)
                if sp_src.resolve() == src_epcb2_res:
                    patched_lines = sp.apply_to_lines(patched_lines)
                else:
                    # Match by relative path or filename inside out_dir
                    matched_esch: Path | None = None
                    try:
                        rel = sp_src.resolve().relative_to(src_resolved)
                        cand = out_dir / rel
                        if cand.is_file():
                            matched_esch = cand
                    except ValueError:
                        pass
                    if matched_esch is None:
                        matched_esch = next((p for p in cloned_eschs if p.name == sp_src.name), None)
                    if matched_esch is not None and matched_esch.is_file():
                        sch_raw = matched_esch.read_text(encoding="utf-8", errors="replace").splitlines()
                        new_sch_lines = _avoid_trailing_tombstone_eof(sp.apply_to_lines(sch_raw))
                        with matched_esch.open("w", encoding="utf-8", newline="\n") as sf:
                            sf.write("\n".join(new_sch_lines) + "\n")

        if sch_replacements_by_des:
            # 1) Patch embedded SCH_PAGE blocks if present inside .epru / combined source
            patched_lines, _ = patch_schematic_v3_lines(patched_lines, sch_replacements_by_des)
            # 2) Patch standalone companion *.esch2 schematic files inside cloned project folder
            for esch_path in sorted(out_dir.rglob("*.esch2")):
                sch_raw = esch_path.read_text(encoding="utf-8", errors="replace").splitlines()
                new_sch_lines, touched = patch_schematic_v3_lines(sch_raw, sch_replacements_by_des)
                if touched:
                    with esch_path.open("w", encoding="utf-8", newline="\n") as sf:
                        sf.write("\n".join(_avoid_trailing_tombstone_eof(new_sch_lines)) + "\n")

        patched_lines = _avoid_trailing_tombstone_eof(patched_lines)
        with target_epcb2.open("w", encoding="utf-8", newline="\n") as f:
            f.write("\n".join(patched_lines) + "\n")
        return target_epcb2


def _avoid_trailing_tombstone_eof(lines: list[str]) -> list[str]:
    """Never emit `|||` tombstones as the final line(s) of a V3 file (`lceda-pro` throws `DATA_NOT_JSON` at EOF)."""
    out = [ln for ln in lines if ln.strip()]
    tail_tombs: list[str] = []
    while out and out[-1].rstrip().endswith("|||"):
        tail_tombs.insert(0, out.pop())
    if not tail_tombs:
        return out
    if not out:
        return tail_tombs
    tomb_keys: set[tuple[str, str]] = set()
    for tln in tail_tombs:
        pt = parse_epcb2_line(tln)
        if pt is not None:
            tomb_keys.add((str(pt[0].get("type") or ""), str(pt[0].get("id") or "")))
    # Insert trailing tombstones right before the last live non-DOCHEAD record with a disjoint (type, id)
    ins_idx: int | None = None
    for i in range(len(out) - 1, -1, -1):
        p = parse_epcb2_line(out[i])
        if p is None:
            continue
        rt = str(p[0].get("type") or "")
        rid = str(p[0].get("id") or "")
        if rt == "DOCHEAD":
            break
        if p[1] is not None and (rt, rid) not in tomb_keys:
            ins_idx = i
            break
    if ins_idx is None:
        return out + tail_tombs
    return out[:ins_idx] + tail_tombs + out[ins_idx:]


def patch_schematic_v3_lines(
    raw_lines: list[str],
    replacements_by_des: dict[str, dict[str, str]],
) -> tuple[list[str], list[str]]:
    """Append monotonic-ticket V3 ATTR records to SCH_PAGE/SCHEMATIC blocks for matching Designators."""
    if not replacements_by_des:
        return raw_lines, []

    want_upper = {k.strip().upper(): v for k, v in replacements_by_des.items() if k.strip()}
    # Identify all SCH_PAGE / SCHEMATIC block ranges [start_idx, end_idx)
    blocks: list[tuple[int, int]] = []
    cur_start: int | None = None
    for idx, line in enumerate(raw_lines):
        parsed = parse_epcb2_line(line)
        if parsed is None:
            continue
        outer, inner = parsed
        if str(outer.get("type", "")) == "DOCHEAD":
            if cur_start is not None:
                blocks.append((cur_start, idx))
                cur_start = None
            if isinstance(inner, dict) and str(inner.get("docType", "")) in ("SCH_PAGE", "SCHEMATIC"):
                cur_start = idx
    if cur_start is not None:
        blocks.append((cur_start, len(raw_lines)))

    if not blocks:
        return raw_lines, []

    touched_designators: list[str] = []
    out_lines: list[str] = []
    prev_end = 0

    for b_start, b_end in blocks:
        out_lines.extend(raw_lines[prev_end:b_end])
        prev_end = b_end

        max_ticket = 1
        # attr_id -> (ticket, inner_dict)
        live_attrs: dict[str, tuple[int, dict[str, Any]]] = {}
        for j in range(b_start + 1, b_end):
            p = parse_epcb2_line(raw_lines[j])
            if p is None:
                continue
            outer, inner = p
            t_val = int(outer.get("ticket", 0) or 0)
            if t_val > max_ticket:
                max_ticket = t_val
            if str(outer.get("type", "")) == "ATTR":
                aid = str(outer.get("id", ""))
                prev = live_attrs.get(aid)
                if prev is None or t_val >= prev[0]:
                    if isinstance(inner, dict):
                        live_attrs[aid] = (t_val, inner)
                    elif aid in live_attrs:
                        del live_attrs[aid]

        # Group live attributes by parentId -> {key: (attr_id, inner_dict)}
        by_parent: dict[str, dict[str, tuple[str, dict[str, Any]]]] = {}
        for aid, (_, adict) in live_attrs.items():
            pid = str(adict.get("parentId") or "")
            kname = str(adict.get("key") or "")
            if pid and kname:
                by_parent.setdefault(pid, {})[kname] = (aid, adict)

        appended_here: list[str] = []
        for pid, kmap in by_parent.items():
            des_entry = kmap.get("Designator")
            if not des_entry:
                continue
            des_str = str(des_entry[1].get("value") or "").strip()
            upd = want_upper.get(des_str.upper())
            if not upd:
                continue
            if des_str not in touched_designators:
                touched_designators.append(des_str)

            for k_upd, v_upd in upd.items():
                if v_upd is None or str(v_upd) == "":
                    continue
                max_ticket += 1
                if k_upd in kmap:
                    exist_aid, exist_inner = kmap[k_upd]
                    new_inner = dict(exist_inner)
                    new_inner["value"] = str(v_upd)
                    appended_here.append(
                        SafeEpcb2Patcher._format_record("ATTR", exist_aid, max_ticket, new_inner)
                    )
                else:
                    new_aid = uuid.uuid4().hex[:16]
                    new_inner = {
                        "x": None,
                        "y": None,
                        "rotation": None,
                        "color": None,
                        "fontFamily": None,
                        "fontSize": None,
                        "fontWeight": None,
                        "italic": None,
                        "underline": None,
                        "align": None,
                        "value": str(v_upd),
                        "keyVisible": False,
                        "valueVisible": False,
                        "key": k_upd,
                        "fillColor": None,
                        "parentId": pid,
                        "zIndex": 80,
                    }
                    appended_here.append(
                        SafeEpcb2Patcher._format_record("ATTR", new_aid, max_ticket, new_inner)
                    )

        if appended_here:
            while out_lines and not out_lines[-1].strip():
                out_lines.pop()
            if out_lines:
                prev_ln = out_lines[-1].rstrip()
                if prev_ln.endswith("||") or (prev_ln and not prev_ln.endswith("|")):
                    out_lines[-1] = prev_ln + "|"
            out_lines.extend(appended_here)

    out_lines.extend(raw_lines[prev_end:])
    return out_lines, touched_designators
