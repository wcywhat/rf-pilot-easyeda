"""Passive & IC footprint synthesis mixin for SafeEpcb2Patcher.

Split out of `eprj3/parser.py` so footprint generation, free-placement search,
and component insertion stay cleanly separated from core V3 log parsing.
"""

from __future__ import annotations

import json
import math
import re
from typing import Any

from .pcb_reader import (
    ComponentPrimitive,
    LayerInfo,
    PadPrimitive,
    RawRecord,
    pad_belongs_to_comp_id,
)


class _PassiveAndIcPatcherMixin:
    """Mixin providing SMD passive/IC footprint synthesis and PCB placement helpers."""

    @staticmethod
    def _normalize_smd_package(package: str) -> str:
        u = (package or "").upper()
        for code in ("0402", "0603", "0805", "1206"):
            if code in u:
                return code
        return "0603"

    def _find_reusable_project_footprint(
        self,
        pkg_norm: str,
        lcsc_id: str,
        polarity_role: str = "",
        role: str = "",
    ) -> tuple[str, str, dict[str, tuple[str, float, dict[str, Any]]]] | None:
        """Reuse an existing project FOOTPRINT when LCSC ID or canonical 2-pin SMD package matches."""
        pol = (polarity_role or "").strip().lower()
        is_pol = pol in ("led", "diode", "zener")
        lcsc_u = (lcsc_id or "").strip().upper()
        pkg_u = (pkg_norm or "").strip().upper()
        role_u = (role or "").strip().lower()

        def _extract_2pin_specs(fp_u: str, comp_obj: ComponentPrimitive) -> dict[str, tuple[str, float, dict[str, Any]]] | None:
            eids = self.doc.footprint_pad_eids.get(fp_u) or {}
            if set(eids.keys()) != {"1", "2"}:
                return None
            pads = {p.num: p for p in self.doc.pads.values() if pad_belongs_to_comp_id(p.id, comp_obj.id)}
            p1, p2 = pads.get("1"), pads.get("2")
            if p1 is None or p2 is None:
                return None
            rad = math.radians(-float(comp_obj.angle or 0.0))
            ca, sa = math.cos(rad), math.sin(rad)
            lx1 = (p1.center_x - comp_obj.x) * ca - (p1.center_y - comp_obj.y) * sa
            ly1 = (p1.center_x - comp_obj.x) * sa + (p1.center_y - comp_obj.y) * ca
            lx2 = (p2.center_x - comp_obj.x) * ca - (p2.center_y - comp_obj.y) * sa
            ly2 = (p2.center_x - comp_obj.x) * sa + (p2.center_y - comp_obj.y) * ca
            if abs(ly1) > 2.5 or abs(ly2) > 2.5 or lx1 >= -5.0 or lx2 <= 5.0:
                return None
            dp1 = dict(p1.default_pad) if p1.default_pad else {"padType": "RECT", "width": 31.496, "height": 35.433, "radius": 0}
            dp2 = dict(p2.default_pad) if p2.default_pad else {"padType": "RECT", "width": 31.496, "height": 35.433, "radius": 0}
            return {
                "1": (eids["1"], round(lx1, 3), dp1),
                "2": (eids["2"], round(lx2, 3), dp2),
            }

        # 1) Exact LCSC ID match (even for polarized or non-standard parts)
        if lcsc_u:
            for comp_obj in self.doc.components.values():
                sp = str(comp_obj.attrs.get("Supplier Part") or "").strip().upper()
                fp_u = str(comp_obj.attrs.get("Footprint") or "").strip()
                if sp == lcsc_u and fp_u in self.doc.footprint_uuids:
                    specs = _extract_2pin_specs(fp_u, comp_obj)
                    if specs is not None:
                        fp_name = str(comp_obj.attrs.get("FootprintName") or pkg_u)
                        return fp_u, fp_name, specs

        # 2) Canonical non-polarized 2-pin SMD package reuse (avoids BOM_FOOTPRINT_INCONSISTENCY)
        if not is_pol and pkg_u in ("0402", "0603", "0805", "1206"):
            pref_pfx = "C" if role_u.startswith("cap") else ("R" if role_u.startswith(("res", "ferrite", "fb")) else "")
            cands: list[tuple[int, str, str, dict[str, tuple[str, float, dict[str, Any]]]]] = []
            for comp_obj in self.doc.components.values():
                fp_u = str(comp_obj.attrs.get("Footprint") or "").strip()
                if fp_u not in self.doc.footprint_uuids:
                    continue
                fp_name = str(comp_obj.attrs.get("FootprintName") or "").strip()
                sup_fp = str(comp_obj.attrs.get("Supplier Footprint") or "").strip().upper()
                if pkg_u not in fp_name.upper() and pkg_u != sup_fp:
                    continue
                specs = _extract_2pin_specs(fp_u, comp_obj)
                if specs is None:
                    continue
                score = 0
                if pref_pfx and fp_name.upper().startswith(pref_pfx):
                    score = 2
                elif fp_name.upper() in (pkg_u, f"SMD_{pkg_u}"):
                    score = 1
                cands.append((score, fp_u, fp_name or f"SMD_{pkg_u}", specs))
            if cands:
                cands.sort(key=lambda t: (-t[0], t[1]))
                _, fp_u, fp_name, specs = cands[0]
                return fp_u, fp_name, specs
        return None

    def _ensure_passive_footprint(
        self,
        pkg_norm: str,
        footprint_uuid: str | None = None,
        polarity_role: str = "",
        lcsc_id: str = "",
        role: str = "",
    ) -> tuple[str, dict[str, tuple[str, float, dict[str, Any]]]]:
        dims_map = {
            "0402": (17.717, 19.685, 21.26, 39.37, 19.685),
            "0603": (31.496, 31.496, 35.433, 62.992, 31.496),
            "0805": (39.37, 39.37, 49.213, 78.74, 49.213),
            "1206": (62.992, 43.307, 62.992, 125.984, 62.992),
        }
        pad_cx, pad_w, pad_h, body_w, body_h = dims_map.get(pkg_norm, dims_map["0603"])
        pol = (polarity_role or "").strip().lower()
        is_pol = pol in ("led", "diode", "zener")
        cache_key = f"{pkg_norm}_{pol}" if is_pol else pkg_norm

        if footprint_uuid is None:
            reused = self._find_reusable_project_footprint(pkg_norm, lcsc_id=lcsc_id, polarity_role=polarity_role, role=role)
            if reused is not None:
                fp_u, fp_name, specs = reused
                fp_titles = getattr(self, "_fp_titles", None)
                if fp_titles is None:
                    fp_titles = {}
                    self._fp_titles = fp_titles
                fp_titles[fp_u] = fp_name
                return fp_u, specs

        if footprint_uuid and footprint_uuid in self.doc.footprint_uuids and footprint_uuid in self.doc.footprint_pad_eids:
            eids = self.doc.footprint_pad_eids[footprint_uuid]
            e1 = eids.get("1", "e1")
            e2 = eids.get("2", "e2")
            return footprint_uuid, {
                "1": (e1, -pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
                "2": (e2, pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
            }

        if footprint_uuid is None and cache_key in self._std_fp_uuids:
            fp_uuid = self._std_fp_uuids[cache_key]
            return fp_uuid, {
                "1": ("e1", -pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
                "2": ("e2", pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
            }

        fp_uuid = footprint_uuid or self._new_id()
        if ("FOOTPRINT", fp_uuid) not in self._added_lib_uuids and fp_uuid not in self.doc.footprint_uuids:
            fp_title = f"{pol.upper()}_{pkg_norm}" if is_pol else f"SMD_{pkg_norm}"
            dp1 = {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}
            dp2 = {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}
            fp_layers = [
                (1, "TOP", "Top Layer"),
                (2, "BOTTOM", "Bottom Layer"),
                (3, "TOP_SILK", "Top Silkscreen Layer"),
                (4, "BOT_SILK", "Bottom Silkscreen Layer"),
                (5, "TOP_SOLDER_MASK", "Top Solder Mask Layer"),
                (6, "BOT_SOLDER_MASK", "Bottom Solder Mask Layer"),
                (7, "TOP_PASTE_MASK", "Top Paste Mask Layer"),
                (8, "BOT_PASTE_MASK", "Bottom Paste Mask Layer"),
                (11, "OUTLINE", "Board Outline Layer"),
                (12, "MULTI", "Multi-Layer"),
                (13, "DOCUMENT", "Document Layer"),
                (14, "MECHANICAL", "Mechanical Layer"),
                (48, "COMPONENT_SHAPE", "Component Shape Layer"),
                (49, "COMPONENT_MARKING", "Component Marking Layer"),
                (50, "PIN_SOLDERING", "Pin Soldering Layer"),
                (51, "PIN_FLOATING", "Pin Floating Layer"),
                (52, "COMPONENT_MODEL", "Component Model Layer"),
            ]
            blk: list[str] = [
                self._format_dochead("FOOTPRINT", fp_uuid, self.doc.client or "rf_pilot"),
                self._format_record("META", "META", 1, {"title": fp_title, "description": pkg_norm, "tags": [pkg_norm], "source": ""}),
            ]
            tk = 2
            for lid, ltype, lname in fp_layers:
                blk.append(
                    self._format_record(
                        "LAYER",
                        json.dumps(["LAYER", lid], separators=(",", ":")),
                        tk,
                        {
                            "layerType": ltype,
                            "layerName": lname,
                            "use": True,
                            "show": True,
                            "locked": False,
                            "activeColor": "#FFFFFF",
                            "activateTransparency": 1,
                            "inactiveColor": "#7F7F7F",
                            "inactiveTransparency": 1,
                        },
                    )
                )
                tk += 1
            blk.append(self._format_record("ACTIVE_LAYER", "ACTIVE_LAYER", tk, {"layerId": 1}))
            tk += 1
            blk.append(
                self._format_record(
                    "CANVAS",
                    "CANVAS",
                    tk,
                    {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "NONE", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"},
                )
            )
            tk += 1
            for pad_eid, pnum, pcx, dp in (("e1", "1", -pad_cx, dp1), ("e2", "2", pad_cx, dp2)):
                blk.append(
                    self._format_record(
                        "PAD",
                        pad_eid,
                        tk,
                        {
                            "groupId": 0,
                            "netName": "",
                            "layerId": 1,
                            "num": pnum,
                            "centerX": pcx,
                            "centerY": 0,
                            "padAngle": 0,
                            "hole": None,
                            "defaultPad": dp,
                            "specialPad": [],
                            "padOffsetX": 0,
                            "padOffsetY": 0,
                            "relativeAngle": 0,
                            "plated": True,
                            "padType": "NORMAL",
                            "topSolderExpansion": 2,
                            "bottomSolderExpansion": 2,
                            "topPasteExpansion": None,
                            "bottomPasteExpansion": None,
                            "locked": False,
                            "zIndex": tk,
                            "connectMode": None,
                            "spokeSpace": None,
                            "spokeWidth": None,
                            "spokeAngle": None,
                            "padLen": 0,
                        },
                    )
                )
                tk += 1
            hx, hy = round(body_w / 2.0, 3), round(body_h / 2.0, 3)
            blk.append(
                self._format_record(
                    "POLY",
                    "e3",
                    tk,
                    {"groupId": 0, "netName": "", "layerId": 48, "width": 2, "path": [-hx, -hy, "L", -hx, hy, hx, hy, hx, -hy, -hx, -hy], "locked": False, "zIndex": tk, "polyType": "NORMAL"},
                )
            )
            tk += 1
            # Always emit a closed Top Silkscreen (layerId=3) yellow courtyard border cleanly outside pads/solder mask
            silk_w = 5.0 if pkg_norm == "0402" else 6.0
            pad_margin = 9.0 if pkg_norm == "0402" else 10.0  # >= 4.5-5.0 mil clear of 2-mil solder mask opening
            sx = round(max(hx + 4.0, pad_cx + pad_w * 0.5 + pad_margin), 3)
            sy = round(max(hy + 4.0, pad_h * 0.5 + pad_margin), 3)
            blk.append(
                self._format_record(
                    "POLY",
                    "e4",
                    tk,
                    {
                        "groupId": 0, "netName": "", "layerId": 3, "width": silk_w,
                        "path": [-sx, -sy, "L", sx, -sy, sx, sy, -sx, sy, -sx, -sy],
                        "locked": False, "zIndex": tk, "polyType": "NORMAL",
                    },
                )
            )
            tk += 1
            body_min_x = -sx
            if is_pol:
                # Additional thick Pin-1 Cathode bar cleanly outside the left silkscreen border
                kx = round(-(sx + silk_w + 2.0), 3)
                blk.append(
                    self._format_record(
                        "POLY",
                        "e5",
                        tk,
                        {"groupId": 0, "netName": "", "layerId": 3, "width": 8.0, "path": [kx, -sy, "L", kx, sy], "locked": False, "zIndex": tk, "polyType": "NORMAL"},
                    )
                )
                tk += 1
                body_min_x = round(kx - 4.0, 3)
            for akey, aval in (("Footprint", fp_title), ("Designator", "U?")):
                blk.append(
                    self._format_record(
                        "ATTR",
                        self._new_id(),
                        tk,
                        {"groupId": 0, "parentId": "", "layerId": 3, "x": None, "y": None, "key": akey, "value": aval, "keyVisible": False, "valueVisible": False, "fontFamily": "default", "fontSize": 45, "strokeWidth": 6, "bold": False, "italic": False, "origin": "LEFT_BOTTOM", "angle": 0, "reverse": False, "expansion": 0, "mirror": False, "locked": False, "zIndex": tk},
                    )
                )
                tk += 1
            blk.append(
                self._format_record(
                    "NET",
                    '["NET",""]',
                    tk,
                    {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None},
                )
            )
            self._pending_lib_blocks.append(("FOOTPRINT", fp_uuid, blk))
            self._added_lib_uuids.add(("FOOTPRINT", fp_uuid))
            gen_fps = getattr(self, "_generated_fp_blocks", None)
            if gen_fps is None:
                gen_fps = {}
                self._generated_fp_blocks = gen_fps
            gen_fps[fp_uuid] = list(blk)
            fp_titles = getattr(self, "_fp_titles", None)
            if fp_titles is None:
                fp_titles = {}
                self._fp_titles = fp_titles
            fp_titles[fp_uuid] = fp_title
            self.doc.footprint_uuids.add(fp_uuid)
            self.doc.footprint_pad_eids[fp_uuid] = {"1": "e1", "2": "e2"}
            self.doc.footprint_pad_bboxes[fp_uuid] = (-pad_cx, 0.0, pad_cx, 0.0)
            self.doc.footprint_body_bboxes[fp_uuid] = (body_min_x, -sy, sx, sy)
            self.doc.footprint_shape_bboxes[fp_uuid] = (-hx, -hy, hx, hy)
            if footprint_uuid is None:
                self._std_fp_uuids[cache_key] = fp_uuid

        return fp_uuid, {
            "1": ("e1", -pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
            "2": ("e2", pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
        }

    def _board_outline_polygon(self) -> Any:
        from ..engine.outline_geom import build_board_outline_polygon

        return build_board_outline_polygon(self.doc)

    def find_free_placement(
        self,
        clearance_radius_mil: float = 55.0,
        layer_id: int = 1,
    ) -> tuple[float, float]:
        """Find a collision-free (x, y) placement inside board_outline avoiding existing pads/components/vias/keepouts."""
        from shapely.geometry import Point
        from shapely.ops import unary_union
        from .geometry import pad_to_geometry, parse_complex_polygon, via_to_geometry

        board_poly = self._board_outline_polygon()
        if board_poly is None or board_poly.is_empty:
            xs = [c.x for c in self.doc.components.values()] or [200.0]
            ys = [c.y for c in self.doc.components.values()] or [200.0]
            return (round(max(xs) + 120.0, 2), round(sum(ys) / len(ys), 2))

        safe_zone = board_poly.buffer(-max(clearance_radius_mil, 25.0))
        if safe_zone.is_empty:
            safe_zone = board_poly.buffer(-10.0)
        if safe_zone.is_empty:
            c = board_poly.centroid
            return (round(c.x, 2), round(c.y, 2))

        obs = []
        for pad in self.doc.pads.values():
            if pad.layer_id in (layer_id, 12):
                obs.append(pad_to_geometry(pad))
        for via in self.doc.vias.values():
            obs.append(via_to_geometry(via))
        for comp in self.doc.components.values():
            if comp.layer_id == layer_id:
                obs.append(Point(comp.x, comp.y).buffer(35.0))
        for rg in self.doc.regions.values():
            if rg.layer_id in (layer_id, 0, 12):
                g = parse_complex_polygon(rg.path)
                if g is not None and not g.is_empty:
                    obs.append(g)
        obs_union = unary_union(obs) if obs else None

        minx, miny, maxx, maxy = safe_zone.bounds
        step = 40.0
        y = miny + 10.0
        while y <= maxy - 10.0:
            x = minx + 10.0
            while x <= maxx - 10.0:
                cand = Point(x, y)
                if safe_zone.contains(cand):
                    footprint_area = cand.buffer(clearance_radius_mil)
                    if obs_union is None or not footprint_area.intersects(obs_union):
                        return (round(x, 2), round(y, 2))
                x += step
            y += step
        c = safe_zone.centroid
        return (round(c.x, 2), round(c.y, 2))

    def add_passive_component_pcb(
        self,
        designator: str,
        value: str,
        package: str,
        lcsc_id: str,
        mpn: str,
        x: float | None,
        y: float | None,
        net_a: str,
        net_b: str,
        voltage_rating: str = "",
        unique_id: str = "",
        footprint_uuid: str | None = None,
        device_uuid: str | None = None,
        angle: float = 0.0,
        layer_id: int = 1,
        manufacturer: str = "",
        polarity_role: str = "",
        role: str = "",
    ) -> dict[str, Any]:
        """Append FOOTPRINT (if needed) + COMPONENT + PAD_NET (pins 1/2) on PCB."""
        pkg_norm = self._normalize_smd_package(package)
        eff_pol = polarity_role or ("led" if re.match(r"^(?:LED|D)\d", designator.strip().upper()) else "")
        fp_uuid, pad_specs = self._ensure_passive_footprint(
            pkg_norm, footprint_uuid=footprint_uuid, polarity_role=eff_pol, lcsc_id=lcsc_id, role=role
        )
        if x is None or y is None:
            px, py = self.find_free_placement(layer_id=layer_id)
        else:
            px, py = round(float(x), 4), round(float(y), 4)

        uid_val = (unique_id or "").strip()
        if not uid_val:
            max_n = 0
            for u in self._allocated_unique_ids:
                m = re.match(r"^gge(\d+)$", u, re.IGNORECASE)
                if m:
                    max_n = max(max_n, int(m.group(1)))
            uid_val = f"gge{max_n + 1}"
            while uid_val in self._allocated_unique_ids:
                max_n += 1
                uid_val = f"gge{max_n + 1}"
        self._allocated_unique_ids.add(uid_val)

        dev_uuid = device_uuid or self._new_id()
        if ("DEVICE", dev_uuid) not in self._added_lib_uuids and dev_uuid not in self.doc.device_uuids:
            dev_attrs: dict[str, Any] = {
                "Value": value,
                "Supplier Footprint": pkg_norm,
                "Footprint": fp_uuid,
                "Add into BOM": "yes",
                "Convert to PCB": "yes",
            }
            if lcsc_id:
                dev_attrs["Supplier Part"] = lcsc_id
                dev_attrs["Supplier"] = "LCSC"
            if mpn:
                dev_attrs["Manufacturer Part"] = mpn
            if manufacturer:
                dev_attrs["Manufacturer"] = manufacturer
            if voltage_rating:
                dev_attrs["Voltage Rating"] = voltage_rating
            dev_blk = [
                self._format_dochead("DEVICE", dev_uuid, self.doc.client or "rf_pilot"),
                self._format_record(
                    "META",
                    "META",
                    1,
                    {"title": mpn or value or designator, "tags": [pkg_norm], "source": "", "images": [], "attributes": dev_attrs},
                ),
            ]
            self._pending_lib_blocks.append(("DEVICE", dev_uuid, dev_blk))
            self._added_lib_uuids.add(("DEVICE", dev_uuid))
            self.doc.device_uuids.add(dev_uuid)

        comp_id = self._new_id()
        e1_eid, lx1, dp1 = pad_specs["1"]
        e2_eid, lx2, dp2 = pad_specs["2"]

        if net_a:
            self._ensure_net_record(net_a)
        if net_b:
            self._ensure_net_record(net_b)

        # Emit PAD_NETs before COMPONENT (matching official EasyEDA Pro PCB1.epcb2 order)
        pn1_id = json.dumps(["PAD_NET", comp_id, "1", e1_eid], separators=(",", ":"), ensure_ascii=False)
        pn2_id = json.dumps(["PAD_NET", comp_id, "2", e2_eid], separators=(",", ":"), ensure_ascii=False)
        self._pending_lines.append(
            self._format_record("PAD_NET", pn1_id, self._alloc_ticket(), {"partitionId": "", "padNet": net_a, "padLen": None, "propagationDelay": None, "attrsMap": {}})
        )
        self._pending_lines.append(
            self._format_record("PAD_NET", pn2_id, self._alloc_ticket(), {"partitionId": "", "padNet": net_b, "padLen": None, "propagationDelay": None, "attrsMap": {}})
        )

        fp_titles = getattr(self, "_fp_titles", {})
        comp_attrs: dict[str, Any] = {
            "Designator": designator,
            "Value": value,
            "Unique ID": uid_val,
            "Footprint": fp_uuid,
            "Device": dev_uuid,
            "DeviceName": json.dumps({"name": mpn or value or designator, "source": "", "uuid": dev_uuid}, separators=(",", ":"), ensure_ascii=False),
            "Supplier Footprint": pkg_norm,
        }
        if fp_uuid in fp_titles:
            comp_attrs["FootprintName"] = fp_titles[fp_uuid]
        if lcsc_id:
            comp_attrs["Supplier Part"] = lcsc_id
            comp_attrs["Supplier"] = "LCSC"
        if mpn:
            comp_attrs["Manufacturer Part"] = mpn
        if manufacturer:
            comp_attrs["Manufacturer"] = manufacturer
        if voltage_rating:
            comp_attrs["Voltage Rating"] = voltage_rating

        comp_ticket = self._alloc_ticket()
        comp_payload = {
            "partitionId": "",
            "groupId": 0,
            "layerId": layer_id,
            "x": px,
            "y": py,
            "angle": float(angle),
            "attrs": comp_attrs,
            "locked": False,
            "zIndex": -1,
            "pinSwap": False,
            "pinSwapInfo": {
                f"{comp_id}{e1_eid}": {"pinClass": "", "differentialPairClass": ""},
                f"{comp_id}{e2_eid}": {"pinClass": "", "differentialPairClass": ""},
            },
            "footprintPrimitives": True,
        }
        self._pending_lines.append(self._format_record("COMPONENT", comp_id, comp_ticket, comp_payload))

        silk_layer = 3 if layer_id == 1 else 4
        _des_y_off = max(32.0, float(dp1.get("height", 35.433)) * 0.5 + 22.0)
        for idx_a, (akey, aval, vis, ax, ay) in enumerate(
            [
                ("Footprint", fp_uuid, False, None, None),
                ("Designator", designator, True, round(px - 20.0, 4), round(py + _des_y_off, 4)),
                ("Device", dev_uuid, False, None, None),
                ("Value", value, False, None, None),
            ],
            start=1,
        ):
            aid = self._new_id()
            apayload = {
                "partitionId": "",
                "groupID": 0,
                "parentId": comp_id,
                "layerId": silk_layer,
                "x": ax,
                "y": ay,
                "key": akey,
                "value": str(aval),
                "keyVisible": False,
                "valueVisible": vis,
                "fontFamily": "default",
                "fontSize": 45,
                "strokeWidth": 6,
                "bold": 0,
                "italic": 0,
                "origin": "LEFT_BOTTOM",
                "angle": 0.0,
                "reverse": False,
                "expansion": 0,
                "mirror": False,
                "locked": False,
                "zIndex": idx_a,
                "specialColor": None,
            }
            tk_a = self._alloc_ticket()
            self._pending_lines.append(self._format_record("ATTR", aid, tk_a, apayload))
            self.doc.compacted_records[("ATTR", aid)] = RawRecord(
                "PCB", self.doc.doc_uuid, self.doc.client, "ATTR", aid, tk_a, apayload, -1
            )

        # Update in-memory PcbDocument
        self.doc.components[comp_id] = ComponentPrimitive(
            id=comp_id,
            ticket=comp_ticket,
            layer_id=layer_id,
            x=px,
            y=py,
            angle=float(angle),
            designator=designator,
            attrs=dict(comp_attrs),
            raw=comp_payload,
        )
        self.doc.component_pin_nets[comp_id] = {"1": net_a, "2": net_b}

        rad = math.radians(angle)
        cos_a, sin_a = math.cos(rad), math.sin(rad)
        pad_ids: list[str] = []
        for pnum, (peid, lx, dp, pnet) in (("1", (e1_eid, lx1, dp1, net_a)), ("2", (e2_eid, lx2, dp2, net_b))):
            wx = round(px + lx * cos_a, 4)
            wy = round(py + lx * sin_a, 4)
            wid = f"{comp_id}{peid}"
            self.doc.pads[wid] = PadPrimitive(
                id=wid,
                ticket=comp_ticket,
                net_name=pnet,
                layer_id=layer_id,
                num=pnum,
                center_x=wx,
                center_y=wy,
                pad_angle=float(angle),
                default_pad=dp,
                hole=None,
                raw={"num": pnum, "centerX": lx, "centerY": 0.0, "layerId": layer_id, "defaultPad": dp},
            )
            pad_ids.append(wid)

        gen_fps = getattr(self, "_generated_fp_blocks", {})
        return {
            "component_id": comp_id,
            "designator": designator,
            "unique_id": uid_val,
            "footprint_uuid": fp_uuid,
            "footprint_lines": gen_fps.get(fp_uuid),
            "device_uuid": dev_uuid,
            "x": px,
            "y": py,
            "pad_ids": pad_ids,
        }

    def delete_component_pcb(self, comp: ComponentPrimitive) -> dict[str, Any]:
        """Tombstone a PCB COMPONENT, its child ATTRs, and PAD_NETs, updating in-memory doc."""
        removed_pads = 0
        removed_attrs = 0
        # Tombstone child ATTRs
        for (rtype, rid), rec in list(self.doc.compacted_records.items()):
            if rtype == "ATTR" and isinstance(rec.data, dict) and str(rec.data.get("parentId") or "") == comp.id:
                self._pending_lines.append(self._format_record("ATTR", rid, self._alloc_ticket(), None))
                del self.doc.compacted_records[(rtype, rid)]
                removed_attrs += 1
            elif rtype == "PAD_NET":
                try:
                    arr = json.loads(rid)
                    if isinstance(arr, list) and len(arr) >= 2 and str(arr[1]) == comp.id:
                        self._pending_lines.append(self._format_record("PAD_NET", rid, self._alloc_ticket(), None))
                        del self.doc.compacted_records[(rtype, rid)]
                except json.JSONDecodeError:
                    pass
        # Tombstone COMPONENT itself
        self._pending_lines.append(self._format_record("COMPONENT", comp.id, self._alloc_ticket(), None))
        self.doc.compacted_records.pop(("COMPONENT", comp.id), None)
        self.doc.components.pop(comp.id, None)
        self.doc.component_pin_nets.pop(comp.id, None)
        self.doc.component_pin_meta.pop(comp.id, None)
        for pid in [k for k in list(self.doc.pads.keys()) if pad_belongs_to_comp_id(k, comp.id)]:
            self.doc.pads.pop(pid, None)
            removed_pads += 1
        for fid in [k for k in list(self.doc.fills.keys()) if pad_belongs_to_comp_id(k, comp.id)]:
            self.doc.fills.pop(fid, None)
        return {"component_id": comp.id, "designator": comp.designator, "removed_pads": removed_pads, "removed_attrs": removed_attrs}

    def ensure_4layer_inner_layers(
        self,
        inner_gnd_name: str = "Inner1_GND",
        inner_pwr_name: str = "Inner2_PWR",
    ) -> tuple[int, int]:
        """Upgrade a 2-layer PCB document to 4 copper layers by adding native V3 Inner1 (L15) & Inner2 (L17)."""
        cu_ids = self.doc.copper_layer_ids()
        inner_ids = [lid for lid in cu_ids if lid not in (1, 2)]
        if len(inner_ids) >= 2:
            return (inner_ids[0], inner_ids[1])
        added: list[int] = list(inner_ids)
        for lid, lname, col in ((15, inner_gnd_name, "#804000"), (17, inner_pwr_name, "#008040")):
            if lid in added:
                continue
            self._pending_lines.append(
                self._format_record(
                    "LAYER",
                    json.dumps(["LAYER", lid], separators=(",", ":")),
                    self._alloc_ticket(),
                    {
                        "layerId": lid,
                        "layerType": "SIGNAL",
                        "layerName": lname,
                        "use": True,
                        "show": True,
                        "locked": False,
                        "activeColor": col,
                        "activateTransparency": 1,
                        "inactiveColor": "#402000",
                        "inactiveTransparency": 1,
                    },
                )
            )
            self.doc.layers[lid] = LayerInfo(
                layer_id=lid,
                layer_type="SIGNAL",
                layer_name=lname,
                used=True,
                order_index=len(self.doc.layers),
            )
            added.append(lid)
        # Clear stale 2-layer zIndex entries so copper_layer_ids() sorts [1, 15, 17, 2] before LAYER_PHYS rewrite
        self.doc.layer_phys.clear()
        return (added[0], added[1])

    @staticmethod
    def _standard_ic_pad_layout(package: str, pin_count: int) -> tuple[list[tuple[str, float, float, float, float, float]], tuple[float, float]]:
        """Return IPC-compliant `(pin_num, cx_mil, cy_mil, pad_w_mil, pad_h_mil, hole_mil)` list and `(body_w, body_h)`."""
        u = (package or "").upper().replace(" ", "").replace("_", "-")
        # Standard SMD power/interface packages (all in mil; 1mm = 39.3701 mil)
        if "SOT-23-6" in u or "SOT23-6" in u or ("SOT-23" in u and pin_count == 6):
            # 0.95mm pitch (37.4 mil), 2.4mm row spacing (94.5 mil -> +-47.25)
            return ([
                ("1", -37.4, -47.25, 22.0, 41.0, 0.0),
                ("2", 0.0, -47.25, 22.0, 41.0, 0.0),
                ("3", 37.4, -47.25, 22.0, 41.0, 0.0),
                ("4", 37.4, 47.25, 22.0, 41.0, 0.0),
                ("5", 0.0, 47.25, 22.0, 41.0, 0.0),
                ("6", -37.4, 47.25, 22.0, 41.0, 0.0),
            ], (115.0, 118.0))
        if "SOT-23-5" in u or "SOT23-5" in u or ("SOT-23" in u and pin_count == 5):
            return ([
                ("1", -37.4, -47.25, 22.0, 41.0, 0.0),
                ("2", 0.0, -47.25, 22.0, 41.0, 0.0),
                ("3", 37.4, -47.25, 22.0, 41.0, 0.0),
                ("4", 37.4, 47.25, 22.0, 41.0, 0.0),
                ("5", -37.4, 47.25, 22.0, 41.0, 0.0),
            ], (115.0, 118.0))
        if "SOT-23-3" in u or "SOT-23" in u or "SOT23" in u:
            return ([
                ("1", -37.4, -43.3, 24.0, 39.0, 0.0),
                ("2", 37.4, -43.3, 24.0, 39.0, 0.0),
                ("3", 0.0, 43.3, 24.0, 39.0, 0.0),
            ], (115.0, 110.0))
        if "SOT-223" in u or "SOT223" in u:
            return ([
                ("1", -90.55, -124.0, 37.4, 78.7, 0.0),
                ("2", 0.0, -124.0, 37.4, 78.7, 0.0),
                ("3", 90.55, -124.0, 37.4, 78.7, 0.0),
                ("4", 0.0, 124.0, 130.0, 78.7, 0.0),
            ][: max(3, pin_count)], (260.0, 280.0))
        if "SOT-89" in u or "SOT89" in u:
            return ([
                ("1", -59.0, -78.7, 30.0, 55.0, 0.0),
                ("2", 0.0, -78.7, 35.0, 55.0, 0.0),
                ("3", 59.0, -78.7, 30.0, 55.0, 0.0),
            ], (180.0, 180.0))
        if "SOIC-8" in u or "SOP-8" in u or "ESOP-8" in u or pin_count == 8:
            # 1.27mm (50 mil) pitch, 5.4mm (212.6 mil) row span -> +-106.3
            xs = (-75.0, -25.0, 25.0, 75.0)
            pads = [(str(i + 1), xs[i], -106.3, 24.0, 68.0, 0.0) for i in range(4)]
            pads += [(str(5 + i), xs[3 - i], 106.3, 24.0, 68.0, 0.0) for i in range(4)]
            return (pads, (195.0, 240.0))
        if "IND" in u or "CDRH" in u or "5040" in u or "4040" in u or "0520" in u or "0630" in u:
            # Shielded power inductor ~5x5mm (197x197 mil)
            return ([
                ("1", -78.0, 0.0, 65.0, 155.0, 0.0),
                ("2", 78.0, 0.0, 65.0, 155.0, 0.0),
            ], (210.0, 195.0))
        if "SMA" in u or "SMB" in u or "SOD-123" in u or "DO-214" in u:
            return ([
                ("1", -66.6, 0.0, 38.0, 46.0, 0.0),
                ("2", 66.6, 0.0, 38.0, 46.0, 0.0),
            ], (190.0, 100.0))
        if "3296" in u or "POT" in u or "TRIM" in u:
            return ([
                ("1", 0.0, 98.425, 60.0, 60.0, 35.433),
                ("2", 0.0, 0.0, 60.0, 60.0, 35.433),
                ("3", 0.0, -98.425, 60.0, 60.0, 35.433),
            ], (190.0, 375.0))
        if "HDR" in u or "TERM" in u or "CON" in u or "KF" in u or "XH" in u or "OLED" in u or "PIN" in u:
            # 2.54mm (100 mil) through-hole header/terminal block (arbitrary N pins)
            n = max(2, pin_count)
            x0 = -50.0 * (n - 1)
            return ([(str(i + 1), round(x0 + 100.0 * i, 2), 0.0, 66.0, 66.0, 39.4) for i in range(n)], (100.0 * n + 20.0, 100.0))
        if "SW" in u or "TACT" in u or "BTN" in u or "KEY" in u:
            # Standard 4-pin or 2-pin SMD tactile switch (e.g. TS-1187A 5.1x5.1mm)
            if pin_count <= 2:
                return ([("1", -110.0, 0.0, 50.0, 48.0, 0.0), ("2", 110.0, 0.0, 50.0, 48.0, 0.0)], (270.0, 140.0))
            return ([
                ("1", -110.0, -70.0, 50.0, 48.0, 0.0),
                ("2", 110.0, -70.0, 50.0, 48.0, 0.0),
                ("3", -110.0, 70.0, 50.0, 48.0, 0.0),
                ("4", 110.0, 70.0, 50.0, 48.0, 0.0),
            ], (270.0, 200.0))
        if "LED" in u or "0603" in u or "0805" in u or "0402" in u or "1206" in u:
            # Standard 2-pin SMD passive / LED footprint (0402/0603/0805/1206)
            if "0402" in u:
                return ([("1", -20.0, 0.0, 22.0, 24.0, 0.0), ("2", 20.0, 0.0, 22.0, 24.0, 0.0)], (70.0, 40.0))
            if "0805" in u:
                return ([("1", -40.0, 0.0, 44.0, 52.0, 0.0), ("2", 40.0, 0.0, 44.0, 52.0, 0.0)], (130.0, 75.0))
            if "1206" in u:
                return ([("1", -60.0, 0.0, 52.0, 66.0, 0.0), ("2", 60.0, 0.0, 52.0, 66.0, 0.0)], (175.0, 90.0))
            return ([("1", -30.0, 0.0, 34.0, 36.0, 0.0), ("2", 30.0, 0.0, 34.0, 36.0, 0.0)], (100.0, 55.0))
        # Generic dual-in-line SMD fallback for arbitrary pin_count
        n = max(2, pin_count)
        half = (n + 1) // 2
        pitch = 50.0
        x0 = -0.5 * pitch * (half - 1)
        pads: list[tuple[str, float, float, float, float, float]] = []
        for i in range(half):
            pads.append((str(i + 1), round(x0 + i * pitch, 2), -85.0, 24.0, 56.0, 0.0))
        for j in range(n - half):
            pads.append((str(half + j + 1), round(x0 + (half - 1 - j) * pitch, 2), 85.0, 24.0, 56.0, 0.0))
        return (pads, (max(120.0, half * pitch + 30.0), 210.0))

    def add_ic_component_pcb(
        self,
        designator: str,
        value: str,
        package: str,
        lcsc_id: str,
        mpn: str,
        x: float | None,
        y: float | None,
        pin_nets: dict[str, str],
        *,
        pin_specs: list[tuple[str, float, float, float, float, float]] | None = None,
        unique_id: str = "",
        angle: float = 0.0,
        layer_id: int = 1,
        manufacturer: str = "",
    ) -> dict[str, Any]:
        """Add an arbitrary multi-pin SMD/TH IC, inductor, diode, or connector with native V3 FOOTPRINT & DEVICE."""
        pin_nums = sorted(pin_nets.keys(), key=lambda s: (0, int(s)) if s.isdigit() else (1, s))
        if pin_specs is None:
            specs, (body_w, body_h) = self._standard_ic_pad_layout(package, len(pin_nums))
            # Remap pin numbers if custom non-numeric pin keys were provided
            if len(specs) == len(pin_nums):
                specs = [(pin_nums[i], s[1], s[2], s[3], s[4], s[5]) for i, s in enumerate(specs)]
        else:
            specs = list(pin_specs)
            xs = [s[1] for s in specs] or [0.0]
            ys = [s[2] for s in specs] or [0.0]
            body_w = max(100.0, (max(xs) - min(xs)) + 80.0)
            body_h = max(100.0, (max(ys) - min(ys)) + 80.0)

        px, py = (
            (round(float(x), 4), round(float(y), 4))
            if (x is not None and y is not None)
            else self.find_free_placement(clearance_radius_mil=max(75.0, 0.5 * max(body_w, body_h) + 25.0), layer_id=layer_id)
        )

        # Build native V3 FOOTPRINT block (strict EasyEDA Pro v4.1 format validate compliance)
        fp_uuid = self._new_id()
        pkg_clean = re.sub(r"[^A-Za-z0-9_-]+", "_", package or "IC")
        fp_title = f"FP_{pkg_clean}"
        fp_layers = [
            (1, "TOP", "Top Layer"), (2, "BOTTOM", "Bottom Layer"),
            (3, "TOP_SILK", "Top Silkscreen Layer"), (4, "BOT_SILK", "Bottom Silkscreen Layer"),
            (5, "TOP_SOLDER_MASK", "Top Solder Mask Layer"), (6, "BOT_SOLDER_MASK", "Bottom Solder Mask Layer"),
            (7, "TOP_PASTE_MASK", "Top Paste Mask Layer"), (8, "BOT_PASTE_MASK", "Bottom Paste Mask Layer"),
            (11, "OUTLINE", "Board Outline Layer"), (12, "MULTI", "Multi-Layer"),
            (13, "DOCUMENT", "Document Layer"), (14, "MECHANICAL", "Mechanical Layer"),
            (48, "COMPONENT_SHAPE", "Component Shape Layer"), (49, "COMPONENT_MARKING", "Component Marking Layer"),
            (50, "PIN_SOLDERING", "Pin Soldering Layer"), (51, "PIN_FLOATING", "Pin Floating Layer"),
            (52, "COMPONENT_MODEL", "Component Model Layer"),
        ]
        blk: list[str] = [
            self._format_dochead("FOOTPRINT", fp_uuid, self.doc.client or "rf_pilot"),
            self._format_record("META", "META", 1, {"title": fp_title, "description": package, "tags": [package], "source": ""}),
        ]
        tk = 2
        for lid, ltype, lname in fp_layers:
            blk.append(self._format_record("LAYER", json.dumps(["LAYER", lid], separators=(",", ":")), tk, {"layerType": ltype, "layerName": lname, "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}))
            tk += 1
        blk.append(self._format_record("ACTIVE_LAYER", "ACTIVE_LAYER", tk, {"layerId": 1}))
        tk += 1
        blk.append(self._format_record("CANVAS", "CANVAS", tk, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "NONE", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}))
        tk += 1

        pad_meta: list[tuple[str, str, float, float, dict[str, Any], dict[str, Any] | None, int]] = []
        for idx_p, (pnum, lcx, lcy, pw, ph, hole_d) in enumerate(specs, start=1):
            peid = f"e{idx_p}"
            is_th = hole_d > 0.5
            plid = 12 if is_th else 1
            dp = {"padType": "ELLIPSE" if is_th else "RECT", "width": round(pw, 3), "height": round(ph, 3), "radius": 0}
            hole_obj = {"holeType": "ROUND", "width": round(hole_d, 3), "height": round(hole_d, 3)} if is_th else None
            blk.append(
                self._format_record(
                    "PAD",
                    peid,
                    tk,
                    {
                        "groupId": 0, "netName": "", "layerId": plid, "num": str(pnum),
                        "centerX": round(lcx, 3), "centerY": round(lcy, 3), "padAngle": 0,
                        "hole": hole_obj, "defaultPad": dp, "specialPad": [],
                        "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0, "plated": True,
                        "padType": "NORMAL", "topSolderExpansion": 2, "bottomSolderExpansion": 2,
                        "topPasteExpansion": None, "bottomPasteExpansion": None,
                        "locked": False, "zIndex": tk, "connectMode": None,
                        "spokeSpace": None, "spokeWidth": None, "spokeAngle": None, "padLen": 0,
                    },
                )
            )
            pad_meta.append((peid, str(pnum), lcx, lcy, dp, hole_obj, plid))
            tk += 1

        hx, hy = round(body_w / 2.0, 3), round(body_h / 2.0, 3)
        blk.append(self._format_record("POLY", f"e{tk}", tk, {"groupId": 0, "netName": "", "layerId": 48, "width": 2, "path": [-hx, -hy, "L", -hx, hy, hx, hy, hx, -hy, -hx, -hy], "locked": False, "zIndex": tk, "polyType": "NORMAL"}))
        tk += 1
        # Always emit a closed Top Silkscreen (layerId=3) yellow border cleanly outside all pads and solder mask
        silk_w = 6.0
        pad_margin = 10.0  # 2 mil solder mask + 3 mil half silk + 5 mil clear gap
        if pad_meta:
            p_min_x = min(lcx - float(dp.get("width", 30.0)) * 0.5 for _, _, lcx, _, dp, _, _ in pad_meta)
            p_max_x = max(lcx + float(dp.get("width", 30.0)) * 0.5 for _, _, lcx, _, dp, _, _ in pad_meta)
            p_min_y = min(lcy - float(dp.get("height", 30.0)) * 0.5 for _, _, _, lcy, dp, _, _ in pad_meta)
            p_max_y = max(lcy + float(dp.get("height", 30.0)) * 0.5 for _, _, _, lcy, dp, _, _ in pad_meta)
        else:
            p_min_x, p_max_x, p_min_y, p_max_y = -hx, hx, -hy, hy
        sx0 = round(min(-hx - 4.0, p_min_x - pad_margin), 3)
        sx1 = round(max(hx + 4.0, p_max_x + pad_margin), 3)
        sy0 = round(min(-hy - 4.0, p_min_y - pad_margin), 3)
        sy1 = round(max(hy + 4.0, p_max_y + pad_margin), 3)
        blk.append(
            self._format_record(
                "POLY",
                f"e{tk}",
                tk,
                {
                    "groupId": 0, "netName": "", "layerId": 3, "width": silk_w,
                    "path": [sx0, sy0, "L", sx1, sy0, sx1, sy1, sx0, sy1, sx0, sy0],
                    "locked": False, "zIndex": tk, "polyType": "NORMAL",
                },
            )
        )
        tk += 1
        body_x0, body_x1 = sx0, sx1
        # Add Top Silkscreen (layerId=3) Pin-1 / Cathode polarity indicator cleanly outside the yellow border
        if pad_meta:
            _, p1_num, p1_x, p1_y, p1_dp, _, _ = pad_meta[0]
            pkg_u = (package or "").upper()
            if any(k in pkg_u for k in ("SOD", "SMA", "SMB", "DO-214", "LED", "DIODE", "ZENER")):
                kx = round(sx0 - silk_w - 2.0, 3)
                blk.append(self._format_record("POLY", f"e{tk}", tk, {"groupId": 0, "netName": "", "layerId": 3, "width": 8.0, "path": [kx, sy0, "L", kx, sy1], "locked": False, "zIndex": tk, "polyType": "NORMAL"}))
                body_x0 = round(kx - 4.0, 3)
            else:
                if abs(p1_x - sx0) <= abs(sx1 - p1_x):
                    mx = round(sx0 - 9.0, 3)
                    body_x0 = round(mx - 6.0, 3)
                else:
                    mx = round(sx1 + 9.0, 3)
                    body_x1 = round(mx + 6.0, 3)
                my = round(p1_y, 3)
                blk.append(self._format_record("POLY", f"e{tk}", tk, {"groupId": 0, "netName": "", "layerId": 3, "width": 8, "path": [mx - 3.0, my - 3.0, "L", mx + 3.0, my - 3.0, mx + 3.0, my + 3.0, mx - 3.0, my + 3.0, mx - 3.0, my - 3.0], "locked": False, "zIndex": tk, "polyType": "NORMAL"}))
        self._pending_lib_blocks.append(("FOOTPRINT", fp_uuid, blk))
        self._added_lib_uuids.add(("FOOTPRINT", fp_uuid))
        gen_fps = getattr(self, "_generated_fp_blocks", None)
        if gen_fps is None:
            gen_fps = {}
            self._generated_fp_blocks = gen_fps
        gen_fps[fp_uuid] = list(blk)
        self.doc.footprint_uuids.add(fp_uuid)
        self.doc.footprint_pad_eids[fp_uuid] = {pnum: peid for peid, pnum, *_ in pad_meta}
        self.doc.footprint_body_bboxes[fp_uuid] = (body_x0, sy0, body_x1, sy1)
        self.doc.footprint_shape_bboxes[fp_uuid] = (-hx, -hy, hx, hy)

        # Build DEVICE block
        dev_uuid = self._new_id()
        dev_attrs = {
            "Footprint": fp_uuid, "Value": value, "Supplier": "LCSC",
            "Supplier Part": lcsc_id, "Supplier Footprint": package,
            "Manufacturer Part": mpn or value, "Manufacturer": manufacturer,
            "Add into BOM": "yes", "Convert to PCB": "yes",
        }
        dev_blk = [
            self._format_dochead("DEVICE", dev_uuid, self.doc.client or "rf_pilot"),
            self._format_record("META", "META", 1, {"title": mpn or value or designator, "tags": [package], "source": "", "images": [], "attributes": dev_attrs}),
        ]
        self._pending_lib_blocks.append(("DEVICE", dev_uuid, dev_blk))
        self._added_lib_uuids.add(("DEVICE", dev_uuid))
        self.doc.device_uuids.add(dev_uuid)

        uid_val = unique_id or self._new_id()
        comp_id = self._new_id()

        # Emit PAD_NETs BEFORE COMPONENT (matching official EasyEDA Pro PCB1.epcb2 order)
        for peid, pnum, *_ in pad_meta:
            pnet = str(pin_nets.get(pnum, "") or "")
            if pnet:
                self._ensure_net_record(pnet)
            pn_rec_id = json.dumps(["PAD_NET", comp_id, pnum, peid], separators=(",", ":"), ensure_ascii=False)
            self._pending_lines.append(
                self._format_record("PAD_NET", pn_rec_id, self._alloc_ticket(), {"partitionId": "", "padNet": pnet, "padLen": None, "propagationDelay": None, "attrsMap": {}})
            )

        comp_ticket = self._alloc_ticket()
        comp_attrs: dict[str, Any] = {
            "Designator": designator, "Value": value, "Footprint": fp_uuid,
            "FootprintName": fp_title,
            "Device": dev_uuid,
            "DeviceName": json.dumps({"name": mpn or value or designator, "source": "", "uuid": dev_uuid}, separators=(",", ":"), ensure_ascii=False),
            "Unique ID": uid_val, "Supplier": "LCSC",
            "Supplier Part": lcsc_id, "Manufacturer Part": mpn or value,
            "Supplier Footprint": package, "Manufacturer": manufacturer,
        }
        comp_payload = {
            "partitionId": "", "groupId": 0, "layerId": layer_id,
            "x": px, "y": py, "angle": float(angle), "attrs": comp_attrs,
            "locked": False, "zIndex": -1, "pinSwap": False,
            "pinSwapInfo": {f"{comp_id}{peid}": {"pinClass": "", "differentialPairClass": ""} for peid, *_ in pad_meta},
            "footprintPrimitives": True,
        }
        self._pending_lines.append(self._format_record("COMPONENT", comp_id, comp_ticket, comp_payload))

        silk_layer = 3 if layer_id == 1 else 4
        for idx_a, (akey, aval, ax, ay, vis) in enumerate(
            [
                ("Footprint", fp_uuid, None, None, False),
                ("Designator", designator, round(px - 35.0, 2), round(py + sy1 + 14.0, 2), True),
                ("Device", dev_uuid, None, None, False),
                ("Value", value, None, None, False),
            ],
            start=1,
        ):
            aid = self._new_id()
            apayload = {
                "partitionId": "", "groupID": 0, "parentId": comp_id,
                "layerId": silk_layer, "x": ax, "y": ay, "key": akey, "value": str(aval),
                "keyVisible": False, "valueVisible": vis, "fontFamily": "default",
                "fontSize": 45, "strokeWidth": 6, "bold": 0, "italic": 0,
                "origin": "LEFT_BOTTOM", "angle": 0.0, "reverse": False,
                "expansion": 0, "mirror": False, "locked": False, "zIndex": idx_a, "specialColor": None,
            }
            tk_a = self._alloc_ticket()
            self._pending_lines.append(self._format_record("ATTR", aid, tk_a, apayload))
            self.doc.compacted_records[("ATTR", aid)] = RawRecord(
                "PCB", self.doc.doc_uuid, self.doc.client, "ATTR", aid, tk_a, apayload, -1
            )

        self.doc.components[comp_id] = ComponentPrimitive(
            id=comp_id, ticket=comp_ticket, layer_id=layer_id, x=px, y=py,
            angle=float(angle), designator=designator, attrs=dict(comp_attrs), raw=comp_payload,
        )
        self.doc.component_pin_nets[comp_id] = {pnum: str(pin_nets.get(pnum, "") or "") for _, pnum, *_ in pad_meta}

        rad = math.radians(angle)
        ca, sa = math.cos(rad), math.sin(rad)
        pad_ids: list[str] = []
        for peid, pnum, lcx, lcy, dp, hole_obj, plid in pad_meta:
            wx = round(px + lcx * ca - lcy * sa, 4)
            wy = round(py + lcx * sa + lcy * ca, 4)
            wid = f"{comp_id}{peid}"
            pnet = str(pin_nets.get(pnum, "") or "")
            self.doc.pads[wid] = PadPrimitive(
                id=wid, ticket=comp_ticket, net_name=pnet,
                layer_id=12 if plid == 12 else layer_id, num=pnum,
                center_x=wx, center_y=wy, pad_angle=float(angle),
                default_pad=dp, hole=hole_obj,
                raw={"num": pnum, "centerX": lcx, "centerY": lcy, "layerId": plid, "defaultPad": dp, "hole": hole_obj},
            )
            pad_ids.append(wid)

        return {
            "component_id": comp_id, "designator": designator, "unique_id": uid_val,
            "footprint_uuid": fp_uuid, "footprint_lines": list(blk),
            "device_uuid": dev_uuid, "x": px, "y": py, "pad_ids": pad_ids,
        }
