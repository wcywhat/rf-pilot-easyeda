"""EasyEDA Pro V3 (.epcb2) eventual-consistency log parser and safe append-only patcher.

Verified against official easyeda/easyeda-eprj3-format example PCB1.epcb2:
- Files can contain multiple DOCHEAD blocks (SYMBOL, FOOTPRINT, DEVICE, PCB).
- Each line is `outer_json||inner_json|` where inner_json may be empty (`|||`) for deletions.
- Eventual consistency keeps the highest `ticket` for each `(type, id)` within a document.
- PCB coordinates and widths are in 1 mil (0.0254 mm).
"""

from __future__ import annotations

import io
import json
import math
import re
import shutil
import time
import uuid
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


MIL_TO_MM = 0.0254
MM_TO_MIL = 1.0 / MIL_TO_MM


@dataclass
class RawRecord:
    doc_type: str
    doc_uuid: str
    client: str
    rec_type: str
    rec_id: str
    ticket: int
    data: dict[str, Any] | None  # None means deleted
    line_index: int


@dataclass
class LayerInfo:
    layer_id: int
    layer_type: str
    layer_name: str
    used: bool = True
    order_index: int = 0


@dataclass
class LayerPhysInfo:
    layer_id: int
    material: str | None = None
    thickness_mil: float = 0.0
    permittivity: float | None = None
    loss_tangent: float | None = None
    z_index: int = 0


@dataclass
class LinePrimitive:
    id: str
    ticket: int
    net_name: str
    layer_id: int
    start_x: float
    start_y: float
    end_x: float
    end_y: float
    width: float
    locked: bool = False
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class ArcPrimitive:
    id: str
    ticket: int
    net_name: str
    layer_id: int
    start_x: float
    start_y: float
    end_x: float
    end_y: float
    angle: float  # Sweep angle in degrees (+CCW / -CW)
    width: float
    locked: bool = False
    arc_type: str = "DOT"
    raw: dict[str, Any] = field(default_factory=dict)

    @property
    def length_mil(self) -> float:
        chord = math.hypot(self.end_x - self.start_x, self.end_y - self.start_y)
        if abs(self.angle) < 1e-6 or chord < 1e-9:
            return chord
        theta = math.radians(abs(self.angle))
        half_sin = math.sin(theta / 2.0)
        if half_sin < 1e-9:
            return chord
        radius = chord / (2.0 * half_sin)
        return radius * theta


@dataclass
class ViaPrimitive:
    id: str
    ticket: int
    net_name: str
    center_x: float
    center_y: float
    hole_diameter: float
    via_diameter: float
    via_type: str = "NORMAL"  # v4.1+: "NORMAL", "BLIND", "SUTURE" (stitching via)
    locked: bool = False
    raw: dict[str, Any] = field(default_factory=dict)

    @property
    def is_stitching(self) -> bool:
        return str(self.via_type).upper() in ("SUTURE", "1")


@dataclass
class PadPrimitive:
    id: str
    ticket: int
    net_name: str
    layer_id: int
    num: str
    center_x: float
    center_y: float
    pad_angle: float
    default_pad: Any
    hole: Any = None
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class PourPrimitive:
    id: str
    ticket: int
    net_name: str
    layer_id: int
    name: str
    order: int
    path: list[Any]
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class PouredPrimitive:
    id: str
    ticket: int
    target_pour_id: str
    fills: list[dict[str, Any]]  # Each item has "path": complex polygon
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class RegionPrimitive:
    id: str
    ticket: int
    layer_id: int
    prohibit_types: list[str]
    path: list[Any]
    region_type: str = "PROHIBIT"
    name: str = ""
    raw: dict[str, Any] = field(default_factory=dict)

    @property
    def prohibits_copper_or_plane(self) -> bool:
        upper = {str(x).upper() for x in self.prohibit_types}
        return bool(upper & {"COPPER", "POUR", "PLANE", "4", "7", "8"})

    @property
    def prohibits_tracks(self) -> bool:
        """Return True when REGION prohibits wire/track routing (excluding pour-only `COPPER`/`7` or `COMPONENT`/`2` regions)."""
        if str(self.region_type).upper() != "PROHIBIT" and not self.prohibit_types:
            return False
        if not self.prohibit_types:
            return True
        upper = {str(x).upper() for x in self.prohibit_types}
        if upper & {"TRACK", "WIRE", "WIRES", "ROUTING", "ALL", "1", "5"}:
            return True
        if any(k in (self.name or "").upper() for k in ("ANT", "KEEPOUT", "RADIAT")):
            return True
        return False

    @property
    def prohibits_vias(self) -> bool:
        """Return True when REGION prohibits via placement (excluding pour-only `COPPER`/`7` or `COMPONENT`/`2` regions)."""
        if str(self.region_type).upper() != "PROHIBIT" and not self.prohibit_types:
            return False
        if not self.prohibit_types:
            return True
        upper = {str(x).upper() for x in self.prohibit_types}
        if upper & {"VIA", "VIAS", "TRACK", "WIRE", "WIRES", "ROUTING", "ALL", "1", "3", "5"}:
            return True
        if any(k in (self.name or "").upper() for k in ("ANT", "KEEPOUT", "RADIAT")):
            return True
        return False


@dataclass
class FillPrimitive:
    id: str
    ticket: int
    layer_id: int
    net_name: str
    path: list[Any]
    width: float = 0.0
    fill_style: int = 0  # 0=solid, 1=grid, 2=internal plane
    locked: bool = False
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class ComponentPrimitive:
    id: str
    ticket: int
    layer_id: int
    x: float
    y: float
    angle: float
    designator: str = ""
    attrs: dict[str, Any] = field(default_factory=dict)
    raw: dict[str, Any] = field(default_factory=dict)


def pad_belongs_to_comp_id(prim_id: str, comp_id: str) -> bool:
    """Return True if expanded world primitive ID (`{comp_id}{local_eid}`) belongs to `comp_id` without prefix collision (`e3` vs `e32e24`)."""
    if not comp_id or not prim_id.startswith(comp_id) or len(prim_id) <= len(comp_id):
        return False
    if comp_id[-1].isdigit() and prim_id[len(comp_id)].isdigit():
        return False
    return True


@dataclass
class PcbDocument:
    source_path: Path
    doc_uuid: str
    client: str
    max_ticket: int
    pcb_block_end_line: int
    layers: dict[int, LayerInfo] = field(default_factory=dict)
    layer_phys: dict[int, LayerPhysInfo] = field(default_factory=dict)
    lines: dict[str, LinePrimitive] = field(default_factory=dict)
    arcs: dict[str, ArcPrimitive] = field(default_factory=dict)
    vias: dict[str, ViaPrimitive] = field(default_factory=dict)
    pads: dict[str, PadPrimitive] = field(default_factory=dict)
    pours: dict[str, PourPrimitive] = field(default_factory=dict)
    poured: dict[str, PouredPrimitive] = field(default_factory=dict)
    fills: dict[str, FillPrimitive] = field(default_factory=dict)
    regions: dict[str, RegionPrimitive] = field(default_factory=dict)
    net_types: dict[str, str] = field(default_factory=dict)
    components: dict[str, ComponentPrimitive] = field(default_factory=dict)
    component_pin_nets: dict[str, dict[str, str]] = field(default_factory=dict)
    component_pin_meta: dict[str, dict[str, dict[str, str]]] = field(default_factory=dict)
    footprint_pad_bboxes: dict[str, tuple[float, float, float, float]] = field(default_factory=dict)
    footprint_body_bboxes: dict[str, tuple[float, float, float, float]] = field(default_factory=dict)
    footprint_shape_bboxes: dict[str, tuple[float, float, float, float]] = field(default_factory=dict)  # layer 48: physical part body only
    board_outline: list[LinePrimitive] = field(default_factory=list)
    compacted_records: dict[tuple[str, str], RawRecord] = field(default_factory=dict)
    pcb_block_start_line: int = 0
    footprint_uuids: set[str] = field(default_factory=set)
    device_uuids: set[str] = field(default_factory=set)
    footprint_pad_eids: dict[str, dict[str, str]] = field(default_factory=dict)

    def net_lines(self, net_name: str, layer_id: int | None = None) -> list[LinePrimitive]:
        return [
            ln
            for ln in self.lines.values()
            if ln.net_name == net_name and (layer_id is None or ln.layer_id == layer_id)
        ]

    def net_arcs(self, net_name: str, layer_id: int | None = None) -> list[ArcPrimitive]:
        return [
            arc
            for arc in self.arcs.values()
            if arc.net_name == net_name and (layer_id is None or arc.layer_id == layer_id)
        ]

    def net_vias(self, net_name: str) -> list[ViaPrimitive]:
        return [v for v in self.vias.values() if v.net_name == net_name]

    def copper_layer_ids(self) -> list[int]:
        copper_types = {"TOP", "BOTTOM", "SIGNAL", "PLANE"}
        ordered = [
            l for l in self.layers.values() if l.used and l.layer_type in copper_types
        ]
        # Per v4.1.128 TLayerWire docs: physical stacking order comes from LAYER_PHYS.zIndex.
        # When LAYER_PHYS is omitted (common on cloud exports), TOP (1) is top, inner layers (15..46) are middle, BOTTOM (2) is bottom!
        def _fallback_stack_rank(l: LayerInfo) -> int:
            if l.layer_id == 1 or l.layer_type == "TOP":
                return 0
            if l.layer_id == 2 or l.layer_type == "BOTTOM":
                return 90000
            return 1000 + l.layer_id

        ordered.sort(
            key=lambda l: (
                self.layer_phys[l.layer_id].z_index
                if (l.layer_id in self.layer_phys and self.layer_phys[l.layer_id].z_index > 0)
                else _fallback_stack_rank(l),
                l.order_index,
            )
        )
        return [l.layer_id for l in ordered]


def _parse_encoded_id_index(raw_id: Any) -> int | None:
    """Parse layer IDs encoded either as int or JSON string '["LAYER",1]'."""
    if isinstance(raw_id, int):
        return raw_id
    if isinstance(raw_id, str):
        s = raw_id.strip()
        if s.isdigit():
            return int(s)
        if s.startswith("["):
            try:
                arr = json.loads(s)
                if isinstance(arr, list) and len(arr) >= 2 and isinstance(arr[1], int):
                    return arr[1]
            except json.JSONDecodeError:
                return None
    return None


def _parse_poured_target_id(raw_id: str, inner: dict[str, Any]) -> str:
    if "targetId" in inner and inner["targetId"]:
        return str(inner["targetId"])
    if isinstance(raw_id, str) and raw_id.strip().startswith("["):
        try:
            arr = json.loads(raw_id)
            if isinstance(arr, list) and len(arr) >= 2:
                return str(arr[1])
        except json.JSONDecodeError:
            pass
    return str(raw_id)


def parse_epcb2_line(raw_line: str) -> tuple[dict[str, Any], dict[str, Any] | None] | None:
    """Parse one `outer||inner|` line from an EasyEDA V3 log file."""
    line = raw_line.strip()
    if not line:
        return None
    sep = line.find("||")
    if sep == -1:
        return None
    outer_str = line[:sep].strip()
    inner_str = line[sep + 2 :].strip()
    if inner_str.endswith("|"):
        inner_str = inner_str[:-1].strip()
    outer = json.loads(outer_str)
    if inner_str == "" or inner_str == '""':
        inner = None
    else:
        inner = json.loads(inner_str)
    return outer, inner


def find_epcb2_files(project_path: str | Path) -> list[Path]:
    """Locate .epcb2, .epru, or .epro2 files from either a .eprj3 directory or a direct file path."""
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
        return [p]
    if p.is_dir():
        pcb_dir = p / "pcb"
        if pcb_dir.is_dir():
            files = sorted(pcb_dir.glob("*.epcb2"))
            if files:
                return files
        epcb2s = sorted(p.rglob("*.epcb2"))
        if epcb2s:
            return epcb2s
        eprus = sorted(p.rglob("*.epru"))
        if eprus:
            return eprus
        epro2s = sorted(p.rglob("*.epro2"))
        if epro2s:
            return epro2s
    raise FileNotFoundError(f"Could not locate .epcb2/.epru/.epro2 under: {p}")


def _read_pcb_source_lines(path: Path) -> list[str]:
    """Read V3 log lines from .epcb2, .epru, or zipped .epro2 archive."""
    if path.suffix.lower() == ".epro2" or zipfile.is_zipfile(path):
        with zipfile.ZipFile(path, "r") as zf:
            names = zf.namelist()
            target = next(
                (n for n in names if n.lower().endswith(".epru")),
                next((n for n in names if n.lower().endswith(".epcb2")), None),
            )
            if not target:
                raise ValueError(f"Archive {path} does not contain any .epru or .epcb2 entry")
            return zf.read(target).decode("utf-8", errors="replace").splitlines()
    return path.read_text(encoding="utf-8").splitlines()


def _discover_companion_lines(path: Path) -> list[str]:
    """Load external .elib2/.efoo2/.edev2/.esym2/.esch2 lines from a multi-file .eprj3 project."""
    extra_lines: list[str] = []
    if path.suffix.lower() == ".epro2" or (path.is_file() and zipfile.is_zipfile(path)):
        with zipfile.ZipFile(path, "r") as zf:
            for name in sorted(zf.namelist()):
                low = name.lower()
                if low.endswith((".elib2", ".efoo2", ".edev2", ".esym2", ".esch2")):
                    extra_lines.extend(zf.read(name).decode("utf-8", errors="replace").splitlines())
        return extra_lines

    if not path.is_file():
        return extra_lines

    parent = path.parent
    proj_root: Path | None = None
    if parent.name.lower() == "pcb" and parent.parent.is_dir():
        proj_root = parent.parent
    elif (
        any(parent.glob("*.eprj3"))
        or any(parent.glob("*.elib2"))
        or any(parent.glob("*.esch2"))
        or (parent / "library").is_dir()
        or (parent / "sch").is_dir()
    ):
        proj_root = parent

    if proj_root is None:
        return extra_lines

    companion_exts = (".elib2", ".efoo2", ".edev2", ".esym2", ".esch2")
    resolved_self = path.resolve()
    for ext in companion_exts:
        for cand in sorted(proj_root.rglob(f"*{ext}")):
            try:
                if cand.resolve() == resolved_self:
                    continue
                extra_lines.extend(cand.read_text(encoding="utf-8", errors="replace").splitlines())
            except OSError:
                continue
    return extra_lines


_USEFUL_DEVICE_ATTR_KEYS = (
    "Value",
    "Resistance",
    "Capacitance",
    "Inductance",
    "LCSC Part Name",
    "Supplier Part",
    "Manufacturer",
    "Manufacturer Part",
    "Supplier Footprint",
    "Voltage Rating",
    "Voltage - Supply",
    "Voltage-Supply(Max)",
    "Output Voltage",
    "Output Current",
    "Voltage Dropout",
    "Power(Watts)",
    "Tolerance",
    "Temperature Coefficient",
    "Type",
    "Description",
)


def parse_epcb2(epcb2_path: str | Path) -> PcbDocument:
    """Parse an EasyEDA V3 .epcb2 / .epru / .epro2 file (plus companion .elib2/.esch2 files) into PcbDocument."""
    path = Path(epcb2_path)
    raw_lines = _read_pcb_source_lines(path)
    companion_lines = _discover_companion_lines(path)

    footprint_pad_records: dict[str, dict[str, RawRecord]] = {}
    footprint_slot_records: dict[str, dict[str, RawRecord]] = {}
    footprint_body_pts: dict[str, list[tuple[float, float]]] = {}
    footprint_shape_pts: dict[str, list[tuple[float, float]]] = {}
    footprint_titles: dict[str, str] = {}
    footprint_uuids_seen: set[str] = set()
    device_uuids_seen: set[str] = set()
    symbol_pin_attrs: dict[str, dict[str, dict[str, str]]] = {}  # sym_uuid -> pin_id -> {key: val}
    device_to_footprint: dict[str, str] = {}
    device_to_symbol: dict[str, str] = {}
    device_titles: dict[str, str] = {}
    device_tags: dict[str, list[str]] = {}
    device_meta_attrs: dict[str, dict[str, Any]] = {}
    # SCH_PAGE component child attributes: (doc_uuid, attr_id) -> (ticket, parent_id, key, val)
    sch_attr_records: dict[tuple[str, str], tuple[int, str, str, Any]] = {}

    def _ingest_meta_record(
        doc_type: str,
        doc_uuid: str,
        doc_client: str,
        rec_type: str,
        outer: dict[str, Any],
        inner: dict[str, Any] | None,
        line_idx: int,
    ) -> None:
        if doc_type == "FOOTPRINT" and doc_uuid:
            footprint_uuids_seen.add(doc_uuid)
        if doc_type == "DEVICE" and doc_uuid:
            device_uuids_seen.add(doc_uuid)
        if doc_type == "FOOTPRINT" and rec_type == "META" and isinstance(inner, dict):
            title = str(inner.get("title") or "")
            if title:
                footprint_titles[doc_uuid] = title
            return

        if doc_type == "FOOTPRINT" and rec_type == "PAD":
            ticket = int(outer.get("ticket", 0))
            rec_id = str(outer.get("id", ""))
            fp_bucket = footprint_pad_records.setdefault(doc_uuid, {})
            prev = fp_bucket.get(rec_id)
            cand = RawRecord(doc_type, doc_uuid, doc_client, rec_type, rec_id, ticket, inner, line_idx)
            if prev is None or cand.ticket >= prev.ticket:
                fp_bucket[rec_id] = cand
            return

        if doc_type == "FOOTPRINT" and rec_type in ("POLY", "LINE", "FILL") and isinstance(inner, dict):
            lid = int(inner.get("layerId", 0))
            if rec_type == "FILL" and lid == 12:
                ticket = int(outer.get("ticket", 0))
                rec_id = str(outer.get("id", ""))
                sb = footprint_slot_records.setdefault(doc_uuid, {})
                prev_s = sb.get(rec_id)
                cand_s = RawRecord(doc_type, doc_uuid, doc_client, rec_type, rec_id, ticket, inner, line_idx)
                if prev_s is None or cand_s.ticket >= prev_s.ticket:
                    sb[rec_id] = cand_s
            if lid in (3, 13, 14, 48, 49):
                pts = (footprint_shape_pts if lid == 48 else footprint_body_pts).setdefault(doc_uuid, [])
                if rec_type == "LINE":
                    pts.append((float(inner.get("startX", 0.0)), float(inner.get("startY", 0.0))))
                    pts.append((float(inner.get("endX", 0.0)), float(inner.get("endY", 0.0))))
                else:
                    raw_path = inner.get("path") or []
                    flat = raw_path[0] if (raw_path and isinstance(raw_path[0], list)) else raw_path
                    if flat and flat[0] == "CIRCLE" and len(flat) >= 4:
                        cx, cy, r = float(flat[1]), float(flat[2]), abs(float(flat[3]))
                        pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
                    else:
                        k = 0
                        while k + 1 < len(flat):
                            if isinstance(flat[k], (int, float)) and isinstance(flat[k + 1], (int, float)):
                                pts.append((float(flat[k]), float(flat[k + 1])))
                                k += 2
                            else:
                                k += 1
            return

        if doc_type == "SYMBOL" and rec_type == "ATTR" and isinstance(inner, dict):
            pid = str(inner.get("parentId") or "")
            kname = str(inner.get("key") or "")
            if pid and kname in ("Pin Number", "Pin Name", "Pin Type"):
                symbol_pin_attrs.setdefault(doc_uuid, {}).setdefault(pid, {})[kname] = str(inner.get("value") or "")
            return

        if doc_type == "DEVICE" and rec_type == "META" and isinstance(inner, dict):
            attrs = inner.get("attributes") or {}
            if isinstance(attrs, dict) and attrs:
                merged_da = device_meta_attrs.setdefault(doc_uuid, {})
                for ak, av in attrs.items():
                    if av is not None and str(av).strip() != "":
                        merged_da[ak] = av
            tags = inner.get("tags")
            if isinstance(tags, list) and tags:
                device_tags[doc_uuid] = [str(t) for t in tags if t]
            fp_uuid = attrs.get("Footprint") if isinstance(attrs, dict) else None
            if fp_uuid:
                device_to_footprint[doc_uuid] = str(fp_uuid)
            sym_uuid = attrs.get("Symbol") if isinstance(attrs, dict) else None
            if sym_uuid:
                device_to_symbol[doc_uuid] = str(sym_uuid)
            dtitle = str(
                inner.get("title")
                or (attrs.get("Manufacturer Part") if isinstance(attrs, dict) else "")
                or (attrs.get("Name") if isinstance(attrs, dict) else "")
                or ""
            )
            if dtitle and not dtitle.startswith("={"):
                device_titles[doc_uuid] = dtitle
            return

        if doc_type in ("SCH_PAGE", "SCHEMATIC") and rec_type == "ATTR":
            ticket = int(outer.get("ticket", 0))
            rec_id = str(outer.get("id", ""))
            akey = (doc_uuid, rec_id)
            prev_a = sch_attr_records.get(akey)
            if prev_a is None or ticket >= prev_a[0]:
                if inner is None:
                    sch_attr_records[akey] = (ticket, "", "", None)
                elif isinstance(inner, dict):
                    pid = str(inner.get("parentId") or "")
                    kname = str(inner.get("key") or "")
                    if pid and kname:
                        sch_attr_records[akey] = (ticket, pid, kname, inner.get("value"))
            return

    # 1. Pre-load external companion .elib2 / .esch2 files if present in project directory
    c_doc_type, c_doc_uuid, c_client = "", "", ""
    for c_idx, c_line in enumerate(companion_lines):
        parsed = parse_epcb2_line(c_line)
        if parsed is None:
            continue
        outer, inner = parsed
        rtype = str(outer.get("type", ""))
        if rtype == "DOCHEAD":
            if isinstance(inner, dict):
                c_doc_type = str(inner.get("docType", ""))
                c_doc_uuid = str(inner.get("uuid", ""))
                c_client = str(inner.get("client", ""))
            continue
        _ingest_meta_record(c_doc_type, c_doc_uuid, c_client, rtype, outer, inner, c_idx)

    # 2. Scan primary PCB / .epru source lines
    current_doc_type = ""
    current_doc_uuid = ""
    current_client = ""
    pcb_uuid = ""
    pcb_client = ""
    pcb_records: dict[tuple[str, str], RawRecord] = {}
    max_ticket = 0
    pcb_block_start_line = 0
    pcb_block_end_line = len(raw_lines)
    in_pcb = False

    for idx, raw_line in enumerate(raw_lines):
        parsed = parse_epcb2_line(raw_line)
        if parsed is None:
            continue
        outer, inner = parsed
        rec_type = str(outer.get("type", ""))

        if rec_type == "DOCHEAD":
            if in_pcb:
                pcb_block_end_line = idx
                in_pcb = False
            if isinstance(inner, dict):
                current_doc_type = str(inner.get("docType", ""))
                current_doc_uuid = str(inner.get("uuid", ""))
                current_client = str(inner.get("client", ""))
                if current_doc_type == "FOOTPRINT" and current_doc_uuid:
                    footprint_uuids_seen.add(current_doc_uuid)
                elif current_doc_type == "DEVICE" and current_doc_uuid:
                    device_uuids_seen.add(current_doc_uuid)
                if current_doc_type == "PCB":
                    in_pcb = True
                    pcb_block_start_line = idx
                    pcb_uuid = current_doc_uuid
                    pcb_client = current_client
            continue

        if not in_pcb:
            _ingest_meta_record(current_doc_type, current_doc_uuid, current_client, rec_type, outer, inner, idx)
            continue

        ticket = int(outer.get("ticket", 0))
        if ticket > max_ticket:
            max_ticket = ticket
        rec_id = str(outer.get("id", rec_type))
        key = (rec_type, rec_id)
        candidate = RawRecord(
            doc_type=current_doc_type,
            doc_uuid=current_doc_uuid,
            client=current_client,
            rec_type=rec_type,
            rec_id=rec_id,
            ticket=ticket,
            data=inner,
            line_index=idx,
        )
        prev = pcb_records.get(key)
        if prev is None:
            pcb_records[key] = candidate
        elif candidate.ticket > prev.ticket:
            pcb_records[key] = candidate
        elif candidate.ticket == prev.ticket and candidate.client <= prev.client:
            pcb_records[key] = candidate

    if in_pcb:
        pcb_block_end_line = len(raw_lines)

    # Filter out deleted records
    live_records = {k: v for k, v in pcb_records.items() if v.data is not None}

    doc = PcbDocument(
        source_path=path,
        doc_uuid=pcb_uuid,
        client=pcb_client,
        max_ticket=max_ticket,
        pcb_block_end_line=pcb_block_end_line,
        compacted_records=live_records,
        pcb_block_start_line=pcb_block_start_line,
        footprint_uuids=footprint_uuids_seen,
        device_uuids=device_uuids_seen,
    )

    pad_nets_by_triple: dict[tuple[str, str, str], str] = {}  # (comp_id, pad_num, pad_eid) -> net_name
    pad_nets_by_num: dict[tuple[str, str], str] = {}  # (comp_id, pad_num) -> net_name
    pad_nets_by_eid: dict[tuple[str, str], str] = {}  # (comp_id, pad_eid) -> net_name
    comp_child_attrs: dict[str, dict[str, Any]] = {}
    layer_order = 0
    for rec in sorted(live_records.values(), key=lambda r: r.line_index):
        d = rec.data
        assert d is not None
        t = rec.rec_type

        if t == "PAD_NET":
            try:
                arr = json.loads(rec.rec_id)
                if isinstance(arr, list) and len(arr) >= 4:
                    comp_id = str(arr[1])
                    pad_num = str(arr[2])
                    pad_eid = str(arr[3])
                    net_val = str(d.get("padNet") or "")
                    pad_nets_by_triple[(comp_id, pad_num, pad_eid)] = net_val
                    if pad_num:
                        pad_nets_by_num[(comp_id, pad_num)] = net_val
                    if pad_eid:
                        pad_nets_by_eid[(comp_id, pad_eid)] = net_val
                    if net_val:
                        doc.component_pin_nets.setdefault(comp_id, {})[pad_num] = net_val
                    elif pad_num in doc.component_pin_nets.get(comp_id, {}):
                        doc.component_pin_nets[comp_id].pop(pad_num, None)
            except json.JSONDecodeError:
                pass
            continue

        if t == "LAYER":
            lid = _parse_encoded_id_index(rec.rec_id)
            if lid is not None:
                use_val = d.get("use")
                if use_val is None:
                    use_val = bool(int(d.get("status", 1)) & 1)
                doc.layers[lid] = LayerInfo(
                    layer_id=lid,
                    layer_type=str(d.get("layerType", "")),
                    layer_name=str(d.get("layerName", f"Layer{lid}")),
                    used=bool(use_val),
                    order_index=layer_order,
                )
                layer_order += 1

        elif t == "LAYER_PHYS":
            lid = _parse_encoded_id_index(rec.rec_id)
            if lid is not None:
                doc.layer_phys[lid] = LayerPhysInfo(
                    layer_id=lid,
                    material=d.get("material"),
                    thickness_mil=float(d.get("thickness") or 0.0),
                    permittivity=float(d["permittivity"]) if d.get("permittivity") is not None else None,
                    loss_tangent=float(d["lossTangent"]) if d.get("lossTangent") is not None else None,
                    z_index=int(d.get("zIndex") or 0),
                )

        elif t == "LINE":
            lp = LinePrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                net_name=str(d.get("netName") or ""),
                layer_id=int(d.get("layerId", 1)),
                start_x=float(d.get("startX", 0.0)),
                start_y=float(d.get("startY", 0.0)),
                end_x=float(d.get("endX", 0.0)),
                end_y=float(d.get("endY", 0.0)),
                width=float(d.get("width", 0.0)),
                locked=bool(d.get("locked", False)),
                raw=d,
            )
            if lp.layer_id == 11:
                doc.board_outline.append(lp)
            else:
                doc.lines[lp.id] = lp

        elif t == "ARC":
            ap = ArcPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                net_name=str(d.get("netName") or ""),
                layer_id=int(d.get("layerId", 1)),
                start_x=float(d.get("startX", 0.0)),
                start_y=float(d.get("startY", 0.0)),
                end_x=float(d.get("endX", 0.0)),
                end_y=float(d.get("endY", 0.0)),
                angle=float(d.get("angle", 0.0)),
                width=float(d.get("width", 0.0)),
                locked=bool(d.get("locked", False)),
                arc_type=str(d.get("arcType") or "DOT"),
                raw=d,
            )
            if ap.layer_id != 11:
                doc.arcs[ap.id] = ap

        elif t == "VIA":
            raw_vt = d.get("viaType", "NORMAL")
            if raw_vt in (1, "1"):
                vt_norm = "SUTURE"
            elif raw_vt in (0, "0", None, ""):
                vt_norm = "NORMAL"
            else:
                vt_norm = str(raw_vt).upper()
            vp = ViaPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                net_name=str(d.get("netName") or ""),
                center_x=float(d.get("centerX", 0.0)),
                center_y=float(d.get("centerY", 0.0)),
                hole_diameter=float(d.get("holeDiameter", 12.0)),
                via_diameter=float(d.get("viaDiameter", 24.0)),
                via_type=vt_norm,
                locked=bool(d.get("locked", False)),
                raw=d,
            )
            doc.vias[vp.id] = vp

        elif t == "PAD":
            pp = PadPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                net_name=str(d.get("netName") or ""),
                layer_id=int(d.get("layerId", 1)),
                num=str(d.get("num", "")),
                center_x=float(d.get("centerX", 0.0)),
                center_y=float(d.get("centerY", 0.0)),
                pad_angle=float(d.get("padAngle", 0.0)),
                default_pad=d.get("defaultPad"),
                hole=d.get("hole"),
                raw=d,
            )
            doc.pads[pp.id] = pp

        elif t == "POUR":
            pr = PourPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                net_name=str(d.get("netName") or ""),
                layer_id=int(d.get("layerId", 1)),
                name=str(d.get("name", "")),
                order=int(d.get("order", 0)),
                path=list(d.get("path") or []),
                raw=d,
            )
            doc.pours[pr.id] = pr

        elif t == "POURED":
            target_id = _parse_poured_target_id(rec.rec_id, d)
            fills: list[dict[str, Any]] = []
            if "pourFill" in d and isinstance(d["pourFill"], list):
                fills = d["pourFill"]
            elif "path" in d:
                fills = [{"strokeWidth": d.get("strokeWidth", 0), "fill": bool(d.get("fill", 1)), "path": d["path"]}]
            doc.poured[rec.rec_id] = PouredPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                target_pour_id=target_id,
                fills=fills,
                raw=d,
            )

        elif t == "REGION":
            rg = RegionPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                layer_id=int(d.get("layerId", 1)),
                prohibit_types=[str(x) for x in (d.get("prohibitType") or [])],
                path=list(d.get("path") or []),
                region_type=str(d.get("regionType") or "PROHIBIT"),
                name=str(d.get("name") or ""),
                raw=d,
            )
            doc.regions[rg.id] = rg

        elif t == "FILL":
            f_style_raw = d.get("fillStyle", 0)
            f_style = int(f_style_raw) if isinstance(f_style_raw, (int, float)) else 0
            fl = FillPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                layer_id=int(d.get("layerId", 1)),
                net_name=str(d.get("netName") or d.get("net") or ""),
                path=list(d.get("path") or []),
                width=float(d.get("width", 0.0) or 0.0),
                fill_style=f_style,
                locked=bool(d.get("locked", False)),
                raw=d,
            )
            doc.fills[fl.id] = fl

        elif t == "NET":
            ntype = d.get("netType")
            if ntype and rec.rec_id:
                net_key = str(rec.rec_id)
                if net_key.startswith("["):
                    try:
                        arr = json.loads(net_key)
                        if isinstance(arr, list) and len(arr) >= 2:
                            net_key = str(arr[1])
                    except json.JSONDecodeError:
                        pass
                doc.net_types[net_key] = str(ntype)

        elif t == "POLY":
            lid_poly = int(d.get("layerId", 0))
            ptype_poly = str(d.get("polyType") or "")
            if lid_poly == 11 or ptype_poly == "BOARD_OUTLINE":
                from .geometry import parse_complex_polygon

                poly_geom = parse_complex_polygon(list(d.get("path") or []))
                if poly_geom is not None and not poly_geom.is_empty:
                    polys = [poly_geom] if hasattr(poly_geom, "exterior") else list(getattr(poly_geom, "geoms", []))
                    w_out = float(d.get("width", 6.0))
                    for p_idx, pg in enumerate(polys):
                        if not hasattr(pg, "exterior"):
                            continue
                        coords = list(pg.exterior.coords)
                        for s_idx in range(len(coords) - 1):
                            x0, y0 = coords[s_idx]
                            x1, y1 = coords[s_idx + 1]
                            if math.hypot(x1 - x0, y1 - y0) > 0.2:
                                doc.board_outline.append(
                                    LinePrimitive(
                                        id=f"{rec.rec_id}_p{p_idx}_{s_idx}",
                                        ticket=rec.ticket,
                                        net_name="",
                                        layer_id=11,
                                        start_x=float(x0),
                                        start_y=float(y0),
                                        end_x=float(x1),
                                        end_y=float(y1),
                                        width=w_out,
                                        locked=bool(d.get("locked", False)),
                                    )
                                )

        elif t == "ATTR":
            parent_id = str(d.get("parentId") or "")
            key_name = str(d.get("key") or "")
            if parent_id and key_name:
                comp_child_attrs.setdefault(parent_id, {})[key_name] = d.get("value")

        elif t == "COMPONENT":
            attrs = dict(d.get("attrs") or {})
            raw_des = str(attrs.get("Designator") or attrs.get("Name") or "").strip()
            designator = "" if raw_des.startswith("={") else raw_des
            cp = ComponentPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                layer_id=int(d.get("layerId", 1)),
                x=float(d.get("x", 0.0)),
                y=float(d.get("y", 0.0)),
                angle=float(d.get("angle", 0.0)),
                designator=designator,
                attrs=attrs,
                raw=d,
            )
            doc.components[cp.id] = cp

    # Group compacted SCH_PAGE component attributes by Unique ID and Designator
    sch_parent_groups: dict[tuple[str, str], dict[str, Any]] = {}
    for (s_doc, _), (_, s_pid, s_key, s_val) in sch_attr_records.items():
        if s_pid and s_key and s_val is not None:
            sch_parent_groups.setdefault((s_doc, s_pid), {})[s_key] = s_val

    sch_by_uid: dict[str, dict[str, Any]] = {}
    sch_by_des: dict[str, dict[str, Any]] = {}
    for grp in sch_parent_groups.values():
        uid = str(grp.get("Unique ID") or "").strip()
        des = str(grp.get("Designator") or "").strip()
        if uid:
            sch_by_uid[uid] = grp
        if des and "?" not in des:
            sch_by_des[des] = grp

    # Merge child ATTR records + SCH_PAGE attributes + DEVICE META tags/specs into COMPONENTs
    for comp in doc.components.values():
        child = comp_child_attrs.get(comp.id) or {}
        if child:
            for k, v in child.items():
                if v is not None and (k not in comp.attrs or comp.attrs[k] in ("", None)):
                    comp.attrs[k] = v
            cdes = str(child.get("Designator") or "").strip()
            if cdes and not cdes.startswith("={") and (not comp.designator or comp.designator.startswith("={")):
                comp.designator = cdes

        uid_val = str(comp.attrs.get("Unique ID") or "").strip()
        sch_grp = (sch_by_uid.get(uid_val) if uid_val else None) or (
            sch_by_des.get(comp.designator) if comp.designator else None
        )
        if sch_grp:
            for k, v in sch_grp.items():
                if v is None:
                    continue
                sv = str(v).strip()
                if not sv or sv.startswith("={"):
                    continue
                cur_v = comp.attrs.get(k)
                if cur_v is None or str(cur_v).strip() == "" or str(cur_v).strip().startswith("={"):
                    comp.attrs[k] = v

        dev_uuid = str(comp.attrs.get("Device") or "")
        if not dev_uuid:
            dev_raw = comp.attrs.get("DeviceName")
            if isinstance(dev_raw, str) and dev_raw.strip().startswith("{"):
                try:
                    dev_uuid = str(json.loads(dev_raw).get("uuid") or "")
                except json.JSONDecodeError:
                    pass
        fp_uuid_attr = str(comp.attrs.get("Footprint") or "")
        if "DeviceName" not in comp.attrs or not comp.attrs.get("DeviceName"):
            resolved_title = device_titles.get(dev_uuid) or footprint_titles.get(fp_uuid_attr) or ""
            if resolved_title:
                comp.attrs["DeviceName"] = resolved_title
        if fp_uuid_attr and fp_uuid_attr in footprint_titles and "FootprintName" not in comp.attrs:
            comp.attrs["FootprintName"] = footprint_titles[fp_uuid_attr]

        if dev_uuid in device_tags and "DeviceTags" not in comp.attrs:
            comp.attrs["DeviceTags"] = list(device_tags[dev_uuid])
        if dev_uuid in device_meta_attrs:
            dmeta = device_meta_attrs[dev_uuid]
            for dk in _USEFUL_DEVICE_ATTR_KEYS:
                dv = dmeta.get(dk)
                if dv is None:
                    continue
                sdv = str(dv).strip()
                if not sdv or sdv.startswith("={"):
                    continue
                cur_v = comp.attrs.get(dk)
                if cur_v is None or str(cur_v).strip() == "" or str(cur_v).strip().startswith("={"):
                    comp.attrs[dk] = dv

    # Store footprint pad & silkscreen/body bounding boxes (used for module PCB antenna overhang audit)
    for fp_uuid, pad_map in footprint_pad_records.items():
        pxs, pys = [], []
        eid_map: dict[str, str] = {}
        for pr in pad_map.values():
            if pr.data:
                pxs.append(float(pr.data.get("centerX", 0.0)))
                pys.append(float(pr.data.get("centerY", 0.0)))
                pnum_fp = str(pr.data.get("num", "")).strip()
                if pnum_fp:
                    eid_map[pnum_fp] = pr.rec_id
        if eid_map:
            doc.footprint_pad_eids[fp_uuid] = eid_map
        if pxs and pys:
            doc.footprint_pad_bboxes[fp_uuid] = (min(pxs), min(pys), max(pxs), max(pys))
    for pts_map, bbox_map in ((footprint_body_pts, doc.footprint_body_bboxes), (footprint_shape_pts, doc.footprint_shape_bboxes)):
        for fp_uuid, bpts in pts_map.items():
            if bpts:
                bxs = [p[0] for p in bpts]
                bys = [p[1] for p in bpts]
                bbox_map[fp_uuid] = (min(bxs), min(bys), max(bxs), max(bys))

    # Populate component_pin_meta from embedded SYMBOL pin tables + PAD_NET
    sym_num_to_meta: dict[str, dict[str, dict[str, str]]] = {}
    for sym_uuid, pin_dict in symbol_pin_attrs.items():
        by_num: dict[str, dict[str, str]] = {}
        for pmeta in pin_dict.values():
            pnum = pmeta.get("Pin Number", "").strip()
            if pnum:
                by_num[pnum] = {
                    "name": pmeta.get("Pin Name", "").strip(),
                    "type": pmeta.get("Pin Type", "").strip(),
                }
        if by_num:
            sym_num_to_meta[sym_uuid] = by_num

    for comp in doc.components.values():
        dev_uuid = str(comp.attrs.get("Device") or "")
        if not dev_uuid:
            dev_raw = comp.attrs.get("DeviceName")
            if isinstance(dev_raw, str) and dev_raw.strip().startswith("{"):
                try:
                    dev_uuid = str(json.loads(dev_raw).get("uuid") or "")
                except json.JSONDecodeError:
                    pass
        sym_uuid = device_to_symbol.get(dev_uuid, "") or str(comp.attrs.get("Symbol") or "")
        pin_table = sym_num_to_meta.get(sym_uuid, {})
        pmap = doc.component_pin_nets.get(comp.id, {})
        all_nums = set(pin_table.keys()) | set(pmap.keys())
        if all_nums:
            cmeta: dict[str, dict[str, str]] = {}
            for num in all_nums:
                info = pin_table.get(num, {})
                cmeta[num] = {
                    "name": info.get("name", ""),
                    "type": info.get("type", ""),
                    "net": pmap.get(num, ""),
                }
            doc.component_pin_meta[comp.id] = cmeta

    # Expand embedded FOOTPRINT pads for every placed COMPONENT into world PCB coordinates
    for comp in doc.components.values():
        fp_uuid = None
        if comp.attrs.get("Footprint"):
            fp_uuid = str(comp.attrs["Footprint"])
        if not fp_uuid and comp.attrs.get("Device"):
            fp_uuid = device_to_footprint.get(str(comp.attrs["Device"]))
        if not fp_uuid:
            dev_raw = comp.attrs.get("DeviceName")
            if isinstance(dev_raw, str) and dev_raw.strip().startswith("{"):
                try:
                    dev_obj = json.loads(dev_raw)
                    dev_uuid = dev_obj.get("uuid")
                    if dev_uuid and str(dev_uuid) in device_to_footprint:
                        fp_uuid = device_to_footprint[str(dev_uuid)]
                except json.JSONDecodeError:
                    pass
        if not fp_uuid or fp_uuid not in footprint_pad_records:
            continue

        rad = math.radians(comp.angle)
        cos_a = math.cos(rad)
        sin_a = math.sin(rad)
        on_bottom = comp.layer_id == 2
        for pad_rec in footprint_pad_records[fp_uuid].values():
            pd = pad_rec.data
            if pd is None:
                continue
            lx = float(pd.get("centerX", 0.0))
            ly = float(pd.get("centerY", 0.0))
            if on_bottom:
                ly = -ly
            wx = comp.x + lx * cos_a - ly * sin_a
            wy = comp.y + lx * sin_a + ly * cos_a
            local_layer = int(pd.get("layerId", 1))
            if on_bottom and local_layer == 1:
                world_layer = 2
            elif on_bottom and local_layer == 2:
                world_layer = 1
            else:
                world_layer = local_layer
            pnum = str(pd.get("num", ""))
            if (comp.id, pnum, pad_rec.rec_id) in pad_nets_by_triple:
                net_name = pad_nets_by_triple[(comp.id, pnum, pad_rec.rec_id)]
            elif pnum and (comp.id, pnum) in pad_nets_by_num:
                net_name = pad_nets_by_num[(comp.id, pnum)]
            elif (not pnum or (comp.id, pnum) not in pad_nets_by_num) and (comp.id, pad_rec.rec_id) in pad_nets_by_eid:
                net_name = pad_nets_by_eid[(comp.id, pad_rec.rec_id)]
            else:
                net_name = str(pd.get("netName") or "")
            world_id = f"{comp.id}{pad_rec.rec_id}"
            if world_id not in doc.pads:
                doc.pads[world_id] = PadPrimitive(
                    id=world_id,
                    ticket=comp.ticket,
                    net_name=net_name,
                    layer_id=world_layer,
                    num=pnum,
                    center_x=wx,
                    center_y=wy,
                    pad_angle=float(pd.get("padAngle", 0.0)) + comp.angle,
                    default_pad=pd.get("defaultPad"),
                    hole=pd.get("hole"),
                    raw=pd,
                )

        # Also expand footprint Multi-Layer (layerId=12) NPTH/Slot FILLs (e.g. Type-C locating peg holes)
        for slot_rec in (footprint_slot_records.get(fp_uuid) or {}).values():
            sd = slot_rec.data
            if not isinstance(sd, dict):
                continue
            wpath = _transform_v3_path(sd.get("path") or [], comp.x, comp.y, comp.angle, on_bottom)
            world_fid = f"{comp.id}{slot_rec.rec_id}"
            if wpath and world_fid not in doc.fills:
                doc.fills[world_fid] = FillPrimitive(
                    id=world_fid,
                    ticket=comp.ticket,
                    net_name=str(sd.get("netName") or ""),
                    layer_id=12,
                    width=float(sd.get("width", 0.0) or 0.0),
                    fill_style=0,
                    path=wpath,
                    locked=bool(sd.get("locked", False)),
                    raw=sd,
                )

    return doc


def _transform_v3_path(
    path: list[Any],
    tx: float,
    ty: float,
    angle_deg: float,
    mirror_y: bool = False,
) -> list[Any]:
    """Transform an EasyEDA V3 path (`CIRCLE`, `R`, or coordinate stream) by `(tx, ty, angle_deg)`."""
    if not path:
        return []
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)

    def _xform_pt(lx: float, ly: float) -> tuple[float, float]:
        if mirror_y:
            ly = -ly
        return (round(tx + lx * ca - ly * sa, 4), round(ty + lx * sa + ly * ca, 4))

    def _xform_single(toks: list[Any]) -> list[Any]:
        if not toks:
            return []
        head = toks[0]
        if head == "CIRCLE" and len(toks) >= 4:
            wx, wy = _xform_pt(float(toks[1]), float(toks[2]))
            return ["CIRCLE", wx, wy, float(toks[3])]
        if head == "R" and len(toks) >= 5:
            wx, wy = _xform_pt(float(toks[1]), float(toks[2]))
            rot = (float(toks[5]) if len(toks) >= 6 else 0.0) + angle_deg
            out_r: list[Any] = ["R", wx, wy, float(toks[3]), float(toks[4]), round(rot, 4)]
            if len(toks) >= 7:
                out_r.append(toks[6])
            return out_r
        out_t: list[Any] = []
        i = 0
        n = len(toks)
        while i < n:
            t = toks[i]
            if isinstance(t, str):
                out_t.append(t)
                i += 1
                if t.upper() in ("ARC", "CARC") and i + 2 < n:
                    out_t.append(toks[i])
                    wx, wy = _xform_pt(float(toks[i + 1]), float(toks[i + 2]))
                    out_t.extend([wx, wy])
                    i += 3
                continue
            if i + 1 < n and not isinstance(toks[i + 1], str):
                wx, wy = _xform_pt(float(t), float(toks[i + 1]))
                out_t.extend([wx, wy])
                i += 2
            else:
                out_t.append(t)
                i += 1
        return out_t

    if isinstance(path[0], list):
        return [_xform_single(sub) for sub in path if isinstance(sub, list)]
    return _xform_single(path)


class SafeEpcb2Patcher:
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
        dx = nx - old_x
        dy = ny - old_y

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
    ) -> bool:
        """Explicitly position a component's silkscreen Designator ATTR cleanly inside the board."""
        updated = False
        for arec in self.doc.compacted_records.values():
            if (
                arec.rec_type == "ATTR"
                and isinstance(arec.data, dict)
                and str(arec.data.get("parentId") or "") == comp.id
                and str(arec.data.get("key") or "") == "Designator"
            ):
                na = dict(arec.data)
                na["x"] = round(float(x), 4)
                na["y"] = round(float(y), 4)
                na["angle"] = round(float(angle) % 360.0, 4)
                if origin:
                    na["origin"] = origin
                arec.data = na
                self._pending_lines.append(self._format_record("ATTR", arec.rec_id, self._alloc_ticket(), na))
                updated = True
        return updated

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
        # Tombstone any existing L11 LINE or BOARD_OUTLINE POLY records
        for (rtype, rid), rec in list(self.doc.compacted_records.items()):
            if not isinstance(rec.data, dict):
                continue
            lid = int(rec.data.get("layerId", 0) or 0)
            if rtype == "LINE" and lid == 11:
                self.delete_line(rid)
            elif rtype == "POLY" and (lid == 11 or str(rec.data.get("polyType") or "") == "BOARD_OUTLINE"):
                self._pending_lines.append(self._format_record("POLY", rid, self._alloc_ticket(), None))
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

    @staticmethod
    def _normalize_smd_package(package: str) -> str:
        u = (package or "").upper()
        for code in ("0402", "0603", "0805", "1206"):
            if code in u:
                return code
        return "0603"

    def _ensure_passive_footprint(self, pkg_norm: str, footprint_uuid: str | None = None) -> tuple[str, dict[str, tuple[str, float, dict[str, Any]]]]:
        dims_map = {
            "0402": (17.717, 19.685, 21.26, 39.37, 19.685),
            "0603": (31.496, 31.496, 35.433, 62.992, 31.496),
            "0805": (39.37, 39.37, 49.213, 78.74, 49.213),
            "1206": (62.992, 43.307, 62.992, 125.984, 62.992),
        }
        pad_cx, pad_w, pad_h, body_w, body_h = dims_map.get(pkg_norm, dims_map["0603"])

        if footprint_uuid and footprint_uuid in self.doc.footprint_uuids and footprint_uuid in self.doc.footprint_pad_eids:
            eids = self.doc.footprint_pad_eids[footprint_uuid]
            e1 = eids.get("1", "e1")
            e2 = eids.get("2", "e2")
            return footprint_uuid, {
                "1": (e1, -pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
                "2": (e2, pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
            }

        if footprint_uuid is None and pkg_norm in self._std_fp_uuids:
            fp_uuid = self._std_fp_uuids[pkg_norm]
            return fp_uuid, {
                "1": ("e1", -pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
                "2": ("e2", pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
            }

        fp_uuid = footprint_uuid or self._new_id()
        if ("FOOTPRINT", fp_uuid) not in self._added_lib_uuids and fp_uuid not in self.doc.footprint_uuids:
            fp_title = f"SMD_{pkg_norm}"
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
            self.doc.footprint_uuids.add(fp_uuid)
            self.doc.footprint_pad_eids[fp_uuid] = {"1": "e1", "2": "e2"}
            self.doc.footprint_pad_bboxes[fp_uuid] = (-pad_cx, 0.0, pad_cx, 0.0)
            self.doc.footprint_body_bboxes[fp_uuid] = (-hx, -hy, hx, hy)
            self.doc.footprint_shape_bboxes[fp_uuid] = (-hx, -hy, hx, hy)
            if footprint_uuid is None:
                self._std_fp_uuids[pkg_norm] = fp_uuid

        return fp_uuid, {
            "1": ("e1", -pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
            "2": ("e2", pad_cx, {"padType": "RECT", "width": pad_w, "height": pad_h, "radius": 0}),
        }

    def _board_outline_polygon(self) -> Any:
        from shapely.geometry import LineString, Polygon, box
        from shapely.ops import polygonize, unary_union

        if not self.doc.board_outline:
            return None
        segs = [LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]) for ln in self.doc.board_outline]
        polys = list(polygonize(segs))
        if polys:
            u = unary_union(polys)
            if not u.is_empty:
                return u
        xs = [ln.start_x for ln in self.doc.board_outline] + [ln.end_x for ln in self.doc.board_outline]
        ys = [ln.start_y for ln in self.doc.board_outline] + [ln.end_y for ln in self.doc.board_outline]
        if xs and ys and (max(xs) > min(xs)) and (max(ys) > min(ys)):
            return box(min(xs), min(ys), max(xs), max(ys))
        return None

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
    ) -> dict[str, Any]:
        """Append FOOTPRINT (if needed) + COMPONENT + PAD_NET (pins 1/2) on PCB."""
        pkg_norm = self._normalize_smd_package(package)
        fp_uuid, pad_specs = self._ensure_passive_footprint(pkg_norm, footprint_uuid=footprint_uuid)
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

        comp_attrs: dict[str, Any] = {
            "Designator": designator,
            "Value": value,
            "Unique ID": uid_val,
            "Footprint": fp_uuid,
            "Device": dev_uuid,
            "DeviceName": json.dumps({"name": mpn or value or designator, "source": "", "uuid": dev_uuid}, separators=(",", ":"), ensure_ascii=False),
            "Supplier Footprint": pkg_norm,
        }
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
        for idx_a, (akey, aval, vis, ax, ay) in enumerate(
            [
                ("Footprint", fp_uuid, False, None, None),
                ("Designator", designator, True, round(px - 20.0, 4), round(py + 28.0, 4)),
                ("Device", dev_uuid, False, None, None),
                ("Value", value, False, None, None),
            ],
            start=1,
        ):
            self._pending_lines.append(
                self._format_record(
                    "ATTR",
                    self._new_id(),
                    self._alloc_ticket(),
                    {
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
                        "angle": float(angle),
                        "reverse": False,
                        "expansion": 0,
                        "mirror": False,
                        "locked": False,
                        "zIndex": idx_a,
                        "specialColor": None,
                    },
                )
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

        return {
            "component_id": comp_id,
            "designator": designator,
            "unique_id": uid_val,
            "footprint_uuid": fp_uuid,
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
                ("1", -78.0, 0.0, 60.0, 82.0, 0.0),
                ("2", 78.0, 0.0, 60.0, 82.0, 0.0),
            ], (200.0, 110.0))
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
        self._pending_lib_blocks.append(("FOOTPRINT", fp_uuid, blk))
        self._added_lib_uuids.add(("FOOTPRINT", fp_uuid))
        self.doc.footprint_uuids.add(fp_uuid)
        self.doc.footprint_pad_eids[fp_uuid] = {pnum: peid for peid, pnum, *_ in pad_meta}
        self.doc.footprint_body_bboxes[fp_uuid] = (-hx, -hy, hx, hy)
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
                ("Designator", designator, round(px - 35.0, 2), round(py + hy + 18.0, 2), True),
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
            "footprint_uuid": fp_uuid, "device_uuid": dev_uuid, "x": px, "y": py, "pad_ids": pad_ids,
        }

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
            inset_board = board_poly.buffer(-max(outline_inset_mil, 0.0)) if outline_inset_mil > 0 else board_poly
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
                        new_sch_lines = sp.apply_to_lines(sch_raw)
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
                        sf.write("\n".join(new_sch_lines) + "\n")

        with target_epcb2.open("w", encoding="utf-8", newline="\n") as f:
            f.write("\n".join(patched_lines) + "\n")
        return target_epcb2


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
