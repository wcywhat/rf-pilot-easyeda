"""EasyEDA Pro V3 (.epcb2) eventual-consistency log parser and safe append-only patcher.

Verified against official easyeda/easyeda-eprj3-format example PCB1.epcb2:
- Files can contain multiple DOCHEAD blocks (SYMBOL, FOOTPRINT, DEVICE, PCB).
- Each line is `outer_json||inner_json|` where inner_json may be empty (`|||`) for deletions.
- Eventual consistency keeps the highest `ticket` for each `(type, id)` within a document.
- PCB coordinates and widths are in 1 mil (0.0254 mm).
"""

from __future__ import annotations

import json
import math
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
class TeardropPrimitive:
    id: str
    ticket: int
    layer_id: int
    net_name: str
    path: list[Any]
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
    teardrops: dict[str, TeardropPrimitive] = field(default_factory=dict)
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
    board_uuid: str = ""
    board_title: str = ""
    pcb_title: str = ""
    paired_sch_page_uuids: list[str] = field(default_factory=list)
    available_boards: list[dict[str, Any]] = field(default_factory=list)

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


def parse_epcb2(
    epcb2_path: str | Path,
    *,
    board_uuid: str | None = None,
    board_name: str | None = None,
) -> PcbDocument:
    """Parse an EasyEDA V3 .epcb2 / .epru / .epro2 file (plus companion .elib2/.esch2 files) into PcbDocument.

    For multi-board `.epro2`/`.epru` archives containing multiple `PCB` blocks, isolates a single
    target board (`board_uuid`/`board_name`, or the primary populated board by default) instead of
    merging unrelated boards into one `PcbDocument`.
    """
    from .multiboard import inspect_project_boards, select_target_board

    path = Path(epcb2_path)
    raw_lines = _read_pcb_source_lines(path)
    companion_lines = _discover_companion_lines(path)
    detected_boards = inspect_project_boards(raw_lines)
    target_board = (
        select_target_board(detected_boards, board_uuid=board_uuid, board_name=board_name)
        if (len(detected_boards) > 1 or board_uuid or board_name)
        else (detected_boards[0] if detected_boards else None)
    )
    target_pcb_uuid = target_board.pcb_uuid if (target_board is not None and (len(detected_boards) > 1 or board_uuid or board_name)) else ""
    allowed_sch_page_uuids: set[str] | None = (
        set(target_board.sch_page_uuids)
        if (target_board is not None and len(detected_boards) > 1 and target_board.sch_page_uuids)
        else None
    )

    footprint_pad_records: dict[str, dict[str, RawRecord]] = {}
    footprint_slot_records: dict[str, dict[str, RawRecord]] = {}
    footprint_body_pts: dict[str, list[tuple[float, float]]] = {}
    footprint_shape_pts: dict[str, list[tuple[float, float]]] = {}
    footprint_canvas_origin: dict[str, tuple[int, float, float]] = {}  # fp_uuid -> (ticket, originX, originY)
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

        if doc_type == "FOOTPRINT" and rec_type == "CANVAS" and isinstance(inner, dict):
            ticket = int(outer.get("ticket", 0))
            ox = float(inner.get("originX") or 0.0)
            oy = float(inner.get("originY") or 0.0)
            prev_co = footprint_canvas_origin.get(doc_uuid)
            if prev_co is None or ticket >= prev_co[0]:
                footprint_canvas_origin[doc_uuid] = (ticket, ox, oy)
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
            if allowed_sch_page_uuids is not None and doc_uuid not in allowed_sch_page_uuids:
                return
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
                    if not target_pcb_uuid or current_doc_uuid == target_pcb_uuid:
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
        board_uuid=target_board.board_uuid if target_board else "",
        board_title=target_board.board_title if target_board else "",
        pcb_title=target_board.pcb_title if target_board else "",
        paired_sch_page_uuids=list(target_board.sch_page_uuids) if target_board else [],
        available_boards=[b.to_dict() for b in detected_boards] if len(detected_boards) > 1 else [],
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

        elif t == "TEARDROP":
            td = TeardropPrimitive(
                id=rec.rec_id,
                ticket=rec.ticket,
                layer_id=int(d.get("layerId", 1)),
                net_name=str(d.get("netName") or d.get("net") or ""),
                path=list(d.get("path") or []),
                raw=d,
            )
            doc.teardrops[td.id] = td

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
                val = d.get("value")
                sv = str(val or "").strip()
                prev = comp_child_attrs.get(parent_id, {}).get(key_name)
                prev_s = str(prev or "").strip()
                if prev_s and not prev_s.startswith("={"):
                    if not sv or sv.startswith("={"):
                        continue
                    if key_name == "Designator" and "?" not in prev_s and "?" in sv:
                        continue
                comp_child_attrs.setdefault(parent_id, {})[key_name] = val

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

    # Drop orphan PAD_NET records belonging to deleted components not present in live COMPONENTs
    if doc.component_pin_nets:
        doc.component_pin_nets = {
            cid: pmap for cid, pmap in doc.component_pin_nets.items() if cid in doc.components
        }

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
            if cdes and not cdes.startswith("={") and "?" not in cdes and (
                not comp.designator or comp.designator.startswith("={") or "?" in comp.designator
            ):
                comp.designator = cdes
            elif cdes and not cdes.startswith("={") and (not comp.designator or comp.designator.startswith("={")):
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
            sdes = str(sch_grp.get("Designator") or "").strip()
            if sdes and not sdes.startswith("={") and "?" not in sdes and (
                not comp.designator or comp.designator.startswith("={") or "?" in comp.designator
            ):
                comp.designator = sdes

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
        _, fp_ox, fp_oy = footprint_canvas_origin.get(fp_uuid, (0, 0.0, 0.0))
        pxs, pys = [], []
        eid_map: dict[str, str] = {}
        for pr in pad_map.values():
            if pr.data:
                pxs.append(float(pr.data.get("centerX", 0.0)) - fp_ox)
                pys.append(float(pr.data.get("centerY", 0.0)) - fp_oy)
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
                _, fp_ox, fp_oy = footprint_canvas_origin.get(fp_uuid, (0, 0.0, 0.0))
                bxs = [p[0] - fp_ox for p in bpts]
                bys = [p[1] - fp_oy for p in bpts]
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
        _, fp_ox, fp_oy = footprint_canvas_origin.get(fp_uuid, (0, 0.0, 0.0))
        for pad_rec in footprint_pad_records[fp_uuid].values():
            pd = pad_rec.data
            if pd is None:
                continue
            lx = float(pd.get("centerX", 0.0)) - fp_ox
            ly = float(pd.get("centerY", 0.0)) - fp_oy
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
            wpath = _transform_v3_path(
                sd.get("path") or [],
                comp.x,
                comp.y,
                comp.angle,
                on_bottom,
                origin_x=fp_ox,
                origin_y=fp_oy,
            )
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
    *,
    origin_x: float = 0.0,
    origin_y: float = 0.0,
) -> list[Any]:
    """Transform an EasyEDA V3 path (`CIRCLE`, `R`, or coordinate stream) by `(tx, ty, angle_deg)`."""
    if not path:
        return []
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)

    def _xform_pt(lx: float, ly: float) -> tuple[float, float]:
        lx = lx - origin_x
        ly = ly - origin_y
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

