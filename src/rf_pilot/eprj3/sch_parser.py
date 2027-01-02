"""EasyEDA Pro V3 (.esch2 / .epru SCH_PAGE) eventual-consistency parser and primitive-level patcher.

Grounded in real EasyEDA Pro v2.3 / v4.1.128 `.esch2` and `.epru` projects:
- Each line is `outer_json||inner_json|` where inner_json may be empty (`|||`) for deletions.
- Eventual consistency keeps the highest `ticket` for each `(type, id)` within a document.
- Schematic coordinates are in 0.01 inch (10 mil) units.
- SYMBOL PIN world transform order (verified empirically across EasyEDA Pro V3 projects):
  standard EasyEDA Pro V3 SCH_PAGE uses Y-down coordinates (`yAxisDirection` omitted), so visual CCW `rotation`
  is `-rotation` (CW) in `(x, y)` coordinates -> horizontal mirror (`x -> -x` if `isMirror`) -> translate by `(comp.x, comp.y)`.
  When `yAxisDirection == "up"` (Y-up Cartesian mode), visual CCW `rotation` is `+rotation` -> mirror -> translate.
- Multi-unit symbols (e.g. dual op-amps `TL972IDR.1` / `TL972IDR.2`) tag each `PIN` with `partId`, which must be
  filtered against `COMPONENT.partId` so sibling units' pins are never superimposed.
- Schematic wires are `WIRE` + child `LINE`s with `lineGroup == wire.id` + `ATTR(parentId=wire.id, key="NET")`.
  Wires attached to a Power/Ground/NetFlag `COMPONENT` often carry `ATTR(NET)=""`, inheriting the net from the NetFlag's
  `Global Net Name` / `Name` attribute.
"""

from __future__ import annotations

import json
import math
import re
import time
import uuid
import zipfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

from .geometry import is_ground_net_name
from .parser import RawRecord, parse_epcb2_line


@dataclass
class SchSymbolPin:
    pin_id: str
    x: float
    y: float
    length: float
    rotation: float
    pin_number: str
    pin_name: str
    pin_type: str = "Undefined"
    raw: dict[str, Any] = field(default_factory=dict)
    part_id: str = ""


@dataclass
class SchComponent:
    id: str
    ticket: int
    part_id: str
    x: float
    y: float
    rotation: float = 0.0
    is_mirror: bool = False
    attrs: dict[str, Any] = field(default_factory=dict)
    # key -> (attr_id, value, inner_dict)
    child_attrs: dict[str, tuple[str, Any, dict[str, Any]]] = field(default_factory=dict)
    # pin_eid -> {key -> (attr_id, value, inner_dict)}
    pin_attrs: dict[str, dict[str, tuple[str, Any, dict[str, Any]]]] = field(default_factory=dict)
    designator: str = ""
    name: str = ""
    value: str = ""
    unique_id: str = ""
    symbol_uuid: str = ""
    device_uuid: str = ""
    is_net_flag: bool = False
    is_drawing_frame: bool = False
    global_net_name: str = ""
    page_uuid: str = ""
    raw: dict[str, Any] = field(default_factory=dict)
    y_axis_up: bool = False


@dataclass
class SchWireSegment:
    id: str
    ticket: int
    line_group: str
    start_x: float
    start_y: float
    end_x: float
    end_y: float
    page_uuid: str = ""
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class SchWireGroup:
    id: str
    ticket: int
    net_name: str = ""
    net_attr_id: str = ""
    net_attr_raw: dict[str, Any] = field(default_factory=dict)
    segments: list[SchWireSegment] = field(default_factory=list)
    resolved_net: str = ""
    page_uuid: str = ""
    raw: dict[str, Any] = field(default_factory=dict)


@dataclass
class SchPageInfo:
    doc_uuid: str
    client: str
    title: str
    max_ticket: int
    block_start_line: int
    block_end_line: int
    compacted_records: dict[tuple[str, str], RawRecord] = field(default_factory=dict)


def get_symbol_pin_part_id(pin: SchSymbolPin) -> str:
    """Return normalized EasyEDA multi-unit `partId` for a symbol pin."""
    return (pin.part_id or str(pin.raw.get("partId") or "")).strip()


def filter_symbol_pins_for_component(
    sym_pins: dict[str, SchSymbolPin],
    comp: SchComponent,
) -> dict[str, SchSymbolPin]:
    """Filter symbol pins to the unit matching `comp.part_id` on multi-unit EasyEDA symbols.

    When both `comp.part_id` and at least one pin's `part_id` are non-empty and match,
    returns only pins belonging to `comp.part_id` (preventing multi-unit pin superimposition
    on dual/quad op-amps or multi-part MCUs). Falls back to all `sym_pins` otherwise.
    """
    if not sym_pins:
        return {}
    comp_pid = (comp.part_id or "").strip()
    if not comp_pid:
        return sym_pins
    pin_pids = {pid: get_symbol_pin_part_id(pin) for pid, pin in sym_pins.items()}
    if not any(pin_pids.values()):
        return sym_pins
    exact = {pid: pin for pid, pin in sym_pins.items() if pin_pids[pid] == comp_pid}
    if exact:
        return exact
    comp_pid_u = comp_pid.upper()
    ci = {pid: pin for pid, pin in sym_pins.items() if pin_pids[pid].upper() == comp_pid_u}
    if ci:
        return ci
    return sym_pins


def transform_symbol_pin(
    pin: SchSymbolPin,
    comp_x: float,
    comp_y: float,
    rotation: float = 0.0,
    is_mirror: bool = False,
    y_axis_up: bool = False,
) -> tuple[float, float]:
    """Compute world schematic pin tip coordinates: rotate (-rot CW in Y-down, +rot in Y-up) -> mirror X -> translate."""
    rad = math.radians(rotation if y_axis_up else -rotation)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    rx = pin.x * cos_a - pin.y * sin_a
    ry = pin.x * sin_a + pin.y * cos_a
    if is_mirror:
        rx = -rx
    return (round(comp_x + rx, 4), round(comp_y + ry, 4))


def transform_pin_outward_dir(
    pin: SchSymbolPin,
    rotation: float = 0.0,
    is_mirror: bool = False,
    y_axis_up: bool = False,
) -> tuple[float, float]:
    """Return unit vector pointing outward from a pin tip away from the symbol body."""
    # In EasyEDA SYMBOL, pin.rotation is the direction from tip INTO the symbol body.
    # Outward direction is opposite (pin.rotation + 180 deg) in the same Y-axis convention.
    pin_y_up = y_axis_up or (str(pin.raw.get("yAxisDirection") or "").strip().lower() == "up")
    out_angle = (pin.rotation + 180.0) if pin_y_up else -(pin.rotation + 180.0)
    out_rad = math.radians(out_angle)
    dx_local = math.cos(out_rad)
    dy_local = math.sin(out_rad)
    rad = math.radians(rotation if y_axis_up else -rotation)
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    rx = dx_local * cos_a - dy_local * sin_a
    ry = dx_local * sin_a + dy_local * cos_a
    if is_mirror:
        rx = -rx
    norm = math.hypot(rx, ry)
    if norm < 1e-9:
        return (1.0, 0.0)
    return (round(rx / norm, 6), round(ry / norm, 6))


def _point_on_segment(
    px: float,
    py: float,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    tol: float = 0.5,
) -> bool:
    """Return True if point (px, py) lies on finite segment (x1, y1)-(x2, y2) within tol."""
    if min(x1, x2) - tol > px or max(x1, x2) + tol < px:
        return False
    if min(y1, y2) - tol > py or max(y1, y2) + tol < py:
        return False
    dx = x2 - x1
    dy = y2 - y1
    seg_len_sq = dx * dx + dy * dy
    if seg_len_sq < 1e-9:
        return math.hypot(px - x1, py - y1) <= tol
    t = ((px - x1) * dx + (py - y1) * dy) / seg_len_sq
    if t < -1e-6 or t > 1.0 + 1e-6:
        return False
    t_clamped = max(0.0, min(1.0, t))
    proj_x = x1 + t_clamped * dx
    proj_y = y1 + t_clamped * dy
    return math.hypot(px - proj_x, py - proj_y) <= tol


@dataclass
class SchematicDocument:
    source_path: Path
    doc_uuid: str
    client: str
    max_ticket: int
    sch_block_start_line: int
    sch_block_end_line: int
    pages: dict[str, SchPageInfo] = field(default_factory=dict)
    components: dict[str, SchComponent] = field(default_factory=dict)
    wires: dict[str, SchWireGroup] = field(default_factory=dict)
    # symbol_uuid -> pin_id -> SchSymbolPin
    symbol_pins: dict[str, dict[str, SchSymbolPin]] = field(default_factory=dict)
    symbol_meta: dict[str, dict[str, Any]] = field(default_factory=dict)
    symbol_body_bboxes: dict[str, tuple[float, float, float, float]] = field(default_factory=dict)
    symbol_records: dict[str, dict[tuple[str, str], RawRecord]] = field(default_factory=dict)
    device_meta: dict[str, dict[str, Any]] = field(default_factory=dict)
    footprint_uuids: set[str] = field(default_factory=set)
    companion_footprint_blocks: dict[str, list[str]] = field(default_factory=dict)
    compacted_records: dict[tuple[str, str], RawRecord] = field(default_factory=dict)
    sheet_bounds: tuple[float, float, float, float] | None = None
    title_block_boxes: list[tuple[float, float, float, float]] = field(default_factory=list)

    def get_component(self, comp_id_or_des: str) -> SchComponent | None:
        if comp_id_or_des in self.components:
            return self.components[comp_id_or_des]
        target_u = comp_id_or_des.strip().upper()
        for comp in self.components.values():
            if comp.designator and comp.designator.strip().upper() == target_u:
                return comp
        return None

    def get_components_by_id_or_des(self, comp_id_or_des: str) -> list[SchComponent]:
        """Return exact component by ID, or all schematic units sharing a designator."""
        if comp_id_or_des in self.components:
            return [self.components[comp_id_or_des]]
        target_u = comp_id_or_des.strip().upper()
        return [
            comp
            for comp in self.components.values()
            if comp.designator and comp.designator.strip().upper() == target_u
        ]

    def get_symbol_pins_for_component(self, comp: SchComponent) -> dict[str, SchSymbolPin]:
        """Return symbol pins filtered by `comp.part_id` for multi-unit EasyEDA symbols."""
        return filter_symbol_pins_for_component(self.symbol_pins.get(comp.symbol_uuid, {}), comp)

    def get_component_pin_tips(self, comp_id_or_des: str) -> dict[str, tuple[float, float]]:
        comps = self.get_components_by_id_or_des(comp_id_or_des)
        if not comps:
            return {}
        tips: dict[str, tuple[float, float]] = {}
        for comp in comps:
            sym_pins = self.get_symbol_pins_for_component(comp)
            for pin in sym_pins.values():
                pnum = pin.pin_number or pin.pin_id
                tips[pnum] = transform_symbol_pin(
                    pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                )
        return tips

    def get_component_pin_info(
        self, comp_id_or_des: str, pin_number: str
    ) -> tuple[SchSymbolPin | None, tuple[float, float] | None]:
        comps = self.get_components_by_id_or_des(comp_id_or_des)
        if not comps:
            return None, None
        want = str(pin_number).strip()
        want_u = want.upper()
        for comp in comps:
            sym_pins = self.get_symbol_pins_for_component(comp)
            for pin in sym_pins.values():
                if pin.pin_number.strip() == want or pin.pin_id == want:
                    return pin, transform_symbol_pin(
                        pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                    )
        for comp in comps:
            sym_pins = self.get_symbol_pins_for_component(comp)
            for pin in sym_pins.values():
                if pin.pin_name.strip().upper() == want_u:
                    return pin, transform_symbol_pin(
                        pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                    )
        return None, None

    def resolve_net_at_point(self, x: float, y: float, page_uuid: str | None = None, tol: float = 0.5) -> str:
        """Resolve schematic net name touching point (x, y) via WIRE/LINE or NetFlag."""
        for wire in self.wires.values():
            if page_uuid and wire.page_uuid and wire.page_uuid != page_uuid:
                continue
            for seg in wire.segments:
                if _point_on_segment(x, y, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol):
                    net = wire.resolved_net or wire.net_name
                    if net:
                        return net
        for comp in self.components.values():
            if not comp.is_net_flag:
                continue
            if page_uuid and comp.page_uuid and comp.page_uuid != page_uuid:
                continue
            nf_pts = list(self.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)]
            for nx, ny in nf_pts:
                if math.hypot(x - nx, y - ny) <= tol:
                    if comp.global_net_name:
                        return comp.global_net_name
        return ""

    def get_component_pin_nets(self, comp_id_or_des: str) -> dict[str, str]:
        """Resolve net name for every pin of a component (override ATTR -> WIRE -> NetFlag)."""
        comps = self.get_components_by_id_or_des(comp_id_or_des)
        if not comps:
            return {}
        result: dict[str, str] = {}
        for comp in comps:
            sym_pins = self.get_symbol_pins_for_component(comp)
            for pin in sym_pins.values():
                pnum = pin.pin_number or pin.pin_id
                # 1) Explicit pin NET attribute override
                p_override = comp.pin_attrs.get(pin.pin_id, {}).get("NET")
                if p_override and p_override[1] is not None and str(p_override[1]).strip():
                    result[pnum] = str(p_override[1]).strip()
                    continue
                # 2) Connected wire or NetFlag at world pin tip
                px, py = transform_symbol_pin(
                    pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                )
                net = self.resolve_net_at_point(px, py, page_uuid=comp.page_uuid)
                result[pnum] = net
        return result

    def all_designators(self) -> set[str]:
        return {
            c.designator.strip()
            for c in self.components.values()
            if c.designator and c.designator.strip() and "?" not in c.designator
        }

    def all_unique_ids(self) -> set[str]:
        return {c.unique_id.strip() for c in self.components.values() if c.unique_id and c.unique_id.strip()}


def find_esch2_files(project_path: str | Path) -> list[Path]:
    """Locate .esch2, .epru, or .epro2 files from either a .eprj3 directory or a direct file path."""
    p = Path(project_path)
    if p.is_file() and p.suffix.lower() in (".esch2", ".epru", ".epro2"):
        return [p]
    if p.is_dir():
        sch_dir = p / "sch"
        if sch_dir.is_dir():
            files = sorted(sch_dir.rglob("*.esch2"))
            if files:
                return files
        esch2s = sorted(p.rglob("*.esch2"))
        if esch2s:
            return esch2s
        eprus = sorted(p.rglob("*.epru"))
        if eprus:
            return eprus
        epro2s = sorted(p.rglob("*.epro2"))
        if epro2s:
            return epro2s
    raise FileNotFoundError(f"Could not locate .esch2/.epru/.epro2 under: {p}")


def _read_sch_source_lines(path: Path) -> list[str]:
    """Read V3 log lines from .esch2, .epru, or zipped .epro2 archive."""
    if path.suffix.lower() == ".epro2" or zipfile.is_zipfile(path):
        with zipfile.ZipFile(path, "r") as zf:
            names = zf.namelist()
            target = next(
                (n for n in names if n.lower().endswith(".epru")),
                next((n for n in names if n.lower().endswith(".esch2")), None),
            )
            if not target:
                raise ValueError(f"Archive {path} does not contain any .epru or .esch2 entry")
            return zf.read(target).decode("utf-8", errors="replace").splitlines()
    return path.read_text(encoding="utf-8", errors="replace").splitlines()


def _discover_sch_companion_lines(path: Path) -> list[str]:
    """Load external .elib2/.esym2/.edev2/.efoo2/.epcb2 lines from a multi-file .eprj3 project."""
    extra_lines: list[str] = []
    if path.suffix.lower() == ".epro2" or (path.is_file() and zipfile.is_zipfile(path)):
        with zipfile.ZipFile(path, "r") as zf:
            for name in sorted(zf.namelist()):
                low = name.lower()
                if low.endswith((".elib2", ".esym2", ".edev2", ".efoo2", ".epcb2", ".esch2")):
                    extra_lines.extend(zf.read(name).decode("utf-8", errors="replace").splitlines())
        return extra_lines

    if not path.is_file():
        return extra_lines

    parent = path.parent
    proj_root: Path | None = None
    for anc in (parent, parent.parent, parent.parent.parent):
        if not anc or not anc.is_dir():
            continue
        if (
            any(anc.glob("*.eprj3"))
            or (anc / "library").is_dir()
            or (anc / "pcb").is_dir()
            or any(anc.glob("*.elib2"))
        ):
            proj_root = anc
            break

    if proj_root is None:
        return extra_lines

    companion_exts = (".elib2", ".esym2", ".edev2", ".efoo2", ".epcb2")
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


def _extract_device_uuid_from_raw(attrs: dict[str, Any]) -> str:
    dev_uuid = str(attrs.get("Device") or "").strip()
    if dev_uuid:
        return dev_uuid
    dev_raw = attrs.get("DeviceName")
    if isinstance(dev_raw, str) and dev_raw.strip().startswith("{"):
        try:
            return str(json.loads(dev_raw).get("uuid") or "").strip()
        except json.JSONDecodeError:
            pass
    return ""


def _extract_device_title_from_raw(attrs: dict[str, Any]) -> str:
    dev_raw = attrs.get("DeviceName")
    if isinstance(dev_raw, str):
        s = dev_raw.strip()
        if s.startswith("{"):
            try:
                return str(json.loads(s).get("name") or "").strip()
            except json.JSONDecodeError:
                return ""
        return s
    return ""


def _is_net_flag_component(
    comp_attrs: dict[str, Any],
    sym_meta: dict[str, Any],
    dev_meta: dict[str, Any],
) -> bool:
    if comp_attrs.get("@Project Name") is not None or str(comp_attrs.get("Size") or "") in ("A4", "A3", "A2", "A1"):
        return False
    dev_title = _extract_device_title_from_raw(comp_attrs)
    if dev_title.startswith("Drawing-Symbol"):
        return False
    if "Global Net Name" in comp_attrs and str(comp_attrs.get("Global Net Name") or "").strip():
        return True
    if sym_meta.get("docType") == 18:
        return True
    dev_tags = [str(t) for t in (dev_meta.get("tags") or [])]
    if any(t in ("网络标识", "NetFlag", "NetPort") for t in dev_tags):
        return True
    dev_attrs = dev_meta.get("attributes") if isinstance(dev_meta.get("attributes"), dict) else {}
    if "Global Net Name" in dev_attrs and str(dev_attrs.get("Global Net Name") or "").strip():
        return True
    if not str(comp_attrs.get("Designator") or "").strip():
        if any(dev_title.startswith(p) for p in ("Power-", "Ground-", "NetPort", "NetFlag")):
            return True
    return False


def parse_esch2(esch2_path: str | Path, *, allowed_page_uuids: set[str] | None = None) -> SchematicDocument:
    """Parse an EasyEDA V3 .esch2, .epru (embedded SCH_PAGE), .epro2, or .eprj3 directory."""
    in_path = Path(esch2_path)
    path = find_esch2_files(in_path)[0] if in_path.is_dir() else in_path
    raw_lines = _read_sch_source_lines(path)
    companion_lines = _discover_sch_companion_lines(path)

    # Compacted SYMBOL / DEVICE / FOOTPRINT metadata across companion + primary file
    symbol_records: dict[str, dict[tuple[str, str], RawRecord]] = {}
    symbol_meta: dict[str, dict[str, Any]] = {}
    device_meta: dict[str, dict[str, Any]] = {}
    footprint_uuids: set[str] = set()
    companion_footprint_blocks: dict[str, list[str]] = {}

    def _ingest_lib_lines(lines_src: list[str], scan_sch: bool) -> list[tuple[int, int, str, str, dict[tuple[str, str], RawRecord], int]]:
        cur_type = ""
        cur_uuid = ""
        cur_client = ""
        sch_blocks: list[tuple[int, int, str, str, dict[tuple[str, str], RawRecord], int]] = []
        in_sch = False
        sch_start = 0
        sch_records: dict[tuple[str, str], RawRecord] = {}
        sch_max_ticket = 0
        cur_fp_lines: list[str] | None = None
        cur_fp_uuid = ""

        for idx, raw_line in enumerate(lines_src):
            parsed = parse_epcb2_line(raw_line)
            if parsed is None:
                continue
            outer, inner = parsed
            rtype = str(outer.get("type", ""))
            if rtype == "DOCHEAD":
                if cur_fp_lines is not None and cur_fp_uuid and cur_fp_uuid not in companion_footprint_blocks:
                    companion_footprint_blocks[cur_fp_uuid] = cur_fp_lines
                cur_fp_lines = None
                cur_fp_uuid = ""
                if in_sch:
                    sch_blocks.append((sch_start, idx, cur_uuid, cur_client, sch_records, sch_max_ticket))
                    in_sch = False
                if isinstance(inner, dict):
                    cur_type = str(inner.get("docType", ""))
                    cur_uuid = str(inner.get("uuid", ""))
                    cur_client = str(inner.get("client", ""))
                    if scan_sch and cur_type == "FOOTPRINT" and cur_uuid:
                        footprint_uuids.add(cur_uuid)
                    elif (not scan_sch) and cur_type == "FOOTPRINT" and cur_uuid and cur_uuid not in companion_footprint_blocks:
                        cur_fp_uuid = cur_uuid
                        cur_fp_lines = [raw_line]
                    if scan_sch and cur_type in ("SCH_PAGE", "SCHEMATIC") and (allowed_page_uuids is None or cur_uuid in allowed_page_uuids):
                        in_sch = True
                        sch_start = idx
                        sch_records = {}
                        sch_max_ticket = 0
                continue
            if cur_fp_lines is not None:
                cur_fp_lines.append(raw_line)

            ticket = int(outer.get("ticket", 0) or 0)
            rec_id = str(outer.get("id", rtype))

            if in_sch:
                if ticket > sch_max_ticket:
                    sch_max_ticket = ticket
                key = (rtype, rec_id)
                cand = RawRecord(cur_type, cur_uuid, cur_client, rtype, rec_id, ticket, inner, idx)
                prev = sch_records.get(key)
                if prev is None or cand.ticket > prev.ticket or (
                    cand.ticket == prev.ticket and cand.client <= prev.client
                ):
                    sch_records[key] = cand
                continue

            if cur_type == "SYMBOL" and cur_uuid:
                if rtype == "META" and isinstance(inner, dict):
                    symbol_meta[cur_uuid] = dict(inner)
                else:
                    bucket = symbol_records.setdefault(cur_uuid, {})
                    key = (rtype, rec_id)
                    cand = RawRecord(cur_type, cur_uuid, cur_client, rtype, rec_id, ticket, inner, idx)
                    prev = bucket.get(key)
                    if prev is None or cand.ticket >= prev.ticket:
                        bucket[key] = cand
            elif cur_type == "DEVICE" and cur_uuid and rtype == "META" and isinstance(inner, dict):
                device_meta[cur_uuid] = dict(inner)

        if cur_fp_lines is not None and cur_fp_uuid and cur_fp_uuid not in companion_footprint_blocks:
            companion_footprint_blocks[cur_fp_uuid] = cur_fp_lines
        if in_sch:
            sch_blocks.append((sch_start, len(lines_src), cur_uuid, cur_client, sch_records, sch_max_ticket))
        return sch_blocks

    _ingest_lib_lines(companion_lines, scan_sch=False)
    sch_blocks = _ingest_lib_lines(raw_lines, scan_sch=True)

    # Build symbol_pins and symbol_body_bboxes from compacted SYMBOL records
    from ..engine.sch_symbol_art import compute_symbol_body_bbox

    symbol_pins: dict[str, dict[str, SchSymbolPin]] = {}
    symbol_body_bboxes: dict[str, tuple[float, float, float, float]] = {}
    for sym_uuid, recs in symbol_records.items():
        live_sym = {k: v for k, v in recs.items() if v.data is not None}
        sbb = compute_symbol_body_bbox(live_sym)
        if sbb is not None:
            symbol_body_bboxes[sym_uuid] = sbb
        pin_attrs_by_eid: dict[str, dict[str, str]] = {}
        for rec in live_sym.values():
            if rec.rec_type == "ATTR" and rec.data:
                pid = str(rec.data.get("parentId") or "")
                kname = str(rec.data.get("key") or "")
                if pid and kname in ("Pin Number", "Pin Name", "Pin Type"):
                    pin_attrs_by_eid.setdefault(pid, {})[kname] = str(rec.data.get("value") or "")
        pins_map: dict[str, SchSymbolPin] = {}
        for rec in live_sym.values():
            if rec.rec_type == "PIN" and rec.data:
                pmeta = pin_attrs_by_eid.get(rec.rec_id, {})
                pnum = pmeta.get("Pin Number", "").strip() or rec.rec_id
                pname = pmeta.get("Pin Name", "").strip() or pnum
                ptype = pmeta.get("Pin Type", "Undefined").strip() or "Undefined"
                pins_map[rec.rec_id] = SchSymbolPin(
                    pin_id=rec.rec_id,
                    x=float(rec.data.get("x", 0.0) or 0.0),
                    y=float(rec.data.get("y", 0.0) or 0.0),
                    length=float(rec.data.get("length", 10.0) or 0.0),
                    rotation=float(rec.data.get("rotation", 0.0) or 0.0),
                    pin_number=pnum,
                    pin_name=pname,
                    pin_type=ptype,
                    raw=dict(rec.data),
                    part_id=str(rec.data.get("partId") or ""),
                )
        if pins_map:
            symbol_pins[sym_uuid] = pins_map

    if not sch_blocks:
        return SchematicDocument(
            source_path=path,
            doc_uuid="",
            client="",
            max_ticket=0,
            sch_block_start_line=len(raw_lines),
            sch_block_end_line=len(raw_lines),
            symbol_pins=symbol_pins,
            symbol_meta=symbol_meta,
            symbol_body_bboxes=symbol_body_bboxes,
            symbol_records=symbol_records,
            device_meta=device_meta,
            footprint_uuids=footprint_uuids,
            companion_footprint_blocks=companion_footprint_blocks,
        )

    first_start, first_end, first_uuid, first_client, _, first_max_t = sch_blocks[0]
    doc = SchematicDocument(
        source_path=path,
        doc_uuid=first_uuid,
        client=first_client,
        max_ticket=max(b[5] for b in sch_blocks),
        sch_block_start_line=first_start,
        sch_block_end_line=first_end,
        symbol_pins=symbol_pins,
        symbol_meta=symbol_meta,
        symbol_body_bboxes=symbol_body_bboxes,
        symbol_records=symbol_records,
        device_meta=device_meta,
        footprint_uuids=footprint_uuids,
        companion_footprint_blocks=companion_footprint_blocks,
    )

    for b_start, b_end, p_uuid, p_client, p_records, p_max_t in sch_blocks:
        live = {k: v for k, v in p_records.items() if v.data is not None}
        page_title = ""
        meta_rec = live.get(("META", "META"))
        if meta_rec and meta_rec.data:
            page_title = str(meta_rec.data.get("title") or "")
        doc.pages[p_uuid] = SchPageInfo(
            doc_uuid=p_uuid,
            client=p_client,
            title=page_title,
            max_ticket=p_max_t,
            block_start_line=b_start,
            block_end_line=b_end,
            compacted_records=live,
        )
        doc.compacted_records.update(live)

        # Pass 1: COMPONENT and WIRE
        canvas_rec = live.get(("CANVAS", "CANVAS"))
        page_canvas_y_up = bool(
            canvas_rec
            and canvas_rec.data
            and str(canvas_rec.data.get("yAxisDirection") or "").strip().lower() == "up"
        )
        page_comps: dict[str, SchComponent] = {}
        page_wires: dict[str, SchWireGroup] = {}
        pending_lines: list[RawRecord] = []
        pending_attrs: list[RawRecord] = []

        for rec in sorted(live.values(), key=lambda r: r.line_index):
            d = rec.data
            assert d is not None
            t = rec.rec_type
            if t == "COMPONENT":
                raw_attrs = dict(d.get("attrs") or {})
                comp_ydir = str(d.get("yAxisDirection") or "").strip().lower()
                comp_y_up = (comp_ydir == "up") or (not comp_ydir and page_canvas_y_up)
                comp = SchComponent(
                    id=rec.rec_id,
                    ticket=rec.ticket,
                    part_id=str(d.get("partId") or ""),
                    x=float(d.get("x", 0.0) or 0.0),
                    y=float(d.get("y", 0.0) or 0.0),
                    rotation=float(d.get("rotation", 0.0) or 0.0),
                    is_mirror=bool(d.get("isMirror", False)),
                    attrs=raw_attrs,
                    page_uuid=p_uuid,
                    raw=dict(d),
                    y_axis_up=comp_y_up,
                )
                page_comps[comp.id] = comp
            elif t == "WIRE":
                wg = SchWireGroup(
                    id=rec.rec_id,
                    ticket=rec.ticket,
                    page_uuid=p_uuid,
                    raw=dict(d),
                )
                page_wires[wg.id] = wg
            elif t == "LINE":
                pending_lines.append(rec)
            elif t == "ATTR":
                pending_attrs.append(rec)

        # Pass 2: Attach LINEs to WIRE groups
        for rec in pending_lines:
            d = rec.data
            assert d is not None
            lg = str(d.get("lineGroup") or "")
            if lg and lg in page_wires:
                seg = SchWireSegment(
                    id=rec.rec_id,
                    ticket=rec.ticket,
                    line_group=lg,
                    start_x=float(d.get("startX", 0.0) or 0.0),
                    start_y=float(d.get("startY", 0.0) or 0.0),
                    end_x=float(d.get("endX", 0.0) or 0.0),
                    end_y=float(d.get("endY", 0.0) or 0.0),
                    page_uuid=p_uuid,
                    raw=dict(d),
                )
                page_wires[lg].segments.append(seg)

        # Pass 3: Attach ATTRs to COMPONENTs, WIREs, or component pins
        comp_ids_sorted = sorted(page_comps.keys(), key=len, reverse=True)
        for rec in pending_attrs:
            d = rec.data
            assert d is not None
            pid = str(d.get("parentId") or "")
            kname = str(d.get("key") or "")
            val = d.get("value")
            if not pid or not kname:
                continue
            if pid in page_comps:
                comp = page_comps[pid]
                comp.child_attrs[kname] = (rec.rec_id, val, dict(d))
                if val is not None and str(val) != "":
                    comp.attrs[kname] = val
            elif pid in page_wires:
                wg = page_wires[pid]
                if kname == "NET":
                    wg.net_name = str(val or "").strip()
                    wg.net_attr_id = rec.rec_id
                    wg.net_attr_raw = dict(d)
            else:
                # Check pin child attribute: `comp_id-pin_eid` or `comp_idpin_eid`
                for cid in comp_ids_sorted:
                    if pid.startswith(cid) and len(pid) > len(cid):
                        rest = pid[len(cid) :]
                        pin_eid = rest[1:] if rest.startswith("-") else rest
                        if pin_eid:
                            page_comps[cid].pin_attrs.setdefault(pin_eid, {})[kname] = (
                                rec.rec_id,
                                val,
                                dict(d),
                            )
                        break

        # Finalize COMPONENT metadata
        for comp in page_comps.values():
            sym_uuid = str(comp.attrs.get("Symbol") or "").strip()
            dev_uuid = _extract_device_uuid_from_raw(comp.attrs)
            dmeta = device_meta.get(dev_uuid, {})
            if not sym_uuid and isinstance(dmeta.get("attributes"), dict):
                sym_uuid = str(dmeta["attributes"].get("Symbol") or "").strip()
            smeta = symbol_meta.get(sym_uuid, {})
            # Merge useful DEVICE defaults if component ATTR omits them
            if isinstance(dmeta.get("attributes"), dict):
                for dk, dv in dmeta["attributes"].items():
                    if dv is not None and str(dv).strip() != "" and not str(dv).startswith("={"):
                        cur = comp.attrs.get(dk)
                        if cur is None or str(cur).strip() == "":
                            comp.attrs[dk] = dv

            raw_des = str(comp.attrs.get("Designator") or "").strip()
            comp.designator = "" if raw_des.startswith("={") else raw_des
            comp.name = str(comp.attrs.get("Name") or "").strip()
            comp.value = str(comp.attrs.get("Value") or "").strip()
            comp.unique_id = str(comp.attrs.get("Unique ID") or "").strip()
            comp.symbol_uuid = sym_uuid
            comp.device_uuid = dev_uuid
            comp.is_drawing_frame = (
                "@Project Name" in comp.attrs
                or _extract_device_title_from_raw(comp.attrs).startswith("Drawing-Symbol")
                or str(dmeta.get("title") or "").startswith("Drawing-Symbol")
                or str(smeta.get("title") or "").startswith("Drawing-Symbol")
            )
            comp.is_net_flag = _is_net_flag_component(comp.attrs, smeta, dmeta)
            if comp.is_net_flag:
                comp.global_net_name = str(
                    comp.attrs.get("Global Net Name") or comp.attrs.get("Name") or ""
                ).strip()
            doc.components[comp.id] = comp

        # Resolve WIRE nets (direct ATTR(NET) + touching NetFlag + touching wire propagation)
        netflag_points: list[tuple[float, float, str]] = []
        for comp in page_comps.values():
            if not comp.is_net_flag or not comp.global_net_name:
                continue
            pts = list(doc.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)]
            for nx, ny in pts:
                netflag_points.append((nx, ny, comp.global_net_name))

        for wg in page_wires.values():
            if wg.net_name:
                wg.resolved_net = wg.net_name
            else:
                for seg in wg.segments:
                    for nx, ny, nf_net in netflag_points:
                        if _point_on_segment(nx, ny, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.5):
                            wg.resolved_net = nf_net
                            break
                    if wg.resolved_net:
                        break
            doc.wires[wg.id] = wg

        # Propagate resolved_net across touching wires on the same page
        wire_list = list(page_wires.values())
        changed = True
        while changed:
            changed = False
            for w_a in wire_list:
                if not w_a.resolved_net:
                    continue
                endpoints_a = [
                    pt
                    for seg in w_a.segments
                    for pt in ((seg.start_x, seg.start_y), (seg.end_x, seg.end_y))
                ]
                for w_b in wire_list:
                    if w_b.id == w_a.id or w_b.resolved_net:
                        continue
                    touches = False
                    for sb in w_b.segments:
                        for ax, ay in endpoints_a:
                            if _point_on_segment(ax, ay, sb.start_x, sb.start_y, sb.end_x, sb.end_y, tol=0.5):
                                touches = True
                                break
                        if touches:
                            break
                        for bx, by in ((sb.start_x, sb.start_y), (sb.end_x, sb.end_y)):
                            if any(
                                _point_on_segment(bx, by, sa.start_x, sa.start_y, sa.end_x, sa.end_y, tol=0.5)
                                for sa in w_a.segments
                            ):
                                touches = True
                                break
                        if touches:
                            break
                    if touches:
                        w_b.resolved_net = w_a.resolved_net
                        changed = True

    # Derive schematic sheet boundary & title-block exclusion boxes from drawing frame + components
    tb_boxes: list[tuple[float, float, float, float]] = []
    frame_rect_bounds: list[tuple[float, float, float, float]] = []
    explicit_wh_frames: list[tuple[float, float, float, float, float]] = []
    frame_page_sizes: list[str] = []
    for comp in doc.components.values():
        if not comp.is_drawing_frame:
            continue
        ps = str(comp.attrs.get("Page Size") or comp.attrs.get("Size") or "").strip().upper()
        if ps:
            frame_page_sizes.append(ps)
        cw_comp, blade_comp = 0.0, 10.0
        try:
            cw_comp = float(comp.attrs.get("Width") or 0.0)
            blade_comp = float(comp.attrs.get("Blade Width") or 10.0)
            ch = float(comp.attrs.get("Height") or 0.0)
            if cw_comp >= 400.0 and ch >= 300.0:
                explicit_wh_frames.append((comp.x, comp.y, cw_comp, ch, blade_comp))
        except (TypeError, ValueError):
            pass
        sym_rec_map = symbol_records.get(comp.symbol_uuid, {})
        sym_canvas = sym_rec_map.get(("CANVAS", "CANVAS"))
        sym_y_up = bool(sym_canvas and isinstance(sym_canvas.data, dict) and str(sym_canvas.data.get("yAxisDirection") or "").strip().lower() == "up")
        sym_frame_pts: list[tuple[float, float]] = []
        for rec in sym_rec_map.values():
            d = rec.data or {}
            if rec.rec_type == "TABLE":
                sx = comp.x + float(d.get("startX", 0.0) or 0.0)
                sy = comp.y + float(d.get("startY", 0.0) or 0.0)
                tw = sum(float(x or 0.0) for x in (d.get("colSizes") or []))
                th = sum(float(x or 0.0) for x in (d.get("rowSizes") or []))
                if tw > 10.0 and th > 10.0:
                    if cw_comp >= 400.0 and tw >= 200.0 and sx >= comp.x + 200.0:
                        right_inner = comp.x + cw_comp - blade_comp
                        if right_inner - (sx + tw) > 40.0:
                            sx = right_inner - tw
                    if not sym_y_up and sy <= 0.0:
                        tb_boxes.append((round(sx - 5.0, 2), round(sy - 5.0, 2), round(sx + tw + 5.0, 2), round(sy + th + 5.0, 2)))
                    else:
                        tb_boxes.append((round(sx - 5.0, 2), round(sy - th - 5.0, 2), round(sx + tw + 5.0, 2), round(sy + 5.0, 2)))
            elif rec.rec_type == "RECT":
                x1, y1 = comp.x + float(d.get("dotX1", 0.0) or 0.0), comp.y + float(d.get("dotY1", 0.0) or 0.0)
                x2, y2 = comp.x + float(d.get("dotX2", 0.0) or 0.0), comp.y + float(d.get("dotY2", 0.0) or 0.0)
                if abs(x2 - x1) >= 400.0 and abs(y2 - y1) >= 300.0:
                    frame_rect_bounds.append((min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2)))
            elif rec.rec_type == "LINE":
                sym_frame_pts.append((comp.x + float(d.get("startX", 0.0) or 0.0), comp.y + float(d.get("startY", 0.0) or 0.0)))
                sym_frame_pts.append((comp.x + float(d.get("endX", 0.0) or 0.0), comp.y + float(d.get("endY", 0.0) or 0.0)))
            elif rec.rec_type == "POLY":
                raw_p = d.get("path") or []
                flat_p = raw_p[0] if (raw_p and isinstance(raw_p[0], list)) else raw_p
                k = 0
                while k + 1 < len(flat_p):
                    if isinstance(flat_p[k], (int, float)) and isinstance(flat_p[k + 1], (int, float)):
                        sym_frame_pts.append((comp.x + float(flat_p[k]), comp.y + float(flat_p[k + 1])))
                        k += 2
                    else:
                        k += 1
        if sym_frame_pts and not frame_rect_bounds:
            fx0, fy0 = min(pt[0] for pt in sym_frame_pts), min(pt[1] for pt in sym_frame_pts)
            fx1, fy1 = max(pt[0] for pt in sym_frame_pts), max(pt[1] for pt in sym_frame_pts)
            if (fx1 - fx0) >= 400.0 and (fy1 - fy0) >= 300.0:
                frame_rect_bounds.append((fx0, fy0, fx1, fy1))

    _STD_SHEET_DIMS = {
        "A4": (1169.0, 826.0),
        "A3": (1654.0, 1169.0),
        "A2": (2339.0, 1654.0),
        "A1": (3311.0, 2339.0),
        "LETTER": (1100.0, 850.0),
    }
    elec_comps = [c for c in doc.components.values() if not c.is_drawing_frame]
    is_neg_y_sheet = (bool(tb_boxes) and max(b[3] for b in tb_boxes) <= 0.0) or (
        bool(elec_comps) and max(c.y for c in elec_comps) <= 0.0
    )
    if frame_rect_bounds:
        sx0 = min(b[0] for b in frame_rect_bounds) + 25.0
        sy0 = min(b[1] for b in frame_rect_bounds) + 25.0
        sx1 = max(b[2] for b in frame_rect_bounds) - 25.0
        sy1 = max(b[3] for b in frame_rect_bounds) - 25.0
    elif explicit_wh_frames:
        bx, by, cw, ch, blade = explicit_wh_frames[0]
        m_in = blade + 10.0
        if is_neg_y_sheet:
            sx0, sy0, sx1, sy1 = bx + m_in, by - ch + m_in, bx + cw - m_in, by - m_in
        else:
            sx0, sy0, sx1, sy1 = bx + m_in, by + m_in, bx + cw - m_in, by + ch - m_in
    else:
        sw, sh = _STD_SHEET_DIMS.get(frame_page_sizes[0], (1169.0, 826.0)) if frame_page_sizes else (1169.0, 826.0)
        if is_neg_y_sheet:
            max_tb_y = max((b[3] for b in tb_boxes), default=None)
            max_el_y = max((c.y + 40.0 for c in elec_comps), default=None)
            sy1_cand = max_tb_y if max_tb_y is not None else (max_el_y if max_el_y is not None else -185.0)
            if max_el_y is not None:
                sy1_cand = max(sy1_cand, max_el_y)
            sx0, sy0, sx1, sy1 = 35.0, sy1_cand - (sh - 50.0), sw - 29.0, sy1_cand
        else:
            sx0, sy0, sx1, sy1 = 35.0, 55.0, sw - 29.0, sh - 16.0

    # Expand only if original non-frame schematic components themselves extend beyond frame
    if elec_comps:
        min_cx = min(c.x for c in elec_comps) - 40.0
        min_cy = min(c.y for c in elec_comps) - 40.0
        max_cx = max(c.x for c in elec_comps) + 40.0
        max_cy = max(c.y for c in elec_comps) + 40.0
        sx0 = min(sx0, min_cx)
        sy0 = min(sy0, min_cy)
        sx1 = max(sx1, max_cx)
        sy1 = max(sy1, max_cy)
    doc.sheet_bounds = (round(sx0, 2), round(sy0, 2), round(sx1, 2), round(sy1, 2))
    doc.title_block_boxes = tb_boxes

    return doc


class SafeEschPatcher:
    """Append-only V3 .esch2 / .epru SCH_PAGE primitive-level patcher."""

    def __init__(self, doc: SchematicDocument):
        self.doc = doc
        self._default_page_uuid = doc.doc_uuid or next(iter(doc.pages.keys()), "")
        self._next_ticket_by_page: dict[str, int] = {
            pid: p.max_ticket + 1 for pid, p in doc.pages.items()
        }
        if self._default_page_uuid and self._default_page_uuid not in self._next_ticket_by_page:
            self._next_ticket_by_page[self._default_page_uuid] = doc.max_ticket + 1
        self._pending_by_page: dict[str, list[str]] = {}
        self._pending_symbol_updates: dict[str, list[str]] = {}
        self._pending_lib_blocks: list[tuple[str, str, list[str]]] = []  # (doc_type, doc_uuid, lines)
        self._added_lib_uuids: set[tuple[str, str]] = set()
        self._allocated_designators: set[str] = {d.upper() for d in doc.all_designators()}
        self._allocated_unique_ids: set[str] = set(doc.all_unique_ids())
        self._std_symbol_uuids: dict[str, str] = {}
        self._netflag_uuids: dict[tuple[bool, str], tuple[str, str]] = {}

    def _target_page(self, page_uuid: str | None = None) -> str:
        pid = page_uuid or self._default_page_uuid
        if pid not in self._next_ticket_by_page:
            self._next_ticket_by_page[pid] = self.doc.max_ticket + 1
        return pid

    def _alloc_ticket(self, page_uuid: str | None = None) -> int:
        pid = self._target_page(page_uuid)
        t = self._next_ticket_by_page[pid]
        self._next_ticket_by_page[pid] = t + 1
        return t

    def _queue_line(self, line: str, page_uuid: str | None = None) -> None:
        pid = self._target_page(page_uuid)
        self._pending_by_page.setdefault(pid, []).append(line)

    @staticmethod
    def _new_id() -> str:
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

    def _alloc_unique_id(self, explicit_uid: str | None = None) -> str:
        if explicit_uid and explicit_uid.strip():
            uid = explicit_uid.strip()
            self._allocated_unique_ids.add(uid)
            return uid
        max_n = 0
        for uid in self._allocated_unique_ids:
            m = re.match(r"^gge(\d+)$", uid, re.IGNORECASE)
            if m:
                max_n = max(max_n, int(m.group(1)))
        cand = f"gge{max_n + 1}"
        while cand in self._allocated_unique_ids:
            max_n += 1
            cand = f"gge{max_n + 1}"
        self._allocated_unique_ids.add(cand)
        return cand

    def next_designator(self, prefix: str, existing_pcb_designators: Iterable[str] = ()) -> str:
        """Allocate next unused designator (e.g. 'C4') across both SCH and PCB."""
        p_clean = prefix.strip().upper()
        all_des = set(self._allocated_designators)
        for d in existing_pcb_designators:
            if d and str(d).strip():
                all_des.add(str(d).strip().upper())
        pat = re.compile(rf"^{re.escape(p_clean)}(\d+)$", re.IGNORECASE)
        max_n = 0
        for d in all_des:
            m = pat.match(d)
            if m:
                max_n = max(max_n, int(m.group(1)))
        new_des = f"{p_clean}{max_n + 1}"
        self._allocated_designators.add(new_des.upper())
        return new_des

    def _ensure_passive_symbol(self, role: str, symbol_uuid: str | None = None) -> str:
        role_norm = (role or "capacitor").strip().lower()
        if symbol_uuid and symbol_uuid in self.doc.symbol_pins:
            return symbol_uuid
        if symbol_uuid is None and role_norm in self._std_symbol_uuids:
            return self._std_symbol_uuids[role_norm]

        sym_uuid = symbol_uuid or self._new_id()
        if ("SYMBOL", sym_uuid) in self._added_lib_uuids or sym_uuid in self.doc.symbol_pins:
            return sym_uuid

        part_id = "pid8a0e77bacb214e"
        pin1_name, pin2_name = "1", "2"
        if role_norm.startswith("res"):
            title = "RES_2P_STD"
            tags = ["电阻", "贴片电阻"]
            des_tmpl = "R?"
            body_records = [
                self._format_record(
                    "RECT",
                    "e0",
                    3,
                    {
                        "partId": part_id,
                        "groupId": "",
                        "locked": False,
                        "zIndex": 1,
                        "dotX1": -10,
                        "dotY1": -5,
                        "dotX2": 10,
                        "dotY2": 5,
                        "radiusX": 0,
                        "radiusY": 0,
                        "rotation": 0,
                        "strokeColor": None,
                        "strokeStyle": "SOLID",
                        "fillColor": None,
                        "strokeWidth": 1,
                        "fillStyle": "NONE",
                    },
                )
            ]
        elif role_norm in ("led", "zener", "diode", "schottky", "schottky_neg"):
            pin1_name, pin2_name = "K", "A"
            if role_norm == "led":
                title = "LED_2P_STD"
                tags = ["发光二极管", "LED"]
                des_tmpl = "D?"
            elif role_norm == "zener":
                title = "ZENER_2P_STD"
                tags = ["稳压二极管", "Zener"]
                des_tmpl = "D?"
            elif role_norm in ("schottky", "schottky_neg"):
                title = "SCHOTTKY_2P_STD"
                tags = ["肖特基二极管", "Schottky"]
                des_tmpl = "D?"
            else:
                title = "DIODE_2P_STD"
                tags = ["二极管"]
                des_tmpl = "D?"
            # Triangle pointing Pin 2 (A, +6) -> Pin 1 (K, -6) + Cathode bar at x=-6
            if role_norm == "zener":
                k_bar_pts = [{"x": -9, "y": -7}, {"x": -6, "y": -5}, {"x": -6, "y": 5}, {"x": -3, "y": 7}]
            elif role_norm in ("schottky", "schottky_neg"):
                k_bar_pts = [{"x": -4, "y": -6}, {"x": -4, "y": -8}, {"x": -6, "y": -8}, {"x": -6, "y": 8}, {"x": -8, "y": 8}, {"x": -8, "y": 6}]
            else:
                k_bar_pts = [{"x": -6, "y": -6}, {"x": -6, "y": 6}]
            body_records = [
                self._format_record(
                    "POLY",
                    "e0",
                    3,
                    {
                        "partId": part_id, "groupId": "", "locked": False, "zIndex": 1,
                        "points": [{"x": 6, "y": -6}, {"x": 6, "y": 6}, {"x": -6, "y": 0}],
                        "closed": True, "strokeColor": None, "strokeStyle": "SOLID",
                        "fillColor": None, "strokeWidth": 1, "fillStyle": "NONE",
                        "startShape": None, "endShape": None,
                    },
                ),
                self._format_record(
                    "POLY",
                    "e10",
                    4,
                    {
                        "partId": part_id, "groupId": "", "locked": False, "zIndex": 2,
                        "points": k_bar_pts,
                        "closed": False, "strokeColor": None, "strokeStyle": "SOLID",
                        "fillColor": None, "strokeWidth": 1, "fillStyle": "NONE",
                        "startShape": None, "endShape": None,
                    },
                ),
                self._format_record(
                    "POLY",
                    "e11",
                    5,
                    {
                        "partId": part_id, "groupId": "", "locked": False, "zIndex": 3,
                        "points": [{"x": -10, "y": 0}, {"x": -6, "y": 0}],
                        "closed": False, "strokeColor": None, "strokeStyle": "SOLID",
                        "fillColor": None, "strokeWidth": 1, "fillStyle": "NONE",
                        "startShape": None, "endShape": None,
                    },
                ),
                self._format_record(
                    "POLY",
                    "e12",
                    6,
                    {
                        "partId": part_id, "groupId": "", "locked": False, "zIndex": 4,
                        "points": [{"x": 6, "y": 0}, {"x": 10, "y": 0}],
                        "closed": False, "strokeColor": None, "strokeStyle": "SOLID",
                        "fillColor": None, "strokeWidth": 1, "fillStyle": "NONE",
                        "startShape": None, "endShape": None,
                    },
                ),
            ]
        elif role_norm.startswith("ind") or role_norm in ("ferrite_bead", "fb", "bead"):
            is_fb = role_norm in ("ferrite_bead", "fb", "bead")
            title = "FB_2P_STD" if is_fb else "IND_2P_STD"
            tags = ["磁珠", "铁氧体磁珠"] if is_fb else ["电感/线圈/变压器", "功率电感"]
            des_tmpl = "FB?" if is_fb else "L?"
            body_records = [
                self._format_record(
                    "RECT",
                    "e0",
                    3,
                    {
                        "partId": part_id,
                        "groupId": "",
                        "locked": False,
                        "zIndex": 1,
                        "dotX1": -10,
                        "dotY1": -4,
                        "dotX2": 10,
                        "dotY2": 4,
                        "radiusX": 0 if is_fb else 2,
                        "radiusY": 0 if is_fb else 2,
                        "rotation": 0,
                        "strokeColor": None,
                        "strokeStyle": "SOLID",
                        "fillColor": None,
                        "strokeWidth": 1,
                        "fillStyle": "NONE",
                    },
                )
            ]
        else:
            title = "CAP_2P_STD"
            tags = ["电容", "贴片电容(MLCC)"]
            des_tmpl = "C?"
            body_records = [
                self._format_record(
                    "POLY",
                    "e0",
                    3,
                    {
                        "partId": part_id,
                        "groupId": "",
                        "locked": False,
                        "zIndex": 1,
                        "points": [{"x": -2, "y": 8}, {"x": -2, "y": -8}],
                        "closed": False,
                        "strokeColor": None,
                        "strokeStyle": "SOLID",
                        "fillColor": None,
                        "strokeWidth": 1,
                        "fillStyle": "NONE",
                        "startShape": None,
                        "endShape": None,
                    },
                ),
                self._format_record(
                    "POLY",
                    "e10",
                    4,
                    {
                        "partId": part_id,
                        "groupId": "",
                        "locked": False,
                        "zIndex": 2,
                        "points": [{"x": 2, "y": -8}, {"x": 2, "y": 8}],
                        "closed": False,
                        "strokeColor": None,
                        "strokeStyle": "SOLID",
                        "fillColor": None,
                        "strokeWidth": 1,
                        "fillStyle": "NONE",
                        "startShape": None,
                        "endShape": None,
                    },
                ),
                self._format_record(
                    "POLY",
                    "e11",
                    5,
                    {
                        "partId": part_id,
                        "groupId": "",
                        "locked": False,
                        "zIndex": 3,
                        "points": [{"x": -10, "y": 0}, {"x": -2, "y": 0}],
                        "closed": False,
                        "strokeColor": None,
                        "strokeStyle": "SOLID",
                        "fillColor": None,
                        "strokeWidth": 1,
                        "fillStyle": "NONE",
                        "startShape": None,
                        "endShape": None,
                    },
                ),
                self._format_record(
                    "POLY",
                    "e12",
                    6,
                    {
                        "partId": part_id,
                        "groupId": "",
                        "locked": False,
                        "zIndex": 4,
                        "points": [{"x": 2, "y": 0}, {"x": 10, "y": 0}],
                        "closed": False,
                        "strokeColor": None,
                        "strokeStyle": "SOLID",
                        "fillColor": None,
                        "strokeWidth": 1,
                        "fillStyle": "NONE",
                        "startShape": None,
                        "endShape": None,
                    },
                ),
            ]

        def _pin_attr(aid: str, tk: int, pid: str, key: str, val: str, align: str) -> str:
            return self._format_record(
                "ATTR",
                aid,
                tk,
                {
                    "partId": part_id,
                    "groupId": "",
                    "locked": False,
                    "zIndex": tk,
                    "parentId": pid,
                    "key": key,
                    "value": val,
                    "keyVisible": False,
                    "valueVisible": False,
                    "x": None,
                    "y": None,
                    "rotation": 0,
                    "color": None,
                    "fillColor": None,
                    "fontFamily": None,
                    "fontSize": 9.72222,
                    "strikeout": False,
                    "underline": False,
                    "italic": False,
                    "fontWeight": False,
                    "align": align,
                },
            )

        sym_lines = [
            self._format_dochead("SYMBOL", sym_uuid, self.doc.client or "rf_pilot"),
            self._format_record("META", "META", 1, {"title": title, "description": "", "tags": tags, "docType": 2, "source": ""}),
            self._format_record("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
            self._format_record("PART", part_id, 2, {"BBOX": [-10, -8, 10, 8], "title": ""}),
            *body_records,
            self._format_record(
                "PIN",
                "e1",
                10,
                {"partId": part_id, "groupId": "", "locked": False, "zIndex": 10, "display": True, "x": -20, "y": 0, "length": 10, "rotation": 0, "color": None, "pinShape": "NONE"},
            ),
            _pin_attr("e2", 11, "e1", "Pin Name", pin1_name, "LEFT_BOTTOM"),
            _pin_attr("e3", 12, "e1", "Pin Number", "1", "RIGHT_BOTTOM"),
            _pin_attr("e4", 13, "e1", "Pin Type", "Undefined", "LEFT_BOTTOM"),
            self._format_record(
                "PIN",
                "e5",
                14,
                {"partId": part_id, "groupId": "", "locked": False, "zIndex": 14, "display": True, "x": 20, "y": 0, "length": 10, "rotation": 180, "color": None, "pinShape": "NONE"},
            ),
            _pin_attr("e6", 15, "e5", "Pin Name", pin2_name, "RIGHT_BOTTOM"),
            _pin_attr("e7", 16, "e5", "Pin Number", "2", "LEFT_BOTTOM"),
            _pin_attr("e8", 17, "e5", "Pin Type", "Undefined", "LEFT_BOTTOM"),
            _pin_attr("e13", 18, "", "Name", title, "LEFT_BOTTOM"),
            _pin_attr("e14", 19, "", "Designator", des_tmpl, "LEFT_BOTTOM"),
        ]
        self._pending_lib_blocks.append(("SYMBOL", sym_uuid, sym_lines))
        self._added_lib_uuids.add(("SYMBOL", sym_uuid))
        if symbol_uuid is None:
            self._std_symbol_uuids[role_norm] = sym_uuid

        self.doc.symbol_meta[sym_uuid] = {"title": title, "tags": tags, "docType": 2}
        self.doc.symbol_body_bboxes[sym_uuid] = (-10.0, -8.0, 10.0, 8.0)
        self.doc.symbol_pins[sym_uuid] = {
            "e1": SchSymbolPin("e1", -20.0, 0.0, 10.0, 0.0, "1", pin1_name, "Undefined", part_id=part_id),
            "e5": SchSymbolPin("e5", 20.0, 0.0, 10.0, 180.0, "2", pin2_name, "Undefined", part_id=part_id),
        }
        return sym_uuid

    def _ensure_device_block(
        self,
        device_uuid: str,
        title: str,
        role: str,
        value: str,
        package: str,
        lcsc_id: str,
        mpn: str,
        voltage_rating: str,
        symbol_uuid: str,
        footprint_uuid: str | None,
        manufacturer: str = "",
    ) -> str:
        if ("DEVICE", device_uuid) in self._added_lib_uuids or device_uuid in self.doc.device_meta:
            return device_uuid
        role_norm = (role or "capacitor").strip().lower()
        if role_norm.startswith("res"):
            tags = ["电阻", "贴片电阻"]
            des_tmpl = "R?"
        elif role_norm in ("led", "zener", "diode", "schottky", "schottky_neg"):
            if role_norm == "led":
                tags = ["发光二极管", "LED"]
            elif role_norm == "zener":
                tags = ["稳压二极管", "Zener"]
            elif role_norm in ("schottky", "schottky_neg"):
                tags = ["肖特基二极管", "Schottky"]
            else:
                tags = ["二极管"]
            des_tmpl = "D?"
        elif role_norm in ("ferrite_bead", "fb", "bead"):
            tags = ["磁珠", "铁氧体磁珠"]
            des_tmpl = "FB?"
        elif role_norm.startswith("ind"):
            tags = ["电感/线圈/变压器", "功率电感"]
            des_tmpl = "L?"
        elif role_norm == "ic":
            tags = ["芯片", "集成电路"]
            des_tmpl = "U?"
        else:
            tags = ["电容", "贴片电容(MLCC)"]
            des_tmpl = "C?"

        attrs: dict[str, Any] = {
            "Value": value,
            "Supplier Footprint": package,
            "Add into BOM": "yes",
            "Convert to PCB": "yes",
            "Symbol": symbol_uuid,
            "Designator": des_tmpl,
            "Name": "={Value}",
        }
        if footprint_uuid:
            attrs["Footprint"] = footprint_uuid
        if lcsc_id:
            attrs["Supplier Part"] = lcsc_id
            attrs["Supplier"] = "LCSC"
        if mpn:
            attrs["Manufacturer Part"] = mpn
        if manufacturer:
            attrs["Manufacturer"] = manufacturer
        if voltage_rating:
            attrs["Voltage Rating"] = voltage_rating

        dev_lines = [
            self._format_dochead("DEVICE", device_uuid, self.doc.client or "rf_pilot"),
            self._format_record(
                "META",
                "META",
                1,
                {
                    "title": title or mpn or value or "PASSIVE_DEV",
                    "tags": tags,
                    "source": "",
                    "images": [],
                    "attributes": attrs,
                },
            ),
        ]
        self._pending_lib_blocks.append(("DEVICE", device_uuid, dev_lines))
        self._added_lib_uuids.add(("DEVICE", device_uuid))
        self.doc.device_meta[device_uuid] = {"title": title or mpn or value, "tags": tags, "attributes": attrs}
        return device_uuid

    def _make_attr_dict(
        self,
        parent_id: str,
        key: str,
        value: str,
        z_index: int = 80,
        x: float | None = None,
        y: float | None = None,
        value_visible: bool = False,
    ) -> dict[str, Any]:
        return {
            "x": x,
            "y": y,
            "rotation": 0 if (x is not None or y is not None) else None,
            "color": None,
            "fontFamily": None,
            "fontSize": None,
            "fontWeight": None,
            "italic": None,
            "underline": None,
            "align": None,
            "value": value,
            "keyVisible": False,
            "valueVisible": value_visible,
            "key": key,
            "fillColor": None,
            "parentId": parent_id,
            "zIndex": z_index,
        }

    def add_wire(
        self,
        points: list[tuple[float, float]],
        net_name: str = "",
        page_uuid: str | None = None,
        *,
        label_offset_y: float | None = None,
        snap_grid: bool = True,
    ) -> str:
        """Append a V3 WIRE + LINE(s) with lineGroup + ATTR(key='NET', value=net_name)."""
        if len(points) < 2:
            raise ValueError("add_wire requires at least 2 points")
        pid = self._target_page(page_uuid)
        wire_id = self._new_id()
        w_ticket = self._alloc_ticket(pid)
        w_inner = {"zIndex": 15}
        self._queue_line(self._format_record("WIRE", wire_id, w_ticket, w_inner), pid)

        pin_pts_pg = [
            pt for c in self.doc.components.values()
            if not c.is_drawing_frame and (not pid or not c.page_uuid or c.page_uuid == pid)
            for pt in self.doc.get_component_pin_tips(c.id).values()
        ]

        raw_pts = [(round(float(p[0]), 4), round(float(p[1]), 4)) for p in points]
        if not snap_grid:
            snapped_pts = list(raw_pts)
        else:
            is_pin_pt = [any(math.hypot(rx - px, ry - py) <= 0.6 for px, py in pin_pts_pg) for rx, ry in raw_pts]
            snapped_pts = []
            for idx, (rx, ry) in enumerate(raw_pts):
                if is_pin_pt[idx]:
                    snapped_pts.append((rx, ry))
                    continue
                sx, sy = round(round(rx / 5.0) * 5.0, 4), round(round(ry / 5.0) * 5.0, 4)
                if idx > 0:
                    prx, pry = raw_pts[idx - 1]
                    psx, psy = snapped_pts[idx - 1]
                    if abs(ry - pry) <= 1e-4 and abs(rx - prx) > 1e-4:
                        sy = psy
                    elif abs(rx - prx) <= 1e-4 and abs(ry - pry) > 1e-4:
                        sx = psx
                if idx + 1 < len(raw_pts) and is_pin_pt[idx + 1]:
                    nrx, nry = raw_pts[idx + 1]
                    if abs(ry - nry) <= 1e-4 and abs(rx - nrx) > 1e-4:
                        sy = nry
                    elif abs(rx - nrx) <= 1e-4 and abs(ry - nry) > 1e-4:
                        sx = nrx
                snapped_pts.append((sx, sy))

        segs: list[SchWireSegment] = []
        for idx in range(len(snapped_pts) - 1):
            x0, y0 = snapped_pts[idx]
            x1, y1 = snapped_pts[idx + 1]
            if abs(x0 - x1) < 1e-6 and abs(y0 - y1) < 1e-6:
                continue
            lid, lticket = self._new_id(), self._alloc_ticket(pid)
            linner = {
                "fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None,
                "startX": x0, "startY": y0, "endX": x1, "endY": y1, "lineGroup": wire_id,
            }
            self._queue_line(self._format_record("LINE", lid, lticket, linner), pid)
            segs.append(SchWireSegment(lid, lticket, wire_id, x0, y0, x1, y1, page_uuid=pid, raw=linner))

        if not segs:
            x0, y0 = snapped_pts[0]
            x1, y1 = round(round((x0 + 10.0) / 5.0) * 5.0, 4), y0
            lid, lticket = self._new_id(), self._alloc_ticket(pid)
            linner = {
                "fillColor": None, "fillStyle": None, "strokeColor": None, "strokeStyle": None, "strokeWidth": None,
                "startX": x0, "startY": y0, "endX": x1, "endY": y1, "lineGroup": wire_id,
            }
            self._queue_line(self._format_record("LINE", lid, lticket, linner), pid)
            segs.append(SchWireSegment(lid, lticket, wire_id, x0, y0, x1, y1, page_uuid=pid, raw=linner))

        seg0 = segs[0]
        pinfo_pg = self.doc.pages.get(pid)
        mid_x, mid_y = round((seg0.start_x + seg0.end_x) / 2.0, 4), round((seg0.start_y + seg0.end_y) / 2.0, 4)
        canvas_rec = pinfo_pg.compacted_records.get(("CANVAS", "CANVAS")) if pinfo_pg else None
        page_y_up = bool(canvas_rec and isinstance(canvas_rec.data, dict) and str(canvas_rec.data.get("yAxisDirection") or "").strip().lower() == "up")
        horiz = abs(seg0.end_x - seg0.start_x) >= abs(seg0.end_y - seg0.start_y)
        if horiz:
            w_est = max(8.0, len(str(net_name or "").strip()) * 5.5)
            lbl_x = round(round((mid_x - 0.5 * w_est if net_name else mid_x) / 5.0) * 5.0, 4)
            y_off = float(label_offset_y) if label_offset_y is not None else (15.0 if page_y_up else -15.0)
            lbl_y = round(round((mid_y + y_off) / 5.0) * 5.0, 4)
        else:
            lbl_x = round(round((mid_x + 15.0) / 5.0) * 5.0, 4)
            lbl_y = round(round((mid_y - 5.0) / 5.0) * 5.0, 4)
        net_aid = self._new_id()
        net_inner = self._make_attr_dict(wire_id, "NET", net_name, z_index=16, x=lbl_x, y=lbl_y, value_visible=True)
        net_inner["align"] = "LEFT_BOTTOM"
        self._queue_line(self._format_record("ATTR", net_aid, self._alloc_ticket(pid), net_inner), pid)

        res_net = net_name or next(
            (nf.global_net_name for nf in self.doc.components.values() if nf.is_net_flag and nf.global_net_name and (not pid or not nf.page_uuid or nf.page_uuid == pid) and any(_point_on_segment(nx, ny, s.start_x, s.start_y, s.end_x, s.end_y, tol=0.5) for nx, ny in (list(self.doc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]) for s in segs)),
            "",
        )
        self.doc.wires[wire_id] = SchWireGroup(
            id=wire_id, ticket=w_ticket, net_name=net_name, net_attr_id=net_aid, net_attr_raw=net_inner,
            segments=segs, resolved_net=res_net, page_uuid=pid, raw=w_inner,
        )
        return wire_id

    def delete_wire_segment(self, line_id: str, page_uuid: str | None = None) -> None:
        """Delete a single LINE segment via `|||` without deleting sibling segments in its WIRE group."""
        target_page = page_uuid
        for wg in self.doc.wires.values():
            for idx, seg in enumerate(wg.segments):
                if seg.id == line_id:
                    target_page = target_page or wg.page_uuid
                    wg.segments.pop(idx)
                    break
        self._queue_line(self._format_record("LINE", line_id, self._alloc_ticket(target_page), None), target_page)

    def delete_wire(self, wire_id: str) -> None:
        """Delete an entire WIRE group (its LINEs, NET ATTR, and WIRE record) via `|||`."""
        wg = self.doc.wires.pop(wire_id, None)
        pid = wg.page_uuid if wg else None
        if wg:
            for seg in wg.segments:
                self._queue_line(self._format_record("LINE", seg.id, self._alloc_ticket(pid), None), pid)
            if wg.net_attr_id:
                self._queue_line(self._format_record("ATTR", wg.net_attr_id, self._alloc_ticket(pid), None), pid)
        self._queue_line(self._format_record("WIRE", wire_id, self._alloc_ticket(pid), None), pid)

    def ensure_embedded_footprint(
        self,
        fp_uuid: str | None,
        fp_lines: list[str] | None = None,
        *,
        title: str = "",
        package: str = "",
        pin_nums: list[str] | None = None,
    ) -> str:
        """Ensure a V3 FOOTPRINT block is embedded in `.esch2` so native ERC never raises `MISSFOOTPRINT`."""
        fpu = (fp_uuid or "").strip() or self._new_id()
        fp_uuids = getattr(self.doc, "footprint_uuids", None)
        if fp_uuids is None:
            fp_uuids = set()
            self.doc.footprint_uuids = fp_uuids
        if fpu in fp_uuids or ("FOOTPRINT", fpu) in self._added_lib_uuids:
            return fpu

        if fp_lines:
            blk = list(fp_lines)
        elif fpu in (getattr(self.doc, "companion_footprint_blocks", None) or {}):
            blk = list(self.doc.companion_footprint_blocks[fpu])
        else:
            fp_title = title or package or f"FP_{fpu[:6]}"
            pnums = list(pin_nums or ["1", "2"])
            blk = [
                self._format_dochead("FOOTPRINT", fpu, self.doc.client or "rf_pilot"),
                self._format_record("META", "META", 1, {"title": fp_title, "description": package, "tags": [package or "SMD"], "source": ""}),
                self._format_record("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}),
                self._format_record("LAYER", '["LAYER",3]', 3, {"layerType": "TOP_SILK", "layerName": "Top Silkscreen Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFFFF", "activateTransparency": 1, "inactiveColor": "#7F7F7F", "inactiveTransparency": 1}),
                self._format_record("ACTIVE_LAYER", "ACTIVE_LAYER", 4, {"layerId": 1}),
                self._format_record("CANVAS", "CANVAS", 5, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 5, "gridYSize": 5, "snapXSize": 5, "snapYSize": 5, "gridType": "NONE", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
            ]
            tk = 6
            xs_fb: list[float] = []
            for idx_p, pn in enumerate(pnums, start=1):
                cx = round((idx_p - (len(pnums) + 1) / 2.0) * 50.0, 2)
                xs_fb.append(cx)
                blk.append(self._format_record("PAD", f"e{idx_p}", tk, {"groupId": 0, "netName": "", "layerId": 1, "num": str(pn), "centerX": cx, "centerY": 0, "padAngle": 0, "hole": None, "defaultPad": {"padType": "RECT", "width": 31.5, "height": 35.4, "radius": 0}, "specialPad": [], "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0, "plated": True, "padType": "NORMAL", "topSolderExpansion": 2, "bottomSolderExpansion": 2, "topPasteExpansion": 0, "bottomPasteExpansion": 0, "connectMode": "DIVERGENCE", "spokeSpace": 8, "spokeWidth": 8, "spokeAngle": 45, "padLen": 0, "locked": False, "zIndex": tk}))
                tk += 1
            if xs_fb:
                sx0_fb = round(min(xs_fb) - 15.75 - 10.0, 3)
                sx1_fb = round(max(xs_fb) + 15.75 + 10.0, 3)
                sy_fb = round(17.7 + 10.0, 3)
                blk.append(self._format_record("POLY", f"e{tk}", tk, {"groupId": 0, "netName": "", "layerId": 3, "width": 6.0, "path": [sx0_fb, -sy_fb, "L", sx1_fb, -sy_fb, sx1_fb, sy_fb, sx0_fb, sy_fb, sx0_fb, -sy_fb], "locked": False, "zIndex": tk, "polyType": "NORMAL"}))
                tk += 1
            blk.append(self._format_record("NET", '["NET",""]', tk, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}))

        self._pending_lib_blocks.append(("FOOTPRINT", fpu, blk))
        self._added_lib_uuids.add(("FOOTPRINT", fpu))
        fp_uuids.add(fpu)
        return fpu

    def add_passive_component(
        self,
        designator: str,
        value: str,
        package: str,
        lcsc_id: str,
        mpn: str,
        x: float,
        y: float,
        net_a: str,
        net_b: str,
        role: str = "capacitor",
        voltage_rating: str = "",
        symbol_uuid: str | None = None,
        unique_id: str | None = None,
        footprint_uuid: str | None = None,
        device_uuid: str | None = None,
        rotation: float = 0.0,
        manufacturer: str = "",
        page_uuid: str | None = None,
        footprint_lines: list[str] | None = None,
        add_stubs: bool = True,
    ) -> dict[str, Any]:
        """Append a passive R/C/L component (SYMBOL + DEVICE + COMPONENT + ATTRs + two WIRE stubs)."""
        pid = self._target_page(page_uuid)
        sym_uuid = self._ensure_passive_symbol(role, symbol_uuid=symbol_uuid)
        dev_uuid = device_uuid or self._new_id()
        uid_val = self._alloc_unique_id(unique_id)
        if footprint_uuid:
            embedded_fp_p: str | None = self.ensure_embedded_footprint(
                footprint_uuid, footprint_lines, title=package, package=package, pin_nums=["1", "2"]
            )
        else:
            embedded_fp_p = None
        self._ensure_device_block(
            device_uuid=dev_uuid, title=mpn or f"{value}_{package}", role=role, value=value, package=package,
            lcsc_id=lcsc_id, mpn=mpn, voltage_rating=voltage_rating, symbol_uuid=sym_uuid, footprint_uuid=embedded_fp_p, manufacturer=manufacturer,
        )

        comp_id, comp_ticket = self._new_id(), self._alloc_ticket(pid)
        sx0, sy0 = round(round(float(x) / 5.0) * 5.0, 4), round(round(float(y) / 5.0) * 5.0, 4)
        dev_name_json = json.dumps({"name": mpn or value or role, "uuid": dev_uuid, "source": ""}, separators=(",", ":"), ensure_ascii=False)
        comp_inner = {
            "partId": "pid8a0e77bacb214e", "x": sx0, "y": sy0, "rotation": float(rotation), "isMirror": False,
            "attrs": {"Footprints": "[]", "Devices": "[]", "DeviceName": dev_name_json, "FootprintName": None, "pinClass": {}, "differentialPairClass": {}, "Symbols": "[]"},
            "zIndex": 10,
        }
        self._queue_line(self._format_record("COMPONENT", comp_id, comp_ticket, comp_inner), pid)

        is_vert = abs(float(rotation) % 180.0 - 90.0) < 1.0
        des_xy = (round(sx0 - 35.0, 4), round(sy0 - 5.0, 4)) if is_vert else (round(sx0 - 10.0, 4), round(sy0 - 15.0, 4))
        nam_xy = (round(sx0 + 15.0, 4), round(sy0 - 5.0, 4)) if is_vert else (round(sx0 - 10.0, 4), round(sy0 + 15.0, 4))
        attr_pairs: list[tuple[str, str, float | None, float | None, bool]] = [
            ("Symbol", sym_uuid, None, None, False), ("Device", dev_uuid, None, None, False), ("Unique ID", uid_val, None, None, False),
            ("Designator", designator, des_xy[0], des_xy[1], True), ("Name", value or mpn or designator, nam_xy[0], nam_xy[1], True), ("Value", value, None, None, False),
        ]
        if embedded_fp_p:
            attr_pairs.append(("Footprint", embedded_fp_p, None, None, False))
        if lcsc_id:
            attr_pairs.extend([("Supplier Part", lcsc_id, None, None, False), ("Supplier", "LCSC", None, None, False)])
        if mpn:
            attr_pairs.append(("Manufacturer Part", mpn, None, None, False))
        if manufacturer:
            attr_pairs.append(("Manufacturer", manufacturer, None, None, False))
        if voltage_rating:
            attr_pairs.append(("Voltage Rating", voltage_rating, None, None, False))
        if package:
            attr_pairs.append(("Supplier Footprint", package, None, None, False))

        child_attrs: dict[str, tuple[str, Any, dict[str, Any]]] = {}
        merged_attrs: dict[str, Any] = dict(comp_inner["attrs"])
        for z_off, (akey, aval, ax, ay, vis) in enumerate(attr_pairs, start=10):
            aid = self._new_id()
            ainner = self._make_attr_dict(comp_id, akey, str(aval), z_index=z_off, x=ax, y=ay, value_visible=vis)
            self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), ainner), pid)
            child_attrs[akey], merged_attrs[akey] = (aid, str(aval), ainner), str(aval)

        self._allocated_designators.add(designator.strip().upper())
        self.doc.components[comp_id] = SchComponent(
            id=comp_id, ticket=comp_ticket, part_id="pid8a0e77bacb214e", x=sx0, y=sy0, rotation=float(rotation),
            is_mirror=False, attrs=merged_attrs, child_attrs=child_attrs, designator=designator,
            name=value or mpn or designator, value=value, unique_id=uid_val, symbol_uuid=sym_uuid, device_uuid=dev_uuid,
            page_uuid=pid, raw=comp_inner,
        )

        # Attach two WIRE stubs on Pin 1 (-> net_a) and Pin 2 (-> net_b)
        wire_ids: list[str] = []
        if add_stubs:
            pin_net_targets = [("1", net_a), ("2", net_b)]
            for pnum, net_val in pin_net_targets:
                pin_obj, tip = self.doc.get_component_pin_info(comp_id, pnum)
                if pin_obj is None or tip is None:
                    continue
                if not net_val:
                    continue
                dx, dy = transform_pin_outward_dir(pin_obj, rotation=float(rotation), is_mirror=False)
                end_pt = (round(tip[0] + dx * 20.0, 4), round(tip[1] + dy * 20.0, 4))
                wid = self.add_wire([tip, end_pt], net_name=net_val, page_uuid=pid)
                wire_ids.append(wid)

        return {
            "component_id": comp_id,
            "designator": designator,
            "unique_id": uid_val,
            "symbol_uuid": sym_uuid,
            "device_uuid": dev_uuid,
            "wire_ids": wire_ids,
        }

    def delete_component(self, comp_id_or_des: str) -> dict[str, Any]:
        """Tombstone a schematic COMPONENT, its child ATTRs, and stub WIREs exclusively touching its pins."""
        comp = self.doc.get_component(comp_id_or_des)
        if comp is None:
            return {"deleted": False, "target": comp_id_or_des}
        pid = comp.page_uuid or self._default_page_uuid
        # Collect pin endpoints of this component before deleting
        pin_tips: list[tuple[float, float]] = list(self.doc.get_component_pin_tips(comp.id).values())
        # Tombstone child ATTRs
        for _, (aid, _, _) in list(comp.child_attrs.items()):
            self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), None), pid)
        for p_attrs in comp.pin_attrs.values():
            for _, (aid, _, _) in p_attrs.items():
                self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), None), pid)
        self._queue_line(self._format_record("COMPONENT", comp.id, self._alloc_ticket(pid), None), pid)
        self.doc.components.pop(comp.id, None)
        pinfo_pg = self.doc.pages.get(pid)
        for gid in list(comp.raw.get("_flag_graphic_ids") or ()):
            self._queue_line(self._format_record("POLY", gid, self._alloc_ticket(pid), None), pid)
            if pinfo_pg is not None:
                pinfo_pg.compacted_records.pop(("POLY", gid), None)
        # Delete short single-segment stub wires touching only this component's pins (not shared trunk wires)
        removed_wires: list[str] = []
        for wid, wg in list(self.doc.wires.items()):
            if wg.page_uuid != pid or len(wg.segments) != 1:
                continue
            seg = wg.segments[0]
            if math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y) > 35.0:
                continue
            if any(
                math.hypot(seg.start_x - tx, seg.start_y - ty) < 2.5 or math.hypot(seg.end_x - tx, seg.end_y - ty) < 2.5
                for tx, ty in pin_tips
            ):
                self.delete_wire(wid)
                removed_wires.append(wid)
        return {"deleted": True, "component_id": comp.id, "designator": comp.designator, "removed_wires": removed_wires}

    def add_ic_component(
        self,
        designator: str,
        value: str,
        package: str,
        lcsc_id: str,
        mpn: str,
        x: float,
        y: float,
        pin_defs: list[dict[str, str]],
        *,
        unique_id: str | None = None,
        footprint_uuid: str | None = None,
        device_uuid: str | None = None,
        manufacturer: str = "",
        page_uuid: str | None = None,
        footprint_lines: list[str] | None = None,
        add_stubs: bool = True,
        symbol_role: str = "",
    ) -> dict[str, Any]:
        """Append a native V3 multi-pin SYMBOL, DEVICE, COMPONENT, ATTRs, and connected NET stub WIREs.

        `pin_defs`: list of `{"num": "1", "name": "VIN", "net": "12V", "side": "left"|"right"}` (side optional).
        """
        pid = self._target_page(page_uuid)
        uid_val = self._alloc_unique_id(unique_id)
        sym_uuid = self._new_id()
        part_id = "pid8a0e77bacb214e"
        left_pins = [p for i, p in enumerate(pin_defs) if str(p.get("side") or ("left" if i < (len(pin_defs) + 1) // 2 else "right")).lower() == "left"]
        right_pins = [p for i, p in enumerate(pin_defs) if str(p.get("side") or ("left" if i < (len(pin_defs) + 1) // 2 else "right")).lower() != "left"]
        rows = max(len(left_pins), len(right_pins), 1)
        half_h = max(20.0, rows * 10.0 + 10.0)
        half_w = 35.0
        title_str = mpn or value or designator

        def _sym_attr(aid: str, tk_a: int, parent_pin: str, key: str, val: str, align: str, *, visible: bool = False) -> str:
            return self._format_record(
                "ATTR",
                aid,
                tk_a,
                {
                    "partId": part_id,
                    "groupId": "",
                    "locked": False,
                    "zIndex": tk_a,
                    "parentId": parent_pin,
                    "key": key,
                    "value": val,
                    "keyVisible": False,
                    "valueVisible": visible,
                    "x": None,
                    "y": None,
                    "rotation": 0,
                    "color": None,
                    "fillColor": None,
                    "fontFamily": None,
                    "fontSize": 9.72222,
                    "strikeout": False,
                    "underline": False,
                    "italic": False,
                    "fontWeight": False,
                    "align": align,
                },
            )

        is_pmos = str(symbol_role or "").strip().lower() == "pmos"
        if is_pmos:
            from ..engine.sch_symbol_art import build_pmos_symbol_body_records

            pmos_body_recs, (bx0_p, by0_p, bx1_p, by1_p) = build_pmos_symbol_body_records(part_id, self._format_record, start_ticket=3)
            half_w, half_h = max(abs(bx0_p), abs(bx1_p)), max(abs(by0_p), abs(by1_p))
            sym_lines = [
                self._format_dochead("SYMBOL", sym_uuid, self.doc.client or "rf_pilot"),
                self._format_record("META", "META", 1, {"title": title_str, "description": f"{value} {package}", "tags": [package, "PMOS"], "docType": 2, "source": ""}),
                self._format_record("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
                self._format_record("PART", part_id, 2, {"BBOX": [bx0_p, by0_p, bx1_p, by1_p], "title": ""}),
                *pmos_body_recs,
            ]
            tk = 3 + len(pmos_body_recs)
        else:
            sym_lines = [
                self._format_dochead("SYMBOL", sym_uuid, self.doc.client or "rf_pilot"),
                self._format_record("META", "META", 1, {"title": title_str, "description": f"{value} {package}", "tags": [package], "docType": 2, "source": ""}),
                self._format_record("CANVAS", "CANVAS", 2, {"originX": 0, "originY": 0}),
                self._format_record("PART", part_id, 2, {"BBOX": [-half_w, -half_h, half_w, half_h], "title": ""}),
                self._format_record("POLY", "e_body", 3, {"partId": part_id, "groupId": "", "locked": False, "zIndex": 3, "points": [{"x": -half_w, "y": -half_h}, {"x": half_w, "y": -half_h}, {"x": half_w, "y": half_h}, {"x": -half_w, "y": half_h}], "closed": True, "strokeColor": None, "strokeStyle": "SOLID", "fillColor": None, "strokeWidth": 1, "fillStyle": "NONE", "startShape": None, "endShape": None}),
            ]
            tk = 4
        pins_map: dict[str, SchSymbolPin] = {}

        def _emit_sym_pin(pdict: dict[str, str], px_loc: float, py_loc: float, rot: float, peid: str) -> None:
            nonlocal tk
            pnum = str(pdict.get("num") or peid)
            pname = str(pdict.get("name") or pnum)
            p_raw = {
                "partId": part_id,
                "groupId": "",
                "locked": False,
                "zIndex": tk,
                "display": True,
                "x": px_loc,
                "y": py_loc,
                "length": 15.0,
                "rotation": rot,
                "color": None,
                "pinShape": "NONE",
            }
            sym_lines.append(self._format_record("PIN", peid, tk, p_raw))
            tk += 1
            align_name = "LEFT_BOTTOM" if rot == 0.0 else "RIGHT_BOTTOM"
            align_num = "RIGHT_BOTTOM" if rot == 0.0 else "LEFT_BOTTOM"
            sym_lines.append(_sym_attr(f"{peid}_name", tk, peid, "Pin Name", pname, align_name, visible=is_pmos))
            tk += 1
            sym_lines.append(_sym_attr(f"{peid}_num", tk, peid, "Pin Number", pnum, align_num, visible=is_pmos))
            tk += 1
            sym_lines.append(_sym_attr(f"{peid}_type", tk, peid, "Pin Type", "Undefined", "LEFT_BOTTOM"))
            tk += 1
            pins_map[peid] = SchSymbolPin(pin_id=peid, x=px_loc, y=py_loc, length=15.0, rotation=rot, pin_number=pnum, pin_name=pname, pin_type="Undefined", raw=p_raw, part_id=part_id)

        idx_p = 1
        for i, pd in enumerate(left_pins):
            py_loc = round((rows - 1) * 10.0 - i * 20.0, 2)
            _emit_sym_pin(pd, -half_w - 15.0, py_loc, 0.0, f"p{idx_p}")
            idx_p += 1
        for i, pd in enumerate(right_pins):
            py_loc = round((rows - 1) * 10.0 - i * 20.0, 2)
            _emit_sym_pin(pd, half_w + 15.0, py_loc, 180.0, f"p{idx_p}")
            idx_p += 1
        sym_lines.append(_sym_attr("e_sym_name", tk, "", "Name", title_str, "LEFT_BOTTOM"))
        tk += 1
        sym_lines.append(_sym_attr("e_sym_des", tk, "", "Designator", "U?", "LEFT_BOTTOM"))

        self._pending_lib_blocks.append(("SYMBOL", sym_uuid, sym_lines))
        self._added_lib_uuids.add(("SYMBOL", sym_uuid))
        self.doc.symbol_pins[sym_uuid] = pins_map
        self.doc.symbol_meta[sym_uuid] = {"title": title_str, "docType": 2}
        self.doc.symbol_body_bboxes[sym_uuid] = (-half_w - 15.0, -half_h, half_w + 15.0, half_h)

        embedded_fp = self.ensure_embedded_footprint(
            footprint_uuid,
            footprint_lines,
            title=f"FP_{package}" if package else "",
            package=package,
            pin_nums=[str(pd.get("num") or i) for i, pd in enumerate(pin_defs, start=1)],
        )
        dev_uuid = self._ensure_device_block(
            device_uuid=device_uuid or self._new_id(),
            title=title_str,
            role="ic",
            value=value,
            package=package,
            lcsc_id=lcsc_id,
            mpn=mpn,
            voltage_rating="",
            symbol_uuid=sym_uuid,
            footprint_uuid=embedded_fp,
            manufacturer=manufacturer,
        )

        sx0, sy0 = round(round(float(x) / 5.0) * 5.0, 4), round(round(float(y) / 5.0) * 5.0, 4)
        comp_id, comp_ticket = self._new_id(), self._alloc_ticket(pid)
        dev_name_json = json.dumps({"name": mpn or value or designator, "uuid": dev_uuid, "source": ""}, separators=(",", ":"), ensure_ascii=False)
        comp_inner = {
            "partId": "pid8a0e77bacb214e", "x": sx0, "y": sy0, "rotation": 0.0, "isMirror": False,
            "attrs": {"Footprints": "[]", "Devices": "[]", "DeviceName": dev_name_json, "FootprintName": None, "pinClass": {}, "differentialPairClass": {}, "Symbols": "[]"},
            "zIndex": 10,
        }
        self._queue_line(self._format_record("COMPONENT", comp_id, comp_ticket, comp_inner), pid)

        attr_pairs: list[tuple[str, str, float | None, float | None, bool]] = [
            ("Symbol", sym_uuid, None, None, False), ("Device", dev_uuid, None, None, False), ("Unique ID", uid_val, None, None, False),
            ("Designator", designator, round(sx0 - 20.0, 4), round(sy0 + half_h + 15.0, 4), True),
            ("Name", mpn or value or designator, round(sx0 - 20.0, 4), round(sy0 - half_h - 15.0, 4), True),
            ("Value", value, None, None, False),
        ]
        if embedded_fp:
            attr_pairs.append(("Footprint", embedded_fp, None, None, False))
        if lcsc_id:
            attr_pairs.extend([("Supplier Part", lcsc_id, None, None, False), ("Supplier", "LCSC", None, None, False)])
        if mpn:
            attr_pairs.append(("Manufacturer Part", mpn, None, None, False))
        if package:
            attr_pairs.append(("Supplier Footprint", package, None, None, False))

        child_attrs: dict[str, tuple[str, Any, dict[str, Any]]] = {}
        merged_attrs: dict[str, Any] = dict(comp_inner["attrs"])
        for z_off, (akey, aval, ax, ay, vis) in enumerate(attr_pairs, start=10):
            aid = self._new_id()
            ainner = self._make_attr_dict(comp_id, akey, str(aval), z_index=z_off, x=ax, y=ay, value_visible=vis)
            self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), ainner), pid)
            child_attrs[akey], merged_attrs[akey] = (aid, str(aval), ainner), str(aval)

        self._allocated_designators.add(designator.strip().upper())
        self.doc.components[comp_id] = SchComponent(
            id=comp_id, ticket=comp_ticket, part_id="pid8a0e77bacb214e", x=sx0, y=sy0, rotation=0.0, is_mirror=False,
            attrs=merged_attrs, child_attrs=child_attrs, designator=designator, name=mpn or value or designator,
            value=value, unique_id=uid_val, symbol_uuid=sym_uuid, device_uuid=dev_uuid, page_uuid=pid, raw=comp_inner,
        )

        wire_ids: list[str] = []
        if add_stubs:
            for pd in pin_defs:
                pnum, net_val = str(pd.get("num") or ""), str(pd.get("net") or "").strip()
                if not pnum or not net_val:
                    continue
                pin_obj, tip = self.doc.get_component_pin_info(comp_id, pnum)
                if pin_obj is not None and tip is not None:
                    dx = -1.0 if pin_obj.x < 0 else 1.0
                    wire_ids.append(self.add_wire([tip, (round(tip[0] + dx * 20.0, 4), round(tip[1], 4))], net_name=net_val, page_uuid=pid))

        return {"component_id": comp_id, "designator": designator, "unique_id": uid_val, "symbol_uuid": sym_uuid, "device_uuid": dev_uuid, "wire_ids": wire_ids}

    def update_component_attrs(
        self, comp_id_or_des: str, attr_updates: dict[str, Any], *, clear_empty: bool = False
    ) -> str:
        """Update/append schematic ATTR records for a component, reusing existing ATTR record IDs when key exists."""
        comp = self.doc.get_component(comp_id_or_des)
        if comp is None:
            raise KeyError(f"Schematic component not found: {comp_id_or_des}")
        pid = comp.page_uuid or self._default_page_uuid
        for k, v in attr_updates.items():
            if v is None or (str(v) == "" and not clear_empty):
                continue
            sval = str(v)
            kstr = str(k)
            if kstr in comp.child_attrs:
                exist_aid, _, exist_inner = comp.child_attrs[kstr]
                new_inner = dict(exist_inner)
                new_inner["value"] = sval
                self._queue_line(self._format_record("ATTR", exist_aid, self._alloc_ticket(pid), new_inner), pid)
                comp.child_attrs[kstr] = (exist_aid, sval, new_inner)
            else:
                new_aid = self._new_id()
                new_inner = self._make_attr_dict(comp.id, kstr, sval, z_index=80, value_visible=False)
                self._queue_line(self._format_record("ATTR", new_aid, self._alloc_ticket(pid), new_inner), pid)
                comp.child_attrs[kstr] = (new_aid, sval, new_inner)
            comp.attrs[kstr] = sval
            if kstr == "Designator":
                comp.designator = sval
                self._allocated_designators.add(sval.strip().upper())
            elif kstr == "Value":
                comp.value = sval
            elif kstr == "Name":
                comp.name = sval
                if comp.is_net_flag and "Global Net Name" not in attr_updates:
                    comp.global_net_name = sval
            elif kstr == "Global Net Name":
                comp.global_net_name = sval
            elif kstr == "Unique ID":
                comp.unique_id = sval
                self._allocated_unique_ids.add(sval)
        return comp.id

    def rename_wire_or_netflag(self, target: str, new_net: str) -> list[str]:
        """Rename a WIRE's NET attr, a NetFlag's Global Net Name/Name, or all matching net objects."""
        updated_ids: list[str] = []
        # 1) Direct wire ID match
        if target in self.doc.wires:
            wg = self.doc.wires[target]
            pid = wg.page_uuid or self._default_page_uuid
            if wg.net_attr_id:
                new_inner = dict(wg.net_attr_raw)
                new_inner["value"] = new_net
                self._queue_line(self._format_record("ATTR", wg.net_attr_id, self._alloc_ticket(pid), new_inner), pid)
                wg.net_attr_raw = new_inner
                updated_ids.append(wg.net_attr_id)
            else:
                aid = self._new_id()
                seg0 = wg.segments[0] if wg.segments else None
                horiz = bool(seg0 and abs(seg0.end_x - seg0.start_x) >= abs(seg0.end_y - seg0.start_y))
                mx = 0.5 * (seg0.start_x + seg0.end_x) if seg0 else 0.0
                my = 0.5 * (seg0.start_y + seg0.end_y) if seg0 else 0.0
                lx = round(round((mx - len(new_net) * 2.5 if horiz else mx + 10.0) / 5.0) * 5.0, 4)
                ly = round(round((my - 12.0 if horiz else my - 5.0) / 5.0) * 5.0, 4)
                new_inner = self._make_attr_dict(wg.id, "NET", new_net, z_index=16, x=lx, y=ly, value_visible=True)
                new_inner["align"] = "LEFT_BOTTOM"
                self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), new_inner), pid)
                wg.net_attr_id, wg.net_attr_raw = aid, new_inner
                updated_ids.append(aid)
            # If the wire had empty net_name and inherited from an attached NetFlag, update attached NetFlags too
            if not wg.net_name:
                for comp in self.doc.components.values():
                    if not comp.is_net_flag:
                        continue
                    nf_pts = list(self.doc.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)]
                    if any(
                        _point_on_segment(nx, ny, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.5)
                        for nx, ny in nf_pts
                        for seg in wg.segments
                    ):
                        self.update_component_attrs(comp.id, {"Global Net Name": new_net, "Name": new_net})
                        updated_ids.append(comp.id)
            wg.net_name = new_net
            wg.resolved_net = new_net
            return updated_ids

        # 2) Direct NetFlag component ID match
        if target in self.doc.components and self.doc.components[target].is_net_flag:
            cid = self.update_component_attrs(target, {"Global Net Name": new_net, "Name": new_net})
            updated_ids.append(cid)
            return updated_ids

        # 3) Match by net name across all WIREs and NetFlags
        for wg in list(self.doc.wires.values()):
            if (wg.net_name and wg.net_name == target) or (wg.resolved_net == target and wg.net_name):
                pid = wg.page_uuid or self._default_page_uuid
                if wg.net_attr_id:
                    new_inner = dict(wg.net_attr_raw)
                    new_inner["value"] = new_net
                    self._queue_line(self._format_record("ATTR", wg.net_attr_id, self._alloc_ticket(pid), new_inner), pid)
                    wg.net_attr_raw = new_inner
                    updated_ids.append(wg.net_attr_id)
                else:
                    aid = self._new_id()
                    new_inner = self._make_attr_dict(wg.id, "NET", new_net, z_index=16, value_visible=True)
                    self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), new_inner), pid)
                    wg.net_attr_id = aid
                    wg.net_attr_raw = new_inner
                    updated_ids.append(aid)
                wg.net_name = new_net
                wg.resolved_net = new_net
            elif wg.resolved_net == target:
                wg.resolved_net = new_net

        for comp in self.doc.components.values():
            if comp.is_net_flag and comp.global_net_name == target:
                self.update_component_attrs(comp.id, {"Global Net Name": new_net, "Name": new_net})
                updated_ids.append(comp.id)
        return updated_ids

    def _find_other_pins_at(
        self, x: float, y: float, exclude_comp_id: str, exclude_pin_id: str, page_uuid: str, tol: float = 0.5
    ) -> list[tuple[SchComponent, SchSymbolPin | None, tuple[float, float]]]:
        hits: list[tuple[SchComponent, SchSymbolPin | None, tuple[float, float]]] = []
        for comp in self.doc.components.values():
            if comp.is_drawing_frame:
                continue
            if page_uuid and comp.page_uuid and comp.page_uuid != page_uuid:
                continue
            sym_pins = self.doc.get_symbol_pins_for_component(comp)
            if sym_pins:
                for pin in sym_pins.values():
                    if comp.id == exclude_comp_id and pin.pin_id == exclude_pin_id:
                        continue
                    px, py = transform_symbol_pin(
                        pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                    )
                    if math.hypot(px - x, py - y) <= tol:
                        hits.append((comp, pin, (px, py)))
            elif comp.is_net_flag and comp.id != exclude_comp_id:
                if math.hypot(comp.x - x, comp.y - y) <= tol:
                    hits.append((comp, None, (comp.x, comp.y)))
        return hits

    def _find_other_pins_on_segment(
        self, seg: SchWireSegment, exclude_comp_id: str, exclude_pin_id: str, page_uuid: str, tol: float = 0.5
    ) -> list[tuple[SchComponent, SchSymbolPin | None, tuple[float, float]]]:
        hits: list[tuple[SchComponent, SchSymbolPin | None, tuple[float, float]]] = []
        for comp in self.doc.components.values():
            if comp.is_drawing_frame:
                continue
            if page_uuid and comp.page_uuid and comp.page_uuid != page_uuid:
                continue
            sym_pins = self.doc.get_symbol_pins_for_component(comp)
            if sym_pins:
                for pin in sym_pins.values():
                    if comp.id == exclude_comp_id and pin.pin_id == exclude_pin_id:
                        continue
                    px, py = transform_symbol_pin(
                        pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                    )
                    if _point_on_segment(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol):
                        hits.append((comp, pin, (px, py)))
            elif comp.is_net_flag and comp.id != exclude_comp_id:
                if _point_on_segment(comp.x, comp.y, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol):
                    hits.append((comp, None, (comp.x, comp.y)))
        return hits

    def _pick_clean_stub_end(
        self,
        px: float,
        py: float,
        out_dx: float,
        out_dy: float,
        exclude_comp_id: str,
        exclude_pin_id: str,
        page_uuid: str,
    ) -> tuple[float, float] | None:
        """Choose a collision-free stub endpoint from `(px, py)` that never crosses other pins or wires."""
        from ..engine.sch_symbol_art import pick_clean_stub_path

        pts = pick_clean_stub_path(
            self.doc, px, py, out_dx, out_dy, exclude_comp_id, exclude_pin_id, page_uuid, allow_l_stub=False,
        )
        return pts[-1] if pts else None

    def remap_pin_net(
        self,
        comp_designator: str,
        pin_number: str,
        old_net: str,
        new_net: str,
    ) -> dict[str, Any]:
        """Reassign a schematic component pin from old_net to new_net across all 3 V3 topologies."""
        comps = self.doc.get_components_by_id_or_des(comp_designator)
        if not comps:
            raise KeyError(f"Schematic component not found: {comp_designator}")
        comp = comps[0]
        pin_obj: SchSymbolPin | None = None
        tip: tuple[float, float] | None = None
        for cand_comp in comps:
            pin_obj, tip = self.doc.get_component_pin_info(cand_comp.id, pin_number)
            if pin_obj is not None and tip is not None:
                comp = cand_comp
                break
        pid = comp.page_uuid or self._default_page_uuid
        if pin_obj is None or tip is None:
            raise KeyError(f"Pin {pin_number!r} not found on component {comp.designator or comp.id}")

        px, py = tip
        out_dx, out_dy = transform_pin_outward_dir(pin_obj, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)

        # Collect all WIRE segments touching (px, py)
        touching_wire_segs: list[tuple[SchWireGroup, SchWireSegment]] = []
        for wg in self.doc.wires.values():
            if pid and wg.page_uuid and wg.page_uuid != pid:
                continue
            for seg in wg.segments:
                if _point_on_segment(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.5):
                    touching_wire_segs.append((wg, seg))

        deleted_line_ids: list[str] = []
        added_wire_ids: list[str] = []
        updated_attr_ids: list[str] = []
        topology = "floating_stub"

        if touching_wire_segs:
            # Check whether this pin sits on a simple single-segment exclusive stub/NetFlag OR a multi-branch/shared wire
            needs_new_stub = False
            for wg, seg in touching_wire_segs:
                if wg.id not in self.doc.wires or not any(s.id == seg.id for s in wg.segments):
                    continue
                other_segs = [s for s in wg.segments if s.id != seg.id]
                # Check if seg touches any other component pins or NetFlags (at endpoints OR along segment body)
                other_hits_on_seg = self._find_other_pins_on_segment(
                    seg, comp.id, pin_obj.pin_id, pid, tol=0.5
                )
                other_netflags = [h for h in other_hits_on_seg if h[0].is_net_flag]
                other_elec_pins = [h for h in other_hits_on_seg if not h[0].is_net_flag]

                is_exclusive_netflag = (
                    len(other_segs) == 0
                    and len(other_netflags) == 1
                    and len(other_elec_pins) == 0
                    and not self._netflag_used_by_other_wires(other_netflags[0][0], wg.id, pid)
                )
                is_exclusive_stub = (
                    len(other_segs) == 0
                    and len(other_netflags) == 0
                    and len(other_elec_pins) == 0
                )

                if is_exclusive_netflag:
                    nf_comp = other_netflags[0][0]
                    self.update_component_attrs(nf_comp.id, {"Global Net Name": new_net, "Name": new_net})
                    wg.resolved_net = new_net
                    updated_attr_ids.append(nf_comp.id)
                    if not needs_new_stub:
                        topology = "exclusive_netflag"
                elif is_exclusive_stub:
                    updated_attr_ids.extend(self.rename_wire_or_netflag(wg.id, new_net))
                    if not needs_new_stub:
                        topology = "exclusive_wire_stub"
                else:
                    # Multi-branch WIRE group or shared segment: detach ONLY this pin's stub LINE via `|||`
                    effective_old_net = (old_net or wg.resolved_net or wg.net_name).strip()
                    self.delete_wire_segment(seg.id, page_uuid=pid)
                    deleted_line_ids.append(seg.id)
                    needs_new_stub = True
                    # Prune any residual corner/stub segments in wg that now touch 0 pins at either open end
                    pruned_any = True
                    while pruned_any and wg.segments:
                        pruned_any = False
                        for rem_s in list(wg.segments):
                            end_a_ok = bool(self._find_other_pins_at(rem_s.start_x, rem_s.start_y, comp.id, pin_obj.pin_id, pid, tol=0.5)) or any(
                                o.id != rem_s.id and (
                                    _point_on_segment(rem_s.start_x, rem_s.start_y, o.start_x, o.start_y, o.end_x, o.end_y, tol=0.5)
                                )
                                for o in wg.segments
                            )
                            end_b_ok = bool(self._find_other_pins_at(rem_s.end_x, rem_s.end_y, comp.id, pin_obj.pin_id, pid, tol=0.5)) or any(
                                o.id != rem_s.id and (
                                    _point_on_segment(rem_s.end_x, rem_s.end_y, o.start_x, o.start_y, o.end_x, o.end_y, tol=0.5)
                                )
                                for o in wg.segments
                            )
                            if (not end_a_ok and not end_b_ok) or (not wg.net_name and (not end_a_ok or not end_b_ok)):
                                self.delete_wire_segment(rem_s.id, page_uuid=pid)
                                deleted_line_ids.append(rem_s.id)
                                pruned_any = True
                    other_segs = list(wg.segments)
                    if not other_segs:
                        self.delete_wire(wg.id)
                    # If wg inherited its net from a NetFlag on the deleted segment, keep remaining segments on effective_old_net
                    if other_segs and not wg.net_name and effective_old_net:
                        still_has_nf = any(
                            self._find_other_pins_on_segment(rem_s, comp.id, pin_obj.pin_id, pid, tol=0.5)
                            for rem_s in other_segs
                        )
                        still_touches_nf = False
                        if still_has_nf:
                            for rem_s in other_segs:
                                if any(
                                    h[0].is_net_flag
                                    for h in self._find_other_pins_on_segment(rem_s, comp.id, pin_obj.pin_id, pid, tol=0.5)
                                ):
                                    still_touches_nf = True
                                    break
                        if not still_touches_nf:
                            updated_attr_ids.extend(self.rename_wire_or_netflag(wg.id, effective_old_net))
                    # Preserve old_net on ALL sibling electrical pins attached to the deleted segment if now disconnected
                    if other_elec_pins and effective_old_net:
                        for sib_comp, sib_pin, (sx, sy) in other_elec_pins:
                            if not self.doc.resolve_net_at_point(sx, sy, page_uuid=pid):
                                if sib_pin is not None:
                                    sdx, sdy = transform_pin_outward_dir(
                                        sib_pin, sib_comp.rotation, sib_comp.is_mirror, y_axis_up=sib_comp.y_axis_up
                                    )
                                else:
                                    sdx, sdy = -out_dx, -out_dy
                                sib_end = self._pick_clean_stub_end(
                                    sx, sy, sdx, sdy, sib_comp.id, sib_pin.pin_id if sib_pin else "", pid
                                )
                                if sib_end is not None:
                                    added_wire_ids.append(self.add_wire([(sx, sy), sib_end], net_name=effective_old_net, page_uuid=pid))
                                elif sib_pin is not None:
                                    updated_attr_ids.append(self._set_pin_net_override(sib_comp, sib_pin, effective_old_net, pid))
                    topology = "multi_branch_wire_split"

            if old_net and old_net.strip().upper() != new_net.strip().upper():
                from ..engine.sch_symbol_art import prune_orphaned_netflags

                old_u = old_net.strip().upper()
                nf_cands = [nf.id for nf in self.doc.components.values() if nf.is_net_flag and (nf.global_net_name or "").strip().upper() == old_u]
                prune_orphaned_netflags(self, nf_cands, migrated_pts=[(px, py)], old_net_u=old_u)
            cur_resolved = self.doc.resolve_net_at_point(px, py, page_uuid=pid).strip()
            if topology == "multi_branch_wire_split" or (needs_new_stub and cur_resolved.upper() != new_net.strip().upper()):
                stub_end = self._pick_clean_stub_end(px, py, out_dx, out_dy, comp.id, pin_obj.pin_id, pid)
                if stub_end is not None:
                    added_wire_ids.append(self.add_wire([(px, py), stub_end], net_name=new_net, page_uuid=pid))
                else:
                    updated_attr_ids.append(self._set_pin_net_override(comp, pin_obj, new_net, pid))
        else:
            # Check direct abutment at (px, py)
            direct_hits = self._find_other_pins_at(px, py, comp.id, pin_obj.pin_id, pid, tol=0.5)
            direct_netflags = [h for h in direct_hits if h[0].is_net_flag]
            direct_elec = [h for h in direct_hits if not h[0].is_net_flag]

            if direct_netflags and not direct_elec:
                nf_comp = direct_netflags[0][0]
                if not self._netflag_used_by_other_wires(nf_comp, "", pid):
                    self.update_component_attrs(nf_comp.id, {"Global Net Name": new_net, "Name": new_net})
                    updated_attr_ids.append(nf_comp.id)
                    topology = "direct_netflag_abutment"
                else:
                    aid = self._set_pin_net_override(comp, pin_obj, new_net, pid)
                    updated_attr_ids.append(aid)
                    topology = "shared_netflag_pin_override"
            elif direct_elec:
                # Direct pin-to-pin abutment: never mutate sibling component; emit pin ATTR override
                aid = self._set_pin_net_override(comp, pin_obj, new_net, pid)
                updated_attr_ids.append(aid)
                topology = "direct_pin_abutment"
            else:
                # Floating pin: attach new isolated WIRE stub with ATTR(NET=new_net)
                stub_end = self._pick_clean_stub_end(px, py, out_dx, out_dy, comp.id, pin_obj.pin_id, pid)
                if stub_end is not None:
                    added_wire_ids.append(self.add_wire([(px, py), stub_end], net_name=new_net, page_uuid=pid))
                else:
                    updated_attr_ids.append(self._set_pin_net_override(comp, pin_obj, new_net, pid))
                topology = "floating_stub"

        return {
            "component_id": comp.id, "designator": comp.designator, "pin_number": pin_number, "pin_id": pin_obj.pin_id,
            "old_net": old_net, "new_net": new_net, "topology": topology,
            "deleted_line_ids": deleted_line_ids, "added_wire_ids": added_wire_ids, "updated_attr_ids": updated_attr_ids,
        }

    def _netflag_used_by_other_wires(self, nf_comp: SchComponent, ignore_wire_id: str, page_uuid: str) -> bool:
        nf_pts = list(self.doc.get_component_pin_tips(nf_comp.id).values()) or [(nf_comp.x, nf_comp.y)]
        for wg in self.doc.wires.values():
            if wg.id == ignore_wire_id:
                continue
            if page_uuid and wg.page_uuid and wg.page_uuid != page_uuid:
                continue
            for seg in wg.segments:
                for nx, ny in nf_pts:
                    if _point_on_segment(nx, ny, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.5):
                        return True
        return False

    def _set_pin_net_override(self, comp: SchComponent, pin: SchSymbolPin, new_net: str, page_uuid: str) -> str:
        existing = comp.pin_attrs.get(pin.pin_id, {}).get("NET")
        if existing:
            aid, _, exist_inner = existing
            new_inner = dict(exist_inner)
            new_inner["value"] = new_net
            self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(page_uuid), new_inner), page_uuid)
            comp.pin_attrs.setdefault(pin.pin_id, {})["NET"] = (aid, new_net, new_inner)
            return aid
        aid = self._new_id()
        parent_pin_id = f"{comp.id}{pin.pin_id}"
        new_inner = self._make_attr_dict(parent_pin_id, "NET", new_net, z_index=80, value_visible=False)
        self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(page_uuid), new_inner), page_uuid)
        comp.pin_attrs.setdefault(pin.pin_id, {})["NET"] = (aid, new_net, new_inner)
        return aid

    def add_module_frame(
        self,
        x: float,
        y: float,
        width: float,
        height: float,
        title: str,
        *,
        stroke_color: str = "#386796",
        title_color: str = "#1e3a5f",
        stroke_style: str = "DASH",
        stroke_width: float = 1.0,
        radius: float = 4.0,
        prefix_slashes: bool = True,
        title_position: str = "top_outside",
        font_size: float = 12.0,
        page_uuid: str | None = None,
    ) -> dict[str, Any]:
        """Draw a clean EasyEDA Pro V3 schematic graphic bounding box (RECT) + readable module title (TEXT).

        Uses strictly schema-validated `RECT` and `TEXT` records (`lceda-pro format validate` = 0 errors, 0 warnings).
        """
        pid = self._target_page(page_uuid)
        x1 = round(min(float(x), float(x) + float(width)), 4)
        x2 = round(max(float(x), float(x) + float(width)), 4)
        y1 = round(min(float(y), float(y) + float(height)), 4)
        y2 = round(max(float(y), float(y) + float(height)), 4)
        if abs(x2 - x1) < 1.0:
            x2 = round(x1 + 100.0, 4)
        if abs(y2 - y1) < 1.0:
            y2 = round(y1 + 80.0, 4)

        raw_title = str(title or "").strip() or "MODULE"
        label_text = raw_title if (not prefix_slashes or raw_title.startswith("//")) else f"// {raw_title}"

        rect_id = self._new_id()
        rect_inner = {
            "groupId": "",
            "locked": False,
            "zIndex": 2,
            "dotX1": x1,
            "dotY1": y1,
            "dotX2": x2,
            "dotY2": y2,
            "radiusX": radius,
            "radiusY": radius,
            "rotation": 0,
            "strokeColor": stroke_color,
            "strokeStyle": stroke_style,
            "fillColor": None,
            "strokeWidth": stroke_width,
            "fillStyle": "NONE",
        }
        self._queue_line(self._format_record("RECT", rect_id, self._alloc_ticket(pid), rect_inner), pid)

        title_id = self._new_id()
        if title_position == "bottom_inside":
            title_x = round(0.5 * (x1 + x2), 4)
            title_y = round(max(y1, y2) - 22.0, 4)
            align_val = "CENTER_BOTTOM"
        else:
            title_x = round(x1 + 8.0, 4)
            title_y = round(y2 + 6.0, 4)
            align_val = "LEFT_BOTTOM"
        text_inner = {
            "groupId": "",
            "locked": False,
            "zIndex": 3,
            "x": title_x,
            "y": title_y,
            "rotation": 0,
            "color": title_color,
            "fillColor": None,
            "fontFamily": None,
            "fontSize": font_size,
            "strikeout": False,
            "underline": False,
            "italic": False,
            "fontWeight": True,
            "align": align_val,
            "value": label_text,
        }
        self._queue_line(self._format_record("TEXT", title_id, self._alloc_ticket(pid), text_inner), pid)

        return {
            "frame_id": rect_id,
            "title_id": title_id,
            "title": label_text,
            "bbox": [x1, y1, x2, y2],
            "page_uuid": pid,
            "record_ids": [rect_id, title_id],
        }

    def add_power_rail_flag(
        self,
        x: float,
        y: float,
        net_name: str,
        is_gnd: bool = False,
        *,
        page_uuid: str | None = None,
        y_down: bool | None = None,
        snap_to_grid: bool = True,
        label_dir: str = "auto",
    ) -> dict[str, Any]:
        """Emit a native 1-pin EasyEDA NetFlag/GND COMPONENT (0 SHOWFLOATING) + readable flag bars & label."""
        from ..engine.sch_symbol_art import build_netflag_symbol_and_device, choose_collision_free_netflag_placement

        pid = self._target_page(page_uuid)
        x0 = round(round(float(x) / 5.0) * 5.0, 4) if snap_to_grid else round(float(x), 4)
        y0 = round(round(float(y) / 5.0) * 5.0, 4) if snap_to_grid else round(float(y), 4)
        net_clean = str(net_name or "").strip() or ("GND" if is_gnd else "VCC")
        pinfo_pg = self.doc.pages.get(pid)
        c_rec = pinfo_pg.compacted_records.get(("CANVAS", "CANVAS")) if pinfo_pg else None
        page_y_up = bool(c_rec and isinstance(c_rec.data, dict) and str(c_rec.data.get("yAxisDirection") or "").strip().lower() == "up")
        eff_y_down = ((not page_y_up) and y0 <= 0.0) if y_down is None else bool(y_down)
        stem_len = 10.0
        if eff_y_down:
            tip_y = round(y0 + stem_len, 4) if is_gnd else round(y0 - stem_len, 4)
            bar_step = 4.0
        else:
            tip_y = round(y0 - stem_len, 4) if is_gnd else round(y0 + stem_len, 4)
            bar_step = -4.0
        lbl_x, lbl_y, lbl_align = choose_collision_free_netflag_placement(
            self.doc, x0, y0, net_clean, bool(is_gnd), eff_y_down, preferred_dir=label_dir, page_uuid=pid,
        )
        stroke_color = "#15803d" if is_gnd else "#cc0000"

        nf_key = (bool(is_gnd), net_clean)
        if nf_key not in self._netflag_uuids:
            sym_uuid, dev_uuid = self._new_id(), self._new_id()
            sym_lines, dev_lines, part_id, sym_meta, dev_meta = build_netflag_symbol_and_device(
                sym_uuid, dev_uuid, net_clean, bool(is_gnd), client=self.doc.client or "rf_pilot",
                fmt_dochead=self._format_dochead, fmt_rec=self._format_record, include_poly=False,
            )
            self._pending_lib_blocks.extend([("SYMBOL", sym_uuid, sym_lines), ("DEVICE", dev_uuid, dev_lines)])
            self._added_lib_uuids.update({("SYMBOL", sym_uuid), ("DEVICE", dev_uuid)})
            self.doc.symbol_meta[sym_uuid] = sym_meta
            self.doc.device_meta[dev_uuid] = dev_meta
            self.doc.symbol_pins[sym_uuid] = {
                "e15": SchSymbolPin("e15", 0.0, 0.0, 10.0, 270.0 if is_gnd else 90.0, "1", "Pin1", "IN", part_id=part_id),
            }
            self._netflag_uuids[nf_key] = (sym_uuid, dev_uuid)
        else:
            sym_uuid, dev_uuid = self._netflag_uuids[nf_key]
            part_id = "pid8a0e77bacb214e"

        comp_id, comp_tk = self._new_id(), self._alloc_ticket(pid)
        self._queue_line(self._format_record("COMPONENT", comp_id, comp_tk, {"partId": part_id, "x": x0, "y": y0, "rotation": 0, "isMirror": False, "attrs": {}, "zIndex": 15}), pid)

        def _nf_attr(aid: str, key: str, val: str, ax: float | None, ay: float | None, vis: bool, zi: int, col: str | None = None, align_v: str = "CENTER_MIDDLE") -> dict[str, Any]:
            d = {"x": ax, "y": ay, "rotation": 0 if ax is not None else None, "color": col, "fontFamily": None, "fontSize": 10.0 if ax is not None else None, "fontWeight": None, "italic": None, "underline": None, "align": align_v if ax is not None else None, "value": val, "keyVisible": False, "valueVisible": vis, "key": key, "fillColor": None, "parentId": comp_id, "zIndex": zi}
            self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), d), pid)
            return d

        sym_aid, dev_aid, net_aid, gnn_aid = self._new_id(), self._new_id(), self._new_id(), self._new_id()
        _nf_attr(sym_aid, "Symbol", sym_uuid, None, None, False, 5)
        _nf_attr(dev_aid, "Device", dev_uuid, None, None, False, 8)
        name_d = _nf_attr(net_aid, "Name", net_clean, lbl_x, lbl_y, True, 16, col=stroke_color, align_v=lbl_align)
        gnn_d = _nf_attr(gnn_aid, "Global Net Name", net_clean, lbl_x, lbl_y, False, 7, align_v=lbl_align)

        graphic_ids: list[str] = []
        bars = [(10.0, tip_y), (6.0, round(tip_y + bar_step, 4)), (2.5, round(tip_y + 2.0 * bar_step, 4))] if is_gnd else [(8.0, tip_y)]
        for half_w, by in bars:
            gid = self._new_id()
            poly_inner = {"groupId": "", "locked": False, "zIndex": 17, "points": [{"x": round(x0 - half_w, 4), "y": by}, {"x": round(x0 + half_w, 4), "y": by}], "closed": False, "strokeColor": stroke_color, "strokeStyle": "SOLID", "fillColor": None, "strokeWidth": 1.5, "fillStyle": "NONE", "startShape": None, "endShape": None}
            self._queue_line(self._format_record("POLY", gid, self._alloc_ticket(pid), poly_inner), pid)
            graphic_ids.append(gid)

        self.doc.components[comp_id] = SchComponent(
            id=comp_id, ticket=comp_tk, x=x0, y=y0, rotation=0.0, is_mirror=False, symbol_uuid=sym_uuid, device_uuid=dev_uuid,
            part_id=part_id, attrs={"Symbol": sym_uuid, "Device": dev_uuid, "Name": net_clean, "Global Net Name": net_clean},
            child_attrs={"Name": (net_aid, net_clean, name_d), "Global Net Name": (gnn_aid, net_clean, gnn_d)},
            is_net_flag=True, global_net_name=net_clean, page_uuid=pid, y_axis_up=page_y_up, raw={"_flag_graphic_ids": graphic_ids},
        )

        return {
            "wire_id": "",
            "component_id": comp_id,
            "line_id": "",
            "net_attr_id": net_aid,
            "net_name": net_clean,
            "is_gnd": bool(is_gnd),
            "origin": (x0, y0),
            "tip": (x0, tip_y),
            "graphic_ids": graphic_ids,
            "page_uuid": pid,
        }

    def shift_drawing_symbol_geometry(
        self, sym_uuid: str, *, dx: float = 0.0, dy: float = 0.0, new_w: float = 0.0, new_h: float = 0.0, is_neg_y: bool = True
    ) -> None:
        """Shift TABLE/PART/RECT/ATTRs inside an existing `Drawing-Symbol` block when enlarging sheet size."""
        recs = self.doc.symbol_records.get(sym_uuid)
        if not recs:
            return
        max_tk = max((r.ticket for r in recs.values()), default=1) + 1
        out_lines = self._pending_symbol_updates.setdefault(sym_uuid, [])
        for rkey, rec in list(recs.items()):
            if rec.data is None or not isinstance(rec.data, dict):
                continue
            d = dict(rec.data)
            changed = False
            if rec.rec_type == "TABLE" and abs(dx) > 0.5:
                d["startX"] = round(float(d.get("startX", 0.0)) + dx, 2)
                d["startY"] = round(float(d.get("startY", 0.0)) + dy, 2)
                changed = True
            elif rec.rec_type == "PART" and isinstance(d.get("BBOX"), list) and len(d["BBOX"]) >= 4 and abs(dx) > 0.5:
                bb = list(d["BBOX"])
                bb[0], bb[2] = round(float(bb[0]) + dx, 2), round(float(bb[2]) + dx, 2)
                d["BBOX"] = bb
                changed = True
            elif rec.rec_type == "ATTR" and d.get("x") is not None and abs(dx) > 0.5:
                if float(d["x"]) >= 400.0:
                    d["x"] = round(float(d["x"]) + dx, 2)
                    changed = True
            elif rec.rec_type == "RECT" and new_w >= 400.0 and new_h >= 300.0:
                x0 = min(float(d.get("dotX1", 0.0)), float(d.get("dotX2", 0.0)))
                y0 = min(float(d.get("dotY1", 0.0)), float(d.get("dotY2", 0.0)))
                x1 = max(float(d.get("dotX1", 0.0)), float(d.get("dotX2", 0.0)))
                y1 = max(float(d.get("dotY1", 0.0)), float(d.get("dotY2", 0.0)))
                if (x1 - x0) >= 400.0 and (y1 - y0) >= 300.0:
                    d["dotX2"] = round(x0 + new_w - 20.0, 2)
                    if is_neg_y:
                        d["dotY1"] = round(y1 - (new_h - 20.0), 2)
                    else:
                        d["dotY2"] = round(y0 + new_h - 20.0, 2)
                    changed = True
            if changed:
                out_lines.append(self._format_record(rec.rec_type, rec.rec_id, max_tk, d))
                rec.data = d
                rec.ticket = max_tk
                max_tk += 1

    def nudge_component(self, comp_id_or_des: str, dx: float, dy: float) -> dict[str, Any]:
        """Translate a schematic component and its visible child ATTRs by `(dx, dy)` (for OVERLAPPIN avoidance)."""
        comp = self.doc.get_component(comp_id_or_des)
        if comp is None:
            raise KeyError(f"Schematic component not found: {comp_id_or_des}")
        pid = comp.page_uuid or self._default_page_uuid
        old_x, old_y = comp.x, comp.y
        comp.x = round(round((comp.x + dx) / 5.0) * 5.0, 4)
        comp.y = round(round(comp.y + dy, 4) / 5.0) * 5.0
        comp.y = round(comp.y, 4)
        adx, ady = comp.x - old_x, comp.y - old_y
        new_raw = dict(comp.raw)
        new_raw["x"] = comp.x
        new_raw["y"] = comp.y
        self._queue_line(self._format_record("COMPONENT", comp.id, self._alloc_ticket(pid), new_raw), pid)
        comp.raw = new_raw
        for k, (aid, sval, ainner) in list(comp.child_attrs.items()):
            if ainner.get("x") is not None and ainner.get("y") is not None:
                na = dict(ainner)
                na["x"] = round(float(na["x"]) + adx, 4)
                na["y"] = round(float(na["y"]) + ady, 4)
                self._queue_line(self._format_record("ATTR", aid, self._alloc_ticket(pid), na), pid)
                comp.child_attrs[k] = (aid, sval, na)
        return {"component_id": comp.id, "designator": comp.designator, "x": comp.x, "y": comp.y}

    def nudge_exclusive_pin_netflag(
        self, comp_id: str, old_pt: tuple[float, float], new_pt: tuple[float, float], dx: float, dy: float
    ) -> bool:
        """Translate an exclusive GND/NetFlag (and add/shift a >=15 mil wire so OVERLAPPIN=0 & CHECKFLOATPIN=0)."""
        from ..engine.sch_symbol_art import nudge_exclusive_pin_netflag_helper

        return nudge_exclusive_pin_netflag_helper(self, comp_id, old_pt, new_pt, dx, dy)

    def split_sch_net_pins(
        self,
        old_net: str,
        branch_pin_groups: dict[str, set[tuple[str, str]]],
        *,
        upstream_net: str = "",
    ) -> dict[str, Any]:
        """Graph-aware batch schematic net split keeping same-net segments intact (`0` dangling pin dots)."""
        from ..engine.sch_symbol_art import compute_sch_net_split_plan, pick_clean_stub_path, prune_orphaned_netflags

        plan = compute_sch_net_split_plan(self.doc, old_net, branch_pin_groups, upstream_net=upstream_net)
        old_net_u = old_net.strip().upper()
        deleted_wires, added_wires, touched_nfs, renamed_pts = [], [], [], []
        edges_by_key: dict[tuple[str, str], list[tuple[tuple[float, float], tuple[float, float], str, str]]] = {}
        for wp in plan["wire_plans"]:
            wg_w = self.doc.wires.get(wp["wire_id"])
            if wg_w is not None:
                touched_nfs.extend(
                    nf.id for nf in self.doc.components.values()
                    if nf.is_net_flag and (not wg_w.page_uuid or not nf.page_uuid or wg_w.page_uuid == nf.page_uuid)
                    and any(_point_on_segment(pt_n[0], pt_n[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=1.5) for pt_n in (list(self.doc.get_component_pin_tips(nf.id).values()) or [(nf.x, nf.y)]) for s in wg_w.segments)
                )
            self.delete_wire(wp["wire_id"])
            deleted_wires.append(wp["wire_id"])
            pid_w = wp["page_uuid"] or self._default_page_uuid
            for p0, p1, tnet in wp["kept_edges"]:
                edges_by_key.setdefault((pid_w, tnet.strip().upper()), []).append((p0, p1, tnet, wp["page_uuid"]))
                if tnet.strip().upper() != old_net_u:
                    renamed_pts.extend([p0, p1])
        for edge_list in edges_by_key.values():
            par = list(range(len(edge_list)))
            def _uf_find(x: int, p: list[int] = par) -> int:
                while p[x] != x:
                    p[x] = p[p[x]]
                    x = p[x]
                return x
            for i in range(len(edge_list)):
                a0, a1 = edge_list[i][0], edge_list[i][1]
                for j in range(i + 1, len(edge_list)):
                    b0, b1 = edge_list[j][0], edge_list[j][1]
                    if (
                        any(_point_on_segment(px, py, b0[0], b0[1], b1[0], b1[1], tol=0.25) for px, py in (a0, a1))
                        or any(_point_on_segment(qx, qy, a0[0], a0[1], a1[0], a1[1], tol=0.25) for qx, qy in (b0, b1))
                    ):
                        par[_uf_find(i)] = _uf_find(j)
            islands: dict[int, list[int]] = {}
            for i in range(len(edge_list)):
                islands.setdefault(_uf_find(i), []).append(i)
            for idxs in islands.values():
                best_i = max(
                    idxs,
                    key=lambda idx: (
                        1 if abs(edge_list[idx][1][0] - edge_list[idx][0][0]) >= abs(edge_list[idx][1][1] - edge_list[idx][0][1]) else 0,
                        round(math.hypot(edge_list[idx][1][0] - edge_list[idx][0][0], edge_list[idx][1][1] - edge_list[idx][0][1]), 3),
                    ),
                )
                for idx in idxs:
                    p0, p1, tnet, pid_e = edge_list[idx]
                    wid = self.add_wire([p0, p1], net_name=(tnet if idx == best_i else ""), page_uuid=pid_e, snap_grid=False)
                    if wid in self.doc.wires and tnet:
                        self.doc.wires[wid].resolved_net = tnet
                    added_wires.append(wid)
        migrated_pts = [pt for _c, _p, pt, tn in plan["stub_pins"] if tn.strip().upper() != old_net_u] + renamed_pts
        prune_orphaned_netflags(self, touched_nfs, migrated_pts=migrated_pts, old_net_u=old_net_u)
        for comp, pin, pt, tnet in plan["stub_pins"]:
            pid = comp.page_uuid or self._default_page_uuid
            if self.doc.resolve_net_at_point(pt[0], pt[1], page_uuid=pid).strip().upper() == tnet.strip().upper():
                continue
            odx, ody = transform_pin_outward_dir(pin, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
            tclean = str(tnet or "").strip()
            stub_pts = pick_clean_stub_path(self.doc, pt[0], pt[1], odx, ody, comp.id, pin.pin_id, pid, net_name=tclean, allow_l_stub=True)
            if stub_pts is not None:
                wid_s = self.add_wire(stub_pts, net_name=tnet, page_uuid=pid)
                added_wires.append(wid_s)
                wg_s = self.doc.wires.get(wid_s)
                end_pt = (wg_s.segments[-1].end_x, wg_s.segments[-1].end_y) if (wg_s and wg_s.segments) else stub_pts[-1]
                prev_pt = (wg_s.segments[-1].start_x, wg_s.segments[-1].start_y) if (wg_s and wg_s.segments) else stub_pts[-2]
                if tclean and not tclean.startswith("$") and not self._find_other_pins_at(end_pt[0], end_pt[1], comp.id, pin.pin_id, pid, tol=1.0):
                    sdx, sdy = end_pt[0] - prev_pt[0], end_pt[1] - prev_pt[1]
                    ldir = "left" if (abs(sdx) >= abs(sdy) and sdx < -1.0) else ("right" if (abs(sdx) >= abs(sdy) and sdx > 1.0) else "auto")
                    self.add_power_rail_flag(
                        end_pt[0], end_pt[1], tclean, is_gnd=is_ground_net_name(tclean), page_uuid=pid, snap_to_grid=False, label_dir=ldir,
                    )
            else:
                self._set_pin_net_override(comp, pin, tnet, pid)
        return {"deleted_wires": deleted_wires, "added_wires": added_wires}

    def clear_pin_no_connect(
        self, comp_id: str, pin_id: str, tip_xy: tuple[float, float] | None = None, page_uuid: str | None = None
    ) -> list[str]:
        """Delete/tombstone any `NO_CONNECT` (`X`) ATTR on a component pin or within 2 mil of `tip_xy`."""
        pid = self._target_page(page_uuid)
        removed: list[str] = []
        comp = self.doc.components.get(comp_id)
        if comp is not None:
            nc = comp.pin_attrs.get(pin_id, {}).pop("NO_CONNECT", None)
            if nc is not None:
                self._queue_line(self._format_record("ATTR", nc[0], self._alloc_ticket(pid), None), pid)
                removed.append(nc[0])
        pinfo = self.doc.pages.get(pid)
        if pinfo is not None:
            valid_pids = {f"{comp_id}-{pin_id}", f"{comp_id}{pin_id}"}
            for rkey, rec in list(pinfo.compacted_records.items()):
                if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and str(rec.data.get("key") or "") == "NO_CONNECT":
                    par = str(rec.data.get("parentId") or "")
                    near_tip = (
                        tip_xy is not None and rec.data.get("x") is not None and rec.data.get("y") is not None
                        and math.hypot(float(rec.data["x"]) - tip_xy[0], float(rec.data["y"]) - tip_xy[1]) <= 2.5
                    )
                    if par in valid_pids or near_tip:
                        self._queue_line(self._format_record("ATTR", rec.rec_id, self._alloc_ticket(pid), None), pid)
                        pinfo.compacted_records.pop(rkey, None)
                        if rec.rec_id not in removed:
                            removed.append(rec.rec_id)
        return removed

    def ensure_anon_core_wire_labeled(self, net_name: str, pin_pairs: list[tuple[str, str]]) -> list[str]:
        """Ensure an existing anonymous (`$*`/unnamed) core WIRE touching `pin_pairs` carries a visible NET label."""
        nclean = str(net_name or "").strip()
        if not nclean or not pin_pairs:
            return []
        nu, touched_wids = nclean.upper(), []
        for des, pnum in pin_pairs:
            pobj, tip = self.doc.get_component_pin_info(des, str(pnum))
            comp = self.doc.get_component(des)
            if pobj is None or tip is None or comp is None:
                continue
            pid = comp.page_uuid or self._default_page_uuid
            for wg in list(self.doc.wires.values()):
                if pid and wg.page_uuid and wg.page_uuid != pid:
                    continue
                if any(_point_on_segment(tip[0], tip[1], s.start_x, s.start_y, s.end_x, s.end_y, tol=0.6) for s in wg.segments):
                    if (wg.resolved_net or wg.net_name or "").strip().upper() == nu and (wg.net_attr_id or not (wg.net_name or "").strip()):
                        return []
                    if not (wg.net_name or "").strip():
                        touched_wids.extend(self.rename_wire_or_netflag(wg.id, nclean))
                        return touched_wids
        for des, pnum in pin_pairs:
            pobj, tip = self.doc.get_component_pin_info(des, str(pnum))
            comp = self.doc.get_component(des)
            if pobj is not None and tip is not None and comp is not None:
                pid = comp.page_uuid or self._default_page_uuid
                odx, ody = transform_pin_outward_dir(pobj, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up)
                end_pt = self._pick_clean_stub_end(tip[0], tip[1], odx, ody, comp.id, pobj.pin_id, pid)
                if end_pt is not None:
                    touched_wids.append(self.add_wire([tip, end_pt], net_name=nclean, page_uuid=pid))
                    return touched_wids
        return touched_wids

    @property
    def pending_count(self) -> int:
        lib_lines = sum(len(blk[2]) for blk in self._pending_lib_blocks)
        sym_upd = sum(len(v) for v in self._pending_symbol_updates.values())
        page_lines = sum(len(v) for v in self._pending_by_page.values())
        return lib_lines + sym_upd + page_lines

    def apply_to_lines(self, raw_lines: list[str]) -> list[str]:
        """Insert pending SYMBOL/DEVICE blocks and append SCH_PAGE records cleanly (closing `|` guard)."""
        if not self._pending_lib_blocks and not self._pending_symbol_updates and not self._pending_by_page:
            return list(raw_lines)

        # Discover existing (docType, uuid) blocks and SCH_PAGE ranges dynamically in raw_lines
        existing_lib_keys: set[tuple[str, str]] = set()
        page_ranges: list[tuple[str, int, int]] = []  # (uuid, start_idx, end_idx)
        sym_end_map: dict[str, int] = {}
        cur_type = ""
        cur_uuid = ""
        cur_start: int | None = None

        for idx, line in enumerate(raw_lines):
            parsed = parse_epcb2_line(line)
            if parsed is None:
                continue
            outer, inner = parsed
            if str(outer.get("type", "")) == "DOCHEAD":
                if cur_start is not None:
                    if cur_type in ("SCH_PAGE", "SCHEMATIC"):
                        page_ranges.append((cur_uuid, cur_start, idx))
                    elif cur_type == "SYMBOL" and cur_uuid:
                        sym_end_map[cur_uuid] = idx
                    cur_start = None
                if isinstance(inner, dict):
                    cur_type = str(inner.get("docType", ""))
                    cur_uuid = str(inner.get("uuid", ""))
                    if cur_type in ("SYMBOL", "DEVICE", "FOOTPRINT") and cur_uuid:
                        existing_lib_keys.add((cur_type, cur_uuid))
                    if cur_type in ("SCH_PAGE", "SCHEMATIC", "SYMBOL"):
                        cur_start = idx
        if cur_start is not None:
            if cur_type in ("SCH_PAGE", "SCHEMATIC"):
                page_ranges.append((cur_uuid, cur_start, len(raw_lines)))
            elif cur_type == "SYMBOL" and cur_uuid:
                sym_end_map[cur_uuid] = len(raw_lines)

        lines_out = list(raw_lines)

        # Build insertion map: line_index -> lines to insert BEFORE that index
        # 1) Library blocks before the first SCH_PAGE (or at end if no SCH_PAGE)
        first_sch_start = page_ranges[0][1] if page_ranges else len(lines_out)
        lib_insert_lines: list[str] = []
        for dtype, duuid, blk_lines in self._pending_lib_blocks:
            if (dtype, duuid) not in existing_lib_keys:
                lib_insert_lines.extend(blk_lines)
                existing_lib_keys.add((dtype, duuid))

        # 2) Append per-page & per-symbol records at each block's end_idx
        page_end_map: dict[str, int] = {puuid: pend for puuid, _, pend in page_ranges}
        appends_by_idx: dict[int, list[str]] = {}
        for suuid, sup_lines in self._pending_symbol_updates.items():
            if sup_lines and suuid in sym_end_map:
                appends_by_idx.setdefault(sym_end_map[suuid], []).extend(sup_lines)
        for puuid, pending in self._pending_by_page.items():
            if not pending:
                continue
            target_idx = page_end_map.get(puuid)
            if target_idx is None and page_ranges:
                target_idx = page_ranges[0][2]
            if target_idx is None:
                target_idx = len(lines_out)
            appends_by_idx.setdefault(target_idx, []).extend(pending)

        # Apply from highest index to lowest so earlier indices stay valid (adjusting first_sch_start if needed)
        ops: list[tuple[int, list[str]]] = sorted(appends_by_idx.items(), key=lambda kv: kv[0], reverse=True)
        for ins_idx, ins_lines in ops:
            if ins_idx <= first_sch_start:
                first_sch_start += len(ins_lines)

        for ins_idx, ins_lines in ops:
            if ins_idx > 0:
                # Trim trailing blank lines right before ins_idx and enforce closing `|`
                k = ins_idx - 1
                while k >= 0 and not lines_out[k].strip():
                    k -= 1
                if k >= 0:
                    prev_ln = lines_out[k].rstrip()
                    if (prev_ln.endswith("||") and not prev_ln.endswith("|||")) or (prev_ln and not prev_ln.endswith("|")):
                        lines_out[k] = prev_ln + "|"
            lines_out = lines_out[:ins_idx] + ins_lines + lines_out[ins_idx:]

        if lib_insert_lines:
            if first_sch_start > 0:
                k = first_sch_start - 1
                while k >= 0 and not lines_out[k].strip():
                    k -= 1
                if k >= 0:
                    prev_ln = lines_out[k].rstrip()
                    if (prev_ln.endswith("||") and not prev_ln.endswith("|||")) or (prev_ln and not prev_ln.endswith("|")):
                        lines_out[k] = prev_ln + "|"
            lines_out = lines_out[:first_sch_start] + lib_insert_lines + lines_out[first_sch_start:]

        return lines_out

    def write_to_file(self, output_path: str | Path) -> Path:
        """Write patched schematic lines to output_path with strict LF line endings."""
        out_p = Path(output_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        raw_lines = _read_sch_source_lines(self.doc.source_path)
        patched_lines = self.apply_to_lines(raw_lines)
        with out_p.open("w", encoding="utf-8", newline="\n") as f:
            f.write("\n".join(patched_lines) + "\n")
        return out_p
