"""Multi-board EasyEDA Pro (.epro2 / .epru) board discovery & per-board isolation helpers.

Real-world EasyEDA Pro `.epro2` / `.epru` archives frequently contain multiple
independent `BOARD` / `SCH` / `SCH_PAGE` / `PCB` documents in one `first.epru`
ticket stream. Without per-board isolation, flattening all `PCB` blocks into a
single `PcbDocument` collides primitive IDs (`e1`, `e2`, ...) and scrambles
designators, coordinates, and anonymous nets across unrelated sub-boards.
"""

from __future__ import annotations

import json
import re
import zipfile
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any


@dataclass
class ProjectBoardInfo:
    """Metadata describing one logical board (`BOARD` + paired `PCB` + `SCH_PAGE`s) inside an archive."""

    board_uuid: str
    board_title: str
    pcb_uuid: str
    pcb_title: str
    sch_uuids: list[str] = field(default_factory=list)
    sch_titles: list[str] = field(default_factory=list)
    sch_page_uuids: list[str] = field(default_factory=list)
    component_count: int = 0
    line_count: int = 0
    via_count: int = 0
    is_empty: bool = False

    @property
    def display_name(self) -> str:
        pcb = (self.pcb_title or self.board_title or self.pcb_uuid[:8] or "PCB").strip()
        sch = (self.sch_titles[0] if self.sch_titles else "").strip()
        if sch and sch.lower() != pcb.lower():
            return f"{pcb}_{sch}"
        return pcb

    @property
    def safe_slug(self) -> str:
        slug = re.sub(r"[^A-Za-z0-9_.-]+", "_", self.display_name.replace("#", "_sharp")).strip("_")
        return slug or (self.pcb_uuid[:8] or "board")

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["display_name"] = self.display_name
        d["safe_slug"] = self.safe_slug
        return d


def _parse_v3_line_fast(raw_line: str) -> tuple[dict[str, Any], dict[str, Any] | None] | None:
    s = raw_line.strip()
    if not s or "||" not in s:
        return None
    sep = s.find("||")
    outer_str = s[:sep]
    inner_str = s[sep + 2 :].rstrip("|").strip()
    try:
        outer = json.loads(outer_str)
    except json.JSONDecodeError:
        return None
    if not isinstance(outer, dict):
        return None
    if not inner_str or inner_str == '""':
        return outer, None
    try:
        inner = json.loads(inner_str)
    except json.JSONDecodeError:
        return outer, None
    return outer, (inner if isinstance(inner, dict) else None)


def _read_epru_lines(project_path: str | Path) -> list[str]:
    p = Path(project_path)
    if p.is_dir():
        for ext in ("*.epcb2", "*.epru", "*.epro2"):
            hits = sorted(p.rglob(ext))
            if hits:
                p = hits[0]
                break
    if p.suffix.lower() == ".epro2" or (p.is_file() and zipfile.is_zipfile(p)):
        with zipfile.ZipFile(p, "r") as zf:
            names = zf.namelist()
            target = next(
                (n for n in names if n.lower().endswith(".epru")),
                next((n for n in names if n.lower().endswith(".epcb2")), None),
            )
            if not target:
                return []
            return zf.read(target).decode("utf-8", errors="replace").splitlines()
    if p.is_file():
        return p.read_text(encoding="utf-8", errors="replace").splitlines()
    return []


def inspect_project_boards(raw_lines: list[str]) -> list[ProjectBoardInfo]:
    """Extract all `PCB` documents and their linked `BOARD` / `SCH` / `SCH_PAGE` UUIDs from V3 lines."""
    boards_meta: dict[str, tuple[int, dict[str, Any]]] = {}
    schs_meta: dict[str, tuple[int, dict[str, Any]]] = {}
    sch_pages_meta: dict[str, tuple[int, dict[str, Any]]] = {}
    pcbs_meta: dict[str, tuple[int, dict[str, Any]]] = {}
    pcb_order: list[str] = []
    pcb_recs: dict[str, dict[tuple[str, str], tuple[int, bool]]] = {}

    cur_type = ""
    cur_uuid = ""
    for raw_line in raw_lines:
        # Fast pre-filter: only parse DOCHEAD, META, or PCB COMPONENT/LINE/VIA records
        if (
            '"DOCHEAD"' not in raw_line[:40]
            and '"META"' not in raw_line[:40]
            and not (cur_type == "PCB" and any(k in raw_line[:40] for k in ('"COMPONENT"', '"LINE"', '"VIA"')))
        ):
            continue
        parsed = _parse_v3_line_fast(raw_line)
        if parsed is None:
            continue
        outer, inner = parsed
        rtype = str(outer.get("type") or "")
        if rtype == "DOCHEAD":
            if isinstance(inner, dict):
                cur_type = str(inner.get("docType") or "")
                cur_uuid = str(inner.get("uuid") or "")
                if cur_type == "PCB" and cur_uuid and cur_uuid not in pcb_recs:
                    pcb_order.append(cur_uuid)
                    pcb_recs[cur_uuid] = {}
            else:
                cur_type, cur_uuid = "", ""
            continue

        if not cur_uuid:
            continue
        ticket = int(outer.get("ticket", 0) or 0)

        if rtype == "META" and isinstance(inner, dict):
            bucket = (
                boards_meta if cur_type == "BOARD"
                else schs_meta if cur_type == "SCH"
                else sch_pages_meta if cur_type in ("SCH_PAGE", "SCHEMATIC")
                else pcbs_meta if cur_type == "PCB"
                else None
            )
            if bucket is not None:
                prev = bucket.get(cur_uuid)
                if prev is None or ticket >= prev[0]:
                    bucket[cur_uuid] = (ticket, inner)
        elif cur_type == "PCB" and rtype in ("COMPONENT", "LINE", "VIA"):
            rec_id = str(outer.get("id") or rtype)
            key = (rtype, rec_id)
            rec_map = pcb_recs.setdefault(cur_uuid, {})
            prev_r = rec_map.get(key)
            if prev_r is None or ticket >= prev_r[0]:
                rec_map[key] = (ticket, inner is not None)

    if not pcb_order:
        return []

    schs_by_board: dict[str, list[tuple[str, str]]] = {}
    for suid, (_, smeta) in schs_meta.items():
        b_id = str(smeta.get("board") or "")
        if b_id:
            schs_by_board.setdefault(b_id, []).append((suid, str(smeta.get("title") or "")))

    pages_by_sch: dict[str, list[tuple[int, str]]] = {}
    for puid, (_, pmeta) in sch_pages_meta.items():
        s_id = str(pmeta.get("schematic") or "")
        z_idx = int(pmeta.get("zIndex") or 0)
        if s_id:
            pages_by_sch.setdefault(s_id, []).append((z_idx, puid))

    out: list[ProjectBoardInfo] = []
    for p_uuid in pcb_order:
        pmeta = pcbs_meta.get(p_uuid, (0, {}))[1]
        b_uuid = str(pmeta.get("board") or "")
        bmeta = boards_meta.get(b_uuid, (0, {}))[1] if b_uuid else {}
        p_title = str(pmeta.get("title") or bmeta.get("title") or "").strip()
        b_title = str(bmeta.get("title") or p_title).strip()

        linked_schs = sorted(schs_by_board.get(b_uuid, []), key=lambda t: (t[1], t[0])) if b_uuid else []
        sch_uuids = [s[0] for s in linked_schs]
        sch_titles = [s[1] for s in linked_schs if s[1]]
        page_uuids: list[str] = []
        for s_id in sch_uuids:
            for _, pg_id in sorted(pages_by_sch.get(s_id, [])):
                if pg_id not in page_uuids:
                    page_uuids.append(pg_id)

        rec_map = pcb_recs.get(p_uuid, {})
        comp_cnt = sum(1 for (rt, _), (_, alive) in rec_map.items() if alive and rt == "COMPONENT")
        line_cnt = sum(1 for (rt, _), (_, alive) in rec_map.items() if alive and rt == "LINE")
        via_cnt = sum(1 for (rt, _), (_, alive) in rec_map.items() if alive and rt == "VIA")
        out.append(
            ProjectBoardInfo(
                board_uuid=b_uuid,
                board_title=b_title,
                pcb_uuid=p_uuid,
                pcb_title=p_title,
                sch_uuids=sch_uuids,
                sch_titles=sch_titles,
                sch_page_uuids=page_uuids,
                component_count=comp_cnt,
                line_count=line_cnt,
                via_count=via_cnt,
                is_empty=(comp_cnt == 0 and line_cnt == 0),
            )
        )

    def _sort_key(b: ProjectBoardInfo) -> tuple[int, int, str]:
        m = re.match(r"^([A-Za-z_]+)(\d+)(.*)$", b.pcb_title or "")
        if b.is_empty:
            return (3, 99999, b.pcb_title.lower())
        if b.line_count == 0:
            return (2, int(m.group(2)) if m else 0, b.pcb_title.lower())
        if m:
            return (0, int(m.group(2)), b.pcb_title.lower())
        return (1, 0, b.pcb_title.lower())

    out.sort(key=_sort_key)
    return out


def list_boards_in_project(project_path: str | Path) -> list[ProjectBoardInfo]:
    """List all PCB boards found in an `.epro2`, `.epru`, `.epcb2`, or `.eprj3` project."""
    return inspect_project_boards(_read_epru_lines(project_path))


def select_target_board(
    boards: list[ProjectBoardInfo],
    *,
    board_uuid: str | None = None,
    board_name: str | None = None,
) -> ProjectBoardInfo | None:
    """Select one board from `boards` by UUID, title/slug, or default primary populated board."""
    if not boards:
        return None
    if board_uuid:
        bu = board_uuid.strip()
        for b in boards:
            if b.board_uuid == bu or b.pcb_uuid == bu:
                return b
        avail = ", ".join(f"{b.display_name}(pcb={b.pcb_uuid})" for b in boards)
        raise ValueError(f"Board UUID '{board_uuid}' not found. Available boards: {avail}")
    if board_name:
        bn = board_name.strip().lower()
        # Pass 1: exact match on PCB title / display_name / safe_slug (highest precedence)
        for b in boards:
            if bn in {b.pcb_title.lower(), b.display_name.lower(), b.safe_slug.lower()}:
                return b
        # Pass 2: exact match on parent BOARD title or paired schematic title
        for b in boards:
            if bn in {b.board_title.lower(), *(s.lower() for s in b.sch_titles)}:
                return b
        # Pass 3: substring match
        for b in boards:
            if bn in b.display_name.lower() or bn in b.pcb_title.lower() or bn in b.board_title.lower():
                return b
        avail = ", ".join(b.display_name for b in boards)
        raise ValueError(f"Board '{board_name}' not found. Available boards: {avail}")

    non_empty = [b for b in boards if not b.is_empty]
    if not non_empty:
        return boards[0]
    routed = [b for b in non_empty if b.line_count > 0]
    pool = routed or non_empty
    return max(pool, key=lambda b: (b.line_count > 0, b.component_count + b.line_count, b.component_count))
