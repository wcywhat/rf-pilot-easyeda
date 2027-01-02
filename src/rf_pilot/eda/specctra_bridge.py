"""Deterministic Specctra `.dsn`/`.ses` bridge and optional Freerouting CLI adapter."""

from __future__ import annotations

from collections import defaultdict
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
from typing import Any, Iterable, Sequence

from shapely.geometry import Polygon, box as shapely_box

from ..engine.outline_geom import build_board_outline_polygon
from ..eprj3.geometry import arc_to_linestring, is_ground_net_name, parse_complex_polygon
from ..eprj3.pcb_patcher import SafeEpcb2Patcher
from ..eprj3.pcb_reader import ComponentPrimitive, PadPrimitive, PcbDocument, pad_belongs_to_comp_id

__all__ = [
    "detect_freerouting_command", "detect_auto_locked_nets", "tokenize_sexpr", "parse_sexpr",
    "export_epcb2_to_specctra_dsn", "parse_specctra_ses_text", "parse_specctra_ses",
    "import_specctra_ses_to_patcher", "route_nets_with_freerouting",
]

_DSN_RES, _VIA_DIA_MIL, _VIA_HOLE_MIL = 10, 23.622, 11.811
_UNIT_TO_MIL = {
    "mil": 1.0, "mils": 1.0, "um": 1.0 / 25.4, "micron": 1.0 / 25.4,
    "micrometer": 1.0 / 25.4, "mm": 1000.0 / 25.4, "cm": 10000.0 / 25.4, "inch": 1000.0, "in": 1000.0,
}
_RF_RE = re.compile(r"(?:^|[_\-\+\s/])(RF|RF\d+|RFIN|RFOUT|ANT|ANT\d+|LNA|PA_OUT|SMA|UFL|COAX|LO|IF_RF|50OHM|50R)(?:$|[_\-\+\s/\d])", re.I)
_DIFF_RE = re.compile(r"(?:^|[_\-\+\s/])(DIFF\w*|USB_?D[PMN]|D[PM]|LVDS\w*|HDMI\w*|MIPI\w*|PCIE\w*|SATA\w*|CAN[_\-]?[HL]|RS485[_\-]?[AB])(?:$|[_\-\+\s/\d])", re.I)
_PWR_RE = re.compile(
    r"^(?:[+\-]?P?\d+(?:V\d*|\.\d+V)(?:[_\-][A-Za-z0-9_.\-]+)*|"
    r"(?:A|D|P|I|O)?V(?:CC|DD|BUS|BAT|IN|OUT|SYS|REF|PP|EE|REG)(?:[_\-]?[A-Za-z0-9_.\-]+)*|"
    r"(?:PWR|POWER)(?:[_\-]?[A-Za-z0-9_.\-]+)*|SW|LX|BUCK[_\-][\w.\-]+|LDO[_\-][\w.\-]+|REG[_\-][\w.\-]+)$",
    re.I,
)
_IDENT_RE, _PINREF_RE, _PLANE_RE = re.compile(r"^[A-Za-z0-9_]+$"), re.compile(r"^[A-Za-z0-9_.-]+$"), re.compile(r"(GND|PWR|POWER|PLANE|VCC|VDD)", re.I)


def _det(ok: bool, cmd: list[str], mode: str, reason: str) -> dict[str, Any]:
    return {"available": ok, "command": cmd, "mode": mode, "reason": reason}


def detect_freerouting_command(explicit_cmd: Sequence[str] | str | None = None) -> dict[str, Any]:
    """Detect an installed Freerouting binary or runnable Java JAR without side effects."""
    if explicit_cmd is not None:
        if isinstance(explicit_cmd, str):
            raw = explicit_cmd.strip()
            if not raw:
                return _det(False, [], "unavailable", "Empty explicit Freerouting command")
            p = Path(raw).expanduser()
            if p.suffix.lower() == ".jar":
                jb = shutil.which("java")
                return _det(True, [jb, "-jar", str(p)], "java_jar", f"Explicit JAR: {p}") if (p.is_file() and jb) else _det(False, [], "unavailable", f"Explicit JAR unusable (exists={p.is_file()}, java={bool(jb)})")
            res = str(p) if p.is_file() else shutil.which(raw)
            return _det(True, [res], "binary", f"Explicit binary: {res}") if res else _det(False, [], "unavailable", f"Explicit binary not found: {raw}")
        cmds = [str(x) for x in explicit_cmd if str(x).strip()]
        return _det(True, cmds, "binary", f"Explicit command override: {cmds[0]}") if cmds else _det(False, [], "unavailable", "Empty explicit command list")

    notes: list[str] = []
    env_bin = os.environ.get("FREEROUTING_BIN", "").strip()
    if env_bin:
        bp = Path(env_bin).expanduser()
        found = str(bp) if bp.is_file() else shutil.which(env_bin)
        if found:
            return _det(True, [found], "binary", f"FREEROUTING_BIN={found}")
        notes.append(f"FREEROUTING_BIN not found ({env_bin})")
    which_bin = shutil.which("freerouting")
    if which_bin:
        return _det(True, [which_bin], "binary", f"PATH binary: {which_bin}")

    jars: list[Path] = []
    env_jar = os.environ.get("FREEROUTING_JAR", "").strip()
    if env_jar:
        jp = Path(env_jar).expanduser()
        jars.append(jp) if jp.is_file() else notes.append(f"FREEROUTING_JAR not found ({env_jar})")
    for tdir in (Path.home() / ".rfpilot" / "tools", Path.home() / ".rf_pilot" / "tools"):
        if tdir.is_dir():
            jars.extend(sorted(tdir.glob("freerouting*.jar"), reverse=True))
    if jars:
        jb = shutil.which("java")
        return _det(True, [jb, "-jar", str(jars[0])], "java_jar", f"Java JAR: {jars[0]}") if jb else _det(False, [], "unavailable", f"Found Freerouting JAR ({jars[0]}) but 'java' runtime missing")
    return _det(False, [], "unavailable", f"Freerouting unavailable ({'; '.join(notes) if notes else 'checked FREEROUTING_BIN, PATH, FREEROUTING_JAR, ~/.rfpilot/tools/freerouting*.jar'})")


def _collect_doc_nets(doc: PcbDocument) -> dict[str, str]:
    canon: dict[str, str] = {}
    for raw in (
        *(p.net_name for p in doc.pads.values()), *(ln.net_name for ln in doc.lines.values()),
        *(a.net_name for a in doc.arcs.values()), *(v.net_name for v in doc.vias.values()),
        *(pr.net_name for pr in doc.pours.values()), *doc.net_types.keys(),
        *(n for pm in doc.component_pin_nets.values() for n in pm.values()),
    ):
        s = (raw or "").strip()
        if s:
            canon.setdefault(s.upper(), s)
    return canon


def detect_auto_locked_nets(
    doc: PcbDocument, *, locked_nets: Iterable[str] | None = None,
    unlocked_nets: Iterable[str] | None = None, auto_lock_rf_diff_power_gnd: bool = True,
) -> set[str]:
    """Compute canonical protected nets (RF, diff pairs, power rails, GND, locked copper, user locks)."""
    canon = _collect_doc_nets(doc)
    locked_u: set[str] = set()
    if auto_lock_rf_diff_power_gnd:
        upper_all = set(canon.keys())
        for net in upper_all:
            for ps, ns in (("_P", "_N"), ("_DP", "_DM"), ("_DP", "_DN"), ("+", "-"), ("_H", "_L"), ("TXP", "TXN"), ("RXP", "RXN"), ("CLKP", "CLKN"), ("CANH", "CANL")):
                if len(net) > len(ps) and net.endswith(ps) and not _PWR_RE.match(net) and (net[: -len(ps)] + ns) in upper_all:
                    locked_u.update((net, net[: -len(ps)] + ns))
        for rec in doc.compacted_records.values():
            if rec.rec_type == "NET" and isinstance(rec.data, dict) and rec.data.get("differentialName"):
                m = re.search(r'"NET"\s*,\s*"([^"]+)"', str(rec.rec_id))
                if m:
                    locked_u.add(m.group(1).strip().upper())
        for nu, name in canon.items():
            nt = (doc.net_types.get(name) or "").upper()
            if is_ground_net_name(name) or _RF_RE.search(name) or _DIFF_RE.search(name) or _PWR_RE.match(name) or any(k in nt for k in ("RF", "DIFF", "POWER", "PWR", "GND")):
                locked_u.add(nu)
        for prim in (*doc.lines.values(), *doc.arcs.values(), *doc.vias.values()):
            if prim.locked and prim.net_name.strip():
                locked_u.add(prim.net_name.strip().upper())
    extra_u: dict[str, str] = {}
    for item in locked_nets or ():
        s = str(item or "").strip()
        if s:
            locked_u.add(s.upper())
            extra_u.setdefault(s.upper(), s)
    locked_u -= {str(x).strip().upper() for x in (unlocked_nets or ()) if str(x or "").strip()}
    return {canon.get(u, extra_u.get(u, u)) for u in locked_u}


def tokenize_sexpr(text: str) -> list[str]:
    """Tokenize Specctra `.dsn`/`.ses` S-expressions (quotes, escapes, negative numbers, comments)."""
    tokens: list[str] = []
    n, i = len(text), 0
    while i < n:
        ch = text[i]
        if ch in " \t\r\n":
            i += 1
        elif ch == ";" or (ch == "#" and (i == 0 or text[i - 1] in " \t\r\n(")):
            nl = text.find("\n", i)
            i = n if nl == -1 else nl + 1
        elif ch in "()":
            tokens.append(ch)
            i += 1
        elif tokens and tokens[-1].lower() == "string_quote" and ch in ('"', "'"):
            tokens.append(ch)
            i += 1
        elif ch == '"':
            i += 1
            buf: list[str] = []
            while i < n and text[i] != '"':
                if text[i] == "\\" and i + 1 < n and text[i + 1] in ('"', "\\"):
                    buf.append(text[i + 1])
                    i += 2
                else:
                    buf.append(text[i])
                    i += 1
            if i >= n:
                raise ValueError("Unterminated quoted string in Specctra S-expression")
            i += 1
            tokens.append("".join(buf))
        else:
            start = i
            while i < n and text[i] not in ' \t\r\n();"':
                i += 1
            tokens.append(text[start:i])
    return tokens

def parse_sexpr(text: str) -> list[Any]:
    """Recursive-descent Specctra S-expression parser (raises ValueError on unbalanced parens)."""
    tokens = tokenize_sexpr(text)
    pos, total = 0, len(tokens)

    def _parse_list() -> list[Any]:
        nonlocal pos
        pos += 1
        items: list[Any] = []
        while pos < total:
            if tokens[pos] == ")":
                pos += 1
                return items
            items.append(_parse_list() if tokens[pos] == "(" else tokens[pos])
            if isinstance(items[-1], str):
                pos += 1
        raise ValueError("Unbalanced Specctra S-expression: missing closing ')'")

    out: list[Any] = []
    while pos < total:
        if tokens[pos] == ")":
            raise ValueError(f"Unbalanced Specctra S-expression: unexpected ')' at token {pos}")
        out.append(_parse_list() if tokens[pos] == "(" else tokens[pos])
        if isinstance(out[-1], str):
            pos += 1
    return out

def _q(val: str) -> str:
    s = str(val).replace("\\", "\\\\").replace('"', '\\"').replace("\r", " ").replace("\n", " ")
    return f'"{s}"'

def _ident(val: str, pinref: bool = False) -> str:
    s = str(val).replace("\r", " ").replace("\n", " ")
    return s if (s and (_PINREF_RE if pinref else _IDENT_RE).match(s)) else _q(s)

def _sanitize_refdes(raw: str, fallback: str) -> str:
    clean = re.sub(r"[^A-Za-z0-9_]", "_", (raw or "").strip())
    return clean if clean.strip("_") else (re.sub(r"[^A-Za-z0-9_]", "_", fallback) or "COMP")

def _u(val_mil: float) -> int:
    return int(round(float(val_mil) * _DSN_RES))

def _alloc_unique(base: str, used: set[str]) -> str:
    cand, idx = base, 1
    while cand in used:
        cand, idx = f"{base}_{idx}", idx + 1
    used.add(cand)
    return cand


def _build_layer_mapping(doc: PcbDocument) -> tuple[list[tuple[int, str, str]], dict[str, int]]:
    used, entries, lmap = set(), [], {}
    for idx, lid in enumerate(doc.copper_layer_ids() or [1, 2]):
        li = doc.layers.get(lid)
        if lid in (1, 2):
            base, ltype = ("TopLayer" if lid == 1 else "BottomLayer"), "signal"
        else:
            base = re.sub(r"[^A-Za-z0-9_]+", "_", (li.layer_name if li else "") or f"Inner{idx}").strip("_") or f"Inner{idx}"
            ltype = "power" if ((li and li.layer_type.upper() == "PLANE") or _PLANE_RE.search(base)) else "signal"
        name = _alloc_unique(base, used)
        entries.append((lid, name, ltype))
        lmap[name] = lid
    return entries, lmap


def _build_pad_owners(doc: PcbDocument) -> dict[str, ComponentPrimitive | None]:
    buckets: dict[str, list[ComponentPrimitive]] = defaultdict(list)
    for c in doc.components.values():
        buckets[c.id[:4] if len(c.id) >= 4 else ""].append(c)
    for lst in buckets.values():
        lst.sort(key=lambda c: len(c.id), reverse=True)
    out: dict[str, ComponentPrimitive | None] = {}
    for p in doc.pads.values():
        own = next((c for c in buckets.get(p.id[:4], ()) if pad_belongs_to_comp_id(p.id, c.id)), None) if len(p.id) >= 4 else None
        out[p.id] = own if own is not None else next((c for c in buckets.get("", ()) if pad_belongs_to_comp_id(p.id, c.id)), None)
    return out


def _padstack_spec(pad: PadPrimitive, id2l: dict[int, str], all_cu: list[str], local_ang: float) -> tuple[tuple[Any, ...], list[str]]:
    dp = pad.default_pad if isinstance(pad.default_pad, dict) else {}
    wm, hm = max(float(dp.get("width") or 20.0), 2.0), max(float(dp.get("height") or dp.get("width") or 20.0), 2.0)
    ptype = str(dp.get("padType") or "RECT").upper()
    hole_w = float(pad.hole.get("width") or 0.0) if isinstance(pad.hole, dict) else 0.0
    layers = tuple(all_cu) if (pad.layer_id == 12 or hole_w > 0.1) else (id2l.get(pad.layer_id) or all_cu[0],)
    ang, wu, hu = local_ang % 180.0, max(2, _u(wm)), max(2, _u(hm))
    if ptype in ("ROUND", "ELLIPSE") and abs(wu - hu) <= 2:
        d = max(wu, hu)
        return ("C", layers, d), [f"(shape (circle {_q(ly)} {d}))" for ly in layers]
    if abs(ang - 90.0) < 1.0:
        wu, hu, ang = hu, wu, 0.0
    if ptype == "OVAL" and (ang < 1.0 or abs(ang - 180.0) < 1.0):
        md, hs = min(wu, hu), abs(wu - hu) // 2
        pc = (-hs, 0, hs, 0) if wu >= hu else (0, -hs, 0, hs)
        return ("O", layers, md, pc), [f"(shape (path {_q(ly)} {md} {pc[0]} {pc[1]} {pc[2]} {pc[3]}))" for ly in layers]
    hw, hh = wu // 2, hu // 2
    if ang < 1.0 or abs(ang - 180.0) < 1.0:
        return ("R", layers, hw, hh), [f"(shape (rect {_q(ly)} {-hw} {-hh} {hw} {hh}))" for ly in layers]
    ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    rpts = tuple((int(round(x * ca - y * sa)), int(round(x * sa + y * ca))) for x, y in ((-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh), (-hw, -hh)))
    flat = " ".join(f"{x} {y}" for x, y in rpts)
    return ("P", layers, rpts), [f"(shape (polygon {_q(ly)} 0 {flat}))" for ly in layers]


def _ring_coords(coords: Sequence[tuple[float, float]]) -> str:
    pts: list[tuple[int, int]] = []
    for x, y in coords:
        pt = (_u(x), _u(y))
        if not pts or pts[-1] != pt:
            pts.append(pt)
    if len(pts) >= 2 and pts[0] != pts[-1]:
        pts.append(pts[0])
    return " ".join(f"{x} {y}" for x, y in pts)


def _board_poly(doc: PcbDocument) -> Polygon:
    bp = build_board_outline_polygon(doc)
    if bp is not None and not bp.is_empty:
        return bp
    xs = [p.center_x for p in doc.pads.values()] + [c.x for c in doc.components.values()] + [v.center_x for v in doc.vias.values()]
    ys = [p.center_y for p in doc.pads.values()] + [c.y for c in doc.components.values()] + [v.center_y for v in doc.vias.values()]
    for ln in doc.lines.values():
        xs.extend((ln.start_x, ln.end_x))
        ys.extend((ln.start_y, ln.end_y))
    return shapely_box(min(xs) - 50.0, min(ys) - 50.0, max(xs) + 50.0, max(ys) + 50.0) if xs else shapely_box(0.0, 0.0, 1000.0, 1000.0)


def export_epcb2_to_specctra_dsn(
    doc: PcbDocument, dsn_path: str | Path, *, locked_nets: Iterable[str] | None = None,
    unlocked_nets: Iterable[str] | None = None, target_nets: Iterable[str] | None = None,
    net_rules: dict[str, dict[str, Any]] | None = None, auto_lock_rf_diff_power_gnd: bool = True,
    default_width_mil: float = 8.0, default_clearance_mil: float = 7.0,
    via_diameter_mil: float = _VIA_DIA_MIL, include_unlocked_wiring: bool = False,
) -> dict[str, Any]:
    """Export an EasyEDA Pro V3 `PcbDocument` to a spec-compliant Specctra `.dsn` file."""
    out_path = Path(dsn_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    layer_entries, layer_map = _build_layer_mapping(doc)
    id2l, all_cu = {lid: name for lid, name, _ in layer_entries}, [name for _, name, _ in layer_entries]

    locked_set = detect_auto_locked_nets(doc, locked_nets=locked_nets, unlocked_nets=unlocked_nets, auto_lock_rf_diff_power_gnd=auto_lock_rf_diff_power_gnd)
    locked_u = {n.upper() for n in locked_set}
    target_u = {str(x).strip().upper() for x in target_nets if str(x or "").strip()} if target_nets is not None else None

    ps_by_key: dict[tuple[Any, ...], str] = {}
    std_vu = max(4, _u(via_diameter_mil))
    via_by_dia: dict[int, str] = {std_vu: "via_std"}
    ps_defs: list[tuple[str, list[str]]] = [("via_std", [f"(shape (circle {_q(ly)} {std_vu}))" for ly in all_cu])]

    def _via_ps(dia_mil: float) -> str:
        du = max(4, _u(dia_mil if dia_mil > 1.0 else via_diameter_mil))
        if du not in via_by_dia:
            via_by_dia[du] = f"via_{du}"
            ps_defs.append((via_by_dia[du], [f"(shape (circle {_q(ly)} {du}))" for ly in all_cu]))
        return via_by_dia[du]

    def _reg_ps(pad: PadPrimitive, local_ang: float) -> str:
        key, shapes = _padstack_spec(pad, id2l, all_cu, local_ang)
        if key not in ps_by_key:
            ps_by_key[key] = f"PS_{len(ps_by_key) + 1}"
            ps_defs.append((ps_by_key[key], shapes))
        return ps_by_key[key]

    pad_owners = _build_pad_owners(doc)
    comp_pads: dict[str, list[PadPrimitive]] = defaultdict(list)
    standalone_pads: list[PadPrimitive] = []
    for pad in doc.pads.values():
        own = pad_owners.get(pad.id)
        (comp_pads[own.id] if own is not None else standalone_pads).append(pad)

    used_des, placements, images, net_pins = set(), [], [], defaultdict(list)
    for comp in sorted(doc.components.values(), key=lambda c: (c.designator or c.id, c.id)):
        refdes = _alloc_unique(_sanitize_refdes(comp.designator or "", f"COMP_{comp.id}"), used_des)
        use_rot = (comp.layer_id != 2) and (abs(comp.angle % 360.0) > 1e-4)
        pang = round(comp.angle % 360.0, 2) if use_rot else 0.0
        ca, sa = math.cos(math.radians(-pang)), math.sin(math.radians(-pang))
        pins_img, seen_pins = [], set()
        for idx, pad in enumerate(sorted(comp_pads.get(comp.id, ()), key=lambda p: (str(p.num), p.id)), 1):
            pnum = _alloc_unique((pad.num or "").strip() or f"P{idx}", seen_pins)
            dx, dy = pad.center_x - comp.x, pad.center_y - comp.y
            pins_img.append((_reg_ps(pad, (pad.pad_angle - pang) if use_rot else pad.pad_angle), pnum, _u(dx * ca - dy * sa), _u(dx * sa + dy * ca)))
            if pad.net_name.strip():
                net_pins[pad.net_name.strip()].append(f"{refdes}-{pnum}")
        images.append((f"IMG_{refdes}", pins_img))
        placements.append((f"IMG_{refdes}", refdes, _u(comp.x), _u(comp.y), "front", pang))
    for sp_i, pad in enumerate(sorted(standalone_pads, key=lambda p: p.id), 1):
        refdes = _alloc_unique(f"SPAD_{sp_i}", used_des)
        pnum = (pad.num or "").strip() or "1"
        images.append((f"IMG_{refdes}", [(_reg_ps(pad, pad.pad_angle), pnum, 0, 0)]))
        placements.append((f"IMG_{refdes}", refdes, _u(pad.center_x), _u(pad.center_y), "front", 0.0))
        if pad.net_name.strip():
            net_pins[pad.net_name.strip()].append(f"{refdes}-{pnum}")

    wire_lines: list[str] = []
    prot_count = 0

    def _is_prot(net: str, locked: bool) -> bool:
        nu = net.upper()
        return locked or (bool(nu) and (nu in locked_u or (target_u is not None and nu not in target_u)))

    def _emit_wire(lname: str, wm: float, coords: Sequence[tuple[float, float]], net: str, prot: bool) -> None:
        nonlocal prot_count
        wu = max(2, _u(wm if wm > 0.2 else default_width_mil))
        pts = " ".join(f"{_u(x)} {_u(y)}" for x, y in coords)
        nc = f" (net {_q(net)})" if net else ""
        wire_lines.append(f"    (wire (path {_q(lname)} {wu} {pts}){nc} (type {'protect' if prot else 'route'}))")
        prot_count += int(prot)
        if net:
            net_pins.setdefault(net, [])

    for ln in doc.lines.values():
        lname, net = id2l.get(ln.layer_id), ln.net_name.strip()
        if lname and math.hypot(ln.end_x - ln.start_x, ln.end_y - ln.start_y) >= 0.05:
            prot = _is_prot(net, ln.locked)
            if prot or include_unlocked_wiring:
                _emit_wire(lname, ln.width, ((ln.start_x, ln.start_y), (ln.end_x, ln.end_y)), net, prot)
    for arc in doc.arcs.values():
        lname, net = id2l.get(arc.layer_id), arc.net_name.strip()
        if lname and (_is_prot(net, arc.locked) or include_unlocked_wiring):
            pts = list(arc_to_linestring(arc, segments=12).coords)
            if len(pts) >= 2:
                _emit_wire(lname, arc.width, pts, net, _is_prot(net, arc.locked))
    for via in doc.vias.values():
        net, prot = via.net_name.strip(), _is_prot(via.net_name.strip(), via.locked)
        if prot or include_unlocked_wiring:
            wire_lines.append(f"    (via {_q(_via_ps(via.via_diameter))} {_u(via.center_x)} {_u(via.center_y)}{f' (net {_q(net)})' if net else ''} (type {'protect' if prot else 'route'}))")
            prot_count += int(prot)
            if net:
                net_pins.setdefault(net, [])

    def_w, def_c, bpoly = max(2, _u(default_width_mil)), max(2, _u(default_clearance_mil)), _board_poly(doc)
    dsn = [
        f"(pcb {_q(out_path.stem or 'rf_pilot_pcb')}",
        '  (parser (string_quote ") (space_in_quoted_tokens on) (host_cad "EasyEDA Pro (rf-pilot)") (host_version "v4.6"))',
        f"  (resolution mil {_DSN_RES})", "  (unit mil)", "  (structure",
        *(f"    (layer {_q(lname)} (type {ltype}) (property (index {i})))" for i, (_, lname, ltype) in enumerate(layer_entries)),
        f"    (boundary (path pcb 0 {_ring_coords(list(bpoly.exterior.coords))}))",
        *(f'    (keepout "BOARD_CUTOUT_{i}" (polygon signal 0 {_ring_coords(list(h.coords))}))' for i, h in enumerate(bpoly.interiors, 1)),
    ]
    k_idx = 0
    for rg in doc.regions.values():
        if not (rg.prohibits_tracks or rg.prohibits_vias or str(rg.region_type).upper() == "PROHIBIT"):
            continue
        geom = parse_complex_polygon(rg.path)
        if geom is None or geom.is_empty:
            continue
        kl = "signal" if rg.layer_id in (0, 12) else _q(id2l.get(rg.layer_id, all_cu[0]))
        for pg in ([geom] if isinstance(geom, Polygon) else [g for g in getattr(geom, "geoms", ()) if isinstance(g, Polygon)]):
            if not pg.is_empty:
                k_idx += 1
                kn, cs = (rg.name or f"PROHIBIT_{k_idx}").strip(), _ring_coords(list(pg.exterior.coords))
                if rg.prohibits_tracks or str(rg.region_type).upper() == "PROHIBIT":
                    dsn.append(f"    (keepout {_q(kn)} (polygon {kl} 0 {cs}))")
                if rg.prohibits_vias:
                    dsn.append(f"    (via_keepout {_q(kn + '_VIA')} (polygon {kl} 0 {cs}))")

    all_nets = sorted(net_pins.keys())
    rules_u = {str(k).strip().upper(): v for k, v in (net_rules or {}).items() if str(k).strip() and isinstance(v, dict)}
    custom_nets, custom_groups = set(), defaultdict(list)
    for net in all_nets:
        r = rules_u.get(net.upper())
        if r:
            custom_groups[(max(2, _u(float(r.get("width_mil") or default_width_mil))), max(2, _u(float(r.get("clearance_mil") or default_clearance_mil))))].append(net)
            custom_nets.add(net)
    def_nets = [n for n in all_nets if n not in custom_nets]
    dsn.extend([
        f"    (via {' '.join(_q(vn) for vn in via_by_dia.values())})",
        f"    (rule (width {def_w}) (clearance {def_c}) (clearance {def_c} (type default_smd)) (clearance {def_c} (type smd_smd)))",
        "  )", "  (placement",
        *(f"    (component {_q(im)} (place {_ident(rd)} {cx} {cy} {sd} {int(ag) if abs(ag - round(ag)) < 1e-4 else ag}))" for im, rd, cx, cy, sd, ag in placements),
        "  )", "  (library",
        *(f"    (image {_q(im)}{(' ' + ' '.join(f'(pin {_q(ps)} {_ident(pn)} {lx} {ly})' for ps, pn, lx, ly in pins)) if pins else ''})" for im, pins in images),
        *(f"    (padstack {_q(ps)} {' '.join(sh)} (attach off))" for ps, sh in ps_defs),
        "  )", "  (network",
        *(f"    (net {_q(n)} (pins {' '.join(_ident(p, True) for p in net_pins[n])}))" if net_pins[n] else f"    (net {_q(n)})" for n in all_nets),
        f'    (class rf_pilot_default{(" " + " ".join(_q(n) for n in def_nets)) if def_nets else ""} (circuit (use_via "via_std")) (rule (width {def_w}) (clearance {def_c})))',
        *(f'    (class rf_pilot_rule_{ci} {" ".join(_q(n) for n in gn)} (circuit (use_via "via_std")) (rule (width {rw}) (clearance {rc})))' for ci, ((rw, rc), gn) in enumerate(sorted(custom_groups.items()), 1)),
        "  )", "  (wiring", *wire_lines, "  )", ")",
    ])
    out_path.write_text("\n".join(dsn) + "\n", encoding="utf-8")

    routable = sorted(n for n in all_nets if n.upper() not in locked_u and (target_u is None or n.upper() in target_u) and len(net_pins.get(n, ())) >= 2)
    return {
        "ok": True, "dsn_path": str(out_path), "resolution_unit": "mil", "resolution_divisor": _DSN_RES,
        "layer_map": layer_map, "locked_nets": sorted(locked_set), "routable_nets": routable,
        "component_count": len(doc.components), "pad_count": len(doc.pads), "protected_wire_count": prot_count,
    }


def _children(node: list[Any], tag: str) -> list[list[Any]]:
    tl = tag.lower()
    return [it for it in node[1:] if isinstance(it, list) and it and isinstance(it[0], str) and it[0].lower() == tl]

def _child(node: list[Any], tag: str) -> list[Any] | None:
    hits = _children(node, tag)
    return hits[0] if hits else None

def _resolve_layer_id(layer_name: str, layer_map: dict[str, int] | None, doc: PcbDocument | None = None) -> int | None:
    raw = (layer_name or "").strip()
    if not raw:
        return None
    if layer_map:
        lm = {k.strip().lower(): int(v) for k, v in layer_map.items()}
        if raw.lower() in lm:
            return lm[raw.lower()]
    low, compact = raw.lower(), re.sub(r"[^a-z0-9]+", "", raw.lower())
    if low in ("f.cu", "top", "toplayer", "top_layer", "l1", "1") or compact in ("fcu", "toplayer", "top"):
        return 1
    if low in ("b.cu", "bottom", "bottomlayer", "bottom_layer", "l2", "2") or compact in ("bcu", "bottomlayer", "bottom"):
        return 2
    if raw.isdigit():
        return int(raw)
    if doc is not None:
        _, auto_map = _build_layer_mapping(doc)
        for k, lid in {**auto_map, **{(li.layer_name or ""): lid for lid, li in doc.layers.items()}}.items():
            kl = k.strip().lower()
            if kl and (kl == low or re.sub(r"[^a-z0-9]+", "", kl) == compact):
                return lid
        inners = [lid for lid in doc.copper_layer_ids() if lid not in (1, 2)]
        m = re.match(r"^in(?:ner)?(\d+)(?:\.cu)?$", low)
        if m and 0 <= int(m.group(1)) - 1 < len(inners):
            return inners[int(m.group(1)) - 1]
    return None

def parse_specctra_ses_text(text: str, *, layer_map: dict[str, int] | None = None, doc: PcbDocument | None = None) -> dict[str, Any]:
    """Parse Specctra `.ses` S-expression text into EasyEDA `mil` segments and vias."""
    session = next((e for e in parse_sexpr(text) if isinstance(e, list) and e and str(e[0]).lower() == "session"), None)
    if session is None:
        raise ValueError("Invalid Specctra .ses content: missing top-level (session ...) form")
    sess_name = str(session[1]) if len(session) >= 2 and isinstance(session[1], str) else ""
    routes = _child(session, "routes")
    if routes is None:
        return {"ok": True, "session_name": sess_name, "resolution_unit": "mil", "resolution_divisor": 10.0,
                "via_padstacks": {}, "nets": {}, "wire_count": 0, "segment_count": 0, "via_count": 0}
    rnode = _child(routes, "resolution") or _child(session, "resolution")
    res_unit = str(rnode[1]).strip().lower() if (rnode and len(rnode) >= 3) else "mil"
    res_div = float(rnode[2]) if (rnode and len(rnode) >= 3) else 10.0
    if res_unit not in _UNIT_TO_MIL or res_div <= 0.0:
        raise ValueError(f"Invalid Specctra resolution: unit={res_unit!r}, divisor={res_div}")
    c2m = _UNIT_TO_MIL[res_unit] / res_div

    via_ps: dict[str, float] = {}
    lib_out = _child(routes, "library_out")
    for ps in (_children(lib_out, "padstack") if lib_out else ()):
        if len(ps) >= 2 and isinstance(ps[1], str):
            for sh in _children(ps, "shape"):
                circ = _child(sh, "circle")
                if circ and len(circ) >= 3:
                    via_ps[ps[1]] = round(float(circ[2]) * c2m, 4)
                    break

    net_out, nets = _child(routes, "network_out"), {}
    tot_w = tot_s = tot_v = 0
    for nnode in (_children(net_out, "net") if net_out else ()):
        if len(nnode) < 2 or not isinstance(nnode[1], str):
            continue
        net_name = nnode[1]
        bucket = nets.setdefault(net_name, {"wires": [], "vias": []})
        for wn in _children(nnode, "wire"):
            pn = _child(wn, "path") or _child(wn, "polyline_path")
            if pn is None or len(pn) < 7:
                continue
            lname, wm, pts = str(pn[1]), round(abs(float(pn[2])) * c2m, 4), []
            for idx in range(3, len(pn) - 1, 2):
                px, py = round(float(pn[idx]) * c2m, 4), round(float(pn[idx + 1]) * c2m, 4)
                if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 1e-4:
                    pts.append((px, py))
            if len(pts) < 2:
                continue
            lid = _resolve_layer_id(lname, layer_map, doc=doc)
            tn = _child(wn, "type")
            wtype = str(tn[1]).lower() if (tn and len(tn) >= 2) else ""
            segs = [
                {"net": net_name, "layer_name": lname, "layer": lid, "start_x": pts[i][0], "start_y": pts[i][1],
                 "end_x": pts[i + 1][0], "end_y": pts[i + 1][1], "width_mil": wm}
                for i in range(len(pts) - 1) if math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) >= 1e-4
            ]
            if segs:
                bucket["wires"].append({"net": net_name, "layer_name": lname, "layer": lid, "width_mil": wm, "points": pts, "segments": segs, "wire_type": wtype})
                tot_w, tot_s = tot_w + 1, tot_s + len(segs)
        for vn in _children(nnode, "via"):
            if len(vn) >= 4:
                ps_n, dia = str(vn[1]), via_ps.get(str(vn[1]), _VIA_DIA_MIL)
                bucket["vias"].append({"net": net_name, "padstack": ps_n, "x": round(float(vn[2]) * c2m, 4), "y": round(float(vn[3]) * c2m, 4),
                                       "hole_mil": round(min(_VIA_HOLE_MIL, dia * 0.5), 4), "diameter_mil": round(dia, 4), "via_type": "NORMAL"})
                tot_v += 1
    return {"ok": True, "session_name": sess_name, "resolution_unit": res_unit, "resolution_divisor": res_div,
            "via_padstacks": via_ps, "nets": nets, "wire_count": tot_w, "segment_count": tot_s, "via_count": tot_v}

def parse_specctra_ses(ses_path: str | Path, *, layer_map: dict[str, int] | None = None, doc: PcbDocument | None = None) -> dict[str, Any]:
    """Read and parse a Specctra `.ses` file from disk."""
    p = Path(ses_path)
    parsed = parse_specctra_ses_text(p.read_text(encoding="utf-8", errors="replace"), layer_map=layer_map, doc=doc)
    parsed["ses_path"] = str(p)
    return parsed


def import_specctra_ses_to_patcher(
    doc: PcbDocument, patcher: SafeEpcb2Patcher, ses_path: str | Path, *,
    layer_map: dict[str, int] | None = None, target_nets: set[str] | None = None,
    locked_nets: set[str] | None = None, replace_existing_unlocked: bool = True,
) -> dict[str, Any]:
    """Import `.ses` wires & vias into `doc`/`patcher` with strict lock-guard enforcement."""
    parsed = parse_specctra_ses(ses_path, layer_map=layer_map, doc=doc)
    canon, cu_layers = _collect_doc_nets(doc), set(doc.copper_layer_ids() or [1, 2])
    eff_locked = detect_auto_locked_nets(doc) if locked_nets is None else {str(n).strip() for n in locked_nets if str(n or "").strip()}
    locked_u = {n.upper() for n in eff_locked}
    target_u = {str(n).strip().upper() for n in target_nets if str(n or "").strip()} if target_nets is not None else None
    imported, skipped_locked, net_results, all_segs, all_vias, del_lids, del_vids, warnings = [], [], [], [], [], [], [], []
    for raw_net, ndata in parsed["nets"].items():
        nu = raw_net.strip().upper()
        cnet = canon.get(nu, raw_net.strip())
        if nu in locked_u:
            skipped_locked.append(cnet)
            continue
        if target_u is not None and nu not in target_u:
            continue
        segs_in: list[dict[str, Any]] = []
        for wire in ndata.get("wires") or ():
            for seg in wire.get("segments") or ():
                lid = seg["layer"] if seg.get("layer") is not None else _resolve_layer_id(str(seg.get("layer_name") or ""), layer_map, doc=doc)
                if lid is None:
                    warnings.append(f"Unmapped layer {seg.get('layer_name')!r} on net {cnet}")
                elif math.hypot(seg["end_x"] - seg["start_x"], seg["end_y"] - seg["start_y"]) >= 0.05:
                    segs_in.append({**seg, "net": cnet, "layer": int(lid)})
        vias_in = list(ndata.get("vias") or ())
        if not segs_in and not vias_in:
            continue
        n_del_l, n_del_v = [], []
        if replace_existing_unlocked:
            for ln in [x for x in list(doc.lines.values()) if x.net_name.strip().upper() == nu and not x.locked and x.layer_id in cu_layers]:
                patcher.delete_line(ln.id); doc.lines.pop(ln.id, None); n_del_l.append(ln.id)
            for arc in [x for x in list(doc.arcs.values()) if x.net_name.strip().upper() == nu and not x.locked and x.layer_id in cu_layers]:
                patcher.delete_arc(arc.id); doc.arcs.pop(arc.id, None)
            for via in [x for x in list(doc.vias.values()) if x.net_name.strip().upper() == nu and not x.locked]:
                patcher.delete_via(via.id); doc.vias.pop(via.id, None); n_del_v.append(via.id)
        del_lids.extend(n_del_l); del_vids.extend(n_del_v)
        patcher._ensure_net_record(cnet)
        add_lids, add_vids, n_segs, n_vias, layers_used, tot_len = [], [], [], [], set(), 0.0
        for s in segs_in:
            w = float(s["width_mil"]) if float(s["width_mil"]) > 0.2 else 8.0
            lid_id = patcher.add_line(cnet, int(s["layer"]), float(s["start_x"]), float(s["start_y"]), float(s["end_x"]), float(s["end_y"]), w)
            add_lids.append(lid_id); layers_used.add(int(s["layer"]))
            tot_len += math.hypot(s["end_x"] - s["start_x"], s["end_y"] - s["start_y"])
            rec = {"id": lid_id, "net": cnet, "layer": int(s["layer"]), "start_x": round(float(s["start_x"]), 4),
                   "start_y": round(float(s["start_y"]), 4), "end_x": round(float(s["end_x"]), 4),
                   "end_y": round(float(s["end_y"]), 4), "width_mil": round(w, 4)}
            n_segs.append(rec); all_segs.append(rec)
        for v in vias_in:
            hm, dm = float(v.get("hole_mil", _VIA_HOLE_MIL)), float(v.get("diameter_mil", _VIA_DIA_MIL))
            vid = patcher.add_via(float(v["x"]), float(v["y"]), net_name=cnet, hole_diameter=hm, via_diameter=dm, via_type="NORMAL")
            add_vids.append(vid)
            vrec = {"id": vid, "net": cnet, "x": round(float(v["x"]), 4), "y": round(float(v["y"]), 4), "hole_mil": round(hm, 4), "diameter_mil": round(dm, 4), "via_type": "NORMAL"}
            n_vias.append(vrec); all_vias.append(vrec)
        imported.append(cnet)
        net_results.append({
            "net": cnet, "routed": True, "width_mil": round(sum(x["width_mil"] for x in n_segs) / len(n_segs), 4) if n_segs else 0.0,
            "layers_used": sorted(layers_used), "total_length_mil": round(tot_len, 2), "line_ids": add_lids, "via_ids": add_vids,
            "deleted_line_ids": n_del_l, "deleted_via_ids": n_del_v, "segments": n_segs, "vias": n_vias,
        })
    return {
        "ok": True, "ses_path": str(ses_path), "imported_nets": imported, "added_lines": len(all_segs),
        "added_vias": len(all_vias), "deleted_lines": len(del_lids), "deleted_vias": len(del_vids),
        "skipped_locked_nets": sorted(set(skipped_locked)), "segments": all_segs, "vias": all_vias,
        "delete_line_ids": del_lids, "net_results": net_results, "warnings": warnings,
    }


def route_nets_with_freerouting(
    doc: PcbDocument, patcher: SafeEpcb2Patcher | None = None, *, work_dir: str | Path | None = None,
    target_nets: Iterable[str] | None = None, locked_nets: Iterable[str] | None = None,
    unlocked_nets: Iterable[str] | None = None, net_rules: dict[str, dict[str, Any]] | None = None,
    max_passes: int = 20, timeout_s: float = 120.0, freerouting_cmd: Sequence[str] | str | None = None,
    replace_existing_unlocked: bool = True, default_width_mil: float = 8.0, default_clearance_mil: float = 7.0,
) -> dict[str, Any]:
    """Export `.dsn`, run Freerouting headless CLI if available, and import `.ses` safely."""
    out_dir = Path(work_dir) if work_dir is not None else Path(tempfile.mkdtemp(prefix="rf_pilot_freerouting_"))
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = doc.source_path.stem or "board"
    dsn_path, ses_path = out_dir / f"{stem}.dsn", out_dir / f"{stem}.ses"

    exp = export_epcb2_to_specctra_dsn(
        doc, dsn_path, locked_nets=locked_nets, unlocked_nets=unlocked_nets, target_nets=target_nets,
        net_rules=net_rules, default_width_mil=default_width_mil, default_clearance_mil=default_clearance_mil,
    )
    det = detect_freerouting_command(explicit_cmd=freerouting_cmd)
    if not det["available"]:
        return {"ok": False, "available": False, "fallback_recommended": "pathfinder", "dsn_path": str(dsn_path),
                "ses_path": None, "reason": det["reason"], "export": exp, "locked_nets": exp["locked_nets"], "routable_nets": exp["routable_nets"]}

    cmd = [*det["command"], "-de", str(dsn_path), "-do", str(ses_path), "-mp", str(max(1, int(max_passes)))]
    t0 = time.perf_counter()
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=max(1.0, float(timeout_s)), check=False)
    except (subprocess.TimeoutExpired, OSError) as exc:
        return {"ok": False, "available": True, "fallback_recommended": "pathfinder", "dsn_path": str(dsn_path),
                "ses_path": None, "command": cmd, "reason": f"Freerouting execution failed: {exc}", "export": exp}
    elapsed = round(time.perf_counter() - t0, 4)
    if proc.returncode != 0 or not ses_path.is_file():
        return {"ok": False, "available": True, "fallback_recommended": "pathfinder", "dsn_path": str(dsn_path),
                "ses_path": str(ses_path) if ses_path.is_file() else None, "command": cmd, "returncode": proc.returncode,
                "elapsed_s": elapsed, "stdout": (proc.stdout or "")[-2000:], "stderr": (proc.stderr or "")[-2000:],
                "reason": f"Freerouting exited with code {proc.returncode} (ses_exists={ses_path.is_file()})", "export": exp}

    eff_patcher = patcher if patcher is not None else SafeEpcb2Patcher(doc)
    t_set = {str(x).strip() for x in target_nets if str(x or "").strip()} if target_nets is not None else None
    imp = import_specctra_ses_to_patcher(
        doc, eff_patcher, ses_path, layer_map=exp["layer_map"], target_nets=t_set,
        locked_nets=set(exp["locked_nets"]), replace_existing_unlocked=replace_existing_unlocked,
    )
    return {
        "ok": bool(imp["ok"]), "available": True, "mode": det["mode"], "command": cmd,
        "dsn_path": str(dsn_path), "ses_path": str(ses_path), "returncode": proc.returncode, "elapsed_s": elapsed,
        "fallback_recommended": None if imp["ok"] else "pathfinder", "export": exp, "import": imp,
        "imported_nets": imp["imported_nets"], "added_lines": imp["added_lines"], "added_vias": imp["added_vias"],
        "skipped_locked_nets": imp["skipped_locked_nets"], "segments": imp["segments"], "vias": imp["vias"],
        "net_results": imp["net_results"], "locked_nets": exp["locked_nets"], "routable_nets": exp["routable_nets"],
    }
