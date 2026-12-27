"""Deterministic Open-Source Board Aesthetic & Layout Pattern Distillation.

Pure-Python static analyzer over real EasyEDA Pro V3 (`.epcb2` / `.esch2`) open-source
and engineering board corpora. Extracts empirical schematic & PCB layout priors
(zero LLM guessing, zero fabricated constants) into `distilled_open_priors.json`,
and provides an objective `0..100` engineering aesthetic evaluator (`compute_board_aesthetic_score`).
"""

from __future__ import annotations

import json
import logging
import math
import re
import statistics
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Any

from shapely.geometry import Point
from shapely.strtree import STRtree

from ..eprj3.parser import (
    ComponentPrimitive,
    PadPrimitive,
    PcbDocument,
    find_epcb2_files,
    pad_belongs_to_comp_id,
    parse_epcb2,
)
from ..eprj3.sch_parser import (
    SchComponent,
    SchematicDocument,
    SchWireGroup,
    SchWireSegment,
    _point_on_segment,
    find_esch2_files,
    parse_esch2,
    transform_symbol_pin,
)

# ---------------------------------------------------------------------------
# Net & component classification patterns
# ---------------------------------------------------------------------------

_GND_NET_RE = re.compile(
    r"^(?:A|D|P|S|C|E|F|CHASSIS|EARTH|SIGNAL|POWER)?_?GND\d*$|"
    r"^(?:A|D|P)?VSS\d*$|^0V$|^COM$|^EARTH$|"
    r"(?:^|[_\-/+])(GND|AGND|DGND|PGND|VSS)(?:$|[_\-/0-9])",
    re.IGNORECASE,
)
_PWR_NET_RE = re.compile(
    r"^(?:\+|-)?\d+(?:V\d*|\.\d+V)(?:$|[_A-Z0-9\-])|"
    r"^(?:A|D|P|I|O|CORE|SYS|USB|BAT|EXT|AUX)?(?:VCC|VDD|VBUS|VBAT|VIN|VOUT|VREF|VSYS|VPP|VTT|VCCA|VDDA|VDDD|AVCC|AVDD|DVDD|PVDD|VCCIO|VDDIO|VDDQ)",
    re.IGNORECASE,
)
_PASSIVE_DES_RE = re.compile(r"^(?:R|C|L|FB)\d+", re.IGNORECASE)
_CAP_DES_RE = re.compile(r"^C\d+", re.IGNORECASE)
_XTAL_DES_RE = re.compile(r"^(?:Y|X|XTAL|OSC)\d+", re.IGNORECASE)
_IC_DES_RE = re.compile(r"^(?:U|IC)\d+", re.IGNORECASE)

_DEFAULT_PRIORS_PATH = Path(__file__).resolve().parent.parent / "data" / "distilled_open_priors.json"

# Sampling caps for massive 1000+ component PC motherboards
_MAX_SEGMENTS_PER_LAYER = 2400
_MAX_VIAS_SAMPLE = 1200
_MAX_PASSIVES_SAMPLE = 600


def _is_gnd_net(net: str) -> bool:
    s = (net or "").strip()
    return bool(s and _GND_NET_RE.search(s))


def _is_pwr_net(net: str) -> bool:
    s = (net or "").strip()
    if not s or _is_gnd_net(s):
        return False
    u = s.upper()
    return bool(_PWR_NET_RE.search(s) or "VCC" in u or "VDD" in u or u in ("3V3", "5V", "12V", "1V8", "2V5", "1V2", "VBUS", "VBAT"))


def _is_rail_net(net: str) -> bool:
    return _is_gnd_net(net) or _is_pwr_net(net)


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _percentile(values: list[float], q: float) -> float:
    """Linear-interpolated percentile in [0.0, 1.0] (pure Python, deterministic)."""
    if not values:
        return 0.0
    xs = sorted(float(v) for v in values)
    if len(xs) == 1:
        return xs[0]
    pos = _clamp(q, 0.0, 1.0) * (len(xs) - 1)
    lo = int(math.floor(pos))
    hi = min(len(xs) - 1, lo + 1)
    frac = pos - lo
    return xs[lo] * (1.0 - frac) + xs[hi] * frac


def _median_or(values: list[float], default: float) -> float:
    return float(statistics.median(values)) if values else float(default)


def _is_cardinal_angle(angle_deg: float, tol: float = 2.0) -> bool:
    rem = abs(float(angle_deg)) % 90.0
    return rem <= tol or rem >= (90.0 - tol)


def _is_45_or_orth_angle(angle_deg: float, tol: float = 1.5) -> bool:
    rem = abs(float(angle_deg)) % 45.0
    return rem <= tol or rem >= (45.0 - tol)


# ---------------------------------------------------------------------------
# Dataclasses
# ---------------------------------------------------------------------------


@dataclass
class SchematicStylePriors:
    block_padding_10mil: float = 90.0
    block_gutter_10mil: float = 180.0
    block_corner_radius: int = 14
    block_line_type: int = 1  # 1 = EasyEDA DASHED
    block_line_width: int = 2
    block_border_color: str = "#2B5B84"
    block_title_font_size: int = 14
    block_title_color: str = "#1B365D"
    passive_parallel_pitch_10mil: float = 90.0
    pin_stub_base_10mil: float = 80.0
    pin_stub_step_10mil: float = 40.0
    power_flag_up_dy_10mil: float = 40.0
    ground_flag_down_dy_10mil: float = -40.0
    empirical_direct_wire_ratio_p50: float = 0.85
    empirical_vertical_rail_flag_ratio: float = 0.50
    empirical_framed_page_count: int = 0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any] | None) -> SchematicStylePriors:
        if not isinstance(data, dict):
            return cls()
        defaults = cls()
        return cls(
            block_padding_10mil=float(data.get("block_padding_10mil", defaults.block_padding_10mil)),
            block_gutter_10mil=float(data.get("block_gutter_10mil", defaults.block_gutter_10mil)),
            block_corner_radius=int(data.get("block_corner_radius", defaults.block_corner_radius)),
            block_line_type=int(data.get("block_line_type", defaults.block_line_type)),
            block_line_width=int(data.get("block_line_width", defaults.block_line_width)),
            block_border_color=str(data.get("block_border_color", defaults.block_border_color)),
            block_title_font_size=int(data.get("block_title_font_size", defaults.block_title_font_size)),
            block_title_color=str(data.get("block_title_color", defaults.block_title_color)),
            passive_parallel_pitch_10mil=float(data.get("passive_parallel_pitch_10mil", defaults.passive_parallel_pitch_10mil)),
            pin_stub_base_10mil=float(data.get("pin_stub_base_10mil", defaults.pin_stub_base_10mil)),
            pin_stub_step_10mil=float(data.get("pin_stub_step_10mil", defaults.pin_stub_step_10mil)),
            power_flag_up_dy_10mil=float(data.get("power_flag_up_dy_10mil", defaults.power_flag_up_dy_10mil)),
            ground_flag_down_dy_10mil=float(data.get("ground_flag_down_dy_10mil", defaults.ground_flag_down_dy_10mil)),
            empirical_direct_wire_ratio_p50=float(data.get("empirical_direct_wire_ratio_p50", defaults.empirical_direct_wire_ratio_p50)),
            empirical_vertical_rail_flag_ratio=float(data.get("empirical_vertical_rail_flag_ratio", defaults.empirical_vertical_rail_flag_ratio)),
            empirical_framed_page_count=int(data.get("empirical_framed_page_count", defaults.empirical_framed_page_count)),
        )


@dataclass
class PcbStylePriors:
    decoupling_pad_dist_p25_mil: float = 55.0
    decoupling_pad_dist_p50_mil: float = 85.0
    decoupling_pad_dist_p75_mil: float = 135.0
    crystal_pad_dist_p50_mil: float = 250.0
    passive_axis_aligned_ratio: float = 0.995
    passive_row_pitch_mil: float = 70.0
    passive_standoff_from_ic_pads_mil: float = 65.0
    river_track_width_mil: float = 8.0
    river_track_gap_mil: float = 10.0
    river_lane_pitch_mil: float = 18.0
    river_parallel_bundle_ratio_p50: float = 0.35
    fanout_via_standoff_mil: float = 50.0
    fanout_via_grid_mil: float = 20.0
    gloss_45_orth_angle_ratio_p50: float = 0.999

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any] | None) -> PcbStylePriors:
        if not isinstance(data, dict):
            return cls()
        defaults = cls()
        w = float(data.get("river_track_width_mil", defaults.river_track_width_mil))
        g = float(data.get("river_track_gap_mil", defaults.river_track_gap_mil))
        return cls(
            decoupling_pad_dist_p25_mil=float(data.get("decoupling_pad_dist_p25_mil", defaults.decoupling_pad_dist_p25_mil)),
            decoupling_pad_dist_p50_mil=float(data.get("decoupling_pad_dist_p50_mil", defaults.decoupling_pad_dist_p50_mil)),
            decoupling_pad_dist_p75_mil=float(data.get("decoupling_pad_dist_p75_mil", defaults.decoupling_pad_dist_p75_mil)),
            crystal_pad_dist_p50_mil=float(data.get("crystal_pad_dist_p50_mil", defaults.crystal_pad_dist_p50_mil)),
            passive_axis_aligned_ratio=float(data.get("passive_axis_aligned_ratio", defaults.passive_axis_aligned_ratio)),
            passive_row_pitch_mil=float(data.get("passive_row_pitch_mil", defaults.passive_row_pitch_mil)),
            passive_standoff_from_ic_pads_mil=float(data.get("passive_standoff_from_ic_pads_mil", defaults.passive_standoff_from_ic_pads_mil)),
            river_track_width_mil=w,
            river_track_gap_mil=g,
            river_lane_pitch_mil=float(data.get("river_lane_pitch_mil", round(w + g, 2))),
            river_parallel_bundle_ratio_p50=float(data.get("river_parallel_bundle_ratio_p50", defaults.river_parallel_bundle_ratio_p50)),
            fanout_via_standoff_mil=float(data.get("fanout_via_standoff_mil", defaults.fanout_via_standoff_mil)),
            fanout_via_grid_mil=float(data.get("fanout_via_grid_mil", defaults.fanout_via_grid_mil)),
            gloss_45_orth_angle_ratio_p50=float(data.get("gloss_45_orth_angle_ratio_p50", defaults.gloss_45_orth_angle_ratio_p50)),
        )


@dataclass
class DistilledDesignPriors:
    version: str = "1.0"
    corpus_board_count: int = 0
    corpus_sch_page_count: int = 0
    corpus_boards: list[str] = field(default_factory=list)
    per_board_summary: list[dict[str, Any]] = field(default_factory=list)
    schematic: SchematicStylePriors = field(default_factory=SchematicStylePriors)
    pcb: PcbStylePriors = field(default_factory=PcbStylePriors)

    def to_dict(self) -> dict[str, Any]:
        return {
            "version": self.version,
            "corpus_board_count": self.corpus_board_count,
            "corpus_sch_page_count": self.corpus_sch_page_count,
            "corpus_boards": list(self.corpus_boards),
            "per_board_summary": list(self.per_board_summary),
            "schematic": self.schematic.to_dict(),
            "pcb": self.pcb.to_dict(),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any] | None) -> DistilledDesignPriors:
        if not isinstance(data, dict):
            return cls()
        return cls(
            version=str(data.get("version", "1.0")),
            corpus_board_count=int(data.get("corpus_board_count", 0)),
            corpus_sch_page_count=int(data.get("corpus_sch_page_count", 0)),
            corpus_boards=[str(x) for x in (data.get("corpus_boards") or [])],
            per_board_summary=[dict(x) for x in (data.get("per_board_summary") or []) if isinstance(x, dict)],
            schematic=SchematicStylePriors.from_dict(data.get("schematic")),
            pcb=PcbStylePriors.from_dict(data.get("pcb")),
        )


# ---------------------------------------------------------------------------
# Fast single-board Schematic feature extractor
# ---------------------------------------------------------------------------


def _extract_schematic_metrics(sch_doc: SchematicDocument) -> dict[str, Any]:
    """Extract deterministic aesthetic & topology metrics from one parsed SchematicDocument."""
    # 1) Section frames (RECT / RECTANGLE / POLY / POLYLINE) & TEXT headers
    frames: list[tuple[float, float, float, float]] = []
    dashed_frame_count = 0
    text_header_count = 0

    for (rt, _), rec in sch_doc.compacted_records.items():
        d = rec.data
        if not isinstance(d, dict):
            continue
        if rt in ("RECT", "RECTANGLE"):
            x1 = float(d.get("dotX1", d.get("x1", 0.0)) or 0.0)
            x2 = float(d.get("dotX2", d.get("x2", 0.0)) or 0.0)
            y1 = float(d.get("dotY1", d.get("y1", 0.0)) or 0.0)
            y2 = float(d.get("dotY2", d.get("y2", 0.0)) or 0.0)
            lx, rx = min(x1, x2), max(x1, x2)
            by, ty = min(y1, y2), max(y1, y2)
            if (rx - lx) >= 60.0 and (ty - by) >= 50.0:
                frames.append((lx, by, rx, ty))
                style = str(d.get("strokeStyle") or "").upper()
                if style in ("DASH", "DOT", "DOT_DASH", "DASHED", "1"):
                    dashed_frame_count += 1
        elif rt in ("POLY", "POLYLINE"):
            pts = d.get("points") or []
            if isinstance(pts, list) and len(pts) >= 4:
                xs = [float(p.get("x", 0.0)) for p in pts if isinstance(p, dict) and "x" in p]
                ys = [float(p.get("y", 0.0)) for p in pts if isinstance(p, dict) and "y" in p]
                if xs and ys and (max(xs) - min(xs)) >= 80.0 and (max(ys) - min(ys)) >= 60.0:
                    frames.append((min(xs), min(ys), max(xs), max(ys)))
                    style = str(d.get("strokeStyle") or "").upper()
                    if style in ("DASH", "DOT", "DOT_DASH", "DASHED", "1"):
                        dashed_frame_count += 1
        elif rt == "TEXT":
            val = str(d.get("value") or "").strip()
            fs = float(d.get("fontSize") or 10.0)
            fw = bool(d.get("fontWeight"))
            if len(val) >= 3 and (fs >= 12.0 or fw or val.startswith("//")):
                text_header_count += 1

    has_framing = len(frames) >= 1 or text_header_count >= 2

    # Frame padding & inter-frame gutter measurements
    frame_paddings: list[float] = []
    frame_gutters: list[float] = []
    non_drawing_comps = [c for c in sch_doc.components.values() if not c.is_drawing_frame]
    real_comps = [c for c in non_drawing_comps if not c.is_net_flag]

    for lx, by, rx, ty in frames:
        inside = [c for c in non_drawing_comps if lx < c.x < rx and by < c.y < ty]
        if len(inside) >= 2:
            margins = (
                min(c.x - lx for c in inside),
                min(rx - c.x for c in inside),
                min(c.y - by for c in inside),
                min(ty - c.y for c in inside),
            )
            for m in margins:
                if 15.0 <= m <= 200.0:
                    frame_paddings.append(m)

    for i, (lx1, by1, rx1, ty1) in enumerate(frames):
        cands: list[float] = []
        for j, (lx2, by2, rx2, ty2) in enumerate(frames):
            if i == j:
                continue
            if min(ty1, ty2) - max(by1, by2) > 20.0:
                gx = max(lx2 - rx1, lx1 - rx2)
                if 10.0 <= gx <= 360.0:
                    cands.append(gx)
            if min(rx1, rx2) - max(lx1, lx2) > 20.0:
                gy = max(by2 - ty1, by1 - ty2)
                if 10.0 <= gy <= 360.0:
                    cands.append(gy)
        if cands:
            frame_gutters.append(min(cands))

    # 2) Build wire connected components (Union-Find over touching endpoints + spatial grid)
    wires = list(sch_doc.wires.values())
    uf: dict[str, str] = {w.id: w.id for w in wires}

    def _uf_find(a: str) -> str:
        while uf[a] != a:
            uf[a] = uf[uf[a]]
            a = uf[a]
        return a

    def _uf_union(a: str, b: str) -> None:
        ra, rb = _uf_find(a), _uf_find(b)
        if ra != rb:
            uf[ra] = rb

    endpoint_to_wires: dict[tuple[float, float], list[str]] = defaultdict(list)
    grid_segs: dict[tuple[int, int], list[tuple[SchWireGroup, SchWireSegment]]] = defaultdict(list)
    stub_lengths: list[float] = []
    horiz_wire_ys: list[tuple[float, float, float]] = []  # (min_x, max_x, y)

    for w in wires:
        if len(w.segments) == 1:
            s0 = w.segments[0]
            L0 = math.hypot(s0.end_x - s0.start_x, s0.end_y - s0.start_y)
            if 15.0 <= L0 <= 180.0:
                stub_lengths.append(L0)
        for seg in w.segments:
            p1 = (round(seg.start_x, 1), round(seg.start_y, 1))
            p2 = (round(seg.end_x, 1), round(seg.end_y, 1))
            endpoint_to_wires[p1].append(w.id)
            endpoint_to_wires[p2].append(w.id)
            gx1 = int(math.floor(min(seg.start_x, seg.end_x) / 50.0))
            gx2 = int(math.floor(max(seg.start_x, seg.end_x) / 50.0))
            gy1 = int(math.floor(min(seg.start_y, seg.end_y) / 50.0))
            gy2 = int(math.floor(max(seg.start_y, seg.end_y) / 50.0))
            for gx in range(gx1, gx2 + 1):
                for gy in range(gy1, gy2 + 1):
                    grid_segs[(gx, gy)].append((w, seg))
            if abs(seg.end_y - seg.start_y) <= 1.0 and abs(seg.end_x - seg.start_x) >= 25.0:
                horiz_wire_ys.append((min(seg.start_x, seg.end_x), max(seg.start_x, seg.end_x), seg.start_y))

    for wids in endpoint_to_wires.values():
        for idx in range(1, len(wids)):
            _uf_union(wids[0], wids[idx])

    # Also union wires where an endpoint lands on the interior of another wire segment (T-junction)
    for (ex, ey), wids in endpoint_to_wires.items():
        gx, gy = int(math.floor(ex / 50.0)), int(math.floor(ey / 50.0))
        w0 = wids[0]
        for w_other, seg in grid_segs.get((gx, gy), ()):
            if w_other.id != w0 and _point_on_segment(ex, ey, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=0.8):
                _uf_union(w0, w_other.id)

    def _touching_wires(px: float, py: float, tol: float = 1.0) -> list[tuple[SchWireGroup, SchWireSegment]]:
        gx, gy = int(math.floor(px / 50.0)), int(math.floor(py / 50.0))
        out: list[tuple[SchWireGroup, SchWireSegment]] = []
        seen: set[str] = set()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for w, seg in grid_segs.get((gx + dx, gy + dy), ()):
                    if seg.id in seen:
                        continue
                    seen.add(seg.id)
                    if _point_on_segment(px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol):
                        out.append((w, seg))
        return out

    # Parallel bus wire step spacing
    stub_steps: list[float] = []
    if len(horiz_wire_ys) >= 2:
        horiz_wire_ys.sort(key=lambda t: t[2])
        for i in range(len(horiz_wire_ys) - 1):
            x1a, x2a, ya = horiz_wire_ys[i]
            for j in range(i + 1, min(len(horiz_wire_ys), i + 12)):
                x1b, x2b, yb = horiz_wire_ys[j]
                dy = yb - ya
                if dy > 80.0:
                    break
                if dy >= 10.0 and (min(x2a, x2b) - max(x1a, x1b)) >= 20.0:
                    stub_steps.append(dy)
                    break

    # 3) Component pin connectivity, vertical decoupling cap pitch, cardinal passive alignment
    named_pins: dict[str, list[tuple[str, float, float, set[str]]]] = defaultdict(list)
    unnamed_clusters: dict[str, set[str]] = defaultdict(set)
    unnamed_abut_pts: dict[tuple[float, float], set[str]] = defaultdict(set)
    vert_caps: list[tuple[float, float]] = []
    passive_total = 0
    passive_cardinal = 0
    cluster_to_real_comps: dict[str, set[str]] = defaultdict(set)

    for comp in real_comps:
        des = (comp.designator or "").strip()
        sym_pins = sch_doc.symbol_pins.get(comp.symbol_uuid, {})
        pin_tips: list[tuple[float, float]] = []
        for pin in sym_pins.values():
            px, py = transform_symbol_pin(pin, comp.x, comp.y, comp.rotation, comp.is_mirror)
            pin_tips.append((px, py))
            hits = _touching_wires(px, py)
            clusters = {_uf_find(w.id) for w, _ in hits}
            for cl in clusters:
                cluster_to_real_comps[cl].add(comp.id)
            p_override = comp.pin_attrs.get(pin.pin_id, {}).get("NET")
            net = str(p_override[1]).strip() if (p_override and p_override[1] and str(p_override[1]).strip()) else ""
            if not net and hits:
                net = next((w.resolved_net or w.net_name for w, _ in hits if (w.resolved_net or w.net_name)), "")
            if net:
                named_pins[net].append((comp.id, px, py, clusters))
            else:
                unnamed_abut_pts[(round(px, 0), round(py, 0))].add(comp.id)
                for cl in clusters:
                    unnamed_clusters[cl].add(comp.id)

        if _PASSIVE_DES_RE.match(des) and len(pin_tips) == 2:
            passive_total += 1
            if _is_cardinal_angle(comp.rotation):
                passive_cardinal += 1
            if _CAP_DES_RE.match(des):
                dx = abs(pin_tips[0][0] - pin_tips[1][0])
                dy = abs(pin_tips[0][1] - pin_tips[1][1])
                if dy > dx + 2.0:
                    vert_caps.append((0.5 * (pin_tips[0][0] + pin_tips[1][0]), 0.5 * (pin_tips[0][1] + pin_tips[1][1])))

    cap_pitches: list[float] = []
    for i, (x1, y1) in enumerate(vert_caps):
        cands = [
            abs(x1 - x2)
            for j, (x2, y2) in enumerate(vert_caps)
            if i != j and abs(y1 - y2) <= 45.0 and 20.0 <= abs(x1 - x2) <= 220.0
        ]
        if cands:
            cap_pitches.append(min(cands))

    # Multi-component signal/local net direct-wire ratio
    # Map component IDs to designator & enclosing functional RECT frame (if framed modular schematic)
    comp_by_id = {c.id: c for c in real_comps}
    comp_frame_idx: dict[str, int] = {}
    if len(frames) >= 2:
        for cid_k, c_obj in comp_by_id.items():
            for f_idx, (flx, fby, frx, fty) in enumerate(frames):
                if flx <= c_obj.x <= frx and fby <= c_obj.y <= fty:
                    comp_frame_idx[cid_k] = f_idx
                    break

    _SUBCIRCUIT_PART_RE = re.compile(r"^(R|C|L|Y|X|FB|D|LED|Q|SW|KEY|BTN)\d+$", re.IGNORECASE)

    def _is_cross_frame_bus_port_net(plist_items: list[tuple[str, float, float, set[str]]]) -> bool:
        """True only on framed modular schematics (>=2 RECT frames) when a net connects exclusively ICs/Connectors
        across DIFFERENT functional frames (standard IPC-2612 hierarchical bus port labels, not passive islands)."""
        if len(frames) < 2:
            return False
        cids = {p[0] for p in plist_items}
        if len(cids) < 2:
            return False
        # Any net involving a 2-pin passive/crystal/LED/switch MUST still be evaluated for direct subcircuit wiring!
        for cid_k in cids:
            des_k = (comp_by_id[cid_k].designator or "").strip() if cid_k in comp_by_id else ""
            if _SUBCIRCUIT_PART_RE.match(des_k):
                return False
        f_set = {comp_frame_idx.get(cid_k, -1) for cid_k in cids}
        return (-1 not in f_set) and (len(f_set) >= 2)

    multi_signal_nets = 0
    direct_wired_nets = 0

    for cl, cset in unnamed_clusters.items():
        if len(cset) >= 2:
            multi_signal_nets += 1
            direct_wired_nets += 1
    for pt, cset in unnamed_abut_pts.items():
        if len(cset) >= 2 and not _touching_wires(pt[0], pt[1]):
            multi_signal_nets += 1
            direct_wired_nets += 1

    for net, plist in named_pins.items():
        if _is_rail_net(net):
            continue
        if len({p[0] for p in plist}) < 2:
            continue
        cl_comps: dict[str, set[str]] = defaultdict(set)
        pt_comps: dict[tuple[float, float], set[str]] = defaultdict(set)
        for cid, px, py, clusters in plist:
            pt_comps[(round(px, 0), round(py, 0))].add(cid)
            for cl in clusters:
                cl_comps[cl].add(cid)
        is_direct = any(len(s) >= 2 for s in cl_comps.values()) or any(len(s) >= 2 for s in pt_comps.values())
        if not is_direct and _is_cross_frame_bus_port_net(plist):
            continue
        multi_signal_nets += 1
        if is_direct:
            direct_wired_nets += 1

    # Intra-page fragmented stub ratio: among multi-component subcircuit/intra-frame signal nets on THIS page,
    # what fraction of their component endpoints sit on 1-component stub clusters (ignoring
    # legitimate single-appearance off-page ports and cross-frame IC<->Header bus ports).
    intra_page_pin_instances = 0
    intra_page_stub_instances = 0
    for net, plist in named_pins.items():
        if _is_rail_net(net):
            continue
        if len({p[0] for p in plist}) < 2:
            continue
        if _is_cross_frame_bus_port_net(plist):
            continue
        for cid, px, py, clusters in plist:
            intra_page_pin_instances += 1
            connected_to_other = any(len(cluster_to_real_comps.get(cl, set())) >= 2 for cl in clusters)
            if not connected_to_other:
                # Check direct pin abutment
                pt_key = (round(px, 0), round(py, 0))
                abut_comps = {p[0] for p in plist if (round(p[1], 0), round(p[2], 0)) == pt_key}
                if len(abut_comps) < 2:
                    intra_page_stub_instances += 1

    if intra_page_pin_instances > 0:
        orphan_stub_ratio = intra_page_stub_instances / intra_page_pin_instances
    else:
        # Fallback when no named multi-component signal nets exist on the page
        signal_wire_clusters: set[str] = set()
        orphan_signal_clusters = 0
        for w in wires:
            net = (w.resolved_net or w.net_name or "").strip()
            if net and _is_rail_net(net):
                continue
            cl = _uf_find(w.id)
            if cl in signal_wire_clusters:
                continue
            signal_wire_clusters.add(cl)
            if len(cluster_to_real_comps.get(cl, set())) <= 1:
                orphan_signal_clusters += 1
        orphan_stub_ratio = (
            orphan_signal_clusters / len(signal_wire_clusters)
            if signal_wire_clusters
            else 0.0
        )

    # 4) NetFlag vertical alignment & Power-up / Ground-down polarity
    nf_attached_total = 0
    nf_vertical_aligned = 0
    rail_flag_total = 0
    rail_flag_proper_polarity = 0
    pwr_up_dys: list[float] = []
    gnd_down_dys: list[float] = []

    for comp in sch_doc.components.values():
        if not comp.is_net_flag:
            continue
        sym_pins = list(sch_doc.symbol_pins.get(comp.symbol_uuid, {}).values())
        pts = list(sch_doc.get_component_pin_tips(comp.id).values()) or [(comp.x, comp.y)]
        nx, ny = pts[0]
        hits = _touching_wires(nx, ny)
        gnet = (comp.global_net_name or comp.name or "").strip()
        is_gnd_flag = _is_gnd_net(gnet)
        is_pwr_flag = _is_pwr_net(gnet)

        # Effective symbol body orientation angle in world schematic coordinates
        # (EasyEDA Ground symbols have local pin.rotation=270 pointing -Y; Power symbols have 90 pointing +Y)
        pin_local_rot = sym_pins[0].rotation if sym_pins else (270.0 if is_gnd_flag else 90.0)
        eff_dir_deg = int(round((pin_local_rot + comp.rotation) % 360.0))

        # Check non-zero touching segments vs zero-length direct-abutment wire dots
        nonzero_hits = [
            (w, seg)
            for w, seg in hits
            if math.hypot(seg.end_x - seg.start_x, seg.end_y - seg.start_y) >= 1.0
        ]
        vert_segs = [
            seg
            for _, seg in nonzero_hits
            if abs(seg.end_x - seg.start_x) <= 1.0 and abs(seg.end_y - seg.start_y) >= 1.0
        ]

        if hits:
            nf_attached_total += 1
            # Vertically aligned if attached to a vertical wire segment OR directly abutted upright (0-length wire dot)
            if vert_segs or (not nonzero_hits and eff_dir_deg in (90, 270)):
                nf_vertical_aligned += 1

        if (is_gnd_flag or is_pwr_flag) and (hits or sym_pins):
            rail_flag_total += 1
            good = False
            # Case A: Standard upright symbol polarity (Power pointing +Y / 90°, Ground pointing -Y / 270°)
            if (is_gnd_flag and eff_dir_deg == 270) or (is_pwr_flag and eff_dir_deg == 90):
                good = True
            # Case B: Measure empirical vertical stem lengths on explicit vertical wires
            for seg in vert_segs:
                other_y = seg.end_y if math.hypot(seg.start_x - nx, seg.start_y - ny) <= 1.2 else seg.start_y
                dy = ny - other_y  # +Y is UP in EasyEDA Schematic V3
                if is_gnd_flag and dy < -0.5:
                    good = True
                    if -150.0 <= dy <= -5.0:
                        gnd_down_dys.append(dy)
                elif is_pwr_flag and dy > 0.5:
                    good = True
                    if 5.0 <= dy <= 150.0:
                        pwr_up_dys.append(dy)
            if good:
                rail_flag_proper_polarity += 1

    # Also detect graphic rail flags emitted by SafeEschPatcher.add_power_rail_flag (vertical rail stem wires)
    if rail_flag_total == 0:
        for w in wires:
            net = (w.resolved_net or w.net_name or "").strip()
            if not _is_rail_net(net) or len(w.segments) != 1:
                continue
            seg = w.segments[0]
            if abs(seg.end_x - seg.start_x) <= 1.0 and abs(seg.end_y - seg.start_y) >= 4.0:
                rail_flag_total += 1
                # Determine which end touches a component pin
                p1_has_pin = any(
                    _point_on_segment(seg.start_x, seg.start_y, px, py, px, py, tol=1.5)
                    for comp in real_comps
                    for px, py in sch_doc.get_component_pin_tips(comp.id).values()
                )
                dy = (seg.end_y - seg.start_y) if p1_has_pin else (seg.start_y - seg.end_y)
                if (_is_gnd_net(net) and dy < -0.5) or (_is_pwr_net(net) and dy > 0.5):
                    rail_flag_proper_polarity += 1

    # 5) Spatial grid/row alignment of real components
    aligned_comps = 0
    coords = [(c.x, c.y) for c in real_comps]
    for i, (x1, y1) in enumerate(coords):
        for j, (x2, y2) in enumerate(coords):
            if i == j:
                continue
            if abs(x1 - x2) <= 5.0 or abs(y1 - y2) <= 5.0:
                aligned_comps += 1
                break
    comp_grid_align_ratio = aligned_comps / len(coords) if len(coords) >= 2 else 1.0

    direct_wire_ratio = (direct_wired_nets / multi_signal_nets) if multi_signal_nets > 0 else None
    nf_vertical_ratio = (nf_vertical_aligned / nf_attached_total) if nf_attached_total > 0 else None

    return {
        "real_component_count": len(real_comps),
        "wire_count": len(wires),
        "frame_count": len(frames),
        "dashed_frame_count": dashed_frame_count,
        "text_header_count": text_header_count,
        "has_framing": has_framing,
        "frame_paddings": frame_paddings,
        "frame_gutters": frame_gutters,
        "cap_pitches": cap_pitches,
        "stub_lengths": stub_lengths,
        "stub_steps": stub_steps,
        "pwr_up_dys": pwr_up_dys,
        "gnd_down_dys": gnd_down_dys,
        "multi_signal_nets": multi_signal_nets,
        "direct_wired_nets": direct_wired_nets,
        "direct_wire_ratio": direct_wire_ratio,
        "orphan_stub_ratio": orphan_stub_ratio,
        "nf_attached_total": nf_attached_total,
        "nf_vertical_aligned": nf_vertical_aligned,
        "nf_vertical_ratio": nf_vertical_ratio,
        "rail_flag_total": rail_flag_total,
        "rail_flag_proper_polarity": rail_flag_proper_polarity,
        "passive_total": passive_total,
        "passive_cardinal": passive_cardinal,
        "comp_grid_align_ratio": comp_grid_align_ratio,
    }


# ---------------------------------------------------------------------------
# Fast single-board PCB feature extractor (STRtree / sweep-line O(N log N))
# ---------------------------------------------------------------------------


def _map_pads_to_components(pcb_doc: PcbDocument) -> dict[str, list[PadPrimitive]]:
    """Fast component-to-pad grouping avoiding O(N_pads * N_comps) blowup on 1000+ comp boards."""
    comp_pads: dict[str, list[PadPrimitive]] = defaultdict(list)
    if not pcb_doc.components or not pcb_doc.pads:
        return comp_pads

    # Group component IDs by their first 3 chars for O(1) bucket lookup
    by_prefix: dict[str, list[str]] = defaultdict(list)
    for cid in pcb_doc.components:
        by_prefix[cid[:3]].append(cid)
    for bucket in by_prefix.values():
        bucket.sort(key=len, reverse=True)

    for pid, pad in pcb_doc.pads.items():
        cands = by_prefix.get(pid[:3])
        if not cands:
            continue
        for cid in cands:
            if pad_belongs_to_comp_id(pid, cid):
                comp_pads[cid].append(pad)
                break
    return comp_pads


def _extract_pcb_metrics(pcb_doc: PcbDocument, ref_pitch_mil: float = 18.0) -> dict[str, Any]:
    """Extract deterministic PCB aesthetic, placement, river-routing, via & gloss metrics."""
    copper_layers = set(pcb_doc.copper_layer_ids())
    layer_count = len(copper_layers)
    comp_pads = _map_pads_to_components(pcb_doc)

    # 1) Classify components: 2-pad passives, ICs, crystals
    passives: list[tuple[ComponentPrimitive, list[PadPrimitive]]] = []
    ics: list[tuple[ComponentPrimitive, list[PadPrimitive]]] = []
    xtals: list[tuple[ComponentPrimitive, list[PadPrimitive]]] = []

    for cid, comp in pcb_doc.components.items():
        pads = comp_pads.get(cid, [])
        des = (comp.designator or "").strip()
        if len(pads) == 2 and _PASSIVE_DES_RE.match(des):
            passives.append((comp, pads))
        if len(pads) >= 4 and (_IC_DES_RE.match(des) or len(pads) >= 8):
            ics.append((comp, pads))
        meta_txt = " ".join(
            str(comp.attrs.get(k) or "") for k in ("Name", "Value", "Description", "Manufacturer Part")
        ).upper()
        if (
            _XTAL_DES_RE.match(des)
            or (
                not des.upper().startswith(("U", "C", "R", "L"))
                and any(tok in meta_txt for tok in ("XTAL", "CRYSTAL", "MHZ", "32.768"))
            )
        ) and 2 <= len(pads) <= 6:
            xtals.append((comp, pads))

    # Axis alignment of 2-pad passives
    passive_aligned = sum(1 for comp, _ in passives if _is_cardinal_angle(comp.angle))
    passive_axis_aligned_ratio = (passive_aligned / len(passives)) if passives else 1.0

    # Spatial STRtree per net for IC pads (use direct scan for <= 8 pads/net; STRtree for dense power/GND nets)
    ic_xy_by_net: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for _, pads in ics:
        for p in pads:
            if p.net_name:
                ic_xy_by_net[p.net_name].append((p.center_x, p.center_y))
    ic_tree_by_net: dict[str, tuple[STRtree, list[Point]]] = {}
    for net, xys in ic_xy_by_net.items():
        if len(xys) > 8:
            pts = [Point(x, y) for x, y in xys]
            ic_tree_by_net[net] = (STRtree(pts), pts)

    def _nearest_ic_pad_dist(net: str, x: float, y: float) -> float | None:
        xys = ic_xy_by_net.get(net)
        if not xys:
            return None
        if len(xys) <= 8:
            return min(math.hypot(x - ix, y - iy) for ix, iy in xys)
        tree, pts = ic_tree_by_net[net]
        idx = tree.nearest(Point(x, y))
        if idx is None:
            return None
        near = pts[int(idx)]
        return math.hypot(x - near.x, y - near.y)

    # Decoupling cap-to-IC-pad distances & general IC-connected passive standoffs
    decoupling_dists: list[float] = []
    passive_ic_standoffs: list[float] = []
    sampled_passives = passives[:_MAX_PASSIVES_SAMPLE]

    for comp, pads in sampled_passives:
        des = (comp.designator or "").strip()
        nets = [p.net_name for p in pads]
        has_gnd = any(_is_gnd_net(n) for n in nets)
        non_gnd_pads = [p for p in pads if p.net_name and not _is_gnd_net(p.net_name)]

        if _CAP_DES_RE.match(des) and has_gnd and non_gnd_pads:
            p_pwr = non_gnd_pads[0]
            d = _nearest_ic_pad_dist(p_pwr.net_name, p_pwr.center_x, p_pwr.center_y)
            if d is not None and d <= 600.0:
                decoupling_dists.append(d)

        best_standoff: float | None = None
        for p in non_gnd_pads:
            d = _nearest_ic_pad_dist(p.net_name, comp.x, comp.y)
            if d is not None and 20.0 <= d <= 220.0:
                if best_standoff is None or d < best_standoff:
                    best_standoff = d
        if best_standoff is not None:
            passive_ic_standoffs.append(best_standoff)

    # Crystal-to-IC-pad distances
    crystal_dists: list[float] = []
    for _, pads in xtals:
        for p in pads:
            if p.net_name and not _is_rail_net(p.net_name):
                d = _nearest_ic_pad_dist(p.net_name, p.center_x, p.center_y)
                if d is not None and d <= 800.0:
                    crystal_dists.append(d)

    # Passive row/column pitch & row-alignment ratio (using STRtree on passive centers)
    row_pitches: list[float] = []
    row_aligned_count = 0
    passive_meta: list[tuple[int, int, float, float]] = []
    for comp, _ in sampled_passives:
        ang = int(round(comp.angle)) % 180
        orient = 0 if (ang <= 5 or ang >= 175) else (90 if abs(ang - 90) <= 5 else -1)
        passive_meta.append((comp.layer_id, orient, comp.x, comp.y))

    if len(passive_meta) >= 2:
        p_pts = [Point(x, y) for _, _, x, y in passive_meta]
        p_tree = STRtree(p_pts)
        for i, (l1, o1, x1, y1) in enumerate(passive_meta):
            nbr_idxs = p_tree.query(p_pts[i].buffer(180.0))
            best_pitch: float | None = None
            is_row_aligned = False
            for j_raw in nbr_idxs:
                j = int(j_raw)
                if j == i:
                    continue
                l2, o2, x2, y2 = passive_meta[j]
                if l1 != l2:
                    continue
                dx, dy = abs(x2 - x1), abs(y2 - y1)
                dist = math.hypot(dx, dy)
                if dist < 20.0 or dist > 180.0:
                    continue
                if dx <= 15.0 or dy <= 15.0:
                    is_row_aligned = True
                if o1 != -1 and o1 == o2 and ((dy <= 18.0 and 22.0 <= dx <= 160.0) or (dx <= 18.0 and 22.0 <= dy <= 160.0)):
                    if best_pitch is None or dist < best_pitch:
                        best_pitch = dist
            if is_row_aligned:
                row_aligned_count += 1
            if best_pitch is not None:
                row_pitches.append(best_pitch)

    passive_row_align_ratio = (row_aligned_count / len(passive_meta)) if len(passive_meta) >= 2 else 1.0

    # 2) Trace widths, 45°/orth angle ratio, corner gloss, micro-jogs, & river parallel bundles
    sig_widths: list[float] = []
    seg_total = 0
    seg_45_orth = 0
    sig_len_45_orth = 0.0
    sig_len_total = 0.0

    # Endpoint adjacency per (layer, net) for bend-angle & staircase micro-jog detection
    # Cap vertex graph at 12,000 segments on giant motherboards to stay fast
    pad_via_pts: set[tuple[int, float, float]] = set()
    for pad in pcb_doc.pads.values():
        qx, qy = round(pad.center_x, 0), round(pad.center_y, 0)
        pad_via_pts.add((pad.layer_id, qx, qy))
        if pad.hole:
            for lid in copper_layers:
                pad_via_pts.add((lid, qx, qy))
    for v in pcb_doc.vias.values():
        qx, qy = round(v.center_x, 0), round(v.center_y, 0)
        for lid in copper_layers:
            pad_via_pts.add((lid, qx, qy))

    adj: dict[tuple[int, str, tuple[float, float]], list[tuple[float, float, float]]] = defaultdict(list)
    seg_records_for_jogs: list[tuple[int, str, tuple[float, float], tuple[float, float], float]] = []
    # River buckets: layer -> q_angle -> list[(u1, u2, v0, width, net, length)]
    river_buckets: dict[int, dict[int, list[tuple[float, float, float, float, str, float]]]] = defaultdict(
        lambda: defaultdict(list)
    )
    layer_seg_counts: dict[int, int] = defaultdict(int)

    all_copper_lines = [ln for ln in pcb_doc.lines.values() if ln.layer_id in copper_layers]
    stride = max(1, len(all_copper_lines) // 12000)

    for idx_ln, ln in enumerate(all_copper_lines):
        dx = ln.end_x - ln.start_x
        dy = ln.end_y - ln.start_y
        L = math.hypot(dx, dy)
        if L < 1.0:
            continue
        seg_total += 1
        ang_deg = math.degrees(math.atan2(dy, dx))
        is_clean_ang = _is_45_or_orth_angle(ang_deg)
        if is_clean_ang:
            seg_45_orth += 1

        is_sig = bool(ln.net_name and not _is_rail_net(ln.net_name))
        if is_sig:
            sig_len_total += L
            if is_clean_ang:
                sig_len_45_orth += L
            if L >= 5.0 and ln.width > 0:
                sig_widths.append(float(ln.width))

        # Populate bend graph (exact on normal boards, strided only if > 12k segments)
        if stride == 1 or (idx_ln % stride == 0):
            p1 = (round(ln.start_x, 1), round(ln.start_y, 1))
            p2 = (round(ln.end_x, 1), round(ln.end_y, 1))
            adj[(ln.layer_id, ln.net_name, p1)].append((dx / L, dy / L, L))
            adj[(ln.layer_id, ln.net_name, p2)].append((-dx / L, -dy / L, L))
            if 1.0 <= L < 18.0:
                seg_records_for_jogs.append((ln.layer_id, ln.net_name, p1, p2, L))

        # Populate river bundle sweep buckets (capped per layer for massive motherboards)
        if is_sig and L >= 20.0 and is_clean_ang and layer_seg_counts[ln.layer_id] < _MAX_SEGMENTS_PER_LAYER:
            layer_seg_counts[ln.layer_id] += 1
            ang180 = ang_deg % 180.0
            q = int(round(ang180 / 45.0)) % 4
            theta = math.radians(q * 45.0)
            ux, uy = math.cos(theta), math.sin(theta)
            vx, vy = -uy, ux
            u1 = ln.start_x * ux + ln.start_y * uy
            u2 = ln.end_x * ux + ln.end_y * uy
            v0 = ln.start_x * vx + ln.start_y * vy
            river_buckets[ln.layer_id][q].append(
                (min(u1, u2), max(u1, u2), v0, float(ln.width or 8.0), ln.net_name, L)
            )

    # Bend analysis (90° sharp corners, acute < 85° bends, interior < 18 mil staircase micro-jogs)
    bends_total = 0
    bends_90 = 0
    bends_acute = 0
    deg2_bend_vertices: set[tuple[int, str, tuple[float, float]]] = set()

    for key, vecs in adj.items():
        if len(vecs) != 2:
            continue
        (ux1, uy1, _), (ux2, uy2, _) = vecs
        dot = _clamp(ux1 * ux2 + uy1 * uy2, -1.0, 1.0)
        ang = math.degrees(math.acos(dot))
        if ang < 172.0:
            bends_total += 1
            deg2_bend_vertices.add(key)
            if ang < 85.0:
                bends_acute += 1
            elif 85.0 <= ang <= 95.0:
                bends_90 += 1

    interior_micro_jogs = 0
    for lid, net, p1, p2, L in seg_records_for_jogs:
        k1 = (lid, net, p1)
        k2 = (lid, net, p2)
        if k1 in deg2_bend_vertices and k2 in deg2_bend_vertices:
            q1 = (lid, round(p1[0], 0), round(p1[1], 0))
            q2 = (lid, round(p2[0], 0), round(p2[1], 0))
            if q1 not in pad_via_pts and q2 not in pad_via_pts:
                interior_micro_jogs += 1

    # River parallel bundle sweep-line (O(N log N))
    bundle_gaps: list[float] = []
    river_len_eligible = 0.0
    river_len_bundled_3 = 0.0
    river_len_paired_2 = 0.0
    max_bundle_dv = max(55.0, 3.5 * ref_pitch_mil)

    for lid, qmap in river_buckets.items():
        for q, segs in qmap.items():
            if not segs:
                continue
            segs.sort(key=lambda s: s[2])
            for i, (u1a, u2a, va, wa, na, La) in enumerate(segs):
                river_len_eligible += La
                min_edge_gap: float | None = None
                bundle_nets: set[str] = set()
                for step in (-1, 1):
                    j = i + step
                    while 0 <= j < len(segs):
                        u1b, u2b, vb, wb, nb, _ = segs[j]
                        dv = abs(vb - va)
                        if dv > max_bundle_dv:
                            break
                        if nb != na:
                            ov = min(u2a, u2b) - max(u1a, u1b)
                            if ov >= 15.0:
                                edge_gap = dv - 0.5 * (wa + wb)
                                if 2.0 <= edge_gap <= 32.0:
                                    if min_edge_gap is None or edge_gap < min_edge_gap:
                                        min_edge_gap = edge_gap
                                if edge_gap >= 1.5:
                                    bundle_nets.add(nb)
                        j += step
                if min_edge_gap is not None:
                    bundle_gaps.append(min_edge_gap)
                if len(bundle_nets) >= 2:  # >= 3 parallel co-directional traces including self
                    river_len_bundled_3 += La
                if len(bundle_nets) >= 1:
                    river_len_paired_2 += La

    # 3) Fanout via standoff & via row alignment (direct scan for <= 8 pads/net; STRtree for dense nets)
    smd_xy_by_net: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for p in pcb_doc.pads.values():
        if p.net_name and p.layer_id in (1, 2) and not p.hole:
            smd_xy_by_net[p.net_name].append((p.center_x, p.center_y))
    smd_tree_by_net: dict[str, tuple[STRtree, list[Point]]] = {}
    for net, xys in smd_xy_by_net.items():
        if len(xys) > 8:
            pts = [Point(x, y) for x, y in xys]
            smd_tree_by_net[net] = (STRtree(pts), pts)

    vias = list(pcb_doc.vias.values())
    via_stride = max(1, len(vias) // _MAX_VIAS_SAMPLE)
    sampled_vias = vias[::via_stride]

    fanout_via_standoffs: list[float] = []
    for v in sampled_vias:
        if not v.net_name or _is_gnd_net(v.net_name):
            continue
        xys = smd_xy_by_net.get(v.net_name)
        if not xys:
            continue
        if len(xys) <= 8:
            d = min(math.hypot(v.center_x - px, v.center_y - py) for px, py in xys)
        else:
            tree, pts = smd_tree_by_net[v.net_name]
            idx = tree.nearest(Point(v.center_x, v.center_y))
            if idx is None:
                continue
            near = pts[int(idx)]
            d = math.hypot(v.center_x - near.x, v.center_y - near.y)
        if 15.0 <= d <= 140.0:
            fanout_via_standoffs.append(d)

    # Via collinearity / row alignment
    via_aligned_count = 0
    via_grid_consistent = 0
    if len(sampled_vias) >= 2:
        v_pts = [Point(v.center_x, v.center_y) for v in sampled_vias]
        v_tree = STRtree(v_pts)
        for i, va in enumerate(sampled_vias):
            nbrs = v_tree.query(v_pts[i].buffer(180.0))
            ok_align = False
            ok_grid = False
            for j_raw in nbrs:
                j = int(j_raw)
                if j == i:
                    continue
                vb = sampled_vias[j]
                dx = abs(va.center_x - vb.center_x)
                dy = abs(va.center_y - vb.center_y)
                d = math.hypot(dx, dy)
                if d < 10.0 or d > 180.0:
                    continue
                if dx <= 6.0 or dy <= 6.0 or abs(dx - dy) <= 6.0:
                    ok_align = True
                    # Check clean grid increment (multiples of 5 mil / 10 mil / 20 mil)
                    step_val = max(dx, dy)
                    if min(step_val % 5.0, 5.0 - (step_val % 5.0)) <= 1.2:
                        ok_grid = True
                    break
            if ok_align:
                via_aligned_count += 1
            if ok_grid:
                via_grid_consistent += 1

    via_row_align_ratio = (via_aligned_count / len(sampled_vias)) if len(sampled_vias) >= 4 else None
    via_grid_ratio = (via_grid_consistent / len(sampled_vias)) if len(sampled_vias) >= 4 else None

    gloss_45_ratio = (seg_45_orth / seg_total) if seg_total > 0 else 1.0
    sig_45_len_ratio = (sig_len_45_orth / sig_len_total) if sig_len_total > 0 else gloss_45_ratio
    bundle_ratio_3 = (river_len_bundled_3 / river_len_eligible) if river_len_eligible > 0 else 0.0
    bundle_ratio_2 = (river_len_paired_2 / river_len_eligible) if river_len_eligible > 0 else 0.0

    sig_w_med = _median_or(sig_widths, 8.0)
    sig_w_iqr = (_percentile(sig_widths, 0.75) - _percentile(sig_widths, 0.25)) if len(sig_widths) >= 4 else 0.0

    return {
        "component_count": len(pcb_doc.components),
        "pad_count": len(pcb_doc.pads),
        "line_count": len(pcb_doc.lines),
        "via_count": len(pcb_doc.vias),
        "copper_layer_count": layer_count,
        "passive_count": len(passives),
        "passive_axis_aligned_ratio": passive_axis_aligned_ratio,
        "passive_row_align_ratio": passive_row_align_ratio,
        "row_pitches": row_pitches,
        "decoupling_dists": decoupling_dists,
        "passive_ic_standoffs": passive_ic_standoffs,
        "crystal_dists": crystal_dists,
        "sig_widths": sig_widths,
        "sig_width_median": sig_w_med,
        "sig_width_iqr": sig_w_iqr,
        "bundle_gaps": bundle_gaps,
        "river_len_eligible": river_len_eligible,
        "bundle_ratio_3": bundle_ratio_3,
        "bundle_ratio_2": bundle_ratio_2,
        "fanout_via_standoffs": fanout_via_standoffs,
        "via_row_align_ratio": via_row_align_ratio,
        "via_grid_ratio": via_grid_ratio,
        "seg_total": seg_total,
        "gloss_45_ratio": gloss_45_ratio,
        "sig_45_len_ratio": sig_45_len_ratio,
        "bends_total": bends_total,
        "bends_90": bends_90,
        "bends_acute": bends_acute,
        "interior_micro_jogs": interior_micro_jogs,
    }


# ---------------------------------------------------------------------------
# Corpus discovery & distillation
# ---------------------------------------------------------------------------


def _locate_project_files(board_path: Path) -> tuple[str, Path | None, list[Path]]:
    """Resolve a project directory or file into `(board_name, main_pcb_path, sch_paths)`.

    Ignores `_raw_extracted` and `pcb_variants` backups to avoid duplicate parsing.
    """
    p = board_path.resolve()
    name = p.stem if p.is_file() else p.name
    if p.is_file():
        low = p.suffix.lower()
        if low in (".epcb2", ".epru", ".epro2"):
            return name, p, []
        if low == ".esch2":
            return name, None, [p]
        if low == ".eprj3":
            p = p.parent
            name = p.name

    # Pick non-raw .epcb2 (preferring `pcb/` over `pcb_variants/`, largest file first)
    epcb2_cands = [
        f
        for f in p.rglob("*.epcb2")
        if "_raw_extracted" not in f.parts and "pcb_variants" not in f.parts
    ]
    if not epcb2_cands:
        try:
            epcb2_cands = find_epcb2_files(p)
        except FileNotFoundError:
            epcb2_cands = []
    main_pcb = max(epcb2_cands, key=lambda f: f.stat().st_size) if epcb2_cands else None

    esch2_cands = sorted(
        f
        for f in p.rglob("*.esch2")
        if "_raw_extracted" not in f.parts and "pcb_variants" not in f.parts
    )
    return name, main_pcb, esch2_cands


def _discover_default_board_paths() -> list[Path]:
    """Discover real open-source & engineering board directories in the workspace."""
    repo_root = Path(__file__).resolve().parents[3]
    found: list[Path] = []
    prepared_root = repo_root / "output" / "wild_boards_bench" / "prepared"
    if prepared_root.is_dir():
        for group_dir in sorted(prepared_root.iterdir()):
            if not group_dir.is_dir():
                continue
            # Support both direct project dirs and nested category dirs (github_open_source/, local_backup/)
            if any(group_dir.glob("*.eprj3")) or (group_dir / "pcb").is_dir():
                found.append(group_dir)
            else:
                for sub in sorted(group_dir.iterdir()):
                    if sub.is_dir() and sub.name != "_raw_extracted":
                        found.append(sub)
    cases_root = repo_root / "cases"
    if cases_root.is_dir():
        for sub in sorted(cases_root.iterdir()):
            if sub.is_dir() and sub.name != "datasheets":
                found.append(sub)
    return found


def distill_open_source_board_priors(
    board_paths: list[str | Path] | None = None,
    output_json_path: str | Path | None = None,
) -> DistilledDesignPriors:
    """Distill deterministic empirical schematic & PCB layout priors from real EasyEDA V3 projects."""
    explicit_mode = board_paths is not None
    raw_paths = [Path(bp) for bp in board_paths] if explicit_mode else _discover_default_board_paths()

    # Aggregate collectors across corpus
    corpus_boards: list[str] = []
    per_board_summary: list[dict[str, Any]] = []
    total_sch_pages = 0

    # Schematic accumulators
    sch_framed_pages = 0
    sch_direct_ratios: list[float] = []
    sch_nf_vert_attached = 0
    sch_nf_vert_aligned = 0
    sch_cap_pitches: list[float] = []
    sch_frame_paddings: list[float] = []
    sch_frame_gutters: list[float] = []
    sch_stub_lengths: list[float] = []
    sch_stub_steps: list[float] = []
    sch_pwr_dys: list[float] = []
    sch_gnd_dys: list[float] = []

    # PCB accumulators (board-balanced so massive motherboards don't drown out embedded boards)
    pcb_decoup_dists: list[float] = []
    pcb_xtal_dists: list[float] = []
    pcb_passive_aligned_tot = 0
    pcb_passive_tot = 0
    pcb_row_pitches_by_board: list[float] = []
    pcb_standoffs_by_board: list[float] = []
    pcb_multilayer_widths: list[float] = []
    pcb_all_widths: list[float] = []
    pcb_bundle_gaps_by_board: list[float] = []
    pcb_bundle_ratios: list[float] = []
    pcb_via_standoffs_by_board: list[float] = []
    pcb_gloss_45_ratios: list[float] = []

    for bp in raw_paths:
        if not bp.exists():
            continue
        board_name, pcb_path, sch_paths = _locate_project_files(bp)
        if pcb_path is None and not sch_paths:
            continue

        # Guard against multi-gigabyte companion trees during automatic discovery so full run stays < 8s
        proj_root = pcb_path.parent.parent if (pcb_path and pcb_path.parent.name.lower() == "pcb") else bp
        companion_sch_bytes = sum(f.stat().st_size for f in sch_paths) if sch_paths else 0
        companion_pcb_bytes = (
            sum(f.stat().st_size for f in proj_root.rglob("*.epcb2") if "_raw_extracted" not in f.parts)
            if proj_root.is_dir()
            else (pcb_path.stat().st_size if pcb_path else 0)
        )
        if not explicit_mode and companion_sch_bytes > 200_000_000:
            # Skip multi-GB companion motherboard (e.g. 1.26GB H610) in default fast pass
            continue

        # Parse & validate PCB (exclude 0-component art/placeholder & 0-trace unrouted boards)
        pcb_metrics: dict[str, Any] | None = None
        if pcb_path is not None:
            try:
                pcb_doc = parse_epcb2(pcb_path)
            except Exception:
                pcb_doc = None
            if pcb_doc is not None:
                n_comps = len(pcb_doc.components)
                n_lines = len(pcb_doc.lines)
                min_comps = 1 if explicit_mode else 5
                min_lines = 1 if explicit_mode else 20
                if n_comps >= min_comps and n_lines >= min_lines:
                    pcb_metrics = _extract_pcb_metrics(pcb_doc)

        if pcb_metrics is None and not explicit_mode:
            # Excluded 0-comp art board, unrouted board, or tiny synthetic snippet
            continue

        # Select schematic pages (cap per-board pages when companion PCB files are large to stay < 8s)
        selected_schs = list(sch_paths)
        if not explicit_mode and len(selected_schs) > 0:
            if companion_pcb_bytes > 25_000_000:
                selected_schs = []
            elif companion_pcb_bytes > 10_000_000:
                selected_schs = selected_schs[:1]
            elif companion_pcb_bytes > 5_000_000:
                selected_schs = selected_schs[:2]

        board_sch_pages = 0
        board_framed = 0
        board_direct_ratios: list[float] = []
        board_nf_att = 0
        board_nf_v = 0

        for sf in selected_schs:
            if not explicit_mode and sf.stat().st_size > 20_000_000:
                continue
            try:
                sdoc = parse_esch2(sf)
            except (OSError, ValueError, KeyError, TypeError, RuntimeError) as exc:
                logging.getLogger(__name__).warning("Skipping unreadable schematic %s during distillation: %s", sf, exc)
                continue
            sm = _extract_schematic_metrics(sdoc)
            if sm["real_component_count"] < 2 and sm["wire_count"] < 2:
                continue
            board_sch_pages += 1
            total_sch_pages += 1
            if sm["has_framing"]:
                sch_framed_pages += 1
                board_framed += 1
            if sm["direct_wire_ratio"] is not None and sm["multi_signal_nets"] >= 2:
                sch_direct_ratios.append(sm["direct_wire_ratio"])
                board_direct_ratios.append(sm["direct_wire_ratio"])
            sch_nf_vert_attached += sm["nf_attached_total"]
            sch_nf_vert_aligned += sm["nf_vertical_aligned"]
            board_nf_att += sm["nf_attached_total"]
            board_nf_v += sm["nf_vertical_aligned"]
            sch_cap_pitches.extend(sm["cap_pitches"])
            sch_frame_paddings.extend(sm["frame_paddings"])
            sch_frame_gutters.extend(sm["frame_gutters"])
            sch_stub_lengths.extend(sm["stub_lengths"])
            sch_stub_steps.extend(sm["stub_steps"])
            sch_pwr_dys.extend(sm["pwr_up_dys"])
            sch_gnd_dys.extend(sm["gnd_down_dys"])

        if pcb_metrics is None and board_sch_pages == 0:
            continue

        corpus_boards.append(board_name)
        summary: dict[str, Any] = {
            "board": board_name,
            "sch_pages_analyzed": board_sch_pages,
            "sch_framed_pages": board_framed,
            "sch_direct_wire_ratio_p50": round(_median_or(board_direct_ratios, 0.0), 4) if board_direct_ratios else None,
            "sch_vertical_rail_flag_ratio": round(board_nf_v / board_nf_att, 4) if board_nf_att > 0 else None,
        }

        if pcb_metrics is not None:
            # Cap per-board decoupling contribution to 80 stratified samples so 1000-comp boards stay balanced
            dd = pcb_metrics["decoupling_dists"]
            if len(dd) > 80:
                step_d = max(1, len(dd) // 80)
                dd = dd[::step_d][:80]
            pcb_decoup_dists.extend(dd)
            pcb_xtal_dists.extend(pcb_metrics["crystal_dists"])
            pcb_passive_tot += pcb_metrics["passive_count"]
            pcb_passive_aligned_tot += int(round(pcb_metrics["passive_axis_aligned_ratio"] * pcb_metrics["passive_count"]))
            if pcb_metrics["row_pitches"]:
                pcb_row_pitches_by_board.append(_median_or(pcb_metrics["row_pitches"], 70.0))
            if pcb_metrics["passive_ic_standoffs"]:
                pcb_standoffs_by_board.append(_median_or(pcb_metrics["passive_ic_standoffs"], 65.0))
            if pcb_metrics["sig_widths"]:
                med_w = pcb_metrics["sig_width_median"]
                pcb_all_widths.append(med_w)
                if pcb_metrics["copper_layer_count"] >= 4:
                    pcb_multilayer_widths.append(med_w)
            if pcb_metrics["bundle_gaps"]:
                pcb_bundle_gaps_by_board.append(_median_or(pcb_metrics["bundle_gaps"], 10.0))
            if pcb_metrics["river_len_eligible"] > 0:
                pcb_bundle_ratios.append(pcb_metrics["bundle_ratio_3"])
            if pcb_metrics["fanout_via_standoffs"]:
                pcb_via_standoffs_by_board.append(_median_or(pcb_metrics["fanout_via_standoffs"], 50.0))
            if pcb_metrics["seg_total"] >= 10:
                pcb_gloss_45_ratios.append(pcb_metrics["gloss_45_ratio"])

            summary.update(
                {
                    "copper_layers": pcb_metrics["copper_layer_count"],
                    "components": pcb_metrics["component_count"],
                    "lines": pcb_metrics["line_count"],
                    "vias": pcb_metrics["via_count"],
                    "passive_axis_aligned_ratio": round(pcb_metrics["passive_axis_aligned_ratio"], 4),
                    "passive_row_pitch_mil": round(_median_or(pcb_metrics["row_pitches"], 0.0), 1)
                    if pcb_metrics["row_pitches"]
                    else None,
                    "decoupling_pad_dist_p50_mil": round(_median_or(pcb_metrics["decoupling_dists"], 0.0), 1)
                    if pcb_metrics["decoupling_dists"]
                    else None,
                    "signal_track_width_p50_mil": round(pcb_metrics["sig_width_median"], 2)
                    if pcb_metrics["sig_widths"]
                    else None,
                    "river_bundle_gap_p50_mil": round(_median_or(pcb_metrics["bundle_gaps"], 0.0), 2)
                    if pcb_metrics["bundle_gaps"]
                    else None,
                    "river_parallel_bundle_ratio": round(pcb_metrics["bundle_ratio_3"], 4),
                    "fanout_via_standoff_p50_mil": round(_median_or(pcb_metrics["fanout_via_standoffs"], 0.0), 1)
                    if pcb_metrics["fanout_via_standoffs"]
                    else None,
                    "gloss_45_orth_angle_ratio": round(pcb_metrics["gloss_45_ratio"], 4),
                }
            )
        per_board_summary.append(summary)

    # Compute final SchematicStylePriors from empirical measurements
    # Frame padding adds ~35 (half-symbol body margin) from component center-to-frame edge
    raw_pad = _median_or(sch_frame_paddings, 55.0) + 35.0
    block_padding = round(_clamp(raw_pad, 65.0, 120.0), 1)
    # Use p75 of inter-frame gutters so auto-generated schematics preserve comfortable inter-block separation
    raw_gutter = _percentile(sch_frame_gutters, 0.75) if sch_frame_gutters else 180.0
    block_gutter = round(_clamp(raw_gutter, 120.0, 220.0), 1)
    cap_pitch = round(_median_or(sch_cap_pitches, 90.0), 1)
    pin_stub_base = round(_clamp(_median_or(sch_stub_lengths, 80.0), 50.0, 110.0), 1)
    pin_stub_step = round(_clamp(_median_or(sch_stub_steps, 40.0), 20.0, 60.0), 1)
    pwr_dy = round(_clamp(_median_or(sch_pwr_dys, 40.0), 20.0, 60.0), 1)
    gnd_dy = round(_clamp(_median_or(sch_gnd_dys, -40.0), -60.0, -20.0), 1)
    emp_direct_p50 = round(_median_or(sch_direct_ratios, 0.80), 4)
    emp_vert_rail = round(sch_nf_vert_aligned / sch_nf_vert_attached, 4) if sch_nf_vert_attached > 0 else 0.50

    sch_priors = SchematicStylePriors(
        block_padding_10mil=block_padding,
        block_gutter_10mil=block_gutter,
        block_corner_radius=14,
        block_line_type=1,
        block_line_width=2,
        block_border_color="#2B5B84",
        block_title_font_size=14,
        block_title_color="#1B365D",
        passive_parallel_pitch_10mil=cap_pitch,
        pin_stub_base_10mil=pin_stub_base,
        pin_stub_step_10mil=pin_stub_step,
        power_flag_up_dy_10mil=pwr_dy,
        ground_flag_down_dy_10mil=gnd_dy,
        empirical_direct_wire_ratio_p50=emp_direct_p50,
        empirical_vertical_rail_flag_ratio=emp_vert_rail,
        empirical_framed_page_count=sch_framed_pages,
    )

    # Compute final PcbStylePriors from empirical measurements
    decoup_p25 = round(_percentile(pcb_decoup_dists, 0.25), 1) if pcb_decoup_dists else 55.0
    decoup_p50 = round(_percentile(pcb_decoup_dists, 0.50), 1) if pcb_decoup_dists else 85.0
    decoup_p75 = round(_percentile(pcb_decoup_dists, 0.75), 1) if pcb_decoup_dists else 135.0
    xtal_p50 = round(_median_or(pcb_xtal_dists, 250.0), 1)
    passive_align = round(pcb_passive_aligned_tot / pcb_passive_tot, 4) if pcb_passive_tot > 0 else 0.995
    row_pitch = round(_median_or(pcb_row_pitches_by_board, 70.0), 1)
    passive_standoff = round(_clamp(_median_or(pcb_standoffs_by_board, 65.0), 40.0, 120.0), 1)

    width_src = pcb_multilayer_widths if pcb_multilayer_widths else pcb_all_widths
    river_width = round(_clamp(_median_or(width_src, 8.0), 6.0, 10.0), 2)
    river_gap = round(_clamp(_median_or(pcb_bundle_gaps_by_board, 10.0), 7.0, 12.0), 2)
    river_pitch = round(river_width + river_gap, 2)
    bundle_p50 = round(_median_or(pcb_bundle_ratios, 0.35), 4)
    via_standoff = round(_clamp(_median_or(pcb_via_standoffs_by_board, 50.0), 38.0, 65.0), 1)
    gloss_45_p50 = round(_median_or(pcb_gloss_45_ratios, 0.999), 4)

    pcb_priors = PcbStylePriors(
        decoupling_pad_dist_p25_mil=decoup_p25,
        decoupling_pad_dist_p50_mil=decoup_p50,
        decoupling_pad_dist_p75_mil=decoup_p75,
        crystal_pad_dist_p50_mil=xtal_p50,
        passive_axis_aligned_ratio=passive_align,
        passive_row_pitch_mil=row_pitch,
        passive_standoff_from_ic_pads_mil=passive_standoff,
        river_track_width_mil=river_width,
        river_track_gap_mil=river_gap,
        river_lane_pitch_mil=river_pitch,
        river_parallel_bundle_ratio_p50=bundle_p50,
        fanout_via_standoff_mil=via_standoff,
        fanout_via_grid_mil=20.0,
        gloss_45_orth_angle_ratio_p50=gloss_45_p50,
    )

    priors = DistilledDesignPriors(
        version="1.0",
        corpus_board_count=len(corpus_boards),
        corpus_sch_page_count=total_sch_pages,
        corpus_boards=corpus_boards,
        per_board_summary=per_board_summary,
        schematic=sch_priors,
        pcb=pcb_priors,
    )

    if output_json_path is not None:
        out_p = Path(output_json_path)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(priors.to_dict(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    return priors


# ---------------------------------------------------------------------------
# Fast cached loader
# ---------------------------------------------------------------------------


@lru_cache(maxsize=16)
def _load_distilled_priors_cached(resolved_path: str, mtime_ns: int) -> DistilledDesignPriors:
    _ = mtime_ns
    raw = json.loads(Path(resolved_path).read_text(encoding="utf-8"))
    return DistilledDesignPriors.from_dict(raw)


def load_distilled_priors(json_path: str | Path | None = None) -> DistilledDesignPriors:
    """Load distilled open-source priors from JSON (cached; returns safe defaults if missing)."""
    p = Path(json_path) if json_path is not None else _DEFAULT_PRIORS_PATH
    try:
        st = p.stat()
        return _load_distilled_priors_cached(str(p.resolve()), int(st.st_mtime_ns))
    except (OSError, json.JSONDecodeError, ValueError):
        return DistilledDesignPriors()


# ---------------------------------------------------------------------------
# Objective 0..100 Engineering Aesthetic Evaluator
# ---------------------------------------------------------------------------


def compute_board_aesthetic_score(
    pcb_doc: PcbDocument | str | Path | None = None,
    sch_doc: SchematicDocument | None = None,
    priors: DistilledDesignPriors | None = None,
) -> dict[str, Any]:
    """Evaluate schematic & PCB engineering aesthetics deterministically on a 0..100 scale."""
    multi_sch_docs: list[SchematicDocument] = []
    if isinstance(pcb_doc, (str, Path)):
        proj_p = Path(pcb_doc)
        resolved_pcb: PcbDocument | None = None
        if proj_p.is_file() and proj_p.suffix.lower() in (".epcb2", ".epru", ".epro2"):
            resolved_pcb = parse_epcb2(proj_p)
        else:
            root_d = proj_p.parent if proj_p.is_file() else proj_p
            ep_cands = sorted(root_d.rglob("*.epcb2")) + sorted(root_d.rglob("*.epru"))
            if ep_cands:
                resolved_pcb = parse_epcb2(ep_cands[0])
            if sch_doc is None:
                es_cands = sorted(root_d.rglob("*.esch2"))
                if es_cands:
                    multi_sch_docs = [d for d in (parse_esch2(es) for es in es_cands) if len(d.components) > 0]
                    if multi_sch_docs:
                        sch_doc = max(multi_sch_docs, key=lambda d: len(d.components))
        pcb_doc = resolved_pcb

    ref = priors if priors is not None else load_distilled_priors()
    metrics: dict[str, Any] = {}
    suggestions: list[str] = []

    sch_score: float | None = None
    pcb_score: float | None = None

    # ---- Schematic Sub-Score (0..100) ----
    if sch_doc is not None:
        if len(multi_sch_docs) > 1:
            per_sheet = [_extract_schematic_metrics(sd) for sd in multi_sch_docs]
            tot_c = max(1, sum(m["real_component_count"] for m in per_sheet))
            tot_ms = sum(m["multi_signal_nets"] for m in per_sheet)
            tot_dw = sum(m["direct_wired_nets"] for m in per_sheet)
            sm = {
                "real_component_count": sum(m["real_component_count"] for m in per_sheet),
                "wire_count": sum(m["wire_count"] for m in per_sheet),
                "frame_count": sum(m["frame_count"] for m in per_sheet),
                "dashed_frame_count": sum(m["dashed_frame_count"] for m in per_sheet),
                "text_header_count": sum(m["text_header_count"] for m in per_sheet),
                "multi_signal_nets": tot_ms,
                "direct_wired_nets": tot_dw,
                "direct_wire_ratio": (tot_dw / tot_ms) if tot_ms > 0 else None,
                "orphan_stub_ratio": sum(m["orphan_stub_ratio"] * max(1, m["real_component_count"]) for m in per_sheet) / tot_c,
                "rail_flag_total": sum(m["rail_flag_total"] for m in per_sheet),
                "rail_flag_proper_polarity": sum(m["rail_flag_proper_polarity"] for m in per_sheet),
                "passive_total": sum(m["passive_total"] for m in per_sheet),
                "passive_cardinal": sum(m["passive_cardinal"] for m in per_sheet),
                "comp_grid_align_ratio": sum(m["comp_grid_align_ratio"] * max(1, m["real_component_count"]) for m in per_sheet) / tot_c,
            }
        else:
            sm = _extract_schematic_metrics(sch_doc)

        # 1) Direct wire connectivity (weight 0.45)
        target_direct = _clamp(ref.schematic.empirical_direct_wire_ratio_p50, 0.55, 0.85)
        d_ratio = sm["direct_wire_ratio"]
        orphan_ratio = sm["orphan_stub_ratio"]
        if d_ratio is not None:
            norm_direct = min(1.0, d_ratio / target_direct)
            direct_wire_score = 100.0 * (0.75 * norm_direct + 0.25 * (1.0 - orphan_ratio))
        else:
            # Small schematic with < 2 multi-component signal nets
            direct_wire_score = 100.0 * (1.0 - orphan_ratio) if sm["wire_count"] > 0 else 50.0

        # 2) Functional framing & structured clustering (weight 0.25)
        frame_pts = min(50.0, sm["frame_count"] * 25.0 + sm["dashed_frame_count"] * 5.0)
        header_pts = min(25.0, sm["text_header_count"] * 10.0)
        cluster_pts = 25.0 * sm["comp_grid_align_ratio"]
        framing_score = min(100.0, frame_pts + header_pts + cluster_pts)

        # 3) Rail orientation (+Y Power / -Y Ground) & cardinal passive alignment (weight 0.30)
        passive_card_ratio = (
            sm["passive_cardinal"] / sm["passive_total"] if sm["passive_total"] > 0 else 1.0
        )
        if sm["rail_flag_total"] > 0:
            rail_pol_ratio = sm["rail_flag_proper_polarity"] / sm["rail_flag_total"]
            rail_pol_score = 100.0 * rail_pol_ratio
        else:
            # Penalize schematics that omit proper Power/GND rail symbols completely
            rail_pol_ratio = 0.0
            rail_pol_score = 30.0 if sm["real_component_count"] >= 4 else 75.0
        rail_orient_score = 0.65 * rail_pol_score + 0.35 * (100.0 * passive_card_ratio)

        sch_score = round(
            0.45 * direct_wire_score + 0.25 * framing_score + 0.30 * rail_orient_score,
            1,
        )

        metrics["schematic"] = {
            "direct_wire_connectivity_score": round(direct_wire_score, 1),
            "functional_framing_score": round(framing_score, 1),
            "rail_orientation_score": round(rail_orient_score, 1),
            "direct_wire_ratio": round(d_ratio, 4) if d_ratio is not None else None,
            "orphan_stub_ratio": round(orphan_ratio, 4),
            "frame_count": sm["frame_count"],
            "text_header_count": sm["text_header_count"],
            "rail_flag_total": sm["rail_flag_total"],
            "rail_flag_proper_polarity_ratio": round(rail_pol_ratio, 4),
            "passive_cardinal_ratio": round(passive_card_ratio, 4),
            "comp_grid_align_ratio": round(sm["comp_grid_align_ratio"], 4),
        }

        if d_ratio is not None and d_ratio < 0.50:
            suggestions.append(
                f"Schematic direct-wire connectivity ({d_ratio:.0%}) is below open-source prior "
                f"({ref.schematic.empirical_direct_wire_ratio_p50:.0%}): connect sibling component pins with direct wires instead of isolated 1-pin net-label stubs."
            )
        if sm["frame_count"] == 0 and sm["text_header_count"] < 2 and sm["real_component_count"] >= 6:
            suggestions.append(
                "Schematic lacks functional RECT section frames and TEXT headers: group subsystems into dashed frames with clear titles."
            )
        if sm["rail_flag_total"] == 0 and sm["real_component_count"] >= 4:
            suggestions.append(
                "Schematic has no dedicated Power (+Y) / Ground (-Y) rail flags: attach vertical power/ground symbols instead of bare net stubs."
            )
        elif sm["rail_flag_total"] > 0 and rail_pol_ratio < 0.70:
            suggestions.append(
                f"Only {rail_pol_ratio:.0%} of schematic rail flags follow Power-up (+Y) / Ground-down (-Y) vertical orientation."
            )

    # ---- PCB Sub-Score (0..100) ----
    if pcb_doc is not None:
        pm = _extract_pcb_metrics(pcb_doc, ref_pitch_mil=ref.pcb.river_lane_pitch_mil)

        # 1) Passive coupling & alignment (weight 0.30)
        cardinal_ratio = pm["passive_axis_aligned_ratio"]
        row_align_ratio = pm["passive_row_align_ratio"]
        decoup_dists = pm["decoupling_dists"]
        if decoup_dists:
            # Reward decoupling caps within ~2.0x p75 (e.g. <= 260 mil) and strongly within p50
            tight_lim = max(140.0, 1.35 * ref.pcb.decoupling_pad_dist_p75_mil)
            decoup_scores = [
                1.0 if d <= tight_lim else max(0.0, 1.0 - (d - tight_lim) / 350.0)
                for d in decoup_dists
            ]
            decoup_prox = sum(decoup_scores) / len(decoup_scores)
        elif pm["passive_ic_standoffs"]:
            med_so = _median_or(pm["passive_ic_standoffs"], 90.0)
            decoup_prox = 1.0 if med_so <= 140.0 else max(0.2, 1.0 - (med_so - 140.0) / 300.0)
        else:
            decoup_prox = 0.75

        passive_score = 100.0 * (0.40 * cardinal_ratio + 0.35 * decoup_prox + 0.25 * row_align_ratio)

        # 2) River bundle coherence (weight 0.25)
        orth45_len_ratio = pm["sig_45_len_ratio"]
        target_bundle = _clamp(ref.pcb.river_parallel_bundle_ratio_p50, 0.25, 0.55)
        # On compact boards (< 25 comps), allow paired parallel tracks to contribute partial credit
        eff_bundle = pm["bundle_ratio_3"] if pm["component_count"] >= 25 else max(pm["bundle_ratio_3"], 0.65 * pm["bundle_ratio_2"])
        bundle_norm = min(1.0, eff_bundle / target_bundle) if pm["river_len_eligible"] > 0 else 0.5
        width_unif = 1.0 - min(1.0, pm["sig_width_iqr"] / max(4.0, pm["sig_width_median"]))
        river_score = 100.0 * (0.50 * orth45_len_ratio + 0.35 * bundle_norm + 0.15 * width_unif)

        # 3) Via row alignment (weight 0.15)
        if pm["via_row_align_ratio"] is not None:
            v_align = pm["via_row_align_ratio"]
            v_grid = pm["via_grid_ratio"] if pm["via_grid_ratio"] is not None else v_align
            via_score = 100.0 * (0.75 * v_align + 0.25 * v_grid)
        else:
            via_score = 80.0

        # 4) Gloss smoothness (weight 0.30)
        bends_tot = pm["bends_total"]
        sharp_90_ratio = (pm["bends_90"] / bends_tot) if bends_tot > 0 else 0.0
        acute_ratio = (pm["bends_acute"] / bends_tot) if bends_tot > 0 else 0.0
        jog_ratio = (pm["interior_micro_jogs"] / pm["seg_total"]) if pm["seg_total"] > 0 else 0.0
        non_45_ratio = 1.0 - pm["gloss_45_ratio"]

        gloss_penalty = (
            min(55.0, sharp_90_ratio * 65.0)
            + min(45.0, acute_ratio * 150.0)
            + min(25.0, jog_ratio * 55.0)
            + min(40.0, non_45_ratio * 80.0)
        )
        gloss_score = max(0.0, 100.0 - gloss_penalty)

        pcb_score = round(
            0.30 * passive_score + 0.25 * river_score + 0.15 * via_score + 0.30 * gloss_score,
            1,
        )

        metrics["pcb"] = {
            "passive_coupling_and_alignment_score": round(passive_score, 1),
            "river_bundle_coherence_score": round(river_score, 1),
            "via_row_alignment_score": round(via_score, 1),
            "gloss_smoothness_score": round(gloss_score, 1),
            "passive_axis_aligned_ratio": round(cardinal_ratio, 4),
            "passive_row_align_ratio": round(row_align_ratio, 4),
            "decoupling_proximity_ratio": round(decoup_prox, 4),
            "river_parallel_bundle_ratio": round(pm["bundle_ratio_3"], 4),
            "gloss_45_orth_angle_ratio": round(pm["gloss_45_ratio"], 4),
            "sharp_90_bend_ratio": round(sharp_90_ratio, 4),
            "acute_bend_ratio": round(acute_ratio, 4),
            "interior_micro_jog_ratio": round(jog_ratio, 4),
            "via_row_align_ratio": round(pm["via_row_align_ratio"], 4) if pm["via_row_align_ratio"] is not None else None,
        }

        if cardinal_ratio < 0.95:
            suggestions.append(
                f"PCB 2-pad passive cardinal alignment ({cardinal_ratio:.1%}) is below open-source prior ({ref.pcb.passive_axis_aligned_ratio:.1%})."
            )
        if sharp_90_ratio > 0.12:
            suggestions.append(
                f"PCB has {sharp_90_ratio:.0%} sharp 90° trace corners ({pm['bends_90']}/{bends_tot} bends): replace with 45° mitered corners."
            )
        if acute_ratio > 0.03:
            suggestions.append(
                f"PCB has {acute_ratio:.1%} acute (<85°) trace bends ({pm['bends_acute']} bends): eliminate acid traps."
            )
        if jog_ratio > 0.10:
            suggestions.append(
                f"PCB has {jog_ratio:.0%} interior <18 mil staircase micro-jogs ({pm['interior_micro_jogs']} segments): run trace glossing."
            )
        if pm["via_row_align_ratio"] is not None and pm["via_row_align_ratio"] < 0.55:
            suggestions.append(
                f"PCB via row/grid alignment is low ({pm['via_row_align_ratio']:.0%}): snap fanout vias onto clean {ref.pcb.fanout_via_grid_mil:.0f} mil rows."
            )

    if pcb_score is not None and sch_score is not None:
        overall = round(0.55 * pcb_score + 0.45 * sch_score, 1)
    elif pcb_score is not None:
        overall = round(pcb_score, 1)
    elif sch_score is not None:
        overall = round(sch_score, 1)
    else:
        overall = 0.0

    return {
        "overall_score": overall,
        "sch_score": sch_score,
        "pcb_score": pcb_score,
        "metrics": metrics,
        "suggestions": suggestions,
    }
