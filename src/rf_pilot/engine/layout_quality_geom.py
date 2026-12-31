"""v4.5 layout craftsmanship rules: acute/right-angle copper corners and same-layer acute pad exits / fine-pitch bridges."""

from __future__ import annotations

import functools
import math
import re
from collections import defaultdict
from typing import TYPE_CHECKING, Any
from shapely import affinity
from shapely.geometry import LineString, Polygon, box
from rf_pilot.eprj3.geometry import (
    is_ground_net_name,
    parse_complex_polygon,
)
from rf_pilot.eprj3.parser import ArcPrimitive, LinePrimitive, PadPrimitive, PcbDocument
from .analog_dfm_audit import _build_pad_to_comp
from .pi_emc import _is_power_net
from .rlc_audit import is_component_dnp


if TYPE_CHECKING:
    from .cad_dfm_rules import CadDfmIssue


_RF_HS_NET_RE = re.compile(
    r"(?:^|[_\-\s/])("
    r"RF\d*|ANT\w*|CLK\w*|CLOCK\w*|USB\w*|DP\d*|DM\d*|D[+-]|"
    r"TX[PN]?\d*|RX[PN]?\d*|DDR\w*|LPDDR\w*|MIPI\w*|DSI\w*|CSI\w*|"
    r"HDMI\w*|PCIE\w*|SPI\d*[_-]?(?:CLK|SCK|SCLK)|SCLK\d*|SCK\d*|"
    r"LVDS\w*|ETH\w*|RGMII\w*|RMII\w*|SDIO\w*|QSPI\w*"
    r")(?:$|[_\-\s/])",
    re.IGNORECASE,
)


_DIFF_SUFFIXES: tuple[tuple[str, str], ...] = (
    ("_DP", "_DM"),
    ("_D+", "_D-"),
    ("D+", "D-"),
    ("_TXP", "_TXN"),
    ("_RXP", "_RXN"),
    ("TXP", "TXN"),
    ("RXP", "RXN"),
    ("_P", "_N"),
    ("+", "-"),
    ("_H", "_L"),
    ("_A", "_B"),
)


_DIFF_HS_PREFIX_RE = re.compile(
    r"^(?:USB\d*|ETH\d*|MDI\d*|HDMI\d*|TMDS\d*|MIPI\w*|DSI\d*|CSI\d*|"
    r"PCIE\d*|LVDS\d*|SATA\d*|SERDES\d*|DP\d*|DIFF\w*|CAN\d*|RS485\d*|485\d*|MODBUS\d*|TX\d*|RX\d*|TD\d*|RD\d*)",
    re.IGNORECASE,
)


_UART_TX_RE = re.compile(r"^(?:((?:U?ART|USART|DBG|DEBUG|CON|CONSOLE)\d*)[_-]?)?TXD?(\d*)$", re.IGNORECASE)


_SPI_SIG_RE = re.compile(r"^(?:((?:Q?SPI|FLASH)\d*)[_-]?)?(CLK|SCLK|SCK|MOSI|MISO)$", re.IGNORECASE)


_TYPEC_KW_RE = re.compile(r"(?:TYPE[-_\s]?C|USB[-_\s]?C|USBC)", re.IGNORECASE)


_SHUNT_KW_RE = re.compile(r"(?:RSENSE|R_SENSE|SHUNT|CSENSE|ISENSE)", re.IGNORECASE)


_MILLIOHM_RE = re.compile(r"(?<![A-Za-z0-9])(\d+(?:\.\d+)?)\s*m(?:R|OHM|Ω)(?![A-Za-z0-9])")


_SENSE_IC_RE = re.compile(
    r"(?:INA\d|MAX4\d{2}|AD82\d|AD84\d|TSC\d|ZXCT\d|LM358|LM324|OPA\d|TLV\d|ADS1\d|ADC|ISENSE|CS_?AMP|SENSE|STM32|ESP32)",
    re.IGNORECASE,
)


_SENSE_NET_RE = re.compile(
    r"(?:ISENSE|CSENSE|VSENSE|SENSE[_-]?[PN+-]|SHUNT[_-]?[PN+-]|CS[_-]?[PN+-]|INA[_-]?[PN+-]|VIN[+-])",
    re.IGNORECASE,
)


def _make_issue(
    *,
    code: str,
    severity: str,
    confidence: str,
    category: str,
    message: str,
    designators: list[str] | None = None,
    net_name: str = "",
    location_mil: tuple[float, float] | None = None,
    metrics: dict[str, Any] | None = None,
) -> CadDfmIssue:
    from .cad_dfm_rules import CadDfmIssue

    return CadDfmIssue(
        code=code,
        severity=severity,
        confidence=confidence,
        category=category,
        message=message,
        designators=list(designators or []),
        net_name=net_name,
        location_mil=location_mil,
        metrics=dict(metrics or {}),
    )


@functools.lru_cache(maxsize=4096)
def _is_rf_or_hs_net(net_name: str) -> bool:
    s = (net_name or "").strip()
    if not s or is_ground_net_name(s) or _is_power_net(s):
        return False
    u = s.upper()
    if u in ("DP", "DM", "D+", "D-", "RF", "CLK", "TX", "RX", "SPI_CLK", "SCLK"):
        return True
    return bool(_RF_HS_NET_RE.search(s))


def _arc_endpoint_outward_tangents(
    arc: ArcPrimitive,
) -> tuple[tuple[float, float], tuple[float, float]] | None:
    """Return outward unit tangent vectors leaving `start` and `end` along `arc` (EasyEDA V3 +CCW/-CW)."""
    dx, dy = arc.end_x - arc.start_x, arc.end_y - arc.start_y
    chord = math.hypot(dx, dy)
    if chord < 1e-6:
        return None
    if abs(arc.angle) < 1e-4:
        ux, uy = dx / chord, dy / chord
        return (ux, uy), (-ux, -uy)
    theta = math.radians(arc.angle)
    half_sin = math.sin(abs(theta) / 2.0)
    if half_sin < 1e-7:
        ux, uy = dx / chord, dy / chord
        return (ux, uy), (-ux, -uy)
    radius = chord / (2.0 * half_sin)
    h = math.sqrt(max(radius * radius - (0.5 * chord) ** 2, 0.0))
    mx, my = 0.5 * (arc.start_x + arc.end_x), 0.5 * (arc.start_y + arc.end_y)
    nx, ny = -dy / chord, dx / chord
    sign = 1.0 if theta > 0.0 else -1.0
    if abs(arc.angle) > 180.0:
        sign = -sign
    cx, cy = mx + sign * h * nx, my + sign * h * ny

    # Radial unit vectors from center to start and end
    r1x, r1y = (arc.start_x - cx) / radius, (arc.start_y - cy) / radius
    r2x, r2y = (arc.end_x - cx) / radius, (arc.end_y - cy) / radius
    rot = 1.0 if theta > 0.0 else -1.0
    # Forward tangent along arc at start (leaving start into arc)
    t_start = (-rot * r1y, rot * r1x)
    # Backward tangent along arc at end (leaving end back into arc)
    t_end = (rot * r2y, -rot * r2x)
    return t_start, t_end


def check_copper_acute_or_right_angle_corners(doc: PcbDocument) -> list[CadDfmIssue]:
    """Detect acute acid-trap angles (`< 85°`) on traces/pours/fills and RF/HS 90° bends (`88°..92°`)."""
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    # Exact O(N) 8-mil spatial hashing with symmetric 0.8-mil boundary ghosts:
    # guarantees zero split clusters across arbitrary .5-mil/8-mil boundaries and zero 3x3 dict probes.
    v_buckets: dict[tuple[int, str, int, int], list[tuple[float, float, float, float, str, str]]] = defaultdict(list)
    nu_cache: dict[str, tuple[str, str]] = {}

    for ln in doc.lines.values():
        lid = ln.layer_id
        if lid not in cu_layers:
            continue
        dx = ln.end_x - ln.start_x
        dy = ln.end_y - ln.start_y
        if dx * dx + dy * dy < 1.0:
            continue
        raw_n = ln.net_name or ""
        cached = nu_cache.get(raw_n)
        if cached is None:
            nd = raw_n.strip()
            cached = (nd, nd.upper())
            nu_cache[raw_n] = cached
        net_disp, nu = cached
        for xe, ye, vxe, vye in ((ln.start_x, ln.start_y, dx, dy), (ln.end_x, ln.end_y, -dx, -dy)):
            gx = int(xe // 8.0)
            gy = int(ye // 8.0)
            item = (xe, ye, vxe, vye, ln.id, net_disp)
            v_buckets[(lid, nu, gx, gy)].append(item)
            fx = xe - gx * 8.0
            fy = ye - gy * 8.0
            ox = -1 if fx < 0.8 else (1 if fx > 7.2 else 0)
            oy = -1 if fy < 0.8 else (1 if fy > 7.2 else 0)
            if ox:
                v_buckets[(lid, nu, gx + ox, gy)].append(item)
            if oy:
                v_buckets[(lid, nu, gx, gy + oy)].append(item)
            if ox and oy:
                v_buckets[(lid, nu, gx + ox, gy + oy)].append(item)

    for ar in doc.arcs.values():
        lid = ar.layer_id
        if lid not in cu_layers or ar.length_mil < 1.0:
            continue
        tans = _arc_endpoint_outward_tangents(ar)
        if tans is None:
            continue
        (tsx, tsy), (tex, tey) = tans
        raw_n = ar.net_name or ""
        cached = nu_cache.get(raw_n)
        if cached is None:
            nd = raw_n.strip()
            cached = (nd, nd.upper())
            nu_cache[raw_n] = cached
        net_disp, nu = cached
        for xe, ye, vxe, vye in ((ar.start_x, ar.start_y, tsx, tsy), (ar.end_x, ar.end_y, tex, tey)):
            gx = int(xe // 8.0)
            gy = int(ye // 8.0)
            item = (xe, ye, vxe, vye, ar.id, net_disp)
            v_buckets[(lid, nu, gx, gy)].append(item)
            fx = xe - gx * 8.0
            fy = ye - gy * 8.0
            ox = -1 if fx < 0.8 else (1 if fx > 7.2 else 0)
            oy = -1 if fy < 0.8 else (1 if fy > 7.2 else 0)
            if ox:
                v_buckets[(lid, nu, gx + ox, gy)].append(item)
            if oy:
                v_buckets[(lid, nu, gx, gy + oy)].append(item)
            if ox and oy:
                v_buckets[(lid, nu, gx + ox, gy + oy)].append(item)

    # Lazy 50-mil spatial hash of pad/via anchors built ONLY when an acute-angle candidate is encountered!
    anchor_grid: dict[tuple[str, int, int], list[tuple[int, float, float, float]]] | None = None
    gnd_pour_layers = {pr.layer_id for pr in doc.pours.values() if is_ground_net_name(pr.net_name)}

    def _vertex_inside_pad_or_via(lid_v: int, net_u_v: str, x_v: float, y_v: float) -> bool:
        nonlocal anchor_grid
        if anchor_grid is None:
            anchor_grid = defaultdict(list)
            for p in doc.pads.values():
                pnet = (p.net_name or "").strip().upper()
                dp = p.default_pad if isinstance(p.default_pad, dict) else {}
                rad = max(float(dp.get("width") or 20.0), float(dp.get("height") or 20.0)) * 0.5 + 3.0
                entry = (p.layer_id, p.center_x, p.center_y, rad * rad)
                for agx in range(int((p.center_x - rad) // 50.0), int((p.center_x + rad) // 50.0) + 1):
                    for agy in range(int((p.center_y - rad) // 50.0), int((p.center_y + rad) // 50.0) + 1):
                        anchor_grid[(pnet, agx, agy)].append(entry)
            for v in doc.vias.values():
                vnet = (v.net_name or "").strip().upper()
                rad = max(float(v.via_diameter or 20.0) * 0.5 + 2.5, 12.0)
                entry = (12, v.center_x, v.center_y, rad * rad)
                for agx in range(int((v.center_x - rad) // 50.0), int((v.center_x + rad) // 50.0) + 1):
                    for agy in range(int((v.center_y - rad) // 50.0), int((v.center_y + rad) // 50.0) + 1):
                        anchor_grid[(vnet, agx, agy)].append(entry)
        cands_a = anchor_grid.get((net_u_v, int(x_v // 50.0), int(y_v // 50.0)))
        if not cands_a:
            return False
        for a_lid, ax, ay, arad2 in cands_a:
            if a_lid in (lid_v, 12):
                ddx, ddy = x_v - ax, y_v - ay
                if ddx * ddx + ddy * ddy <= arad2:
                    return True
        return False

    raw_hits: list[tuple[int, float, CadDfmIssue]] = []
    acute_cnt = 0
    right_cnt = 0
    hs_net_cache: dict[str, bool] = {}

    for (lid, _net_u, gx, gy), items in v_buckets.items():
        if acute_cnt >= 24:
            if right_cnt >= 24:
                break
            is_hs = hs_net_cache.get(_net_u)
            if is_hs is None:
                is_hs = _is_rf_or_hs_net(_net_u)
                hs_net_cache[_net_u] = is_hs
            if not is_hs:
                continue
        n_it = len(items)
        if n_it < 2:
            continue
        if n_it == 2:
            p0, p1 = items[0], items[1]
            if p0[4] == p1[4]:
                continue
            ddx, ddy = p1[0] - p0[0], p1[1] - p0[1]
            if ddx * ddx + ddy * ddy > 0.64:
                continue
            if min(int(p0[0] // 8.0), int(p1[0] // 8.0)) != gx or min(int(p0[1] // 8.0), int(p1[1] // 8.0)) != gy:
                continue
            clusters = [[p0, p1]]
        else:
            clusters = []
            used_p = [False] * n_it
            for i_p in range(n_it):
                if used_p[i_p]:
                    continue
                used_p[i_p] = True
                p0 = items[i_p]
                p0x, p0y = p0[0], p0[1]
                cl = [p0]
                for j_p in range(i_p + 1, n_it):
                    if not used_p[j_p]:
                        pj = items[j_p]
                        ddx, ddy = pj[0] - p0x, pj[1] - p0y
                        if ddx * ddx + ddy * ddy <= 0.64:
                            used_p[j_p] = True
                            cl.append(pj)
                if len(cl) >= 2:
                    if min(int(c[0] // 8.0) for c in cl) == gx and min(int(c[1] // 8.0) for c in cl) == gy:
                        clusters.append(cl)

        for bucket in clusters:
            # Deduplicate identical primitive self-loops & normalize outward direction vectors lazily
            uniq_branches: list[tuple[float, float, float, float, str, str]] = []
            seen_ids: set[str] = set()
            for it in bucket:
                pid = it[4]
                if pid not in seen_ids:
                    seen_ids.add(pid)
                    vl = math.hypot(it[2], it[3])
                    if vl <= 1e-9:
                        continue
                    uniq_branches.append((it[0], it[1], it[2] / vl, it[3] / vl, pid, it[5]))
            if len(uniq_branches) < 2:
                continue

            k = len(uniq_branches)
            net_disp = uniq_branches[0][5]

            # Check intentional collinear T-junction / cross-junction (3+ branches where 2 form ~180 deg)
            has_collinear_trunk = False
            if k >= 3:
                for a in range(k):
                    for b in range(a + 1, k):
                        dot_ab = uniq_branches[a][2] * uniq_branches[b][2] + uniq_branches[a][3] * uniq_branches[b][3]
                        if dot_ab <= -0.9848:  # >= 170 deg
                            has_collinear_trunk = True
                            break
                    if has_collinear_trunk:
                        break

            # Evaluate branch pairs for sharpest acute trap or HS 90-deg corner
            best_acute: tuple[float, str, str] | None = None
            best_right: tuple[float, str, str] | None = None
            for a in range(k):
                for b in range(a + 1, k):
                    dot_ab = uniq_branches[a][2] * uniq_branches[b][2] + uniq_branches[a][3] * uniq_branches[b][3]
                    if dot_ab > 0.08716 and dot_ab <= 0.96593:  # cos(85 deg) .. cos(15 deg) -> fast filter without acos!
                        ang = math.degrees(math.acos(max(-1.0, min(1.0, dot_ab))))
                        if 15.0 <= ang < 85.0:
                            if best_acute is None or ang < best_acute[0]:
                                best_acute = (ang, uniq_branches[a][4], uniq_branches[b][4])
                    elif (not has_collinear_trunk) and k == 2 and abs(dot_ab) <= 0.0349 and _is_rf_or_hs_net(net_disp):  # 88..92 deg
                        ang = math.degrees(math.acos(max(-1.0, min(1.0, dot_ab))))
                        if 88.0 <= ang <= 92.0:
                            if best_right is None or abs(ang - 90.0) < abs(best_right[0] - 90.0):
                                best_right = (ang, uniq_branches[a][4], uniq_branches[b][4])

            if best_acute is not None and acute_cnt < 24:
                vx = round(sum(b[0] for b in uniq_branches) / k, 2)
                vy = round(sum(b[1] for b in uniq_branches) / k, 2)
                if _vertex_inside_pad_or_via(lid, _net_u, vx, vy):
                    continue
                if k >= 3 and is_ground_net_name(net_disp) and lid in gnd_pour_layers:
                    continue
                acute_cnt += 1
                ang_v, id_a, id_b = best_acute
                raw_hits.append(
                    (
                        0,
                        ang_v,
                        _make_issue(
                            code="COPPER_ACUTE_OR_RIGHT_ANGLE_CORNER",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="dfm_manufacturability",
                            message=(
                                f"锐角酸蚀陷阱风险：L{lid} 网络 '{net_disp or 'UNNAMED'}' 在 ({vx:.1f}, {vy:.1f}) mil "
                                f"处形成 {ang_v:.1f}° 锐角拐弯 (< 85°)，蚀刻液易滞留导致过蚀断线；建议改为 45° 或圆弧倒角"
                            ),
                            net_name=net_disp,
                            location_mil=(vx, vy),
                            metrics={
                                "subkind": "acid_trap_acute_angle",
                                "source_kind": "trace",
                                "layer_id": lid,
                                "angle_deg": round(ang_v, 2),
                                "primitive_ids": [id_a, id_b],
                                "branch_count": k,
                            },
                        ),
                    )
                )
            elif best_right is not None and right_cnt < 24:
                vx = round(sum(b[0] for b in uniq_branches) / k, 2)
                vy = round(sum(b[1] for b in uniq_branches) / k, 2)
                right_cnt += 1
                ang_v, id_a, id_b = best_right
                raw_hits.append(
                    (
                        1,
                        ang_v,
                        _make_issue(
                            code="COPPER_ACUTE_OR_RIGHT_ANGLE_CORNER",
                            severity="INFO",
                            confidence="CONFIRMED",
                            category="hs_si",
                            message=(
                                f"高速/射频直角拐弯：L{lid} 高速网络 '{net_disp}' 在 ({vx:.1f}, {vy:.1f}) mil "
                                f"存在 {ang_v:.1f}° 直角走线，建议使用圆弧 (ARC) 或 45° 倒角以降低拐角寄生电容与反射"
                            ),
                            net_name=net_disp,
                            location_mil=(vx, vy),
                            metrics={
                                "subkind": "hs_right_angle_bend",
                                "source_kind": "trace",
                                "layer_id": lid,
                                "angle_deg": round(ang_v, 2),
                                "primitive_ids": [id_a, id_b],
                            },
                        ),
                    )
                )

    # Check copper POUR and solid FILL polygon vertices for acute sliver corners (< 85 deg)
    acute_warn_cnt = sum(1 for h in raw_hits if h[0] == 0)
    poly_sources: list[tuple[str, str, int, str, list[Any]]] = []
    if acute_warn_cnt < 24:
        for pr in doc.pours.values():
            if pr.layer_id in cu_layers and pr.path:
                poly_sources.append(("pour", pr.id, pr.layer_id, (pr.net_name or "").strip(), pr.path))
        for fl in doc.fills.values():
            if fl.layer_id in cu_layers and fl.fill_style in (0, 1, 2) and fl.path:
                poly_sources.append(("fill", fl.id, fl.layer_id, (fl.net_name or "").strip(), fl.path))

    for src_kind, pid, lid, net_disp, path in poly_sources:
        # Skip massive auto-poured/complex polygons (>400 tokens) to keep 1000-part motherboard audits < 1s
        tok_cnt = sum(len(sub) if isinstance(sub, (list, tuple)) else 1 for sub in path) if isinstance(path, (list, tuple)) else 0
        if tok_cnt > 400:
            continue
        try:
            geom = parse_complex_polygon(path)
        except (ValueError, TypeError, IndexError):
            continue
        if geom is None or geom.is_empty:
            continue
        polys = [g for g in (list(geom.geoms) if hasattr(geom, "geoms") else [geom]) if isinstance(g, Polygon) and not g.is_empty]
        worst_poly_hit: tuple[float, float, float] | None = None
        for pg in polys:
            ring_geom = pg.simplify(0.3, preserve_topology=True) if len(pg.exterior.coords) > 200 else pg
            if not isinstance(ring_geom, Polygon):
                continue
            coords = list(ring_geom.exterior.coords)
            if len(coords) >= 2 and math.hypot(coords[0][0] - coords[-1][0], coords[0][1] - coords[-1][1]) < 1e-4:
                coords = coords[:-1]
            n_v = len(coords)
            if n_v < 3:
                continue
            for idx in range(n_v):
                p_prev = coords[(idx - 1) % n_v]
                p_curr = coords[idx]
                p_next = coords[(idx + 1) % n_v]
                v1x, v1y = p_prev[0] - p_curr[0], p_prev[1] - p_curr[1]
                v2x, v2y = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
                l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                if l1 < 8.0 or l2 < 8.0:
                    continue
                dot_v = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
                ang = math.degrees(math.acos(dot_v))
                if 10.0 <= ang < 85.0:
                    if worst_poly_hit is None or ang < worst_poly_hit[0]:
                        worst_poly_hit = (ang, round(p_curr[0], 2), round(p_curr[1], 2))
        if worst_poly_hit is not None:
            ang_v, vx, vy = worst_poly_hit
            raw_hits.append(
                (
                    0,
                    ang_v,
                    _make_issue(
                        code="COPPER_ACUTE_OR_RIGHT_ANGLE_CORNER",
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="dfm_manufacturability",
                        message=(
                            f"覆铜锐角尖刺/酸蚀风险：L{lid} {src_kind.upper()} ({pid}, 网络 '{net_disp or 'UNNAMED'}') "
                            f"在 ({vx:.1f}, {vy:.1f}) mil 存在 {ang_v:.1f}° 锐角铜皮顶点 (< 85°)，建议切角或圆角处理"
                        ),
                        net_name=net_disp,
                        location_mil=(vx, vy),
                        metrics={
                            "subkind": "acid_trap_acute_angle",
                            "source_kind": src_kind,
                            "primitive_id": pid,
                            "layer_id": lid,
                            "angle_deg": round(ang_v, 2),
                        },
                    ),
                )
            )

    raw_hits.sort(key=lambda t: (t[0], t[1]))
    return [item[2] for item in raw_hits[:24]]


def _smd_pad_rect_axes(
    pad: PadPrimitive,
) -> tuple[tuple[float, float], tuple[float, float], float, float, str] | None:
    """Return `(u_long, u_short, half_long, half_short, ptype)` for rectangular/oval SMD pads."""
    if pad.layer_id not in (1, 2) or pad.hole:
        return None
    dp = pad.default_pad
    if not isinstance(dp, dict):
        return None
    w = float(dp.get("width") or 0.0)
    h = float(dp.get("height") or 0.0)
    if w <= 0.5 or h <= 0.5:
        return None
    ptype = str(dp.get("padType") or "RECT").upper()
    if ptype not in ("RECT", "RECTANGLE", "OVAL", "OBLONG") and abs(w - h) <= 0.5:
        return None
    rad = math.radians(float(pad.pad_angle or 0.0))
    ew = (math.cos(rad), math.sin(rad))
    eh = (-math.sin(rad), math.cos(rad))
    if w >= h:
        return ew, eh, 0.5 * w, 0.5 * h, ptype
    return eh, ew, 0.5 * h, 0.5 * w, ptype


def check_same_layer_acute_pad_exit_or_bridge(
    doc: PcbDocument,
    pad_to_comp: dict[str, str] | None = None,
) -> list[CadDfmIssue]:
    """Detect sharp acute oblique SMD pad exits (`< 38°`, allowing standard 45°/90° exits) and fine-pitch (`<= 35 mil`) bridges."""
    if not doc.pads or not doc.lines:
        return []
    if pad_to_comp is None:
        pad_to_comp, _ = _build_pad_to_comp(doc)

    # Index SMD pads (~4k) instead of L1/L2 line endpoints (~50k) into 50-mil spatial cells for O(1) early-exit lookup
    pad_grid: dict[
        tuple[int, str, int, int],
        list[tuple[PadPrimitive, str, tuple[float, float], tuple[float, float], float, float, float]],
    ] = defaultdict(list)
    pad_axes_cache: dict[str, tuple[tuple[float, float], tuple[float, float], float, float, str]] = {}
    comp_layer_net_pads: dict[tuple[str, int, str], list[PadPrimitive]] = defaultdict(list)
    dnp_cids = {cid for cid, c in doc.components.items() if is_component_dnp(c)}

    for pad in doc.pads.values():
        lid = pad.layer_id
        if lid != 1 and lid != 2:
            continue
        net = pad.net_name
        if not net:
            continue
        axes = _smd_pad_rect_axes(pad)
        if axes is None:
            continue
        cid = pad_to_comp.get(pad.id, "")
        if cid in dnp_cids:
            continue
        net_u = net.strip().upper()
        if not net_u:
            continue
        pad_axes_cache[pad.id] = axes
        if cid:
            comp_layer_net_pads[(cid, lid, net_u)].append(pad)
        u_long, u_short, half_long, half_short, _ptype = axes
        aspect = half_long / max(half_short, 0.5)
        entry = (pad, cid, u_long, u_short, half_long, half_short, aspect)
        rad = max(half_long, half_short) + 2.0
        gx_min = int((pad.center_x - rad) // 50.0)
        gx_max = int((pad.center_x + rad) // 50.0)
        gy_min = int((pad.center_y - rad) // 50.0)
        gy_max = int((pad.center_y + rad) // 50.0)
        for gx in range(gx_min, gx_max + 1):
            for gy in range(gy_min, gy_max + 1):
                pad_grid[(lid, net_u, gx, gy)].append(entry)

    if not pad_grid:
        return []

    issues: list[CadDfmIssue] = []
    # 2A. Sharp acute oblique pad exits (< 38 deg vs exited pad edge; standard 45°/90° exits pass cleanly)
    reported_pad_exits: set[str] = set()
    for ln in doc.lines.values():
        if len(issues) >= 24:
            break
        lid = ln.layer_id
        if lid != 1 and lid != 2:
            continue
        net_s = ln.net_name
        if not net_s:
            continue
        dx0 = ln.end_x - ln.start_x
        dy0 = ln.end_y - ln.start_y
        d2 = dx0 * dx0 + dy0 * dy0
        if d2 < 16.0:
            continue
        nu = net_s.strip().upper()
        if not nu:
            continue
        seg_len: float | None = None
        for in_x, in_y, out_x, out_y, sgn in (
            (ln.start_x, ln.start_y, ln.end_x, ln.end_y, 1.0),
            (ln.end_x, ln.end_y, ln.start_x, ln.start_y, -1.0),
        ):
            if len(issues) >= 24:
                break
            cands = pad_grid.get((lid, nu, int(in_x // 50.0), int(in_y // 50.0)))
            if not cands:
                continue
            for pad, cid, u_long, u_short, half_long, half_short, aspect in cands:
                if pad.id in reported_pad_exits:
                    continue
                rx, ry = in_x - pad.center_x, in_y - pad.center_y
                l0 = rx * u_long[0] + ry * u_long[1]
                s0 = rx * u_short[0] + ry * u_short[1]
                if abs(l0) > half_long + 1.5 or abs(s0) > half_short + 1.5:
                    continue
                orx, ory = out_x - pad.center_x, out_y - pad.center_y
                ol = orx * u_long[0] + ory * u_long[1]
                os_ = orx * u_short[0] + ory * u_short[1]
                if abs(ol) <= half_long + 2.0 and abs(os_) <= half_short + 2.0:
                    continue
                if seg_len is None:
                    seg_len = math.sqrt(d2)
                ux, uy = (dx0 * sgn) / seg_len, (dy0 * sgn) / seg_len
                ul = ux * u_long[0] + uy * u_long[1]
                us = ux * u_short[0] + uy * u_short[1]

                t_long = ((half_long - (l0 if ul > 0 else -l0)) / abs(ul)) if abs(ul) > 1e-5 else 1e9
                t_short = ((half_short - (s0 if us > 0 else -s0)) / abs(us)) if abs(us) > 1e-5 else 1e9

                ang_vs_long = math.degrees(math.acos(max(0.0, min(1.0, abs(ul)))))
                ang_vs_short = math.degrees(math.acos(max(0.0, min(1.0, abs(us)))))
                if t_short < t_long - 0.5:
                    exit_edge = "long_edge"
                    exit_ang = ang_vs_long
                elif t_long < t_short - 0.5:
                    exit_edge = "short_edge"
                    exit_ang = ang_vs_short
                else:
                    exit_edge = "corner_notch"
                    exit_ang = min(ang_vs_long, ang_vs_short)

                if exit_ang < 38.0:
                    reported_pad_exits.add(pad.id)
                    des = (doc.components[cid].designator or cid) if cid in doc.components else ""
                    pref = f"{des}.{pad.num}" if des and pad.num else (des or pad.id)
                    sev = "WARNING" if (exit_edge in ("long_edge", "corner_notch") and (aspect >= 1.25 or exit_ang < 30.0)) else "INFO"
                    issues.append(
                        _make_issue(
                            code="SAME_LAYER_ACUTE_PAD_EXIT_OR_BRIDGE",
                            severity=sev,
                            confidence="CONFIRMED",
                            category="dfm_manufacturability",
                            message=(
                                f"贴片焊盘斜角锐角出线：L{pad.layer_id} 焊盘 {pref} (网络 '{pad.net_name}', 旋转 {pad.pad_angle:.0f}°) "
                                f"走线自 {exit_edge} 以 {exit_ang:.1f}° (< 38°) 尖锐斜出形成酸蚀/立碑隐患；建议沿焊盘中心轴正交或 45° 出线"
                            ),
                            designators=[des] if des else [],
                            net_name=pad.net_name,
                            location_mil=(round(pad.center_x, 1), round(pad.center_y, 1)),
                            metrics={
                                "subkind": "acute_pad_exit",
                                "layer_id": pad.layer_id,
                                "pad_ref": pref,
                                "line_id": ln.id,
                                "exit_edge": exit_edge,
                                "exit_angle_deg": round(exit_ang, 2),
                                "pad_angle_deg": round(pad.pad_angle, 2),
                            },
                        )
                    )
                    if len(issues) >= 24:
                        break

    # 2B. Same-row adjacent same-net fine-pitch (<= 35 mil) SMD pads directly bridged across long-edge gap
    bridge_line_grid: dict[tuple[int, str, int, int], list[LinePrimitive]] = defaultdict(list)
    if len(issues) < 24:
        bridge_keys = {(lid_k, nu_k) for (_cid, lid_k, nu_k), gp in comp_layer_net_pads.items() if len(gp) >= 2}
        if bridge_keys:
            for ln in doc.lines.values():
                lid_l = ln.layer_id
                if (lid_l == 1 or lid_l == 2) and ln.net_name:
                    nu_l = ln.net_name.strip().upper()
                    if (lid_l, nu_l) in bridge_keys:
                        if (ln.end_x - ln.start_x) ** 2 + (ln.end_y - ln.start_y) ** 2 >= 4.0:
                            x0_l, x1_l = (ln.start_x, ln.end_x) if ln.start_x <= ln.end_x else (ln.end_x, ln.start_x)
                            y0_l, y1_l = (ln.start_y, ln.end_y) if ln.start_y <= ln.end_y else (ln.end_y, ln.start_y)
                            gx0_l, gx1_l = int(x0_l // 50.0), int(x1_l // 50.0)
                            gy0_l, gy1_l = int(y0_l // 50.0), int(y1_l // 50.0)
                            if (gx1_l - gx0_l + 1) * (gy1_l - gy0_l + 1) <= 16:
                                for bgx in range(gx0_l, gx1_l + 1):
                                    for bgy in range(gy0_l, gy1_l + 1):
                                        bridge_line_grid[(lid_l, nu_l, bgx, bgy)].append(ln)
                            else:
                                # Long bus trace: sample along segment in 40-mil steps so every crossed 50-mil cell gets it
                                seg_n = max(2, int(math.hypot(x1_l - x0_l, y1_l - y0_l) / 40.0) + 1)
                                seen_bg: set[tuple[int, int]] = set()
                                for st in range(seg_n + 1):
                                    ft = st / seg_n
                                    bcell = (int((ln.start_x + (ln.end_x - ln.start_x) * ft) // 50.0), int((ln.start_y + (ln.end_y - ln.start_y) * ft) // 50.0))
                                    if bcell not in seen_bg:
                                        seen_bg.add(bcell)
                                        bridge_line_grid[(lid_l, nu_l, bcell[0], bcell[1])].append(ln)
    for (cid, lid, net_u), grp_pads in sorted(comp_layer_net_pads.items()):
        if len(grp_pads) < 2 or len(issues) >= 24:
            continue
        des = (doc.components[cid].designator or cid) if cid in doc.components else cid
        n_p = len(grp_pads)
        for i in range(n_p):
            p1 = grp_pads[i]
            ax1 = pad_axes_cache.get(p1.id)
            if ax1 is None:
                continue
            u_long1, u_short1, hl1, hs1, _ = ax1
            if hl1 / max(hs1, 0.5) < 1.2:
                continue
            for j in range(i + 1, n_p):
                p2 = grp_pads[j]
                ax2 = pad_axes_cache.get(p2.id)
                if ax2 is None:
                    continue
                d_cc = math.hypot(p2.center_x - p1.center_x, p2.center_y - p1.center_y)
                if d_cc < 1.0 or d_cc > 35.0:
                    continue
                ang_diff = abs((p1.pad_angle - p2.pad_angle + 90.0) % 180.0 - 90.0)
                if ang_diff > 15.0:
                    continue
                dx, dy = (p2.center_x - p1.center_x) / d_cc, (p2.center_y - p1.center_y) / d_cc
                if abs(dx * u_long1[0] + dy * u_long1[1]) > 0.35 or abs(dx * u_short1[0] + dy * u_short1[1]) < 0.85:
                    continue

                mx, my = 0.5 * (p1.center_x + p2.center_x), 0.5 * (p1.center_y + p2.center_y)
                gap_span = max(1.0, d_cc - 2.0 * hs1 + 0.8)
                long_span = max(2.0, 2.0 * hl1 * 0.90)
                rad_bound = 0.5 * math.hypot(gap_span, long_span) + 2.0
                cands_near: list[LinePrimitive] = []
                seen_cid_l: set[str] = set()
                for qgx in range(int((mx - rad_bound) // 50.0), int((mx + rad_bound) // 50.0) + 1):
                    for qgy in range(int((my - rad_bound) // 50.0), int((my + rad_bound) // 50.0) + 1):
                        for cand in bridge_line_grid.get((lid, net_u, qgx, qgy), ()):
                            if cand.id in seen_cid_l:
                                continue
                            seen_cid_l.add(cand.id)
                            if not (
                                max(cand.start_x, cand.end_x) < mx - rad_bound
                                or min(cand.start_x, cand.end_x) > mx + rad_bound
                                or max(cand.start_y, cand.end_y) < my - rad_bound
                                or min(cand.start_y, cand.end_y) > my + rad_bound
                            ):
                                cands_near.append(cand)
                if not cands_near:
                    continue
                local_box = box(-0.5 * gap_span, -0.5 * long_span, 0.5 * gap_span, 0.5 * long_span)
                row_deg = math.degrees(math.atan2(u_short1[1], u_short1[0]))
                bridge_zone = affinity.translate(affinity.rotate(local_box, row_deg, origin=(0.0, 0.0)), mx, my)

                hit_line: LinePrimitive | None = None
                for cand in cands_near:
                    if LineString([(cand.start_x, cand.start_y), (cand.end_x, cand.end_y)]).intersects(bridge_zone):
                        hit_line = cand
                        break
                if hit_line is not None:
                    pnums = sorted([str(p1.num or p1.id), str(p2.num or p2.id)])
                    issues.append(
                        _make_issue(
                            code="SAME_LAYER_ACUTE_PAD_EXIT_OR_BRIDGE",
                            severity="WARNING",
                            confidence="CONFIRMED",
                            category="dfm_manufacturability",
                            message=(
                                f"密间距同网焊盘直连桥接风险：{des} L{lid} 相邻焊盘 Pin{pnums[0]}/Pin{pnums[1]} "
                                f"(网络 '{p1.net_name}', 中心距 {d_cc:.1f} mil <= 35 mil) 沿长边窄缝直接拉线短接，"
                                f"AOI 易误报连锡且阻焊桥易脱落；建议先从焊盘端部垂直引出再在焊盘区外汇合"
                            ),
                            designators=[des],
                            net_name=p1.net_name,
                            location_mil=(round(mx, 1), round(my, 1)),
                            metrics={
                                "subkind": "fine_pitch_pad_bridge",
                                "layer_id": lid,
                                "pitch_mil": round(d_cc, 2),
                                "pad_nums": pnums,
                                "line_id": hit_line.id,
                            },
                        )
                    )
    return issues[:24]
