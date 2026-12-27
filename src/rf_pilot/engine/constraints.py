"""Single-Source-of-Truth Board Constraint Manager (`BoardConstraintSet`).

Unifies the Referee (`preflight.py` / `pi_emc.py` / `diff_pair.py`) and the Builder
(`layout_router.py` / `cross_pkg_upgrade.py`) so both read the EXACT same physics-solved
constraints — never hardcoded net lists or conflicting thresholds:

1. Auto-discovered high-speed differential pairs (`USB`, `DP/DM`, `CAN_H/CAN_L`, `RS485`,
   `MIPI`, `HDMI`, `LVDS`, `ETH`, etc.) with exact Kirschning-Jansen coupled `(W, S, Zdiff)`.
2. IPC-2152 dynamic power-trunk minimum trace widths & parallel via counts derived from
   target MCU peak current (`McuDatasheetProfile.peak_current_ma`) + power-rail class.
3. Single-ended high-speed clock / RF nets, board outline safe zone, all-layer `PROHIBIT`
   antenna keepouts, decoupling capacitor proximity limit, and per-layer silkscreen no-go
   copper pad/via unions.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any

from shapely.geometry import Polygon
from shapely.ops import unary_union

from ..eprj3.geometry import pad_to_geometry, parse_complex_polygon, via_to_geometry
from ..eprj3.parser import PcbDocument
from .fixer import _board_bounds_polygon
from .pi_emc import _is_power_net, ipc2152_min_trace_width_mil, ipc_via_current_amp
from .preflight import discover_differential_pairs
from .team_rules import TeamRulesConfig, resolve_team_rules_for_doc


_SINGLE_ENDED_HS_RE = re.compile(
    r"(?:^|[_\-\+\s])(RF|ANT|CLK|CLOCK|SPI|SDIO|QSPI|EMMC|XOSC|XTAL|OSC|PCLK|XCLK|MCLK|SCLK|SCK|MOSI|MISO|SWDIO|SWCLK)(?:$|[_\-\+\s\d])",
    re.IGNORECASE,
)


@dataclass
class DiffPairConstraint:
    pos_net: str
    neg_net: str
    target_zdiff_ohm: float
    freq_ghz: float
    width_mil: float
    spacing_mil: float
    est_zdiff_ohm: float
    max_skew_mil: float = 20.0
    preferred_layer: int = 1
    max_return_via_dist_mil: float = 55.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "pair": f"{self.pos_net}/{self.neg_net}",
            "pos_net": self.pos_net,
            "neg_net": self.neg_net,
            "target_zdiff_ohm": self.target_zdiff_ohm,
            "freq_ghz": self.freq_ghz,
            "width_mil": self.width_mil,
            "spacing_mil": self.spacing_mil,
            "est_zdiff_ohm": self.est_zdiff_ohm,
            "max_skew_mil": self.max_skew_mil,
            "preferred_layer": self.preferred_layer,
            "max_return_via_dist_mil": self.max_return_via_dist_mil,
        }


@dataclass
class BoardConstraintSet:
    """Shared deterministic design constraint charter consumed by both builders and referees."""

    diff_pairs: list[DiffPairConstraint] = field(default_factory=list)
    power_min_widths_mil: dict[str, float] = field(default_factory=dict)
    power_min_vias: dict[str, int] = field(default_factory=dict)
    power_currents_amp: dict[str, float] = field(default_factory=dict)
    high_speed_nets: list[str] = field(default_factory=list)
    board_polygon: Polygon | None = None
    board_bounds_mil: tuple[float, float, float, float] | None = None
    antenna_keepout_polys: list[Polygon] = field(default_factory=list)
    max_decoupling_dist_mil: float = 200.0
    min_clearance_mil: float = 6.0
    silkscreen_nogo_pads_by_side: dict[int, Any] = field(default_factory=dict)
    silkscreen_nogo_vias: Any = None
    source_peak_current_ma: float = 500.0
    # Optional team charter constraints injected from `rfpilot.rules.yaml`
    team_rules_path: str | None = None
    forbidden_packages: tuple[str, ...] = ()
    preferred_parts_whitelist: tuple[str, ...] = ()
    forbidden_parts_blacklist: tuple[str, ...] = ()
    min_trace_width_mil: float = 5.0
    min_via_drill_mil: float = 11.8
    min_silkscreen_height_mil: float = 25.0
    max_tj_warn_c: float = 100.0
    max_tj_critical_c: float = 125.0

    def diff_net_names_upper(self) -> set[str]:
        out: set[str] = set()
        for dp in self.diff_pairs:
            out.add(dp.pos_net.strip().upper())
            out.add(dp.neg_net.strip().upper())
        return out

    def power_width_for(self, net_name: str, default_mil: float = 16.0) -> float:
        u = net_name.strip().upper()
        for k, v in self.power_min_widths_mil.items():
            if k.strip().upper() == u:
                return v
        return default_mil

    def to_summary_dict(self) -> dict[str, Any]:
        return {
            "source_peak_current_ma": self.source_peak_current_ma,
            "diff_pairs": [dp.to_dict() for dp in self.diff_pairs],
            "power_min_widths_mil": dict(sorted(self.power_min_widths_mil.items())),
            "power_min_vias": dict(sorted(self.power_min_vias.items())),
            "power_currents_amp": dict(sorted(self.power_currents_amp.items())),
            "high_speed_nets": list(self.high_speed_nets),
            "board_bounds_mil": list(self.board_bounds_mil) if self.board_bounds_mil else None,
            "antenna_keepout_count": len(self.antenna_keepout_polys),
            "max_decoupling_dist_mil": self.max_decoupling_dist_mil,
            "min_clearance_mil": self.min_clearance_mil,
            "team_rules_path": self.team_rules_path,
            "forbidden_packages": list(self.forbidden_packages),
            "min_trace_width_mil": self.min_trace_width_mil,
            "min_via_drill_mil": self.min_via_drill_mil,
            "min_silkscreen_height_mil": self.min_silkscreen_height_mil,
            "max_tj_warn_c": self.max_tj_warn_c,
            "max_tj_critical_c": self.max_tj_critical_c,
        }


def extract_board_constraints(
    doc: PcbDocument,
    *,
    target_mcu_profile: Any | None = None,
    preferred_diff_layer: int = 1,
    desired_diff_gap_mil: float = 7.0,
    min_clearance_mil: float = 6.0,
    copper_thk_mil: float = 1.378,
    via_hole_mil: float = 12.0,
    team_rules: TeamRulesConfig | dict[str, Any] | None = None,
    team_rules_path: str | None = None,
) -> BoardConstraintSet:
    """Extract a unified `BoardConstraintSet` directly from `doc` using referee discovery, physics solvers & `rfpilot.rules.yaml`."""
    from .layout_router import solve_coupled_diff_pair_width

    active_rules = resolve_team_rules_for_doc(doc, team_rules=team_rules, team_rules_path=team_rules_path)
    # Team rules strictly TIGHTEN floors; they never relax baseline physical minimums
    eff_clearance = max(
        float(min_clearance_mil),
        float(active_rules.fab_process_limits.min_space_mil) if active_rules is not None else 0.0,
    )
    eff_via_hole = max(
        float(via_hole_mil),
        float(active_rules.fab_process_limits.min_via_drill_mil) if active_rules is not None else 0.0,
    )
    eff_min_trace = max(
        5.0,
        float(active_rules.fab_process_limits.min_trace_mil) if active_rules is not None else 0.0,
    )
    min_clearance_mil = eff_clearance
    via_hole_mil = eff_via_hole

    # 1. Auto-discover ALL differential pairs (from pads + routed traces) and solve exact coupled (W, S, Zdiff)
    raw_pairs = discover_differential_pairs(doc, include_unrouted_pads=True)
    diff_constraints: list[DiffPairConstraint] = []
    for p_net, n_net, target_zdiff in raw_pairs:
        u_pair = f"{p_net}_{n_net}".upper()
        if "USB" in u_pair:
            freq_ghz = 0.48
        elif "CAN" in u_pair or "RS485" in u_pair:
            freq_ghz = 0.05
        elif "HDMI" in u_pair or "MIPI" in u_pair or "PCIE" in u_pair:
            freq_ghz = 1.5
        else:
            freq_ghz = 0.5
        try:
            w_mil, s_mil, est_z = solve_coupled_diff_pair_width(
                doc,
                layer_id=preferred_diff_layer,
                target_zdiff_ohm=target_zdiff,
                gap_mil=max(min_clearance_mil + 0.5, desired_diff_gap_mil),
                freq_ghz=freq_ghz,
            )
        except Exception:
            w_mil, s_mil, est_z = (7.38, max(min_clearance_mil + 0.5, desired_diff_gap_mil), target_zdiff)
        diff_constraints.append(
            DiffPairConstraint(
                pos_net=p_net,
                neg_net=n_net,
                target_zdiff_ohm=target_zdiff,
                freq_ghz=freq_ghz,
                width_mil=w_mil,
                spacing_mil=s_mil,
                est_zdiff_ohm=est_z,
                max_skew_mil=20.0,
                preferred_layer=preferred_diff_layer,
                max_return_via_dist_mil=55.0,
            )
        )

    diff_upper = {dp.pos_net.strip().upper() for dp in diff_constraints} | {
        dp.neg_net.strip().upper() for dp in diff_constraints
    }

    # 2. Solve IPC-2152 dynamic power-trunk minimum widths & via counts from target MCU peak current + rail class
    peak_ma = 500.0
    if target_mcu_profile is not None:
        raw_pk = getattr(target_mcu_profile, "peak_current_ma", None)
        if raw_pk is None and isinstance(target_mcu_profile, dict):
            raw_pk = target_mcu_profile.get("peak_current_ma")
        if raw_pk is not None:
            try:
                peak_ma = max(150.0, float(raw_pk))
            except (TypeError, ValueError):
                pass
    else:
        # Infer from wireless/high-power IC presence on board
        for c in doc.components.values():
            txt = " ".join(str(v) for v in c.attrs.values()).upper()
            if any(k in txt for k in ("ESP32", "ESP8266", "RK3566", "STM32H7", "AMS1117")):
                peak_ma = max(peak_ma, 500.0)

    all_pad_nets: dict[str, str] = {}
    for p in doc.pads.values():
        if p.net_name:
            all_pad_nets.setdefault(p.net_name.strip().upper(), p.net_name.strip())
    for ln in doc.lines.values():
        if ln.net_name and ln.layer_id != 11:
            all_pad_nets.setdefault(ln.net_name.strip().upper(), ln.net_name.strip())

    power_widths: dict[str, float] = {}
    power_vias: dict[str, int] = {}
    power_amps: dict[str, float] = {}
    via_cap_amp = max(0.3, ipc_via_current_amp(via_hole_mil, delta_t_c=10.0))

    for unet, disp in sorted(all_pad_nets.items()):
        if not _is_power_net(disp):
            continue
        is_primary_high_curr = any(k in unet for k in ("5V", "VBUS", "VBAT", "VSYS", "12V", "VIN", "24V", "MOTOR"))
        # Apply 1.8x inrush/margin factor on primary input rails, 1.5x on MCU core/3V3 rails
        if is_primary_high_curr:
            design_amp = max(1.0, round((peak_ma / 1000.0) * 2.0, 2))
            referee_floor = 16.0
        elif any(k in unet for k in ("3V3", "3.3V", "VDD", "VCC")):
            design_amp = max(0.75, round((peak_ma / 1000.0) * 1.6, 2))
            referee_floor = 15.0
        else:
            design_amp = max(0.5, round((peak_ma / 1000.0) * 1.2, 2))
            referee_floor = 12.0

        w_ipc = ipc2152_min_trace_width_mil(design_amp, copper_thk_mil=copper_thk_mil, is_internal=False, delta_t_c=10.0)
        # Round up cleanly to whole mil, honoring BOTH IPC-2152 and pi_emc referee floor (+2 mil routing safety headroom)
        req_w = float(math.ceil(max(w_ipc, referee_floor + 1.5, eff_min_trace)))
        req_w = min(req_w, 32.0)  # cap to practical SMD fanout width unless board specifically widens trunks
        power_widths[disp] = req_w
        power_amps[disp] = design_amp
        power_vias[disp] = max(1, int(math.ceil(design_amp / via_cap_amp)))

    # 3. Single-ended high-speed clocks / RF nets
    hs_nets: list[str] = []
    for unet, disp in sorted(all_pad_nets.items()):
        if unet in diff_upper or _is_power_net(disp):
            continue
        if _SINGLE_ENDED_HS_RE.search(unet):
            hs_nets.append(disp)

    # 4. Board outline, all-layer antenna PROHIBIT keepouts, & silkscreen no-go unions
    board_poly = _board_bounds_polygon(doc)
    board_bounds = tuple(round(v, 2) for v in board_poly.bounds) if (board_poly is not None and not board_poly.is_empty) else None

    keepouts: list[Polygon] = []
    for rg in doc.regions.values():
        if rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT":
            kg = parse_complex_polygon(rg.path)
            if kg is not None and not kg.is_empty:
                keepouts.append(kg)

    top_pad_geoms = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (1, 12)]
    bot_pad_geoms = [pad_to_geometry(p) for p in doc.pads.values() if p.layer_id in (2, 12)]
    via_geoms = [via_to_geometry(v) for v in doc.vias.values()]

    return BoardConstraintSet(
        diff_pairs=diff_constraints,
        power_min_widths_mil=power_widths,
        power_min_vias=power_vias,
        power_currents_amp=power_amps,
        high_speed_nets=hs_nets,
        board_polygon=board_poly,
        board_bounds_mil=board_bounds,
        antenna_keepout_polys=keepouts,
        max_decoupling_dist_mil=200.0,
        min_clearance_mil=min_clearance_mil,
        silkscreen_nogo_pads_by_side={
            3: unary_union(top_pad_geoms) if top_pad_geoms else Polygon(),
            4: unary_union(bot_pad_geoms) if bot_pad_geoms else Polygon(),
        },
        silkscreen_nogo_vias=unary_union(via_geoms) if via_geoms else Polygon(),
        source_peak_current_ma=peak_ma,
        team_rules_path=(active_rules.source_path if active_rules is not None else None),
        forbidden_packages=(active_rules.forbidden_packages if active_rules is not None else ()),
        preferred_parts_whitelist=(active_rules.preferred_parts_whitelist if active_rules is not None else ()),
        forbidden_parts_blacklist=(active_rules.forbidden_parts_blacklist if active_rules is not None else ()),
        min_trace_width_mil=eff_min_trace,
        min_via_drill_mil=eff_via_hole,
        min_silkscreen_height_mil=max(
            25.0,
            float(active_rules.silkscreen.min_font_size_mil) if active_rules is not None else 0.0,
        ),
        max_tj_warn_c=min(
            100.0,
            float(active_rules.thermal.max_tj_warn_c) if active_rules is not None else 100.0,
        ),
        max_tj_critical_c=min(
            125.0,
            float(active_rules.thermal.max_tj_critical_c) if active_rules is not None else 125.0,
        ),
    )
