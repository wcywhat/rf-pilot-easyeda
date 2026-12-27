"""Constraint-Aware PCB Layout Adjustment & Physics-Aware 45° Multi-Layer A* Router facade.

Backward-compatible re-export facade unifying modular routing engines:
- `router_astar.py`: placement helpers, STRtree spatial index & 45° multi-layer A* Steiner core
- `router_diff_tune.py`: coupled differential-pair routing, 45° serpentine tuning & `tune_bus_group_delay`
- `router_silkscreen.py`: collision-safe `auto_place_clean_silkscreen`
- `router_orchestrator.py`: `relocate_and_route_pcb` workflow & HTML/ECO reporting
"""

from __future__ import annotations

from .router_astar import (
    _DIRS_8,
    _HS_NET_RE,
    _PWR_NET_RE,
    _SMALL_PASSIVE_PREFIX_RE,
    _AStarCoreRouter,
    _build_layer_spatial_index,
    _choose_adaptive_grid_mil,
    _classify_net_routing_spec,
    _collect_keepouts_for_layer,
    _component_footprint_geom,
    _component_pads,
    _connect_orphaned_gnd_pads,
    _detect_ref_gnd_layer,
    _find_orphaned_gnd_pads,
    _find_safe_placement_near,
    _is_pushable_passive,
    _LayerSpatialIndex,
    _line_to_live_spec,
    _resolve_epcb2_path,
    _rip_up_committed_net,
    commit_route_to_doc_and_patcher,
    discover_signal_routing_layers,
    move_component_and_clean_stale_lines,
)
from .router_diff_tune import (
    PhysicsAwareAStarRouter,
    _CoupledDiffPairRouterMixin,
    _offset_mitered_polyline,
    _render_bus_tune_eco,
    _render_bus_tune_html,
    _verify_tuned_segments_zero_collision,
    solve_coupled_diff_pair_width,
    tune_bus_group_delay,
    tune_diff_pair_length_serpentine,
)
from .router_orchestrator import (
    _render_layout_route_eco,
    _render_layout_route_html,
    relocate_and_route_pcb,
)
from .router_silkscreen import auto_place_clean_silkscreen

__all__ = [
    "PhysicsAwareAStarRouter",
    "_DIRS_8",
    "_HS_NET_RE",
    "_PWR_NET_RE",
    "_SMALL_PASSIVE_PREFIX_RE",
    "_AStarCoreRouter",
    "_CoupledDiffPairRouterMixin",
    "_LayerSpatialIndex",
    "_build_layer_spatial_index",
    "_choose_adaptive_grid_mil",
    "_classify_net_routing_spec",
    "_collect_keepouts_for_layer",
    "_component_footprint_geom",
    "_component_pads",
    "_connect_orphaned_gnd_pads",
    "_detect_ref_gnd_layer",
    "_find_orphaned_gnd_pads",
    "_find_safe_placement_near",
    "_is_pushable_passive",
    "_line_to_live_spec",
    "_offset_mitered_polyline",
    "_render_bus_tune_eco",
    "_render_bus_tune_html",
    "_render_layout_route_eco",
    "_render_layout_route_html",
    "_resolve_epcb2_path",
    "_rip_up_committed_net",
    "_verify_tuned_segments_zero_collision",
    "auto_place_clean_silkscreen",
    "commit_route_to_doc_and_patcher",
    "discover_signal_routing_layers",
    "move_component_and_clean_stale_lines",
    "relocate_and_route_pcb",
    "solve_coupled_diff_pair_width",
    "tune_bus_group_delay",
    "tune_diff_pair_length_serpentine",
]
