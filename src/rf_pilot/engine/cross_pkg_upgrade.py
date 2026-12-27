"""Reusable Cross-Architecture / Cross-Package MCU Upgrade Engine facade.

Backward-compatible re-export facade unifying the modular MCU upgrade pipeline:
- `upgrade_sch_builder.py`: headless schematic construction, label polish, power-pin checks & deliverables
- `upgrade_pcb_helpers.py`: fine-pitch escape, placement, inner-plane via attachment & diff chamfer helpers
- `upgrade_pcb_layout.py`: 4-layer PCB modular layout, planes & adaptive multi-layer A* routing
- `upgrade_orchestrator.py`: dual-mode (Frozen-Island vs 5-Domain Dev-Board) orchestration delegating Stage-3 to `self_heal.py`
"""

from __future__ import annotations

from .self_heal import (
    sanitize_v3_schema_files,
    transactional_ripup_and_reroute_net,
    verify_and_self_heal_pcb,
)
from .upgrade_orchestrator import (
    _should_use_island_preserving_mode,
    upgrade_mcu_cross_package,
)
from .upgrade_pcb_helpers import (
    _attach_smd_pads_to_inner_plane,
    _build_fine_pitch_escape_reservations,
    _chamfer_diff_sharp_corners_safe,
    _comp_pad_bbox,
    _find_ultra_tight_pitch_ic_nets,
    _fine_pitch_neighbor_escape_runways,
    _fine_pitch_pad_outward_normal,
    _mcu_pin_outward_target,
    _place_component_collision_free,
)
from .upgrade_pcb_layout import _layout_and_route_upgraded_4layer_pcb
from .upgrade_sch_builder import (
    _assert_imported_mcu_power_ground_nets,
    _build_schematic_and_import_pcb,
    _find_template_4layer_project,
    _postprocess_schematic_labels_clean,
    _resolve_input_epcb2,
    _write_upgrade_deliverables,
)

__all__ = [
    "_assert_imported_mcu_power_ground_nets",
    "_attach_smd_pads_to_inner_plane",
    "_build_fine_pitch_escape_reservations",
    "_build_schematic_and_import_pcb",
    "_chamfer_diff_sharp_corners_safe",
    "_comp_pad_bbox",
    "_find_template_4layer_project",
    "_find_ultra_tight_pitch_ic_nets",
    "_fine_pitch_neighbor_escape_runways",
    "_fine_pitch_pad_outward_normal",
    "_layout_and_route_upgraded_4layer_pcb",
    "_mcu_pin_outward_target",
    "_place_component_collision_free",
    "_postprocess_schematic_labels_clean",
    "_resolve_input_epcb2",
    "_should_use_island_preserving_mode",
    "_write_upgrade_deliverables",
    "sanitize_v3_schema_files",
    "transactional_ripup_and_reroute_net",
    "upgrade_mcu_cross_package",
    "verify_and_self_heal_pcb",
]
