"""Official lceda-pro / easyeda-pro (v4.1.70+) CLI facade.

Backward-compatible facade composing modular EasyEDA Pro bridge components:
- `lceda_bridge.py`: executable discovery, process bridge, session lifecycle & result models
- `lceda_drc.py`: headless repour, native PCB DRC & Schematic ERC
- `lceda_lcsc.py`: live LCSC System Library search, PDF fetcher & verified offline catalog
- `lceda_live_canvas.py`: active snapshot export, camera highlight & live PCB canvas sync
- `lceda_live_sch.py` / `lceda_live_sch_js.py`: live schematic edits, pour/import sync & subcircuits
"""

from __future__ import annotations

from .lceda_bridge import (
    ActiveProjectSnapshotResult,
    ActiveSnapshotResult,
    FormatValidationResult,
    HighlightResult,
    NativeDrcResult,
    NativeErcResult,
    _flatten_drc_categories,
    _LcedaBridgeMixin,
    _merge_epru_libs_with_live_pcb,
    _summarize_erc_detail,
    clear_lceda_executable_cache,
    detect_lceda_executable,
    invalidate_live_snapshot_cache,
    invalidate_session_cache,
    mil_to_sch_units,
    sch_units_to_mil,
)
from .lceda_drc import _LcedaDrcMixin
from .lceda_lcsc import (
    _OFFLINE_VERIFIED_JLCPCB_CATALOG,
    _LcedaLcscMixin,
    _norm_part_value_token,
    fetch_lcsc_device_datasheet,
    search_lcsc_components,
)
from .lceda_live_canvas import _LcedaLiveCanvasMixin
from .lceda_live_sch import _LcedaLiveSchematicMixin
from .lceda_live_sch_js import (
    _build_live_pcb_pour_sync_js,
    _build_live_schematic_ops_js,
    _normalize_pcb_pour_sync_payload,
    _normalize_sch_ops_payload,
)


class LcedaCli(
    _LcedaBridgeMixin,
    _LcedaDrcMixin,
    _LcedaLcscMixin,
    _LcedaLiveCanvasMixin,
    _LcedaLiveSchematicMixin,
):
    """Wrapper around EasyEDA Pro v4.1.70+ built-in CLI."""


__all__ = [
    "ActiveProjectSnapshotResult",
    "ActiveSnapshotResult",
    "FormatValidationResult",
    "HighlightResult",
    "LcedaCli",
    "NativeDrcResult",
    "NativeErcResult",
    "_OFFLINE_VERIFIED_JLCPCB_CATALOG",
    "_build_live_pcb_pour_sync_js",
    "_build_live_schematic_ops_js",
    "_flatten_drc_categories",
    "_merge_epru_libs_with_live_pcb",
    "_norm_part_value_token",
    "_normalize_pcb_pour_sync_payload",
    "_normalize_sch_ops_payload",
    "_summarize_erc_detail",
    "clear_lceda_executable_cache",
    "detect_lceda_executable",
    "fetch_lcsc_device_datasheet",
    "invalidate_live_snapshot_cache",
    "invalidate_session_cache",
    "mil_to_sch_units",
    "sch_units_to_mil",
    "search_lcsc_components",
]
