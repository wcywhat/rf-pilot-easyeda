"""EasyEDA Pro V3 (.epcb2) parser & safe append-only patcher facade.

Backward-compatible re-export facade preserving all public and internal symbols
formerly housed directly in `eprj3/parser.py`:
- Read-only models & parser: `rf_pilot.eprj3.pcb_reader`
- Append-only PCB/SCH patcher: `rf_pilot.eprj3.pcb_patcher`
- Footprint & component insertion mixin: `rf_pilot.eprj3.pcb_patcher_footprints`
"""

from __future__ import annotations

from .multiboard import ProjectBoardInfo, inspect_project_boards, list_boards_in_project, select_target_board
from .pcb_patcher import (
    SafeEpcb2Patcher,
    patch_schematic_v3_lines,
)
from .pcb_reader import (
    MIL_TO_MM,
    MM_TO_MIL,
    ArcPrimitive,
    ComponentPrimitive,
    FillPrimitive,
    LayerInfo,
    LayerPhysInfo,
    LinePrimitive,
    PadPrimitive,
    PcbDocument,
    PouredPrimitive,
    PourPrimitive,
    RawRecord,
    RegionPrimitive,
    TeardropPrimitive,
    ViaPrimitive,
    _USEFUL_DEVICE_ATTR_KEYS,
    _discover_companion_lines,
    _parse_encoded_id_index,
    _parse_poured_target_id,
    _read_pcb_source_lines,
    _transform_v3_path,
    find_epcb2_files,
    pad_belongs_to_comp_id,
    parse_epcb2,
    parse_epcb2_line,
)

__all__ = [
    "MIL_TO_MM",
    "MM_TO_MIL",
    "ArcPrimitive",
    "ComponentPrimitive",
    "FillPrimitive",
    "LayerInfo",
    "LayerPhysInfo",
    "LinePrimitive",
    "PadPrimitive",
    "PcbDocument",
    "PourPrimitive",
    "PouredPrimitive",
    "ProjectBoardInfo",
    "RawRecord",
    "RegionPrimitive",
    "SafeEpcb2Patcher",
    "TeardropPrimitive",
    "ViaPrimitive",
    "_USEFUL_DEVICE_ATTR_KEYS",
    "_discover_companion_lines",
    "_parse_encoded_id_index",
    "_parse_poured_target_id",
    "_read_pcb_source_lines",
    "_transform_v3_path",
    "find_epcb2_files",
    "inspect_project_boards",
    "list_boards_in_project",
    "pad_belongs_to_comp_id",
    "parse_epcb2",
    "parse_epcb2_line",
    "patch_schematic_v3_lines",
    "select_target_board",
]
