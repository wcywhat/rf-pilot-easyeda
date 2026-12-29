"""Tests for One-Click JLCPCB Manufacturing Pack Exporter (`export_manufacturing_pack`)."""

from __future__ import annotations

import csv
import json
import shutil
import zipfile
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.eda.lceda_cli import FormatValidationResult, NativeDrcResult, detect_lceda_executable
from rf_pilot.engine import manufacturing as mfg_mod
from rf_pilot.engine.manufacturing import export_manufacturing_pack
from rf_pilot.engine.preflight import PreflightFinding


def _rec(rec_type: str, rec_id: str, ticket: int, inner: dict[str, Any]) -> str:
    outer = json.dumps({"type": rec_type, "ticket": ticket, "id": rec_id}, separators=(",", ":"))
    body = json.dumps(inner, separators=(",", ":"), ensure_ascii=False)
    return f"{outer}||{body}|"


def _write_synthetic_4layer_pcb(
    pcb_path: Path,
    *,
    inject_short: bool = False,
) -> Path:
    """Create a minimal deterministic 4-layer V3 .epcb2 with BOM/CPL/impedance/DFM features."""
    lines: list[str] = [
        _rec("DOCHEAD", "DOCHEAD", 0, {"docType": "PCB", "uuid": "pcb_mfg_test_0001", "client": "test"}),
        # Copper layers: L1 (Top), L15 (Inner1 GND), L17 (Inner2 PWR), L2 (Bottom)
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "TopLayer", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",17]', 3, {"layerType": "PLANE", "layerName": "Inner2_PWR", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "BottomLayer", "use": True}),
        _rec("LAYER", '["LAYER",50]', 5, {"layerType": "SUBSTRATE", "layerName": "Prepreg_7628", "use": True}),
        _rec("LAYER", '["LAYER",51]', 6, {"layerType": "SUBSTRATE", "layerName": "Core_FR4", "use": True}),
        _rec("LAYER", '["LAYER",52]', 7, {"layerType": "SUBSTRATE", "layerName": "Prepreg_7628_Bot", "use": True}),
        # Physical stackup (LAYER_PHYS)
        _rec("LAYER_PHYS", '["LAYER_PHYS",1]', 10, {"material": "COPPER", "thickness": 1.378, "zIndex": 1}),
        _rec(
            "LAYER_PHYS",
            '["LAYER_PHYS",50]',
            11,
            {"material": "FR4_7628", "thickness": 8.2835, "permittivity": 4.6, "lossTangent": 0.02, "zIndex": 2},
        ),
        _rec("LAYER_PHYS", '["LAYER_PHYS",15]', 12, {"material": "COPPER", "thickness": 0.598, "zIndex": 3}),
        _rec(
            "LAYER_PHYS",
            '["LAYER_PHYS",51]',
            13,
            {"material": "FR4_CORE", "thickness": 41.93, "permittivity": 4.5, "lossTangent": 0.02, "zIndex": 4},
        ),
        _rec("LAYER_PHYS", '["LAYER_PHYS",17]', 14, {"material": "COPPER", "thickness": 0.598, "zIndex": 5}),
        _rec(
            "LAYER_PHYS",
            '["LAYER_PHYS",52]',
            15,
            {"material": "FR4_7628", "thickness": 8.2835, "permittivity": 4.6, "lossTangent": 0.02, "zIndex": 6},
        ),
        _rec("LAYER_PHYS", '["LAYER_PHYS",2]', 16, {"material": "COPPER", "thickness": 1.378, "zIndex": 7}),
        # Board outline: (100, 200) -> (1100, 700) mil => 1000 x 500 mil => 25.400 x 12.700 mm
        _rec("LINE", "out1", 20, {"layerId": 11, "startX": 100, "startY": 200, "endX": 1100, "endY": 200, "width": 6}),
        _rec("LINE", "out2", 21, {"layerId": 11, "startX": 1100, "startY": 200, "endX": 1100, "endY": 700, "width": 6}),
        _rec("LINE", "out3", 22, {"layerId": 11, "startX": 1100, "startY": 700, "endX": 100, "endY": 700, "width": 6}),
        _rec("LINE", "out4", 23, {"layerId": 11, "startX": 100, "startY": 700, "endX": 100, "endY": 200, "width": 6}),
        # Clean traces: USB diff pair (6 mil) + +5V power trunk (18 mil)
        _rec("LINE", "tr_dp", 30, {"layerId": 1, "netName": "USB_DP", "startX": 200, "startY": 400, "endX": 500, "endY": 400, "width": 6.0}),
        _rec("LINE", "tr_dm", 31, {"layerId": 1, "netName": "USB_DM", "startX": 200, "startY": 420, "endX": 500, "endY": 420, "width": 6.0}),
        _rec("LINE", "tr_5v", 32, {"layerId": 1, "netName": "+5V", "startX": 200, "startY": 550, "endX": 700, "endY": 550, "width": 18.0}),
        # Vias (12 mil drill / 24 mil OD)
        _rec("VIA", "via_gnd1", 40, {"netName": "GND", "centerX": 800, "centerY": 300, "holeDiameter": 12.0, "viaDiameter": 24.0}),
        _rec("VIA", "via_5v1", 41, {"netName": "+5V", "centerX": 700, "centerY": 550, "holeDiameter": 14.0, "viaDiameter": 28.0}),
        # Components:
        # 1) R1, R2 (Top), R10 (Bottom, -90 deg -> 270) — identical (10k, 0603, C25804, Basic Part)
        _rec(
            "COMPONENT",
            "cmp_r1",
            50,
            {
                "layerId": 1,
                "x": 200.0,
                "y": 300.0,
                "angle": 0.0,
                "attrs": {
                    "Designator": "R1",
                    "Value": "10k",
                    "Supplier Footprint": "0603",
                    "Supplier Part": "C25804",
                    "JLCPCB Part Class": "Basic Part",
                    "Manufacturer Part": "0603WAF1002T5E",
                    "Add into BOM": "yes",
                },
            },
        ),
        _rec(
            "COMPONENT",
            "cmp_r2",
            51,
            {
                "layerId": 1,
                "x": 350.0,
                "y": 300.0,
                "angle": 90.0,
                "attrs": {
                    "Designator": "R2",
                    "Value": "10k",
                    "Supplier Footprint": "0603",
                    "Supplier Part": "C25804",
                    "JLCPCB Part Class": "Basic Part",
                    "Manufacturer Part": "0603WAF1002T5E",
                    "Add into BOM": "yes",
                },
            },
        ),
        _rec(
            "COMPONENT",
            "cmp_r10",
            52,
            {
                "layerId": 2,
                "x": 600.0,
                "y": 450.0,
                "angle": -90.0,
                "attrs": {
                    "Designator": "R10",
                    "Value": "10k",
                    "Supplier Footprint": "0603",
                    "Supplier Part": "C25804",
                    "JLCPCB Part Class": "Basic Part",
                    "Manufacturer Part": "0603WAF1002T5E",
                    "Add into BOM": "yes",
                },
            },
        ),
        # 2) C1 (Top, angle 450 -> 90, Basic Part)
        _rec(
            "COMPONENT",
            "cmp_c1",
            53,
            {
                "layerId": 1,
                "x": 500.0,
                "y": 300.0,
                "angle": 450.0,
                "attrs": {
                    "Designator": "C1",
                    "Value": "100nF",
                    "Supplier Footprint": "0402",
                    "Supplier Part": "C1525",
                    "JLCPCB Part Class": "Basic Part",
                    "Manufacturer Part": "CL05B104KO5NNNC",
                    "Add into BOM": "yes",
                },
            },
        ),
        # 3) U1 (Top, angle 360 -> 0, Extended Part)
        _rec(
            "COMPONENT",
            "cmp_u1",
            54,
            {
                "layerId": 1,
                "x": 900.0,
                "y": 500.0,
                "angle": 360.0,
                "attrs": {
                    "Designator": "U1",
                    "Value": "ESP32-S3",
                    "Supplier Footprint": "QFN-56",
                    "Supplier Part": "C2913202",
                    "JLCPCB Part Class": "Extended Part",
                    "Manufacturer Part": "ESP32-S3-WROOM-1-N16R8",
                    "Add into BOM": "yes",
                },
            },
        ),
        # 4) DNP / NC parts (MUST be skipped in BOM and CPL)
        _rec(
            "COMPONENT",
            "cmp_r3",
            55,
            {
                "layerId": 1,
                "x": 420.0,
                "y": 600.0,
                "angle": 0.0,
                "attrs": {
                    "Designator": "R3",
                    "Value": "DNP",
                    "Supplier Footprint": "0402",
                    "Supplier Part": "C25744",
                    "Add into BOM": "no",
                },
            },
        ),
        _rec(
            "COMPONENT",
            "cmp_c2",
            56,
            {
                "layerId": 1,
                "x": 460.0,
                "y": 600.0,
                "angle": 0.0,
                "attrs": {
                    "Designator": "C2",
                    "Value": "NC",
                    "Supplier Footprint": "0402",
                },
            },
        ),
        # 5) Fiducial and Mounting Holes (MUST be skipped in BOM and CPL)
        _rec(
            "COMPONENT",
            "cmp_fid1",
            57,
            {
                "layerId": 1,
                "x": 150.0,
                "y": 250.0,
                "angle": 0.0,
                "attrs": {
                    "Designator": "FID1",
                    "Value": "Fiducial",
                    "FootprintName": "Fiducial_1mm",
                },
            },
        ),
        _rec(
            "COMPONENT",
            "cmp_mh1",
            58,
            {
                "layerId": 1,
                "x": 1050.0,
                "y": 650.0,
                "angle": 0.0,
                "attrs": {
                    "Designator": "MH1",
                    "Value": "M3",
                    "FootprintName": "MountingHole_3.2mm",
                },
            },
        ),
        _rec(
            "COMPONENT",
            "cmp_h1",
            59,
            {
                "layerId": 1,
                "x": 150.0,
                "y": 650.0,
                "angle": 0.0,
                "attrs": {
                    "Designator": "H1",
                    "Value": "M3_Hole",
                    "FootprintName": "Hole_3.2mm",
                },
            },
        ),
    ]

    if inject_short:
        # Deliberate crossing short on Layer 1: SIG_SHORT_A intersects SIG_SHORT_B (0 mil clearance)
        lines.append(
            _rec(
                "LINE",
                "tr_short_a",
                70,
                {"layerId": 1, "netName": "SIG_SHORT_A", "startX": 750, "startY": 350, "endX": 850, "endY": 350, "width": 8.0},
            )
        )
        lines.append(
            _rec(
                "LINE",
                "tr_short_b",
                71,
                {"layerId": 1, "netName": "SIG_SHORT_B", "startX": 800, "startY": 300, "endX": 800, "endY": 400, "width": 8.0},
            )
        )

    pcb_path.parent.mkdir(parents=True, exist_ok=True)
    pcb_path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return pcb_path


def test_offline_bom_grouping_dnp_skipping_cpl_accuracy_and_fab_notes(tmp_path: Path) -> None:
    pcb_file = _write_synthetic_4layer_pcb(tmp_path / "synth_board" / "pcb" / "PCB1.epcb2")
    out_dir = tmp_path / "mfg_out"

    res = export_manufacturing_pack(pcb_file, out_dir, run_lceda_export=False)

    assert res["ok"] is True
    assert res["exported"] is True
    assert res["status"] == "EXPORTED_OFFLINE"
    assert res["gerber_exported"] is False
    assert res["lceda_used"] is False

    # 1. Verify BOM CSV (utf-8-sig, exact columns, grouping R1,R2,R10, Basic vs Extended, DNP/mech skipped)
    bom_path = Path(res["artifacts"]["bom_jlcpcb_smt_csv"])
    assert bom_path.is_file()
    assert bom_path.read_bytes().startswith(b"\xef\xbb\xbf")  # utf-8-sig

    with bom_path.open("r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
        assert f.seek(0) == 0
        header = next(csv.reader(f))

    assert header == [
        "Comment",
        "Designator",
        "Footprint",
        "JLCPCB Part #",
        "JLCPCB Part Class",
        "Manufacturer Part",
    ]
    assert len(rows) == 3  # (R1,R2,R10), C1, U1

    by_des = {r["Designator"]: r for r in rows}
    assert "R1,R2,R10" in by_des
    assert by_des["R1,R2,R10"]["Comment"] == "10k"
    assert by_des["R1,R2,R10"]["Footprint"] == "0603"
    assert by_des["R1,R2,R10"]["JLCPCB Part #"] == "C25804"
    assert by_des["R1,R2,R10"]["JLCPCB Part Class"] == "Basic Part"
    assert by_des["R1,R2,R10"]["Manufacturer Part"] == "0603WAF1002T5E"

    assert by_des["C1"]["JLCPCB Part Class"] == "Basic Part"
    assert by_des["U1"]["JLCPCB Part Class"] == "Extended Part"

    # Skipped DNP / NC / Fiducials / Mounting Holes
    all_bom_des = {d for row in rows for d in row["Designator"].split(",")}
    for skipped in ("R3", "C2", "FID1", "MH1", "H1"):
        assert skipped not in all_bom_des

    bom_sum = res["bom_summary"]
    assert bom_sum["total_populated_parts"] == 5
    assert bom_sum["grouped_bom_rows"] == 3
    assert bom_sum["basic_part_count"] == 4
    assert bom_sum["extended_part_count"] == 1
    assert set(bom_sum["skipped_dnp_designators"]) == {"R3", "C2"}
    assert set(bom_sum["skipped_mechanical_designators"]) == {"FID1", "MH1", "H1"}

    # 2. Verify CPL CSV (utf-8-sig, mm relative to board outline bottom-left (100, 200) mil, Layer, Rotation [0, 360))
    cpl_path = Path(res["artifacts"]["cpl_jlcpcb_smt_csv"])
    assert cpl_path.is_file()
    assert cpl_path.read_bytes().startswith(b"\xef\xbb\xbf")

    with cpl_path.open("r", encoding="utf-8-sig", newline="") as f:
        cpl_rows = list(csv.DictReader(f))
        assert f.seek(0) == 0
        cpl_header = next(csv.reader(f))

    assert cpl_header == ["Designator", "Mid X", "Mid Y", "Layer", "Rotation"]
    assert len(cpl_rows) == 5
    cpl_by_des = {r["Designator"]: r for r in cpl_rows}

    # R1 at (200, 300) mil -> relative (100, 100) mil -> (2.5400mm, 2.5400mm), Top, 0
    assert cpl_by_des["R1"] == {
        "Designator": "R1",
        "Mid X": "2.5400mm",
        "Mid Y": "2.5400mm",
        "Layer": "Top",
        "Rotation": "0",
    }
    # R10 at (600, 450) mil -> relative (500, 250) mil -> (12.7000mm, 6.3500mm), Bottom, -90 -> 270
    assert cpl_by_des["R10"] == {
        "Designator": "R10",
        "Mid X": "12.7000mm",
        "Mid Y": "6.3500mm",
        "Layer": "Bottom",
        "Rotation": "270",
    }
    # C1 at (500, 300) mil -> relative (400, 100) mil -> (10.1600mm, 2.5400mm), Top, 450 -> 90
    assert cpl_by_des["C1"]["Mid X"] == "10.1600mm"
    assert cpl_by_des["C1"]["Mid Y"] == "2.5400mm"
    assert cpl_by_des["C1"]["Layer"] == "Top"
    assert cpl_by_des["C1"]["Rotation"] == "90"
    # U1 at (900, 500) mil -> relative (800, 300) mil -> (20.3200mm, 7.6200mm), Top, 360 -> 0
    assert cpl_by_des["U1"]["Mid X"] == "20.3200mm"
    assert cpl_by_des["U1"]["Mid Y"] == "7.6200mm"
    assert cpl_by_des["U1"]["Rotation"] == "0"

    for row in cpl_rows:
        rot_v = float(row["Rotation"])
        assert 0.0 <= rot_v < 360.0
    for skipped in ("R3", "C2", "FID1", "MH1", "H1"):
        assert skipped not in cpl_by_des

    assert res["cpl_summary"]["top_part_count"] == 4
    assert res["cpl_summary"]["bottom_part_count"] == 1

    # 3. Verify fab_notes.md content
    fab_path = Path(res["artifacts"]["fab_notes_md"])
    assert fab_path.is_file()
    fab_text = fab_path.read_text(encoding="utf-8")
    assert "25.40 mm × 12.70 mm" in fab_text
    assert "4 Layers" in fab_text
    assert "FR4_7628" in fab_text
    assert "USB_DP" in fab_text and "USB_DM" in fab_text
    assert "6.00 mil" in fab_text  # observed min trace width
    assert "12.00 mil" in fab_text  # observed min via drill
    assert "50 Ω Single-Ended Microstrip Reference" in fab_text
    assert res["board_summary"]["ref_50ohm_width_mil"] is not None
    assert res["board_summary"]["ref_50ohm_width_mil"] > 10.0
    assert "Basic Parts" in fab_text and "Extended Parts" in fab_text
    assert "OFFLINE-ONLY" in fab_text
    assert "Pre-Fab DRC & Format Sign-Off" in fab_text


def test_prefab_safety_gate_blocks_clearance_short_and_force_overrides(tmp_path: Path) -> None:
    pcb_short = _write_synthetic_4layer_pcb(tmp_path / "short_board.epcb2", inject_short=True)
    out_blocked = tmp_path / "out_blocked"
    out_forced = tmp_path / "out_forced"

    # Gate blocks without force=True and writes ZERO fab deliverables
    blocked = export_manufacturing_pack(pcb_short, out_blocked, force=False, run_lceda_export=False)
    assert blocked["ok"] is False
    assert blocked["status"] == "BLOCKED_BY_DRC"
    assert blocked["exported"] is False
    assert blocked["gate_summary"]["offline_clearance_count"] > 0
    assert "clearance" in blocked["reason"].lower()
    assert not out_blocked.exists()

    # force=True cleanly overrides the gate and generates deterministic outputs
    forced = export_manufacturing_pack(pcb_short, out_forced, force=True, run_lceda_export=False)
    assert forced["ok"] is True
    assert forced["exported"] is True
    assert forced["forced_override"] is True
    assert forced["gate_summary"]["forced_override"] is True
    assert (out_forced / "bom_jlcpcb_smt.csv").is_file()
    assert (out_forced / "cpl_jlcpcb_smt.csv").is_file()
    assert (out_forced / "fab_notes.md").is_file()
    assert "force=True" in (out_forced / "fab_notes.md").read_text(encoding="utf-8")


def test_prefab_safety_gate_native_drc_and_format_blocking_and_graceful_beta_quirk(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    proj_dir = tmp_path / "mock_proj"
    proj_dir.mkdir()
    (proj_dir / "mock_proj.eprj3").write_text("{}", encoding="utf-8")
    _write_synthetic_4layer_pcb(proj_dir / "pcb" / "PCB1.epcb2", inject_short=False)

    monkeypatch.setattr(mfg_mod, "detect_lceda_executable", lambda: Path("C:/fake/lceda-pro.exe"))

    # Case A: Native DRC reports clearance error -> must block when force=False
    class _FakeCliClearanceFail:
        def __init__(self, executable=None):
            self.closed = False

        def format_validate(self, source_file):
            return FormatValidationResult(ok=True, error_count=0, warning_count=0, info_count=0)

        def run_native_drc(self, eprj3_file, **kwargs):
            return NativeDrcResult(
                ran=True,
                passed=False,
                summary="clearanceErrors=2",
                clearance_error_count=2,
                total_leaf_errors=2,
                by_category={"Clearance Error": 2},
            )

        def open_project(self, eprj3_file, headless=True):
            return "sid-fake-1"

        def invoke(self, session_id, code, timeout=45):
            if "getAllPcbsInfo" in code:
                return {"ok": True, "value": {"pcbs": [{"uuid": "pcb-u1"}]}}
            if "openDocument" in code:
                return {"ok": True, "value": {"ok": True, "tabId": "tab-1"}}
            # Simulate EasyEDA beta API quirk on export
            return {"ok": False, "error": {"code": "BETA_ERR", "message": "simulated beta quirk"}}

        def close_session(self, session_id, destroy=True):
            self.closed = True
            return {"ok": True}

    monkeypatch.setattr(mfg_mod, "LcedaCli", _FakeCliClearanceFail)

    out_blk = tmp_path / "native_blocked"
    res_blk = export_manufacturing_pack(proj_dir, out_blk, force=False, run_lceda_export=True)
    assert res_blk["ok"] is False
    assert res_blk["status"] == "BLOCKED_BY_DRC"
    assert res_blk["exported"] is False
    assert res_blk["gate_summary"]["drc_clearance"] == 2
    assert not out_blk.exists()

    # With force=True, deterministic pack still succeeds even if live beta export errors out!
    out_frc = tmp_path / "native_forced"
    res_frc = export_manufacturing_pack(proj_dir, out_frc, force=True, run_lceda_export=True)
    assert res_frc["ok"] is True
    assert res_frc["exported"] is True
    assert res_frc["status"] == "EXPORTED_WITH_WARNINGS"
    assert res_frc["gerber_exported"] is False
    assert "gerber" in res_frc["lceda_errors"]
    assert (out_frc / "bom_jlcpcb_smt.csv").is_file()
    assert (out_frc / "cpl_jlcpcb_smt.csv").is_file()
    assert (out_frc / "fab_notes.md").is_file()

    # Native DRC that never completed must block too, not silently pass as a clean board
    class _FakeCliDrcNotRun(_FakeCliClearanceFail):
        def run_native_drc(self, eprj3_file, **kwargs):
            raise TimeoutError("simulated DRC timeout")

    monkeypatch.setattr(mfg_mod, "LcedaCli", _FakeCliDrcNotRun)
    out_nr = tmp_path / "drc_not_run"
    res_nr = export_manufacturing_pack(proj_dir, out_nr, force=False, run_lceda_export=True)
    assert res_nr["status"] == "BLOCKED_BY_DRC"
    assert "simulated DRC timeout" in res_nr["reason"]
    assert not out_nr.exists()

    # Unconnected nets block as well
    class _FakeCliUnconnected(_FakeCliClearanceFail):
        def run_native_drc(self, eprj3_file, **kwargs):
            return NativeDrcResult(ran=True, passed=False, summary="", clearance_error_count=0, total_leaf_errors=1, by_category={"Connection Error": 1})

    monkeypatch.setattr(mfg_mod, "LcedaCli", _FakeCliUnconnected)
    res_uc = export_manufacturing_pack(proj_dir, tmp_path / "unconnected", force=False, run_lceda_export=True)
    assert res_uc["status"] == "BLOCKED_BY_DRC"
    assert "unconnected" in res_uc["reason"]

    # Case B: PCB format validation error -> must block when force=False
    class _FakeCliFormatFail(_FakeCliClearanceFail):
        def format_validate(self, source_file):
            return FormatValidationResult(ok=False, error_count=3, warning_count=0, info_count=0)

    monkeypatch.setattr(mfg_mod, "LcedaCli", _FakeCliFormatFail)
    out_fmt = tmp_path / "fmt_blocked"
    res_fmt = export_manufacturing_pack(proj_dir, out_fmt, force=False, run_lceda_export=True)
    assert res_fmt["ok"] is False
    assert res_fmt["status"] == "BLOCKED_BY_DRC"
    assert res_fmt["gate_summary"]["pcb_format_errors"] == 3
    assert not out_fmt.exists()


@pytest.mark.skipif(
    detect_lceda_executable() is None,
    reason="EasyEDA Pro (lceda-pro) desktop CLI is not installed",
)
def test_live_lceda_export_manufacturing_pack_full_board_reshape_4layer(tmp_path: Path) -> None:
    case_src = Path(__file__).resolve().parents[1] / "cases" / "full_board_reshape_4layer"
    assert case_src.is_dir()
    case_dir = tmp_path / "full_board_reshape_4layer"
    shutil.copytree(case_src, case_dir)

    before = {str(f.relative_to(case_dir)): f.read_bytes() for f in case_dir.rglob("*") if f.is_file()}
    out_dir = tmp_path / "mfg_live_4layer"
    res = export_manufacturing_pack(
        case_dir,
        out_dir,
        force=False,
        run_lceda_export=True,
        include_3d_step=True,
    )

    assert res["ok"] is True, f"Unexpected failure: {res}"
    assert res["exported"] is True
    assert res["status"] == "EXPORTED_LIVE"
    assert res["lceda_used"] is True
    assert res["gerber_exported"] is True

    gate = res["gate_summary"]
    assert gate["pcb_format_errors"] == 0
    assert gate["sch_format_errors"] == 0
    assert gate["drc_ran"] is True
    assert gate["drc_clearance"] == 0

    # 1. Verify official Gerber ZIP archive exists, is non-empty, valid, and has real Gerber + drill layers
    gerber_zip = Path(res["gerber_zip_path"])
    assert gerber_zip.name == "Gerber_full_board_reshape_4layer.zip"
    assert gerber_zip.is_file()
    assert gerber_zip.stat().st_size > 1000

    with zipfile.ZipFile(gerber_zip, "r") as zf:
        assert zf.testzip() is None
        names = zf.namelist()
        inner_gnd = zf.read(next(n for n in names if n.upper().endswith(".G1")))
    assert names == res["gerber_files"]
    # The case ships with unfilled pours; without a repour the fab would receive a board with no ground plane
    assert b"G36" in inner_gnd, "Inner GND layer has no filled copper region"
    assert {str(f.relative_to(case_dir)): f.read_bytes() for f in case_dir.rglob("*") if f.is_file()} == before, "Source project was modified"
    assert len(names) >= 5
    upper_names = [n.upper() for n in names]
    assert any(n.endswith(".GTL") for n in upper_names), f"Missing Top copper Gerber in {names}"
    assert any(n.endswith(".GBL") for n in upper_names), f"Missing Bottom copper Gerber in {names}"
    assert any(n.endswith(".GKO") for n in upper_names), f"Missing BoardOutline Gerber in {names}"
    assert any(n.endswith(".DRL") for n in upper_names), f"Missing Excellon drill file in {names}"

    # 2. Verify official EasyEDA CPL, BOM, and 3D STEP
    pnp_off = Path(res["artifacts"]["pick_and_place_official_csv"])
    bom_off = Path(res["artifacts"]["bom_official_csv"])
    step_3d = Path(res["artifacts"]["step_3d"])
    assert pnp_off.is_file() and pnp_off.stat().st_size > 50
    assert bom_off.is_file() and bom_off.stat().st_size > 50
    assert step_3d.is_file() and step_3d.stat().st_size > 200
    assert step_3d.read_bytes().startswith(b"ISO-10303-21;")

    # 3. Verify deterministic offline BOM, CPL, and fab_notes.md alongside live outputs
    bom_det = Path(res["artifacts"]["bom_jlcpcb_smt_csv"])
    cpl_det = Path(res["artifacts"]["cpl_jlcpcb_smt_csv"])
    fab_md = Path(res["artifacts"]["fab_notes_md"])
    assert bom_det.is_file() and cpl_det.is_file() and fab_md.is_file()

    # R2 in cases/full_board_reshape_4layer is DNP (Add into BOM=no, Value=DNP) -> skipped
    assert "R2" in res["bom_summary"]["skipped_dnp_designators"]
    assert "LIVE EasyEDA Pro Official Export" in fab_md.read_text(encoding="utf-8")
    assert "Gerber_full_board_reshape_4layer.zip" in fab_md.read_text(encoding="utf-8")


def test_gate_blocks_component_body_overlap_even_offline(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    pcb = _write_synthetic_4layer_pcb(tmp_path / "b.epcb2")
    real = mfg_mod.run_preflight_audit

    def _with_overlap(doc):
        rep = real(doc)
        rep.findings.append(PreflightFinding(code="COMPONENT_BODY_OVERLAP", severity="CRITICAL", confidence="CONFIRMED", category="layout_assembly", message="", designators=["U3", "LED3"]))
        return rep

    monkeypatch.setattr(mfg_mod, "run_preflight_audit", _with_overlap)
    res = export_manufacturing_pack(pcb, tmp_path / "o", run_lceda_export=False)
    assert res["status"] == "BLOCKED_BY_DRC"
    assert "U3/LED3" in res["reason"]
    assert not (tmp_path / "o").exists()


def test_live_gerber_export_retries_once_on_transient_null(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Ensure `_export_live_lceda_artifacts` retries Gerber export once on transient cold-start null."""
    import base64
    import io

    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zf:
        zf.writestr("board.GTL", "G04 mock top*")
    zip_b64 = base64.b64encode(buf.getvalue()).decode("ascii")

    gerber_calls = {"n": 0}

    class _StubCli:
        def open_project(self, path, headless=True):
            return "sid-stub"

        def close_session(self, sid, destroy=True):
            return None

        def invoke(self, sid, js, timeout=60):
            if "getAllPcbsInfo" in js:
                return {"ok": True, "value": {"pcbs": [{"uuid": "pcb-1"}]}}
            if "openDocument" in js:
                return {"ok": True, "value": {"ok": True}}
            if "getGerberFile" in js:
                gerber_calls["n"] += 1
                if gerber_calls["n"] == 1:
                    return {"ok": True, "value": {"ok": False, "error": "getGerberFile returned undefined/null"}}
                return {"ok": True, "value": {"ok": True, "file": {"encoding": "base64", "data": zip_b64}}}
            if "getPickAndPlaceFile" in js:
                return {"ok": True, "value": {"ok": True, "file": {"encoding": "utf-8", "data": "Des,X,Y\n"}}}
            if "getBomFile" in js:
                return {"ok": True, "value": {"ok": True, "file": {"encoding": "utf-8", "data": "Comment,Des\n"}}}
            return {"ok": True, "value": {"ok": True}}

    monkeypatch.setattr(mfg_mod.time, "sleep", lambda _s: None)
    out_dir = tmp_path / "retry_out"
    out_dir.mkdir()
    res = mfg_mod._export_live_lceda_artifacts(_StubCli(), tmp_path / "demo.eprj3", out_dir, "demo")
    assert gerber_calls["n"] == 2
    assert res["gerber_zip_path"] is not None and Path(res["gerber_zip_path"]).is_file()
    assert "gerber" not in res["errors"]
