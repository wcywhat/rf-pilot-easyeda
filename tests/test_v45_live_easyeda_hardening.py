"""Unit + real headless `lceda-pro` E2E tests for v4.5.1 live-EasyEDA hardening.

Covers all 4 field-reported live-window issues:
1. Mounting-hole NPTH live bridge + plunging GND copper cleanup (0 DRC errors).
2. Schematic file (Y-down negative) -> live EasyEDA API (Y-up positive) normalization.
3. Post-`importChanges` anonymous net rename (`$1N6 -> $1N391`) copper reconciliation +
   `pcb_PrimitiveVia.create` parameter compatibility across EasyEDA Pro versions.
4. Single-backup, cache-reusing, single-PCB-invoke fast live execution (`run_drc=False` on backup).
"""

from __future__ import annotations

import json
import shutil
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from rf_pilot.eda.lceda_bridge import (  # noqa: E402
    ActiveProjectSnapshotResult,
    _get_cached_pcb_snapshot,
    _store_cached_project_snapshot,
    detect_lceda_executable,
    invalidate_live_snapshot_cache,
)
from rf_pilot.eda.lceda_cli import LcedaCli  # noqa: E402
from rf_pilot.eda.lceda_live_helpers import (  # noqa: E402
    JS_POST_IMPORT_NET_RECONCILE_HELPERS,
    collect_dfm_results_live_ops,
    execute_unified_live_push,
    merge_pcb_and_pour_live_ops,
    remap_live_ops_nets,
)
from rf_pilot.engine.mounting_hole_fixer import (  # noqa: E402
    repair_broken_mounting_holes_in_doc,
)
from rf_pilot.eprj3.pcb_patcher import SafeEpcb2Patcher  # noqa: E402
from rf_pilot.eprj3.pcb_reader import parse_epcb2  # noqa: E402


def _write_broken_mh_project(proj_dir: Path) -> tuple[Path, Path]:
    """Create a schema-valid V3 `.eprj3` + `.epcb2` with 4 broken M3 mounting holes and 8 plunging GND tracks."""
    pcb_dir = proj_dir / "pcb"
    pcb_dir.mkdir(parents=True, exist_ok=True)
    eprj3 = proj_dir / "mh_live_test.eprj3"
    epcb2 = pcb_dir / "PCB1.epcb2"

    doc_uuid = "a1b2c3d4e5f60708"
    eprj3.write_text(
        json.dumps(
            {
                "config": {"title": "mh_live_test", "editorVersion": "2.3.0"},
                "schematics": {},
                "pcbs": {doc_uuid: "PCB1"},
                "panels": {},
                "symbols": {},
                "footprints": {},
                "devices": {},
                "boards": {"board_1": {"pcb": doc_uuid, "schematic": ""}},
            },
            indent=2,
        ),
        encoding="utf-8",
    )

    def _rec(rtype: str, rid: str, tk: int, inner: dict[str, Any]) -> str:
        return f'{json.dumps({"type": rtype, "ticket": tk, "id": rid}, separators=(",", ":"))}||{json.dumps(inner, separators=(",", ":"))}|'

    dh = f'{{"type":"DOCHEAD"}}||{json.dumps({"docType": "PCB", "client": "rf_pilot", "uuid": doc_uuid, "updateTime": 1, "version": "1", "editVersion": "2.3.0", "user": {}}, separators=(",", ":"))}|'
    lines: list[str] = [
        dh,
        _rec("META", "META", 1, {"title": "PCB1"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top Layer", "use": True, "show": True, "locked": False, "activeColor": "#FF0000", "activateTransparency": 1, "inactiveColor": "#7F0000", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True, "show": True, "locked": False, "activeColor": "#0000FF", "activateTransparency": 1, "inactiveColor": "#00007F", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",3]', 4, {"layerType": "TOP_SILK", "layerName": "Top Silkscreen Layer", "use": True, "show": True, "locked": False, "activeColor": "#FFFF00", "activateTransparency": 1, "inactiveColor": "#7F7F00", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",11]', 5, {"layerType": "OUTLINE", "layerName": "Board Outline Layer", "use": True, "show": True, "locked": False, "activeColor": "#FF00FF", "activateTransparency": 1, "inactiveColor": "#7F007F", "inactiveTransparency": 1}),
        _rec("LAYER", '["LAYER",12]', 6, {"layerType": "MULTI", "layerName": "Multi-Layer", "use": True, "show": True, "locked": False, "activeColor": "#CCCCCC", "activateTransparency": 1, "inactiveColor": "#666666", "inactiveTransparency": 1}),
        _rec("ACTIVE_LAYER", "ACTIVE_LAYER", 7, {"layerId": 1}),
        _rec("CANVAS", "CANVAS", 8, {"originX": 0, "originY": 0, "unit": "mil", "gridXSize": 10, "gridYSize": 10, "snapXSize": 5, "snapYSize": 5, "gridType": "DOT", "multiGridType": "NONE", "highlightValue": 0.5, "layerBrightness": "NORMAL"}),
        _rec("NET", '["NET",""]', 9, {"netType": None, "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        _rec("NET", '["NET","GND"]', 10, {"netType": "GND", "specialColor": None, "retLine": True, "differentialName": None, "isPositiveNet": False, "equalLengthGroupName": None}),
        # Board outline 0..1600 x 0..1200 mil
        _rec("POLY", "outline_01", 11, {"groupId": 0, "netName": "", "layerId": 11, "width": 10, "path": [0, 0, "L", 1600, 0, 1600, 1200, 0, 1200, 0, 0], "locked": False, "zIndex": 11, "polyType": "NORMAL"}),
    ]
    tk = 20
    # 4 broken mounting holes near corners (3.2mm=125.98mil drill, 1.524mm=60mil pad -> broken PTH, near board edge so forced NPTH!)
    mh_coords = [(100.0, 100.0), (1500.0, 100.0), (1500.0, 1100.0), (100.0, 1100.0)]
    for idx, (hx, hy) in enumerate(mh_coords, start=1):
        lines.append(
            _rec(
                "PAD",
                f"mh_pad_{idx}",
                tk,
                {
                    "groupId": 0, "netName": "GND", "layerId": 12, "num": str(idx),
                    "centerX": hx, "centerY": hy, "padAngle": 0,
                    "hole": {"holeType": "ROUND", "width": 125.984, "height": 125.984},
                    "defaultPad": {"padType": "ELLIPSE", "width": 60.0, "height": 60.0},
                    "specialPad": [], "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0,
                    "plated": True, "padType": "NORMAL",
                    "topSolderExpansion": None, "bottomSolderExpansion": None,
                    "topPasteExpansion": None, "bottomPasteExpansion": None,
                    "locked": False, "zIndex": tk, "connectMode": None,
                    "spokeSpace": None, "spokeWidth": None, "spokeAngle": None, "padLen": 0,
                },
            )
        )
        tk += 1
        # 2 GND copper stubs plunging straight into each mounting hole (8 tracks total!)
        dx = 55.0 if hx < 800 else -55.0
        dy = 55.0 if hy < 600 else -55.0
        for s_idx, (ex, ey) in enumerate(((hx + dx, hy), (hx, hy + dy)), start=1):
            lines.append(
                _rec(
                    "LINE",
                    f"gnd_stub_{idx}_{s_idx}",
                    tk,
                    {
                        "partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1,
                        "startX": hx, "startY": hy, "endX": ex, "endY": ey,
                        "width": 12.0, "locked": False, "zIndex": tk,
                    },
                )
            )
            tk += 1

    # Add 2 real GND pads safely inside the board connected by a clean GND line so GND stays a valid net
    for p_idx, (px, py) in enumerate(((600.0, 600.0), (1000.0, 600.0)), start=1):
        lines.append(
            _rec(
                "PAD",
                f"gnd_ref_{p_idx}",
                tk,
                {
                    "groupId": 0, "netName": "GND", "layerId": 1, "num": f"G{p_idx}",
                    "centerX": px, "centerY": py, "padAngle": 0, "hole": None,
                    "defaultPad": {"padType": "RECT", "width": 50.0, "height": 50.0, "radius": 0},
                    "specialPad": [], "padOffsetX": 0, "padOffsetY": 0, "relativeAngle": 0,
                    "plated": True, "padType": "NORMAL",
                    "topSolderExpansion": 2, "bottomSolderExpansion": 2,
                    "topPasteExpansion": None, "bottomPasteExpansion": None,
                    "locked": False, "zIndex": tk, "connectMode": None,
                    "spokeSpace": None, "spokeWidth": None, "spokeAngle": None, "padLen": 0,
                },
            )
        )
        tk += 1
    lines.append(
        _rec(
            "LINE",
            "gnd_ref_link",
            tk,
            {
                "partitionId": "", "groupId": 0, "netName": "GND", "layerId": 1,
                "startX": 600.0, "startY": 600.0, "endX": 1000.0, "endY": 600.0,
                "width": 12.0, "locked": False, "zIndex": tk,
            },
        )
    )
    epcb2.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return eprj3, epcb2


def test_bug1_mounting_hole_npth_emits_live_ops_and_purges_all_8_gnd_stubs(tmp_path: Path) -> None:
    _, epcb2 = _write_broken_mh_project(tmp_path / "mh_proj")
    doc = parse_epcb2(epcb2)
    patcher = SafeEpcb2Patcher(doc)
    res = repair_broken_mounting_holes_in_doc(doc, patcher, mode="auto", dry_run=False)

    assert res["ok"] is True
    assert res["repaired_count"] == 4
    assert res["remaining_pth_violations"] == 0
    assert all(h["action"] == "convert_npth" for h in res["repaired_holes"])

    # Offline: all 8 plunging GND stubs removed, clean gnd_ref_link preserved
    assert list(doc.lines.keys()) == ["gnd_ref_link"]

    # Live bridge ops: 4 modify_pads + 8 delete_line_specs ready for 1-shot push
    live_ops = res["live_pcb_ops"]
    assert len(live_ops["modify_pads"]) == 4
    assert all(mp["action"] == "convert_npth" and mp["plated"] is False and mp["net"] == "" for mp in live_ops["modify_pads"])
    assert len(live_ops["delete_line_specs"]) == 8
    assert len(live_ops["delete_line_ids"]) == 8

    # DFM live collector forwards mounting-hole ops cleanly
    collected = collect_dfm_results_live_ops({"fix_broken_mounting_holes": res})
    assert len(collected["modify_pads"]) == 4
    assert len(collected["delete_line_specs"]) == 8


def test_bug3_remap_live_ops_nets_propagates_anon_rename() -> None:
    ops = {
        "create_lines": [
            {"net": "$1N6", "layer": 1, "start_x": 10, "start_y": 20, "end_x": 50, "end_y": 20, "width_mil": 10},
            {"net": "GND", "layer": 1, "start_x": 10, "start_y": 40, "end_x": 50, "end_y": 40, "width_mil": 10},
        ],
        "create_vias": [{"net": "$1N6", "x": 50, "y": 20, "suture": False}],
        "delete_line_specs": [{"id": "l1", "net": "$1N6", "layer": 1, "start_x": 0, "start_y": 0, "end_x": 10, "end_y": 0}],
        "create_pours": [{"net": "$1N6", "layer": 2, "rect_mil": [0, 0, 100, 100]}],
    }
    remapped = remap_live_ops_nets(ops, {"$1N6": "$1N391"})
    assert remapped["create_lines"][0]["net"] == "$1N391"
    assert remapped["create_lines"][1]["net"] == "GND"
    assert remapped["create_vias"][0]["net"] == "$1N391"
    assert remapped["delete_line_specs"][0]["net"] == "$1N391"
    assert remapped["create_pours"][0]["net"] == "$1N391"
    # Original dict untouched
    assert ops["create_lines"][0]["net"] == "$1N6"


def test_bug4_unified_live_push_single_backup_zero_throwaway_drc_and_merged_pcb_invoke(tmp_path: Path) -> None:
    calls: list[tuple[str, dict[str, Any]]] = []
    backup_file = tmp_path / "backup.epru"
    backup_file.write_text("backup", encoding="utf-8")

    class _FakeCli:
        def export_active_project_snapshot(self, out_dir: Path, **kw: Any) -> Any:
            calls.append(("export_project", kw))
            return SimpleNamespace(
                session_id="sid-1",
                snapshot_path=str(backup_file),
                boards=[{"schematicUuid": "s1", "pcbUuid": "p1"}],
                schematic_pages=[{"uuid": "pg1"}],
                cache_hit=True,
            )

        def apply_live_schematic_operations(self, ops: dict[str, Any], **kw: Any) -> dict[str, Any]:
            calls.append(("sch", {"ops": ops, **kw}))
            return {
                "ok": True,
                "backup_snapshot_path": str(kw.get("existing_backup_path")),
                "net_rename_map": {"$1N6": "$1N391"},
                "native_erc": {"ran": True, "passed": True, "error_count": 0},
            }

        def apply_live_canvas_operations(self, ops: dict[str, Any], **kw: Any) -> dict[str, Any]:
            calls.append(("pcb_canvas", {"ops": ops, **kw}))
            return {
                "ok": True,
                "backup_snapshot_path": str(kw.get("existing_backup_path")),
                "native_drc": {"ran": True, "passed": True, "total_leaf_errors": 0},
            }

        def apply_live_pcb_pour_and_sync_operations(self, *args: Any, **kw: Any) -> dict[str, Any]:
            calls.append(("pcb_pour_separate", kw))
            raise AssertionError("Pour ops must be merged into single apply_live_canvas_operations invoke!")

    res = execute_unified_live_push(
        _FakeCli(),
        session_id="sid-1",
        backup_dir=tmp_path / "bk",
        live_sch_ops={"add_components": [{"designator": "C99", "lcsc_id": "C14663", "x": 200, "y": -300, "coord_space": "file"}]},
        live_pcb_ops={
            "modify_pads": [{"pad_id": "p1", "action": "convert_npth", "plated": False, "net": "", "old_net": "GND"}],
            "create_lines": [{"net": "$1N6", "layer": 1, "start_x": 0, "start_y": 0, "end_x": 100, "end_y": 0, "width_mil": 10}],
        },
        live_pour_sync_ops={
            "create_pours": [{"net": "GND", "layer": 2, "rect_mil": [0, 0, 500, 500]}],
            "pad_net_updates": [{"designator": "U1", "pad_number": "1", "net": "GND"}],  # stripped because dmt_Board link exists
        },
    )
    assert res["ok"] is True
    assert res["net_rename_map"] == {"$1N6": "$1N391"}
    assert [c[0] for c in calls] == ["export_project", "sch", "pcb_canvas"]
    # Backup exported ONCE with run_drc=False & force_refresh=False
    assert calls[0][1]["run_drc"] is False
    assert calls[0][1]["force_refresh"] is False
    # Downstream calls reused existing_backup_path (ZERO duplicate backup exports!)
    assert calls[1][1]["existing_backup_path"] == str(backup_file)
    assert calls[2][1]["existing_backup_path"] == str(backup_file)
    # Single unified PCB invoke received BOTH remapped `$1N391` line, modify_pads, AND merged create_pours!
    pcb_ops_sent = calls[2][1]["ops"]
    assert pcb_ops_sent["create_lines"][0]["net"] == "$1N391"
    assert len(pcb_ops_sent["modify_pads"]) == 1
    assert len(pcb_ops_sent["create_pours"]) == 1
    assert pcb_ops_sent["pad_net_updates"] == []


def test_bug4_pcb_backup_reuses_cached_project_snapshot(tmp_path: Path) -> None:
    invalidate_live_snapshot_cache()
    fake_cli = SimpleNamespace(executable="fake_lceda")
    pcb_bytes = b'{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"p1"}|\n'
    proj_res = ActiveProjectSnapshotResult(
        session_id="sid-cache",
        window_title="TestWin",
        project_name="Demo",
        pcb_name="PCB1",
        pcb_uuid="p1",
        snapshot_path=str(tmp_path / "src" / "Demo.epru"),
        pcb_snapshot_path=str(tmp_path / "src" / "PCB1.epcb2"),
        has_embedded_libraries=True,
    )
    _store_cached_project_snapshot(
        fake_cli,
        "sid-cache",
        True,
        project_uuid="proj-1",
        result=proj_res,
        pcb_bytes=pcb_bytes,
        sch_files=[],
    )
    try:
        hit = _get_cached_pcb_snapshot(
            fake_cli,
            "sid-cache",
            False,  # backup requests run_drc=False, reuse_any_cached=True -> hits cached (sid, True) project snapshot!
            tmp_path / "backup_out",
            expected_window_title="TestWin",
            reuse_any_cached=True,
        )
        assert hit is not None
        assert hit.cache_hit is True
        assert Path(hit.snapshot_path).read_bytes() == pcb_bytes
    finally:
        invalidate_live_snapshot_cache()


def test_merge_pcb_and_pour_live_ops_combines_cleanly() -> None:
    m = merge_pcb_and_pour_live_ops(
        {"create_vias": [{"net": "GND", "x": 10, "y": 20}], "delete_line_ids": ["l1"]},
        {"create_pours": [{"net": "GND", "layer": 2, "rect_mil": [0, 0, 100, 100]}]},
    )
    assert len(m["create_vias"]) == 1
    assert len(m["delete_line_ids"]) == 1
    assert len(m["create_pours"]) == 1


@pytest.mark.skipif(detect_lceda_executable() is None, reason="lceda-pro executable not available")
def test_live_e2e_all_4_fixes_in_real_headless_lceda(tmp_path: Path) -> None:
    """Real headless `lceda-pro` E2E verification of:
    1) Mounting-hole NPTH conversion + 8 plunging GND tracks cleanup -> 0 DRC errors in 1 invoke
    2) `pcb_PrimitiveVia.create` compatibility across suture/normal/string via_type/alias keys
    3) Post-import anonymous net rename (`$1N6 -> $1N391`) live copper reconciliation
    4) Schematic negative-Y (`.esch2` file space) -> positive-Y live placement inside sheet frame
    """
    cli = LcedaCli()

    # --- Part A: Mounting hole NPTH + 8 plunging GND stubs + Via compat + Anon net reconciliation ---
    eprj3, epcb2 = _write_broken_mh_project(tmp_path / "mh_e2e")
    doc = parse_epcb2(epcb2)
    mh_res = repair_broken_mounting_holes_in_doc(doc, SafeEpcb2Patcher(doc), mode="auto", dry_run=False)
    live_ops = dict(mh_res["live_pcb_ops"])
    # Also test mixed via creation formats (Bug #3 via compat) in the exact same single invoke!
    live_ops["create_vias"] = [
        {"net": "GND", "x": 800.0, "y": 400.0, "suture": True, "drill_mil": 11.811, "via_diameter": 23.622},
        {"net": "GND", "x": 900.0, "y": 400.0, "via_type": "SUTURE", "hole_mil": 11.811, "diameter_mil": 23.622},
        {"net": "SIG_TEST", "x": 700.0, "y": 400.0, "via_type": "SUTURE", "hole_mil": 11.811, "diameter_mil": 23.622},
        {"net": "GND", "x": 1000.0, "y": 400.0, "suture": False, "hole_mil": 11.811, "diameter_mil": 23.622},
    ]

    sid = cli.open_project(eprj3, headless=True)
    try:
        for _ in range(15):
            pr = cli.invoke(sid, "return ((await eda.dmt_Pcb.getAllPcbsInfo()) || []).length;", timeout=20)
            if pr.get("value"):
                break
            time.sleep(0.5)

        res_live = cli.apply_live_canvas_operations(
            live_ops,
            session_id=sid,
            backup_dir=tmp_path / "mh_bk",
            rebuild_copper=True,
            run_drc=True,
            highlight_after=False,
            save_after=True,
            enforce_optimistic_lock=False,
        )
        assert res_live["ok"] is True
        assert res_live["applied_counts"]["modified_pads"] == 4
        assert res_live["applied_counts"]["deleted_lines"] >= 8
        assert res_live["applied_counts"]["created_vias"] == 4
        assert res_live["native_drc"]["ran"] is True
        assert res_live["native_drc"]["total_leaf_errors"] == 0, f"Expected 0 DRC errors after NPTH cleanup, got {res_live['native_drc']}"

        # Verify Bug #3B: Post-import anonymous net reconciliation ($1N6 -> $1N391) on real live PCB primitives
        reconcile_js = JS_POST_IMPORT_NET_RECONCILE_HELPERS + r"""
        const pA = await eda.pcb_PrimitivePad.create(1, 'A1', 400, 850, 0, ['RECT', 40, 40, 0], '$1N6', null, 0, 0, 0, true, 0);
        const pB = await eda.pcb_PrimitivePad.create(1, 'A2', 550, 850, 0, ['RECT', 40, 40, 0], '$1N6', null, 0, 0, 0, true, 0);
        const ln1 = await eda.pcb_PrimitiveLine.create('$1N6', 1, 400, 850, 550, 850, 10, false);
        const v1 = await eda.pcb_PrimitiveVia.create('$1N6', 475, 850, 12, 24, 0);
        const beforeSnap = await _snapshotLivePcbPadNets();
        // Simulate EasyEDA importChanges renaming anonymous net $1N6 -> $1N391 on pads ONLY
        await eda.pcb_PrimitivePad.modify(pA.getState_PrimitiveId(), { net: '$1N391' });
        await eda.pcb_PrimitivePad.modify(pB.getState_PrimitiveId(), { net: '$1N391' });
        const rRes = await _reconcileAnonNetsAfterImport(beforeSnap, []);
        const allLinesNow = (await eda.pcb_PrimitiveLine.getAll()) || [];
        const testLines = allLinesNow
          .filter(l => l && Math.abs(Number(l.getState_StartY()) - 850) < 2 && Math.abs(Number(l.getState_EndY()) - 850) < 2)
          .map(l => ({ id: l.getState_PrimitiveId(), net: l.getState_Net() }));
        const vAfter = await eda.pcb_PrimitiveVia.get(v1.getState_PrimitiveId());
        return {
          rRes,
          origLineId: ln1.getState_PrimitiveId(),
          testLines,
          viaNetAfter: vAfter ? vAfter.getState_Net() : null,
        };
        """
        r_inv = cli.invoke(sid, reconcile_js, timeout=45)
        r_val = r_inv.get("value") or {}
        assert r_val.get("rRes", {}).get("netRenameMap", {}).get("$1N6") == "$1N391"
        assert r_val.get("testLines"), f"Expected reconciled line(s) at y=850, got {r_val}"
        assert all(ln["net"] == "$1N391" for ln in r_val["testLines"]), f"Stale net on lines: {r_val}"
        assert r_val.get("viaNetAfter") == "$1N391"
    finally:
        cli.close_session(sid, destroy=True)

    # --- Part B: Bug #2 Schematic Y-axis sign normalization (.esch2 negative Y -> live positive Y) ---
    sample_sch_proj = ROOT / "cases" / "full_board_reshape_4layer"
    cand_eprj3 = list(sample_sch_proj.glob("*.eprj3"))
    assert cand_eprj3, f"Expected sample schematic .eprj3 fixture under {sample_sch_proj}"
    sch_cp = tmp_path / "sch_e2e"
    shutil.copytree(cand_eprj3[0].parent, sch_cp)
    sch_eprj3 = list(sch_cp.glob("*.eprj3"))[0]
    sid2 = cli.open_project(sch_eprj3, headless=True)
    try:
        for _ in range(15):
            pr = cli.invoke(sid2, "return ((await eda.dmt_Schematic.getAllSchematicPagesInfo()) || []).length;", timeout=20)
            if pr.get("value"):
                break
            time.sleep(0.5)

        res_sch = cli.apply_live_schematic_operations(
            {
                "add_wires": [
                    {"points": [[200, -400], [260, -400]], "net": "TEST_NEG_FILE_Y", "coord_space": "file"},
                    {"points": [[200, 320], [260, 320]], "net": "TEST_POS_LIVE_Y", "coord_space": "live"},
                ],
                "add_net_flags": [
                    {"identification": "Power", "net": "TEST_NEG_FLAG", "x": 260, "y": -400, "coord_space": "file"},
                ],
            },
            session_id=sid2,
            backup_dir=tmp_path / "sch_bk",
            run_erc=False,
            import_to_pcb=False,
            existing_backup_path=str(tmp_path / "dummy_bk.epru"),
        )
        assert res_sch["ok"] is True
        assert res_sch["applied_counts"]["added_wires"] == 2
        assert res_sch["applied_counts"]["added_net_flags"] == 1

        # Verify actual created wire Y coordinates in EasyEDA Pro are POSITIVE (+400 and +320), inside frame!
        chk = cli.invoke(
            sid2,
            r"""
            const ws = (await eda.sch_PrimitiveWire.getAll()) || [];
            const out = {};
            for (const w of ws) {
              const n = w.getState_Net ? String(w.getState_Net() || '') : '';
              if (n === 'TEST_NEG_FILE_Y' || n === 'TEST_POS_LIVE_Y') {
                out[n] = w.getState_Line ? w.getState_Line() : null;
              }
            }
            return out;
            """,
            timeout=30,
        )
        wmap = chk.get("value") or {}
        assert "TEST_NEG_FILE_Y" in wmap and "TEST_POS_LIVE_Y" in wmap
        neg_line = wmap["TEST_NEG_FILE_Y"]
        pos_line = wmap["TEST_POS_LIVE_Y"]
        flat_neg = neg_line[0] if (isinstance(neg_line, list) and neg_line and isinstance(neg_line[0], list)) else neg_line
        flat_pos = pos_line[0] if (isinstance(pos_line, list) and pos_line and isinstance(pos_line[0], list)) else pos_line
        # File y=-400 was flipped to live +400 (> 0); live y=+320 stayed +320 (> 0)!
        assert float(flat_neg[1]) == pytest.approx(400.0, abs=1.0)
        assert float(flat_pos[1]) == pytest.approx(320.0, abs=1.0)
    finally:
        cli.close_session(sid2, destroy=True)


def test_bonus_guards_command_group_id_v3_eof_newline_and_placeholder_attr(tmp_path: Path) -> None:
    """Guard bonus live/V3 fixes caught during real `lceda-pro` verification:
    1) `wrap_live_js_command_group` passes `groupId` returned by `beginCommandGroup` to commit/rollback.
    2) `sanitize_v3_schema_files` repairs deadly `}\\n` EOF (no pipe + trailing LF) that EasyEDA drops on load.
    3) `parse_epcb2` never lets a template placeholder `ATTR(Designator='U?')` overwrite a real designator.
    """
    from rf_pilot.engine.live_tx_guard import wrap_live_js_command_group
    from rf_pilot.engine.self_heal import sanitize_v3_schema_files

    wrapped = wrap_live_js_command_group("return { ok: true };", group_name="tx_test")
    assert "commitCommandGroup(_txGroupId)" in wrapped
    assert "rollbackCommandGroup(_txGroupId)" in wrapped

    # Deadly `}\n` EOF (missing `|` before trailing `\n`) -> must be rewritten cleanly to `}` (no trailing LF)
    deadly_pcb = tmp_path / "deadly_eof.epcb2"
    deadly_pcb.write_bytes(
        b'{"type":"DOCHEAD","ticket":1,"id":"DOCHEAD"}||{"docType":"PCB","client":"rf_pilot","uuid":"u1"}|\n'
        b'{"type":"META","ticket":1,"id":"META"}||{"title":"PCB1","parent":"","source":"","board":"","zIndex":null}|\n'
        b'{"type":"COMPONENT","ticket":2,"id":"c1"}||{"layerId":1,"x":0,"y":0,"angle":0,"attrs":{},"footprintPrimitives":true}|\n'
        b'{"type":"ATTR","ticket":3,"id":"a_real"}||{"parentId":"c1","layerId":3,"key":"Designator","value":"C5","italic":false,"fontWeight":false,"align":null,"strikeout":false,"underline":false}|\n'
        b'{"type":"ATTR","ticket":4,"id":"a_tmpl"}||{"parentId":"c1","layerId":3,"key":"Designator","value":"U?","italic":false,"fontWeight":false,"align":null,"strikeout":false,"underline":false}\n'
    )
    # Before sanitize: parse_epcb2 must preserve real C5 over later U? placeholder!
    parsed = parse_epcb2(deadly_pcb)
    assert parsed.components["c1"].designator == "C5"

    # After sanitize: deadly `}\n` EOF must be fixed (no trailing `\n` without `|`)!
    sanitize_v3_schema_files(None, deadly_pcb)
    raw_after = deadly_pcb.read_bytes()
    assert not raw_after.endswith(b"}\n")
    assert raw_after.endswith(b"}")
