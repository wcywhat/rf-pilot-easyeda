"""Comprehensive offline regression tests for Track 1 Live EDA Perf, Cache & Fidelity fixes.

Covers all 6 P0 requirements:
1. Process-level cache for `detect_lceda_executable()` keyed on `(LCEDA_PRO_BIN, PATH)` + facade monkeypatch safety.
2. Elimination of redundant `session list` cold starts (15s TTL `_SESSION_CACHE` + explicit `session_id` fast invoke).
3. Elimination of duplicate first `eda.pcb_Drc.check(true, false, false)` pass + `run_drc=False` option.
4. `getProjectFileByProjectUuid` archive capture + unsaved live canvas protection + real `fallbackPads` + `workspace_pull` fast-path & bounded `Promise.all` & in-memory zipfile unpack.
5. 60-second process-level live snapshot cache + materialization to different `output_dir` + automatic invalidation on mutations.
6. `highlight_in_active_pcb` engineer-friendly Toast + EasyEDA V4.1 10-mil `viewport_region_mil` normalization.
"""

from __future__ import annotations

import base64
import io
import json
import shutil
import subprocess
import zipfile
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.eda import lceda_bridge, lceda_cli, workspace_pull
from rf_pilot.eda.lceda_bridge import (
    ActiveSnapshotResult,
    NativeDrcResult,
    _JS_FALLBACK_PADS_HELPER,
    _derive_drc_passed,
    _format_fallback_pad_lines,
    _normalize_viewport_region_mil,
    clear_lceda_executable_cache,
    detect_lceda_executable,
    invalidate_live_snapshot_cache,
    invalidate_session_cache,
)
from rf_pilot.eda.lceda_cli import LcedaCli
from rf_pilot.eda.workspace_pull import (
    list_workspace_projects,
    prepare_wild_board_archive,
    pull_workspace_project,
)
from rf_pilot.eprj3.parser import parse_epcb2


@pytest.fixture(autouse=True)
def _reset_process_caches():
    clear_lceda_executable_cache()
    invalidate_session_cache()
    invalidate_live_snapshot_cache()
    yield
    clear_lceda_executable_cache()
    invalidate_session_cache()
    invalidate_live_snapshot_cache()


def _v3_line(outer: dict[str, Any], inner: dict[str, Any]) -> str:
    return (
        json.dumps(outer, separators=(",", ":"), ensure_ascii=False)
        + "||"
        + json.dumps(inner, separators=(",", ":"), ensure_ascii=False)
        + "|"
    )


def _make_saved_epro2_b64(*, title: str = "DemoRF", saved_line_id: str = "ln_saved_old") -> tuple[str, bytes]:
    epru_lines = [
        _v3_line({"type": "DOCHEAD", "ticket": 1}, {"docType": "FOOTPRINT", "uuid": "fp_0402", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 2, "id": "META"}, {"title": "R0402"}),
        _v3_line(
            {"type": "PAD", "ticket": 3, "id": "p1"},
            {"layerId": 1, "num": "1", "centerX": -20.0, "centerY": 0.0, "padAngle": 0.0, "defaultPad": {"padType": "RECT", "width": 20.0, "height": 24.0}},
        ),
        _v3_line({"type": "DOCHEAD", "ticket": 4}, {"docType": "SYMBOL", "uuid": "sym_r", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 5, "id": "META"}, {"title": "RES"}),
        _v3_line({"type": "DOCHEAD", "ticket": 6}, {"docType": "DEVICE", "uuid": "dev_r", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 7, "id": "META"}, {"title": "10k", "attributes": {"Footprint": "fp_0402", "Symbol": "sym_r"}}),
        _v3_line({"type": "DOCHEAD", "ticket": 8}, {"docType": "SCH_PAGE", "uuid": "sch_p1", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 9, "id": "META"}, {"title": "Sheet1"}),
        _v3_line({"type": "DOCHEAD", "ticket": 10}, {"docType": "PCB", "uuid": "pcb_1", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 11, "id": "META"}, {"title": "PCB1"}),
        _v3_line({"type": "LAYER", "ticket": 12, "id": '["LAYER",1]'}, {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True}),
        _v3_line({"type": "LAYER", "ticket": 13, "id": '["LAYER",2]'}, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True}),
        _v3_line(
            {"type": "LINE", "ticket": 14, "id": saved_line_id},
            {"netName": "RF_ANT", "layerId": 1, "startX": 0.0, "startY": 0.0, "endX": 50.0, "endY": 0.0, "width": 10.0},
        ),
    ]
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("project2.json", json.dumps({"title": title, "editorVersion": "4.1.140"}))
        zf.writestr(f"{title}.epru", "\n".join(epru_lines) + "\n")
    raw = buf.getvalue()
    return base64.b64encode(raw).decode("ascii"), raw


def _make_live_pcb_source(line_id: str = "ln_unsaved_live", width: float = 14.5) -> str:
    return "\n".join(
        [
            _v3_line({"type": "DOCHEAD", "ticket": 100}, {"docType": "PCB", "uuid": "pcb_1", "client": "c1"}),
            _v3_line({"type": "META", "ticket": 101, "id": "META"}, {"title": "PCB1"}),
            _v3_line({"type": "LAYER", "ticket": 102, "id": '["LAYER",1]'}, {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True}),
            _v3_line({"type": "LAYER", "ticket": 103, "id": '["LAYER",2]'}, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True}),
            _v3_line(
                {"type": "LINE", "ticket": 104, "id": line_id},
                {"netName": "RF_ANT", "layerId": 1, "startX": 10.0, "startY": 20.0, "endX": 220.0, "endY": 20.0, "width": width},
            ),
        ]
    ) + "\n"


def _make_fake_cli(tmp_path: Path, name: str = "lceda-pro.exe") -> LcedaCli:
    exe = tmp_path / name
    exe.write_text("stub", encoding="utf-8")
    return LcedaCli(executable=exe)


# ---------------------------------------------------------------------------
# 1. Process-level cache for detect_lceda_executable() & facade contract
# ---------------------------------------------------------------------------


def test_detect_lceda_executable_process_cache_env_keying_and_facade_monkeypatch(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    exe_a = tmp_path / "lceda_a.exe"
    exe_b = tmp_path / "lceda_b.exe"
    exe_a.write_text("a", encoding="utf-8")
    exe_b.write_text("b", encoding="utf-8")

    scan_calls = 0

    def _fake_scan() -> Path | None:
        nonlocal scan_calls
        scan_calls += 1
        env_p = lceda_bridge.os.environ.get("LCEDA_PRO_BIN")
        if env_p and Path(env_p).is_file():
            return Path(env_p)
        return exe_a if exe_a.is_file() else None

    monkeypatch.setattr(lceda_bridge, "_scan_lceda_executable", _fake_scan)
    monkeypatch.setenv("LCEDA_PRO_BIN", str(exe_a))

    assert detect_lceda_executable() == exe_a
    assert detect_lceda_executable() == exe_a
    assert detect_lceda_executable() == exe_a
    assert scan_calls == 1, "Repeated detect_lceda_executable() calls must hit process cache"

    # Changing LCEDA_PRO_BIN switches cache key cleanly
    monkeypatch.setenv("LCEDA_PRO_BIN", str(exe_b))
    assert detect_lceda_executable() == exe_b
    assert detect_lceda_executable() == exe_b
    assert scan_calls == 2

    # Changing PATH switches cache key cleanly
    monkeypatch.setenv("PATH", str(tmp_path) + ";" + lceda_bridge.os.environ.get("PATH", ""))
    assert detect_lceda_executable() == exe_b
    assert scan_calls == 3

    # clear_lceda_executable_cache() forces fresh scan
    clear_lceda_executable_cache()
    assert detect_lceda_executable() == exe_b
    assert scan_calls == 4

    # Deleting cached executable automatically evicts stale cache entry
    exe_b.unlink()
    assert detect_lceda_executable() == exe_a
    assert scan_calls == 5

    # CRITICAL: LcedaCli.__init__ MUST still route through lceda_cli facade so monkeypatch intercepts
    exe_facade = tmp_path / "facade_override.exe"
    exe_facade.write_text("facade", encoding="utf-8")
    monkeypatch.setattr(lceda_cli, "detect_lceda_executable", lambda: exe_facade)
    cli_inst = lceda_cli.LcedaCli()
    assert cli_inst.executable == exe_facade


# ---------------------------------------------------------------------------
# 2. Eliminate redundant `session list` cold starts & 15s TTL session cache
# ---------------------------------------------------------------------------


def test_explicit_session_id_skips_list_sessions_across_all_5_live_apis(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cli = _make_fake_cli(tmp_path)
    epro2_b64, _ = _make_saved_epro2_b64(title="FastBoard")
    live_src = _make_live_pcb_source()
    list_calls = 0

    def _forbidden_list_sessions() -> list[dict[str, Any]]:
        nonlocal list_calls
        list_calls += 1
        return [{"sessionId": "gui-fast-1", "status": "alive", "headless": False, "origin": "user", "title": "FastBoard"}]

    def _fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        assert sid == "gui-fast-1"
        if "matchedCurrent" in code:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "matchedCurrent": True,
                    "isCurrentOpen": True,
                    "projectUuid": "proj-fast-1",
                    "projectName": "FastBoard",
                    "archiveName": "FastBoard.epro2",
                    "archiveB64": epro2_b64,
                    "livePcbSource": live_src,
                    "exportErr": "",
                },
            }
        if "generateIndicatorMarkers" in code and "clearOnly" in code:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "pcbName": "PCB1",
                    "selectedCount": 1,
                    "matchedDesignators": ["U1"],
                    "matchedNets": [],
                    "markerCount": 5,
                    "viewport": {"left": 100.0, "right": 500.0, "top": 400.0, "bottom": 100.0},
                    "focusMil": [300.0, 250.0],
                    "toastShown": True,
                },
            }
        if "createLines" in code and "ops.rebuildCopper" in code:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "saved": False,
                    "pcbName": "PCB1",
                    "movedComponents": 0,
                    "modifiedLines": 0,
                    "deletedLines": 0,
                    "createdLines": 1,
                    "createdVias": 0,
                    "createdRegions": 0,
                    "repourOk": True,
                    "drcOk": True,
                    "drcDetail": [],
                },
            }
        if "schPagesInfo" in code:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "projectInfo": {"uuid": "proj-fast-1", "friendlyName": "FastBoard"},
                    "boards": [{"name": "B1", "schematicUuid": "s1", "pcbUuid": "pcb_1"}],
                    "pcbInfo": {"name": "PCB1", "uuid": "pcb_1"},
                    "livePcbSource": live_src,
                    "projectArchiveB64": epro2_b64,
                    "fallbackPads": [],
                    "schPages": [{"uuid": "pg1", "name": "P1", "source": "sch_src", "componentCount": 2, "wireCount": 3}],
                    "drcRan": True,
                    "drcOk": True,
                    "drcDetail": [],
                },
            }
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "proj-fast-1", "friendlyName": "FastBoard"},
                "pcbInfo": {"name": "PCB1", "uuid": "pcb_1"},
                "livePcbSource": live_src,
                "projectArchiveB64": epro2_b64,
                "fallbackPads": [],
                "drcRan": True,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "list_sessions", _forbidden_list_sessions)
    monkeypatch.setattr(cli, "invoke", _fake_invoke)
    monkeypatch.setattr(workspace_pull, "LcedaCli", lambda *a, **kw: cli)

    # 1. export_active_pcb_snapshot
    snap = cli.export_active_pcb_snapshot(tmp_path / "snap1", session_id="gui-fast-1")
    assert snap.session_id == "gui-fast-1"
    # 2. highlight_in_active_pcb
    hl = cli.highlight_in_active_pcb(designators=["U1"], session_id="gui-fast-1")
    assert hl.ok is True
    # 3. apply_live_canvas_operations
    op_res = cli.apply_live_canvas_operations(
        {"create_lines": [{"net": "RF_ANT", "layer": 1, "start_x": 0, "start_y": 0, "end_x": 50, "end_y": 0, "width_mil": 12}]},
        session_id="gui-fast-1",
        backup_dir=tmp_path / "bk",
    )
    assert op_res["ok"] is True
    # 4. export_active_project_snapshot
    psnap = cli.export_active_project_snapshot(tmp_path / "psnap", session_id="gui-fast-1")
    assert psnap.pcb_uuid == "pcb_1"
    # 5. pull_workspace_project
    pulled = pull_workspace_project("FastBoard", output_dir=tmp_path / "pulled", session_id="gui-fast-1")
    assert pulled["ok"] is True
    assert pulled["project_name"] == "FastBoard"

    assert list_calls == 0, f"Expected ZERO list_sessions() calls with explicit session_id, got {list_calls}"


def test_explicit_dead_session_falls_back_to_list_sessions_and_omitted_reuses_15s_cache(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cli = _make_fake_cli(tmp_path)
    list_calls = 0
    current_sessions = [
        {"sessionId": "alive-gui-1", "status": "alive", "headless": False, "origin": "user", "title": "BoardA | EasyEDA"},
    ]

    def _list_sessions() -> list[dict[str, Any]]:
        nonlocal list_calls
        list_calls += 1
        return list(current_sessions)

    def _invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        if sid == "dead-sid-999":
            raise RuntimeError("lceda-pro invoke failed: Session dead-sid-999 not found")
        if sid == "alive-gui-1" and len(current_sessions) > 1:
            raise RuntimeError("Session alive-gui-1 closed")
        return {
            "ok": True,
            "value": {
                "ok": True,
                "pcbName": "PCB1",
                "selectedCount": 1,
                "matchedDesignators": ["R1"],
                "matchedNets": [],
                "markerCount": 2,
                "viewport": {"left": 0.0, "right": 200.0, "top": 200.0, "bottom": 0.0},
                "focusMil": [100.0, 100.0],
                "toastShown": True,
            },
        }

    monkeypatch.setattr(cli, "list_sessions", _list_sessions)
    monkeypatch.setattr(cli, "invoke", _invoke)

    # A) Explicit dead session_id -> invokes first, then falls back to list_sessions() reporting alive session
    with pytest.raises(RuntimeError, match="alive-gui-1"):
        cli.highlight_in_active_pcb(designators=["R1"], session_id="dead-sid-999")
    assert list_calls == 1

    # B) Omitted session_id reuses 15s TTL cache across repeated calls (0 extra list_sessions!)
    invalidate_session_cache()
    list_calls = 0
    r1 = cli.highlight_in_active_pcb(designators=["R1"])
    r2 = cli.highlight_in_active_pcb(designators=["R1"])
    assert r1.session_id == "alive-gui-1" and r2.session_id == "alive-gui-1"
    assert list_calls == 1

    # C) If cached session dies mid-TTL, automatically invalidates cache & recovers on new alive session
    current_sessions = [
        {"sessionId": "alive-gui-1", "status": "closed", "headless": False, "origin": "user", "title": "Old"},
        {"sessionId": "alive-gui-2", "status": "alive", "headless": False, "origin": "user", "title": "BoardB | EasyEDA"},
    ]
    r3 = cli.highlight_in_active_pcb(designators=["R1"])
    assert r3.session_id == "alive-gui-2"
    assert r3.window_title == "BoardB | EasyEDA"
    assert list_calls == 2


# ---------------------------------------------------------------------------
# 3. Eliminate duplicate first native DRC pass + run_drc=False option
# ---------------------------------------------------------------------------


def test_single_pass_drc_eliminates_duplicate_check_and_supports_run_drc_false(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cli = _make_fake_cli(tmp_path)
    captured_js: list[str] = []
    live_src = _make_live_pcb_source()
    epro2_b64, _ = _make_saved_epro2_b64()

    def _capture_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        captured_js.append(code)
        if "rfLineCount" in code:
            return {
                "ok": True,
                "value": {
                    "tabId": "t1",
                    "repourOk": True,
                    "savedOk": True,
                    "rfLineCount": 1,
                    "gndViaCount": 4,
                    "drcDetail": [{"name": "Clearance Error", "list": [{"list": ["e1", "e2"]}]}],
                },
            }
        if "getAllPcbsInfo" in code and "return { pcbs:" in code:
            return {"ok": True, "value": {"pcbs": [{"uuid": "pcb_1", "name": "PCB1"}]}}
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "p1", "friendlyName": "DrcTest"},
                "pcbInfo": {"name": "PCB1", "uuid": "pcb_1"},
                "livePcbSource": live_src,
                "projectArchiveB64": epro2_b64,
                "fallbackPads": [],
                "drcRan": "if (true)" in code,
                "drcDetail": [] if "if (true)" in code else [],
            },
        }

    monkeypatch.setattr(cli, "open_project", lambda *a, **kw: "headless-sid")
    monkeypatch.setattr(cli, "close_session", lambda *a, **kw: {"ok": True})
    monkeypatch.setattr(cli, "invoke", _capture_invoke)

    # 1. run_native_drc: zero duplicate check(true, false, false), derives failed from 2 leaf errors
    drc_res = cli.run_native_drc(tmp_path / "dummy.eprj3")
    assert drc_res.ran is True
    assert drc_res.passed is False
    assert drc_res.clearance_error_count == 2
    assert drc_res.total_leaf_errors == 2

    # 2. export_active_pcb_snapshot(run_drc=True) vs run_drc=False
    snap_drc = cli.export_active_pcb_snapshot(tmp_path / "with_drc", session_id="sid-drc", run_drc=True)
    assert snap_drc.native_drc.ran is True
    assert snap_drc.native_drc.passed is True

    snap_nodrc = cli.export_active_pcb_snapshot(tmp_path / "no_drc", session_id="sid-drc", run_drc=False)
    assert snap_nodrc.native_drc.ran is False
    assert "skipped" in snap_nodrc.native_drc.summary

    # Verify NONE of our generated JS calls eda.pcb_Drc.check(true, false, false)
    for js in captured_js:
        assert "eda.pcb_Drc.check(true, false, false)" not in js
        if "eda.pcb_Drc.check(" in js:
            assert js.count("eda.pcb_Drc.check(true, false, true)") == 1

    # Verify _derive_drc_passed edge cases (list, nested errors, boolean, None)
    assert _derive_drc_passed([]) == (True, {}, 0)
    assert _derive_drc_passed([{"name": "Width Error", "list": [{"list": ["a", "b", "c"]}]}]) == (
        False,
        {"Width Error": 3},
        3,
    )
    assert _derive_drc_passed(True) == (True, {}, 0)
    assert _derive_drc_passed(False) == (False, {}, 1)
    assert _derive_drc_passed(None, explicit_drc_ok=True) == (True, {}, 1 if False else 0)


# ---------------------------------------------------------------------------
# 4. Unsaved canvas protection, real fallbackPads & workspace_pull optimizations
# ---------------------------------------------------------------------------


def test_snapshot_prefers_uuid_archive_and_preserves_unsaved_live_traces(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cli = _make_fake_cli(tmp_path)
    saved_b64, _ = _make_saved_epro2_b64(title="UnsavedGuard", saved_line_id="ln_stale_saved_only")
    unsaved_live_pcb = _make_live_pcb_source(line_id="ln_unsaved_before_ctrl_s", width=18.25)
    seen_js: list[str] = []

    def _fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        seen_js.append(code)
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "proj-u-99", "friendlyName": "UnsavedGuard"},
                "pcbInfo": {"name": "PCB1", "uuid": "pcb_1"},
                "livePcbSource": unsaved_live_pcb,
                "projectArchiveB64": saved_b64,
                "fallbackPads": [],
                "drcRan": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _fake_invoke)
    snap = cli.export_active_pcb_snapshot(tmp_path / "unsaved_out", session_id="sid-u1")

    # Verify JS prefers getProjectFileByProjectUuid before falling back to getProjectFile
    js = seen_js[0]
    assert js.index("getProjectFileByProjectUuid") < js.index("getProjectFile(")
    assert snap.has_embedded_libraries is True
    assert snap.snapshot_path.endswith(".epru")

    merged_text = Path(snap.snapshot_path).read_text(encoding="utf-8")
    # Embedded libs + schematic page preserved from saved .epro2 archive
    assert '"docType":"SYMBOL"' in merged_text
    assert '"docType":"FOOTPRINT"' in merged_text
    assert '"docType":"DEVICE"' in merged_text
    assert '"docType":"SCH_PAGE"' in merged_text
    # Unsaved live trace 100% preserved while stale saved PCB block is replaced!
    assert "ln_unsaved_before_ctrl_s" in merged_text
    assert "ln_stale_saved_only" not in merged_text

    doc = parse_epcb2(snap.snapshot_path)
    assert "ln_unsaved_before_ctrl_s" in doc.lines
    assert doc.lines["ln_unsaved_before_ctrl_s"].width == pytest.approx(18.25)


def test_fallback_pads_extract_real_shape_size_and_hole_dimensions(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # 1. Verify JS helper in Node with real EasyEDA V4.1.140 getState_Pad / getState_Hole tuples
    node_bin = shutil.which("node")
    if node_bin:
        harness = (
            "const eda = { pcb_PrimitivePad: { getAll: async () => [\n"
            "  { getState_PrimitiveId: () => 'th1', getState_Net: () => 'GND', getState_Layer: () => 12, getState_PadNumber: () => '1', getState_X: () => 500, getState_Y: () => 350, getState_Rotation: () => 0, getState_Pad: () => ['ELLIPSE', 60, 60], getState_Hole: () => ['ROUND', 36], getState_PadType: () => 0 },\n"
            "  { getState_PrimitiveId: () => 'smd1', getState_Net: () => 'RF_ANT', getState_Layer: () => 1, getState_PadNumber: () => '2', getState_X: () => 288.9, getState_Y: () => 284.3, getState_Rotation: () => 90, getState_Pad: () => ['RECT', 15.75, 31.5, 2], getState_Hole: () => null, getState_PadType: () => 0 },\n"
            "  { getState_PrimitiveId: () => 'slot1', getState_Net: () => 'SHIELD', getState_Layer: () => 12, getState_PadNumber: () => 'S1', getState_X: () => 100, getState_Y: () => 100, getState_Rotation: () => 0, getState_Pad: () => ['OVAL', 55, 32], getState_Hole: () => ['SLOT', 20, 40], getState_PadType: () => 0 },\n"
            "  { getState_PrimitiveId: () => 'nullpad', getState_Net: () => '', getState_Layer: () => 1, getState_PadNumber: () => '3', getState_X: () => 10, getState_Y: () => 10, getState_Rotation: () => 0, getState_Pad: () => null, getState_Hole: () => null }\n"
            "] } };\n"
            + _JS_FALLBACK_PADS_HELPER
            + "\n(async () => { console.log(JSON.stringify(await _extractFallbackPads())); })();\n"
        )
        proc = subprocess.run([node_bin, "-e", harness], capture_output=True, text=True, check=True, timeout=15)
        raw_pads = json.loads(proc.stdout.strip())
    else:
        raw_pads = [
            {"id": "th1", "net": "GND", "layer": 12, "num": "1", "x": 500, "y": 350, "rot": 0, "padRaw": ["ELLIPSE", 60, 60], "holeRaw": ["ROUND", 36]},
            {"id": "smd1", "net": "RF_ANT", "layer": 1, "num": "2", "x": 288.9, "y": 284.3, "rot": 90, "padRaw": ["RECT", 15.75, 31.5, 2], "holeRaw": None},
            {"id": "slot1", "net": "SHIELD", "layer": 12, "num": "S1", "x": 100, "y": 100, "rot": 0, "padRaw": ["OVAL", 55, 32], "holeRaw": ["SLOT", 20, 40]},
            {"id": "nullpad", "net": "", "layer": 1, "num": "3", "x": 10, "y": 10, "rot": 0, "padRaw": None, "holeRaw": None},
        ]

    lines = _format_fallback_pad_lines(raw_pads)
    pcb_file = tmp_path / "fallback_pads.epcb2"
    pcb_file.write_text(_make_live_pcb_source() + "\n".join(lines) + "\n", encoding="utf-8")
    doc = parse_epcb2(pcb_file)

    assert doc.pads["th1"].default_pad == {"padType": "ELLIPSE", "width": 60.0, "height": 60.0}
    assert doc.pads["th1"].hole == {"holeType": "ROUND", "width": 36.0, "height": 36.0}
    assert doc.pads["smd1"].default_pad == {"padType": "RECT", "width": 15.75, "height": 31.5, "radius": 2.0}
    assert doc.pads["smd1"].hole is None
    assert doc.pads["slot1"].default_pad == {"padType": "OVAL", "width": 55.0, "height": 32.0}
    assert doc.pads["slot1"].hole == {"holeType": "SLOT", "width": 20.0, "height": 40.0}
    from rf_pilot.engine.thermal_mcad import _pad_drill_mil

    assert _pad_drill_mil(doc.pads["th1"]) == pytest.approx(36.0)
    # Only the null-API pad falls back to default 20x20
    assert doc.pads["nullpad"].default_pad == {"padType": "RECT", "width": 20.0, "height": 20.0}


def test_workspace_pull_fast_path_bounded_promise_all_and_in_memory_zip(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    saved_b64, saved_bytes = _make_saved_epro2_b64(title="ActiveRFBoard", saved_line_id="ln_old")
    live_src = _make_live_pcb_source(line_id="ln_unsaved_pulled", width=16.0)
    invoke_codes: list[str] = []
    list_session_calls = 0

    class _FastPathCli:
        def list_sessions(self) -> list[dict[str, Any]]:
            nonlocal list_session_calls
            list_session_calls += 1
            return [{"sessionId": "gui-fp-1", "status": "alive", "headless": False, "origin": "user", "title": "ActiveRFBoard"}]

        def invoke(self, sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
            invoke_codes.append(code)
            if "matchedCurrent" in code:
                return {
                    "ok": True,
                    "value": {
                        "ok": True,
                        "matchedCurrent": True,
                        "isCurrentOpen": True,
                        "projectUuid": "proj-active-uuid-777",
                        "projectName": "ActiveRFBoard",
                        "archiveB64": saved_b64,
                        "livePcbSource": live_src,
                        "exportErr": "",
                    },
                }
            return {"ok": True, "value": {"ok": True, "currentProjectUuid": "", "currentProjectName": "", "projects": []}}

    # Must NEVER invoke headless lceda-pro converter for valid V3 .epro2 archives!
    def _forbid_headless(*a: Any, **kw: Any) -> Path:
        raise AssertionError("Headless lceda-pro conversion must NOT run for V3 .epro2 archives!")

    monkeypatch.setattr(workspace_pull, "LcedaCli", _FastPathCli)
    monkeypatch.setattr(workspace_pull, "_convert_archive_via_headless_lceda", _forbid_headless)

    # 1. Fast-path active project pull: 1 single invoke, ZERO account traversal (no getAllTeamsInfo), ZERO list_sessions!
    pulled = pull_workspace_project("activerfboard", output_dir=tmp_path / "fast_pull", session_id="gui-fp-1")
    assert pulled["ok"] is True
    assert pulled["project_uuid"] == "proj-active-uuid-777"
    assert len(invoke_codes) == 1
    assert "getAllTeamsInfo" not in invoke_codes[0]
    assert list_session_calls == 0
    doc = parse_epcb2(pulled["epcb2_path"])
    assert "ln_unsaved_pulled" in doc.lines
    assert "ln_old" not in doc.lines
    assert not (tmp_path / "fast_pull" / "_pulled_archive").exists(), "V3 archive must unpack directly in memory"

    # 2. prepare_wild_board_archive also unpacks V3 .epro2 in memory without _raw_extracted or headless CLI
    epro2_disk = tmp_path / "in_mem.epro2"
    epro2_disk.write_bytes(saved_bytes)
    prep = prepare_wild_board_archive(epro2_disk, tmp_path / "prep_out")
    assert prep["ok"] is True
    assert prep["conversion_method"] == "python_v3_unpack"
    assert not (tmp_path / "prep_out" / "_raw_extracted").exists()

    # 3. list_workspace_projects uses bounded Promise.all batching (verify in Node with 20 mock projects!)
    invoke_codes.clear()
    listed = list_workspace_projects(session_id="gui-fp-1")
    assert listed["ok"] is True
    list_js = invoke_codes[0]
    assert "Promise.all(" in list_js
    assert "const CHUNK = 8" in list_js

    node_bin = shutil.which("node")
    if node_bin:
        harness = (
            "let inflight = 0, maxInflight = 0;\n"
            "const eda = {\n"
            "  dmt_Project: {\n"
            "    getCurrentProjectInfo: async () => ({ uuid: 'p_0', name: 'P0', friendlyName: 'Proj_0' }),\n"
            "    getAllProjectsUuid: async (t, f) => f ? ['p_18', 'p_19'] : Array.from({length: 18}, (_, i) => 'p_' + i),\n"
            "    getProjectInfo: async (uid) => {\n"
            "      inflight++; if (inflight > maxInflight) maxInflight = inflight;\n"
            "      await new Promise(r => setTimeout(r, 8));\n"
            "      inflight--;\n"
            "      return { uuid: uid, name: uid, friendlyName: 'F_' + uid };\n"
            "    }\n"
            "  },\n"
            "  dmt_Team: { getAllTeamsInfo: async () => [{ uuid: 't1', name: 'Team1' }] },\n"
            "  dmt_Folder: { getAllFoldersUuid: async () => ['f1'], getFolderInfo: async () => ({ name: 'RF' }) }\n"
            "};\n"
            "const run = async () => {\n" + list_js + "\n};\n"
            "run().then(r => console.log(JSON.stringify({ count: r.projects.length, maxInflight })));\n"
        )
        proc = subprocess.run([node_bin, "-e", harness], capture_output=True, text=True, check=True, timeout=15)
        node_out = json.loads(proc.stdout.strip())
        assert node_out["count"] == 20
        assert 2 <= node_out["maxInflight"] <= 8, f"Expected bounded concurrency in [2,8], got {node_out['maxInflight']}"


# ---------------------------------------------------------------------------
# 5. 60-second process-level live snapshot cache & mutation invalidation
# ---------------------------------------------------------------------------


def test_live_snapshot_cache_materialization_and_auto_invalidation_on_mutations(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cli = _make_fake_cli(tmp_path)
    saved_b64, _ = _make_saved_epro2_b64(title="CacheBoard")
    live_src = _make_live_pcb_source(line_id="ln_v1")
    invoke_calls = 0

    def _fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        nonlocal invoke_calls
        invoke_calls += 1
        if "ops.rebuildCopper" in code:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "saved": False,
                    "pcbName": "PCB1",
                    "movedComponents": 0,
                    "modifiedLines": 1,
                    "deletedLines": 0,
                    "createdLines": 0,
                    "createdVias": 0,
                    "createdRegions": 0,
                    "repourOk": True,
                    "drcDetail": [],
                },
            }
        if "buildModifyPayload" in code:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "schPagesCount": 1,
                    "schUpdated": 1,
                    "schTouched": ["C1"],
                    "pcbUpdated": 1,
                    "pcbTouched": ["C1"],
                    "ercStrictOk": True,
                    "ercDetail": [],
                    "drcDetail": [],
                },
            }
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "proj-c1", "friendlyName": "CacheBoard"},
                "pcbInfo": {"name": "PCB1", "uuid": "pcb_c1"},
                "livePcbSource": live_src,
                "projectArchiveB64": saved_b64,
                "fallbackPads": [],
                "drcRan": "if (true)" in code,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _fake_invoke)

    # 1. Cold capture -> cache miss
    dir_a = tmp_path / "dir_a"
    snap1 = cli.export_active_pcb_snapshot(dir_a, session_id="sid-cache-1")
    assert snap1.cache_hit is False
    assert invoke_calls == 1
    assert "invoke_ms" in snap1.timing_breakdown_ms and "total_ms" in snap1.timing_breakdown_ms
    orig_bytes = Path(snap1.snapshot_path).read_bytes()

    # Delete original dir_a to prove cache materializes from stored snapshot_bytes into dir_b!
    shutil.rmtree(dir_a)
    dir_b = tmp_path / "dir_b"
    snap2 = cli.export_active_pcb_snapshot(dir_b, session_id="sid-cache-1")
    assert snap2.cache_hit is True
    assert invoke_calls == 1
    assert Path(snap2.snapshot_path).parent == dir_b
    assert Path(snap2.snapshot_path).read_bytes() == orig_bytes
    assert snap2.timing_breakdown_ms["invoke_ms"] == 0.0

    # 2. Different run_drc key -> independent cache miss
    snap_fast = cli.export_active_pcb_snapshot(tmp_path / "dir_nodrc", session_id="sid-cache-1", run_drc=False)
    assert snap_fast.cache_hit is False
    assert invoke_calls == 2

    # 3. force_refresh=True bypasses cache
    snap_forced = cli.export_active_pcb_snapshot(tmp_path / "dir_forced", session_id="sid-cache-1", force_refresh=True)
    assert snap_forced.cache_hit is False
    assert invoke_calls == 3

    # 4. Per-session invalidation leaves other sessions cached
    snap_other = cli.export_active_pcb_snapshot(tmp_path / "dir_other", session_id="sid-other")
    assert snap_other.cache_hit is False and invoke_calls == 4
    invalidate_live_snapshot_cache("sid-cache-1")
    snap_other_hit = cli.export_active_pcb_snapshot(tmp_path / "dir_other_2", session_id="sid-other")
    assert snap_other_hit.cache_hit is True and invoke_calls == 4

    # 5. apply_live_canvas_operations invalidates cache at start & end (no stale post-mutation read!)
    cli.export_active_pcb_snapshot(tmp_path / "pre_mut", session_id="sid-cache-1")
    calls_before_mut = invoke_calls
    cli.apply_live_canvas_operations(
        {"line_width_updates": [{"id": "ln_v1", "width_mil": 12.0}]},
        session_id="sid-cache-1",
        backup_dir=tmp_path / "bk_mut",
    )
    # 1 fresh backup capture + 1 mutation invoke
    assert invoke_calls == calls_before_mut + 2
    snap_after_mut = cli.export_active_pcb_snapshot(tmp_path / "post_mut", session_id="sid-cache-1")
    assert snap_after_mut.cache_hit is False

    # 6. sync_live_components_and_verify also invalidates cache automatically!
    cli.sync_live_components_and_verify(
        [{"designator": "C1", "value": "100nF", "lcsc_id": "C14663"}],
        session_id="sid-cache-1",
        backup_dir=tmp_path / "bk_sync",
    )
    snap_after_sync = cli.export_active_pcb_snapshot(tmp_path / "post_sync", session_id="sid-cache-1")
    assert snap_after_sync.cache_hit is False

    # 7. Backward compatibility: ActiveSnapshotResult can still be constructed with original 8 positional/keyword fields
    legacy = ActiveSnapshotResult(
        session_id="s",
        window_title="w",
        project_name="p",
        pcb_name="pcb",
        pcb_uuid="u",
        snapshot_path="x.epcb2",
        has_embedded_libraries=False,
        native_drc=NativeDrcResult(ran=True, passed=True, summary="ok"),
    )
    assert legacy.cache_hit is False
    assert legacy.timing_breakdown_ms == {}


# ---------------------------------------------------------------------------
# 6. Highlight Toast & 10-mil viewport_region_mil unit conversion
# ---------------------------------------------------------------------------


def test_highlight_toast_message_and_10mil_viewport_unit_conversion(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    cli = _make_fake_cli(tmp_path)
    seen_js: list[str] = []

    def _fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        seen_js.append(code)
        # Simulate REAL EasyEDA Pro V4.1.140 zoomTo() returning 10-mil coordinates for C1 at (288.8892, 267.7908) mil!
        return {
            "ok": True,
            "value": {
                "ok": True,
                "pcbName": "PCB1",
                "selectedCount": 1,
                "matchedDesignators": ["C1"],
                "matchedNets": ["RF_ANT"],
                "markerCount": 5,
                "viewport": {
                    "left": 1.16392,
                    "right": 56.61392,
                    "top": 49.65408,
                    "bottom": 3.90408,
                },
                "focusMil": [288.8892, 267.7908],
                "focusSpanMil": 260.0,
                "scaleRatio": 20,
                "toastShown": True,
            },
        }

    monkeypatch.setattr(cli, "invoke", _fake_invoke)
    res = cli.highlight_in_active_pcb(designators=["C1"], nets=["RF_ANT"], session_id="sid-hl-1")

    assert res.ok is True
    assert "RF-Pilot: 无损临时雷达定位（未改动铜皮，支持一键清除或 Ctrl+Z）" in seen_js[0]
    assert res.viewport_region_mil is not None
    # Verify 10-mil -> mil conversion centered accurately on (288.89, 267.79) mil!
    mid_x = 0.5 * (res.viewport_region_mil["left"] + res.viewport_region_mil["right"])
    mid_y = 0.5 * (res.viewport_region_mil["top"] + res.viewport_region_mil["bottom"])
    assert mid_x == pytest.approx(288.89, abs=0.2)
    assert mid_y == pytest.approx(267.79, abs=0.2)

    # Verify idempotency: already-in-mil viewport is NOT multiplied by 10 again!
    already_mil = _normalize_viewport_region_mil(res.viewport_region_mil, (288.8892, 267.7908))
    assert already_mil == res.viewport_region_mil

    # Verify origin (0, 0) 10-mil viewport normalization
    origin_10mil = {"left": -27.7, "right": 27.7, "top": 22.9, "bottom": -22.9}
    origin_mil = _normalize_viewport_region_mil(origin_10mil, (0.0, 0.0), focus_span_mil=300.0, scale_ratio=20.0)
    assert origin_mil == {"left": -277.0, "right": 277.0, "top": 229.0, "bottom": -229.0}
    assert res.timing_breakdown_ms.get("total_ms", 0.0) >= 0.0
    assert "lceda_ipc_ms" in res.timing_breakdown_ms


def test_cross_cache_inspect_to_reshape_plan_and_run_drc_false_reuse(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify `inspect_active_easyeda_json` -> `plan_board_reshape('live')` reuses `.epru` cache with 0 extra IPC."""
    import rf_pilot.eda.lceda_cli as lceda_cli_mod
    import rf_pilot.engine.reshape_planner as rp_mod
    from rf_pilot.mcp_server import inspect_active_easyeda_json

    fake_exe = tmp_path / "lceda-pro.exe"
    fake_exe.write_text("stub", encoding="utf-8")
    epru_b64, _ = _make_saved_epro2_b64(title="LabX")
    live_pcb_src = _make_live_pcb_source()
    invoke_calls: list[str] = []

    class _FakeCli(LcedaCli):
        def __init__(self, executable: Any = None) -> None:
            super().__init__(executable=fake_exe)

        def list_sessions(self) -> list[dict[str, Any]]:
            return [{"sessionId": "sid-x1", "status": "alive", "headless": False, "origin": "user", "title": "LabX"}]

        def invoke(self, session_id: str, code: str, timeout: int = 45) -> dict[str, Any]:
            invoke_calls.append(session_id)
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "projectInfo": {"uuid": "proj-x1", "friendlyName": "LabX"},
                    "pcbInfo": {"uuid": "pcb-x1", "name": "PCB1"},
                    "livePcbSource": live_pcb_src,
                    "projectArchiveName": "LabX.epro2",
                    "projectArchiveB64": epru_b64,
                    "projectArchiveSource": "getProjectFileByProjectUuid",
                    "fallbackPads": [],
                    "drcRan": True,
                    "drcOk": True,
                    "drcDetail": [],
                },
            }

    monkeypatch.setattr(lceda_cli_mod, "detect_lceda_executable", lambda: fake_exe)
    monkeypatch.setattr(lceda_cli_mod, "LcedaCli", _FakeCli)
    monkeypatch.setattr(rp_mod, "LcedaCli", _FakeCli)

    # 1. inspect_active_easyeda populates _LIVE_SNAPSHOT_CACHE (1 IPC)
    insp = inspect_active_easyeda_json(output_dir=str(tmp_path / "insp"), session_id="sid-x1")
    assert insp["available"] is True
    assert insp["cache_hit"] is False
    assert "review_packet" in insp
    assert "timing_breakdown_ms" in insp
    assert len(invoke_calls) == 1

    # 2. plan_board_reshape("live") reuses _LIVE_SNAPSHOT_CACHE via allow_pcb_snapshot_reuse=True (0 extra IPC!)
    plan = rp_mod.plan_board_reshape(
        project_path="live",
        output_dir=tmp_path / "plan",
        live_session_id="sid-x1",
    )
    assert plan["source_mode"] == "live_easyeda"
    assert plan["cache_hit"] is True
    assert plan["timing_breakdown_ms"]["cache_hit"] is True
    assert len(invoke_calls) == 1

    # 3. plan_board_reshape("live", run_drc=False) also reuses unexpired (sid, True) project/pcb snapshot (0 extra IPC)
    plan_nodrc = rp_mod.plan_board_reshape(
        project_path="live",
        output_dir=tmp_path / "plan_nodrc",
        live_session_id="sid-x1",
        run_drc=False,
    )
    assert plan_nodrc["cache_hit"] is True
    assert len(invoke_calls) == 1

    # 4. Live schematic mutation invalidates cache
    cli = _FakeCli()
    monkeypatch.setattr(
        cli,
        "export_active_project_snapshot",
        lambda *a, **kw: type("S", (), {"snapshot_path": str(tmp_path / "bk.epru")})(),
    )
    cli.apply_live_schematic_operations({"update_component_attrs": []}, session_id="sid-x1", backup_dir=tmp_path / "bk")
    s_post = cli.export_active_pcb_snapshot(tmp_path / "post_sch", session_id="sid-x1")
    assert s_post.cache_hit is False
    assert len(invoke_calls) == 3  # 1 initial + 1 live sch invoke + 1 fresh post-mutation snapshot


def test_rt006_rt007_rt008_rt010_cache_guards_dochead_and_dead_dict_retry(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify RT-006 (title switch eviction, .epcb2 cross-cache reject, failed DRC non-poison), RT-007, RT-008, RT-010a."""
    from rf_pilot.eda.lceda_bridge import (
        _merge_epru_libs_with_live_pcb,
        invoke_gui_session_fast,
    )

    # RT-007: reordered DOCHEAD keys > 64 bytes before `type` still replace old PCB block cleanly
    long_uuid = "u" * 64
    epru_reordered = "\n".join([
        _v3_line({"id": long_uuid, "ticket": 1, "type": "DOCHEAD"}, {"docType": "FOOTPRINT", "uuid": "fp1"}),
        _v3_line({"type": "META", "ticket": 2, "id": "META"}, {"title": "R0402"}),
        _v3_line({"id": long_uuid, "ticket": 3, "type": "DOCHEAD"}, {"docType": "PCB", "uuid": "pcb1"}),
        _v3_line({"type": "LINE", "ticket": 4, "id": "old_line_to_drop"}, {"netName": "N1", "layerId": 1, "startX": 0, "startY": 0, "endX": 10, "endY": 0, "width": 6}),
    ])
    merged = _merge_epru_libs_with_live_pcb(epru_reordered, _make_live_pcb_source(line_id="new_live_line"))
    assert "old_line_to_drop" not in merged
    assert "new_live_line" in merged
    assert "R0402" in merged

    # RT-010a: zoomToSelectedPrimitives (focus_xy=None) with tiny <15 mil box scales by 10x
    vp_scaled = _normalize_viewport_region_mil({"left": 1.0, "right": 10.0, "top": 8.0, "bottom": 2.0}, None)
    assert vp_scaled == {"left": 10.0, "right": 100.0, "top": 80.0, "bottom": 20.0}

    # RT-006a: switching project window title on same session_id evicts stale cache
    cli = _make_fake_cli(tmp_path)
    cur_title = {"t": "ProjectA | 嘉立创EDA"}
    b64_a, _ = _make_saved_epro2_b64(title="ProjectA")
    b64_b, _ = _make_saved_epro2_b64(title="ProjectB")
    inv_cnt = {"n": 0}

    monkeypatch.setattr(
        cli,
        "list_sessions",
        lambda: [{"sessionId": "sid-sw", "status": "alive", "headless": False, "origin": "user", "title": cur_title["t"]}],
    )

    def _inv_sw(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        inv_cnt["n"] += 1
        is_b = cur_title["t"].startswith("ProjectB")
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "pb" if is_b else "pa", "friendlyName": "ProjectB" if is_b else "ProjectA"},
                "pcbInfo": {"uuid": "pcbb" if is_b else "pcba", "name": "PCB1"},
                "livePcbSource": _make_live_pcb_source(),
                "projectArchiveB64": b64_b if is_b else b64_a,
                "fallbackPads": [],
                "drcRan": True,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _inv_sw)
    s_a = cli.export_active_pcb_snapshot(tmp_path / "sw_a")
    assert s_a.project_name == "ProjectA"
    cur_title["t"] = "ProjectB | 嘉立创EDA"
    invalidate_session_cache()
    s_b = cli.export_active_pcb_snapshot(tmp_path / "sw_b")
    assert s_b.cache_hit is False
    assert s_b.project_name == "ProjectB"
    assert inv_cnt["n"] == 2

    # RT-006b: .epcb2-only archive (no SCH_PAGE) must NOT be cross-reused by export_active_project_snapshot
    invalidate_live_snapshot_cache()
    epcb_buf = io.BytesIO()
    with zipfile.ZipFile(epcb_buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("pcb/PCB1.epcb2", _make_live_pcb_source())
    epcb_only_b64 = base64.b64encode(epcb_buf.getvalue()).decode("ascii")
    inv_epcb = {"n": 0}

    def _inv_epcb(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        inv_epcb["n"] += 1
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "pe", "friendlyName": "NoSchProj"},
                "pcbInfo": {"uuid": "pcbe", "name": "PCB1"},
                "livePcbSource": _make_live_pcb_source(),
                "projectArchiveB64": epcb_only_b64,
                "fallbackPads": [],
                "schPages": [{"uuid": "pg1", "name": "P1", "source": "sch_live", "componentCount": 1, "wireCount": 0}],
                "boards": [],
                "drcRan": True,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _inv_epcb)
    s_epcb = cli.export_active_pcb_snapshot(tmp_path / "epcb_pcb", session_id="sid-epcb")
    assert s_epcb.snapshot_path.endswith(".epcb2")
    p_epcb = cli.export_active_project_snapshot(
        tmp_path / "epcb_proj", session_id="sid-epcb", allow_pcb_snapshot_reuse=True
    )
    assert p_epcb.cache_hit is False
    assert inv_epcb["n"] == 2

    # RT-006c: failed run_drc=True (drcRan=False) labels failure honestly and does NOT poison cache
    invalidate_live_snapshot_cache()
    inv_drc_fail = {"n": 0}

    def _inv_drc_fail(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        inv_drc_fail["n"] += 1
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"uuid": "pf", "friendlyName": "DrcFailProj"},
                "pcbInfo": {"uuid": "pcbf", "name": "PCB1"},
                "livePcbSource": _make_live_pcb_source(),
                "projectArchiveB64": b64_a,
                "fallbackPads": [],
                "drcRan": inv_drc_fail["n"] >= 2,
                "drcOk": inv_drc_fail["n"] >= 2,
                "drcDetail": [],
            },
        }

    monkeypatch.setattr(cli, "invoke", _inv_drc_fail)
    s_fail = cli.export_active_pcb_snapshot(tmp_path / "df1", session_id="sid-df", run_drc=True)
    assert s_fail.native_drc.ran is False
    assert "failed" in s_fail.native_drc.summary.lower()
    s_recov = cli.export_active_pcb_snapshot(tmp_path / "df2", session_id="sid-df", run_drc=True)
    assert s_recov.cache_hit is False
    assert s_recov.native_drc.ran is True
    assert inv_drc_fail["n"] == 2

    # RT-008: invoke_gui_session_fast (session_id=None) retries when invoke returns dead-session dict
    invalidate_session_cache()
    sess_step = {"n": 0}
    inv_dead_sids: list[str] = []

    def _list_switch() -> list[dict[str, Any]]:
        sess_step["n"] += 1
        sid_now = "old-sid" if sess_step["n"] == 1 else "new-sid"
        return [{"sessionId": sid_now, "status": "alive", "headless": False, "origin": "user", "title": sid_now}]

    def _inv_dead_dict(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        inv_dead_sids.append(sid)
        if sid == "old-sid":
            return {"ok": False, "error": "Session old-sid not found"}
        return {"ok": True, "value": {"recovered": True}}

    monkeypatch.setattr(cli, "list_sessions", _list_switch)
    monkeypatch.setattr(cli, "invoke", _inv_dead_dict)
    got_sid, _, got_inv, got_err = invoke_gui_session_fast(cli, None, "return 1;")
    assert got_err is None
    assert got_sid == "new-sid"
    assert got_inv == {"ok": True, "value": {"recovered": True}}
    assert inv_dead_sids == ["old-sid", "new-sid"]
