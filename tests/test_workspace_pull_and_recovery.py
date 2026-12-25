"""Comprehensive tests for `workspace_pull.py` and `recovery_hints.py`."""

from __future__ import annotations

import base64
import io
import json
import zipfile
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.agent.recovery_hints import (
    SUPPORTED_MCP_HOSTS,
    enrich_tool_response_with_recovery,
    run_init_wizard,
)
from rf_pilot.eda import workspace_pull
from rf_pilot.eda.workspace_pull import (
    list_workspace_projects,
    prepare_wild_board_archive,
    pull_workspace_project,
)
from rf_pilot.eprj3.parser import find_epcb2_files, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]


# ---------------------------------------------------------------------------
# Helpers: synthetic V3 .epru / .epro2 builder
# ---------------------------------------------------------------------------


def _v3_line(outer: dict[str, Any], inner: dict[str, Any] | str | None) -> str:
    o_str = json.dumps(outer, separators=(",", ":"), ensure_ascii=False)
    if inner is None or inner == "":
        return f'{o_str}||""|'
    i_str = json.dumps(inner, separators=(",", ":"), ensure_ascii=False)
    return f"{o_str}||{i_str}|"


def _build_synthetic_v3_epro2(
    zip_path: Path,
    *,
    title: str = "Synth_RF_Board",
    include_empty_high_ticket_scratch_pcb: bool = False,
    include_deleted_sch_page: bool = False,
) -> Path:
    lines: list[str] = [
        # Footprint with 2 pads
        _v3_line({"type": "DOCHEAD", "ticket": 1}, {"docType": "FOOTPRINT", "uuid": "fp_0402", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 2, "id": "META"}, {"title": "R0402"}),
        _v3_line(
            {"type": "PAD", "ticket": 3, "id": "pad1"},
            {
                "layerId": 1,
                "num": "1",
                "centerX": -20.0,
                "centerY": 0.0,
                "padAngle": 0.0,
                "defaultPad": {"padType": "RECT", "width": 20.0, "height": 24.0},
            },
        ),
        _v3_line(
            {"type": "PAD", "ticket": 4, "id": "pad2"},
            {
                "layerId": 1,
                "num": "2",
                "centerX": 20.0,
                "centerY": 0.0,
                "padAngle": 0.0,
                "defaultPad": {"padType": "RECT", "width": 20.0, "height": 24.0},
            },
        ),
        # Symbol
        _v3_line({"type": "DOCHEAD", "ticket": 5}, {"docType": "SYMBOL", "uuid": "sym_r", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 6, "id": "META"}, {"title": "RES"}),
        # Device linking symbol + footprint
        _v3_line({"type": "DOCHEAD", "ticket": 7}, {"docType": "DEVICE", "uuid": "dev_r", "client": "c1"}),
        _v3_line(
            {"type": "META", "ticket": 8, "id": "META"},
            {"title": "10k", "attributes": {"Footprint": "fp_0402", "Symbol": "sym_r", "Value": "10k"}},
        ),
        # Board + Schematic + Active Schematic Page
        _v3_line({"type": "DOCHEAD", "ticket": 9}, {"docType": "BOARD", "uuid": "board_main", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 10, "id": "META"}, {"title": "Board1", "zIndex": 1}),
        _v3_line({"type": "DOCHEAD", "ticket": 11}, {"docType": "SCH", "uuid": "sch_main", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 12, "id": "META"}, {"title": "Schematic1", "board": "board_main"}),
        _v3_line({"type": "DOCHEAD", "ticket": 13}, {"docType": "SCH_PAGE", "uuid": "page_active", "client": "c1"}),
        _v3_line({"type": "META", "ticket": 14, "id": "META"}, {"title": "P1"}),
    ]

    if include_deleted_sch_page:
        lines.extend(
            [
                _v3_line({"type": "DOCHEAD", "ticket": 15}, {"docType": "SCH_PAGE", "uuid": "page_deleted", "client": "c1"}),
                _v3_line({"type": "META", "ticket": 16, "id": "META"}, {"title": "DeletedSheet"}),
                _v3_line({"type": "DELETE_DOC", "ticket": 17}, {"isDelete": True}),
            ]
        )

    if include_empty_high_ticket_scratch_pcb:
        # Empty 2-layer scratch PCB named "A_Scratch" (sorts alphabetically before "MainPCB" and has higher ticket!)
        lines.extend(
            [
                _v3_line({"type": "DOCHEAD", "ticket": 9000}, {"docType": "PCB", "uuid": "pcb_scratch_empty", "client": "c1"}),
                _v3_line({"type": "META", "ticket": 9001, "id": "META"}, {"title": "A_Scratch", "board": ""}),
                _v3_line(
                    {"type": "LAYER", "ticket": 9002, "id": '["LAYER",1]'},
                    {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True},
                ),
                _v3_line(
                    {"type": "LAYER", "ticket": 9003, "id": '["LAYER",15]'},
                    {"layerId": 15, "layerType": "PLANE", "layerName": "Inner1", "use": False},
                ),
                _v3_line(
                    {"type": "LAYER", "ticket": 9004, "id": '["LAYER",16]'},
                    {"layerId": 16, "layerType": "SIGNAL", "layerName": "Inner2", "use": False},
                ),
                _v3_line(
                    {"type": "LAYER", "ticket": 9005, "id": '["LAYER",2]'},
                    {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True},
                ),
            ]
        )

    # Real 4-layer populated primary PCB
    lines.extend(
        [
            _v3_line({"type": "DOCHEAD", "ticket": 100}, {"docType": "PCB", "uuid": "pcb_real_4l", "client": "c1"}),
            _v3_line({"type": "META", "ticket": 101, "id": "META"}, {"title": "MainPCB", "board": "board_main"}),
            _v3_line(
                {"type": "LAYER", "ticket": 102, "id": '["LAYER",1]'},
                {"layerId": 1, "layerType": "TOP", "layerName": "Top Layer", "use": True},
            ),
            _v3_line(
                {"type": "LAYER", "ticket": 103, "id": '["LAYER",15]'},
                {"layerId": 15, "layerType": "PLANE", "layerName": "GND", "use": True},
            ),
            _v3_line(
                {"type": "LAYER", "ticket": 104, "id": '["LAYER",16]'},
                {"layerId": 16, "layerType": "PLANE", "layerName": "3V3", "use": True},
            ),
            _v3_line(
                {"type": "LAYER", "ticket": 105, "id": '["LAYER",2]'},
                {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom Layer", "use": True},
            ),
            _v3_line(
                {"type": "COMPONENT", "ticket": 106, "id": "comp_r1"},
                {
                    "layerId": 1,
                    "x": 100.0,
                    "y": 200.0,
                    "angle": 0.0,
                    "attrs": {
                        "Designator": "R1",
                        "Footprint": "fp_0402",
                        "Device": "dev_r",
                    },
                },
            ),
            _v3_line(
                {"type": "PAD_NET", "ticket": 108, "id": '["PAD_NET","comp_r1","1"]'},
                {"compId": "comp_r1", "padNum": "1", "net": "RF_ANT"},
            ),
            _v3_line(
                {"type": "PAD_NET", "ticket": 109, "id": '["PAD_NET","comp_r1","2"]'},
                {"compId": "comp_r1", "padNum": "2", "net": "GND"},
            ),
            _v3_line(
                {"type": "LINE", "ticket": 110, "id": "ln_rf_1"},
                {
                    "netName": "RF_ANT",
                    "layerId": 1,
                    "startX": 0.0,
                    "startY": 200.0,
                    "endX": 80.0,
                    "endY": 200.0,
                    "width": 6.7,
                },
            ),
            _v3_line(
                {"type": "VIA", "ticket": 111, "id": "via_gnd_1"},
                {
                    "netName": "GND",
                    "centerX": 140.0,
                    "centerY": 200.0,
                    "holeDiameter": 12.0,
                    "viaDiameter": 24.0,
                    "viaType": "SUTURE",
                },
            ),
        ]
    )

    zip_path.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("project2.json", json.dumps({"title": title, "editorVersion": "4.1.128"}, ensure_ascii=False))
        zf.writestr(f"{title}.epru", "\n".join(lines) + "\n")
    return zip_path


# ---------------------------------------------------------------------------
# 1. Tests for `enrich_tool_response_with_recovery` (10+ scenarios & idempotency)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("tool_name", "payload", "expected_code", "expected_keywords"),
    [
        (
            "execute_board_reshape",
            {"ok": True, "status": "CONFIRMATION_REQUIRED", "plan_hash": "abc123"},
            "CONFIRMATION_REQUIRED",
            ["confirmed=True", "engineer"],
        ),
        (
            "execute_interface_expansion",
            {
                "ok": False,
                "status": "NOT_APPLIED",
                "action_logs": [{"type": "add_subcircuit", "status": "SPACE_EXHAUSTED", "error": "no space"}],
            },
            "SPACE_EXHAUSTED",
            ['placement_hint="auto"', "0402"],
        ),
        (
            "execute_interface_expansion",
            {"ok": False, "status": "NOT_APPLIED", "error": "All-or-nothing rollback"},
            "NOT_APPLIED",
            ['placement_hint="auto"', "0402"],
        ),
        (
            "export_manufacturing_pack",
            {"ok": False, "status": "BLOCKED_BY_DRC", "reason": "3 clearance errors"},
            "BLOCKED_BY_DRC",
            ["validate_with_lceda", "preflight_check", "force=True"],
        ),
        (
            "plan_power_topology_swap",
            {"ok": False, "status": "NEEDS_VREF_CONFIRMATION", "reason": "Unknown Vref for custom DCDC"},
            "NEEDS_VREF_CONFIRMATION",
            ["vref_override", "plan_power_topology_swap"],
        ),
        (
            "execute_interface_expansion",
            {
                "ok": False,
                "status": "NOT_APPLIED",
                "action_logs": [{"type": "add_subcircuit", "status": "NO_SAFE_IDLE_GPIO"}],
            },
            "NO_SAFE_IDLE_GPIO",
            ["plan_board_reshape", "add_subcircuit"],
        ),
        (
            "upgrade_mcu_cross_package",
            {"ok": False, "status": "BOARD_TOO_SMALL_REQUIRES_EXPANSION"},
            "BOARD_TOO_SMALL_REQUIRES_EXPANSION",
            ["allow_board_expand=True", "engineer"],
        ),
        (
            "execute_board_reshape",
            {"ok": False, "status": "PLAN_HASH_MISMATCH"},
            "PLAN_HASH_MISMATCH",
            ["plan_board_reshape", "plan_hash"],
        ),
        (
            "execute_board_reshape",
            {"ok": False, "status": "STALE_SOURCE_MISMATCH"},
            "STALE_SOURCE_MISMATCH",
            ["plan_board_reshape"],
        ),
        (
            "execute_board_reshape",
            {"ok": False, "status": "LIVE_SESSION_MISMATCH"},
            "LIVE_SESSION_MISMATCH",
            ["inspect_active_easyeda", "project_path"],
        ),
        (
            "inspect_active_easyeda",
            {"ok": False, "error": "未检测到正在运行的嘉立创EDA客户端会话。"},
            "LIVE_EASYEDA_WINDOW_NOT_OPEN",
            ["inspect_active_easyeda", "project_path"],
        ),
        (
            "execute_2layer_to_4layer_upgrade",
            {"ok": False, "status": "ALREADY_MULTILAYER"},
            "ALREADY_MULTILAYER",
            ["apply_rf_fix", "tune_bus_group_delay"],
        ),
        (
            "apply_rf_fix",
            {
                "acceptance_passed": False,
                "width_clamped_segments": [{"line_id": "e12", "clamped_width_mil": 8.0}],
            },
            "WIDTH_CLAMPED_BY_OBSTACLES",
            ["list_stackups", "JLC04161H-3313", "JLC04101H-3313"],
        ),
        (
            "inspect_project",
            {"ok": False, "error": "Could not locate .epcb2/.epru/.epro2 under: /missing/board"},
            "FILE_NOT_FOUND",
            ["project_path", "rf-pilot init"],
        ),
        (
            "validate_with_lceda",
            {"available": False, "message": "lceda-pro (v4.1.70+) not detected on this host"},
            "LCEDA_CLI_UNAVAILABLE",
            ["rf-pilot init", "preflight_check"],
        ),
    ],
)
def test_enrich_tool_response_with_recovery_all_scenarios(
    tool_name: str,
    payload: dict[str, Any],
    expected_code: str,
    expected_keywords: list[str],
) -> None:
    original_snapshot = json.loads(json.dumps(payload))
    enriched = enrich_tool_response_with_recovery(tool_name, payload)

    # Original input dict is never mutated in-place
    assert payload == original_snapshot

    assert enriched["error_code"] == expected_code
    hint = enriched["recovery_hint"]
    assert isinstance(hint, str) and len(hint) > 20
    for kw in expected_keywords:
        assert kw in hint, f"Expected '{kw}' in recovery_hint: {hint}"

    # Strict idempotency across repeated calls
    enriched_twice = enrich_tool_response_with_recovery(tool_name, enriched)
    assert enriched_twice == enriched


def test_enrich_tool_response_leaves_healthy_payload_untouched() -> None:
    clean = {"ok": True, "status": "APPLIED", "acceptance_passed": True, "converged": True}
    res = enrich_tool_response_with_recovery("apply_rf_fix", clean)
    assert res == clean
    assert "error_code" not in res
    assert "recovery_hint" not in res


# ---------------------------------------------------------------------------
# 2. Tests for `run_init_wizard`
# ---------------------------------------------------------------------------


def test_run_init_wizard_all_hosts_and_valid_json_snippets(tmp_path: Path) -> None:
    info = run_init_wizard(host="all")
    assert info["ok"] is True
    assert Path(info["repo_root"]).is_dir()
    assert Path(info["python_executable"]).is_file()
    assert Path(info["pythonpath"]).is_dir()
    assert info["all_core_packages_installed"] is True
    for pkg in ("numpy", "shapely", "mcp", "pydantic"):
        assert info["packages"][pkg]["installed"] is True
    assert info["cases_count"] >= 3

    for host_name in SUPPORTED_MCP_HOSTS:
        assert host_name in info["mcp_configs"]
        assert host_name in info["mcp_snippets"]
        parsed = json.loads(info["mcp_snippets"][host_name])
        assert parsed == info["mcp_configs"][host_name]
        srv = parsed["mcpServers"]["rf-pilot-easyeda"]
        assert srv["args"] == ["-m", "rf_pilot.cli", "mcp"]
        assert srv["env"]["PYTHONPATH"] == info["pythonpath"]

    # Non-destructive merge into an existing MCP config file
    cfg_file = tmp_path / "mcp_config.json"
    cfg_file.write_text(
        json.dumps({"mcpServers": {"existing-other-tool": {"command": "node", "args": ["index.js"]}}}),
        encoding="utf-8",
    )
    written_res = run_init_wizard(host="cursor", write_path=cfg_file)
    assert list(written_res["mcp_configs"].keys()) == ["cursor"]
    assert written_res["written_path"] == str(cfg_file.resolve())
    merged = json.loads(cfg_file.read_text(encoding="utf-8"))
    assert "existing-other-tool" in merged["mcpServers"]
    assert "rf-pilot-easyeda" in merged["mcpServers"]


def test_run_init_wizard_invalid_host_and_offline_lceda(monkeypatch: pytest.MonkeyPatch) -> None:
    with pytest.raises(ValueError, match="Unsupported host"):
        run_init_wizard(host="nonexistent_ide")

    monkeypatch.setattr("rf_pilot.agent.recovery_hints.detect_lceda_executable", lambda: None)
    info = run_init_wizard(host="claude")
    assert info["ok"] is True
    assert info["host"] == "claude_code"
    assert info["lceda_pro"]["installed"] is False
    assert info["lceda_pro"]["doctor_ok"] is False


# ---------------------------------------------------------------------------
# 3. Tests for `prepare_wild_board_archive` (synthetic + multi-PCB + real wild)
# ---------------------------------------------------------------------------


def test_prepare_wild_board_archive_synthetic_multi_pcb_and_deleted_docs(tmp_path: Path) -> None:
    epro2_file = _build_synthetic_v3_epro2(
        tmp_path / "raw" / "MultiBoard_Test.epro2",
        title="MultiBoard_Test",
        include_empty_high_ticket_scratch_pcb=True,
        include_deleted_sch_page=True,
    )
    res = prepare_wild_board_archive(epro2_file, tmp_path / "prepared")
    assert res["ok"] is True
    assert res["project_name"] == "MultiBoard_Test"
    assert res["copper_layers"] == [1, 15, 16, 2]
    assert res["layer_count"] == 4
    assert res["component_count"] == 1
    assert res["pad_count"] == 2
    assert res["line_count"] == 1
    assert res["via_count"] == 1
    assert res["net_count"] == 2
    # Deleted schematic page filtered out, leaving only active P1
    assert len(res["esch2_paths"]) == 1
    # Scratch empty PCB moved to pcb_variants so find_epcb2_files()[0] picks MainPCB.epcb2
    assert len(res["secondary_epcb2_paths"]) == 1
    primary_found = find_epcb2_files(res["local_project_path"])
    assert len(primary_found) == 1
    doc = parse_epcb2(primary_found[0])
    assert doc.copper_layer_ids() == [1, 15, 16, 2]
    assert len(doc.components) == 1


def test_prepare_wild_board_archive_eprj3_dir_and_missing_file(tmp_path: Path) -> None:
    case_dir = REPO_ROOT / "cases" / "esp32_2g4_4layer"
    res = prepare_wild_board_archive(case_dir, tmp_path / "from_eprj3")
    assert res["ok"] is True
    assert res["source_format"] == "eprj3_dir"
    assert res["layer_count"] == 4
    assert res["component_count"] >= 1
    assert Path(res["epcb2_path"]).is_file()

    missing = prepare_wild_board_archive(tmp_path / "no_such_board.epro2", tmp_path / "out_missing")
    assert missing["ok"] is False
    assert missing["error_code"] == "FILE_NOT_FOUND"


def test_prepare_wild_board_archive_real_staged_wild_boards() -> None:
    manifest_path = REPO_ROOT / "output" / "wild_boards_bench" / "staged_manifest.json"
    if not manifest_path.is_file():
        pytest.skip("Wild boards benchmark staging directory is not populated in this environment.")

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["local_backup_count"] >= 6
    assert manifest["github_open_source_count"] >= 5
    assert manifest["parse_epcb2_pass_count"] == manifest["total_boards"]

    by_id = {b["board_id"]: b for b in manifest["boards"]}
    # Verify representative 2-layer, 4-layer, and 6-layer real boards across local backups & GitHub
    assert by_id["local_AD9833"]["layer_count"] == 2
    assert by_id["local_AD9833"]["component_count"] > 20
    assert by_id["local_WIFI3"]["layer_count"] == 4
    assert by_id["local_watch_board"]["layer_count"] == 6
    assert by_id["gh_esp32s31"]["layer_count"] == 6
    assert by_id["gh_esp32s31"]["component_count"] > 200
    assert by_id["gh_fresnel_laser_evm"]["layer_count"] == 4
    assert by_id["gh_ra6e2"]["component_count"] == 35

    for check_id in ("local_AD9833", "local_WIFI3", "local_watch_board", "gh_esp32s31", "gh_ra6e2"):
        epcb2_file = Path(by_id[check_id]["epcb2_path"])
        assert epcb2_file.is_file()
        parsed = parse_epcb2(epcb2_file)
        assert len(parsed.copper_layer_ids()) == by_id[check_id]["layer_count"]


# ---------------------------------------------------------------------------
# 4. Tests for `list_workspace_projects` & `pull_workspace_project`
# ---------------------------------------------------------------------------


def test_workspace_pull_no_live_gui_session_open(monkeypatch: pytest.MonkeyPatch) -> None:
    class _HeadlessOnlyCli:
        def list_sessions(self) -> list[dict[str, Any]]:
            return [
                {"sessionId": "s-closed", "status": "closed", "headless": False, "origin": "user"},
                {"sessionId": "s-headless", "status": "alive", "headless": True, "origin": "cli"},
            ]

    monkeypatch.setattr(workspace_pull, "LcedaCli", _HeadlessOnlyCli)

    res_list = list_workspace_projects()
    assert res_list["ok"] is False
    assert res_list["status"] == "LIVE_EASYEDA_WINDOW_NOT_OPEN"
    assert res_list["error_code"] == "LIVE_EASYEDA_WINDOW_NOT_OPEN"
    assert res_list["projects"] == []

    res_pull = pull_workspace_project("SomeProject")
    assert res_pull["ok"] is False
    assert res_pull["error_code"] == "LIVE_EASYEDA_WINDOW_NOT_OPEN"


def test_pull_workspace_project_mocked_live_session_preserves_unsaved_active_tab(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    synth_zip = _build_synthetic_v3_epro2(tmp_path / "srv" / "WIFI_RF_Board.epro2", title="WIFI_RF_Board")
    archive_b64 = base64.b64encode(synth_zip.read_bytes()).decode("ascii")
    invoked_scripts: list[str] = []

    class _MockLiveGuiCli:
        def list_sessions(self) -> list[dict[str, Any]]:
            return [
                {
                    "sessionId": "gui-user-001",
                    "status": "alive",
                    "headless": False,
                    "origin": "user",
                    "title": "Unsaved_Active_Work | EasyEDA Pro",
                }
            ]

        def invoke(self, session_id: str, code: str, timeout: int = 45) -> dict[str, Any]:
            assert session_id == "gui-user-001"
            invoked_scripts.append(code)
            if "getAllTeamsInfo" in code:
                return {
                    "ok": True,
                    "value": {
                        "ok": True,
                        "currentProjectUuid": "proj-active-unsaved",
                        "currentProjectName": "Unsaved_Active_Work",
                        "projects": [
                            {
                                "uuid": "proj-active-unsaved",
                                "name": "unsaved-work",
                                "friendly_name": "Unsaved_Active_Work",
                                "team": "Personal",
                                "folder": "",
                                "is_active": True,
                            },
                            {
                                "uuid": "proj-wifi-rf-888",
                                "name": "wifi-rf-board",
                                "friendly_name": "WIFI_RF_Board",
                                "team": "RF_Team",
                                "folder": "2.4GHz_Modules",
                                "is_active": False,
                            },
                        ],
                    },
                }
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "isCurrentOpen": False,
                    "archiveName": "WIFI_RF_Board.epro2",
                    "archiveB64": archive_b64,
                    "livePcbSource": "",
                    "exportErr": "",
                },
            }

    monkeypatch.setattr(workspace_pull, "LcedaCli", _MockLiveGuiCli)

    # 1. list_only=True or empty query enumerates workspace projects
    listed = pull_workspace_project(list_only=True)
    assert listed["ok"] is True
    assert listed["project_count"] == 2
    assert listed["projects"][1]["friendly_name"] == "WIFI_RF_Board"
    assert listed["projects"][1]["folder"] == "2.4GHz_Modules"

    # 2. Substring pull exports non-active project WITHOUT calling openProject()
    pulled = pull_workspace_project("wifi_rf", output_dir=tmp_path / "pulled_out")
    assert pulled["ok"] is True
    assert pulled["project_name"] == "WIFI_RF_Board"
    assert pulled["copper_layers"] == [1, 15, 16, 2]
    assert pulled["component_count"] == 1
    assert Path(pulled["local_project_path"]).is_dir()
    assert Path(pulled["epcb2_path"]).is_file()
    assert len(pulled["esch2_paths"]) == 1
    for js_code in invoked_scripts:
        assert "openProject(" not in js_code, "Must NEVER call openProject() on user's live GUI window!"

    # 3. Non-matching project query returns structured error with available projects
    not_found = pull_workspace_project("NoSuchBoard_XYZ", output_dir=tmp_path / "pulled_out")
    assert not_found["ok"] is False
    assert not_found["error_code"] == "FILE_NOT_FOUND"
    assert len(not_found["available_projects"]) == 2


def test_prepare_wild_board_archive_blocks_zip_slip_and_runs_headless_converter(tmp_path: Path) -> None:
    # 1. Malicious "../" entries inside ZIP are sanitized inside output_dir and never escape
    slip_zip = _build_synthetic_v3_epro2(tmp_path / "raw" / "SlipCheck.epro2", title="SlipCheck")
    with zipfile.ZipFile(slip_zip, "a") as zf:
        zf.writestr("../../escaped_outside.txt", "should_stay_contained")
    res = prepare_wild_board_archive(slip_zip, tmp_path / "sub" / "contained_out")
    assert res["ok"] is True
    assert not (tmp_path / "escaped_outside.txt").exists()

    # 2. If lceda-pro is installed on this host, verify live headless importProjectByProjectFile converter
    from rf_pilot.eda.lceda_cli import detect_lceda_executable

    if detect_lceda_executable() is not None:
        adc_backup = REPO_ROOT / "output" / "wild_boards_bench" / "raw" / "local_backups"
        zips = sorted(adc_backup.glob("ADC_*.zip")) if adc_backup.is_dir() else []
        target_archive = zips[0] if zips else slip_zip
        conv = prepare_wild_board_archive(
            target_archive,
            tmp_path / "headless_converted",
            prefer_headless_lceda=True,
        )
        assert conv["ok"] is True
        assert conv["conversion_method"] == "headless_lceda_import"
        assert Path(conv["epcb2_path"]).is_file()
        parsed_conv = parse_epcb2(conv["epcb2_path"])
        assert len(parsed_conv.components) >= 1

