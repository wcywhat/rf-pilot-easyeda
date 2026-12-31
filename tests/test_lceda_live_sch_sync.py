"""Unit and guarded live integration tests for Milestone M2 live EasyEDA schematic/pour/sync APIs and expanded JLCPCB catalog."""

from __future__ import annotations

import base64
import io
import json
import re
import shutil
import subprocess
import zipfile
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.eda.lceda_cli import (
    _OFFLINE_VERIFIED_JLCPCB_CATALOG,
    ActiveProjectSnapshotResult,
    LcedaCli,
    _build_live_pcb_pour_sync_js,
    _build_live_schematic_ops_js,
    _normalize_pcb_pour_sync_payload,
    _normalize_sch_ops_payload,
    detect_lceda_executable,
    mil_to_sch_units,
    sch_units_to_mil,
    search_lcsc_components,
)


def _make_fake_epru_b64(epru_text: str) -> str:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("project.epru", epru_text)
    return base64.b64encode(buf.getvalue()).decode("ascii")


def _make_mock_cli(monkeypatch, tmp_path: Path, invoke_handler):
    fake_exe = tmp_path / "lceda-pro.exe"
    fake_exe.write_text("stub", encoding="utf-8")
    cli = LcedaCli(executable=fake_exe)

    monkeypatch.setattr(
        cli,
        "list_sessions",
        lambda: [
            {
                "sessionId": "mock-sid-1",
                "status": "alive",
                "headless": True,
                "origin": "cli",
                "title": "MockProject | 嘉立创EDA(专业版)",
            }
        ],
    )
    monkeypatch.setattr(cli, "invoke", invoke_handler)
    return cli


# ---------------------------------------------------------------------------
# 1. Unit invariant & payload normalization tests
# ---------------------------------------------------------------------------


def test_mil_to_sch_units_invariant():
    assert mil_to_sch_units(1000.0) == 100.0
    assert mil_to_sch_units(125.5) == 12.55
    assert mil_to_sch_units(-350.0) == -35.0
    assert sch_units_to_mil(100.0) == 1000.0
    assert sch_units_to_mil(12.55) == 125.5


def test_normalize_sch_ops_payload_enforces_mil_conversion_and_settle_floor():
    payload = _normalize_sch_ops_payload(
        {
            "add_components": [
                {
                    "lcsc_id": "C1525",
                    "designator": "C99",
                    "x_mil": 2500.0,
                    "y_mil": 1800.0,
                    "connect_pins": [{"pin": "1", "net": "VCC_3V3", "stub_len_mil": 200.0}],
                }
            ],
            "add_net_flags": [{"identification": "Power", "net": "VCC_3V3", "x_mil": 3000.0, "y_mil": 1800.0}],
            "add_wires": [{"points_mil": [(1000.0, 2000.0), (1400.0, 2000.0)], "net": "SIG_A"}],
            "modify_wires": [{"id": "w1", "points_mil": [(1000.0, 2000.0), (1600.0, 2000.0)], "net": "SIG_B"}],
            "delete_wires": ["w2"],
        },
        run_erc=True,
        import_to_pcb=True,
        settle_ms=100,  # below 500ms floor -> must clamp to >= 500ms
    )
    assert payload["addComponents"][0]["x"] == 250.0
    assert payload["addComponents"][0]["y"] == 180.0
    assert payload["addComponents"][0]["connect_pins"][0]["stub_len_sch"] == 20.0
    assert payload["addNetFlags"][0]["x"] == 300.0
    assert payload["addNetFlags"][0]["y"] == 180.0
    assert payload["addWires"][0]["line"] == [100.0, 200.0, 140.0, 200.0]
    assert payload["modifyWires"][0]["line"] == [100.0, 200.0, 160.0, 200.0]
    assert payload["deleteWires"] == [{"id": "w2"}]
    assert payload["settleMs"] >= 500


# ---------------------------------------------------------------------------
# 2. JS generation contract tests (Schematic & PCB Pour/Sync)
# ---------------------------------------------------------------------------


def test_generated_schematic_js_contains_required_api_contracts():
    payload = _normalize_sch_ops_payload(
        {
            "update_component_attrs": [{"designator": "C1", "value": "10uF", "voltage_rating": "25V"}],
            "add_components": [{"lcsc_id": "C1525", "designator": "C99", "x": 200, "y": 200}],
            "add_wires": [{"line": [100, 100, 200, 100], "net": "SIG_A"}],
            "modify_wires": [{"id": "w1", "net": "SIG_B"}],
            "delete_wires": ["w2"],
            "add_net_flags": [{"identification": "Ground", "net": "GND", "x": 200, "y": 150}],
            "remap_component_pins": [{"designator": "U1", "from_pin": "1", "to_pin": "2", "signal_net": "UART2_TX"}],
        },
        run_erc=True,
        import_to_pcb=True,
        settle_ms=600,
    )
    js = _build_live_schematic_ops_js(payload)

    # Library lookup normalization
    assert "eda.lib_LibrariesList.getSystemLibraryUuid()" in js
    assert "eda.lib_Device.searchByProperties({ supplierId: lcscId }" in js
    assert "eda.lib_Device.getByLcscIds" in js
    assert "libraryType: 'device'" in js
    assert "libraryUuid: found.libraryUuid || sysLibUuid" in js
    assert "eda.sch_PrimitiveComponent.create(" in js

    # Schematic primitives
    assert "eda.sch_PrimitiveComponent.modify(" in js
    assert "eda.sch_PrimitiveComponent.createNetFlag(" in js
    assert "eda.sch_PrimitiveWire.create(" in js
    assert "eda.sch_PrimitiveWire.modify(" in js
    assert "eda.sch_PrimitiveWire.delete(" in js
    assert "eda.sch_PrimitiveComponent.getAllPinsByPrimitiveId(" in js

    # Save + settle (>= 500ms) + readback before ERC / importChanges
    save_idx = js.index("eda.sch_Document.save()")
    readback_idx = js.index("eda.sys_FileManager.getDocumentSource()")
    erc_idx = js.index("eda.sch_Drc.check(")
    import_idx = js.index("eda.pcb_Document.importChanges(")
    assert save_idx < readback_idx < erc_idx < import_idx
    assert "Math.max(500," in js

    # Safe dmt_Board link check + importChanges(schUuid, true) catch fallback + collision-free placement
    assert "eda.dmt_Board.getAllBoardsInfo()" in js
    assert "eda.pcb_Document.importChanges(schUuid, true)" in js
    assert "eda.pcb_Document.importChanges(schUuid)" in js
    assert "eda.pcb_PrimitiveComponent.modify(pid, { x: spot.x, y: spot.y })" in js

    # Abort-without-save guard before save()
    abort_idx = js.index("abortedWithoutSave: true")
    assert abort_idx < save_idx

    # Non-empty schematic idle pin assignment uses !anyTouched (never wires.length === 0)
    assert "else if (rm.new_net && !anyTouched)" in js
    assert "wires.length === 0" not in js


def test_generated_pcb_pour_and_sync_js_uses_createPolygon_and_readback():
    payload = _normalize_pcb_pour_sync_payload(
        {
            "import_changes_from_sch": True,
            "pour_updates": [{"id": "pour1", "coords_mil": [(100, 100), (900, 100), (900, 800), (100, 800)], "net": "GND"}],
            "create_pours": [{"net": "3V3", "layer": 1, "rect_mil": [200, 200, 400, 300]}],
            "pad_net_updates": [{"designator": "U1", "pad_number": "10", "net": "GPIO_NEW"}],
        },
        rebuild_copper=True,
        run_drc=True,
        save_after=True,
    )
    assert payload["pourUpdates"][0]["polyArr"] == [100.0, 100.0, "L", 900.0, 100.0, 900.0, 800.0, 100.0, 800.0, 100.0, 100.0]
    assert payload["createPours"][0]["polyArr"] == ["R", 200.0, 200.0, 400.0, 300.0, 0, 0]

    js = _build_live_pcb_pour_sync_js(payload)
    assert "eda.pcb_MathPolygon.createPolygon(" in js
    assert "createComplexPolygon" not in js
    assert "eda.pcb_PrimitivePour.modify(" in js
    assert "eda.pcb_PrimitivePour.create(" in js
    assert "eda.pcb_PrimitivePour.get(" in js
    assert "eda.pcb_PrimitivePour.rebuildAllCopperRegions()" in js
    assert "eda.pcb_PrimitivePad.modify(" in js
    assert "eda.pcb_Document.importChanges(schUuid, true)" in js
    assert "eda.pcb_Document.save()" in js
    assert "eda.pcb_Drc.check(" in js


# ---------------------------------------------------------------------------
# 3. Mocked end-to-end tests for snapshot, schematic ops, pour/sync, abort-without-save
# ---------------------------------------------------------------------------


def test_export_active_project_snapshot_captures_pcb_and_sch_pages(monkeypatch, tmp_path: Path):
    epru_b64 = _make_fake_epru_b64(
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym1"}|\n'
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb1"}|\n'
        '{"type":"LINE","ticket":1,"id":"old_l"}||{"netName":"GND","layerId":1,"startX":0,"startY":0,"endX":10,"endY":0,"width":10}|\n'
    )

    def fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        return {
            "ok": True,
            "value": {
                "ok": True,
                "projectInfo": {"friendlyName": "DemoBoard"},
                "boards": [{"name": "Board1", "schematicUuid": "sch_ent_1", "pcbUuid": "pcb_uuid_1"}],
                "pcbInfo": {"name": "PCB1", "uuid": "pcb_uuid_1"},
                "livePcbSource": '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_uuid_1"}|\n',
                "projectArchiveName": "DemoBoard.eprj3",
                "projectArchiveB64": epru_b64,
                "fallbackPads": [],
                "schPages": [
                    {
                        "uuid": "sch_pg_1",
                        "name": "Power",
                        "schematicUuid": "sch_ent_1",
                        "source": '{"type":"DOCHEAD"}||{"docType":"SCH_PAGE","uuid":"sch_pg_1"}|\n',
                        "componentCount": 5,
                        "wireCount": 8,
                    },
                    {
                        "uuid": "sch_pg_2",
                        "name": "MCU",
                        "schematicUuid": "sch_ent_1",
                        "source": '{"type":"DOCHEAD"}||{"docType":"SCH_PAGE","uuid":"sch_pg_2"}|\n',
                        "componentCount": 12,
                        "wireCount": 24,
                    },
                ],
                "drcRan": True,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    cli = _make_mock_cli(monkeypatch, tmp_path, fake_invoke)
    snap = cli.export_active_project_snapshot(tmp_path / "snap_out", session_id="mock-sid-1")
    assert isinstance(snap, ActiveProjectSnapshotResult)
    assert snap.session_id == "mock-sid-1"
    assert snap.pcb_uuid == "pcb_uuid_1"
    assert snap.has_embedded_libraries is True
    assert Path(snap.snapshot_path).is_file()
    assert snap.snapshot_path.endswith(".epru")
    assert len(snap.schematic_pages) == 2
    assert Path(snap.schematic_pages[0]["source_path"]).is_file()
    assert Path(snap.schematic_pages[1]["source_path"]).is_file()
    assert snap.boards[0]["schematicUuid"] == "sch_ent_1"
    assert snap.to_dict()["native_drc"]["passed"] is True


def test_apply_live_schematic_operations_aborts_without_save_on_partial_failure(monkeypatch, tmp_path: Path):
    invoked_calls: list[str] = []
    epru_b64 = _make_fake_epru_b64('{"type":"DOCHEAD"}||{"docType":"SCH_PAGE","uuid":"sch_pg_1"}|\n')

    def fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        invoked_calls.append(code)
        if len(invoked_calls) == 1:
            # Backup snapshot call
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "projectInfo": {"friendlyName": "DemoBoard"},
                    "boards": [],
                    "pcbInfo": {"name": "PCB1", "uuid": "pcb_uuid_1"},
                    "livePcbSource": '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_uuid_1"}|\n',
                    "projectArchiveB64": epru_b64,
                    "schPages": [{"uuid": "sch_pg_1", "name": "P1", "source": "sch_src", "componentCount": 1, "wireCount": 1}],
                    "drcRan": False,
                    "drcOk": False,
                    "drcDetail": [],
                },
            }
        # Partial failure returned from JS (abortedWithoutSave=True, saved=False)
        return {
            "ok": True,
            "value": {
                "ok": False,
                "abortedWithoutSave": True,
                "saved": False,
                "readbackVerified": False,
                "errors": ["add_components: LCSC device not found (C99999999)"],
                "counts": {"updated_components": 1, "added_components": 0},
            },
        }

    cli = _make_mock_cli(monkeypatch, tmp_path, fake_invoke)
    res = cli.apply_live_schematic_operations(
        {
            "update_component_attrs": [{"designator": "C1", "value": "10uF"}],
            "add_components": [{"lcsc_id": "C99999999", "designator": "C99", "x_mil": 1000, "y_mil": 1000}],
        },
        session_id="mock-sid-1",
        backup_dir=tmp_path / "backups",
    )
    assert res["ok"] is False
    assert res["aborted_without_save"] is True
    assert res["saved"] is False
    assert Path(res["backup_snapshot_path"]).is_file()
    assert "Ctrl+Z" in res["undo_hint"]
    assert len(res["errors"]) == 1


def test_apply_live_pcb_pour_and_sync_operations_aborts_without_save_on_failure(monkeypatch, tmp_path: Path):
    epru_b64 = _make_fake_epru_b64('{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb1"}|\n')
    call_idx = 0

    def fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        nonlocal call_idx
        call_idx += 1
        if call_idx == 1:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "projectInfo": {"friendlyName": "DemoBoard"},
                    "boards": [],
                    "pcbInfo": {"name": "PCB1", "uuid": "pcb_uuid_1"},
                    "livePcbSource": '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_uuid_1"}|\n',
                    "projectArchiveB64": epru_b64,
                    "schPages": [],
                    "drcRan": False,
                    "drcOk": False,
                    "drcDetail": [],
                },
            }
        return {
            "ok": True,
            "value": {
                "ok": False,
                "abortedWithoutSave": True,
                "saved": False,
                "errors": ["pour_updates: modify/get readback failed for missing_pour"],
                "counts": {"updated_pours": 0},
            },
        }

    cli = _make_mock_cli(monkeypatch, tmp_path, fake_invoke)
    res = cli.apply_live_pcb_pour_and_sync_operations(
        {"pour_updates": [{"id": "missing_pour", "coords_mil": [(0, 0), (100, 0), (100, 100), (0, 100)]}]},
        session_id="mock-sid-1",
        backup_dir=tmp_path / "pcb_backups",
    )
    assert res["ok"] is False
    assert res["aborted_without_save"] is True
    assert res["saved"] is False
    assert Path(res["backup_snapshot_path"]).is_file()
    assert "Ctrl+Z" in res["undo_hint"]


def test_remap_component_pins_non_empty_sheet_new_signal_net_and_canvas_window_title(monkeypatch, tmp_path: Path):
    # 1. Verify apply_live_canvas_operations populates window_title from list_sessions()["title"]
    epru_b64 = _make_fake_epru_b64('{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb1"}|\n')
    call_idx = 0

    def fake_invoke(sid: str, code: str, timeout: int = 45) -> dict[str, Any]:
        nonlocal call_idx
        call_idx += 1
        if call_idx == 1:
            return {
                "ok": True,
                "value": {
                    "ok": True,
                    "projectInfo": {"friendlyName": "DemoBoard"},
                    "pcbInfo": {"name": "PCB1", "uuid": "pcb_uuid_1"},
                    "livePcbSource": '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_uuid_1"}|\n',
                    "projectArchiveB64": epru_b64,
                    "drcRan": True,
                    "drcOk": True,
                    "drcDetail": [],
                },
            }
        return {
            "ok": True,
            "value": {
                "ok": True,
                "pcbName": "PCB1",
                "modifiedLines": 1,
                "deletedLines": 0,
                "createdLines": 0,
                "createdVias": 0,
                "createdRegions": 0,
                "repourOk": True,
                "drcOk": True,
                "drcDetail": [],
            },
        }

    cli = _make_mock_cli(monkeypatch, tmp_path, fake_invoke)
    assert cli._pick_alive_session("mock-sid-1") is not None
    canvas_res = cli.apply_live_canvas_operations(
        {"line_width_updates": [{"id": "l1", "width_mil": 12.0}]},
        session_id="mock-sid-1",
        backup_dir=tmp_path / "canvas_backups",
    )
    assert canvas_res["window_title"] == "MockProject | 嘉立创EDA(专业版)"

    # 2. Execute generated schematic JS in Node on a NON-EMPTY sheet (wires.length > 0)
    node_bin = shutil.which("node")
    if not node_bin:
        pytest.skip("Node.js not available to execute generated JS harness")

    payload = _normalize_sch_ops_payload(
        {
            "remap_component_pins": [
                # Idle pin via pin_number + new_net on a sheet that already has unrelated wires
                {"designator": "U1", "pin_number": "12", "new_net": "UART2_TX"},
                # Idle pin via to_pin + new_net (no from_pin) on non-empty sheet
                {"designator": "U1", "to_pin": "13", "new_net": "UART2_RX"},
                # Already-wired pin -> should modify existing wire, NOT create duplicate stub
                {"designator": "U1", "pin_number": "14", "new_net": "SPI_CS"},
            ]
        },
        run_erc=False,
        import_to_pcb=False,
        settle_ms=500,
    )
    gen_js = _build_live_schematic_ops_js(payload)
    harness = f"""
    const createdWires = [];
    const modifiedWires = [];
    const existingWires = [
      {{
        getState_PrimitiveId: () => 'w_unrelated',
        getState_Net: () => 'VCC_3V3',
        getState_Line: () => [[10, 10, 50, 10]]
      }},
      {{
        getState_PrimitiveId: () => 'w_pin14',
        getState_Net: () => 'OLD_NET',
        getState_Line: () => [[500, 300, 520, 300]]
      }}
    ];
    const eda = {{
      dmt_Schematic: {{
        getAllSchematicPagesInfo: async () => [{{ uuid: 'pg1', name: 'P1' }}]
      }},
      dmt_SelectControl: {{ getCurrentDocumentInfo: async () => ({{ uuid: 'pg1' }}) }},
      dmt_EditorControl: {{ openDocument: async () => 'tab1' }},
      sch_PrimitiveComponent: {{
        getAll: async () => [{{
          getState_PrimitiveId: () => 'u1_id',
          getState_Designator: () => 'U1'
        }}],
        getAllPinsByPrimitiveId: async () => [
          {{ pinNumber: '12', pinName: 'IO12', x: 500, y: 100 }},
          {{ pinNumber: '13', pinName: 'IO13', x: 500, y: 200 }},
          {{ pinNumber: '14', pinName: 'IO14', x: 500, y: 300 }}
        ]
      }},
      sch_PrimitiveWire: {{
        getAll: async () => existingWires,
        create: async (line, net) => {{
          const wid = 'w_new_' + (createdWires.length + 1);
          createdWires.push({{ id: wid, line, net }});
          return {{ getState_PrimitiveId: () => wid }};
        }},
        modify: async (id, patch) => {{
          modifiedWires.push({{ id, patch }});
          return {{ getState_PrimitiveId: () => id }};
        }},
        delete: async () => true
      }},
      sch_Document: {{ save: async () => true }},
      sys_FileManager: {{ getDocumentSource: async () => 'SCH_SOURCE_OK' }}
    }};
    (async () => {{
      const fn = new Function('eda', 'return (async () => {{' + {json.dumps(gen_js)} + '}})();');
      const result = await fn(eda);
      console.log(JSON.stringify({{ result, createdWires, modifiedWires }}));
    }})();
    """
    proc = subprocess.run([node_bin, "-e", harness], capture_output=True, text=True, check=True, timeout=15)
    out = json.loads(proc.stdout.strip())
    assert out["result"]["ok"] is True
    assert out["result"]["counts"]["remapped_pins"] == 3
    assert len(out["createdWires"]) == 2
    assert out["createdWires"][0]["net"] == "UART2_TX"
    assert out["createdWires"][0]["line"] == [500, 100, 520, 100]
    assert out["createdWires"][1]["net"] == "UART2_RX"
    assert out["createdWires"][1]["line"] == [500, 200, 520, 200]
    assert out["modifiedWires"] == [{"id": "w_pin14", "patch": {"net": "SPI_CS"}}]


# ---------------------------------------------------------------------------
# 4. Expanded _OFFLINE_VERIFIED_JLCPCB_CATALOG tests (>= 35 Basic Parts)
# ---------------------------------------------------------------------------


def test_expanded_offline_jlcpcb_basic_catalog_coverage(monkeypatch):
    basic_parts = [p for p in _OFFLINE_VERIFIED_JLCPCB_CATALOG if p.get("is_basic_part") is True]
    assert len(basic_parts) >= 35

    for item in basic_parts:
        assert re.match(r"^C\d+$", item["lcsc_id"]), f"Invalid LCSC ID: {item}"
        assert item["mpn"]
        assert item["package"] in ("0402", "0603", "0805", "1206", "SOT-23", "SMA", "SOD-123", "SOD-323")
        assert item["value"]
        assert item["part_class"] == "Basic Part"
        assert item["jlcpcb_part_class"] == "Basic Part"
        assert isinstance(item["stock"], int) and item["stock"] > 0
        assert isinstance(item["price_usd"], float) and item["price_usd"] > 0

    # Force offline fallback in search_lcsc_components
    monkeypatch.setattr("rf_pilot.eda.lceda_cli.LcedaCli", lambda *a, **kw: (_ for _ in ()).throw(RuntimeError("offline")))

    # Standard resistors (0402 / 0603)
    for r_val in ("0R", "10R", "22R", "33R", "100R", "220R", "330R", "470R", "1k", "2.2k", "4.7k", "5.1k", "10k", "22k", "47k", "100k", "1M"):
        res_0402 = search_lcsc_components(value=r_val, package="0402", prefer_basic=True)
        assert res_0402["candidates"], f"Missing 0402 {r_val} in catalog"
        assert res_0402["candidates"][0]["is_basic_part"] is True

        res_0603 = search_lcsc_components(value=r_val, package="0603", prefer_basic=True)
        assert res_0603["candidates"], f"Missing 0603 {r_val} in catalog"
        assert res_0603["candidates"][0]["is_basic_part"] is True

    # 0R search must ONLY match 0Ω, never capacitors whose package contains "0"
    res_zero = search_lcsc_components(value="0Ω", package="0603")
    assert all(c["value"] == "0Ω" for c in res_zero["candidates"])

    # Standard capacitors
    for c_val, pkg, min_v in (
        ("10pF", "0402", 50.0),
        ("22pF", "0402", 50.0),
        ("100nF", "0402", 16.0),
        ("100nF", "0603", 50.0),
        ("1uF", "0402", 25.0),
        ("1uF", "0603", 50.0),
        ("4.7uF", "0603", 16.0),
        ("10uF", "0603", 10.0),
        ("10uF", "0603", 25.0),
        ("10uF", "0805", 25.0),
        ("22uF", "0805", 25.0),
    ):
        c_res = search_lcsc_components(value=c_val, package=pkg, min_voltage_v=min_v, prefer_basic=True)
        assert c_res["candidates"], f"Missing {pkg} {c_val} >= {min_v}V in catalog"
        assert c_res["candidates"][0]["is_basic_part"] is True


# ---------------------------------------------------------------------------
# 5. Guarded live lceda-pro integration test (isolated temp copy, never Lab1!)
# ---------------------------------------------------------------------------


@pytest.mark.skipif(
    detect_lceda_executable() is None,
    reason="EasyEDA Pro v4.1.70+ (lceda-pro) not installed on this machine",
)
def test_live_isolated_project_snapshot_schematic_ops_and_pcb_pour_sync(tmp_path: Path):
    official_proj = Path(__file__).resolve().parents[1] / "output" / "official_eprj3_full"
    eprj3_src = official_proj / "eprj3-example.eprj3"
    if not eprj3_src.is_file():
        pytest.skip("Official multi-sheet .eprj3 project not cached locally")

    iso_proj = tmp_path / "isolated_live_m2"
    shutil.copytree(official_proj, iso_proj)
    iso_eprj3 = iso_proj / "eprj3-example.eprj3"

    cli = LcedaCli()
    sid = cli.open_project(iso_eprj3, headless=True)
    try:
        # 1. Read-only project snapshot (captures both PCB + all schematic pages)
        snap = cli.export_active_project_snapshot(tmp_path / "snap", session_id=sid)
        assert snap.session_id == sid
        assert snap.pcb_uuid
        assert len(snap.schematic_pages) >= 3
        assert Path(snap.snapshot_path).is_file()
        assert all(Path(pg["source_path"]).is_file() for pg in snap.schematic_pages if pg.get("source_path"))

        # 2. Live schematic operations: update C1, add component (libraryUuid norm) + wire & net flag (mil -> 0.01 inch), save/readback, ERC, importChanges
        sch_res = cli.apply_live_schematic_operations(
            {
                "update_component_attrs": [
                    {
                        "designator": "C1",
                        "lcsc_id": "C96446",
                        "value": "10uF",
                        "voltage_rating": "25V",
                        "jlcpcb_part_class": "Basic Part",
                    }
                ],
                "add_components": [
                    {
                        "lcsc_id": "C1525",
                        "designator": "C901",
                        "value": "100nF",
                        "voltage_rating": "16V",
                        "x_mil": 2500.0,
                        "y_mil": 2500.0,
                    }
                ],
                "add_wires": [{"points_mil": [(2000.0, 2000.0), (2400.0, 2000.0)], "net": "M2_TEST_NET"}],
                "add_net_flags": [{"identification": "Power", "net": "M2_TEST_NET", "x_mil": 2400.0, "y_mil": 2000.0}],
            },
            session_id=sid,
            backup_dir=tmp_path / "sch_backups",
            run_erc=True,
            import_to_pcb=True,
        )
        assert sch_res["ok"] is True
        assert sch_res["saved"] is True
        assert sch_res["readback_verified"] is True
        assert sch_res["applied_counts"]["updated_components"] == 1
        assert sch_res["applied_counts"]["added_components"] == 1
        assert sch_res["applied_counts"]["added_wires"] == 1
        assert sch_res["applied_counts"]["added_net_flags"] == 1
        assert sch_res["native_erc"]["ran"] is True
        assert sch_res["imported_to_pcb"] is True
        assert len(sch_res["imported_pcb_component_ids"]) >= 1
        assert Path(sch_res["backup_snapshot_path"]).is_file()

        # 3. Partial failure on live schematic -> aborts WITHOUT save() and returns backup + undo hint
        abort_res = cli.apply_live_schematic_operations(
            {
                "update_component_attrs": [
                    {"designator": "NONEXISTENT_COMP_XYZ999", "value": "1kΩ"},
                ]
            },
            session_id=sid,
            backup_dir=tmp_path / "sch_abort_backups",
            run_erc=False,
        )
        assert abort_res["ok"] is False
        assert abort_res["aborted_without_save"] is True
        assert abort_res["saved"] is False
        assert Path(abort_res["backup_snapshot_path"]).is_file()
        assert "Ctrl+Z" in abort_res["undo_hint"]

        # 4. Live PCB pour creation (IPCB_Polygon via createPolygon), get() readback, rebuildAllCopperRegions, save & DRC
        pour_res = cli.apply_live_pcb_pour_and_sync_operations(
            {
                "create_pours": [
                    {
                        "net": "GND",
                        "layer": 2,
                        "coords_mil": [(100.0, 100.0), (1350.0, 100.0), (1350.0, 840.0), (100.0, 840.0)],
                        "fill_method": "solid",
                        "pour_name": "M2_LIVE_GND_POUR",
                        "pour_priority": 5,
                        "line_width": 10.0,
                    }
                ]
            },
            session_id=sid,
            backup_dir=tmp_path / "pcb_backups",
            rebuild_copper=True,
            run_drc=True,
            save_after=True,
        )
        assert pour_res["ok"] is True
        assert pour_res["saved"] is True
        assert pour_res["applied_counts"]["created_pours"] == 1
        assert len(pour_res["pour_readbacks"]) == 1
        assert pour_res["pour_readbacks"][0]["net"] == "GND"
        assert pour_res["repour_executed"] is True
        assert pour_res["native_drc"]["ran"] is True
        assert Path(pour_res["backup_snapshot_path"]).is_file()

        # 5. Live PCB pour update (IPCB_Polygon via createPolygon -> modify -> get() readback)
        created_pour_id = pour_res["pour_readbacks"][0]["id"]
        pour_upd_res = cli.apply_live_pcb_pour_and_sync_operations(
            {
                "pour_updates": [
                    {
                        "id": created_pour_id,
                        "coords_mil": [(120.0, 120.0), (1330.0, 120.0), (1330.0, 820.0), (120.0, 820.0)],
                        "net": "GND",
                        "pour_name": "M2_LIVE_GND_POUR_UPDATED",
                    }
                ]
            },
            session_id=sid,
            backup_dir=tmp_path / "pcb_upd_backups",
            rebuild_copper=True,
            run_drc=True,
            save_after=True,
        )
        assert pour_upd_res["ok"] is True
        assert pour_upd_res["saved"] is True
        assert pour_upd_res["applied_counts"]["updated_pours"] == 1
        assert pour_upd_res["pour_readbacks"][0]["pourName"] == "M2_LIVE_GND_POUR_UPDATED"
    finally:
        cli.close_session(sid, destroy=True)


def test_live_snapshot_and_import_changes_readiness_guards() -> None:
    """Verify cold-load PCB readiness polling, per-component netlist sync, and reordered-key byte prefilter."""
    import inspect
    from rf_pilot.eda.lceda_drc import _LcedaDrcMixin
    from rf_pilot.eda.lceda_lcsc import _LcedaLcscMixin
    from rf_pilot.eda.lceda_live_canvas import _LcedaLiveCanvasMixin
    from rf_pilot.engine.sch_block_layout import generate_framed_schematic_builder_js
    from rf_pilot.engine.sch_semantic_graph import _filter_sch_bytes_to_lines

    snap_src = inspect.getsource(_LcedaLiveCanvasMixin.export_active_project_snapshot)
    assert "_expectsPcb" in snap_src
    assert "Array.isArray(_bds)" in snap_src
    assert "_try < 30" in snap_src

    js = generate_framed_schematic_builder_js(
        {"specs": [{"des": "H3", "nets": {"1": "5V", "2": "3V3"}}], "blocks": [], "motifs": []},
        "page-1",
    )
    assert "inspectPcbNetReadiness" in js
    assert "expectedNamedByDes" in js
    assert "Promise.all(checks)" in js
    assert "Math.min(totalDeclaredPins" in js
    assert "namedHere < reqHere" in js

    assert inspect.signature(_LcedaDrcMixin.run_native_erc).parameters["load_retries"].default >= 20
    assert inspect.signature(_LcedaDrcMixin.run_native_drc).parameters["load_retries"].default >= 20
    erc_src = inspect.getsource(_LcedaDrcMixin.run_native_erc)
    assert "expectsSch" in erc_src
    lcsc_src = inspect.getsource(_LcedaLcscMixin.fetch_lcsc_device_and_datasheet)
    assert "_sTry < 4" in lcsc_src and "_qTry < 3" in lcsc_src and "Promise.race" in lcsc_src

    # Behavioral guard: reordered JSON outer header > 160 bytes before `||` must NOT be dropped, while BLOB is skipped
    long_id = "x" * 200
    raw = (
        f'{{"id":"{long_id}","ticket":1,"type":"COMPONENT"}}||{{"x":10,"y":20}}|\n'
        f'{{"id":"b1","ticket":2,"type":"BLOB"}}||{{"data":"{long_id}"}}|\n'
    ).encode("utf-8")
    kept = _filter_sch_bytes_to_lines(raw)
    assert len(kept) == 1 and '"type":"COMPONENT"' in kept[0]
