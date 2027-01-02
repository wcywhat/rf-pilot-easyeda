"""Static AST & architectural health guards preventing regressions in Wave-3+ refactoring.

Guards enforced automatically in CI / offline pytest:
1. Zero silent broad `except:` / `except Exception: pass|continue` across `src/rf_pilot/`
   (explicit `# cleanup:` resource teardown with narrowed exception types only).
2. Anti-bloat line-count ceilings on the 4 refactored facades, their extracted submodules,
   and a repository-wide upper bound so 3,000+ line monoliths cannot creep back.
3. Zero Python `SyntaxWarning` (e.g. invalid escape sequences) across `src/rf_pilot/`.
4. Backward-compatible facade re-export & `monkeypatch` interception invariants for
   `lceda_cli.py`, `parser.py`, `layout_router.py`, and `cross_pkg_upgrade.py`.
"""

from __future__ import annotations

import ast
import warnings
from pathlib import Path

import pytest


SRC_ROOT = Path(__file__).resolve().parents[1] / "src" / "rf_pilot"

_CLEANUP_TOKENS = ("rmtree", "unlink", "close", "cleanup", "remove", "close_session")

_REFACTORED_FACADES = (
    "eprj3/parser.py",
    "eda/lceda_cli.py",
    "engine/layout_router.py",
    "engine/cross_pkg_upgrade.py",
)

_REFACTORED_SUBMODULES = (
    "eprj3/pcb_reader.py",
    "eprj3/pcb_patcher.py",
    "eprj3/pcb_patcher_footprints.py",
    "eda/lceda_bridge.py",
    "eda/lceda_drc.py",
    "eda/lceda_lcsc.py",
    "eda/lceda_live_canvas.py",
    "eda/lceda_live_sch.py",
    "eda/lceda_live_sch_js.py",
    "engine/router_astar.py",
    "engine/router_diff_tune.py",
    "engine/router_silkscreen.py",
    "engine/router_orchestrator.py",
    "engine/upgrade_sch_builder.py",
    "engine/upgrade_pcb_helpers.py",
    "engine/upgrade_pcb_layout.py",
    "engine/upgrade_orchestrator.py",
    "engine/reshape_planner.py",
    "engine/reshape_executor.py",
)

_WAVE4_MODULAR_ENGINES = (
    "engine/pitfall_memory.py",
    "engine/analog_dfm_audit.py",
    "engine/lab_diagnostics.py",
    "engine/circuit_sim.py",
    "engine/outline_geom.py",
    "engine/dfm_thermal_fixer.py",
    "engine/lcsc_pricing.py",
    "engine/mutation_guard.py",
    "engine/review_packet.py",
    "engine/package_pinout_geom.py",
    "engine/cad_dfm_rules.py",
    "compact_tools.py",
    "agent/tool_router.py",
)

# v4.5: every new rule / executor / algorithm lives in its own short module (<= 900 lines)
_V45_SHORT_MODULES = (
    "engine/power_isolation_audit.py",
    "engine/pin_rewire_surgery.py",
    "engine/neg_rail_protection.py",
    "engine/mounting_hole_fixer.py",
    "engine/reshape_recommendations.py",
    "engine/cam_gerber_parser.py",
    "engine/cam_gerber_audit.py",
    "engine/router_arc_geom.py",
    "engine/router_arc_tune.py",
    "engine/layout_quality_geom.py",
    "engine/layout_quality_rules.py",
    "engine/channel_budget.py",
    "engine/channel_fanout_gate.py",
    "engine/declarative_sketch.py",
    "engine/live_tx_guard.py",
    "engine/sch_fanout_symbols.py",
    "engine/sch_fanout_builder.py",
)


# v4.6: every new capability track lives in its own short module (<= 750 lines)
_V46_SHORT_MODULES = (
    "engine/supply_chain_audit.py",
    "engine/scenario_tradeoff.py",
    "report/bringup_checklist.py",
    "engine/router_pathfinder.py",
    "engine/mcad_keepout.py",
    "eda/specctra_bridge.py",
    "engine/spice_transient_bridge.py",
)


def _is_silent_body(body: list[ast.stmt]) -> bool:
    if len(body) != 1:
        return False
    stmt = body[0]
    if isinstance(stmt, (ast.Pass, ast.Continue)):
        return True
    if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Constant) and stmt.value.value is Ellipsis:
        return True
    return False


def test_zero_silent_broad_except_in_src_rf_pilot() -> None:
    """Forbid bare `except:` or `except Exception: pass|continue` anywhere in `src/rf_pilot/`."""
    violations: list[str] = []
    for py_file in sorted(SRC_ROOT.rglob("*.py")):
        src = py_file.read_text(encoding="utf-8")
        lines = src.splitlines()
        tree = ast.parse(src, filename=str(py_file))
        for node in ast.walk(tree):
            if not isinstance(node, ast.Try):
                continue
            try_segment = "\n".join(lines[max(0, node.lineno - 1) : node.end_lineno or node.lineno])
            for handler in node.handlers:
                htype = handler.type
                is_broad = (
                    htype is None
                    or (isinstance(htype, ast.Name) and htype.id in ("Exception", "BaseException"))
                    or (
                        isinstance(htype, ast.Tuple)
                        and any(isinstance(elt, ast.Name) and elt.id in ("Exception", "BaseException") for elt in htype.elts)
                    )
                )
                if not is_broad:
                    continue
                if _is_silent_body(handler.body):
                    handler_line = lines[handler.lineno - 1] if 0 < handler.lineno <= len(lines) else ""
                    is_annotated_cleanup = "# cleanup:" in handler_line.lower() and any(
                        tok in try_segment for tok in _CLEANUP_TOKENS
                    )
                    if not is_annotated_cleanup:
                        rel = py_file.relative_to(SRC_ROOT).as_posix()
                        violations.append(f"{rel}:{handler.lineno}: {handler_line.strip()}")
    assert violations == [], "Silent broad except handlers detected:\n" + "\n".join(violations)


def test_anti_bloat_line_count_ceilings() -> None:
    """Prevent the 4 split facades, their submodules, or any module from re-bloating."""
    for rel in _V45_SHORT_MODULES:
        p = SRC_ROOT / rel
        assert p.is_file(), f"Missing v4.5 module: {rel}"
        n_lines = len(p.read_text(encoding="utf-8").splitlines())
        assert n_lines <= 900, f"v4.5 short module {rel} bloated to {n_lines} lines (limit <= 900)"

    for rel in _V46_SHORT_MODULES:
        p = SRC_ROOT / rel
        assert p.is_file(), f"Missing v4.6 module: {rel}"
        n_lines = len(p.read_text(encoding="utf-8").splitlines())
        assert n_lines <= 750, f"v4.6 short module {rel} bloated to {n_lines} lines (limit <= 750)"

    for rel in _REFACTORED_FACADES:
        p = SRC_ROOT / rel
        assert p.is_file(), f"Missing facade: {rel}"
        n_lines = len(p.read_text(encoding="utf-8").splitlines())
        assert n_lines <= 250, f"Facade {rel} bloated to {n_lines} lines (limit <= 250)"

    for rel in _REFACTORED_SUBMODULES:
        p = SRC_ROOT / rel
        assert p.is_file(), f"Missing submodule: {rel}"
        n_lines = len(p.read_text(encoding="utf-8").splitlines())
        assert n_lines <= 1700, f"Refactored submodule {rel} bloated to {n_lines} lines (limit <= 1700)"

    for rel in _WAVE4_MODULAR_ENGINES:
        p = SRC_ROOT / rel
        assert p.is_file(), f"Missing Wave-4 module: {rel}"
        n_lines = len(p.read_text(encoding="utf-8").splitlines())
        assert n_lines <= 1200, f"Wave-4 module {rel} bloated to {n_lines} lines (limit <= 1200)"

    oversized: list[str] = []
    for py_file in sorted(SRC_ROOT.rglob("*.py")):
        n_lines = len(py_file.read_text(encoding="utf-8").splitlines())
        if n_lines > 3000:
            oversized.append(f"{py_file.relative_to(SRC_ROOT).as_posix()}: {n_lines} lines")
    assert oversized == [], "Modules exceeding 3000-line ceiling:\n" + "\n".join(oversized)


def test_zero_syntax_warnings_across_package() -> None:
    """Ensure every Python module in `src/rf_pilot/` compiles cleanly with zero SyntaxWarning."""
    found: list[str] = []
    for py_file in sorted(SRC_ROOT.rglob("*.py")):
        src = py_file.read_text(encoding="utf-8")
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always", SyntaxWarning)
            compile(src, str(py_file), "exec")
            for w in caught:
                rel = py_file.relative_to(SRC_ROOT).as_posix()
                found.append(f"{rel}:{w.lineno}: {w.message}")
    assert found == [], "SyntaxWarnings detected:\n" + "\n".join(found)


def test_split_facades_preserve_backward_compat_and_monkeypatch_contracts(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Verify backward-compatible re-exports and monkeypatch hooks on all 4 split facades."""
    import rf_pilot.eda.lceda_cli as lceda_cli
    import rf_pilot.engine.cross_pkg_upgrade as cross_pkg
    import rf_pilot.engine.layout_router as layout_router
    import rf_pilot.eprj3.parser as parser_mod

    # 1. lceda_cli facade preserves LcedaCli composition & monkeypatch hooks
    for attr in (
        "LcedaCli",
        "detect_lceda_executable",
        "search_lcsc_components",
        "fetch_lcsc_device_datasheet",
        "_OFFLINE_VERIFIED_JLCPCB_CATALOG",
        "_build_live_schematic_ops_js",
        "_build_live_pcb_pour_sync_js",
        "_merge_epru_libs_with_live_pcb",
        "FormatValidationResult",
        "NativeDrcResult",
        "NativeErcResult",
        "ActiveSnapshotResult",
        "ActiveProjectSnapshotResult",
        "HighlightResult",
    ):
        assert hasattr(lceda_cli, attr), f"Missing lceda_cli re-export: {attr}"

    for method in (
        "doctor",
        "format_validate",
        "open_project",
        "invoke",
        "close_session",
        "list_sessions",
        "run_native_drc",
        "run_native_erc",
        "search_lcsc_devices",
        "fetch_lcsc_device_and_datasheet",
        "export_active_pcb_snapshot",
        "highlight_in_active_pcb",
        "apply_live_canvas_operations",
        "sync_live_components_and_verify",
        "export_active_project_snapshot",
        "apply_live_schematic_operations",
        "apply_live_pcb_pour_and_sync_operations",
        "sync_subcircuit_via_schematic",
    ):
        assert callable(getattr(lceda_cli.LcedaCli, method, None)), f"Missing LcedaCli.{method}"

    fake_exe = tmp_path / "lceda-pro.exe"
    fake_exe.write_text("stub", encoding="utf-8")
    monkeypatch.setattr(lceda_cli, "detect_lceda_executable", lambda: fake_exe)
    cli_inst = lceda_cli.LcedaCli()
    assert cli_inst.executable == fake_exe

    # Monkeypatching lceda_cli.LcedaCli must intercept search_lcsc_components and emit fallback warning
    monkeypatch.setattr(lceda_cli, "LcedaCli", lambda *a, **kw: (_ for _ in ()).throw(RuntimeError("forced offline")))
    res = lceda_cli.search_lcsc_components(value="10k", package="0603")
    assert res["ok"] is True
    assert res["source"] == "offline_jlcpcb_reference_catalog"
    assert res["candidates"]
    assert res.get("warnings") and "forced offline" in res["warnings"][0]

    # 2. parser facade preserves core classes & helpers
    for attr in ("parse_epcb2", "SafeEpcb2Patcher", "PcbDocument", "MIL_TO_MM", "pad_belongs_to_comp_id", "patch_schematic_v3_lines"):
        assert hasattr(parser_mod, attr), f"Missing parser re-export: {attr}"

    # 3. layout_router facade preserves router + diff/silkscreen/bus-tune API
    for attr in (
        "PhysicsAwareAStarRouter",
        "relocate_and_route_pcb",
        "tune_bus_group_delay",
        "auto_place_clean_silkscreen",
        "solve_coupled_diff_pair_width",
        "tune_diff_pair_length_serpentine",
        "discover_signal_routing_layers",
        "commit_route_to_doc_and_patcher",
    ):
        assert hasattr(layout_router, attr), f"Missing layout_router re-export: {attr}"
    assert callable(getattr(layout_router.PhysicsAwareAStarRouter, "route_diff_pair_coupled", None))

    # 4. cross_pkg_upgrade facade preserves upgrade entrypoints & self_heal re-exports
    for attr in (
        "upgrade_mcu_cross_package",
        "_attach_smd_pads_to_inner_plane",
        "_postprocess_schematic_labels_clean",
        "_assert_imported_mcu_power_ground_nets",
        "sanitize_v3_schema_files",
        "verify_and_self_heal_pcb",
    ):
        assert hasattr(cross_pkg, attr), f"Missing cross_pkg_upgrade re-export: {attr}"

    # 5. reshape_planner <-> reshape_executor split preserves re-exports & monkeypatch hooks
    import rf_pilot.engine.reshape_planner as rp_mod
    import rf_pilot.engine.reshape_executor as re_mod

    for attr in (
        "plan_board_reshape",
        "execute_board_reshape",
        "_apply_rf_or_diff_to_patcher",
        "compute_source_fingerprint",
        "plan_added_passive_auto_connections",
        "detect_lceda_executable",
        "LcedaCli",
        "search_lcsc_components",
    ):
        assert hasattr(rp_mod, attr), f"Missing reshape_planner export: {attr}"
    assert rp_mod.execute_board_reshape is re_mod.execute_board_reshape


def test_single_source_of_truth_tool_registry_zero_drift(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    """Ensure `tool_registry.py` is the single source of truth for all 42 MCP + Orchestrator tools."""
    import inspect
    import json
    import rf_pilot.mcp_server as mcp_mod
    from rf_pilot.agent.orchestrator import TOOL_SCHEMAS, _default_tool_dispatch
    from rf_pilot.tool_registry import TOOL_REGISTRY, verify_registry_parity

    from rf_pilot.compact_tools import COMPACT_TOOL_NAMES, verify_compact_covers_all_42_tools

    assert len(TOOL_REGISTRY) == 42
    assert len({s.name for s in TOOL_REGISTRY}) == 42
    assert len(COMPACT_TOOL_NAMES) == 8
    assert verify_compact_covers_all_42_tools() == []
    issues = verify_registry_parity(mcp_mod.mcp, TOOL_SCHEMAS, _default_tool_dispatch())
    assert issues == [], "Tool registry parity issues:\n" + "\n".join(issues)

    # Every tool must expose its `mcp_*` wrapper matching its handler signature & dynamic monkeypatching
    for spec in TOOL_REGISTRY:
        handler = getattr(mcp_mod, spec.handler_attr)
        wrapper = getattr(mcp_mod, spec.mcp_attr)
        assert list(inspect.signature(handler).parameters.keys()) == list(inspect.signature(wrapper).parameters.keys())

    # Dynamic monkeypatch interception check on a registry-generated `mcp_*` wrapper
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(tmp_path / "reg_trace.jsonl"))
    monkeypatch.setattr(mcp_mod, "list_stackups_and_materials", lambda: {"ok": True, "sentinel": "from_monkeypatch"})
    raw = mcp_mod.mcp_list_stackups()
    parsed = json.loads(raw)
    assert parsed["sentinel"] == "from_monkeypatch"

    # Orchestrator must derive TOOL_SCHEMAS from tool_registry, NOT hand-duplicate 38 JSON dicts
    orch_src = (SRC_ROOT / "agent" / "orchestrator.py").read_text(encoding="utf-8")
    assert "build_orchestrator_tool_schemas" in orch_src
    assert len(orch_src.splitlines()) <= 450, f"orchestrator.py unexpectedly bloated ({len(orch_src.splitlines())} lines)"

    # All 38 tools must expose a real CLI subcommand in cli.py (38/38 CLI <-> MCP symmetry)
    cli_src = (SRC_ROOT / "cli.py").read_text(encoding="utf-8")
    cli_tree = ast.parse(cli_src, filename=str(SRC_ROOT / "cli.py"))
    cli_subcommands: set[str] = set()
    for node in ast.walk(cli_tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "add_parser"
            and node.args
            and isinstance(node.args[0], ast.Constant)
            and isinstance(node.args[0].value, str)
        ):
            cli_subcommands.add(node.args[0].value)
    missing_cli = [s.name for s in TOOL_REGISTRY if not s.cli_command]
    assert missing_cli == [], f"Tools missing cli_command in tool_registry.py: {missing_cli}"
    unwired_cli = [f"{s.name} -> {s.cli_command}" for s in TOOL_REGISTRY if s.cli_command not in cli_subcommands]
    assert unwired_cli == [], f"cli_command entries missing subparser in cli.py: {unwired_cli}"


def test_verified_parts_catalog_integrity_zero_drift() -> None:
    """Enforce zero LCSC/package/voltage/dielectric/pinout drift across all embedded part tables."""
    from rf_pilot.data.verified_parts import audit_parts_catalog_integrity, lookup_verified_part

    issues = audit_parts_catalog_integrity()
    assert issues == [], "Verified parts catalog drift detected:\n" + "\n".join(issues)
    assert lookup_verified_part("C14663") is not None
    assert lookup_verified_part("C15850") is not None
    assert lookup_verified_part("C6186") is not None


def test_zero_pyflakes_warnings_repo_wide() -> None:
    """Enforce zero pyflakes warnings (undefined names, unused imports/vars) across src/ and tests/."""
    import io

    pyflakes_api = pytest.importorskip("pyflakes.api")
    pyflakes_reporter = pytest.importorskip("pyflakes.reporter")

    repo_root = SRC_ROOT.parents[1]
    out = io.StringIO()
    err = io.StringIO()
    reporter = pyflakes_reporter.Reporter(out, err)
    total = 0
    for root in (SRC_ROOT, repo_root / "tests"):
        for py_file in sorted(root.rglob("*.py")):
            total += pyflakes_api.checkPath(str(py_file), reporter)

    combined = (out.getvalue() + err.getvalue()).strip()
    assert total == 0 and combined == "", f"Repo-wide pyflakes issues detected ({total}):\n{combined}"
