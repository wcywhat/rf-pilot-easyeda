"""Deterministic Self-Recovery Hints for Small/Open-Weights LLMs & `rf-pilot init` Wizard.

Provides:
- `enrich_tool_response_with_recovery(tool_name, payload)`: Idempotently inspects MCP/Agent tool
  return dicts and injects standardized `error_code` + actionable `recovery_hint` telling smaller
  models (Qwen, DeepSeek, Doubao, GLM, Ollama, etc.) the exact next tool and parameter to call.
- `run_init_wizard(host="all", write_path=None)`: Zero-friction environment doctor & ready-to-paste
  MCP JSON configuration generator for Google Antigravity, Claude Code, Cursor, and Trae.
"""

from __future__ import annotations

import importlib.metadata
import importlib.util
import json
import os
import platform
import sys
from pathlib import Path
from typing import Any

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable


SUPPORTED_MCP_HOSTS: tuple[str, ...] = ("antigravity", "claude_code", "cursor", "trae")

_HOST_ALIASES: dict[str, str] = {
    "all": "all",
    "antigravity": "antigravity",
    "google_antigravity": "antigravity",
    "agy": "antigravity",
    "claude": "claude_code",
    "claude_code": "claude_code",
    "claude-code": "claude_code",
    "claudecode": "claude_code",
    "cursor": "cursor",
    "trae": "trae",
}

_CORE_PACKAGES: tuple[str, ...] = ("numpy", "shapely", "mcp", "pydantic")


def _extract_action_statuses(payload: dict[str, Any]) -> set[str]:
    """Collect nested status/action codes from `action_logs` or `actions` arrays."""
    found: set[str] = set()
    for key in ("action_logs", "actions"):
        items = payload.get(key)
        if not isinstance(items, list):
            continue
        for item in items:
            if not isinstance(item, dict):
                continue
            st = str(item.get("status") or "").strip().upper()
            if st:
                found.add(st)
            act = str(item.get("action") or "").strip().upper()
            if act:
                found.add(act)
            err = str(item.get("error") or "")
            if "NO_SAFE_IDLE_GPIO" in err or "GPIO_NO_SAFE_IDLE_PIN" in err:
                found.add("NO_SAFE_IDLE_GPIO")
            if "SPACE_EXHAUSTED" in err:
                found.add("SPACE_EXHAUSTED")
            if "MCAD_3D_OVERHANG_BLOCKED" in err:
                found.add("MCAD_3D_OVERHANG_BLOCKED")
    return found


def _classify_recovery_state(tool_name: str, payload: dict[str, Any]) -> tuple[str, str] | None:
    """Return `(error_code, recovery_hint)` if payload represents a gate, block, or recoverable error."""
    raw_code = str(payload.get("error_code") or "").strip().upper()
    raw_status = str(payload.get("status") or "").strip().upper()
    err_text = " ".join(
        str(payload.get(k) or "")
        for k in ("error", "reason", "message", "summary")
        if payload.get(k) is not None
    )
    err_upper = err_text.upper()
    nested_codes = _extract_action_statuses(payload)
    effective_tool = tool_name.strip() or "the tool"

    # 1. Human-in-the-Loop confirmation gate
    if "CONFIRMATION_REQUIRED" in (raw_code, raw_status):
        return (
            "CONFIRMATION_REQUIRED",
            f"Summarize this read-only preview (including any `plan_hash`, pending items, and physical trade-offs) "
            f"to the human engineer and STOP to wait for explicit approval before re-calling `{effective_tool}` "
            f"with `confirmed=True`. Never set `confirmed=True` autonomously.",
        )

    # 2. Plan hash / stale source guards on HITL reshape execution
    if "PLAN_HASH_MISMATCH" in (raw_code, raw_status) or "PLAN_HASH_MISMATCH" in err_upper:
        return (
            "PLAN_HASH_MISMATCH",
            "The source project or reshape plan changed since planning. Re-run `plan_board_reshape(project_path=...)` "
            "to obtain a fresh `plan_hash`, review updated items with the engineer, and pass `expected_plan_hash=<new_hash>` "
            "to `execute_board_reshape`.",
        )

    if "STALE_SOURCE_MISMATCH" in (raw_code, raw_status) or "STALE_SOURCE_MISMATCH" in err_upper:
        return (
            "STALE_SOURCE_MISMATCH",
            "The underlying `.eprj3`/`.epcb2` file was modified after the proposal was generated. "
            "Call `plan_board_reshape(project_path=...)` again to generate an up-to-date `plan_hash` before executing.",
        )

    # 3. Live EasyEDA session mismatch or no GUI window open
    if "LIVE_SESSION_MISMATCH" in (raw_code, raw_status) or "LIVE_SESSION_MISMATCH" in err_upper:
        return (
            "LIVE_SESSION_MISMATCH",
            "The active EasyEDA window differs from the session captured during planning. "
            "Call `inspect_active_easyeda()` to verify the open `session_id` and pass `live_session_id=<session_id>`, "
            "or run offline against a local `project_path` (`apply_to_live_easyeda=False`).",
        )

    if (
        "LIVE_EASYEDA_WINDOW_NOT_OPEN" in (raw_code, raw_status)
        or "LIVE_EASYEDA_WINDOW_NOT_OPEN" in err_upper
        or "未检测到正在运行的嘉立创EDA" in err_text
        or "NO ALIVE EASYEDA SESSION" in err_upper
        or ("EASYEDA SESSION" in err_upper and "NOT ALIVE" in err_upper)
    ):
        return (
            "LIVE_EASYEDA_WINDOW_NOT_OPEN",
            "No live EasyEDA GUI session is currently open. Ask the user to open the target project in EasyEDA "
            "and call `inspect_active_easyeda()` to verify `session_id`, or pass an offline local `project_path`.",
        )

    # 4. DRC manufacturing / delivery gate
    if "BLOCKED_BY_DRC" in (raw_code, raw_status) or "BLOCKED_BY_DRC" in err_upper:
        return (
            "BLOCKED_BY_DRC",
            "Manufacturing export was blocked by the DRC/overlap safety gate. Call `validate_with_lceda(project_path=...)` "
            "and `preflight_check(project_path=...)` to inspect remaining clearance, connection, or `COMPONENT_BODY_OVERLAP` "
            "errors and fix them first. NEVER pass `force=True` without explicit human engineer approval.",
        )

    # 5. Power topology unknown Vref guard
    if "NEEDS_VREF_CONFIRMATION" in (raw_code, raw_status) or "NEEDS_VREF_CONFIRMATION" in err_upper:
        return (
            "NEEDS_VREF_CONFIRMATION",
            "Feedback reference voltage (`Vref`) for the target adjustable regulator is unverified. "
            "Check the regulator datasheet and pass `vref_override=<volts>` to `plan_power_topology_swap` / "
            "`execute_power_topology_swap`, or select a verified catalog regulator from `plan_power_topology_swap`.",
        )

    # 6. Safe MCU GPIO exhaustion (check before generic NOT_APPLIED because interface_expansion wraps it)
    if (
        "NO_SAFE_IDLE_GPIO" in (raw_code, raw_status)
        or "NO_SAFE_IDLE_GPIO" in nested_codes
        or "NO_SAFE_IDLE_GPIO" in err_upper
        or "GPIO_NO_SAFE_IDLE_PIN" in err_upper
    ):
        return (
            "NO_SAFE_IDLE_GPIO",
            "All safe MCU GPIOs are occupied (Flash/PSRAM/Strapping/SWD/USB pins are protected). "
            "Call `plan_board_reshape(project_path=..., include_gpio_remap=True)` to free/remap pins, or add an I2C GPIO "
            "expander (e.g., `PCF8574`/`TCA9535`) via `execute_interface_expansion` `add_subcircuit` instead of stealing reserved pins.",
        )

    # 7. 3D MCAD daughterboard overhang block & board placement space exhaustion / all-or-nothing NOT_APPLIED
    if (
        "MCAD_3D_OVERHANG_BLOCKED" in (raw_code, raw_status)
        or "MCAD_3D_OVERHANG_BLOCKED" in nested_codes
        or "MCAD_3D_OVERHANG_BLOCKED" in err_upper
    ):
        return (
            "MCAD_3D_OVERHANG_BLOCKED",
            "3D daughterboard/OLED plug-in overhang collided with tall components or blocked a UI control/connector corridor. "
            "Call `audit_thermal_and_mcad(project_path=...)` to inspect 3D Z-heights and overhang envelopes, clear tall obstacles "
            "via `relocate_and_route_pcb`, or retry `execute_interface_expansion` with a different placement/orientation.",
        )

    if (
        "SPACE_EXHAUSTED" in (raw_code, raw_status)
        or "SPACE_EXHAUSTED" in nested_codes
        or "SPACE_EXHAUSTED" in err_upper
    ):
        return (
            "SPACE_EXHAUSTED",
            "No collision-free PCB pocket was found for the new subcircuit/TVS. Retry `execute_interface_expansion` "
            "with `placement_hint=\"auto\"`, shrink passive footprints (`\"0603\"` -> `\"0402\"`), clear space via "
            "`relocate_and_route_pcb`, or enable board outline expansion (`allow_board_expand=True`) where supported.",
        )

    if "NOT_APPLIED" in (raw_code, raw_status):
        return (
            "NOT_APPLIED",
            "All-or-nothing expansion was not applied. Retry with `placement_hint=\"auto\"`, reduce subcircuit passive "
            "footprint sizes (`\"0603\"` -> `\"0402\"`), inspect `action_logs` for pin/clearance conflicts, or enable "
            "board expansion where supported.",
        )

    # 8. Cross-package MCU upgrade physical outline size gate
    if "BOARD_TOO_SMALL_REQUIRES_EXPANSION" in (raw_code, raw_status) or "BOARD_TOO_SMALL_REQUIRES_EXPANSION" in err_upper:
        return (
            "BOARD_TOO_SMALL_REQUIRES_EXPANSION",
            "Current PCB outline is too small for the target MCU module and antenna keepout. Ask the human engineer "
            "whether board expansion is mechanically acceptable, then re-call `upgrade_mcu_cross_package` with `allow_board_expand=True`.",
        )

    # 9. Multilayer board guard on 2L -> 4L upgrade
    if "ALREADY_MULTILAYER" in (raw_code, raw_status) or "ALREADY_MULTILAYER" in err_upper:
        return (
            "ALREADY_MULTILAYER",
            "This PCB already has >= 4 copper layers. Skip `execute_2layer_to_4layer_upgrade` and optimize traces directly "
            "using `apply_rf_fix`, `apply_diff_pair_fix`, `apply_board_fix`, or `tune_bus_group_delay`.",
        )

    # 10. RF 50-ohm width clamped by obstacles on thick 7628 dielectric
    clamped_segs = payload.get("width_clamped_segments")
    has_clamped = (isinstance(clamped_segs, list) and len(clamped_segs) > 0) or (
        "WIDTH_CLAMPED_BY_OBSTACLE" in nested_codes
    )
    if (
        raw_code in ("WIDTH_CLAMPED_BY_OBSTACLES", "WIDTH_CLAMPED_BY_OBSTACLE")
        or (payload.get("acceptance_passed") is False and has_clamped)
    ):
        return (
            "WIDTH_CLAMPED_BY_OBSTACLES",
            "Target 50-ohm width was clamped by adjacent obstacles on a thick dielectric stackup. "
            "Call `list_stackups()` and re-run `apply_rf_fix` with a thinner prepreg stackup such as "
            "`stackup_name=\"JLC04161H-3313\"` or `stackup_name=\"JLC04101H-3313\"` so narrower 50-ohm traces fit cleanly.",
        )

    # 11. Complex topology manual review boundary
    if "MANUAL_REVIEW_REQUIRED" in (raw_code, raw_status):
        return (
            "MANUAL_REVIEW_REQUIRED",
            "Target circuit uses a complex multiphase/PMIC/isolated topology outside safe autonomous synthesis. "
            "Present `reason` and manual engineering checklist to the human engineer instead of auto-mutating.",
        )

    if "INVALID_ITEM_OVERRIDE" in (raw_code, raw_status):
        return (
            "INVALID_ITEM_OVERRIDE",
            "One or more `item_overrides` fields are invalid. Inspect `adjustable_fields` from `plan_board_reshape` "
            "and retry `execute_board_reshape` with valid item IDs and parameter names.",
        )

    # 12. EasyEDA Pro CLI unavailable vs missing project file
    if (
        raw_code == "LCEDA_CLI_UNAVAILABLE"
        or payload.get("available") is False
        or "COULD NOT LOCATE LCEDA-PRO" in err_upper
        or ("LCEDA-PRO" in err_upper and "NOT DETECTED" in err_upper)
        or ("EASYEDA-PRO" in err_upper and "NOT DETECTED" in err_upper)
    ):
        return (
            "LCEDA_CLI_UNAVAILABLE",
            "Official EasyEDA CLI (`lceda-pro` v4.1.70+) was not detected. Run `rf-pilot init` (or set `LCEDA_PRO_BIN`) "
            "to verify your EasyEDA installation, or use offline deterministic checks (`preflight_check`).",
        )

    has_error_flag = (payload.get("ok") is False) or bool(payload.get("error"))
    if raw_code == "FILE_NOT_FOUND" or (
        has_error_flag
        and any(
            marker in err_upper
            for marker in (
                "COULD NOT LOCATE .EPCB2",
                "FILENOTFOUNDERROR",
                "NO SUCH FILE",
                "FILE NOT FOUND",
                "PATH DOES NOT EXIST",
                "DOES NOT EXIST",
                "未找到",
                "不存在",
            )
        )
    ):
        if effective_tool == "sync_firmware_pinmux":
            return (
                "FILE_NOT_FOUND",
                "Target firmware pinmux file was not found. Verify `firmware_path` points to a valid `.ioc`, `.dts`, "
                "`.dtsi`, `.overlay`, or C/C++ `pins.h` file (and that optional `project_path` exists).",
            )
        return (
            "FILE_NOT_FOUND",
            "Target project file was not found. Verify `project_path` points to a valid `.eprj3`, `.epcb2`, `.epru`, "
            "or `.epro2` path (or call `inspect_active_easyeda()` for an open GUI window, or run `rf-pilot init` to check setup).",
        )

    # 13. Wave-2 specific recovery states (firmware pinmux/DMA, supply chain alt, PDN, thermal/MCAD)
    if effective_tool == "sync_firmware_pinmux" and payload.get("ok") is True and payload.get("valid") is False:
        return (
            "FW_PINMUX_VALIDATION_FAILED",
            "Firmware pinmux/DMA validation reported CRITICAL conflicts (`FW_PIN_AF_INCOMPATIBLE`, "
            "`FW_PIN_DOUBLE_ASSIGNED`, `FW_PERIPHERAL_INSTANCE_SPLIT`, or `FW_DMA_CHANNEL_CONFLICT`). "
            "Inspect `post_validation.findings` for datasheet-valid alternate pins or DMA streams/channels and re-run "
            "`sync_firmware_pinmux` with updated `pin_migrations`.",
        )

    if effective_tool == "find_alternative_part" and payload.get("ok") is False:
        if payload.get("mode") == "no_verified_match":
            return (
                "NO_VERIFIED_ALTERNATIVE_PART",
                "No offline verified cross-reference substitute matched this part. Retry `find_alternative_part` with "
                "`allow_live_lcsc=True` and `allow_non_pin_to_pin=True`, or call `search_lcsc_part` with explicit electrical specs.",
            )
        if payload.get("mode") == "bom_audit_only":
            return (
                "MISSING_TARGET_PART_OR_PROJECT",
                "Provide `part_or_lcsc` (e.g. 'TPS54302DDCR' or '10uF 0603 10V') and/or a valid `project_path` "
                "(optionally with `designator`) when calling `find_alternative_part`.",
            )

    if (
        effective_tool == "analyze_pdn_impedance"
        and payload.get("ok") is True
        and payload.get("passed") is False
    ):
        return (
            "PDN_TARGET_IMPEDANCE_EXCEEDED",
            "One or more power rails exceeded `Z_target` due to decoupling deficit or parallel anti-resonance spikes. "
            "Inspect `optimization.recommended_additions` for LCSC Basic Part bridging capacitors and add them via "
            "`execute_interface_expansion` or `plan_board_reshape`.",
        )

    if (
        effective_tool == "audit_thermal_and_mcad"
        and payload.get("ok") is True
        and int(payload.get("critical_count") or 0) > 0
    ):
        return (
            "THERMAL_OR_MCAD_CRITICAL",
            "Critical steady-state IC junction temperature (`THERMAL_RUNAWAY_RISK`) or 3D MCAD clearance hazard detected. "
            "For overheated LDOs call `plan_power_topology_swap` (LDO -> Buck DCDC) or enlarge copper heatsink/thermal vias; "
            "for 3D Z-height or overhang collisions relocate conflicting tall components.",
        )

    # 13b. Wave-4 specific recovery states (lab waveform calibration, pitfall/profile lookup, Bode extraction)
    if effective_tool == "diagnose_lab_symptom":
        wf_img = (payload.get("measurements") or {}).get("waveform_image") or payload.get("waveform_image_analysis") or {}
        if payload.get("needs_scale_confirmation") is True or (
            isinstance(wf_img, dict) and wf_img.get("needs_scale_confirmation") is True
        ):
            return (
                "NEEDS_SCALE_CONFIRMATION",
                "Waveform image was analyzed with relative Pillow pixel heuristics because oscilloscope/VNA scales "
                "were not provided. Ask the engineer for `volts_per_div`/`time_per_div_s` or `freq_start_ghz`/`freq_stop_ghz` "
                "(or export `.s1p`/`.s2p`/CSV from the instrument) and re-call `diagnose_lab_symptom` for calibrated absolute readings.",
            )

    if effective_tool == "manage_pitfall_memory" and payload.get("ok") is False:
        if "PROFILE" in err_upper or "画像" in err_text:
            return (
                "PROFILE_NOT_FOUND",
                "Requested engineer profile was not found or invalid. Call `manage_pitfall_memory(action='list_profiles')` "
                "to inspect built-in/custom profiles, or create a new custom profile with `manage_pitfall_memory(action='save_profile', profile_data={...})`.",
            )
        return (
            "PITFALL_MEMORY_ERROR",
            "Pitfall memory operation failed. Call `manage_pitfall_memory(action='list')` to check valid pitfall IDs, "
            "or pass valid `pitfall_data` (`id`, `title`, `severity`, `category`) when adding a new entry.",
        )

    if effective_tool == "simulate_circuit_bode" and payload.get("ok") is False:
        return (
            "BODE_SIMULATION_INCOMPLETE",
            "Could not auto-extract a filter/op-amp path between ports. Call `extract_circuit_digest(project_path=...)` "
            "to inspect net names and pass explicit `input_net` and `output_net` (or an explicit `netlist`) to `simulate_circuit_bode`.",
        )

    # 14. Non-converged RF / DRC optimization loop
    if payload.get("converged") is False or payload.get("acceptance_passed") is False:
        return (
            "CONVERGENCE_INCOMPLETE",
            "Optimization did not yet meet all acceptance gates. Call `validate_with_lceda(project_path=...)` or "
            "`diagnose_rf_pcb(project_path=...)` to inspect residual violations, increase `min_clearance_mil` (e.g. `8.0`), "
            "or switch to `stackup_name=\"JLC04161H-3313\"` and re-run.",
        )

    return None


def enrich_tool_response_with_recovery(tool_name: str, payload: dict[str, Any]) -> dict[str, Any]:
    """Idempotently enrich a tool response dict with standardized `error_code` and `recovery_hint`."""
    if not isinstance(payload, dict):
        return payload
    out = dict(payload)
    classified = _classify_recovery_state(tool_name, out)
    if classified is None:
        return out

    code, hint = classified
    # Idempotency: preserve deterministic canonical values on repeated calls
    if not str(out.get("error_code") or "").strip():
        out["error_code"] = code
    else:
        # Normalize known raw codes while keeping idempotency
        existing = str(out["error_code"]).strip().upper()
        out["error_code"] = code if existing == code else existing

    if not str(out.get("recovery_hint") or "").strip():
        out["recovery_hint"] = hint
    return out


def _detect_repo_and_python(repo_root: Path | None = None) -> tuple[Path, Path, Path]:
    root = (repo_root or Path(__file__).resolve().parents[3]).resolve()
    candidates = [
        root / ".venv" / "Scripts" / "python.exe",
        root / ".venv" / "bin" / "python",
    ]
    py_exe = next((cand for cand in candidates if cand.is_file()), Path(sys.executable).resolve())
    src_dir = root / "src"
    return root, py_exe, src_dir


def _inspect_core_packages() -> tuple[dict[str, dict[str, Any]], bool]:
    report: dict[str, dict[str, Any]] = {}
    all_ok = True
    for pkg in _CORE_PACKAGES:
        spec = importlib.util.find_spec(pkg)
        ver: str | None = None
        if spec is not None:
            try:
                ver = importlib.metadata.version(pkg)
            except importlib.metadata.PackageNotFoundError:
                ver = "installed"
        installed = spec is not None
        if not installed:
            all_ok = False
        report[pkg] = {
            "installed": installed,
            "version": ver,
        }
    return report, all_ok


def _inspect_lceda_status() -> dict[str, Any]:
    exe = detect_lceda_executable()
    if exe is None or not exe.is_file():
        return {
            "installed": False,
            "executable": None,
            "doctor_ok": False,
            "connected": False,
            "bridge_version": None,
            "message": (
                "lceda-pro (v4.1.70+) not detected on PATH or Windows registry. "
                "Offline 86-rule preflight and geometry tools remain available; set LCEDA_PRO_BIN for native DRC/Gerber."
            ),
        }
    try:
        cli = LcedaCli(exe)
        doc = cli.doctor()
        val = doc.get("value") if isinstance(doc.get("value"), dict) else {}
        ok = bool(doc.get("ok"))
        return {
            "installed": True,
            "executable": str(exe),
            "doctor_ok": ok,
            "connected": bool(val.get("connected", ok)),
            "bridge_version": val.get("bridgeVersion"),
            "endpoint": val.get("endpoint"),
            "message": "EasyEDA Pro CLI detected and responsive.",
        }
    except Exception as exc:
        return {
            "installed": True,
            "executable": str(exe),
            "doctor_ok": False,
            "connected": False,
            "bridge_version": None,
            "message": f"EasyEDA Pro binary found at {exe}, but `doctor` check failed offline: {exc}",
        }


def _discover_benchmark_cases(repo_root: Path) -> dict[str, Any]:
    cases_dir = repo_root / "cases"
    if not cases_dir.is_dir():
        return {"cases_dir": str(cases_dir), "cases_count": 0, "case_names": []}
    names: list[str] = []
    for child in sorted(cases_dir.iterdir()):
        if not child.is_dir():
            continue
        has_board = (
            any(child.glob("*.eprj3"))
            or any(child.glob("*.epcb2"))
            or any(child.glob("*.epru"))
            or any(child.glob("*.epro2"))
            or ((child / "pcb").is_dir() and any((child / "pcb").glob("*.epcb2")))
        )
        if has_board:
            names.append(child.name)
    return {
        "cases_dir": str(cases_dir),
        "cases_count": len(names),
        "case_names": names,
    }


def _build_host_mcp_configs(py_cmd: str, pythonpath: str) -> dict[str, dict[str, Any]]:
    std_server = {
        "command": py_cmd,
        "args": ["-m", "rf_pilot.cli", "mcp"],
        "env": {
            "PYTHONPATH": pythonpath,
        },
    }
    claude_server = {
        "type": "stdio",
        "command": py_cmd,
        "args": ["-m", "rf_pilot.cli", "mcp"],
        "env": {
            "PYTHONPATH": pythonpath,
        },
    }
    return {
        "antigravity": {
            "mcpServers": {
                "rf-pilot-easyeda": dict(std_server),
            }
        },
        "claude_code": {
            "mcpServers": {
                "rf-pilot-easyeda": claude_server,
            }
        },
        "cursor": {
            "mcpServers": {
                "rf-pilot-easyeda": dict(std_server),
            }
        },
        "trae": {
            "mcpServers": {
                "rf-pilot-easyeda": dict(std_server),
            }
        },
    }


def run_init_wizard(
    *,
    host: str = "all",
    write_path: str | Path | None = None,
) -> dict[str, Any]:
    """Auto-detect RF-Pilot runtime environment and emit ready-to-paste MCP configs for Antigravity, Claude Code, Cursor, and Trae."""
    norm_key = str(host or "all").strip().lower()
    if norm_key not in _HOST_ALIASES:
        raise ValueError(
            f"Unsupported host '{host}'. Choose from: 'all', {', '.join(SUPPORTED_MCP_HOSTS)}."
        )
    target_host = _HOST_ALIASES[norm_key]

    repo_root, py_exe, src_dir = _detect_repo_and_python()
    py_cmd = str(py_exe)
    py_path_str = str(src_dir)

    packages_report, all_pkgs_ok = _inspect_core_packages()
    lceda_report = _inspect_lceda_status()
    cases_report = _discover_benchmark_cases(repo_root)

    all_configs = _build_host_mcp_configs(py_cmd, py_path_str)
    if target_host == "all":
        selected_configs = all_configs
    else:
        selected_configs = {target_host: all_configs[target_host]}

    snippets = {
        h: json.dumps(cfg, indent=2, ensure_ascii=False)
        for h, cfg in selected_configs.items()
    }

    host_config_locations = {
        "antigravity": str(Path.home() / ".gemini" / "antigravity" / "mcp_config.json"),
        "claude_code": str(repo_root / ".mcp.json"),
        "cursor": str(repo_root / ".cursor" / "mcp.json"),
        "trae": str(Path.home() / ".trae" / "mcp.json"),
    }

    written_file: str | None = None
    config_warnings: list[str] = []
    if write_path is not None:
        out_file = Path(write_path)
        out_file.parent.mkdir(parents=True, exist_ok=True)
        cfg_to_write = (
            all_configs["antigravity"]
            if target_host == "all"
            else all_configs[target_host]
        )
        # If target file already exists and has other mcpServers, merge non-destructively
        if out_file.is_file():
            try:
                existing = json.loads(out_file.read_text(encoding="utf-8"))
                if isinstance(existing, dict) and isinstance(existing.get("mcpServers"), dict):
                    merged = dict(existing)
                    merged_servers = dict(existing["mcpServers"])
                    merged_servers.update(cfg_to_write["mcpServers"])
                    merged["mcpServers"] = merged_servers
                    cfg_to_write = merged
            except (OSError, json.JSONDecodeError, ValueError) as exc:
                backup_path = out_file.with_suffix(out_file.suffix + ".bak")
                backup_path.write_bytes(out_file.read_bytes())
                config_warnings.append(
                    f"Existing MCP config '{out_file}' could not be parsed ({exc}); backed up to '{backup_path}' before writing."
                )
        out_file.write_text(
            json.dumps(cfg_to_write, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        written_file = str(out_file.resolve())

    ready = bool(all_pkgs_ok and src_dir.is_dir())
    return {
        "ok": ready,
        "host": target_host,
        "repo_root": str(repo_root),
        "python_executable": py_cmd,
        "python_version": platform.python_version(),
        "platform": sys.platform,
        "pythonpath": py_path_str,
        "env_pythonpath_active": bool(os.environ.get("PYTHONPATH")),
        "warnings": config_warnings,
        "lceda_pro": lceda_report,
        "packages": packages_report,
        "all_core_packages_installed": all_pkgs_ok,
        "cases_dir": cases_report["cases_dir"],
        "cases_count": cases_report["cases_count"],
        "case_names": cases_report["case_names"],
        "mcp_configs": selected_configs,
        "mcp_snippets": snippets,
        "recommended_config_paths": (
            host_config_locations
            if target_host == "all"
            else {target_host: host_config_locations[target_host]}
        ),
        "claude_code_cli_command": (
            f'claude mcp add rf-pilot-easyeda -e PYTHONPATH="{py_path_str}" -- "{py_cmd}" -m rf_pilot.cli mcp'
        ),
        "written_path": written_file,
    }
