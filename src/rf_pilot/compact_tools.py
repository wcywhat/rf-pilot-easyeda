"""8-Tool Orthogonal Compact Facade Mode (`RF_PILOT_TOOLSET=compact`).

Compresses all 42 RF-Pilot tools / 316 parameters (~13.4k tokens) into 8 clean,
orthogonal facade tools (~2.5k-3.5k tokens) for small/medium LLMs (DeepSeek,
Qwen, Kimi, Ollama 7B-32B) while preserving 100% of underlying capabilities,
monkeypatch-safe dynamic dispatch, and all HITL `confirmed=True` safety gates.
"""

from __future__ import annotations

import inspect
import json
import re
from typing import Any, Callable, Literal

import rf_pilot.mcp_server as _mcp_mod
from rf_pilot.agent.recovery_hints import enrich_tool_response_with_recovery
from rf_pilot.tool_registry import TOOL_REGISTRY, TOOL_REGISTRY_BY_NAME


COMPACT_TOOL_NAMES: tuple[str, ...] = (
    "inspect_and_audit",
    "lookup_part_and_physics",
    "diagnose_lab_and_sim",
    "plan_and_reshape",
    "route_and_dfm_fix",
    "sync_firmware_and_diff",
    "validate_and_export",
    "manage_pitfall_memory",
)

_INSPECT_SCOPES: tuple[str, ...] = (
    "live", "overview", "digest", "preflight", "rf",
    "diff_pair", "thermal_mcad", "pdn", "highspeed_bus",
)
_LOOKUP_ACTIONS: tuple[str, ...] = (
    "search_lcsc", "find_alternative", "ingest_datasheet",
    "evaluate_mcu_swap", "list_stackups", "calc_impedance",
)
_LAB_SIM_ACTIONS: tuple[str, ...] = ("diagnose_lab", "simulate_bode", "trace_rf_chain")
_PLAN_RESHAPE_ACTIONS: tuple[str, ...] = (
    "board_reshape", "power_swap", "interface_expansion",
    "upgrade_2l_to_4l", "upgrade_mcu_cross_package", "sync_bom_erc",
)
_ROUTE_DFM_ACTIONS: tuple[str, ...] = (
    "relocate_route", "dfm_thermal", "tune_bus",
    "rf_fix", "diff_pair_fix", "board_fix",
)
_FW_DIFF_ACTIONS: tuple[str, ...] = ("sync_firmware", "diff_versions", "visual_review")
_VALIDATE_EXPORT_ACTIONS: tuple[str, ...] = (
    "validate_lceda", "export_mfg", "highlight_live", "pull_workspace",
)
_PITFALL_ACTIONS: tuple[str, ...] = (
    "list", "search", "add", "disable", "enable", "audit",
    "list_profiles", "resolve_profile", "save_profile", "delete_profile",
)

COMPACT_ACTION_MAP: dict[str, dict[str, tuple[str, ...]]] = {
    "inspect_and_audit": {
        "live": ("inspect_active_easyeda",),
        "overview": ("inspect_project",),
        "digest": ("extract_circuit_digest",),
        "preflight": ("preflight_check",),
        "rf": ("diagnose_rf_pcb",),
        "diff_pair": ("diagnose_diff_pair",),
        "thermal_mcad": ("audit_thermal_and_mcad",),
        "pdn": ("analyze_pdn_impedance",),
        "highspeed_bus": ("audit_highspeed_bus_and_pmic",),
    },
    "lookup_part_and_physics": {
        "search_lcsc": ("search_lcsc_part",),
        "find_alternative": ("find_alternative_part",),
        "ingest_datasheet": ("ingest_mcu_datasheet",),
        "evaluate_mcu_swap": ("evaluate_mcu_swap",),
        "list_stackups": ("list_stackups",),
        "calc_impedance": ("calculate_impedance",),
    },
    "diagnose_lab_and_sim": {
        "diagnose_lab": ("diagnose_lab_symptom",),
        "simulate_bode": ("simulate_circuit_bode",),
        "trace_rf_chain": ("trace_rf_chain",),
    },
    "plan_and_reshape": {
        "board_reshape": ("plan_board_reshape", "execute_board_reshape"),
        "power_swap": ("plan_power_topology_swap", "execute_power_topology_swap"),
        "interface_expansion": ("plan_interface_expansion", "execute_interface_expansion"),
        "upgrade_2l_to_4l": ("plan_2layer_to_4layer_upgrade", "execute_2layer_to_4layer_upgrade"),
        "upgrade_mcu_cross_package": ("upgrade_mcu_cross_package",),
        "sync_bom_erc": ("sync_bom_and_run_erc",),
    },
    "route_and_dfm_fix": {
        "relocate_route": ("relocate_and_route_pcb",),
        "dfm_thermal": ("apply_dfm_and_thermal_fix",),
        "tune_bus": ("tune_bus_group_delay",),
        "rf_fix": ("apply_rf_fix",),
        "diff_pair_fix": ("apply_diff_pair_fix",),
        "board_fix": ("apply_board_fix",),
    },
    "sync_firmware_and_diff": {
        "sync_firmware": ("sync_firmware_pinmux",),
        "diff_versions": ("diff_project_versions",),
        "visual_review": ("visual_board_review",),
    },
    "validate_and_export": {
        "validate_lceda": ("validate_with_lceda",),
        "export_mfg": ("export_manufacturing_pack",),
        "highlight_live": ("highlight_in_easyeda",),
        "pull_workspace": ("pull_workspace_project",),
    },
    "manage_pitfall_memory": {act: ("manage_pitfall_memory",) for act in _PITFALL_ACTIONS},
}

COMPACT_SYSTEM_PROMPT: str = """你是 RF-Pilot for EasyEDA 首席硬件总工 AI Agent（嘉立创EDA `.eprj3`/`.epcb2` 与实时窗口），通过 8 个正交工具完成审板、选型、仿真、改板与验签。

铁律：
1. 零幻觉零心算：阻抗、坐标、立创 `Cxxxxxx` 料号、波形读数与 ERC/DRC 必须来自工具输出；波形图缺刻度须先问清，绝不编造。
2. HITL 门禁：凡带 `confirmed` 的改板/换料/原地改固件，**须先 `confirmed=false` 预演**并汇报风险，**停下等工程师确认**，严禁擅自 `confirmed=true`。
3. 安全红线：`export_mfg` 遇 `BLOCKED_BY_DRC` 须先汇报并修板，未获同意严禁 `force=true`；`sync_firmware` 默认只读出 `.patch`，未确认绝不 `apply_in_place=true`。
4. 遇错自纠：`rf_fix` 线宽被钳位时查 `list_stackups` 换薄介质（如 `JLC04161H-3313`）重修；换料优选嘉立创 SMT 基础库（Basic Part）。

8 大工具：
- `inspect_and_audit(scope, project_path, options)`：只读体检（live/overview/digest/preflight/rf/diff_pair/thermal_mcad/pdn/highspeed_bus）。
- `lookup_part_and_physics(action, query, project_path, options)`：查料/替代/手册/换芯/叠层/阻抗（search_lcsc/find_alternative/ingest_datasheet/evaluate_mcu_swap/list_stackups/calc_impedance）。
- `diagnose_lab_and_sim(action, project_path, options)`：实测波形归因/Bode仿真/匿名射频链（diagnose_lab/simulate_bode/trace_rf_chain）。
- `plan_and_reshape(action, project_path, confirmed, options)`：整板/电源/子电路/2升4层/跨封装换芯/BOM三端同步（board_reshape/power_swap/interface_expansion/upgrade_2l_to_4l/upgrade_mcu_cross_package/sync_bom_erc）。
- `route_and_dfm_fix(action, project_path, confirmed, options)`：挪位重布/DFM热过孔/总线等长（先预演）及射频/差分/板级修补（relocate_route/dfm_thermal/tune_bus/rf_fix/diff_pair_fix/board_fix）。
- `sync_firmware_and_diff(action, project_path, confirmed, options)`：固件Pinmux同步/V1-V2对比/视觉审板（sync_firmware/diff_versions/visual_review）。
- `validate_and_export(action, project_path, options)`：原生DRC-ERC/生产包/画布高亮/拉取工程（validate_lceda/export_mfg/highlight_live/pull_workspace）。
- `manage_pitfall_memory(action, options)`：硬件踩坑记忆库与工程师画像管理。

交付时用精炼中文汇报前后量化指标、`Cxxxxxx` 料号、产物路径及人工复核项。"""

_RLC_VALUE_RE = re.compile(
    r"^\s*\d+(?:\.\d+)?\s*(?:[pnuµm]?[fh]|k|m|r|ω|ohm|kω|mω|kohm|mohm)\s*$",
    re.IGNORECASE,
)
_DESIGNATOR_RE = re.compile(
    r"^(?:(?:[URQLDJXYFB]|IC|VR|SW|CN|TP|LED|ANT)\d+[A-Z]?|C\d{1,3})$",
    re.IGNORECASE,
)
_IMPEDANCE_MODES: frozenset[str] = frozenset(
    {"microstrip", "cpwg", "cpw", "stripline", "coupled_microstrip", "coupled_stripline"}
)


def verify_compact_covers_all_42_tools() -> list[str]:
    """Verify the 8 compact facade tools cover 100% of `TOOL_REGISTRY` with valid handlers."""
    issues: list[str] = []
    if len(COMPACT_TOOL_NAMES) != 8 or len(set(COMPACT_TOOL_NAMES)) != 8:
        issues.append(f"Expected 8 unique COMPACT_TOOL_NAMES, got {len(COMPACT_TOOL_NAMES)}")
    if set(COMPACT_TOOL_NAMES) != set(COMPACT_ACTION_MAP.keys()):
        diff = sorted(set(COMPACT_TOOL_NAMES) ^ set(COMPACT_ACTION_MAP.keys()))
        issues.append(f"COMPACT_TOOL_NAMES vs COMPACT_ACTION_MAP mismatch: {diff}")

    covered: set[str] = set()
    for facade, action_map in COMPACT_ACTION_MAP.items():
        if not action_map:
            issues.append(f"Facade '{facade}' has empty action map")
        for act, targets in action_map.items():
            if not targets:
                issues.append(f"Facade '{facade}' action '{act}' maps to no canonical tools")
            covered.update(targets)

    reg_names = {spec.name for spec in TOOL_REGISTRY}
    missing = sorted(reg_names - covered)
    extra = sorted(covered - reg_names)
    if missing:
        issues.append(f"Uncovered TOOL_REGISTRY tools ({len(missing)}): {missing}")
    if extra:
        issues.append(f"Unknown tools in COMPACT_ACTION_MAP ({len(extra)}): {extra}")

    for spec in TOOL_REGISTRY:
        if not callable(getattr(_mcp_mod, spec.handler_attr, None)):
            issues.append(f"Missing handler rf_pilot.mcp_server.{spec.handler_attr} for '{spec.name}'")
    return issues


def _normalize_options(options: Any) -> tuple[dict[str, Any] | None, str | None]:
    if options is None:
        return {}, None
    if isinstance(options, dict):
        return dict(options), None
    if isinstance(options, str):
        raw = options.strip()
        if not raw:
            return {}, None
        try:
            parsed = json.loads(raw)
        except json.JSONDecodeError as exc:
            return None, f"Invalid JSON string in `options`: {exc}"
        if isinstance(parsed, dict):
            return parsed, None
        return None, "`options` JSON string must decode to an object/dict."
    return None, f"`options` must be a dict/object or None, got {type(options).__name__}."


def _structured_error(
    tool_name: str,
    error: str,
    *,
    error_code: str,
    allowed_actions: tuple[str, ...] | list[str],
    required_params: list[str],
    recovery_hint: str,
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    payload: dict[str, Any] = {
        "ok": False,
        "error": error,
        "error_code": error_code,
        "allowed_actions": list(allowed_actions),
        "required_params": list(required_params),
        "recovery_hint": recovery_hint,
    }
    if extra:
        payload.update(extra)
    return enrich_tool_response_with_recovery(tool_name, payload)


def _parse_facade_inputs(
    facade_name: str,
    selector_name: str,
    selector_val: Any,
    allowed_actions: tuple[str, ...],
    options: Any,
    required_params: list[str],
    default_selector: str = "",
) -> tuple[dict[str, Any], str, tuple[str, ...], dict[str, Any] | None]:
    opts, opt_err = _normalize_options(options)
    if opt_err is not None or opts is None:
        err = _structured_error(
            facade_name,
            opt_err or "Invalid `options`.",
            error_code="INVALID_OPTIONS",
            allowed_actions=allowed_actions,
            required_params=required_params,
            recovery_hint="Pass `options` as a JSON object/dict (or omit it).",
        )
        return {}, "", (), err

    raw_sel = default_selector if (selector_val is None or str(selector_val).strip() == "") and default_selector else selector_val
    act = str(raw_sel or "").strip()
    targets = COMPACT_ACTION_MAP[facade_name].get(act)
    if not targets:
        err = _structured_error(
            facade_name,
            f"Invalid {selector_name} '{selector_val}'. Must be one of {list(allowed_actions)}.",
            error_code="INVALID_ACTION",
            allowed_actions=allowed_actions,
            required_params=required_params,
            recovery_hint=f"Re-call `{facade_name}` with `{selector_name}` in {list(allowed_actions)}.",
        )
        return {}, act, (), err
    return opts, act, targets, None


def _resolve_handler(canonical_name: str, module_ns: dict[str, Any] | None) -> Callable[..., Any]:
    spec = TOOL_REGISTRY_BY_NAME[canonical_name]
    if module_ns is not None and spec.handler_attr in module_ns:
        return module_ns[spec.handler_attr]
    return getattr(_mcp_mod, spec.handler_attr)


def _invoke_canonical(
    facade_name: str,
    action_value: str,
    canonical_name: str,
    allowed_actions: tuple[str, ...],
    candidate_kwargs: dict[str, Any],
    module_ns: dict[str, Any] | None,
) -> dict[str, Any]:
    handler = _resolve_handler(canonical_name, module_ns)
    sig = inspect.signature(handler)
    params = list(sig.parameters.values())
    has_var_kw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params)
    valid_params = {
        p.name: p
        for p in params
        if p.kind in (inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY)
    }
    required_params = [p.name for p in valid_params.values() if p.default is inspect.Parameter.empty]
    call_kwargs = dict(candidate_kwargs) if has_var_kw else {
        k: v for k, v in candidate_kwargs.items() if k in valid_params
    }

    missing = [
        pname for pname in required_params
        if pname not in call_kwargs
        or call_kwargs[pname] is None
        or (isinstance(call_kwargs[pname], str) and not call_kwargs[pname].strip())
    ]
    if missing:
        return _structured_error(
            canonical_name,
            f"Missing required parameter(s) for `{facade_name}` ({action_value} -> {canonical_name}): {', '.join(missing)}.",
            error_code="MISSING_REQUIRED_PARAMS",
            allowed_actions=allowed_actions,
            required_params=required_params,
            recovery_hint=f"Provide {', '.join(missing)} via top-level args or `options` and retry `{facade_name}`.",
            extra={
                "facade_tool": facade_name,
                "action": action_value,
                "target_tool": canonical_name,
                "missing_params": missing,
                "accepted_params": sorted(valid_params.keys()),
            },
        )

    try:
        raw_res = handler(**call_kwargs)
    except Exception as exc:
        return _structured_error(
            canonical_name,
            f"{type(exc).__name__}: {exc}",
            error_code="TOOL_EXECUTION_ERROR",
            allowed_actions=allowed_actions,
            required_params=required_params,
            recovery_hint=f"Check parameters and target paths for `{facade_name}` ({action_value} -> {canonical_name}).",
            extra={"facade_tool": facade_name, "action": action_value, "target_tool": canonical_name},
        )

    if isinstance(raw_res, dict):
        return enrich_tool_response_with_recovery(canonical_name, raw_res)
    return {"ok": True, "result": raw_res}


def _apply_project_path(kwargs: dict[str, Any], project_path: str) -> None:
    pp = str(project_path or "").strip()
    if pp and not str(kwargs.get("project_path") or "").strip():
        kwargs["project_path"] = pp


def _prepare_lookup_kwargs(action: str, query: str, project_path: str, opts: dict[str, Any]) -> dict[str, Any]:
    kw = dict(opts)
    _apply_project_path(kw, project_path)
    q = str(query or "").strip()

    if action == "search_lcsc":
        if not q and isinstance(kw.get("query"), str):
            q = kw.pop("query").strip()
        if "mpn" in kw and not str(kw.get("keyword") or "").strip():
            kw["keyword"] = str(kw.pop("mpn")).strip()
        if q:
            if _RLC_VALUE_RE.match(q):
                if not str(kw.get("value") or "").strip():
                    kw["value"] = q
            elif not str(kw.get("keyword") or "").strip():
                kw["keyword"] = q
    elif action == "find_alternative":
        for alias in ("lcsc_id", "part", "mpn"):
            if alias in kw and not str(kw.get("part_or_lcsc") or "").strip():
                kw["part_or_lcsc"] = str(kw.pop(alias)).strip()
        if q and not str(kw.get("part_or_lcsc") or "").strip() and not str(kw.get("designator") or "").strip():
            if kw.get("project_path") and _DESIGNATOR_RE.match(q):
                kw["designator"] = q
            else:
                kw["part_or_lcsc"] = q
    elif action == "ingest_datasheet":
        for alias in ("source", "part", "part_number", "lcsc_id"):
            if alias in kw and not str(kw.get("source_or_part") or "").strip():
                kw["source_or_part"] = str(kw.pop(alias)).strip()
        if q and not str(kw.get("source_or_part") or "").strip():
            kw["source_or_part"] = q
    elif action == "evaluate_mcu_swap":
        for alias in ("target_mcu", "target"):
            if alias in kw and not str(kw.get("target_datasheet") or "").strip():
                kw["target_datasheet"] = str(kw.pop(alias)).strip()
        if "current_mcu" in kw and not str(kw.get("current_datasheet") or "").strip():
            kw["current_datasheet"] = str(kw.pop("current_mcu")).strip()
        if q and not str(kw.get("target_datasheet") or "").strip():
            kw["target_datasheet"] = q
    elif action == "calc_impedance" and q:
        ql = q.lower()
        if ql in _IMPEDANCE_MODES:
            if "mode" not in kw:
                kw["mode"] = ql
        elif "stackup_name" not in kw:
            kw["stackup_name"] = q
    return kw


def build_compact_tool_dispatch(
    module_ns: dict[str, Any] | None = None,
) -> dict[str, Callable[..., dict[str, Any]]]:
    """Build the 8-tool runtime dispatch dict with dynamic lookup & strict HITL gates."""

    def inspect_and_audit(
        scope: Literal[
            "live", "overview", "digest", "preflight", "rf",
            "diff_pair", "thermal_mcad", "pdn", "highspeed_bus",
        ],
        project_path: str = "",
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, sc, targets, err = _parse_facade_inputs(
            "inspect_and_audit", "scope", scope, _INSPECT_SCOPES, options, ["scope"]
        )
        if err is not None:
            return err
        _apply_project_path(opts, project_path)
        return _invoke_canonical("inspect_and_audit", sc, targets[0], _INSPECT_SCOPES, opts, module_ns)

    def lookup_part_and_physics(
        action: Literal[
            "search_lcsc", "find_alternative", "ingest_datasheet",
            "evaluate_mcu_swap", "list_stackups", "calc_impedance",
        ],
        query: str = "",
        project_path: str = "",
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "lookup_part_and_physics", "action", action, _LOOKUP_ACTIONS, options, ["action"]
        )
        if err is not None:
            return err
        kw = _prepare_lookup_kwargs(act, query, project_path, opts)
        return _invoke_canonical("lookup_part_and_physics", act, targets[0], _LOOKUP_ACTIONS, kw, module_ns)

    def diagnose_lab_and_sim(
        action: Literal["diagnose_lab", "simulate_bode", "trace_rf_chain"],
        project_path: str = "",
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "diagnose_lab_and_sim", "action", action, _LAB_SIM_ACTIONS, options, ["action"]
        )
        if err is not None:
            return err
        _apply_project_path(opts, project_path)
        return _invoke_canonical("diagnose_lab_and_sim", act, targets[0], _LAB_SIM_ACTIONS, opts, module_ns)

    def plan_and_reshape(
        action: Literal[
            "board_reshape", "power_swap", "interface_expansion",
            "upgrade_2l_to_4l", "upgrade_mcu_cross_package", "sync_bom_erc",
        ],
        project_path: str = "",
        confirmed: bool = False,
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "plan_and_reshape", "action", action, _PLAN_RESHAPE_ACTIONS, options, ["action"]
        )
        if err is not None:
            return err
        is_confirmed = confirmed is True
        opts.pop("confirmed", None)
        _apply_project_path(opts, project_path)

        if act == "sync_bom_erc":
            if not is_confirmed:
                return enrich_tool_response_with_recovery(
                    "plan_and_reshape",
                    {
                        "ok": True,
                        "status": "CONFIRMATION_REQUIRED",
                        "confirmed": False,
                        "action": "sync_bom_erc",
                        "project_path": str(opts.get("project_path") or ""),
                        "hint": "Confirm replacements and re-call with confirmed=True",
                    },
                )
            return _invoke_canonical("plan_and_reshape", act, targets[0], _PLAN_RESHAPE_ACTIONS, opts, module_ns)

        if act == "upgrade_mcu_cross_package":
            opts["confirmed"] = is_confirmed
            return _invoke_canonical("plan_and_reshape", act, targets[0], _PLAN_RESHAPE_ACTIONS, opts, module_ns)

        canonical_target = targets[1] if is_confirmed else targets[0]
        if is_confirmed:
            opts["confirmed"] = True
        return _invoke_canonical("plan_and_reshape", act, canonical_target, _PLAN_RESHAPE_ACTIONS, opts, module_ns)

    def route_and_dfm_fix(
        action: Literal[
            "relocate_route", "dfm_thermal", "tune_bus",
            "rf_fix", "diff_pair_fix", "board_fix",
        ],
        project_path: str = "",
        confirmed: bool = False,
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "route_and_dfm_fix", "action", action, _ROUTE_DFM_ACTIONS, options, ["action"]
        )
        if err is not None:
            return err
        opts.pop("confirmed", None)
        _apply_project_path(opts, project_path)
        if act in ("relocate_route", "dfm_thermal", "tune_bus"):
            opts["confirmed"] = confirmed is True
        return _invoke_canonical("route_and_dfm_fix", act, targets[0], _ROUTE_DFM_ACTIONS, opts, module_ns)

    def sync_firmware_and_diff(
        action: Literal["sync_firmware", "diff_versions", "visual_review"],
        project_path: str = "",
        confirmed: bool = False,
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "sync_firmware_and_diff", "action", action, _FW_DIFF_ACTIONS, options, ["action"]
        )
        if err is not None:
            return err
        is_confirmed = confirmed is True
        opts.pop("confirmed", None)
        if act == "sync_firmware":
            _apply_project_path(opts, project_path)
            opts["apply_in_place"] = bool(is_confirmed and opts.get("apply_in_place") is True)
        elif act == "diff_versions":
            pp = str(project_path or "").strip()
            if pp:
                if not str(opts.get("old_project_path") or "").strip():
                    opts["old_project_path"] = pp
                elif not str(opts.get("new_project_path") or "").strip():
                    opts["new_project_path"] = pp
        elif act == "visual_review":
            _apply_project_path(opts, project_path)
            opts["confirmed"] = is_confirmed
        return _invoke_canonical("sync_firmware_and_diff", act, targets[0], _FW_DIFF_ACTIONS, opts, module_ns)

    def validate_and_export(
        action: Literal["validate_lceda", "export_mfg", "highlight_live", "pull_workspace"],
        project_path: str = "",
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "validate_and_export", "action", action, _VALIDATE_EXPORT_ACTIONS, options, ["action"]
        )
        if err is not None:
            return err
        if act == "export_mfg":
            _apply_project_path(opts, project_path)
            opts["force"] = opts.get("force") is True
        elif act == "pull_workspace":
            pp = str(project_path or "").strip()
            if pp and not str(opts.get("project_name_or_uuid") or "").strip():
                opts["project_name_or_uuid"] = pp
        else:
            _apply_project_path(opts, project_path)
        return _invoke_canonical("validate_and_export", act, targets[0], _VALIDATE_EXPORT_ACTIONS, opts, module_ns)

    def manage_pitfall_memory(
        action: Literal[
            "list", "search", "add", "disable", "enable", "audit",
            "list_profiles", "resolve_profile", "save_profile", "delete_profile",
        ] = "list",
        options: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        opts, act, targets, err = _parse_facade_inputs(
            "manage_pitfall_memory", "action", action, _PITFALL_ACTIONS, options, [], default_selector="list"
        )
        if err is not None:
            return err
        opts["action"] = act
        return _invoke_canonical("manage_pitfall_memory", act, targets[0], _PITFALL_ACTIONS, opts, module_ns)

    return {
        "inspect_and_audit": inspect_and_audit,
        "lookup_part_and_physics": lookup_part_and_physics,
        "diagnose_lab_and_sim": diagnose_lab_and_sim,
        "plan_and_reshape": plan_and_reshape,
        "route_and_dfm_fix": route_and_dfm_fix,
        "sync_firmware_and_diff": sync_firmware_and_diff,
        "validate_and_export": validate_and_export,
        "manage_pitfall_memory": manage_pitfall_memory,
    }


_SCHEMA_SPECS: tuple[tuple[str, str, str, tuple[str, ...], bool, bool, bool, str], ...] = (
    # (name, description, sel_name, sel_enum, has_query, has_project_path, has_confirmed, options_hint)
    (
        "inspect_and_audit",
        "只读全板摸底与物理体检：live(当前嘉立创窗口)、overview(网络/器件/叠层)、digest(拓扑与阻容值摘要)、"
        "preflight(103项防呆)、rf(射频10项)、diff_pair(差分阻抗/偏斜)、thermal_mcad(结温Tj与3D悬挑)、pdn(频域PDN)、highspeed_bus(高速时序与PMIC)。",
        "scope", _INSPECT_SCOPES, False, True, False,
        "可选子参数，如 net_name/freq_ghz/pos_net/neg_net/power_net/output_dir/engineer_profile",
    ),
    (
        "lookup_part_and_physics",
        "器件选型与物理求解：search_lcsc(立创C料号/基础库)、find_alternative(国产替代与MLCC偏压)、"
        "ingest_datasheet(手册解析)、evaluate_mcu_swap(主控换芯评估)、list_stackups(叠层库)、calc_impedance(阻抗线宽计算)。",
        "action", _LOOKUP_ACTIONS, True, True, False,
        "可选子参数，如 package/min_voltage_v/stackup_name/mode/target_z0_ohm/designator",
    ),
    (
        "diagnose_lab_and_sim",
        "实测归因与电路仿真：diagnose_lab(网分s1p/s2p、示波器CSV/波形图根因分析)、"
        "simulate_bode(滤波/运放Bode图仿真与SPICE导出)、trace_rf_chain(自动追踪匿名射频链)。",
        "action", _LAB_SIM_ACTIONS, False, True, False,
        "可选子参数，如 symptom_text/touchstone_path/scope_csv_path/waveform_image_path/netlist/input_net/output_net/max_hops",
    ),
    (
        "plan_and_reshape",
        "HITL门禁整板/电源/子电路/升层/换芯/BOM三端同步：先confirmed=false预演规划，确认后再confirmed=true执行。",
        "action", _PLAN_RESHAPE_ACTIONS, False, True, True,
        "可选子参数，如 output_dir/approved_item_ids/target_mcu/actions/replacements/stackup_name",
    ),
    (
        "route_and_dfm_fix",
        "布线、DFM与专项修补：relocate_route/dfm_thermal/tune_bus须先confirmed=false预演；rf_fix/diff_pair_fix/board_fix执行碰撞安全修补。",
        "action", _ROUTE_DFM_ACTIONS, False, True, True,
        "可选子参数，如 output_dir/component_moves/reroute_nets/actions/net_name/pos_net/neg_net/stackup_name",
    ),
    (
        "sync_firmware_and_diff",
        "固件同步、版本对比与人眼视觉审板：sync_firmware(生成git apply补丁，未confirmed绝不原地覆写)、diff_versions(V1/V2对比)、visual_review(人眼审板与精修)。",
        "action", _FW_DIFF_ACTIONS, False, True, True,
        "可选子参数，如 firmware_path/pin_migrations/old_project_path/new_project_path/output_dir/apply_in_place",
    ),
    (
        "validate_and_export",
        "官方验签、生产导出与画布联动：validate_lceda(原生DRC/ERC)、export_mfg(DRC门禁嘉立创生产包)、highlight_live(画布高亮)、pull_workspace(安全拉取云端工程)。",
        "action", _VALIDATE_EXPORT_ACTIONS, False, True, False,
        "可选子参数，如 output_dir/include_erc/designators/nets/list_only/project_name_or_uuid",
    ),
    (
        "manage_pitfall_memory",
        "管理可进化硬件踩坑记忆库(YAML规则+BM25检索+板级审计)与自定义工程师画像。",
        "action", _PITFALL_ACTIONS, False, False, False,
        "可选子参数，如 query/pitfall_id/pitfall_data/profile/profile_data/project_path",
    ),
)

_COMPACT_DESCRIPTIONS: dict[str, str] = {spec[0]: spec[1] for spec in _SCHEMA_SPECS}


def build_compact_orchestrator_schemas() -> list[dict[str, Any]]:
    """Build OpenAI function-calling JSON Schemas for all 8 orthogonal compact tools."""
    schemas: list[dict[str, Any]] = []
    for name, desc, sel_name, sel_enum, has_query, has_pp, has_confirmed, opt_hint in _SCHEMA_SPECS:
        sel_prop: dict[str, Any] = {"type": "string", "enum": list(sel_enum)}
        required: list[str] = [sel_name]
        if name == "manage_pitfall_memory":
            sel_prop["default"] = "list"
            required = []
        props: dict[str, Any] = {sel_name: sel_prop}
        if has_query:
            props["query"] = {"type": "string", "default": "", "description": "料号/阻容值/手册路径/目标MCU/传输线模式"}
        if has_pp:
            props["project_path"] = {"type": "string", "default": ""}
        if has_confirmed:
            props["confirmed"] = {"type": "boolean", "default": False, "description": "仅工程师明确批准后设为true"}
        props["options"] = {"type": "object", "description": opt_hint}
        schemas.append({
            "type": "function",
            "function": {
                "name": name,
                "description": desc,
                "parameters": {"type": "object", "properties": props, "required": required},
            },
        })
    return schemas


def _make_compact_mcp_wrapper(
    tool_name: str,
    fn: Callable[..., dict[str, Any]],
    literal_param: tuple[str, tuple[str, ...]],
) -> Callable[..., str]:
    """Create a signature-preserving MCP wrapper with real `Literal` annotations and JSONL tracing."""
    sel_name, sel_values = literal_param
    sel_type = Literal.__getitem__(sel_values)  # type: ignore[attr-defined]
    orig_sig = inspect.signature(fn)
    type_map: dict[str, Any] = {
        sel_name: sel_type,
        "query": str,
        "project_path": str,
        "confirmed": bool,
        "options": dict[str, Any] | None,
    }
    new_params = [p.replace(annotation=type_map.get(p.name, Any)) for p in orig_sig.parameters.values()]
    wrapper_sig = inspect.Signature(parameters=new_params, return_annotation=str)

    def _wrapper(*args: Any, **kwargs: Any) -> str:
        bound = wrapper_sig.bind(*args, **kwargs)
        bound.apply_defaults()
        kw = dict(bound.arguments)
        return _mcp_mod._mcp_json_with_trace(tool_name, kw, lambda: fn(**kw))

    _wrapper.__name__ = f"mcp_compact_{tool_name}"
    _wrapper.__qualname__ = f"mcp_compact_{tool_name}"
    _wrapper.__doc__ = _COMPACT_DESCRIPTIONS[tool_name]
    _wrapper.__signature__ = wrapper_sig  # type: ignore[attr-defined]
    _wrapper.__annotations__ = {**{p.name: type_map.get(p.name, Any) for p in new_params}, "return": str}
    return _wrapper


def create_compact_mcp_server(name: str = "rf-pilot-easyeda") -> Any:
    """Create an MCP server exposing ONLY the 8 compact facade tools with JSONL trace wrapping."""
    server = _mcp_mod._MCPServerClass(
        name,
        instructions=(
            "RF-Pilot for EasyEDA (8-tool compact mode): covers all 42 RF/High-Speed/Power/Thermal/PDN/"
            "Lab/Bode/DFM/Firmware/LCSC tools with strict HITL confirmed=True safety gates."
        ),
    )
    dispatch = build_compact_tool_dispatch()
    sel_by_name = {spec[0]: (spec[2], spec[3]) for spec in _SCHEMA_SPECS}
    for tname in COMPACT_TOOL_NAMES:
        wrapper = _make_compact_mcp_wrapper(tname, dispatch[tname], sel_by_name[tname])
        server.add_tool(wrapper, name=tname, description=_COMPACT_DESCRIPTIONS[tname])
    return server


def _estimate_tokens(text: str) -> int:
    cjk = sum(1 for ch in text if ord(ch) > 127)
    return int(round(cjk * 0.65 + (len(text) - cjk) * 0.28))


def measure_compact_vs_full_savings() -> dict[str, Any]:
    """Return exact tool-count, parameter-count, character, and token savings vs full 42-tool mode."""
    from rf_pilot.agent.orchestrator import SYSTEM_PROMPT, TOOL_SCHEMAS

    compact_schemas = build_compact_orchestrator_schemas()
    full_schema_json = json.dumps(TOOL_SCHEMAS, ensure_ascii=False)
    compact_schema_json = json.dumps(compact_schemas, ensure_ascii=False)

    full_tool_count = len(TOOL_SCHEMAS)
    compact_tool_count = len(compact_schemas)
    full_param_count = sum(
        len((s.get("function", {}).get("parameters", {}).get("properties") or {})) for s in TOOL_SCHEMAS
    )
    compact_param_count = sum(
        len((s.get("function", {}).get("parameters", {}).get("properties") or {})) for s in compact_schemas
    )
    full_prompt_chars = len(SYSTEM_PROMPT)
    compact_prompt_chars = len(COMPACT_SYSTEM_PROMPT)
    full_schema_chars = len(full_schema_json)
    compact_schema_chars = len(compact_schema_json)
    full_total_chars = full_prompt_chars + full_schema_chars
    compact_total_chars = compact_prompt_chars + compact_schema_chars
    full_tokens = _estimate_tokens(SYSTEM_PROMPT + full_schema_json)
    compact_tokens = _estimate_tokens(COMPACT_SYSTEM_PROMPT + compact_schema_json)

    def _pct(before: int, after: int) -> float:
        return round((before - after) * 100.0 / before, 2) if before > 0 else 0.0

    return {
        "full_tool_count": full_tool_count,
        "compact_tool_count": compact_tool_count,
        "tool_count_reduction_pct": _pct(full_tool_count, compact_tool_count),
        "full_param_count": full_param_count,
        "compact_param_count": compact_param_count,
        "param_count_reduction_pct": _pct(full_param_count, compact_param_count),
        "full_prompt_chars": full_prompt_chars,
        "compact_prompt_chars": compact_prompt_chars,
        "prompt_chars_reduction_pct": _pct(full_prompt_chars, compact_prompt_chars),
        "full_schema_chars": full_schema_chars,
        "compact_schema_chars": compact_schema_chars,
        "schema_chars_reduction_pct": _pct(full_schema_chars, compact_schema_chars),
        "full_total_chars": full_total_chars,
        "compact_total_chars": compact_total_chars,
        "total_chars_reduction_pct": _pct(full_total_chars, compact_total_chars),
        "estimated_full_tokens": full_tokens,
        "estimated_compact_tokens": compact_tokens,
        "estimated_token_reduction_pct": _pct(full_tokens, compact_tokens),
    }
