---
name: rf-pilot-easyeda
description: >-
  Deterministic RF, High-Speed, Power/PDN, Thermal/3D-MCAD, Analog/DFM, Lab-Waveform/Bode-Sim,
  Pitfall-Memory, Cross-Page Schematic, Supply-Chain & Firmware Pinmux engineering copilot for
  EasyEDA Pro (.eprj3/.epcb2/.epru) and live lceda-pro (v4.1.70+) closed-loop ERC/DRC sign-off.
  Use whenever auditing, debugging, diagnosing lab waveforms, simulating Bode curves, redesigning,
  swapping MCUs/regulators, expanding sub-circuits, fixing antipads/thermal vias/DFM, verifying
  PDN/thermal/MCAD/firmware pinmux, or exporting JLCPCB manufacturing packs on EasyEDA projects.
license: MIT
---

# RF-Pilot for EasyEDA — Agent Skill

Equips any MCP-capable Agent host (Google Antigravity, Claude Code, Cursor, Trae, or EasyEDA's official Agent) with **42 deterministic hardware engineering tools**, **113 preflight, analog/DFM, pitfall-memory & team rules (119 total with PDN & firmware)**, and **EasyEDA Pro (`lceda-pro v4.1.70+`) native ERC/DRC closed-loop verification**.

> **Zero Hallucination Principle**: Never hand-calculate microstrip/differential impedance, DC-bias derating, thermal resistance, PDN anti-resonance, or PCB coordinates. Always delegate physics, geometry, and V3 file mutations to the deterministic MCP tools.

## MCP Server Configuration

```json
{
  "mcpServers": {
    "rf-pilot-easyeda": {
      "command": "<repo>/.venv/Scripts/python.exe",
      "args": ["-m", "rf_pilot.cli", "mcp"],
      "env": { "PYTHONPATH": "<repo>/src" }
    }
  }
}
```

## Intent Decision Router (Pick the First Tool Fast)

| User Intent | First Read-Only Tool | Confirmation-Gated Execution Tool |
| :--- | :--- | :--- |
| Audit currently open EasyEDA window | `inspect_active_easyeda` | `apply_board_fix` / `execute_board_reshape` |
| Pull cloud/team project from EasyEDA | `pull_workspace_project(list_only=True)` | `pull_workspace_project(project_name_or_uuid=...)` |
| Full board health check / bring-up audit | `preflight_check` (+ `extract_circuit_digest`) | `plan_board_reshape` → `execute_board_reshape` |
| Whole-board revision / Basic-Part cost-down / power / GPIO | `plan_board_reshape` | `execute_board_reshape(confirmed=True)` |
| Single RF trace (50Ω) or diff-pair (90Ω/100Ω) tune | `diagnose_rf_pcb` / `diagnose_diff_pair` | `apply_rf_fix` / `apply_diff_pair_fix` |
| Swap MCU (same-pkg or cross-pkg / frozen islands) | `ingest_mcu_datasheet` → `evaluate_mcu_swap` | `upgrade_mcu_cross_package(confirmed=True)` |
| Swap regulator (`LDO ↔ Buck/Boost DCDC`) | `plan_power_topology_swap` | `execute_power_topology_swap(confirmed=True)` |
| Add any peripheral (OLED/LED/sensor/CAN/ESD) | `search_lcsc_part` → `plan_interface_expansion` | `execute_interface_expansion(confirmed=True)` |
| Move parts + custom 45° multi-layer A* routing | `relocate_and_route_pcb(confirmed=False)` | `relocate_and_route_pcb(confirmed=True)` |
| Upgrade 2-layer PCB → 4-layer stackup | `plan_2layer_to_4layer_upgrade` | `execute_2layer_to_4layer_upgrade(confirmed=True)` |
| 6–8L Linux SoC bus timing (ps) & PMIC/BGA audit | `audit_highspeed_bus_and_pmic` | `tune_bus_group_delay(confirmed=True)` |
| Visual/aesthetic silkscreen & label inspection | `visual_board_review(confirmed=False)` | `visual_board_review(auto_refine=True, confirmed=True)` |
| Compare V1 vs V2 revisions (BOM/pins/traces/risk) | `diff_project_versions` | *(read-only comparator)* |
| Substitute part / MLCC DC-bias derating check | `find_alternative_part` | `sync_bom_and_run_erc` |
| Thermal junction `T_J` / anchors / 3D overhang | `audit_thermal_and_mcad` | *(feeds layout & expansion guards)* |
| 10 kHz–500 MHz PDN target impedance & spikes | `analyze_pdn_impedance` | `plan_board_reshape` / `execute_board_reshape` |
| Firmware `.ioc`/`.dts`/`pins.h` AF & DMA sync | `sync_firmware_pinmux(apply_in_place=False)` | `git apply pinmux_diff.patch` or `apply_in_place=True` |
| Evolvable pitfall memory & custom engineer profiles | `manage_pitfall_memory(action="search"/"list_profiles")` | `manage_pitfall_memory(action="add"/"save_profile")` |
| Lab waveform / VNA `.s1p/.s2p` / scope CSV attribution | `diagnose_lab_symptom` | `plan_board_reshape` → `execute_board_reshape` |
| Filter / op-amp Before vs After Bode & SPICE `.cir` | `simulate_circuit_bode` | *(read-only MNA + optional `ngspice`)* |
| RF antipads, thermal via arrays, SMD thermal relief & silkscreen | `apply_dfm_and_thermal_fix(confirmed=False)` | `apply_dfm_and_thermal_fix(confirmed=True)` |
| Export JLCPCB Gerber + BOM + CPL (+ 3D STEP) | `export_manufacturing_pack` | *(DRC-gated; never pass `force=True` unapproved)* |

## Core 5-Step Workflow

1. **Inspect & Discover (Read-Only)**: Start with `inspect_active_easyeda` (if no path given) or `inspect_project` + `preflight_check`. Use `trace_rf_chain` if RF nets are anonymous (e.g. `$23N14149`). Respect any project-level `rfpilot.rules.yaml` automatically loaded by `preflight_check` and `BoardConstraintSet`.
2. **Never Guess Stackup or `Vref`**: If `stackup_resolution.source == "inferred_fallback"`, confirm the stackup via `list_stackups()`. If a regulator returns `NEEDS_VREF_CONFIRMATION`, stop and ask the engineer.
3. **Plan & Explain in Plain Language (HITL Gate)**: For board-wide changes, call `plan_*` or pass `confirmed=False`, present `P0_CRITICAL` / `P1_RECOMMENDED` / `P2_OPTIMIZE` / `MANUAL_REVIEW` items, `plan_hash`, adjustable parameters, and honest boundaries, then **stop and wait for explicit approval**.
4. **Execute & Self-Heal**: After approval, pass literal `confirmed=True` (plus matching `expected_plan_hash` / `live_session_id`). Every PCB-mutating engine automatically runs the unified `self_heal.py` quality gate (offline fast repair + optional `lceda-pro` repour & native DRC). On tight RF channels (`width_clamped_segments`), autonomously switch to a thinner prepreg stackup (e.g. `JLC04161H-3313`) and retry.
5. **Verify & Deliver**: Run `validate_with_lceda` when EasyEDA Pro is installed; report quantified before/after metrics, LCSC `Cxxxxxx` parts, `report_*.html` / PNG / `ECO.md` / `board_pins.h` paths, and any honest `remaining_findings`.

## Non-Negotiable Safety Iron Rules

- **Strict Confirmation Gate**: NEVER pass `confirmed=True` without explicit user confirmation on HITL tools (`execute_board_reshape`, `relocate_and_route_pcb`, `upgrade_mcu_cross_package`, `execute_power_topology_swap`, `execute_interface_expansion`, `execute_2layer_to_4layer_upgrade`, `tune_bus_group_delay`, `visual_board_review`, `apply_dfm_and_thermal_fix`).
- **Waveform & Pricing Honesty**: When `diagnose_lab_symptom` analyzes an uncalibrated screenshot (`needs_scale_confirmation=True`), NEVER invent absolute mV/MHz numbers; when `lcsc_pricing` runs offline (`stock_status="unverified_offline"`), NEVER fabricate live inventory counts.
- **Manufacturing Pack Gate**: NEVER pass `force=True` to `export_manufacturing_pack` on your own when `BLOCKED_BY_DRC` is returned, and never claim Gerbers exist when `gerber_exported` is false.
- **Live Canvas Safety**: Always bind matching `live_session_id` on live writes; pre-edit `.epru` backups are automatic and partial failures abort without `save()`.
- **All-or-Nothing Sub-Circuits**: If `execute_interface_expansion` returns `NOT_APPLIED`, report `error` honestly — never claim a partial board was written.
- **Honest Physical Boundaries**: Never pretend to auto-route 500-part 8-layer BGA/DDR4 fanouts, multiphase/PMIC/AC-DC power stages, or unmodeled peripherals (`dropped_unmodeled_peripherals` must be disclosed).

## Progressive Reference Docs (Load On Demand)

Read only the specific reference file needed for the current task to minimize token usage:
- **Complete 42-Tool & CLI Catalog**: [references/tools_catalog.md](references/tools_catalog.md)
- **113+ Preflight, Wave-2/4, Team Rules & Physics Formulas**: [references/rules_and_physics.md](references/rules_and_physics.md)
- **Step-by-Step Playbooks (RF, HITL Reshape, MCU Swap, Wave-2/4, 8L SoC)**: [references/workflows.md](references/workflows.md)
- **Plain-Chinese Engineer Prompt Templates**: [docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md)
