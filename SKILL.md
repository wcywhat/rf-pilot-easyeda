---
name: rf-pilot-easyeda
description: >-
  Deterministic RF, High-Speed, Power/PDN, Thermal/3D-MCAD, Analog/DFM, Lab-Waveform/Bode-Sim,
  Pitfall-Memory, Cross-Page Schematic, Supply-Chain & Firmware Pinmux engineering copilot for
  EasyEDA Pro (.epro2/.eprj3/.epcb2/.epru) and live lceda-pro (v4.1.70+) closed-loop ERC/DRC sign-off.
  Use whenever auditing, debugging, diagnosing lab waveforms, simulating Bode curves, redesigning,
  swapping MCUs/regulators, expanding sub-circuits, fixing antipads/thermal vias/DFM, verifying
  PDN/thermal/MCAD/firmware pinmux, or exporting JLCPCB manufacturing packs on EasyEDA projects.
license: MIT
---

# RF-Pilot for EasyEDA — Agent Skill

Equips any MCP-capable Agent host (Google Antigravity, Claude Code, Cursor, Trae, or EasyEDA's official Agent) with **42 deterministic hardware engineering tools** (or **8-tool compact mode** via `RF_PILOT_TOOLSET=compact` — zero tool drift), **154+ deterministic rules**, and **EasyEDA Pro (`lceda-pro v4.1.70+`) native ERC/DRC closed-loop verification**.

> **Zero Hallucination Principle**: Never hand-calculate microstrip/differential impedance, DC-bias derating, thermal resistance, PDN anti-resonance, or PCB coordinates. Always delegate physics, geometry, simulation, and V3 file mutations to deterministic MCP tools.

## MCP Server Configuration

```json
{
  "mcpServers": {
    "rf-pilot-easyeda": {
      "command": "<repo>/.venv/Scripts/python.exe",
      "args": ["-m", "rf_pilot.cli", "mcp"],
      "env": { "PYTHONPATH": "<repo>/src", "RF_PILOT_TOOLSET": "compact" }
    }
  }
}
```
*(Omit `RF_PILOT_TOOLSET` for the full 42-tool surface; set `"compact"` for the low-token 8-tool surface.)*

## Intent Decision Router (Pick the First Tool Fast)

| User Intent | First Read-Only Tool | Confirmation-Gated Execution Tool |
| :--- | :--- | :--- |
| Audit currently open EasyEDA window | `inspect_active_easyeda` *(embeds `review_packet`)* | `apply_board_fix` / `execute_board_reshape` |
| Pull cloud/team project from EasyEDA | `pull_workspace_project(list_only=True)` | `pull_workspace_project(project_name_or_uuid=...)` |
| Full board health check / bring-up audit | `preflight_check` *(`audit_board_mode=True`, `report_output_path`)* + `extract_circuit_digest` | `plan_board_reshape` → `execute_board_reshape` |
| Whole-board revision, mounting holes, 0-via GND grid, ±rail protection, op-amp `R_iso`, Basic-Part cost-down, GPIO, or authorized `rewire_component_pins` | `plan_board_reshape` *(auto-surfaces v4.5 ops + `pin_rewire_ops` / `upgrade_requests`)* | `execute_board_reshape(confirmed=True)` |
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
| Thermal `T_J` / 3D overhang / 10kHz–500MHz PDN | `audit_thermal_and_mcad` / `analyze_pdn_impedance` | `plan_board_reshape` → `execute_board_reshape` |
| Firmware `.ioc`/`.dts`/`pins.h` AF & DMA sync | `sync_firmware_pinmux(apply_in_place=False)` | `git apply pinmux_diff.patch` or `apply_in_place=True` |
| Evolvable pitfall memory & custom engineer profiles | `manage_pitfall_memory(action="search"/"list_profiles")` | `manage_pitfall_memory(action="add"/"save_profile")` |
| Lab waveform / VNA `.s1p/.s2p` / Bode & SPICE `.cir` | `diagnose_lab_symptom` / `simulate_circuit_bode` | `plan_board_reshape` → `execute_board_reshape` |
| RF antipads, thermal vias, SMD thermal relief & silkscreen | `apply_dfm_and_thermal_fix(confirmed=False)` | `apply_dfm_and_thermal_fix(confirmed=True)` |
| Export JLCPCB Gerber + BOM + CPL (+ 3D STEP) | `export_manufacturing_pack` | *(DRC-gated; never pass `force=True` unapproved)* |

## Two-Track First-Principles Design Review & Default 3-Column Delivery

1. **Track 1 — Deterministic Baseline & Auto-Draft Archival**: Start with `inspect_active_easyeda` or `preflight_check(audit_board_mode=True, report_output_path=...)` / `rf-pilot audit-board` + `extract_circuit_digest` (`.epro2/.eprj3/.epru/.epcb2`). Unfiltered Track-1 raw draft telemetry is automatically archived to temp/`_raw_track1_draft.json` (`raw_draft_path`) for traceability without cluttering the user-facing deliverable. Enforces 4-tier passive parsing, word-boundary DNP exclusion, JLCPCB `2L/4L/6L+` Via-vs-PTH checks, and `SCH↔PCB` parity.
2. **Track 2 — First-Principles Cross-Verification**: Inspect `review_packet` (`active_device_topology`, `power_and_analog_loops`, `spatial_passive_placement_matrix`, `board_physical_vitals`, `raw_anomaly_radar`, `board_engineering_profile`, `pitfall_hints`) and PNGs across 5 dimensions (① power driver/load roles, ② analog/feedback stability & `R_iso`, ③ decoupling proximity, ④ pinout & strapping, ⑤ protection & testability). Back every candidate issue with netlist/mm/JLCPCB truth evidence or `simulate_circuit_bode`, and drop unverified hunches.
3. **Default Filtered Three-Column Formal Report Delivery (审板默认直接交付过滤后三栏正式报告)**:
   - On EVERY board audit, directly deliver the AI-cross-verified, false-positive-filtered **Three-Column Formal Report** (`.md` + dark `.html` when `report_output_path` is set, plus clean chat summary) on the first reply — **never wait for the user to ask "给我出个报告"**:
     - **栏一：必改硬伤（P0 Confirmed Hard Defects）** — backed by netlist/physics/JLCPCB truth evidence.
     - **栏二：物理特征核对（请工程师确认是否刻意设计）** — objective tool facts whose intent depends on system design (isolated grounds `INFO`, multi-label wires, filter/gain topology choices).
     - **栏三：工艺与防呆优化建议（P2）+ 贴合板卡画像的主动改版建议** — DFM/silkscreen/decap polish plus tailored `board_engineering_profile` & `plan_board_reshape` upgrades.
4. **Plan & HITL Gate (v4.5 Universal Executors Under Existing 42/8 Tools)**:
   - `plan_board_reshape` auto-surfaces v4.5 executors with **zero new top-level tools**: `fix_broken_mounting_holes` (`P0_CRITICAL`), 0-via `gnd_stitching` 7.5 mm grid (`P1_RECOMMENDED`), positive `power_rail_protection` (PMOS + LED + ferrite + `0Ω` debug) & negative `neg_power_rail_protection` (NMOS/Schottky + ferrite + `0Ω` debug), op-amp `opamp_r_iso`, and explicit authorized `rewire_component_pins` (`[designator, pin, from_net -> to_net]` via `upgrade_requests` / `pin_rewire_ops` under `mutation_guard`).
   - Present `P0/P1/P2/MANUAL_REVIEW`, `plan_hash`, and honest limits, then **wait for explicit approval**.
5. **Execute & Verify**: Pass literal `confirmed=True` (+ `expected_plan_hash`/`live_session_id`). Mutating tools run `mutation_guard` + `self_heal.py` + `validate_with_lceda`; report quantified metrics, LCSC `Cxxxxxx` parts, PNG/report paths, and `remaining_findings`.

## Non-Negotiable Safety Iron Rules

- **Strict Confirmation Gate**: NEVER pass `confirmed=True` without explicit user approval on HITL tools (`execute_board_reshape`, `relocate_and_route_pcb`, `upgrade_mcu_cross_package`, `execute_power_topology_swap`, `execute_interface_expansion`, `execute_2layer_to_4layer_upgrade`, `tune_bus_group_delay`, `visual_board_review`, `apply_dfm_and_thermal_fix`).
- **Waveform & Pricing Honesty**: Never invent mV/MHz scales when `needs_scale_confirmation=True`, nor fabricate stock when `stock_status="unverified_offline"`.
- **Manufacturing & Live Canvas Safety**: Never pass `force=True` to `export_manufacturing_pack` unapproved on `BLOCKED_BY_DRC`; always bind matching `live_session_id` on live writes; report `NOT_APPLIED` errors honestly without claiming partial writes.
- **Honest Physical Boundaries**: Never pretend to auto-route 500-part 8-layer BGA/DDR4 fanouts, multiphase/PMIC/AC-DC power stages, or `dropped_unmodeled_peripherals`.

## Progressive Reference Docs (Load On Demand)

- **Complete 42-Tool & CLI Catalog**: [references/tools_catalog.md](references/tools_catalog.md)
- **154+ Deterministic Preflight, Wave-2/4/4.4, Team Rules & Physics Formulas**: [references/rules_and_physics.md](references/rules_and_physics.md)
- **Step-by-Step Playbooks (RF, HITL Reshape, MCU Swap, Wave-2/4, 8L SoC)**: [references/workflows.md](references/workflows.md)
- **Plain-Chinese Engineer Prompt Templates**: [docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md)
