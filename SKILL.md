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

Equips any MCP-capable Agent host (Google Antigravity, Claude Code, Cursor, Trae, or EasyEDA's official Agent) with **42 deterministic hardware engineering tools** (or **8-tool compact mode** via `RF_PILOT_TOOLSET=compact`), **154 deterministic rules**, and **EasyEDA Pro (`lceda-pro v4.1.70+`) native ERC/DRC closed-loop verification**.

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
| Full board health check / bring-up audit | `preflight_check` *(`audit_board_mode`, `report_output_path`)* + `extract_circuit_digest` | `plan_board_reshape` → `execute_board_reshape` |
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
| Thermal `T_J` / 3D overhang / 10kHz–500MHz PDN | `audit_thermal_and_mcad` / `analyze_pdn_impedance` | `plan_board_reshape` → `execute_board_reshape` |
| Firmware `.ioc`/`.dts`/`pins.h` AF & DMA sync | `sync_firmware_pinmux(apply_in_place=False)` | `git apply pinmux_diff.patch` or `apply_in_place=True` |
| Evolvable pitfall memory & custom engineer profiles | `manage_pitfall_memory(action="search"/"list_profiles")` | `manage_pitfall_memory(action="add"/"save_profile")` |
| Lab waveform / VNA `.s1p/.s2p` / Bode & SPICE `.cir` | `diagnose_lab_symptom` / `simulate_circuit_bode` | `plan_board_reshape` → `execute_board_reshape` |
| RF antipads, thermal vias, SMD thermal relief & silkscreen | `apply_dfm_and_thermal_fix(confirmed=False)` | `apply_dfm_and_thermal_fix(confirmed=True)` |
| Export JLCPCB Gerber + BOM + CPL (+ 3D STEP) | `export_manufacturing_pack` | *(DRC-gated; never pass `force=True` unapproved)* |

## Two-Track First-Principles Design Review & Execution Workflow

1. **Track 1 — Deterministic Baseline**: Start with `inspect_active_easyeda` or `preflight_check(audit_board_mode=True, report_output_path=...)` / `rf-pilot audit-board` + `extract_circuit_digest` (`.epro2/.eprj3/.epru/.epcb2`). Enforces 4-tier passive parsing (`passive_value_parser.py`), word-boundary DNP exclusion, JLCPCB `2L/4L/6L+` Via-vs-PTH checks (`jlcpcb_capabilities.yaml`), and `SCH↔PCB` parity (`SCH_PCB_NETLIST_MISMATCH`). Use `trace_rf_chain` for anonymous RF nets (`$23N...`), honor `rfpilot.rules.yaml`, and confirm `inferred_fallback` stackups via `list_stackups()`.
2. **Track 2 — First-Principles Review**: Inspect `review_packet` (`active_device_topology`, `power_and_analog_loops`, `spatial_passive_placement_matrix`, `board_physical_vitals`, `raw_anomaly_radar`, `board_engineering_profile`, `pitfall_hints`) and PNGs across 5 dimensions:
   - **① Power & Driver/Load Roles**: Verify true drivers vs loads/headers, dropout, ratings, and return paths.
   - **② Analog/Feedback Stability**: Check `direct_capacitance_uf`, `has_series_isolation_resistor`, and Class-B deadbands.
   - **③ Decoupling Proximity**: Check `nearest_active_ic_pin`, `nearest_header_or_conn`, and `distant_headers_over_10mm`.
   - **④ Pinout & Strapping**: Verify package pinouts (`pitfall_hints`), polarity, and `EN`/`NRST`/`BOOT`/`VREF` strapping.
   - **⑤ Protection & Testability**: Check reverse-polarity, ESD/TVS placement, connector mechanics, and GND return access.
3. **Anti-Hallucination Gate**: Back every Track 2 finding with `review_packet` pin/mm evidence or `simulate_circuit_bode` before reporting; save reusable lessons via `manage_pitfall_memory(action="add")`.
4. **Plan & HITL Gate**: For board edits, run `plan_*` or `confirmed=False`, present `P0/P1/P2/MANUAL_REVIEW`, `plan_hash`, and honest limits, then **wait for explicit approval**.
5. **Execute & Verify**: Pass literal `confirmed=True` (+ `expected_plan_hash`/`live_session_id`). Mutating tools run `self_heal.py` + `validate_with_lceda`; report quantified metrics, LCSC `Cxxxxxx` parts, PNG/report paths, and `remaining_findings`.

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
