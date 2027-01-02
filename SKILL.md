---
name: rf-pilot-easyeda
description: >-
  Deterministic RF, High-Speed, Power/PDN, Thermal/3D-MCAD (JSON+DXF), Analog/DFM, CAM Gerber/Excellon,
  PathFinder/ARC/Specctra-Freerouting, Lab-Waveform/Bode+SPICE-Transient, Supply-Chain/Multi-Scenario,
  Bring-Up Checklist, Pitfall-Memory, Cross-Page Schematic & Firmware Pinmux copilot for EasyEDA Pro
  (.epro2/.eprj3/.epcb2/.epru) & lceda-pro (v4.1.70+).
license: MIT
---

# RF-Pilot for EasyEDA — Agent Skill (v4.6)

Equips any MCP-capable Agent host (Antigravity, Claude Code, Cursor, Trae, EasyEDA Agent) with **42 deterministic hardware engineering tools** (or **8-tool compact mode** via `RF_PILOT_TOOLSET=compact` — zero tool drift), **160+ deterministic rules**, **PathFinder / Specctra-Freerouting / 3D MCAD DXF / SPICE Transient / Supply-Chain & Bring-Up Checklist**, and **EasyEDA Pro (`lceda-pro v4.1.70+`) native ERC/DRC closed-loop verification**.

> **Zero Hallucination Principle**: Never hand-calculate impedance, DC-bias derating, thermal resistance, PDN anti-resonance, or PCB coordinates. Always delegate physics, geometry, simulation, CAM, and V3 mutations to deterministic MCP tools.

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
| Audit open EasyEDA window | `inspect_active_easyeda` *(embeds `review_packet`)* | `apply_board_fix` / `execute_board_reshape` |
| Pull cloud/team project | `pull_workspace_project(list_only=True)` | `pull_workspace_project(project_name_or_uuid=...)` |
| Full board audit / supply-chain & MCAD | `preflight_check(audit_board_mode=True, report_output_path=...)` | `plan_board_reshape(compare_scenarios=True)` → `execute_board_reshape` |
| Whole-board revision, 3-scenario tradeoff, mounting holes, 0-via GND grid, ±rail protection, `R_iso`, Basic cost-down, `rewire_component_pins` | `plan_board_reshape(compare_scenarios=True, mcad_constraints=...)` | `execute_board_reshape(confirmed=True)` *(auto-emits `BRINGUP_CHECKLIST.md`)* |
| Single 50Ω RF or 90/100Ω diff-pair | `diagnose_rf_pcb` / `diagnose_diff_pair` | `apply_rf_fix` / `apply_diff_pair_fix` |
| Swap MCU (same/cross-pkg) | `ingest_mcu_datasheet` → `evaluate_mcu_swap` | `upgrade_mcu_cross_package(confirmed=True)` |
| Swap regulator (`LDO ↔ Buck/Boost`) | `plan_power_topology_swap` | `execute_power_topology_swap(confirmed=True)` |
| Add peripheral / Chinese modular schematic fanout | `search_lcsc_part` → `plan_interface_expansion` | `execute_interface_expansion(confirmed=True)` |
| Move parts, 45°/ARC A*, PathFinder, Specctra/Freerouting, `declarative_plan` & MCAD keepout | `relocate_and_route_pcb(confirmed=False, routing_strategy="auto"\|"pathfinder"\|"freerouting", mcad_constraints=...)` | `relocate_and_route_pcb(confirmed=True)` |
| Upgrade 2L → 4L stackup | `plan_2layer_to_4layer_upgrade` | `execute_2layer_to_4layer_upgrade(confirmed=True)` |
| 6–8L SoC bus timing, plane-web budget & PMIC/BGA | `audit_highspeed_bus_and_pmic` | `tune_bus_group_delay(confirmed=True, corner_style="45"\|"arc")` |
| Visual/aesthetic + CAM mask-vs-silk / flipped bottom view | `visual_board_review(confirmed=False, include_cam_views=True)` | `visual_board_review(auto_refine=True, confirmed=True)` |
| Compare V1 vs V2 revisions | `diff_project_versions` | *(read-only comparator)* |
| Substitute part / MLCC DC-bias | `find_alternative_part` | `sync_bom_and_run_erc` |
| Thermal `T_J` (incl. MOSFET/IGBT) / 3D MCAD (JSON/DXF) / PDN | `audit_thermal_and_mcad(mcad_constraints=...)` / `analyze_pdn_impedance` | `plan_board_reshape` → `execute_board_reshape` |
| Firmware `.ioc`/`.dts`/`pins.h` sync | `sync_firmware_pinmux(apply_in_place=False)` | `git apply pinmux_diff.patch` or `apply_in_place=True` |
| Pitfall memory & custom profiles | `manage_pitfall_memory(action="search"/"list_profiles")` | `manage_pitfall_memory(action="add"/"save_profile")` |
| Lab waveform / VNA / Bode & SPICE Transient (`inrush`/`reverse`/`load_step`) | `diagnose_lab_symptom` / `simulate_circuit_bode(include_transient=True)` | `plan_board_reshape` → `execute_board_reshape` |
| Antipads, thermal vias, relief & silk | `apply_dfm_and_thermal_fix(confirmed=False)` | `apply_dfm_and_thermal_fix(confirmed=True)` |
| Export JLCPCB Gerber + CAM copper audit + `BRINGUP_CHECKLIST.md` | `export_manufacturing_pack(run_cam_audit=True, include_bringup_checklist=True)` | *(DRC-gated; never pass `force=True` unapproved)* |

## Two-Track Review & Default Filtered 3-Column Delivery

1. **Track 1 — Deterministic Baseline & Auto-Draft Archive**: Run `inspect_active_easyeda` or `preflight_check(audit_board_mode=True, report_output_path=...)` / `rf-pilot audit-board` (`.epro2/.eprj3/.epru/.epcb2`). Unfiltered Track-1 telemetry archives to `_raw_track1_draft.json` (`raw_draft_path`). Includes 4-tier passive parsing + DNP exclusion, JLCPCB `2L/4L/6L+` Via-vs-PTH truth table, galvanic isolation whitelist (isolated `GND`/`PGND` → `INFO`), diode `SMA (DO-214AC)` RF exclusion, same-rail capacitor voltage cliff, multi-label same-wire classification, `SCH↔PCB` parity, and v4.5 layout quality checks.
2. **Track 2 — First-Principles Verification**: Inspect `review_packet` (`board_physical_vitals`, `raw_anomaly_radar`, `board_engineering_profile`, `active_device_topology`, `power_and_analog_loops`, `spatial_passive_placement_matrix`) and PNG/CAM views. Every P0 requires concrete netlist/geometry/simulation/JLCPCB truth evidence; drop unverified hunches.
3. **Default Filtered 3-Column Formal Report (审板默认直接交付)**: Deliver the AI-verified, false-positive-filtered 3-column formal report on the first reply (`.md` + dark `.html` when `report_output_path` is set) without waiting for the user to ask:
   - **栏一：必改硬伤（P0）** — verified physical/manufacturing/netlist defects.
   - **栏二：物理特征核对（请工程师确认）** — tool-verified facts whose intent depends on system design (isolated ground boundaries, multi-label wires, topology choices).
   - **栏三：工艺与防呆优化建议（P2）+ 板卡画像主动改版建议** — DFM/silkscreen/decap polish + `plan_board_reshape` upgrades.
4. **Plan, HITL Gate & Execute (Zero New Tools — 42/8 Parity)**:
   - `plan_board_reshape` auto-surfaces `fix_broken_mounting_holes`, 0-via `gnd_stitching` grid, positive/negative `power_rail_protection`, `opamp_r_iso`, and authorized `rewire_component_pins` (`pin_rewire_ops` under `mutation_guard`).
   - **v4.6 Capabilities (Zero New Tools — 42/8 Parity)**: `audit_board(include_supply_chain=True, mcad_constraints=...)` adds honest offline/optional DigiKey+Mouser supply-chain risk, 5/50/500/1000 tiered costing, and safety-guarded passive consolidation; `plan_board_reshape(compare_scenarios=True)` compares Conservative / Cost-Optimized / High-Reliability scenarios; `execute_board_reshape` & `export_manufacturing_pack` auto-emit staged `BRINGUP_CHECKLIST.md`; `relocate_and_route_pcb` supports `routing_strategy="pathfinder"|"freerouting"` (Specctra `.dsn/.ses` + auto-fallback) and per-component Z-height/side JSON+DXF `mcad_constraints`; `simulate_circuit_bode(include_transient=True)` runs `ngspice` or built-in nonlinear MNA transient checks (`startup_inrush` / `reverse_polarity` / `load_step`).
   - Present `P0/P1/P2/MANUAL_REVIEW` + `plan_hash`, **pause for approval**, then execute with literal `confirmed=True` (guarded by `mutation_guard`, `self_heal.py`, `live_tx_guard` CommandGroup/dual-hash lock, and `lceda-pro` ERC/DRC).

## Non-Negotiable Safety Iron Rules

- **Strict Confirmation Gate**: NEVER pass `confirmed=True` without explicit user approval on HITL mutating tools.
- **Honest Limits & Evidence**: Never guess schematic wiring from blurry thumbnails, never invent waveform units (`needs_scale_confirmation=True`) or offline stock (`unverified_offline`), never pass `force=True` unapproved on `BLOCKED_BY_DRC`, and always bind matching `live_session_id` on live writes.

## Progressive Reference Docs (Load On Demand)

- **Complete 42-Tool & CLI Catalog**: [references/tools_catalog.md](references/tools_catalog.md)
- **160+ Deterministic Rules, v4.5 CAM/ARC/Isolation & Physics Models**: [references/rules_and_physics.md](references/rules_and_physics.md)
- **Step-by-Step Engineering Playbooks**: [references/workflows.md](references/workflows.md)
- **Plain-Chinese Engineer Prompt Templates**: [docs/ENGINEER_PROMPTS.md](docs/ENGINEER_PROMPTS.md)
