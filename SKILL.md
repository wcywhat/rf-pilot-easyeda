---
name: rf-pilot-easyeda
description: >-
  RF/High-Speed PCB electromagnetic-aware diagnosis, collision-safe .eprj3 optimization,
  and official EasyEDA Pro (lceda-pro v4.1.70+) repour & native DRC closed-loop skill.
  Use when checking or optimizing RF/antenna/high-speed traces (50Ω/90Ω impedance,
  reference GND splits, 90° corners, lambda/20 GND stitching vias, antenna keepout,
  3W/3H crosstalk, stubs, return-path vias) on EasyEDA Pro .eprj3 projects.
license: MIT
---

# RF-Pilot for EasyEDA — Agent Skill

This skill equips any MCP-capable Agent host (Google Antigravity, Claude Code, Cursor, Trae, or JLCEDA's official Agent) with deterministic RF physics & EasyEDA `.eprj3` optimization tools.

## MCP Server Configuration

```json
{
  "mcpServers": {
    "rf-pilot-easyeda": {
      "command": "<repo>/.venv/Scripts/python.exe",
      "args": ["-m", "rf_pilot.cli", "mcp"],
      "env": {
        "PYTHONPATH": "<repo>/src"
      }
    }
  }
}
```

## MCP Tools Provided (`rf-pilot-easyeda` — 21 Tools)

- `plan_board_reshape`: Strictly read-only whole-board audit + tiered Human-in-the-Loop (HITL) reshape proposal across 60+ preflight checks (73 deterministic rule codes), JLCPCB Basic Library cost-down (Scenario A), power supply upgrade (Scenario B), safe GPIO auto-remapping (Scenario C, including STM32 SWD/BOOT0/JTAG/PC13~15 rules), and optional datasheet-driven MCU swap evaluation (`target_mcu_datasheet`, `current_mcu_datasheet`, `mcu_designator`). Outputs `P0_CRITICAL`, `P1_RECOMMENDED`, `P2_OPTIMIZE`, and `MANUAL_REVIEW` items, `plan_hash`, `source_fingerprint`, `mcu_swap_summary`, `reshape_plan.json`, `reshape_plan.md`, and interactive `report_reshape_plan.html` without mutating any design files or open EasyEDA tabs.
- `execute_board_reshape`: Confirmation-gated whole-board reshape executor across Schematic (`.esch2`/`SCH_PAGE` primitive add/wire/pin-remap/attr), PCB (geometry widening/vias/keepout, `LAYER_PHYS` stackup write-back, `POUR` copper polygon reshaping with stale `POURED` cleanup, `PAD_NET` + trace rerouting, and dynamic `plan_added_passive_auto_connections` placing decoupling/`VCAP` caps with collision-free `auto_lines` + `NORMAL` `auto_vias` for `Connection Error = 0` or honest `eco_warnings` fallback when sealed), `bom_jlcpcb_smt.csv`, `board_pins.h`, `ECO.md`, `report_reshape_result.html`, second-pass MCU swap convergence verification (`post_swap_verification`), and optional native EasyEDA `ERC + Repour + DRC` + live EasyEDA sync (exact `(pcb_x, pcb_y, angle, layer_id)` placement, `[0, 90, 180, 270]` pad orientation check, pre-edit `.epru` backup, and abort-without-save on failure). **Hard Gate**: refuses mutation (`CONFIRMATION_REQUIRED`) unless `confirmed=True` (literal boolean) is explicitly provided, and enforces `PLAN_HASH_MISMATCH`, `STALE_SOURCE_MISMATCH`, and `LIVE_SESSION_MISMATCH` guards.
- `ingest_mcu_datasheet`: Parse a local MCU datasheet (`.pdf`/`.md`/`.txt`/`.json`) or built-in verified part number (e.g., `STM32F103C8T6`, `STM32F411CEU6`, `STM32G431CBT6`, `STM32H750VBT6`, `ESP32-S3-WROOM-1-N16R8`) into a citation-backed `McuDatasheetProfile` (VDD range, peak current, pinmux, 5V-tolerant `FT` vs non-FT pins, `VCAP` requirements, crystal `C_L`, and high-speed `tr`/`fmax`/insertion-loss budget).
- `evaluate_mcu_swap`: Compare the current board's MCU against a target MCU datasheet to compute high-speed critical length `L_crit` shortening, dB insertion loss, timing skew, `5V` non-FT burn hazards, `VCAP` capacitor/pin collision requirements, crystal `C_L` mismatch, and same-package (`package_compatible=True`) automatable reshape items vs. cross-package (`package_compatible=False`) `MANUAL_REVIEW` `pin_migration_table` + `board_pins_draft.h`.
- `relocate_and_route_pcb`: Constraint-aware PCB component relocation (explicit `(x, y, angle)` or `near_designator` + `target_net`, with board-outline, keepout, locked-part, and unlocked passive neighbor-push guards) + custom physics-aware 45° multi-layer A* Steiner router (NOT EasyEDA's built-in Beta autoRouting!). Features solid reference GND split-moat avoidance, 3W crosstalk repulsion, automatic `L1 <-> NORMAL Via <-> L2` crossing + companion HS return GND vias, Rip-up & Reroute, congestion push, shared-GND orphan pad reconnection, visual `report_layout_route.html` + `ECO.md`, live EasyEDA canvas sync (`component_moves`), and native `lceda-pro` DRC verification. Strictly enforces `confirmed=True` (returns in-memory preview `CONFIRMATION_REQUIRED` with zero disk/canvas mutation when `confirmed=False`).
- `inspect_active_easyeda`: Directly capture the active PCB (read-only, including unsaved canvas edits and embedded symbol/footprint libraries) from an open EasyEDA client window, run preflight, RF chain discovery, RF/differential diagnosis, live native DRC, and generate SVG `report.html`.
- `highlight_in_easyeda`: Fly/zoom the active EasyEDA PCB canvas camera directly to target component designators (e.g. `['U3','C4']`), nets, primitive IDs, or `(x, y)` mil coordinates, select/highlight them, render non-destructive radar target markers, and pop up an in-app toast notification.
- `search_lcsc_part`: Search real LCSC Mall components (`Cxxxxxx`) in EasyEDA's System Library by value, SMD package (`0402`/`0603`/`0805`), minimum voltage rating, and keyword, prioritizing JLCPCB SMT Basic Parts (`Basic Part`, no extended feeder fee).
- `apply_board_fix`: Execute board-level collision-safe surgeries (all-layer `PROHIBIT` cutout for wireless module onboard PCB antennas like ESP32, skinny power trunk widening, high-speed clock layer-transition return vias, `LAYER_PHYS` stackup write-back), generate `ECO.md` (with LCSC `Cxxxxxx` BOM replacements), `bom_jlcpcb_smt.csv`, & `board_pins.h` C firmware header, and optionally apply directly to the open EasyEDA window (`Ctrl+Z` undoable with automatic `.epru` backup).
- `sync_bom_and_run_erc`: Losslessly synchronize LCSC Mall component upgrades (`Cxxxxxx`, `Value`, `Voltage Rating`, `Manufacturer Part`, `JLCPCB Part Class`) simultaneously across **Schematic (`.esch2` / `SCH_PAGE`)**, **PCB (`.epcb2`)**, and **JLCPCB SMT Production BOM (`bom_jlcpcb_smt.csv`, auto-skipping DNP/NC parts)** + `ECO.md`, and run official EasyEDA native Schematic `ERC` (`eda.sch_Drc.check`) + PCB `DRC` (`eda.pcb_Drc.check`) dual sign-off (offline or live on the open EasyEDA window).
- `inspect_project`: Inspect nets, components, copper layers, and stackup status of an `.eprj3`/`.epcb2`/`.epru`/`.epro2` project (auto-loads companion `.elib2`/`.esch2` libraries & schematic values).
- `extract_circuit_digest`: Distill the entire board's grounding architecture profile (single-point / multi-point / hybrid split-ground `AGND·DGND·PGND`), power tree, regulator specs, IC pin-by-pin wiring, distributed 2-port complex ABCD RF matching response (including inter-component microstrip electrical phase & loss), interfaces, and R/L/C physical SI values + capacitor voltage ratings into a compact JSON digest.
- `preflight_check`: Deterministic Pre-Flight Board Bring-Up, `R / L / C` Physical Parameter, Multi-Domain Grounding & SI/PI/EMC Sign-Off Audit (`FILL` thermal heatsink-aware copper connectivity & out-of-outline unplaced component check, `AGND/DGND/PGND` ferrite-bead ground-bounce trap / multi-point ground loop / unbridged split-ground with optocoupler exemption / moat-crossing trace detour away from `0Ω` star bridge, single-ended high-speed clock reference-plane split & `GND↔GND` return via vs `GND↔PWR` stitching decoupling cap check, capacitor voltage overstress/derating anti-explosion, missing passive `Value` SMT check, LDO & IC decoupling cap proximity/values, crystal load caps & trace protection, EN/NRST `RC` delay `τ = R*C`, USB polarity, Type-C `5.1kΩ` CC resistors, I2C pull-up range, LED Ohm's law current, regulator `FB/ADJ` divider ratio, RF DC-block reactance / `nH->uH` inductor typo / distributed ABCD matching, wireless module antenna keepout, IPC-2152 power trunk bottlenecks, DC-DC `SW` & hot-loop area in mm², ESD/TVS routing order, and board-edge GND fence) with SVG `report.html`.
- `trace_rf_chain`: Auto-discover RF signal chains (connectors -> matching passives -> RF IC) and distinguish high-freq RF from low-freq analog chains.
- `list_stackups`: List verified JLCPCB (1.0/1.2/1.6mm 2/4/6/8-layer) & Rogers stackup presets and dielectric constants.
- `calculate_impedance`: Compute 6 PCB transmission line topologies (microstrip, CPWG, CPW, stripline, coupled microstrip, coupled stripline) with frequency dispersion and attenuation (dB/cm).
- `diagnose_rf_pcb`: Run all 10 deterministic RF electromagnetic & geometric PCB health checks.
- `apply_rf_fix`: Execute collision-safe RF stub pruning, 50Ω width tuning, obstacle-guarded progressive 45° chamfering, shunt matching GND vias, `SUTURE` stitching (along both straight `LINE` and curved `ARC` traces) & return vias, `PROHIBIT` antenna keepout `REGION`, and generate interactive SVG `report.html`.
- `diagnose_diff_pair` / `apply_diff_pair_fix`: Diagnose and optimize high-speed 90Ω/100Ω differential pairs, add symmetric return-path vias, and generate interactive SVG `report.html`.
- `validate_with_lceda`: Invoke official EasyEDA (`lceda-pro v4.1+`) `format validate`, headless `rebuildAllCopperRegions()`, save, and native `eda.pcb_Drc.check`.

## Mandatory Workflow

1. **Inspect & Pre-Flight First**: If the user asks to check the board currently open in EasyEDA without specifying a file path, call `inspect_active_easyeda()`. Otherwise, call `inspect_project(project_path)` and `preflight_check(project_path)` to check bring-up hazards, discover candidate RF/high-speed nets, and verify whether `LAYER_PHYS` defines dielectric stackup parameters. If RF traces use anonymous auto-generated net names (e.g., `$23N14149`), call `trace_rf_chain(project_path)`.
2. **Never Guess Stackup**: If `stackup_resolution.source == "inferred_fallback"`, explicitly confirm the board stackup (e.g., `JLC04161H-7628`, `JLC04161H-3313`, `ROGERS_RO4350B_20MIL`) or call `list_stackups()`.
3. **Run 10-Rule RF Diagnosis**: Call `diagnose_rf_pcb(...)` to obtain quantified defects (impedance error, L2 GND splits, 90° corners, stitching coverage, keepout, 3W/3H crosstalk, stubs, missing return vias, pad parasitics).
4. **Apply Collision-Safe Fix & Multi-Turn Self-Healing**: Call `apply_rf_fix(...)`, `apply_diff_pair_fix(...)`, or `apply_board_fix(...)` to patch the board and generate `report.html` / `ECO.md` / `board_pins.h`. If `apply_rf_fix` returns `acceptance_passed == false` with `width_clamped_segments` (target 50Ω width blocked by tight adjacent obstacles on thick 7628 dielectric), autonomously inspect `list_stackups()` and retry with a thinner prepreg stackup (e.g., `JLC04161H-3313` or `JLC04101H-3313`) so the narrower 50Ω trace passes cleanly without collision!
5. **Verify with Live EasyEDA Pro**: Call `validate_with_lceda(...)` to run official `lceda-pro format validate`, headless `rebuildAllCopperRegions()`, save, and native `eda.pcb_Drc.check`. If `clearance_error_count > 0`, increase `min_clearance_mil` (e.g., `8.0`) or switch to a thinner dielectric preset and re-run `apply_rf_fix(...)` until `clearance_error_count == 0`.

## Human-in-the-Loop (HITL) Whole-Board Reshape Workflow

When the user asks for **whole-board reshape / engineering revision / datasheet-driven MCU swap** (`整板重塑`, `工程改版`, `换主控/芯片数据手册评估`, `60+项体检联动改板`, `基础库降本`, `供电升规`, `GPIO自动重映射`) rather than single-net RF/diff-pair tuning:

1. **Plan First (Strictly Read-Only)**: If the user supplies a target MCU datasheet (`.pdf`/`.md`/`.json`) or part number, optionally call `ingest_mcu_datasheet(...)` / `evaluate_mcu_swap(...)`, and call `plan_board_reshape(..., target_mcu_datasheet=..., current_mcu_datasheet=..., mcu_designator=...)` (pass `project_path="live"` or omit `project_path` + optional `live_session_id` to capture an open EasyEDA window read-only). This generates `reshape_plan.json`, `reshape_plan.md`, and interactive `report_reshape_plan.html` (or run CLI `rf-pilot reshape-plan`).
2. **Present Tiered Proposal in Plain Language & Stop**: Summarize `P0_CRITICAL`, `P1_RECOMMENDED`, `P2_OPTIMIZE` (default unchecked), and `MANUAL_REVIEW` (never auto-mutated) items in plain Chinese ("大白话"), show `plan_hash`, item IDs (`RSH-001`, ...), adjustable fields (`adjustable_fields`), MCU swap physics (`L_crit`, `package_compatible`), and honest boundaries (e.g., LDO->Buck topology swaps, RF/C0G/precision exemptions, cross-package MCU swaps `package_compatible=False`, and zero-idle-GPIO exhaustion remain `MANUAL_REVIEW`). **Stop and wait for explicit engineer confirmation/selection.**
3. **Confirmation Gate Execution**: Only after the engineer explicitly confirms, call `execute_board_reshape(..., confirmed=True, expected_plan_hash=..., approved_item_ids=..., rejected_item_ids=..., item_overrides=..., validate_erc_drc=True)` (or CLI `rf-pilot reshape-apply ... --confirm --erc-drc [--live]`). When `apply_to_live_easyeda=True`, always pass the matching `live_session_id` so the `LIVE_SESSION_MISMATCH` guard protects unrelated user tabs; live execution exports an `.epru` backup first and aborts without `save()` on any partial failure. On unobstructed boards (such as reference benchmark `cases/full_board_reshape_4layer/`), newly added decoupling/VCAP capacitors auto-route short copper `auto_lines` + `NORMAL` `auto_vias` into GND pour to achieve native `ERC error_count = 0`, `DRC clearance_error_count = 0`, and **`Connection Error = 0`**, and MCU swap runs automatically produce `post_swap_verification` second-pass convergence status.
4. **Engineer Prompt Guide**: See `docs/ENGINEER_PROMPTS.md` for copy-pasteable plain-Chinese prompt templates (including 2-step datasheet MCU swap) and the exact capability boundary table.
