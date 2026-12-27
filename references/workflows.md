# RF-Pilot for EasyEDA — Core Engineering Workflows & Playbooks

## Playbook 1: RF / High-Speed Single-Net & Diff-Pair Self-Healing

1. **Inspect**: Call `inspect_project(project_path)` (or `inspect_active_easyeda()` for an open EasyEDA window). If RF nets are anonymous (`$23N...`), call `trace_rf_chain(project_path)`.
2. **Verify Stackup**: If `stackup_resolution.source == "inferred_fallback"`, call `list_stackups()` and confirm stackup preset with the engineer before tuning.
3. **Diagnose**: Call `diagnose_rf_pcb(project_path, net_name, freq_ghz, stackup_name)` or `diagnose_diff_pair(...)`.
4. **Fix & Multi-Turn Retry**: Call `apply_rf_fix(...)` / `apply_diff_pair_fix(...)`.
   - If `acceptance_passed == False` with non-empty `width_clamped_segments` (e.g. 50Ω trace on thick `JLC04161H-7628` blocked by tight neighbors), autonomously switch to thinner prepreg (`JLC04161H-3313` or `JLC04101H-3313`) and re-run.
5. **Verify**: Run `validate_with_lceda(...)`. If `clearance_error_count > 0`, raise `min_clearance_mil` (e.g. `6 → 8 mil`) or thin dielectric and re-run until `clearance_error_count == 0`.

## Playbook 2: Human-in-the-Loop (HITL) Whole-Board Reshape

1. **Plan (Strictly Read-Only)**: Call `plan_board_reshape(project_path, output_dir=..., target_mcu_datasheet=...)` (pass `project_path="live"` for an open EasyEDA tab). Includes 103 preflight rules, JLCPCB Basic-Part cost-down, power upgrade, safe GPIO remap, and actionable Wave-2 fixes (MLCC DC-bias upgrade, ADC E24 divider retune, PDN bridging decoupling).
2. **Present & Pause**: Summarize `P0_CRITICAL`, `P1_RECOMMENDED`, `P2_OPTIMIZE` (default unchecked), and `MANUAL_REVIEW` items in plain language along with `plan_hash`, item IDs (`RSH-001`, ...), and `adjustable_fields`. **Stop and wait for explicit approval.**
3. **Execute**: On confirmation, call `execute_board_reshape(..., confirmed=True, expected_plan_hash=..., approved_item_ids=..., rejected_item_ids=..., item_overrides=..., validate_erc_drc=True)`.
   - On live EasyEDA sync, always pass matching `live_session_id` (`LIVE_SESSION_MISMATCH` guard).

## Playbook 3: Datasheet-Driven MCU Swap & Frozen-Island Surgery

- **Same-Package Swap**: `ingest_mcu_datasheet(target)` → `evaluate_mcu_swap(...)` → `plan_board_reshape(..., target_mcu_datasheet=target)` → confirm → `execute_board_reshape(confirmed=True)` → inspect `post_swap_verification.converged`.
- **Cross-Package Custom Product Board** (`preserve_peripheral_islands="true"` or `"auto"`):
  1. Dry-run `upgrade_mcu_cross_package(..., preserve_peripheral_islands="true", engineer_requirements=..., confirmed=False)`.
  2. Review `Surgery Island` vs `Frozen Peripheral Islands` (100% locked coordinates & internal copper traces) and hardware-instance-coherent Hungarian pinmux.
  3. Confirm → execute with `confirmed=True` (runs `self_heal.py` + `inspect_rendered_png_pixels` + ERC/DRC).
- **Cross-Package Dev-Board Rebuild** (`preserve_peripheral_islands="false"`):
  - Extracts 5-domain `McuHardwareContract`, expands multi-part symbols (`U1.1` + `U1.2`), routes coupled 90Ω diff pairs with 45° serpentine + 100% remaining nets, and honestly discloses any `dropped_unmodeled_peripherals`.

## Playbook 4: Wave-2 Deep Engineering Defenses & Firmware Sync

1. **PDN Impedance**: `analyze_pdn_impedance(project_path, output_dir=..., transient_current_a=...)` → inspect `|Z_PDN(f)|` anti-resonance spikes, `measured_geometry` vs `assumed_parameters`, and LCSC Basic Part bridging decoupling recommendations (`pdn_impedance_curve.png`).
2. **Thermal & 3D MCAD**: `audit_thermal_and_mcad(project_path, max_top_z_mm=..., max_bottom_z_mm=..., output_dir=...)` → inspect steady-state `T_J`, locked mechanical anchors, and 3D OLED/daughterboard overhang clearances (`thermal_mcad_overview.png`).
3. **Supply-Chain & MLCC DC-Bias**: `find_alternative_part(part_or_lcsc=..., project_path=...)` → verify `compatibility_tier` (`PIN_TO_PIN_DROP_IN` vs `NON_PIN_TO_PIN_REDESIGN`) before calling `sync_bom_and_run_erc`.
4. **Hardware ↔ Firmware Sync**: `sync_firmware_pinmux(firmware_path=..., pin_migrations=..., output_dir=...)` → verify `FW_PIN_AF_INCOMPATIBLE` / `FW_DMA_CHANNEL_CONFLICT`, export `board_pins.h` + `pinmux_diff.patch` (apply cleanly with `git apply`), and feed `firmware_constraints_path` into `gpio_remap` / `island_pinmux` so hardware remaps never break locked firmware pins.

## Playbook 5: 6–8 Layer Linux SoC Core-Locked Audit & Tuning

1. Call `audit_highspeed_bus_and_pmic(project_path)` to cluster high-speed buses (`LPDDR4/DDR`, `eMMC`, `MIPI`, `HDMI`, `RGMII`, `USB3/PCIe`), inspect piecewise picosecond `ToF` traps, dual-ref splits, via-stub resonances, PMIC via-array ampacity, and auto-locked BGA/DDR/PMIC core zones.
2. Dry-run `tune_bus_group_delay(project_path, group_name=..., lock_core_zones=True, confirmed=False)`.
3. After approval, execute with `confirmed=True` — core zones stay 100% byte/hash immutable while peripheral corridors receive collision-free 45° picosecond serpentine waves.

## Playbook 6: Project Team Rules Charter (`rfpilot.rules.yaml`)

1. Copy `rfpilot.rules.example.yaml` to `<project_dir>/rfpilot.rules.yaml` and customize `forbidden_packages`, `fab_process_limits`, `preferred_parts_whitelist`, `forbidden_parts_blacklist`, `silkscreen`, and `thermal`.
2. `preflight_check` and `extract_board_constraints` auto-discover `rfpilot.rules.yaml` and enforce every team constraint without ever weakening underlying physical rules.
