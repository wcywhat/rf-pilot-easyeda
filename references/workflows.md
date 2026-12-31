# RF-Pilot for EasyEDA — Core Engineering Workflows & Playbooks

## Playbook 0: Two-Track First-Principles Design Review & Anti-Hallucination Cross-Verification

1. **Track 1 — Deterministic Physical & DRC Baseline**:
   - Call `preflight_check(project_path, audit_board_mode=True, report_output_path=...)` or `rf-pilot audit-board <project>` (supports `.epro2/.eprj3/.epru/.epcb2`; or `inspect_active_easyeda()` on an open EasyEDA window).
   - Treat every `CRITICAL` / `WARNING` (including `SCH_PCB_NETLIST_MISMATCH`, zero-false-positive RLC/DNP audits, and official JLCPCB `2L/4L/6L+` via-vs-PTH checks) as your verified floor, respecting `drc_cross_verified=True` when live native DRC confirms `Connection Error == 0`.
2. **Track 2 — First-Principles Free Design Review (Mandatory for Full Reviews)**:
   - Read `review_packet` from `extract_circuit_digest(project_path, include_review_packet=True)` / `audit_board` (covering `board_physical_vitals`, `raw_anomaly_radar`, `board_engineering_profile`, `sch_pcb_parity`, plus `active_device_topology`, `power_and_analog_loops`, `spatial_passive_placement_matrix`), alongside rendered PNGs when available.
   - Step outside fixed rule checklists and examine **5 universal engineering dimensions**:
     1. **Power flow & driver/load polarity**: verify true rail sources (LDO/Buck/op-amp/reference) vs passive headers/connectors.
     2. **Analog / op-amp / feedback loop stability**: check `power_and_analog_loops` for op-amp `OUT` / feedback pins driving large direct capacitive loads (`direct_capacitance_uf`) without a series isolation resistor (`has_series_isolation_resistor == False`), virtual-ground deadband, and DC bias paths.
     3. **Decoupling / filter placement & spatial clustering**: inspect `spatial_passive_placement_matrix` for same-value cap clusters far from their target IC power pins or downstream board-edge headers (`distant_headers_over_10mm`).
     4. **Active IC polarity, pin roles, pull-ups & enable/boot strapping**: verify each active device pin function (`+IN`/`-IN`/`OUT`/`VDD`/`VREF`/`EN`/`GATE`) against its attached net and passives.
     5. **Interface protection, silkscreen legibility & testability**: ESD/reverse-polarity, test points, board-edge labels, and ground-plane continuity / stitching vias.
3. **Anti-Hallucination Cross-Verification Gate**:
   - Every candidate issue spotted during Track 2 MUST be backed by concrete deterministic evidence before reporting: exact pin-to-net topology from `review_packet`, exact `mm` distances, or a quick `simulate_circuit_bode` MNA check for analog stability / filter response.
   - Drop unverified hunches; once confirmed by the engineer, persist reusable lessons into `manage_pitfall_memory(action="add")` without overfitting hard-coded rules.
4. **Default Filtered Three-Column Formal Report Delivery (审板默认直接交付过滤后的三栏正式报告)**:
   - `audit_board` automatically archives the raw unfiltered Track-1 deterministic draft JSON to `raw_draft_path` (`<report_dir>/_raw_track1_draft.json` or system temp `rf_pilot_track1_drafts/`), preserving full raw telemetry for traceability without cluttering the user's primary report.
   - Immediately deliver the AI-cross-verified, false-positive-filtered **Three-Column Formal Report** (`.md` + dark `.html` via `report_output_path` and direct summary in chat — never make the user ask again "给我出个报告"):
     - **栏一：必改硬伤（P0 Confirmed Hard Defects）** — backed by netlist, physics, or official JLCPCB truth-table evidence.
     - **栏二：物理特征核对（请工程师确认是否刻意设计）** — objective tool-verified facts whose intent depends on system design (isolated ground boundaries `INFO`, multi-label schematic wires, filter/gain topology choices, `NEEDS_MANUAL_CHECK` items).
     - **栏三：工艺与防呆优化建议（P2）+ 贴合板卡画像的主动改版建议** — DFM/silkscreen/decap optimizations plus tailored `board_engineering_profile` & `plan_board_reshape` recommendations.

## Playbook 1: RF / High-Speed Single-Net & Diff-Pair Self-Healing

1. **Inspect**: Call `inspect_project(project_path)` (or `inspect_active_easyeda()` for an open EasyEDA window). If RF nets are anonymous (`$23N...`), call `trace_rf_chain(project_path)`.
2. **Verify Stackup**: If `stackup_resolution.source == "inferred_fallback"`, call `list_stackups()` and confirm stackup preset with the engineer before tuning.
3. **Diagnose**: Call `diagnose_rf_pcb(project_path, net_name, freq_ghz, stackup_name)` or `diagnose_diff_pair(...)`.
4. **Fix & Multi-Turn Retry**: Call `apply_rf_fix(...)` / `apply_diff_pair_fix(...)`.
   - If `acceptance_passed == False` with non-empty `width_clamped_segments` (e.g. 50Ω trace on thick `JLC04161H-7628` blocked by tight neighbors), autonomously switch to thinner prepreg (`JLC04161H-3313` or `JLC04101H-3313`) and re-run.
5. **Verify**: Run `validate_with_lceda(...)`. If `clearance_error_count > 0`, raise `min_clearance_mil` (e.g. `6 → 8 mil`) or thin dielectric and re-run until `clearance_error_count == 0`.

## Playbook 2: Human-in-the-Loop (HITL) Whole-Board Reshape (v4.5 Universal Auto-Recommendations)

1. **Plan (Strictly Read-Only — Zero New Top-Level Tools, 42/8 Parity Preserved)**:
   - Call `plan_board_reshape(project_path, output_dir=..., target_mcu_datasheet=..., upgrade_requests=...)` (pass `project_path="live"` for an open EasyEDA tab).
   - Combines 154+ preflight rules, JLCPCB Basic-Part cost-down, power upgrade, safe GPIO remap, Wave-2 fixes, and **v4.5 auto-surfaced executors**:
     - `PTH_PAD_ANNULAR_RING_VIOLATION` → `P0_CRITICAL` `fix_broken_mounting_holes` (`mode="auto"`, `enlarge_margin_mm=1.6`, default checked).
     - `GND_PLANES_NO_STITCHING_VIAS` → `P1_RECOMMENDED` 0-via full-board `gnd_stitching` grid (`grid_pitch_mm=7.5`, `min_clearance_mil=7.5`, default checked).
     - Unprotected external **positive** power rails → `P1_RECOMMENDED` `power_rail_protection` (`include_led=True`, `include_ferrite=True`, `include_0ohm_debug=True`, default unchecked unless requested).
     - Unprotected external **negative** power rails (`-12V`/`-5V`/`-15V`/`VEE`) → `P1_RECOMMENDED` `neg_power_rail_protection` (`strategy="auto"` NMOS/Schottky + ferrite + `0Ω` debug, default unchecked unless requested).
     - Op-amp capacitive load or virtual ground deadband → `P1_RECOMMENDED` `opamp_r_iso` (out-of-loop `R_iso` + optional Class-A dummy load, default checked).
     - **Authorized `rewire_component_pins`**: pass explicit `[{"designator": "U1", "pin": "3", "from_net": "OLD", "to_net": "NEW"}]` via `pin_rewire_ops` or `upgrade_requests=[{"type": "rewire_component_pins", "rewires": [...]}]` to execute pin-whitelist-gated SCH+PCB rewires under `mutation_guard`.
2. **Present & Pause**: Summarize `P0_CRITICAL`, `P1_RECOMMENDED`, `P2_OPTIMIZE` (default unchecked), and `MANUAL_REVIEW` items in plain language along with `plan_hash`, item IDs (`RSH-001`, ...), and `adjustable_fields`. **Stop and wait for explicit approval.**
3. **Execute**: On confirmation, call `execute_board_reshape(..., confirmed=True, expected_plan_hash=..., approved_item_ids=..., rejected_item_ids=..., item_overrides=..., validate_erc_drc=True)`.
   - On live EasyEDA sync, always pass matching `live_session_id` (`LIVE_SESSION_MISMATCH` guard). All pad-net edits are verified by `mutation_guard` with automatic rollback on unauthorized drift.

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

## Playbook 6: Project Team Rules Charter (`rfpilot.rules.yaml`) & Custom Engineer Profiles

1. Copy `rfpilot.rules.example.yaml` to `<project_dir>/rfpilot.rules.yaml` and customize `forbidden_packages`, `fab_process_limits`, `preferred_parts_whitelist`, `forbidden_parts_blacklist`, `silkscreen`, `thermal`, and `engineer_profile` (e.g. `["rf", "power"]` or any custom profile saved via `manage_pitfall_memory(action="save_profile")`).
2. `preflight_check` and `extract_board_constraints` auto-discover `rfpilot.rules.yaml` and `rfpilot.pitfalls.yaml` and enforce every team/pitfall constraint without ever weakening underlying physical rules.

## Playbook 7: Lab Waveform Attribution & Before/After Filter Bode Simulation

1. **Diagnose Real Lab Measurements (`diagnose_lab_symptom`)**: Pass a VNA Touchstone file (`.s1p`/`.s2p`), oscilloscope CSV, or screenshot (`waveform_image_path`) alongside `project_path` and `symptom_text`.
   - For uncalibrated screenshots on text-only models, `extraction_mode="pillow_pixel_heuristic"` and `needs_scale_confirmation=True` are returned honestly — ask for `volts_per_div` or `freq_start_ghz`/`freq_stop_ghz` before citing absolute units.
   - Feed returned `eco_proposals` directly into `plan_board_reshape`.
2. **Simulate Before vs After Bode Curves (`simulate_circuit_bode`)**: Auto-extract RC/LC/active op-amp stages from `.epcb2` or supply an explicit netlist + `value_overrides` to verify `-3 dB` cutoff, passband ripple, and stopband attenuation (`bode_plot.png`, `bode_plot.svg`, and SPICE `.cir`).

## Playbook 8: HITL RF Antipads, Thermal Via Arrays, DFM Beautifier & Non-Rectangular Outlines

1. **Preview (`confirmed=False`)**: Call `apply_dfm_and_thermal_fix(project_path, actions=["antipad", "thermal_vias", "thermal_relief", "polarity_silkscreen"], confirmed=False)` to preview antipad capacitance reduction, per-domain (`GND`/`PGND`/`AGND`) thermal via `ΔT_J`, SMD `DIVERGENCE` relief, and polarity silkscreen labels.
2. **Execute (`confirmed=True`)**: Runs collision-safe V3 patching (respecting circular/L/U/concave outlines via `outline_geom.py`), unified `self_heal.py`, optional `lceda-pro` repour + native DRC, and dual-column Before/After SVG HTML report.
3. **L1 Analog Quick-Patch Macros**: Use `plan_interface_expansion` / `execute_interface_expansion` with `virtual_gnd_dummy_load` or `power_input_protection`, or `apply_dfm_and_thermal_fix(actions=["unused_opamp_follower"])` (note: PCB-only mutation — always sync `.esch2` before Update-PCB-from-Schematic).

## Playbook 9: Wave-4.5 CAM Visual Sign-Off, Native ARC Routing, Declarative Sketch & Modular Schematic Fanout

1. **Post-Export CAM Gerber/Excellon Visual Sign-Off (B1)**:
   - `export_manufacturing_pack(..., run_cam_audit=True)` automatically audits the exported JLCPCB Gerber ZIP (or falls back to `.epcb2` projection via `visual_board_review(..., include_cam_views=True)`) for post-drill copper-neck erosion, `%AMRoundRect` solder-mask vs silkscreen collisions, and horizontally mirrored bottom assembly (`cam_bottom_assembly_flipped.png`).
2. **Native V3 `ARC` Routing & Continuous Circular-Arc Length Tuning (B2)**:
   - Pass `corner_style="arc"` to `relocate_and_route_pcb` or `tune_bus_group_delay` to replace sharp corners with collision-verified native V3 tangent `ARC` primitives and continuous circular-arc wave meanders (zero acid traps, `lceda-pro` `format=0 / DRC=0`).
3. **Pre-Route Channel/Plane-Web Budget & Dual-Track Declarative Sketch (B3/B4)**:
   - Run `audit_highspeed_bus_and_pmic` to inspect `plane_web_budget` (BGA escape channel capacity & inner plane severance) before routing.
   - Flagship multimodal models can submit a localized `declarative_plan` to `relocate_and_route_pcb(project_path, declarative_plan=..., output_dir=<isolated>, confirmed=True)`: dry-run first (`confirmed=False`, writes zero files), enforce `fanout_gate` + `mutation_guard` atomic rollback, and leverage `live_tx_guard` (dual-hash OCC + `CommandGroup` + centerline readback) on live canvas sync.
4. **Modular Chinese Function-Frame Schematic Fanout (B5)**:
   - Call `execute_interface_expansion("", output_dir=..., actions=[{"type": "modular_fanout_schematic", "modules": [...]}], confirmed=True)` (or `add_subcircuit` with `layout_style="modular_fanout"`) to synthesize grouped Chinese function-frame schematics with non-overlapping labels, IEEE top/bottom power rails, and `lceda-pro` `format=0 / ERC=0`.
