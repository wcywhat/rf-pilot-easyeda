# RF-Pilot for EasyEDA — Complete 42-Tool & CLI Reference

All 42 MCP tools are defined from a single source of truth in `src/rf_pilot/tool_registry.py` and stay 100% schema-aligned across `rf_pilot.mcp_server` and `rf_pilot.agent.orchestrator`.

## 1. Project Inspection & Circuit Digest (5)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 1 | `inspect_project` | `rf-pilot inspect` | Read-only | Inspect nets, components, copper layers, stackup (`LAYER_PHYS`), and companion `.elib2`/`.esch2` libraries. |
| 2 | `extract_circuit_digest` | `rf-pilot digest` | Read-only | Distill grounding architecture, power tree, IC pin wiring, cross-page `SCH↔PCB` parity, distributed 2-port ABCD RF matching, and SI R/L/C + voltage ratings into compact JSON (supports `.epro2/.eprj3/.epru/.epcb2`). |
| 3 | `preflight_check` | `rf-pilot preflight` | Read-only | Run 165+ deterministic bring-up, R/L/C (4-tier fallback + word-boundary DNP), JLCPCB `2L/4L/6L+` via-vs-PTH, `SCH_PCB_NETLIST_MISMATCH` (multi-label wire aware), galvanic isolation GND whitelist, same-rail cap voltage cliff, 4 PCB craftsmanship rules (acute/90° copper, pad-exit/bridge, HS layer sync, Kelvin 4-wire), grounding, diff-pair, layout/silkscreen, 6–8L bus/PMIC, MLCC DC-bias, thermal/3D MCAD, cross-page semantic, Wave-4 pinout/pitfall/analog/RF-cascade/DFM & team-rule checks (`audit_board_mode=True` aggregates PDN/Thermal/RF + `review_packet` vitals, and `report_output_path` exports filtered 3-column `.md` + dark-theme `.html` while archiving raw Track-1 draft). |
| 4 | `trace_rf_chain` | `rf-pilot trace-rf` | Read-only | Auto-discover RF signal chains (`SMA/IPEX/ANT` → matching passives → RF IC) and separate RF carriers from Bias-Tee/VCO DC branches. |
| 5 | `list_stackups` | `rf-pilot list-stackups` | Read-only | List verified JLCPCB (2/4/6/8L, 1.0/1.2/1.6 mm) and Rogers (`RO4350B`/`RO4003C`/`RT5880`/`F4BM-220`) stackup presets. |

## 2. RF & High-Speed Differential Physics & Optimization (5)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 6 | `calculate_impedance` | `rf-pilot calc-impedance` | Read-only | Solve 6 transmission-line topologies (microstrip, CPWG, CPW, stripline, coupled microstrip, coupled stripline) with dispersion & loss (dB/cm). |
| 7 | `diagnose_rf_pcb` | `rf-pilot diagnose` | Read-only | Run 10 deterministic RF electromagnetic & geometric health checks (Z0, L2 split, 90° bends, `λ_g/20` stitching, keepout, 3W/3H crosstalk, stubs, return vias, shunt pad inductance, stackup). |
| 8 | `apply_rf_fix` | `rf-pilot fix` | Mutating | Collision-safe RF stub pruning, 50Ω width tuning, obstacle-guarded 45° chamfering, shunt GND vias, `SUTURE` stitching (LINE & ARC), `PROHIBIT` keepout + SVG `report.html`. |
| 9 | `diagnose_diff_pair` | `rf-pilot diagnose-diff` | Read-only | Diagnose high-speed 90Ω/100Ω differential pairs (coupled Zdiff, skew in mil/ps, splits, return vias). |
| 10 | `apply_diff_pair_fix` | `rf-pilot fix-diff` | Mutating | Tune coupled differential-pair width keeping center pitch constant + add symmetric GND return-path vias + SVG `report.html`. |

## 3. Live EasyEDA Pro Client, LCSC Library & BOM/ERC/DRC (7)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 11 | `inspect_active_easyeda` | `rf-pilot inspect-live` | Read-only | Capture active PCB (including unsaved edits & embedded libs) from an open EasyEDA Pro window + run preflight, RF/diff audit & live DRC. |
| 12 | `highlight_in_easyeda` | `rf-pilot highlight` | Read-only | Fly/zoom the open EasyEDA PCB camera to target designators, nets, primitives, or `(x, y)` mil coords with non-destructive radar markers & toast. |
| 13 | `search_lcsc_part` | `rf-pilot search-lcsc` | Read-only | Search real LCSC Mall `Cxxxxxx` parts via EasyEDA System Library with verified offline JLCPCB Basic Part fallback. |
| 14 | `apply_board_fix` | `rf-pilot fix-board` | Mutating | Execute collision-safe board surgeries (all-layer antenna `PROHIBIT`, power trunk widening, HS return vias, `LAYER_PHYS`) + `ECO.md` / `bom_jlcpcb_smt.csv` / `board_pins.h` (offline or `--live`). |
| 15 | `sync_bom_and_run_erc` | `rf-pilot sync-bom` | Mutating | Synchronize LCSC upgrades (`Cxxxxxx`, Value, Voltage, MPN) across `.esch2`, `.epcb2`, and `bom_jlcpcb_smt.csv` + run native EasyEDA `ERC + DRC`. |
| 16 | `validate_with_lceda` | `rf-pilot validate-lceda` | Read-only* | Run official `lceda-pro` `format validate`, headless `rebuildAllCopperRegions()` + save, and native `eda.pcb_Drc.check`. |
| 17 | `pull_workspace_project` (#34) | `rf-pilot pull-project` | Read-only | List or export a named project from the logged-in EasyEDA workspace into an isolated local staging folder without touching cloud originals. |

## 4. HITL Whole-Board Reshape, Datasheet MCU Swap & 45° Multi-Layer Layout (6)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 18 | `plan_board_reshape` | `rf-pilot reshape-plan` | Read-only | Audit all 165+ preflight rules + Basic-Part cost-down (with live/honest-offline LCSC stock & tiered pricing) + power upgrade + safe GPIO remap + Wave-2/Wave-4/v4.5 auto-recommended executors (`power_rail_protection` / `neg_power_rail_protection`, `opamp_r_iso`, `fix_broken_mounting_holes`, 0-via `gnd_stitching`, authorized `rewire_component_pins`) + optional MCU swap into tiered `P0/P1/P2/MANUAL_REVIEW` HTML/JSON/MD plan with `plan_hash`. |
| 19 | `execute_board_reshape` | `rf-pilot reshape-apply` | HITL (`confirmed=True`) | Confirmation-gated SCH+PCB+BOM+`board_pins.h`+`ECO.md` execution with `plan_hash`, `source_fingerprint`, `live_session_id`, `mutation_guard` rollback, auto-connected added decoupling caps (`Connection Error=0`), v4.5 surgical executors (`rewire_component_pins`, +/- rail protection, mounting-hole & GND-grid repair), optional `firmware_path` (`--firmware`) `git apply` `pinmux_diff.patch` sync, and `post_swap_verification`. |
| 20 | `ingest_mcu_datasheet` (#19) | `rf-pilot ingest-datasheet` | Read-only | Parse local PDF/MD/JSON datasheet, built-in verified MCU catalog, OR live EasyEDA System Library symbol pinout + downloaded official LCSC PDF with page citations. |
| 21 | `evaluate_mcu_swap` (#20) | `rf-pilot mcu-swap` | Read-only | Quantify critical length `L_crit` drop, dB loss, timing skew, 5V non-FT hazards, `VCAP` pin collisions, crystal `C_L` mismatch, and same-pkg vs cross-pkg boundaries. |
| 22 | `relocate_and_route_pcb` (#21) | `rf-pilot layout-route` | HITL (`confirmed=True`) | Move/pull components (honoring outline, keepouts, mechanical anchors & BGA/DDR core locks) + custom `STRtree`-accelerated 45° / native V3 `ARC` (`corner_style="arc"`) multi-layer A* Steiner & coupled diff-pair router + optional `declarative_plan` sketch lane (`mutation_guard` & fanout-gate verified) + live canvas `live_tx_guard` (dual-hash OCC, atomic `CommandGroup`, centerline readback). |
| 23 | `upgrade_mcu_cross_package` (#22) | `rf-pilot upgrade-mcu` | HITL (`confirmed=True`) | Dual-mode cross-package MCU redesign: Mode 1 Frozen-Island incremental surgery (`preserve_peripheral_islands="true"|"auto"`, 100% locked peripherals) vs Mode 2 zero-hardcoding 5-domain dev-board rebuild (`"false"`). |

## 5. Power Topology, Declarative Sub-Circuits & 2L→4L Upgrade (6)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 24 | `plan_power_topology_swap` (#23) | `rf-pilot power-swap` | Read-only | Bidirectional monolithic `LDO ↔ Buck/Boost DCDC` advisor: thermal `ΔT`, E24 feedback divider (`<2.5%`), shielded inductor, strict `NEEDS_VREF_CONFIRMATION` & multiphase/PMIC/AC-DC guards. |
| 25 | `execute_power_topology_swap` (#24) | `rf-pilot power-swap --confirm` | HITL (`confirmed=True`) | Synthesize compact low-hot-loop single-layer SW power island (auto-adding `SS34` Schottky on async bucks) or strip DCDC back to low-noise LDO across SCH+PCB+BOM + unified `self_heal.py`. |
| 26 | `plan_interface_expansion` (#25) | `rf-pilot expand-interface` | Read-only | Dry-run universal declarative `add_subcircuit` (incl. `layout_style="modular_fanout"` / `modular_fanout_schematic` Chinese function-frame fanout), `add_power_rail_protection` (positive PMOS & negative NMOS/Schottky `-12V/-5V/VEE`), authorized `rewire_component_pins`, inline `insert_esd_tvs`, `swap_net_pair`, or `ferrite_bead_to_0ohm`. |
| 27 | `execute_interface_expansion` (#26) | `rf-pilot expand-interface --confirm` | HITL (`confirmed=True`) | All-or-nothing execution: 2-tier safe GPIO allocation, 3D overhang-aware collision-free placement, SCH+PCB+BOM+`board_pins.h` synthesis, pin-whitelist-guarded `rewire_component_pins`, negative-rail protection, Chinese modular schematic fanout (`format=0 / ERC=0`), 45° A* + `self_heal.py`. |
| 28 | `plan_2layer_to_4layer_upgrade` (#27) | `rf-pilot upgrade-4layer` | Read-only | Plan 2L → 4L stackup upgrade (`L1 / L15 GND / L17 PWR / L2`, `JLC04161H-3313`) with `ALREADY_MULTILAYER` guard. |
| 29 | `execute_2layer_to_4layer_upgrade` (#28) | `rf-pilot upgrade-4layer --confirm` | HITL (`confirmed=True`) | Add inner pours honoring `PROHIBIT`, SMD GND vias, safe outer GND trace stripping, 50Ω/90Ω width slimming, perimeter `SUTURE` fence + `self_heal.py`. |

## 6. Manufacturing, 6–8L Linux SoC, Visual Review & Revision Diff (5)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 30 | `export_manufacturing_pack` (#29) | `rf-pilot export-mfg` | Read-only (temp copy) | DRC-gated JLCPCB pack: repour in temp copy → Gerber ZIP + drills + official & generated BOM/CPL + `fab_notes.md` + optional 3D STEP + default `run_cam_audit=True` (pure-Python RS-274X `%AM` & Excellon post-drill copper-neck, mask-vs-silk collision & horizontally flipped bottom assembly audit). Blocks on `BLOCKED_BY_DRC` unless explicitly forced. |
| 31 | `audit_highspeed_bus_and_pmic` (#30) | `rf-pilot audit-bus-pmic` | Read-only | 6–8L Linux SoC audit: piecewise `ToF (ps)` cross-layer velocity traps, inner stripline dual reference splits, via-stub GHz resonance, multi-rail PMIC tree/via-array ampacity, BGA backside decoupling, pre-route `plane_web_budget` (BGA channel capacity & inner plane-web severance) & hard-locked core zones. |
| 32 | `tune_bus_group_delay` (#31) | `rf-pilot tune-bus` | HITL (`confirmed=True`) | Core-locked (`lock_core_zones=True`) picosecond-domain 45° or continuous circular-arc wave (`corner_style="arc"`) delay tuner outside BGA/DDR/PMIC fanouts + dual-pane SVG `report_bus_tune.html` + `ECO.md`. |
| 33 | `visual_board_review` (#32) | `rf-pilot visual-review` | HITL on refine | Export native high-res EasyEDA Schematic & Layer-1 WebGL PCB PNGs (plus optional `include_cam_views=True` CAM mask-vs-silk & flipped bottom assembly views), catch aesthetic/silkscreen/via-overlap defects, and optionally run 1-pass zero-via-regression refinement + `before_vs_after_closeup.png`. |
| 34 | `diff_project_versions` (#33) | `rf-pilot diff` | Read-only | Structural & physical V1 vs V2 revision comparator: BOM/Extended-Feeder fee delta, MCU pin migration, trace/via/impedance/ps-ToF delta, `REGION`/`POUR` changes & preflight risk convergence. |

## 7. Wave-2 Engineering Defenses (4)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 35 | `find_alternative_part` (#35) | `rf-pilot find-alt` | Read-only | Class-II/III MLCC DC-bias effective capacitance `C_eff(V_dc)` physics + verified pin-exact IC & JLCPCB Basic Part substitute finder (`PIN_TO_PIN_DROP_IN`, `PIN_COMPATIBLE_PASSIVE_RETUNE`, `NON_PIN_TO_PIN_REDESIGN`, `INCOMPATIBLE_FOR_BOARD`). |
| 36 | `audit_thermal_and_mcad` (#36) | `rf-pilot thermal-mcad` | Read-only | Steady-state thermal resistance & junction temperature `T_J` (LDO/Buck/Boost + power MOSFET/IGBT in `TO-220`/`TO-252`/`DFN5x6` with copper area + thermal vias, no LDO current clamp), locked mechanical anchors, Z-height limits, and 3D daughterboard/OLED overhang collisions + SVG HTML & PNG renderer. |
| 37 | `sync_firmware_pinmux` (#37) | `rf-pilot sync-fw` | Read-only by default | Parse `.ioc`, `.dts`/`.dtsi`, `pins.h`; check datasheet-accurate AF & DMA Stream/Channel/GDMA/BDMA conflicts (with bipartite augmenting-path reallocation); emit `board_pins.h`, firmware lock constraints & `git apply`-verified `pinmux_diff.patch`. |
| 38 | `analyze_pdn_impedance` (#38) | `rf-pilot pdn-analyze` | Read-only | 10 kHz–500 MHz frequency-domain `|Z_PDN(f)|` solver (DC-bias MLCC `C_eff`, ESR, 4L via loop `L_loop`, VRM RL, inter-plane `C_plane`), anti-resonance spike finder, verified JLCPCB Basic Part decoupling optimizer + SVG HTML & PNG renderer. |

## 8. Wave-4 Intelligence, Simulation & DFM/Thermal Execution (4)

| # | MCP Tool | CLI Command | Mode | Purpose |
| :---: | :--- | :--- | :---: | :--- |
| 39 | `manage_pitfall_memory` (#39) | `rf-pilot pitfalls` | Read/Write YAML | Evolvable personal/team pitfall memory (YAML rules + Okapi BM25 search + board audit) & zero-hardcoded infinite custom engineer profiles (`full`/`power`/`rf`/`highspeed`/`test_dfm` + multi-inheritance custom profiles). |
| 40 | `diagnose_lab_symptom` (#40) | `rf-pilot diagnose-lab` | Read-only | Multimodal & text-only compatible lab attribution: parses VNA `.s1p/.s2p`, oscilloscope CSV, and Pillow+NumPy waveform screenshots (honest `needs_scale_confirmation=True` when uncalibrated) → suspect PCB nets/parts + ECO proposals. |
| 41 | `simulate_circuit_bode` (#41) | `rf-pilot sim-bode` | Read-only | Pure-Python MNA/ABCD filter & active op-amp Before/After Bode simulator (`-3 dB` cutoff, ripple, stopband attenuation, PNG + SVG) with optional `ngspice`/`LTspice` `.cir` bridge & transparent `python_mna_exact` fallback. |
| 42 | `apply_dfm_and_thermal_fix` (#42) | `rf-pilot fix-dfm-thermal` | HITL (`confirmed=True`) | Confirmation-gated RF antipad cutout (parasitic C reduction), GND thermal via arrays (quantified `Theta_JA`/`T_J` drop), SMD thermal relief (`DIVERGENCE`), board-edge polarity `STRING` silkscreen, unused op-amp voltage-follower fix, broken mounting-hole repair (`fix_broken_mounting_holes`) & 0-via full-board `gnd_stitching` grid + `self_heal.py` & Before/After SVG report. |

## 9. Utility CLI Commands

- `rf-pilot audit-board <project> [--report-output-path PATH]`: Single-call unified `.epro2`/`.eprj3`/`.epru`/`.epcb2` audit aggregating preflight (RLC + JLCPCB capabilities), SCH↔PCB parity, `review_packet` vitals/anomaly radar/engineering profile, PDN (DNP-excluded), thermal/MCAD, and RF summary + optional Markdown & dark HTML report export.
- `rf-pilot init`: Environment doctor & MCP host config generator (`antigravity` / `claude` / `cursor` / `trae`).
- `rf-pilot verify-all`: Batch verification across built-in reference cases.
- `rf-pilot bench`: Multi-vendor LLM compatibility benchmark runner & status check.
- `rf-pilot showcase`: Single-command offline 8-tab HTML5 + SVG + JS interactive judge showcase (PCB copper Before/After SVG comparator, hoverable PDN explorer, Thermal/3D MCAD, HITL proposals & V1/V2 diff, Cross-Page Semantics & Team Rules YAML, STM32 Pinmux/DMA `git apply` diff viewer, and Tab 8 Wave-4 MNA Bode / VNA attribution / BM25 pitfalls & thermal via `ΔT_J`).
- `rf-pilot mcp`: Start stdio MCP server.
