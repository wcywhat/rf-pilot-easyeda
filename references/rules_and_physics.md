# RF-Pilot for EasyEDA — Rules, Physics Models & Team Charter Reference

## 1. Deterministic Rule Coverage Overview

RF-Pilot enforces **98+ preflight rules** wired into `preflight_check`, **6 standalone PDN & firmware pinmux rules**, and **5 team-charter rules** via `rfpilot.rules.yaml` (**109 deterministic checks total**).

### Core Bring-Up, Connectivity, R/L/C & Grounding (Rules #1–#79)
- **Connectivity & Power Bring-Up**: `COMPONENT_OUTSIDE_BOARD_OUTLINE`, `UNROUTED_NET` (FILL thermal-copper aware), power rail shorts/opens, decoupling cap proximity, crystal trace length & under-crystal routing, `EN`/`NRST` RC lockup (`τ = R·C`), USB `D+/D-` polarity swap, Type-C shared `CC1/CC2` pulldown, UART `TX-TX` collision, wireless module onboard PCB antenna keepout intrusion.
- **15 R/L/C Physical Parameter Checks**: RF DC-block reactance `|X_C|` & low-SRF trap, RF `nH → μH` inductor typo (exempting Bias-Tee chokes & DNP/NC), distributed 2-port complex ABCD matrix `Z_in`/`S11`/`S21` (including microstrip electrical phase `θ = βl` & loss `α`), capacitor voltage overstress & derating margin, missing SMT `Value`, series power resistor, DC-DC inductor `nH` typo, regulator `FB/ADJ` divider output check, `pF` decoupling cap / missing LDO bulk cap, crystal load cap `nF/μF` error, Type-C exact `5.1kΩ` CC check, I2C pull-up bounds (`1kΩ–15kΩ`), LED Ohm's-law current check.
- **MCU Pinmux Traps**: ESP32-S3 Octal PSRAM (`GPIO35–37`), internal Flash (`GPIO26–32`), strapping (`GPIO0/3/45/46`), UART0 (`GPIO43/44`); Classic ESP32 Flash (`GPIO6–11`) & input-only (`GPIO34–39`); STM32 `SWD` (`PA13/14`), floating `BOOT0`, `JTAG` default pins (`PB3/4/PA15`), weak backup-domain `PC13–15` (`3 mA`).
- **Multi-Domain Grounding, Diff-Pairs & Layout Aesthetics**: `GROUND_SPLIT_FERRITE_BEAD_TRAP`, multi-point ground loops, unbridged split-ground (with optocoupler/digital-isolator exemption), split-moat crossing away from `0Ω` star bridge; automatic `DIFF_PAIR_UNCOUPLED`, `DIFF_PAIR_LENGTH_SKEW`, `DIFF_PAIR_IMPEDANCE_MISMATCH`; `SILKSCREEN_OUT_OF_BOARD`, `SILKSCREEN_OVERLAP_PAD`, `POUR_COVERAGE_ANOMALY`; single-ended high-speed clock reference-plane splits & `GND↔GND` return vias vs `GND↔PWR` stitching caps; IPC-2152 power trunk ampacity, DC-DC `SW` hot-loop area (`mm²`), ESD/TVS routing order, board-edge GND fence.

### Advanced Layout, 6–8L SoC & Multi-Part ICs (Rules #80–#87)
- **#80 `POWER_IR_DROP_EXCESSIVE`** (`ir_drop.py`): 1D trace+via+pour-bypass DC voltage drop & temperature rise model (discloses assumed vs overridden load currents).
- **#81 `COMPONENT_BODY_OVERLAP`**: Layer-48 footprint body intersection on same board side (catches tall parts buried under modules that copper-only DRC misses).
- **#82 `BUS_GROUP_TIMING_SKEW`** (`bus_timing.py`): Piecewise picosecond `ToF (ps)` distinguishing outer microstrip (`ε_eff`), inner stripline (`ε_r`), and via Z-delay to catch cross-layer velocity traps across `LPDDR4/DDR`, `eMMC`, `SDMMC`, `MIPI`, `HDMI`, `RGMII`, `USB3/PCIe`.
- **#83 `STRIPLINE_DUAL_REF_PLANE_SPLIT`**: Simultaneous upper & lower reference-plane splits on 6–8L inner striplines.
- **#84 `HS_VIA_STUB_RESONANCE`**: High-speed through-via stub length & GHz `λ/4` notch / `λ/16` SI onset resonance from `LAYER_PHYS`.
- **#85 `PMIC_POWER_VIA_ARRAY_UNDERSIZED`** (`pmic_audit.py`): Multi-rail PMIC + external DC-DC power tree & IPC-2152 clustered via-barrel ampacity.
- **#86 `BGA_BACKSIDE_DECOUPLING_SPARSE`**: Backside high-frequency decoupling coverage under BGA/SoC/DDR footprints.
- **#87 `IC_MISSING_POWER_OR_GROUND_RAIL`** (`CRITICAL`): Multi-pin active ICs (`>= 8` pads) missing power or ground/negative-return (`GND`/`-V`/`VEE`) nets.

### Wave-2 Deep Engineering Defenses (Rules #88–#98 in Preflight + 6 Standalone)
- **#88 `MLCC_DC_BIAS_DERATING_CRITICAL`** (`supply_chain_alt.py`): Class-II/III (`X5R`/`X7R`/`Y5V`) effective capacitance collapse `C_eff(V_dc)` under DC bias; enforces TDK metric `C0603 → EIA 0201`, C0G/NP0 & `≤1%` resistor preservation, pin-exact IC cross-referencing, and MCU ISA compatibility.
- **#89–#94 Thermal & 3D MCAD** (`thermal_mcad.py`): `THERMAL_RUNAWAY_RISK` (steady-state `T_J = T_amb + P_diss · R_θJA(copper_area, thermal_vias)` without clamping away LDO over-current), `MECHANICAL_ANCHOR_SHIFTED` (locks USB/RJ45/SMA/barrel/mounting holes), `MCAD_Z_HEIGHT_EXCEEDED`, `MCAD_MATING_OVERHANG_COLLISION`, `MCAD_CONNECTOR_MATING_BLOCKED`, `UI_ACTUATION_BLOCKED_BY_OVERHANG`.
- **#95–#98 Cross-Page Schematic Semantics** (`sch_semantic_graph.py` + `sch_semantic_audit.py`):
  - `CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT`: 3.3V↔1.8V mismatch, 5V→non-FT 3.3V pin, `ALWAYS_ON → SWITCHED` back-powering.
  - `I2C_SLAVE_ADDRESS_COLLISION`: 7-bit slave address map + strap-resistor tracing + `TCA9548A` mux isolation + multi-address blocks (`AT24C16C`).
  - `PMIC_POWER_SEQUENCING_VIOLATION`: `PG → EN` deadlock cycles, `V_EN > V_IN + 0.5V` LV CMOS hazard, core-before-IO sequencing.
  - `ANALOG_ADC_FRONTEND_LOGIC_ERROR`: ADC divider over-range (with E24 resistor fix), over-rail/negative op-amp & ADC inputs, unfiltered external `VREF+`.
- **Standalone PDN Rules (2)** (`pdn_impedance.py`): `PDN_TARGET_IMPEDANCE_EXCEEDED` and `PDN_ANTI_RESONANCE_SPIKE` across `10 kHz – 500 MHz`, solving `Z_target = Vdd · ripple% / ΔI_step` with DC-bias `C_eff`, ESR, 4L PWR+GND via loop inductance, VRM RL branch, and inter-plane `C_plane`.
- **Standalone Firmware Pinmux & DMA Rules (4)** (`fw_pinmux_sync.py`): `FW_PIN_AF_INCOMPATIBLE`, `FW_PIN_DOUBLE_ASSIGNED`, `FW_DMA_CHANNEL_CONFLICT` (with bipartite augmenting-path reallocation), `FW_PERIPHERAL_INSTANCE_SPLIT` across STM32 `.ioc`, Linux/Zephyr `.dts`/`.dtsi`, and ESP-IDF/C `pins.h`.

### Project/Team Rules Charter (`rfpilot.rules.yaml` — `team_rules.py`)
Auto-discovered from the project directory or parent folders and injected into both `BoardConstraintSet` and `preflight_check`:
- `TEAM_RULE_FORBIDDEN_PACKAGE`: Flags disallowed packages (e.g. `0201`, `01005`, `BGA`, `WLCSP`).
- `TEAM_RULE_FORBIDDEN_PART`: Flags blacklisted LCSC IDs / MPN patterns.
- `TEAM_RULE_FAB_PROCESS_VIOLATION`: Enforces team/fab minimum trace width, trace spacing, via drill, annular ring, and board-edge clearance.
- `TEAM_RULE_SILKSCREEN_TOO_SMALL`: Enforces minimum silkscreen designator height / stroke width.
- `TEAM_RULE_THERMAL_LIMIT_EXCEEDED`: Applies team-specified maximum `T_J` / temperature-rise ceilings.

## 2. Core Physics Equations & Boundaries

| Domain | Formula / Model | Known Scope Boundary |
| :--- | :--- | :--- |
| Transmission Lines | Hammerstad-Jensen + Kirschning-Jansen (microstrip & coupled microstrip), Wheeler / Cohn (stripline), Ghione-Naldi (CPWG), Gauss AGM (CPW) | Quasi-TEM `DC ~ 12 GHz`; not a 3D full-wave FEM (HFSS/CST) for `> 24 GHz` mmWave or antenna far-field patterns. |
| Critical Length | `L_crit = (t_r · v_p) / 6`, `v_p = c / √ε_eff` | Uses datasheet `t_r` and local `LAYER_PHYS` dielectric; flags fallback if `LAYER_PHYS` missing. |
| PDN Target Impedance | `Z_target = (V_dd · ripple_tol) / ΔI_step`, parallel `Y_PDN(f) = Y_VRM + Y_plane + Σ Y_cap_i(f)` | Lumped + cavity analytical model; discloses measured geometry vs assumed `ΔI_step` / VRM parameters. |
| Steady-State Thermal | `T_J = T_amb + P_diss · R_θJA(A_cu, N_via)` | Natural convection analytical PCB estimate; does not model forced airflow / 3D heatsinks (CFD). |
| DC IR-Drop | 1D copper trace + via + pour-bypass resistor network | Discloses assumed load currents unless overridden; not a 3D copper FEM. |
