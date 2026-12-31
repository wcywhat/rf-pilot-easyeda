# RF-Pilot for EasyEDA — Rules, Physics Models & Team Charter Reference

## 1. Deterministic Rule Coverage Overview

RF-Pilot enforces **165+ distinct deterministic rule codes** across `preflight_check`, RF/differential analyzers, PDN, thermal/MCAD, CAM Gerber/Excellon, pre-route channel/plane-web budgets, cross-page schematic semantics, team charters (`rfpilot.rules.yaml`), and firmware pinmux verification.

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

### Wave-4 Analog, Pinout, RF Cascade, DFM & Pitfall-Memory Rules (10 Preflight Rules)
- **`PACKAGE_PINOUT_MISMATCH`** (`pitfall_memory.py`): Cross-checks physical footprint (`TO-252/DPAK`, `TO-220`, `SOT-223`, `TO-92`, `SOIC-8`, `SOT-23`/`SOT-89`/`SOT-23-5`, `SOP-16`/`SOP-8`/`MSOP-10`/`ESSOP-10`) against datasheet-verified pinouts (`LM317`, `AMS1117`, `78xx`/`78Lxx`/`79xx`, `XC6206`/`HT7333`, `CH340G/C/N/E/X/K`, `SOT-23` NMOS/PMOS).
- **`PITFALL_MEMORY_HIT`** (`pitfall_memory.py` + `default_pitfalls.yaml`): Layered deterministic YAML rules (builtin 16 industry pitfalls + user/project `rfpilot.pitfalls.yaml`) + Okapi BM25 search + zero-hardcoded custom multi-inheritance engineer profiles (`default_profiles.yaml`: `full`, `power`, `rf`, `highspeed`, `test_dfm` + arbitrary user profiles).
- **`RESISTOR_POWER_DERATING_EXCEEDED`** (`analog_dfm_audit.py`): Steady-state SMD power `P = V²/R` audited against 50% derating ceiling (`0201`=25mW, `0402`=31.25mW, `0603`=50mW, `0805`=62.5mW, `1206`=125mW); requires explicit rail voltages when subtracting two non-ground rails.
- **`AC_COUPLING_MISSING_DC_BIAS`**, **`OPAMP_CLASSB_VIRTUAL_GND_DEADBAND`**, **`UNUSED_OPAMP_PINS_FLOATING`** (`analog_dfm_audit.py`): High-Z AC-coupled inputs missing DC return resistor, single-supply Class-B (`LM321`/`LM358`/`LM324`) virtual-GND crossover deadband without dummy load, and floating unused op-amp channels.
- **`RF_CASCADE_BUDGET_VIOLATION`** (`analog_dfm_audit.py`): Stage-by-stage RF cascade gain/loss (exact 50Ω Pi/T ABCD pads), amplifier `P1dB` compression margin, and mixer LO drive window (`ADE-3G+`/`ADE-1`/`ADE-25`, `ERA-3+`/`SPF5189Z`/`MAR-6+`, with `model_transparency`).
- **`SMD_THERMAL_RELIEF_MISSING`**, **`FINE_PITCH_SOLDER_BRIDGE_RISK`**, **`INTERFACE_POLARITY_SILKSCREEN_MISSING`** (`analog_dfm_audit.py`): SMD pads directly tied to copper fills/pours (`connectMode == DIRECT`), fine-pitch solder-web `< 0.25 mm` bridging risk, and board-edge power/RF/header connectors missing polarity/direction silkscreen.

### Wave-4.3 Universal CAD/DFM, Exact Geometry, RF Bias-Tee & Schematic Rules (`cad_dfm_rules.py`, `package_pinout_geom.py`, `rlc_audit.py`, `sch_semantic_audit.py`)
- **Schematic Integrity & Spatial Pinout**: `SCH_ORPHAN_WIRE_GRAPHIC_LINE` (catches deleted-wire graphical `LINE` residues visually bridging different pins/nets); EasyEDA CW `-rotation` + `yAxisDirection=="up"` + multi-unit `PIN.partId` filtering; physical spatial TAB/lead pinout projection (`package_pinout_geom.py`) immune to DPAK/SOT-223 pad-numbering permutations.
- **Exact Copper/Mask Geometry & Manufacturing Gates**: Exact stadium `OVAL`, scaled `ELLIPSE`, rounded `RECT`, and `FOOTPRINT CANVAS (originX, originY)` subtraction; `MISSING_BOARD_OUTLINE`, `FLOATING_UNASSIGNED_VIA`, `UNPLUGGED_VIA_IN_SMD_PAD`, `COPPER_CLEARANCE_DRC_VIOLATION`, `SOLDER_MASK_OPENING_BRIDGE_RISK`, `ASYMMETRIC_CUSTOM_RULE_BINDING`, `SPARSE_GND_STITCHING_VIAS`, `PORT_LABEL_SILKSCREEN_MISPLACED`, `BOM_FOOTPRINT_INCONSISTENCY`.
- **Analog, Trimmer, BOM & RF Precision**: `BOM_VALUE_MPN_MISMATCH` (with Uni-Royal `J/K/L/M` sub-ohm & `±` tolerance stripping), `POTENTIOMETER_FLOATING_TERMINAL`, `REGULATOR_TRIMMER_OVERVOLTAGE_HAZARD`, `OPAMP_CAPACITIVE_LOAD_STABILITY_RISK`, `OPAMP_HIGH_DC_GAIN_OFFSET_RISK`, `OUTPUT_PORT_HIGH_SERIES_IMPEDANCE`, `DIGITAL_CONNECTOR_MISSING_GND_RETURN`, `RF_BIAS_TEE_BYPASS_OR_SRF_RISK`, `RF_DECAP_EXCEEDS_SRF`, `RF_GND_PAD_THERMAL_SPOKE_INDUCTANCE`, `NON_STANDARD_COPPER_POLY_TRACK`.

### Wave-4.4 Trust Hardening & Universal Redesign Engine (`wip/redesign-engine-v44`)
- **Full-Pin Bidirectional `SCH↔PCB` Parity (`sch_pcb_parity.py`, `SCH_PCB_NETLIST_MISMATCH` `CRITICAL`)**: Auto-wires `build_cross_page_schematic_graph` across `.epro2`/`.epru`/`.esch2`/`.eprj3` into `preflight_check`, `extract_circuit_digest`, `review_packet`, and `audit_board`; resolves `$1Nxx` anonymous nets via connected-component pin-set isomorphism so isomorphic internal nets never false-alarm while flagging true pin/net mismatches.
- **4-Tier Passive Value Parser & Word-Boundary DNP Exclusion (`passive_value_parser.py`)**: Extracts passive values via `Value/Resistance/Capacitance/Inductance/阻值/容值/感值` → `Comment` → `Name` (strictly rejecting bare SMD package codes `01005`..`2512`) → `DeviceName`/`LCSC Part Name`/`Manufacturer Part` (4-digit EIA & resistor codes), plus word-boundary `is_component_dnp` (`\b(DNP|DNI|NC|NM|NF|DO NOT POPULATE)\b` + `不焊|空贴` or `Add into BOM=no`, immune to `LM358NC`/`NTC`/`INDUCTOR`), excluding DNP parts from PDN and Bode simulation.
- **Official JLCPCB `2L/4L/6L+` Process Truth Table (`jlcpcb_capabilities.yaml`, `jlcpcb_capabilities.py`, `cad_dfm_rules.py`)**: Strictly separates **Via** vs **PTH Pad** capabilities; classifies 4L `0.30/0.40 mm` (`0.05 mm` annular ring), `0.25/0.35 mm`, `0.20/0.30 mm`, and `0.15/0.25 mm` legally and reports `CRITICAL` only on via annular ring `< 0.048 mm` or `OD <= ID` breakout.
- **`review_packet` Physical Vitals, Raw Anomaly Radar, Engineering Profile & Dual Report Export (`review_packet_vitals.py`, `audit_report_export.py`, `audit_board.py`)**: Injects compact `board_physical_vitals` (dimensions, layers, via buckets & JLCPCB tier, per-layer copper % + empty-layer hints, connector pin tables, SCH↔PCB parity), `raw_anomaly_radar` (non-standard layers, custom `RULE`s, orphans, missing connector/SMA silkscreens), and `board_engineering_profile`; exports formal Markdown + dark-theme HTML audit reports via `report_output_path` and unified `audit_board`.

### Wave-4.5 — Power/Isolation Hardening, Universal Surgery, CAM Gerber Audit, Native ARC & Modular Schematic Fanout (`wip/v45-full-upgrade`)
- **Power Electronics & Galvanic Isolation Audit Precision (`power_isolation_audit.py`, `thermal_mcad.py`, `sch_pcb_parity.py`, `rf_chain.py`)**:
  - **Galvanic Isolation Ground Whitelist (`ISOLATED_GROUND_BOUNDARY`, `INFO`)**: Recognizes isolated gate drivers (`UCC21520`/`SI823x`), optocouplers (`PC817`/`TLP*`), digital isolators (`ADuM*`/`ISO*`), isolated DC-DC bricks (`B0505S`/`B1515S`), and transformers bridging two ground domains (`GND` vs `PGND`); suppresses hazardous `0Ω` shorting advice and downgrades to `INFO` creepage reminder.
  - **Diode `SMA (DO-214AC)` RF Exclusion**: Excludes diodes/TVS (`D*`/`TVS*`, `DO-214AC/AB/AA`) from coaxial RF SMA connector matching so motor-inverter/power boards are never misclassified as `2.45 GHz` RF boards.
  - **`CAP_SAME_RAIL_VOLTAGE_CLIFF`**: Highlights low-voltage weak-link capacitors co-existing with higher-voltage capacitors on the same power bus (without double-counting caps already flagged `CRITICAL CAP_VOLTAGE_OVERSTRESS`).
  - **Power MOSFET / IGBT Thermal Evaluation**: Extends `thermal_mcad.py` steady-state `T_J` audit to `TO-220` / `TO-252` / `DFN5x6` power switching transistors.
  - **`SCH_MULTI_LABEL_SAME_WIRE`**: Classifies multiple net labels on a single schematic wire (e.g., `VSSA1` + `SW1`) separately instead of false `SCH_PCB_NETLIST_MISMATCH`.
- **4 High-Speed & PCB Layout Craftsmanship Rules (`layout_quality_geom.py`, `layout_quality_rules.py`)**:
  - `COPPER_ACUTE_OR_RIGHT_ANGLE_CORNER`: Exact 8-mil symmetric boundary-ghost hashing detecting trace/pour/fill acute acid traps (`< 85°`, `WARNING`) and RF/HS 90° bends (`88°..92°`, `INFO`), exempting collinear T-junctions & pad/via-buried vertices.
  - `SAME_LAYER_ACUTE_PAD_EXIT_OR_BRIDGE`: Rotated-pad oblique acute exits (`< 38°`, allowing standard `45°/90°` exits) and fine-pitch (`<= 35 mil`) long-edge solder-bridge ties.
  - `HS_GROUP_LAYER_SYNC_VIOLATION`: Differential-pair & synchronous SPI/QSPI layer split (`> 25%`) or unsynchronized vias (`> 150 mil`, exempting Type-C escape `<= 120 mil` and excluding low-speed async UART).
  - `KELVIN_FOUR_WIRE_ASYMMETRY`: Current-sense shunt (`0 < R <= 0.5Ω`) downstream power-bus tapping (`> 40 mil`) or Kelvin length asymmetry (`> 2.5×`).
- **Pure-Python CAM RS-274X Gerber & Excellon Visual Audit (`cam_gerber_parser.py`, `cam_gerber_audit.py`)**:
  - AST-safe RS-274X `%AM` macro evaluator (`1,4,5,20,21,22`, `$N` expressions, exposure polarity `1/0`), dual-`.DRL` coordinate+plated drill deduplication, post-drill real-copper neck erosion audit (`CAM_POST_DRILL_COPPER_NECK_VIOLATION`), solder-mask vs silkscreen collision audit (`CAM_SILK_OVER_MASK_OPENING`), and horizontally mirrored bottom assembly PNGs (`cam_bottom_assembly_flipped.png`) with CJK font rendering.
- **Pre-Route BGA Channel Capacity, Inner Plane-Web Budget & Shortest-Legal-Fanout Gate (`channel_budget.py`, `channel_fanout_gate.py`)**:
  - Computes pre-route BGA/QFP escape channel capacity, inner-plane via-perforation web severance (`plane_web_budget`), and enforces shortest-legal-fanout pad-adjacent via placement before routing.
- **Dual-Track Native `ARC` Routing, Declarative Sketch & Live Transaction Guard (`router_arc_geom.py`, `router_arc_tune.py`, `declarative_sketch.py`, `live_tx_guard.py`)**:
  - Emits native EasyEDA V3 tangent `ARC` corners & continuous circular-arc wave length tuning (`corner_style="arc"`); backs `declarative_plan` with upfront destructive-`output_dir` protection, `mutation_guard` pad-net rollback, and `live_tx_guard` (native rule sync/readback, dual-hash optimistic concurrency lock, atomic `CommandGroup`, centerline readback consistency).
- **Modular Chinese Function-Frame Schematic Pin-Fanout Builder (`sch_fanout_symbols.py`, `sch_fanout_builder.py`)**:
  - Generates clean grouped Chinese-title schematic frames with package-aware MOSFET pinouts (`TO-220/TO-252` `1=G/2=D/3=S` vs `SOT-23` `1=G/2=S/3=D`), IEEE top-positive / bottom-negative power placement, embedded footprints, and native `lceda-pro` `format=0 / ERC=0` compliance.

## 2. Core Physics Equations & Boundaries

| Domain | Formula / Model | Known Scope Boundary |
| :--- | :--- | :--- |
| Transmission Lines | Hammerstad-Jensen + Kirschning-Jansen (microstrip & coupled microstrip), Wheeler / Cohn (stripline), Ghione-Naldi (CPWG), Gauss AGM (CPW) | Quasi-TEM `DC ~ 12 GHz`; not a 3D full-wave FEM (HFSS/CST) for `> 24 GHz` mmWave or antenna far-field patterns. |
| Critical Length | `L_crit = (t_r · v_p) / 6`, `v_p = c / √ε_eff` | Uses datasheet `t_r` and local `LAYER_PHYS` dielectric; flags fallback if `LAYER_PHYS` missing. |
| PDN Target Impedance | `Z_target = (V_dd · ripple_tol) / ΔI_step`, parallel `Y_PDN(f) = Y_VRM + Y_plane + Σ Y_cap_i(f)` | Lumped + cavity analytical model; discloses measured geometry vs assumed `ΔI_step` / VRM parameters. |
| Steady-State Thermal | `T_J = T_amb + P_diss · R_θJA(A_cu, N_via)` | Natural convection analytical PCB estimate; does not model forced airflow / 3D heatsinks (CFD). |
| DC IR-Drop | 1D copper trace + via + pour-bypass resistor network | Discloses assumed load currents unless overridden; not a 3D copper FEM. |
| MNA Bode & SPICE | Exact complex Modified Nodal Analysis `A(jω)x = b` + single-pole finite-GBW op-amp VCVS | Small-signal linear AC; optional `ngspice`/LTspice `.cir` export when installed, transparent `python_mna_exact` fallback. |
| RF Launch Antipad | Parallel-plate + fringe pad capacitance `C_pad(H_before → H_after)`, shunt `S11` & `Z_pad = √(L/C)` | Analytical quasi-static estimate on adjacent reference layer (`PROHIBIT` `COPPER`/`PLANE`); does not replace 3D EM port solver. |
| Non-Rect Outlines | Exact Shapely `Polygon` from Layer-11 `POLY`/`ARC`/`LINE` + `buffer(-inset)` & perimeter sampling | Preserves circular, L-shaped, U-notched & concave outlines; falls back to bbox only on unclosed/degenerate drawings. |
