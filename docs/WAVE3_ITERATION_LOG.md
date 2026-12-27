# RF-Pilot for EasyEDA — Wave 3 Self-Evaluation & Red-Team Iteration Log

> Branch: `wip/wave3-done` (branched cleanly from `checkpoint/wave2-done` @ `6f25336`)
> Scope: 100% pure-Python offline architecture refactor, engineering loop closure, zero-build HTML5+SVG+CSS+JS interactive showcase, AST health guards, and independent Red-Team verification. Live `lceda-pro` benchmarks and `benchmarks/LEADERBOARD.md` remain untouched for main-PC sign-off.

---

## 6-Dimension Scoring Rubric (0–100)

- **D1 架构健康度**：模块化拆分（核心 façade ≤ 250 行、子模块职责单一）、`0` 业务静默 `except Exception: pass`、工具注册中心与器件真值表单一数据源。
- **D2 物理严谨与透明度**：零伪料号/脚位漂移、明确区分实测几何参数（`measured_geometry`）与经验/默认估算假设（`assumed_parameters` + `override_hints`）、不放宽物理公式阈值。
- **D3 工程闭环完整度**：Wave-2 检出的 MLCC 直流偏压降容、ADC 分压超量程（E24 阻值三端同步）、稳态热失控与 PDN 阻抗超标全面接入 `reshape_planner` HITL 提案闭环，并支持团队规则本 `rfpilot.rules.yaml` 注入约束与体检。
- **D4 Agent / Skill / CLI 易用性**：低 Token 渐进式 `SKILL.md` + 意图路由 + `references/` 按需手册、38 个 MCP/Orchestrator 工具 100% 零漂移对齐、38/38 CLI 子命令对称暴露。
- **D5 评委开箱体验**：干净环境 `pytest` 0 失败、`README.md` 顶部精简视觉导览与效果图、单命令离线交互式 `rf-pilot showcase` 聚合演示页（HTML5 + SVG + CSS + 原生 JS，零构建门槛）。
- **D6 回归与向后兼容防护**：全仓离线单测 0 失败、`test_code_health_guards.py` AST 静态守护、4 大拆分模块所有公开/私有符号及 `monkeypatch` 路径 100% 向后兼容。

---

## Score Evolution Overview

| Round | Focus | D1 架构 | D2 物理 | D3 闭环 | D4 易用 | D5 开箱 | D6 兼容 | Red-Team (P0/P1) | Offline Pytest |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Phase 1 Baseline** | 4 大文件拆分 + 静默吞错清零 (`38→0`) + `tool_registry.py` + `SKILL.md` 瘦身 + `rfpilot.rules.yaml` | 88 | 80 | 82 | 83 | 76 | 91 | Pending | `316 passed, 27 skipped, 0 failed` |
| **Phase 2 Round 1** | 器件真值表零漂移校验 (`verified_parts.py`) + Wave-2 → `reshape_planner` 提案闭环 (`wave2_reshape_bridge.py`) + 物理报告 `model_transparency` | 91 | 91 | 92 | 84 | 78 | 93 | Pending | Targeted `38 passed, 0 failed` |
| **Phase 2 Round 2** | 38/38 CLI↔MCP 对称补齐 + AST 守护 + 零构建交互式 HTML5/SVG `rf-pilot showcase` + `docs/assets/*.png` 与 `README.md` 视觉导览升级 | 93 | 92 | 92 | 93 | 92 | 95 | Round 1: `P0=3, P1=11, P2=5` | `322 passed, 27 skipped, 0 failed` |
| **Phase 2 Round 3** | 根治红军 B 首轮全部 3×P0 + 11×P1 + 5×P2（7 表器件零漂移、ADC/MLCC 换料安全门、YAML/团队规则本/非松弛约束/`cost_down` 联动、`model_transparency` 严格分离、`showcase` 键名与防 NaN）+ 补齐高对抗回归测试 | 95 | 96 | 95 | 95 | 95 | 97 | B Round 2: `P0=0, P1=8`; A Round 1: `P0=2, P1=6` | `324 passed, 27 skipped, 0 failed` |
| **Phase 2 Round 4 (Wave 3 Sign-Off)** | 根治双线红军全部 2×P0 + 14×P1 + 可落地 P2（`tool_registry` 多联合合法 JSON Schema、`validate_with_lceda` 临时副本严格只读、`SubprocessError`/`PdfReadError`/`GEOSException`、末轮自愈重铺铜与 `format_ok`、`validate-lceda` 退出码、`0201` 前导零、`str(None)` 修复、`MP1584EN` 9 脚/1MHz 对齐、`total_after` 展示与 `fmtNum(null)`） | **97** | **96** | **96** | **97** | **96** | **98** | **双线 `APPROVED`: `P0=0, P1=0`** | **`324 passed, 27 skipped, 0 failed`** |
| **Wave 3.5 Polish (Round 1 Pre-Audit)** | 全仓 `pyflakes src tests = 0`（含根治 `stackups.py:334` 漏导 `Any`）+ 永久 `pyflakes` 守护；`reshape_planner` 拆分（`2400→879L` + `reshape_executor` + `mcu_swap.verify_post_mcu_swap_convergence`）；`execute_board_reshape(..., firmware_path=...)` / `--firmware` 自动生成 `git apply` 补丁闭环；`team_rules` `FILL` 间距+密集层警告+`preflight` 单次 `ThermalAuditReport` 复用；Showcase 2.0 升级 7 标签页；`README.md` 速览矩阵与 `<details>` 折叠优化 | 97 | 97 | 97 | 98 | 97 | 98 | A Round 1: `P0=0, P1=3, P2=3`; B Round 1: `P0=0, P1=6, P2=5` | `327 passed, 27 skipped, 0 failed` |
| **Wave 3.5 Final Sign-Off (Round 2 & Round 3)** | 根治双线红军全部 10×P1 + 10×P2（含 R2-P1-1 `gpio_remaps_executed` 门禁与无 `pin_meta` 板 datasheet diff 兜底、R2-P2-1 `SPI_IO0/GPIO12` 正则分层、R2-P2-2 全局 UTF-8 BOM 剥离与 `.overlay` 检测、EasyEDA V3 JSON `Device` 解包、Tab 2 镂空铜皮 `evenodd`、Tab 7 `file://` 剪贴板降级与 `fmtFreq`/`fmtZ(null)` 归零、密集层结构化 `INFO` 发现、CLI 幻觉参数清零、串/并行双路径单次热审计复验） | **99** | **98** | **99** | **99** | **99** | **99** | **双线 `APPROVED`: `P0=0, P1=0, P2=0`**（Track A R3 `P0=0, P1=0, P2=0`; Track B R2 `P0=0, P1=0, P2=1` 已抛光归零） | **`328 passed, 27 skipped, 0 failed`** |

---

## Detailed Round Notes

### Phase 1 Baseline (Wave 3 Structural Refactor)
1. **4 Fat Files Decomposed (Thin Backward-Compatible Facades)**:
   - `src/rf_pilot/eprj3/parser.py`: `3,221 → 70` lines (`pcb_reader.py`, `pcb_patcher.py`, `pcb_patcher_footprints.py`).
   - `src/rf_pilot/eda/lceda_cli.py`: `4,104 → 78` lines (`lceda_bridge.py`, `lceda_drc.py`, `lceda_lcsc.py`, `lceda_live_canvas.py`, `lceda_live_sch.py`, `lceda_live_sch_js.py`), preserving `LcedaCli` mixin composition and facade `monkeypatch` indirections.
   - `src/rf_pilot/engine/layout_router.py`: `4,195 → 92` lines (`router_astar.py`, `router_diff_tune.py`, `router_silkscreen.py`, `router_orchestrator.py`).
   - `src/rf_pilot/engine/cross_pkg_upgrade.py`: `3,168 → 64` lines (`upgrade_sch_builder.py`, `upgrade_pcb_helpers.py`, `upgrade_pcb_layout.py`, `upgrade_orchestrator.py`), eliminating ~240 lines of duplicated Stage-3 self-heal logic in favor of `self_heal.verify_and_self_heal_pcb`.
2. **Silent Broad `except` Eliminated (`38 → 0`)**:
   - Audited and fixed 35 `except Exception: pass` and 3 `except Exception: continue` occurrences across 15 modules; added AST guard suite `tests/test_code_health_guards.py` enforcing `0` silent broad excepts, file line ceilings, and `0` `SyntaxWarning`.
3. **Single-Source-of-Truth Tool Registry (`src/rf_pilot/tool_registry.py`)**:
   - Canonical 38-tool `TOOL_REGISTRY` auto-generates both `mcp_server.py` (`2,242 → 1,432` lines) wrappers (dynamic `monkeypatch`-safe) and `agent/orchestrator.py` (`1,122 → 272` lines) OpenAI schemas & dispatch table.
4. **Low-Token `SKILL.md` + `references/` + Team Charter (`rfpilot.rules.yaml`)**:
   - Slimmed root `SKILL.md` to 77 lines with Intent Decision Router + `references/tools_catalog.md`, `references/rules_and_physics.md`, `references/workflows.md`.
   - Added zero-dependency YAML parser + strict v1 schema validator in `src/rf_pilot/engine/team_rules.py` and `rfpilot.rules.example.yaml`, wired into `BoardConstraintSet` (tighten-only) and `preflight_check`.
5. **Honest Remaining Gaps After Phase 1**:
   - D2 (80): Embedded part catalogs across 4 modules lacked automated cross-module consistency checks; PDN/Thermal/IR-Drop outputs mixed measured geometry and assumed heuristics in flat fields.
   - D3 (82): Wave-2 findings (`MLCC_DC_BIAS_DERATING_CRITICAL`, `ANALOG_ADC_FRONTEND_LOGIC_ERROR`, `THERMAL_RUNAWAY_RISK`, failing PDN rails) appeared in preflight/standalone tools but were not bridged into `plan_board_reshape` actionable proposals.
   - D4 (83): 5 of 38 tools (`inspect_project`, `list_stackups`, `calculate_impedance`, `diagnose_diff_pair`, `validate_with_lceda`) had empty `cli_command` in `tool_registry.py` and no matching CLI subcommand; `cli.py:50` still had `"JLC Agent"`.
   - D5 (76): `README.md` top was text-dense with no visual preview gallery or architecture diagram, and there was no single-command offline judge showcase page (`rf-pilot showcase`).

---

### Phase 2 Round 1 (D2 + D3 Closure: Parts Integrity, Model Transparency & Wave-2 Reshape Bridge)
1. **Unified Verified Parts Integrity (`src/rf_pilot/data/verified_parts.py`)**:
   - Added cross-module lookup (`lookup_verified_part`) and `audit_parts_catalog_integrity()` verifying all embedded catalogs (`lceda_lcsc`, `pdn_impedance`, `supply_chain_alt`, `interface_expansion`) for fake placeholder C-numbers (`C99xxxx+`), conflicting MPN/package/voltage definitions, and missing required fields. Guarded permanently in `tests/test_code_health_guards.py`.
2. **Wave-2 → `reshape_planner` Actionable Proposal Bridge (`src/rf_pilot/engine/wave2_reshape_bridge.py`)**:
   - Wired into `plan_board_reshape` without bloating `reshape_planner.py`:
     - `MLCC_DC_BIAS_DERATING_CRITICAL` → same-package Basic Part `bom_3way_sync` or package-upscale `MANUAL_REVIEW` (protecting caps from cost-down regression).
     - `ANALOG_ADC_FRONTEND_LOGIC_ERROR` (`adc_divider_overrange`) → executable `P0_CRITICAL` E24 resistor `bom_3way_sync` (end-to-end verified on Case 5 copy!).
     - `THERMAL_RUNAWAY_RISK` → actionable `MANUAL_REVIEW` referencing `plan_power_topology_swap` with copper/via metrics.
     - Failing PDN rails → `P1_RECOMMENDED` decoupling kit proposals with peak-reduction dB and honest loop-inductance placement note.
3. **Explicit Physics `model_transparency` (`pdn_impedance.py`, `thermal_mcad.py`, `ir_drop.py`)**:
   - Every physics report now explicitly separates `measured_geometry` from `assumed_parameters` and exposes `override_hints` so engineers and judges immediately see what came from real `.epcb2` geometry vs analytical assumptions.
4. **Bugs Caught & Fixed During Round 1**:
   - Fixed `_FAKE_LCSC_RE` in `verified_parts.py` so legitimate 4-digit LCSC ID `C9900` (`CJ6206P332MR`) is not misclassified as a fake `C999999` placeholder.
   - Fixed `ComponentZHeightProfile.height_source` attribute reference in `ThermalMcadReport.to_dict()`.
   - Pruned 7 pre-existing unused imports in `reshape_planner.py` (`pyflakes = 0` on all touched modules).
5. **Remaining Gaps Targeted for Round 2**:
   - D4 (84): Add the 5 missing CLI subcommands (`inspect`, `list-stackups`, `calc-impedance`, `diagnose-diff`, `validate-lceda`) for 38/38 CLI ↔ MCP parity + fix `"JLC Agent"` terminology.
   - D5 (78): Build zero-build interactive HTML5 + SVG + CSS + vanilla JS `rf-pilot showcase` generator + generate crisp `docs/assets/*.png` previews + add visual top tour & Mermaid diagram to `README.md`.

---

### Phase 2 Round 2 (D4 + D5 Closure: 38/38 CLI Parity, Zero-Build Interactive Showcase & README Visual Tour)
1. **38/38 CLI ↔ MCP Symmetry (`src/rf_pilot/cli.py`, `src/rf_pilot/tool_registry.py`, `tests/test_code_health_guards.py`)**:
   - Added all 5 missing CLI subcommands (`inspect`, `list-stackups`, `calc-impedance`, `diagnose-diff`, `validate-lceda`) plus `showcase`, wired into `TOOL_REGISTRY` (`38/38` non-empty `cli_command`), fixed `"JLC Agent"` → `"EasyEDA Agent"` on `cli.py:50` and `cli.py:165`.
   - Upgraded `test_code_health_guards.py` with an AST parser over `cli.py` guaranteeing every single tool in `TOOL_REGISTRY` resolves to a real `sub.add_parser(...)` entry permanently.
2. **Zero-Build Interactive HTML5 + SVG + CSS + Vanilla JS Showcase (`src/rf_pilot/report/showcase_report.py`)**:
   - Single offline command `rf-pilot showcase --cases-dir cases --out output/showcase` runs real engines on bundled Cases 1, 2, 3, and 5 (never modifying `cases/`) and outputs a self-contained 5-tab dark-mode interactive dashboard (`showcase_index.html` + `showcase_manifest.json` + per-case SVG reports + 3 high-res PNGs).
   - Tab 3 renders a live interactive log-log SVG PDN impedance explorer (rail switcher pills, baseline/optimized/target toggles, mouseover crosshair + floating tooltip, `model_transparency` cards).
   - Tab 5 renders interactive HITL proposal tier filter pills (`ALL`/`P0_CRITICAL`/`P1_RECOMMENDED`/`P2_OPTIMIZE`/`MANUAL_REVIEW`), live search, confirmation-gate selection counter, and V1→V2 visual diff.
3. **Committed Visual Preview Assets & `README.md` Top Upgrade (`docs/assets/*.png`, `README.md`)**:
   - Exported & visually verified 3 crisp high-res PNG previews (`pdn_impedance_case5.png`, `thermal_mcad_case5.png`, `project_diff_case5.png`).
   - Added 30-second judge quickstart (`rf-pilot showcase`), embedded visual results gallery, and a Wave-3 Mermaid modular architecture diagram at the top of `README.md`.
   - Fixed 3 broken CLI doc flags discovered in the legacy README (`pdn-analyze --png`, `thermal-mcad --png`, `pull-project --name`).
4. **Next Action**:
   - Pass full-repo offline `pytest -q`, then invoke an independent high-rigor Chief Red-Team subagent to adversarially audit every Wave-3 file, compatibility hook, physics edge case, YAML/showcase edge case, and Skill accuracy.

---

### Phase 2 Round 3 (Red-Team Round 1 Remediation: 3×P0 + 11×P1 + 5×P2 → 0)
Independent Red-Team Auditor B (`Model="pro"`) uncovered **`P0 = 3, P1 = 11, P2 = 5`** (`CHANGES_REQUESTED`), every single one fixed and locked with regression tests:
1. **P0-1 (1,085× LCSC ID Collision `C23182` & Cross-Table Drift)**:
   - Verified via official LCSC/JLCPCB ground truth: `C23182` = `0603WAF470JT5E` (`47Ω`), `C23196` = `0603WAF5102T5E` (`51kΩ` Basic Part), `C51118` (`AP2112K-3.3TRG1`) = `Extended Part`, `C14259` (`MP1584EN-LF-Z`) = `SOIC-8-EP`.
   - Reconciled `power_topology.py` and `supply_chain_alt.py`, lifted `_DC_BIAS_SAFE_MLCC_POOL`, and expanded `verified_parts.py` (`lookup_verified_part` + `audit_parts_catalog_integrity`) to cross-check ALL **7** embedded part tables with 0 drift.
2. **P0-2 (Blank-LCSC ADC Divider `bom_3way_sync` SMT Hazard)**:
   - `wave2_reshape_bridge.py` now consults both `_OFFLINE_VERIFIED_JLCPCB_CATALOG` and `_JLC_BASIC_RES_0603`, emits `MANUAL_REVIEW` whenever no verified Basic Part LCSC ID exists, and `reshape_planner.py` adds an executor guard refusing to overwrite `Value` without a matching `lcsc_id` when a legacy `Supplier Part` exists.
3. **P0-3 (MLCC DC-Bias Swap Leaving Empty `Value`/`Manufacturer`/`Package`)**:
   - Populated `"value"`, `"manufacturer"`, and `"package"` in `_recommend_dc_bias_safe_mlccs` and `wave2_reshape_bridge.py` (with `lookup_verified_part` fallback), explicitly surfacing nominal capacitance changes (`10uF → 22uF`) in title & summary.
4. **P1-1 ~ P1-5 & P2-5 (`team_rules.py` + `constraints.py` + `cost_down.py` + `preflight.py`)**:
   - Hardened pure-Python YAML parser: UTF-8 BOM (`utf-8-sig`), scientific floats (`5e0`), negative industrial `ambient_c` (`[-55, 150]`), `math.isfinite()` guard, inline YAML mappings, quoted keys/escaped quotes, duplicate-key & trailing-junk rejection, strict string validation for `team_name`/`default_fab`.
   - Fixed `discover_team_rules` for dotted directories (`proj.v2/`), BGA family prefix matching (`TFBGA`/`FBGA`/`LFBGA`/`UFBGA`/`DSBGA`), tight MPN token matching, `"LCSC Part"`/`"DeviceName"` reading, real `STRtree` `min_space_mil` & arc/via/fill edge checks, component `(x,y)` fallback for `x=None` silkscreen ATTRs, stroke-only message branching, and thermal deduplication when team defaults match base `thermal_mcad`.
   - Hardened `constraints.py` so `rfpilot.rules.yaml` strictly tightens (`max` / `min`) and NEVER relaxes baseline floors; wired `is_part_preferred` / `is_part_forbidden` / `forbidden_packages` directly into `cost_down.py`.
5. **P1-6 & P1-7 (`reshape_planner.py` + `wave2_reshape_bridge.py`)**:
   - Propagated Wave-2 `w2_prot` BEFORE `cost_down` even when `goals=["cost_down"]` or `["power_upgrade"]`; moved `covered_keys.add(fkey)` inside `if emitted_any:`; aligned manual PDN bridging items to `tier="MANUAL_REVIEW"`.
6. **P1-8, P1-9, P2-1, P2-2 (`showcase_report.py`)**:
   - Fixed Tab 5 real diff keys (`added_components_count`, `modified_components_count`, `eliminated_findings_count`, `after_findings_count`, `feeder_fee_delta_cny`), Tab 3 `dc_bias_loss_pct` & `a.rationale`, `allow_nan=False` JSON sanitization, JS finite-positive SVG filtering + `rect.width > 0` guard, empty-state UI, `cases/` immutability guard, dynamic `{tool_count}` & `<code>` tags, and dynamic `tj_warn_c`/`tj_max_c` colors.
7. **P1-10 & P1-11 (`pdn_impedance.py`, `thermal_mcad.py`, `ir_drop.py`, `references/workflows.md`, `cli.py`, `tool_registry.py`, `SKILL.md`)**:
   - Strictly gated `measured_geometry` on real `LAYER_PHYS` / measured pours (moving fallback stackup & board thickness into `assumed_parameters`), exposed all empirical model constants, fixed `references/workflows.md` kwarg names (`max_top_z_mm`, `part_or_lcsc`), fixed `cli.py:165` `"EasyEDA Agent"`, and standardized rule counts (`103` preflight / `109` total).

---

### Phase 2 Round 4 & Final Dual-Track Red-Team Sign-Off (`P0 = 0, P1 = 0` — `APPROVED`)
Two independent high-rigor Red-Team auditors ran parallel adversarial audits on the Round-3 codebase:
- **Red-Team Auditor A (Architecture & Backward Compatibility)**: Surfaced `P0 = 2, P1 = 6, P2 = 6` (`tool_registry.py` multi-union `type: "string" + "items"` invalid JSON Schema; `validate_with_lceda` live `save()` mutating `cases/`; narrowed `except` tuples missing `subprocess.SubprocessError` / `pypdf.errors.PdfReadError` / `shapely.errors.GEOSException`; `self_heal.py` terminal-round repour & `format_ok=False` when `validate_erc_drc=False`; `validate-lceda` CLI exit code ignoring DRC/ERC failures; PyYAML vs lite duplicate-key parity; plus `parser._USEFUL_DEVICE_ATTR_KEYS`, `test_universal_mcu_contract` 4 submodules, `ast.Tuple` guard loophole, CLI error exits, `SKILL.md:37`, stray `wave2-done.bundle`).
- **Red-Team Auditor B (Physics, Rules & Showcase, Round 2)**: Confirmed `P0 = 0` and surfaced `P1 = 8, P2 = 8` (`showcase_report.py` reading `after_findings_count` instead of `risk_diff["total_after"]`; unquoted `[0201, 01005]` leading-zero stripping; `reshape_planner.py` `str(None) -> "None"` blocking LCSC-less `bom_3way_sync`; `+.inf`/`-.inf` raw `ValueError`; JSON fast-path duplicate keys; `[0201] [01005]` trailing container junk; JS `.toFixed()` on nullable PDN fields; `MP1584EN` `1000 kHz` + pin `"9": "EP_GND"` cross-table drift & expanded regulator/EIA verification in `verified_parts.py`).

Every single P0, P1, and actionable P2 across BOTH tracks was fixed, locked with dedicated regression tests, and verified in Round 4:
- **Auditor A Final Re-Audit**: **`P0 = 0, P1 = 0, P2 = 1` → `VERDICT: APPROVED`** (and that 1 docstring P2 was polished before final commit).
- **Auditor B Final Re-Audit**: **`P0 = 0, P1 = 0, P2 = 4` → `VERDICT: APPROVED`** (and both `README.md` rule counts and JS `fmtNum(null)` P2s were polished before final commit).
- **All Exit Criteria Satisfied**:
  - `D1 = 97, D2 = 96, D3 = 96, D4 = 97, D5 = 96, D6 = 98` (all `>= 90`)
  - Final dual-track independent Red-Team `P0 = 0, P1 = 0` (`APPROVED`)
  - `cases/`, `benchmarks/LEADERBOARD.md`, and `pyproject.toml` 100% untouched (`0` diff vs `checkpoint/wave2-done`)
  - Full-repo offline `pytest -q`: **`324 passed, 27 skipped, 0 failed`**; `test_code_health_guards.py` 6/6 PASS; `pyflakes = 0` on all new/modified Wave-3 files.

### Wave 3.5 Multi-Round Dual-Track Red-Team Audit & Final Zero-Defect Sign-Off

- **Track A (Architecture, Split & Firmware Loop, Round 1)**: `P0 = 0, P1 = 3, P2 = 3` (`CHANGES_REQUESTED`):
  - Fixed `A-P1-1`: Overriding `to_pin` via `item_overrides`/`--set` now resolves the overridden target pin's true signal/GPIO from `doc.component_pin_meta` and `sch_doc.get_component_pin_info` before falling back to `norm_params`, ignoring stale `to_pin_name`/`to_gpio`.
  - Fixed `A-P1-2`: Added `_infer_board_target_mcu(...)` in `reshape_executor.py` so boards like Case 5 (`ESP32-S3-WROOM-1-N16R8`) infer their actual MCU rather than falling back to classic `ESP32`; surfaces `post_validation_findings` and emits `eco_warnings` when `not valid`.
  - Fixed `A-P1-3`: Replaced single `\b`-bounded `_LOGICAL_PIN_RE` with family-prioritized non-alphanumeric-boundary regexes so Rockchip `GPIO1_B2_u`, `PB10_I2C2_SCL`, `GPIO35_FSPID` parse properly and `QSPI-IO2/PA7` yields `PA7`.
  - Fixed `A-P2-1..3`: Lazy schematic parse (`_rp._try_parse_sch`) gated to MCU-swap runs; dynamic `_rp._apply_rf_or_diff_to_patcher` & `evaluate_fn=_rp.evaluate_mcu_swap`; top-level `pad_belongs_to_comp_id` in `mcu_swap.py`; zero-`gpio_remap` runs perform read-only validation (`skipped_reason="no_gpio_remap_executed"`) without writing patch/header files; `ECO.md` Section 六 prints actual error strings; normalized LF line endings (`git diff --check HEAD` = 0) and removed stale untracked `wave2-3-done.bundle`.
- **Track B (Showcase 2.0, Team Rules, Preflight & Docs, Round 1 → Round 2 `APPROVED`)**: Round 1 `P0 = 0, P1 = 6, P2 = 5` → Round 2 **`VERDICT: APPROVED (P0 = 0, P1 = 0, P2 = 1)`** (and that 1 non-blocking `fmtFreq(null)`/`fmtZ(null)` P2 was also closed):
  - Fixed `B-P1-1`: `team_rules.py` uses `fill_to_geometry` (`fill_style in (0, 1, 2)`) with `GEOSException`/`ValueError`/`TypeError` + NaN guards and `.strip()` on net names (covering `fill.width > 0` copper expansion, whitespace-only nets, and malformed `FILL` without crashing).
  - Fixed `B-P1-2` & `B-P2-5`: Dense layers (`> _MAX_OFFLINE_SPACING_PRIMS`) emit BOTH a `WARNING` log AND a structured `INFO` (`NEEDS_MANUAL_CHECK`) `min_space_mil_skipped_dense` finding; spacing violation cap is per-layer with `"truncated": True`.
  - Fixed `B-P1-3` & `B-P2-1`: Showcase Tab 2 preserves polygon interior holes via `<path fill-rule="evenodd">` (fixing Case 2 Split-GND cutout), classifies ground nets via `is_ground_net_name`, prioritizes highlighted pads, filters copper layers, and computes length-weighted trace width averages.
  - Fixed `B-P1-4` & `B-P2-2` & `R2-P2-1`: Showcase Tab 7 adds `fallbackCopyText` (`<textarea>` + `document.execCommand("copy")`) for `file://` origins, escapes `<` as `\u003c` in inline JSON, guards `fmtFreq`/`fmtZ`/`fmtNum` against `null`/`undefined`/`""`/NaN, handles empty `cases/` cleanly, and explicitly labels Tab 6/7 live-computed synthetic fixtures.
  - Fixed `B-P1-5`: Eliminated leaked OS temp directory path (`rf_pilot_sem_demo_*`) from `showcase_index.html` using `source_path="rfpilot.rules.yaml"`.
  - Fixed `B-P1-6` & `B-P2-3`: Removed non-existent `--auto-refine` and `--name` CLI flags in `README.md` and `docs/ENGINEER_PROMPTS.md`, synced exact line counts (`parser.py 72L`, `reshape_executor.py 1682L`) and test counts (`328 passed, 27 skipped, 0 failed`).
  - Fixed `B-P2-4`: Pre-initialized `doc._layer_copper_geom_cache` before `warm_pool` in `preflight.py` and verified single-pass `audit_board_thermals` reuse on BOTH serial (`< 200`) and parallel (`>= 200`) branches.
- **Track A Round 2 → Round 3 `APPROVED`**: Round 2 caught 1 real regression (`R2-P1-1`) + 2 P2s (`R2-P2-1`, `R2-P2-2`) → Round 3 **`VERDICT: APPROVED (P0 = 0, P1 = 0, P2 = 0)`**:
  - Fixed `R2-P1-1`: Added independent `gpio_remaps_executed` counter in `reshape_executor.py` and passed `pin_migrations=fw_pin_migrations or None` so PCB-only boards without `component_pin_meta` + `to_pin` overrides never falsely skip with `no_gpio_remap_executed` and seamlessly fall back to PCB/datasheet pinout diff (`PA13 → PA6`).
  - Fixed `R2-P2-1`: Split `_GPIO_EXPLICIT_RE` (priority 3) ahead of `_IO_SHORTHAND_RE` (priority 4, excluding `_` immediately before `IO<N>`) so `SPI_IO0/GPIO12 → GPIO12`, `FSPID_IO0/IO35 → GPIO35`, `QSPI_BK1_IO0 → ""`.
  - Fixed `R2-P2-2`: Stripped UTF-8 BOM `\ufeff` globally in `fw_pinmux_sync._load_source_text` + added `"overlay"` to `_detect_format` (real `git apply` + BOM round-trip verified across `.ioc`/`.dts`/`pins.h`), and unwrapped EasyEDA V3 JSON `Device` strings in `_infer_board_target_mcu`.
- **Final Wave 3.5 Exit Verification**:
  - `D1 = 99, D2 = 98, D3 = 99, D4 = 99, D5 = 99, D6 = 99` (all `>= 98`)
  - Final dual-track independent Red-Team: **Track A Round 3 `APPROVED (P0 = 0, P1 = 0, P2 = 0)`**, **Track B Round 2 `APPROVED (P0 = 0, P1 = 0, P2 = 1 → polished to 0)`**
  - `pyflakes src tests` = 0, `git diff --check HEAD` = 0, `cases/` / `benchmarks/LEADERBOARD.md` / `pyproject.toml` 0 diff vs `checkpoint/wave2-done`, Node.js `vm.Script` + `fmtFreq`/`fmtZ(null)` PASS (`leaked=false`), full offline `pytest -q` = **`328 passed, 27 skipped, 0 failed`**.



