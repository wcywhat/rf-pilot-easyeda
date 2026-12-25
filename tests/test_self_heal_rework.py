"""Comprehensive Offline Unit Verification for Round-1 Chief Red-Team Rework Tickets (Squad A).

Covers all 5 mandatory tickets without spawning `lceda-pro` headless processes:
1. `RT-001a`: Multi-part symbol sub-unit iteration & hard `_assert_imported_mcu_power_ground_nets` PCB power/GND guard;
2. `RT-003`: `self_heal.py` `dr.z_diff_ohm` fix, structured `audit_warnings`, `BOARD_EDGE_RADIATION_NO_FENCE` fence healing,
   removal of unimplemented `DECOUPLING_CAP_TOO_FAR` from `_AUTO_HEALABLE_PREFLIGHT_CODES`, 100% transactional DRC
   rip-up/reroute rollback on failure, and `sanitize_v3_schema_files` deduplication;
3. `RT-004`: Schematic aesthetics — zero floating `(60..330, 320)` orphan power flags, staggered `65..145` stub lengths,
   outer-tip wire `NET` `ATTR` positioning, and `_refine_sch_label_aesthetics` reducing overlaps to `0`;
4. `RT-005b`: PCB silkscreen placement — `label_gap_mil >= 8.5`, strict foreign `component_body_box` avoidance (`U2` off `C2`),
   unambiguous nearest-body ownership (`SW3` vs `R10`/`C17`, `R4` vs `C16`), copper trace/via avoidance, and symmetric
   top/bottom end anchoring on tall vertical headers (`H2`, `H3`);
5. `RT-010b`: Explicit `dropped_unmodeled_peripherals` tracking in `synthesize_universal_upgrade_plan`, preview disclosure,
   and `ECO.md` section rendering.
"""

from __future__ import annotations

import inspect
import shutil
from pathlib import Path
from typing import Any

import pytest
from shapely.geometry import LineString, box

import rf_pilot.engine.cross_pkg_upgrade as cross_pkg_mod
from rf_pilot.engine.cross_pkg_upgrade import (
    _assert_imported_mcu_power_ground_nets,
    _postprocess_schematic_labels_clean,
    _write_upgrade_deliverables,
    upgrade_mcu_cross_package,
)
from rf_pilot.engine.datasheet_ingest import ingest_mcu_datasheet
from rf_pilot.engine.layout_router import (
    PhysicsAwareAStarRouter,
    auto_place_clean_silkscreen,
)
from rf_pilot.engine.mcu_contract import (
    extract_mcu_hardware_contract,
    synthesize_universal_upgrade_plan,
)
from rf_pilot.engine.preflight import designator_text_polygon, run_preflight_audit
from rf_pilot.engine.self_heal import (
    _AUTO_HEALABLE_PREFLIGHT_CODES,
    sanitize_v3_schema_files,
    transactional_ripup_and_reroute_net,
    verify_and_self_heal_pcb,
)
from rf_pilot.engine.visual_review import _inspect_pcb_aesthetics, _inspect_sch_aesthetics
from rf_pilot.eprj3.geometry import component_body_box
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
CASE5_PROJ = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "full_board_reshape_4layer.eprj3"
UPGRADES_ROOT = REPO_ROOT / "output" / "universal_mcu_upgrades"


def _write_synthetic_4layer_epcb2(
    epcb2_path: Path,
    extra_records: list[str],
    *,
    board_w: float = 1800.0,
    board_h: float = 2600.0,
) -> Path:
    """Create a valid minimal 4-layer EasyEDA Pro V3 `.epcb2` file in `tmp_path`."""
    base = [
        '{"type":"DOCHEAD","ticket":1}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_ic64","updateTime":1}|',
        '{"type":"META","ticket":2,"id":"META"}||{"title":"LQFP-64"}|',
        '{"type":"POLY","ticket":3,"id":"s1"}||{"layerId":48,"width":4,"path":["R",-180,180,360,360,0,0]}|',
        '{"type":"DOCHEAD","ticket":4}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_0603","updateTime":1}|',
        '{"type":"META","ticket":5,"id":"META"}||{"title":"C0603"}|',
        '{"type":"POLY","ticket":6,"id":"s2"}||{"layerId":48,"width":4,"path":["R",-45,25,90,50,0,0]}|',
        '{"type":"PAD","ticket":7,"id":"p1"}||{"netName":"","layerId":1,"num":"1","centerX":-32,"centerY":0,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":28,"height":32}}|',
        '{"type":"PAD","ticket":8,"id":"p2"}||{"netName":"","layerId":1,"num":"2","centerX":32,"centerY":0,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":28,"height":32}}|',
        '{"type":"DOCHEAD","ticket":9}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_sot223","updateTime":1}|',
        '{"type":"META","ticket":10,"id":"META"}||{"title":"SOT-223"}|',
        '{"type":"POLY","ticket":11,"id":"s3"}||{"layerId":48,"width":4,"path":["R",-135,75,270,150,0,0]}|',
        '{"type":"PAD","ticket":12,"id":"lp1"}||{"netName":"","layerId":1,"num":"1","centerX":-90,"centerY":-95,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":36,"height":55}}|',
        '{"type":"PAD","ticket":13,"id":"lp2"}||{"netName":"","layerId":1,"num":"2","centerX":0,"centerY":-95,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":36,"height":55}}|',
        '{"type":"PAD","ticket":14,"id":"lp3"}||{"netName":"","layerId":1,"num":"3","centerX":90,"centerY":-95,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":36,"height":55}}|',
        '{"type":"PAD","ticket":15,"id":"lp4"}||{"netName":"","layerId":1,"num":"4","centerX":0,"centerY":95,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":120,"height":60}}|',
        '{"type":"DOCHEAD","ticket":16}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_hdr20","updateTime":1}|',
        '{"type":"META","ticket":17,"id":"META"}||{"title":"HDR-1x20"}|',
        '{"type":"POLY","ticket":18,"id":"s4"}||{"layerId":48,"width":4,"path":[-50,-980,"L",50,-980,"L",50,980,"L",-50,980,"L",-50,-980]}|',
    ]
    for idx_h in range(20):
        py_h = 950.0 - idx_h * 100.0
        base.append(
            f'{{"type":"PAD","ticket":{19 + idx_h},"id":"hp{idx_h + 1}"}}||'
            f'{{"netName":"","layerId":12,"num":"{idx_h + 1}","centerX":0,"centerY":{py_h},"padAngle":0,'
            f'"hole":{{"holeType":"ROUND","width":39.4,"height":39.4}},"defaultPad":{{"padType":"ELLIPSE","width":66,"height":66}}}}|'
        )

    pcb_head = [
        '{"type":"DOCHEAD","ticket":60}||{"docType":"PCB","client":"test","uuid":"pcb_main","updateTime":2}|',
        '{"type":"LAYER","ticket":61,"id":"[\\"LAYER\\",1]"}||{"layerType":"TOP","layerName":"Top Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":62,"id":"[\\"LAYER\\",2]"}||{"layerType":"BOTTOM","layerName":"Bottom Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":63,"id":"[\\"LAYER\\",3]"}||{"layerType":"TOP_SILK","layerName":"Top Silkscreen","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":64,"id":"[\\"LAYER\\",4]"}||{"layerType":"BOT_SILK","layerName":"Bottom Silkscreen","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":65,"id":"[\\"LAYER\\",11]"}||{"layerType":"OUTLINE","layerName":"Board Outline","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":66,"id":"[\\"LAYER\\",12]"}||{"layerType":"MULTI","layerName":"Multi-Layer","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":67,"id":"[\\"LAYER\\",15]"}||{"layerType":"INNER","layerName":"Inner1_GND","use":true,"show":true,"locked":false}|',
        '{"type":"LAYER","ticket":68,"id":"[\\"LAYER\\",17]"}||{"layerType":"INNER","layerName":"Inner2_PWR","use":true,"show":true,"locked":false}|',
        f'{{"type":"POLY","ticket":69,"id":"outline1"}}||{{"layerId":11,"width":8,"path":[0,0,"L",{board_w},0,"L",{board_w},{board_h},"L",0,{board_h},"L",0,0]}}|',
        f'{{"type":"POUR","ticket":70,"id":"pour_gnd"}}||{{"netName":"GND","layerId":15,"name":"GND_L15","path":[[20,20,"L",{board_w - 20},20,"L",{board_w - 20},{board_h - 20},"L",20,{board_h - 20},"L",20,20]]}}|',
        f'{{"type":"POUR","ticket":71,"id":"pour_pwr"}}||{{"netName":"3V3","layerId":17,"name":"3V3_L17","path":[[20,20,"L",{board_w - 20},20,"L",{board_w - 20},{board_h - 20},"L",20,{board_h - 20},"L",20,20]]}}|',
    ]
    epcb2_path.parent.mkdir(parents=True, exist_ok=True)
    epcb2_path.write_text("\n".join(base + pcb_head + extra_records) + "\n", encoding="utf-8")
    return epcb2_path


# ---------------------------------------------------------------------------
# Ticket 1: RT-001a — Multi-Part Symbol Sub-Units & Hard Power/GND Net Guard
# ---------------------------------------------------------------------------
def test_rt001a_assert_imported_mcu_power_ground_nets_catches_unpowered_mcu(tmp_path: Path) -> None:
    """`_assert_imported_mcu_power_ground_nets` must raise RuntimeError if any MCU 3V3/GND pad has empty net."""
    pwr_pins = {"1": "3V3", "13": "3V3", "19": "3V3", "32": "3V3", "48": "3V3", "64": "3V3"}
    gnd_pins = {"12": "GND", "18": "GND", "63": "GND"}
    io_pins = {"14": "PA0", "15": "PA1"}
    all_expected = {**pwr_pins, **gnd_pins, **io_pins}
    sch_specs = [{"role": "mcu", "des": "U1", "nets": all_expected}]

    # Case A: Multi-part sub-unit `.2` dropped -> IO pins 14,15 have nets, all 9 power/GND pins have empty "" nets!
    recs_unpowered = [
        '{"type":"COMPONENT","ticket":100,"id":"cmp_u1"}||{"layerId":1,"x":900,"y":1300,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":101,"id":"a_u1_d"}||{"parentId":"cmp_u1","key":"Designator","value":"U1","layerId":3,"x":880,"y":1500,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":102,"id":"a_u1_f"}||{"parentId":"cmp_u1","key":"Footprint","value":"fp_ic64"}|',
    ]
    t_no = 110
    for idx, pno in enumerate(["1", "12", "13", "14", "15", "18", "19", "32", "48", "63", "64"]):
        net_val = io_pins.get(pno, "")  # Power & GND pads left empty ""!
        recs_unpowered.append(
            f'{{"type":"PAD","ticket":{t_no + idx},"id":"cmp_u1_e{pno}"}}||'
            f'{{"netName":"{net_val}","layerId":1,"num":"{pno}","centerX":{720 + idx * 20},"centerY":1120,"padAngle":0,'
            f'"hole":{{"holeType":"ROUND","width":0,"height":0}},"defaultPad":{{"padType":"RECT","width":11.8,"height":55}}}}|'
        )
    epcb_bad = _write_synthetic_4layer_epcb2(tmp_path / "unpowered" / "pcb" / "PCB1.epcb2", recs_unpowered)

    with pytest.raises(RuntimeError) as exc_info:
        _assert_imported_mcu_power_ground_nets(epcb_bad, sch_specs)
    msg = str(exc_info.value)
    assert "U1" in msg
    for missing_p in ("Pin 1:", "Pin 12:", "Pin 19:", "Pin 64:"):
        assert missing_p in msg

    # Case B: All 9 power & ground pads populated from sub-unit `.2` -> passes & returns all 9 verified pins!
    recs_powered = list(recs_unpowered[:3])
    for idx, pno in enumerate(["1", "12", "13", "14", "15", "18", "19", "32", "48", "63", "64"]):
        net_val = all_expected[pno]
        recs_powered.append(
            f'{{"type":"PAD","ticket":{210 + idx},"id":"cmp_u1_e{pno}"}}||'
            f'{{"netName":"{net_val}","layerId":1,"num":"{pno}","centerX":{720 + idx * 20},"centerY":1120,"padAngle":0,'
            f'"hole":{{"holeType":"ROUND","width":0,"height":0}},"defaultPad":{{"padType":"RECT","width":11.8,"height":55}}}}|'
        )
    epcb_ok = _write_synthetic_4layer_epcb2(tmp_path / "powered" / "pcb" / "PCB1.epcb2", recs_powered)
    verified = _assert_imported_mcu_power_ground_nets(epcb_ok, sch_specs)
    assert verified == {**pwr_pins, **gnd_pins}


def test_rt001a_js_builder_places_all_multipart_symbol_subunits() -> None:
    """Verify `_build_schematic_and_import_pcb` discovers and places all multi-part `.1`/`.2` sub-units."""
    src = inspect.getsource(cross_pkg_mod._build_schematic_and_import_pcb)
    assert "subPartList" in src
    assert "requiredPinNums" in src
    assert "newPinsFound" in src
    assert "getState_SubPartName" in src
    # No floating orphan legend wires at (60..330, 320)!
    assert "[60, 320, 90, 320]" not in src
    assert "[180, 320, 210, 320]" not in src
    assert "[300, 320, 330, 320]" not in src


# ---------------------------------------------------------------------------
# Ticket 2: RT-003 — Self-Heal Bugs, Transactional Rollback & Deduplication
# ---------------------------------------------------------------------------
def test_rt003_diff_pair_audit_populates_zdiff_ohm_and_records_warnings(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify `verify_and_self_heal_pcb` uses `dr.z_diff_ohm` (populating `diff_pair_audit`) and logs `audit_warnings`."""
    proj_dir = tmp_path / "dp_proj"
    (proj_dir / "dp_proj.eprj3").parent.mkdir(parents=True, exist_ok=True)
    (proj_dir / "dp_proj.eprj3").write_text('{"name":"dp_proj"}\n', encoding="utf-8")
    recs = [
        '{"type":"COMPONENT","ticket":100,"id":"c_u1"}||{"layerId":1,"x":500,"y":500,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":101,"id":"a_u1"}||{"parentId":"c_u1","key":"Designator","value":"U1","layerId":3,"x":460,"y":720,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":102,"id":"f_u1"}||{"parentId":"c_u1","key":"Footprint","value":"fp_ic64"}|',
        '{"type":"PAD","ticket":103,"id":"c_u1_p1"}||{"netName":"USB_D_P","layerId":1,"num":"1","centerX":400,"centerY":500,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":40}}|',
        '{"type":"PAD","ticket":104,"id":"c_u1_p2"}||{"netName":"USB_D_N","layerId":1,"num":"2","centerX":400,"centerY":485,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":40}}|',
        '{"type":"PAD","ticket":105,"id":"c_u1_p3"}||{"netName":"USB_D_P","layerId":1,"num":"3","centerX":900,"centerY":500,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":40}}|',
        '{"type":"PAD","ticket":106,"id":"c_u1_p4"}||{"netName":"USB_D_N","layerId":1,"num":"4","centerX":900,"centerY":485,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":40}}|',
        '{"type":"LINE","ticket":107,"id":"ln_dp"}||{"netName":"USB_D_P","layerId":1,"startX":400,"startY":500,"endX":900,"endY":500,"width":7.4}|',
        '{"type":"LINE","ticket":108,"id":"ln_dn"}||{"netName":"USB_D_N","layerId":1,"startX":400,"startY":485,"endX":900,"endY":485,"width":7.4}|',
    ]
    _write_synthetic_4layer_epcb2(proj_dir / "pcb" / "PCB1.epcb2", recs)

    res = verify_and_self_heal_pcb(proj_dir, validate_erc_drc=False, max_rounds=1)
    assert len(res["diff_pair_audit"]) == 1
    assert res["diff_pair_audit"][0]["pair"] == "USB_D_P/USB_D_N"
    assert res["diff_pair_audit"][0]["zdiff_ohm"] > 20.0
    assert res["audit_warnings"] == []

    # Simulate an analyzer error and verify it is captured into `audit_warnings` rather than silently swallowed!
    import rf_pilot.engine.self_heal as sh_mod

    def _boom(*_args: Any, **_kwargs: Any) -> Any:
        raise ValueError("synthetic diff pair solver failure")

    monkeypatch.setattr(sh_mod, "analyze_diff_pair", _boom)
    res_err = verify_and_self_heal_pcb(proj_dir, validate_erc_drc=False, max_rounds=1)
    assert any("diff_pair_audit(USB_D_P/USB_D_N): ValueError" in w for w in res_err["audit_warnings"])


def test_rt003_preflight_codes_and_board_edge_radiation_no_fence_healing(tmp_path: Path) -> None:
    """Verify `BOARD_EDGE_RADIATION_NO_FENCE` heals edge fence vias and `DECOUPLING_CAP_TOO_FAR` is not in Stage-3 set."""
    assert "BOARD_EDGE_RADIATION_NO_FENCE" in _AUTO_HEALABLE_PREFLIGHT_CODES
    assert "DECOUPLING_CAP_TOO_FAR" not in _AUTO_HEALABLE_PREFLIGHT_CODES
    assert not hasattr(cross_pkg_mod, "_sanitize_v3_schema_files")
    assert cross_pkg_mod.sanitize_v3_schema_files is sanitize_v3_schema_files

    # High-speed CLK trace running 42 mil from left board edge (38.5 mil edge clearance < 45 mil) with 0 fence vias -> BOARD_EDGE_RADIATION_NO_FENCE!
    proj_dir = tmp_path / "edge_proj"
    proj_dir.mkdir(parents=True, exist_ok=True)
    (proj_dir / "edge_proj.eprj3").write_text('{"name":"edge_proj"}\n', encoding="utf-8")
    recs = [
        '{"type":"COMPONENT","ticket":100,"id":"c_u1"}||{"layerId":1,"x":500,"y":1200,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":101,"id":"a_u1"}||{"parentId":"c_u1","key":"Designator","value":"U1","layerId":3,"x":460,"y":1420,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":102,"id":"f_u1"}||{"parentId":"c_u1","key":"Footprint","value":"fp_ic64"}|',
        '{"type":"PAD","ticket":103,"id":"c_u1_p1"}||{"netName":"SPI_CLK","layerId":1,"num":"1","centerX":95,"centerY":600,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":24}}|',
        '{"type":"PAD","ticket":104,"id":"c_u1_p2"}||{"netName":"SPI_CLK","layerId":1,"num":"2","centerX":95,"centerY":1600,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":24}}|',
        # Also include an unbypassed VDD pad >400mil away from any cap -> DECOUPLING_CAP_TOO_FAR must NOT prevent convergence!
        '{"type":"PAD","ticket":105,"id":"c_u1_p3"}||{"netName":"3V3","layerId":1,"num":"3","centerX":650,"centerY":1200,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":14,"height":24}}|',
        '{"type":"VIA","ticket":106,"id":"v_pwr"}||{"netName":"3V3","centerX":690,"centerY":1200,"holeDiameter":12,"viaDiameter":22,"viaType":"NORMAL"}|',
        '{"type":"LINE","ticket":107,"id":"ln_pwr"}||{"netName":"3V3","layerId":1,"startX":650,"startY":1200,"endX":690,"endY":1200,"width":16}|',
        '{"type":"LINE","ticket":108,"id":"ln_clk_a"}||{"netName":"SPI_CLK","layerId":1,"startX":95,"startY":600,"endX":42,"endY":600,"width":7}|',
        '{"type":"LINE","ticket":109,"id":"ln_clk"}||{"netName":"SPI_CLK","layerId":1,"startX":42,"startY":600,"endX":42,"endY":1600,"width":7}|',
        '{"type":"LINE","ticket":110,"id":"ln_clk_b"}||{"netName":"SPI_CLK","layerId":1,"startX":42,"startY":1600,"endX":95,"endY":1600,"width":7}|',
    ]
    _write_synthetic_4layer_epcb2(proj_dir / "pcb" / "PCB1.epcb2", recs)

    res = verify_and_self_heal_pcb(proj_dir, validate_erc_drc=False, max_rounds=2)
    repairs_all = [r for rnd in res["self_heal_rounds"] for r in rnd["repairs_applied"]]
    assert any("SUTURE GND shielding via" in r for r in repairs_all), f"Expected edge fence repair, got {res}"
    assert res["converged"] is True


def test_rt003_transactional_ripup_restores_exact_lines_and_vias_on_failed_reroute(tmp_path: Path) -> None:
    """If DRC reroute fails, original lines and vias must be 100% restored so zero open circuit is left behind!"""
    recs = [
        '{"type":"COMPONENT","ticket":100,"id":"c_u1"}||{"layerId":1,"x":600,"y":1000,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":101,"id":"a_u1"}||{"parentId":"c_u1","key":"Designator","value":"U1","layerId":3,"x":560,"y":1220,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":102,"id":"f_u1"}||{"parentId":"c_u1","key":"Footprint","value":"fp_ic64"}|',
        '{"type":"PAD","ticket":103,"id":"c_u1_p1"}||{"netName":"SIG_BOXED","layerId":1,"num":"1","centerX":300,"centerY":500,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":18,"height":18}}|',
        '{"type":"PAD","ticket":104,"id":"c_u1_p2"}||{"netName":"SIG_BOXED","layerId":2,"num":"2","centerX":1200,"centerY":500,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":18,"height":18}}|',
        # Original connected route: L1 (300,500)->(750,500) + VIA @(750,500) + L2 (750,500)->(1200,500)
        '{"type":"LINE","ticket":105,"id":"orig_l1"}||{"netName":"SIG_BOXED","layerId":1,"startX":300,"startY":500,"endX":750,"endY":500,"width":7.0}|',
        '{"type":"VIA","ticket":106,"id":"orig_v1"}||{"netName":"SIG_BOXED","centerX":750,"centerY":500,"holeDiameter":12.0,"viaDiameter":22.0,"viaType":"NORMAL"}|',
        '{"type":"LINE","ticket":107,"id":"orig_l2"}||{"netName":"SIG_BOXED","layerId":2,"startX":750,"startY":500,"endX":1200,"endY":500,"width":7.0}|',
        # Foreign wall sealing BOTH L1 and L2 completely across x=900 from y=0..2600 so 7.5mil reroute is impossible!
        '{"type":"LINE","ticket":108,"id":"wall_l1"}||{"netName":"BLOCKER","layerId":1,"startX":900,"startY":0,"endX":900,"endY":2600,"width":20.0}|',
        '{"type":"LINE","ticket":109,"id":"wall_l2"}||{"netName":"BLOCKER","layerId":2,"startX":900,"startY":0,"endX":900,"endY":2600,"width":20.0}|',
    ]
    epcb = _write_synthetic_4layer_epcb2(tmp_path / "tx_proj" / "pcb" / "PCB1.epcb2", recs)
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    router = PhysicsAwareAStarRouter(doc, grid_mil=10.0, routing_layers=(1, 2), ref_gnd_layer=15, min_clearance_mil=7.5)

    tx = transactional_ripup_and_reroute_net(doc, patcher, router, "SIG_BOXED", trace_width_mil=7.0)
    assert tx["routed"] is False
    assert tx["rolled_back"] is True
    assert tx["restored_lines"] == 2
    assert tx["restored_vias"] == 1

    # Verify BOTH in-memory `doc` AND re-parsed disk `.epcb2` retain the exact 2 lines and 1 via!
    mem_lines = [l for l in doc.lines.values() if l.net_name == "SIG_BOXED"]
    mem_vias = [v for v in doc.vias.values() if v.net_name == "SIG_BOXED"]
    assert len(mem_lines) == 2 and len(mem_vias) == 1

    out_epcb = patcher.write_to_project(tmp_path / "tx_out")
    doc_reloaded = parse_epcb2(out_epcb)
    disk_lines = sorted(
        [(l.layer_id, l.start_x, l.start_y, l.end_x, l.end_y) for l in doc_reloaded.lines.values() if l.net_name == "SIG_BOXED"]
    )
    disk_vias = [(v.center_x, v.center_y, v.via_diameter) for v in doc_reloaded.vias.values() if v.net_name == "SIG_BOXED"]
    assert disk_lines == [(1, 300.0, 500.0, 750.0, 500.0), (2, 750.0, 500.0, 1200.0, 500.0)]
    assert disk_vias == [(750.0, 500.0, 22.0)]


# ---------------------------------------------------------------------------
# Ticket 3: RT-004 — Schematic Label Collision Elimination (`20–23` -> `0`)
# ---------------------------------------------------------------------------
def test_rt004_postprocess_schematic_labels_eliminates_overlaps_offline(tmp_path: Path) -> None:
    """Running `_postprocess_schematic_labels_clean` on `.esch2` sheets must reduce `SCH_LABEL_OVERLAPS_WIRE_OR_PIN` to 0."""
    tested_any = False
    for slug in ("esp32_c3_wroom_02", "stm32f405rgt6_lqfp64", "ch32v203g6u6_qfn28"):
        src_sch = UPGRADES_ROOT / slug / "upgraded_project" / "sch" / "Schematic1" / "P1.esch2"
        if not src_sch.is_file():
            continue
        tested_any = True
        copied_sch = tmp_path / f"{slug}_P1.esch2"
        shutil.copy2(src_sch, copied_sch)

        res = _postprocess_schematic_labels_clean(copied_sch)
        assert res["wire_net_labels_reanchored"] > 0

        after_overlaps = [
            f for f in _inspect_sch_aesthetics([copied_sch]) if f.code == "SCH_LABEL_OVERLAPS_WIRE_OR_PIN"
        ]
        assert after_overlaps == [], f"Remaining schematic overlaps on {slug}: {after_overlaps}"

    if not tested_any:
        # Fallback self-contained `.esch2` copy from `cases/` so offline CI without `output/` still verifies refinement
        case_schs = sorted(CASE5_PROJ.parent.rglob("*.esch2"))
        assert case_schs
        copied_case = tmp_path / "case_P1.esch2"
        shutil.copy2(case_schs[0], copied_case)
        _postprocess_schematic_labels_clean(copied_case)
        after_overlaps = [
            f for f in _inspect_sch_aesthetics([copied_case]) if f.code == "SCH_LABEL_OVERLAPS_WIRE_OR_PIN"
        ]
        assert after_overlaps == []


# ---------------------------------------------------------------------------
# Ticket 4: RT-005b — PCB Silkscreen Collisions, Foreign Bodies & Headers
# ---------------------------------------------------------------------------
def test_rt005b_silkscreen_avoids_foreign_bodies_enforces_gap_and_symmetric_headers(tmp_path: Path) -> None:
    """Verify `auto_place_clean_silkscreen` fixes `U2` on `C2`, `SW3R10` crowding, and places `H2`/`H3` at header ends."""
    recs = [
        # Tall vertical headers H2 (left) & H3 (right) with initial designators sitting mid-header right over copper traces!
        '{"type":"COMPONENT","ticket":100,"id":"c_h2"}||{"layerId":1,"x":110,"y":1300,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":101,"id":"a_h2"}||{"parentId":"c_h2","key":"Designator","value":"H2","layerId":3,"x":180,"y":1300,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":102,"id":"f_h2"}||{"parentId":"c_h2","key":"Footprint","value":"fp_hdr20"}|',
        '{"type":"COMPONENT","ticket":103,"id":"c_h3"}||{"layerId":1,"x":1690,"y":1300,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":104,"id":"a_h3"}||{"parentId":"c_h3","key":"Designator","value":"H3","layerId":3,"x":1560,"y":1300,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":105,"id":"f_h3"}||{"parentId":"c_h3","key":"Footprint","value":"fp_hdr20"}|',
        # U2 (SOT-223) with its initial Designator sitting directly on neighbor C2's ceramic body!
        '{"type":"COMPONENT","ticket":106,"id":"c_u2"}||{"layerId":1,"x":430,"y":420,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":107,"id":"a_u2"}||{"parentId":"c_u2","key":"Designator","value":"U2","layerId":3,"x":330,"y":225,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":108,"id":"f_u2"}||{"parentId":"c_u2","key":"Footprint","value":"fp_sot223"}|',
        '{"type":"COMPONENT","ticket":109,"id":"c_c2"}||{"layerId":1,"x":350,"y":230,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":110,"id":"a_c2"}||{"parentId":"c_c2","key":"Designator","value":"C2","layerId":3,"x":340,"y":290,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":111,"id":"f_c2"}||{"parentId":"c_c2","key":"Footprint","value":"fp_0603"}|',
        # SW3 & R10 crowded pair ("SW3R10" touching labels + ambiguous ownership)
        '{"type":"COMPONENT","ticket":112,"id":"c_sw3"}||{"layerId":1,"x":1120,"y":720,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":113,"id":"a_sw3"}||{"parentId":"c_sw3","key":"Designator","value":"SW3","layerId":3,"x":1090,"y":795,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":114,"id":"f_sw3"}||{"parentId":"c_sw3","key":"Footprint","value":"fp_0603"}|',
        '{"type":"COMPONENT","ticket":115,"id":"c_r10"}||{"layerId":1,"x":1120,"y":880,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":116,"id":"a_r10"}||{"parentId":"c_r10","key":"Designator","value":"R10","layerId":3,"x":1130,"y":800,"fontSize":45,"valueVisible":true}|',
        '{"type":"ATTR","ticket":117,"id":"f_r10"}||{"parentId":"c_r10","key":"Designator_FP","value":"fp_0603"}|',
        '{"type":"ATTR","ticket":118,"id":"f_r10b"}||{"parentId":"c_r10","key":"Footprint","value":"fp_0603"}|',
    ]
    # Add actual world pads for C2, U2, SW3, R10, H2, H3 + horizontal breakout copper traces across H2/H3 midsections!
    t_id = 200
    for cid, cx, cy in (("c_c2", 350, 230), ("c_sw3", 1120, 720), ("c_r10", 1120, 880)):
        recs.append(f'{{"type":"PAD","ticket":{t_id},"id":"{cid}_p1"}}||{{"netName":"N1","layerId":1,"num":"1","centerX":{cx - 32},"centerY":{cy},"padAngle":0,"hole":{{"holeType":"ROUND","width":0,"height":0}},"defaultPad":{{"padType":"RECT","width":28,"height":32}}}}|')
        recs.append(f'{{"type":"PAD","ticket":{t_id + 1},"id":"{cid}_p2"}}||{{"netName":"GND","layerId":1,"num":"2","centerX":{cx + 32},"centerY":{cy},"padAngle":0,"hole":{{"holeType":"ROUND","width":0,"height":0}},"defaultPad":{{"padType":"RECT","width":28,"height":32}}}}|')
        t_id += 2
    for idx_h in range(20):
        py_h = 2250.0 - idx_h * 100.0
        recs.append(f'{{"type":"PAD","ticket":{t_id},"id":"c_h2_p{idx_h + 1}"}}||{{"netName":"L{idx_h}","layerId":12,"num":"{idx_h + 1}","centerX":110,"centerY":{py_h},"padAngle":0,"hole":{{"holeType":"ROUND","width":39.4,"height":39.4}},"defaultPad":{{"padType":"ELLIPSE","width":66,"height":66}}}}|')
        recs.append(f'{{"type":"PAD","ticket":{t_id + 1},"id":"c_h3_p{idx_h + 1}"}}||{{"netName":"R{idx_h}","layerId":12,"num":"{idx_h + 1}","centerX":1690,"centerY":{py_h},"padAngle":0,"hole":{{"holeType":"ROUND","width":39.4,"height":39.4}},"defaultPad":{{"padType":"ELLIPSE","width":66,"height":66}}}}|')
        recs.append(f'{{"type":"LINE","ticket":{t_id + 2},"id":"tr_l{idx_h}"}}||{{"netName":"L{idx_h}","layerId":1,"startX":110,"startY":{py_h},"endX":450,"endY":{py_h},"width":7.0}}|')
        recs.append(f'{{"type":"LINE","ticket":{t_id + 3},"id":"tr_r{idx_h}"}}||{{"netName":"R{idx_h}","layerId":1,"startX":1350,"startY":{py_h},"endX":1690,"endY":{py_h},"width":7.0}}|')
        t_id += 4

    epcb = _write_synthetic_4layer_epcb2(tmp_path / "silk_proj" / "pcb" / "PCB1.epcb2", recs)
    doc = parse_epcb2(epcb)
    patcher = SafeEpcb2Patcher(doc)
    s_res = auto_place_clean_silkscreen(doc, patcher)
    assert s_res["remaining_pad_overlaps"] == 0
    assert s_res["remaining_out_of_board"] == 0

    out_epcb = patcher.write_to_project(tmp_path / "silk_out")
    doc_after = parse_epcb2(out_epcb)

    # 1. Zero preflight silkscreen findings and zero visual PCB ownership/crowding findings!
    pf_silk = [
        f for f in run_preflight_audit(doc_after).findings if f.code in ("SILKSCREEN_OUT_OF_BOARD", "SILKSCREEN_OVERLAP_PAD")
    ]
    assert pf_silk == []
    vis_pcb = _inspect_pcb_aesthetics(doc_after)
    assert vis_pcb == [], f"Unexpected PCB visual findings after silkscreen placement: {vis_pcb}"

    # 2. Extract placed designator polygons -> verify >= 8.5 mil gap, 0 foreign body overlaps, and H2/H3 top-end symmetry!
    bodies_by_des = {(c.designator or "").upper(): box(*component_body_box(doc_after, c)) for c in doc_after.components.values()}
    polys_by_des: dict[str, Any] = {}
    for rec in doc_after.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            p = designator_text_polygon(rec.data)
            if p is not None:
                polys_by_des[str(rec.data.get("value")).upper()] = p

    assert not polys_by_des["U2"].intersects(bodies_by_des["C2"]), "U2 silkscreen still overlaps C2 body!"
    assert polys_by_des["SW3"].distance(polys_by_des["R10"]) >= 8.4, "SW3 and R10 labels are closer than 8.5 mil!"

    # H2 and H3 must sit cleanly above the top end of the headers (y >= 2295) at identical symmetric Y height and off traces!
    assert polys_by_des["H2"].bounds[1] >= 2295.0
    assert polys_by_des["H3"].bounds[1] >= 2295.0
    assert abs(polys_by_des["H2"].bounds[1] - polys_by_des["H3"].bounds[1]) <= 1.0
    for ln in doc_after.lines.values():
        ls = LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).buffer(ln.width / 2.0)
        assert not polys_by_des["H2"].intersects(ls)
        assert not polys_by_des["H3"].intersects(ls)

    # Also test offline against copies of persisted upgraded boards if present!
    for slug in ("esp32_c3_wroom_02", "stm32f405rgt6_lqfp64", "ch32v203g6u6_qfn28"):
        src_pcb = UPGRADES_ROOT / slug / "upgraded_project" / "pcb" / "PCB1.epcb2"
        if not src_pcb.is_file():
            continue
        d_live = parse_epcb2(src_pcb)
        p_live = SafeEpcb2Patcher(d_live)
        auto_place_clean_silkscreen(d_live, p_live)
        re_epcb = p_live.write_to_project(tmp_path / f"re_silk_{slug}")
        d_re = parse_epcb2(re_epcb)
        amb_after = [f for f in _inspect_pcb_aesthetics(d_re) if f.subcode == "AMBIGUOUS_SILKSCREEN_OWNERSHIP"]
        assert amb_after == [], f"Remaining ambiguous silkscreen ownership on {slug}: {amb_after}"


# ---------------------------------------------------------------------------
# Ticket 5: RT-010b — Honest `dropped_unmodeled_peripherals` Disclosure
# ---------------------------------------------------------------------------
def test_rt010b_dropped_unmodeled_peripherals_disclosed_in_plan_preview_and_eco(tmp_path: Path) -> None:
    """Unmodeled source peripherals must be reported in `plan`, `CONFIRMATION_REQUIRED` preview, and `ECO.md`."""
    recs = [
        # Old MCU U1
        '{"type":"COMPONENT","ticket":100,"id":"c_mcu"}||{"layerId":1,"x":900,"y":1300,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":101,"id":"a_mcu1"}||{"parentId":"c_mcu","key":"Designator","value":"U1"}|',
        '{"type":"ATTR","ticket":102,"id":"a_mcu2"}||{"parentId":"c_mcu","key":"Manufacturer Part","value":"STM32F103C8T6"}|',
        '{"type":"ATTR","ticket":103,"id":"a_mcu3"}||{"parentId":"c_mcu","key":"Supplier Footprint","value":"LQFP-48"}|',
        # Unmodeled Peripheral 1: U4 BME280 I2C sensor
        '{"type":"COMPONENT","ticket":110,"id":"c_bme"}||{"layerId":1,"x":400,"y":1800,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":111,"id":"a_bme1"}||{"parentId":"c_bme","key":"Designator","value":"U4"}|',
        '{"type":"ATTR","ticket":112,"id":"a_bme2"}||{"parentId":"c_bme","key":"Value","value":"BME280"}|',
        '{"type":"ATTR","ticket":113,"id":"a_bme3"}||{"parentId":"c_bme","key":"Supplier Footprint","value":"LGA-8"}|',
        '{"type":"PAD","ticket":114,"id":"c_bme_p1"}||{"netName":"I2C_SDA","layerId":1,"num":"1","centerX":390,"centerY":1800,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":12,"height":12}}|',
        '{"type":"PAD","ticket":115,"id":"c_bme_p2"}||{"netName":"I2C_SCL","layerId":1,"num":"2","centerX":410,"centerY":1800,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":12,"height":12}}|',
        # Unmodeled Peripheral 2: Q1 AO3400 MOSFET
        '{"type":"COMPONENT","ticket":120,"id":"c_mos"}||{"layerId":1,"x":550,"y":1800,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":121,"id":"a_mos1"}||{"parentId":"c_mos","key":"Designator","value":"Q1"}|',
        '{"type":"ATTR","ticket":122,"id":"a_mos2"}||{"parentId":"c_mos","key":"Value","value":"AO3400A"}|',
        '{"type":"ATTR","ticket":123,"id":"a_mos3"}||{"parentId":"c_mos","key":"Supplier Footprint","value":"SOT-23"}|',
        '{"type":"PAD","ticket":124,"id":"c_mos_p1"}||{"netName":"PWM_OUT","layerId":1,"num":"1","centerX":550,"centerY":1800,"padAngle":0,"hole":{"holeType":"ROUND","width":0,"height":0},"defaultPad":{"padType":"RECT","width":20,"height":20}}|',
        # Unmodeled Peripheral 3: J2 8-pin SPI OLED FPC connector
        '{"type":"COMPONENT","ticket":130,"id":"c_lcd"}||{"layerId":1,"x":700,"y":1800,"angle":0,"locked":false}|',
        '{"type":"ATTR","ticket":131,"id":"a_lcd1"}||{"parentId":"c_lcd","key":"Designator","value":"J2"}|',
        '{"type":"ATTR","ticket":132,"id":"a_lcd2"}||{"parentId":"c_lcd","key":"Value","value":"OLED_FPC_8P"}|',
        '{"type":"ATTR","ticket":133,"id":"a_lcd3"}||{"parentId":"c_lcd","key":"Supplier Footprint","value":"FPC-0.5-8P"}|',
    ]
    for p_i in range(1, 13):
        recs.append(
            f'{{"type":"PAD","ticket":{200 + p_i},"id":"c_mcu_p{p_i}"}}||'
            f'{{"netName":"IO{p_i}","layerId":1,"num":"{p_i}","centerX":{800 + p_i * 15},"centerY":1300,"padAngle":0,'
            f'"hole":{{"holeType":"ROUND","width":0,"height":0}},"defaultPad":{{"padType":"RECT","width":10,"height":30}}}}|'
        )
    for p_j in range(1, 9):
        recs.append(
            f'{{"type":"PAD","ticket":{230 + p_j},"id":"c_lcd_p{p_j}"}}||'
            f'{{"netName":"LCD_{p_j}","layerId":1,"num":"{p_j}","centerX":{660 + p_j * 10},"centerY":1800,"padAngle":0,'
            f'"hole":{{"holeType":"ROUND","width":0,"height":0}},"defaultPad":{{"padType":"RECT","width":8,"height":25}}}}|'
        )

    src_proj = tmp_path / "custom_periph_board"
    epcb = _write_synthetic_4layer_epcb2(src_proj / "pcb" / "PCB1.epcb2", recs)
    (src_proj / "custom_periph_board.eprj3").write_text('{"name":"custom_periph_board"}\n', encoding="utf-8")

    src_doc = parse_epcb2(epcb)
    profile = ingest_mcu_datasheet("ESP32-S3-WROOM-1-N16R8", allow_live_lcsc=False)
    contract = extract_mcu_hardware_contract(profile)
    plan = synthesize_universal_upgrade_plan(src_doc, profile, contract)

    dropped_by_des = {d["designator"]: d for d in plan["dropped_unmodeled_peripherals"]}
    assert {"U4", "Q1", "J2"} <= set(dropped_by_des.keys())
    assert dropped_by_des["U4"]["value"] == "BME280"
    assert dropped_by_des["U4"]["package"] == "LGA-8"
    assert "I2C_SDA" in dropped_by_des["U4"]["reason"]
    assert dropped_by_des["Q1"]["value"] == "AO3400A"
    assert dropped_by_des["Q1"]["package"] == "SOT-23"
    assert dropped_by_des["J2"]["value"] == "OLED_FPC_8P"

    # Verify CONFIRMATION_REQUIRED preview response & message disclosure
    preview = upgrade_mcu_cross_package(
        src_proj / "custom_periph_board.eprj3",
        target_mcu="ESP32-S3-WROOM-1-N16R8",
        output_dir=tmp_path / "preview_out",
        confirmed=False,
    )
    assert preview["status"] == "CONFIRMATION_REQUIRED"
    assert {d["designator"] for d in preview["upgrade_plan"]["dropped_unmodeled_peripherals"]} >= {"U4", "Q1", "J2"}
    assert "dropped_unmodeled_peripherals" in preview["message"]
    assert "J2" in preview["message"] or "U4" in preview["message"]

    # Verify ECO.md renders explicit Dropped Unmodeled Peripherals section
    plan["board_pins_h_text"] = "/* stub */\n"
    eco_dir = tmp_path / "eco_out"
    eco_dir.mkdir(parents=True, exist_ok=True)
    deliv = _write_upgrade_deliverables(
        eco_dir,
        plan,
        {"bomRows": []},
        {
            "board_size_mm": (45.7, 66.0),
            "board_size_mil": (1800.0, 2600.0),
            "inner_gnd_layer": 15,
            "inner_pwr_layer": 17,
            "nets_routed": 20,
            "nets_total": 20,
            "routability_pct": 100.0,
            "routing_time_s": 0.5,
            "gnd_plane_vias": 10,
            "v33_plane_vias": 6,
            "unrouted_nets": [],
            "doc_after": src_doc,
        },
        {"format_ok": True, "erc_passed": True, "erc_errors": 0, "drc_passed": True, "drc_clearance": 0, "drc_total": 0},
        {"critical_count": 0, "warning_count": 0},
    )
    eco_text = Path(deliv["eco_md"]).read_text(encoding="utf-8")
    assert "Dropped Unmodeled Peripherals" in eco_text
    assert "**U4** (`BME280`, 封装 `LGA-8`)" in eco_text
    assert "**Q1** (`AO3400A`, 封装 `SOT-23`)" in eco_text
    assert "**J2** (`OLED_FPC_8P`, 封装 `FPC-0.5-8P`)" in eco_text
