from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from rf_pilot.engine.cost_down import analyze_cost_down_basic_bom
from rf_pilot.engine.gpio_remap import find_safe_idle_gpios
from rf_pilot.engine.reshape_planner import execute_board_reshape, plan_board_reshape
from rf_pilot.eprj3.geometry import parse_complex_polygon
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, find_epcb2_files, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2

REPO_ROOT = Path(__file__).resolve().parents[1]


def _rec(rtype: str, rid: str, tk: int, inner: dict | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": tk, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _write_synthetic_sch(path: Path, extra_records: list[str]) -> Path:
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","client":"test","uuid":"sym_r2","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "RES", "docType": 2, "tags": ["电阻"]}),
        _rec("PIN", "p1", 2, {"partId": "p", "x": -20, "y": 0, "length": 10, "rotation": 0}),
        _rec("ATTR", "pa1", 3, {"partId": "p", "parentId": "p1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "pa2", 4, {"partId": "p", "parentId": "p1", "key": "Pin Name", "value": "1"}),
        _rec("PIN", "p2", 5, {"partId": "p", "x": 20, "y": 0, "length": 10, "rotation": 180}),
        _rec("ATTR", "pa3", 6, {"partId": "p", "parentId": "p2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "pa4", 7, {"partId": "p", "parentId": "p2", "key": "Pin Name", "value": "2"}),
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","client":"test","uuid":"sym_nf","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "Power-NetFlag", "docType": 18, "tags": ["NetFlag"]}),
        _rec("PIN", "nfp1", 2, {"partId": "p", "x": 0, "y": 0, "length": 10, "rotation": 90}),
        _rec("ATTR", "nfpa1", 3, {"partId": "p", "parentId": "nfp1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "nfpa2", 4, {"partId": "p", "parentId": "nfp1", "key": "Pin Name", "value": "1"}),
        '{"type":"DOCHEAD"}||{"docType":"SCH_PAGE","client":"test","uuid":"page1","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "P1"}),
        *extra_records,
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return path


def _write_synthetic_pcb(path: Path, extra_pcb: list[str]) -> Path:
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_0402","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "R0402", "description": "0402", "tags": ["0402"]}),
        _rec("PAD", "e1", 2, {"num": "1", "centerX": -18, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 22}}),
        _rec("PAD", "e2", 3, {"num": "2", "centerX": 18, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 22}}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","client":"test","uuid":"pcb_adv_1","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "ADV_PCB"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerId": 1, "layerType": "TOP", "layerName": "Top"}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerId": 2, "layerType": "BOTTOM", "layerName": "Bottom"}),
        _rec("LAYER", '["LAYER",11]', 4, {"layerId": 11, "layerType": "OUTLINE", "layerName": "Outline"}),
        _rec("LINE", "ol1", 5, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1000, "endY": 0, "width": 10}),
        _rec("LINE", "ol2", 6, {"netName": "", "layerId": 11, "startX": 1000, "startY": 0, "endX": 1000, "endY": 1000, "width": 10}),
        _rec("LINE", "ol3", 7, {"netName": "", "layerId": 11, "startX": 1000, "startY": 1000, "endX": 0, "endY": 1000, "width": 10}),
        _rec("LINE", "ol4", 8, {"netName": "", "layerId": 11, "startX": 0, "startY": 1000, "endX": 0, "endY": 0, "width": 10}),
        *extra_pcb,
    ]
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    return path


# ---------------------------------------------------------------------------
# 1. Confirmation Gate, Stale Source, Overrides, and CLI EOF Gate
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("bad_confirmed", [False, None, "true", 1, "True", [True]])
def test_confirmation_gate_rejects_non_true_values(tmp_path: Path, bad_confirmed: object) -> None:
    case_dir = REPO_ROOT / "cases" / "esp32_2g4_4layer"
    plan = plan_board_reshape(case_dir, output_dir=tmp_path / "plan")
    out_dir = tmp_path / "exec_out"

    res = execute_board_reshape(case_dir, out_dir, plan_dict=plan, confirmed=bad_confirmed)  # type: ignore[arg-type]
    assert res["status"] == "CONFIRMATION_REQUIRED"
    assert res["executed"] is False
    assert not (out_dir / "patched_project").exists()


def test_confirmation_gate_empty_approved_bad_hash_stale_and_override_injection(tmp_path: Path) -> None:
    proj = tmp_path / "proj"
    shutil.copytree(REPO_ROOT / "cases" / "esp32_2g4_4layer", proj)
    plan = plan_board_reshape(proj, output_dir=tmp_path / "plan")

    # Empty approved_item_ids=[] must execute 0 items (never fall back to defaults)
    res_empty = execute_board_reshape(proj, tmp_path / "out_empty", plan_dict=plan, confirmed=True, approved_item_ids=[])
    assert res_empty["executed"] is True
    assert res_empty["executed_count"] == 0
    assert res_empty["executed_item_ids"] == []

    # Bad expected_plan_hash must refuse
    res_hash = execute_board_reshape(proj, tmp_path / "out_hash", plan_dict=plan, confirmed=True, expected_plan_hash="bad")
    assert res_hash["status"] == "PLAN_HASH_MISMATCH"
    assert res_hash["executed"] is False
    assert not (tmp_path / "out_hash" / "patched_project").exists()

    # Unknown override key injection must refuse
    auto_items = [it for it in plan["items"] if it["automatable"]]
    assert auto_items
    res_ov = execute_board_reshape(
        proj,
        tmp_path / "out_ov",
        plan_dict=plan,
        confirmed=True,
        item_overrides={auto_items[0]["item_id"]: {"__evil__": "1", "designator": "U999"}},
    )
    assert res_ov["status"] == "INVALID_ITEM_OVERRIDE"
    assert res_ov["executed"] is False
    assert not (tmp_path / "out_ov" / "patched_project").exists()

    # Mutating source .epcb2 between plan & apply must return STALE_SOURCE_MISMATCH
    epcb2_file = find_epcb2_files(proj)[0]
    with epcb2_file.open("a", encoding="utf-8", newline="\n") as f:
        f.write("// mutated\n")
    res_stale = execute_board_reshape(proj, tmp_path / "out_stale", plan_dict=plan, confirmed=True)
    assert res_stale["status"] == "STALE_SOURCE_MISMATCH"
    assert res_stale["executed"] is False
    assert not (tmp_path / "out_stale" / "patched_project").exists()


def test_cli_reshape_apply_without_confirm_handles_eof_cleanly(tmp_path: Path) -> None:
    """Regression: `reshape-apply` without `--confirm` and stdin=DEVNULL (EOF) must NOT crash with EOFError."""
    case_dir = REPO_ROOT / "cases" / "esp32_2g4_4layer"
    plan_dir = tmp_path / "plan"
    plan_board_reshape(case_dir, output_dir=plan_dir)
    out_dir = tmp_path / "cli_out"

    env = dict(os.environ)
    env["PYTHONPATH"] = str(REPO_ROOT / "src")
    proc = subprocess.run(
        [
            sys.executable,
            "-m",
            "rf_pilot.cli",
            "reshape-apply",
            str(case_dir),
            "--plan",
            str(plan_dir / "reshape_plan.json"),
            "--out",
            str(out_dir),
        ],
        cwd=str(REPO_ROOT),
        env=env,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    assert proc.returncode != 0
    assert "EOFError" not in proc.stderr
    assert "CONFIRMATION_REQUIRED" in proc.stdout
    assert not (out_dir / "patched_project").exists()


# ---------------------------------------------------------------------------
# 2. Schematic & PCB Edge Cases
# ---------------------------------------------------------------------------


def test_patcher_write_to_project_rejects_self_and_nested_dirs(tmp_path: Path) -> None:
    proj_sub = tmp_path / "proj_sub"
    shutil.copytree(REPO_ROOT / "cases" / "esp32_2g4_4layer", proj_sub)
    patcher_sub = SafeEpcb2Patcher(parse_epcb2(find_epcb2_files(proj_sub)[0]))
    for bad in (proj_sub, proj_sub / "nested", tmp_path, proj_sub / "pcb" / ".."):
        with pytest.raises(ValueError):
            patcher_sub.write_to_project(bad)

    flat_dir = tmp_path / "flat_lab5"
    lab5_src = REPO_ROOT / "output" / "user_labs" / "LAB5"
    if lab5_src.is_dir():
        shutil.copytree(lab5_src, flat_dir)
    else:
        flat_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(find_epcb2_files(proj_sub)[0], flat_dir / "flat_board.epcb2")
        (flat_dir / "flat_board.eprj3").write_text("{}", encoding="utf-8")
    patcher_flat = SafeEpcb2Patcher(parse_epcb2(find_epcb2_files(flat_dir)[0]))
    for bad in (flat_dir, flat_dir / "nested", tmp_path):
        with pytest.raises(ValueError):
            patcher_flat.write_to_project(bad)


def test_sch_remap_pin_net_multi_branch_shared_wire_preserves_siblings(tmp_path: Path) -> None:
    """Regression: detaching R1.1 from a multi-branch WIRE group must preserve SIG_A on BOTH R2.1 and R3.1."""
    extra = [
        _rec("COMPONENT", "c_r1", 10, {"x": 100, "y": 100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _rec("ATTR", "a_r1_sym", 11, {"parentId": "c_r1", "key": "Symbol", "value": "sym_r2"}),
        _rec("ATTR", "a_r1_des", 12, {"parentId": "c_r1", "key": "Designator", "value": "R1"}),
        _rec("COMPONENT", "c_r2", 13, {"x": 200, "y": 100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _rec("ATTR", "a_r2_sym", 14, {"parentId": "c_r2", "key": "Symbol", "value": "sym_r2"}),
        _rec("ATTR", "a_r2_des", 15, {"parentId": "c_r2", "key": "Designator", "value": "R2"}),
        _rec("COMPONENT", "c_r3", 16, {"x": 150, "y": 200, "rotation": 0, "isMirror": False, "attrs": {}}),
        _rec("ATTR", "a_r3_sym", 17, {"parentId": "c_r3", "key": "Symbol", "value": "sym_r2"}),
        _rec("ATTR", "a_r3_des", 18, {"parentId": "c_r3", "key": "Designator", "value": "R3"}),
        _rec("WIRE", "w1", 20, {"zIndex": 10}),
        _rec("LINE", "l1", 21, {"startX": 80, "startY": 100, "endX": 180, "endY": 100, "lineGroup": "w1"}),
        _rec("LINE", "l2", 22, {"startX": 130, "startY": 100, "endX": 130, "endY": 200, "lineGroup": "w1"}),
        _rec("ATTR", "wn1", 23, {"parentId": "w1", "key": "NET", "value": "SIG_A"}),
    ]
    sch_in = _write_synthetic_sch(tmp_path / "mb.esch2", extra)
    patcher = SafeEschPatcher(parse_esch2(sch_in))
    patcher.remap_pin_net("R1", "1", "SIG_A", "SIG_B")
    sch_out = patcher.write_to_file(tmp_path / "mb_out.esch2")

    after = parse_esch2(sch_out)
    assert after.get_component_pin_nets("R1").get("1") == "SIG_B"
    assert after.get_component_pin_nets("R2").get("1") == "SIG_A"
    assert after.get_component_pin_nets("R3").get("1") == "SIG_A"


def test_sch_remap_netflags_and_rotated_mirrored_symbols(tmp_path: Path) -> None:
    extra = [
        _rec("COMPONENT", "c_r1", 10, {"x": 100, "y": 100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _rec("ATTR", "a_r1_sym", 11, {"parentId": "c_r1", "key": "Symbol", "value": "sym_r2"}),
        _rec("ATTR", "a_r1_des", 12, {"parentId": "c_r1", "key": "Designator", "value": "R1"}),
        _rec("COMPONENT", "nf1", 13, {"x": 50, "y": 100, "rotation": 0, "isMirror": False, "attrs": {}}),
        _rec("ATTR", "a_nf_sym", 14, {"parentId": "nf1", "key": "Symbol", "value": "sym_nf"}),
        _rec("ATTR", "a_nf_gn", 15, {"parentId": "nf1", "key": "Global Net Name", "value": "VCC_3V3"}),
        _rec("WIRE", "w_nf", 20, {"zIndex": 10}),
        _rec("LINE", "l_nf", 21, {"startX": 80, "startY": 100, "endX": 50, "endY": 100, "lineGroup": "w_nf"}),
        _rec("ATTR", "wn_nf", 22, {"parentId": "w_nf", "key": "NET", "value": ""}),
        _rec("COMPONENT", "c_rot", 30, {"x": 400, "y": 400, "rotation": 90, "isMirror": True, "attrs": {}}),
        _rec("ATTR", "a_rot_sym", 31, {"parentId": "c_rot", "key": "Symbol", "value": "sym_r2"}),
        _rec("ATTR", "a_rot_des", 32, {"parentId": "c_rot", "key": "Designator", "value": "R10"}),
    ]
    sch_in = _write_synthetic_sch(tmp_path / "nf_rm.esch2", extra)
    patcher = SafeEschPatcher(parse_esch2(sch_in))
    patcher.remap_pin_net("R1", "1", "VCC_3V3", "VCC_5V")
    patcher.remap_pin_net("R10", "1", "", "ROT_NET_1")
    patcher.remap_pin_net("R10", "2", "", "ROT_NET_2")
    sch_out = patcher.write_to_file(tmp_path / "nf_rm_out.esch2")

    after = parse_esch2(sch_out)
    assert after.get_component_pin_nets("R1").get("1") == "VCC_5V"
    assert after.get_component_pin_nets("R10") == {"1": "ROT_NET_1", "2": "ROT_NET_2"}


def test_pcb_reshape_pour_no_double_expand_and_deletes_stale_poured(tmp_path: Path) -> None:
    """Regression: `reshape_pour` deletes stale POURED records, clips to outline/keepouts, and `execute_board_reshape` must NOT double-apply `expand_mil`."""
    proj = tmp_path / "pour_proj"
    pcb_path = _write_synthetic_pcb(
        proj / "pcb" / "PCB1.epcb2",
        [
            _rec("REGION", "ko1", 9, {"layerId": 2, "regionType": "PROHIBIT", "prohibitType": ["PLANE", "COPPER"], "path": [[400, 400, "L", 600, 400, 600, 600, 400, 600, 400, 400]], "name": "KO"}),
            _rec("POUR", "pour1", 10, {"netName": "3V3", "layerId": 2, "name": "P3V3", "order": 0, "path": [[50, 50, "L", 300, 50, 300, 300, 50, 300, 50, 50]]}),
            _rec("POURED", '["POURED","pour1"]', 11, {"pourFill": [{"strokeWidth": 0, "fill": True, "path": [[50, 50, "L", 300, 50, 300, 300, 50, 300, 50, 50]]}]}),
        ],
    )
    plan = plan_board_reshape(
        proj,
        goals=["power_upgrade"],
        upgrade_requests=[{"type": "reshape_power_pour", "net": "3V3", "layer_id": 2, "expand_mil": 40.0}],
    )
    pour_items = [it for it in plan["items"] if it["execution_mode"] == "pcb_pour_reshape"]
    assert len(pour_items) == 1

    res = execute_board_reshape(
        proj,
        tmp_path / "pour_exec_out",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[pour_items[0]["item_id"]],
    )
    after = parse_epcb2(res["patched_epcb2"])
    assert len(after.poured) == 0
    reshaped = parse_complex_polygon(after.pours["pour1"].path)
    assert reshaped is not None
    # Original (50..300) + expand_mil=40 once -> (10..340), NOT (10..380)
    assert reshaped.bounds[0] >= 9.9
    assert reshaped.bounds[2] == pytest.approx(340.0, abs=1.0)


def test_pcb_reshape_pour_expand_mil_override_zero_resets_to_base_coords(tmp_path: Path) -> None:
    """Regression: overriding `expand_mil=0.0` on a pre-expanded pour item must reset coords to `base_coords`."""
    proj = tmp_path / "pour_ov0_proj"
    _write_synthetic_pcb(
        proj / "pcb" / "PCB1.epcb2",
        [
            _rec("POUR", "pour1", 10, {"netName": "3V3", "layerId": 2, "name": "P3V3", "order": 0, "path": [[100, 100, "L", 300, 100, 300, 300, 100, 300, 100, 100]]}),
        ],
    )
    plan = plan_board_reshape(
        proj,
        goals=["power_upgrade"],
        upgrade_requests=[{"type": "reshape_power_pour", "net": "3V3", "layer_id": 2, "expand_mil": 40.0}],
    )
    pit = next(it for it in plan["items"] if it["execution_mode"] == "pcb_pour_reshape")

    res_ov0 = execute_board_reshape(
        proj,
        tmp_path / "pour_ov0_out",
        plan_dict=plan,
        confirmed=True,
        approved_item_ids=[pit["item_id"]],
        item_overrides={pit["item_id"]: {"expand_mil": 0.0}},
    )
    poly0 = parse_complex_polygon(parse_epcb2(res_ov0["patched_epcb2"]).pours["pour1"].path)
    assert poly0 is not None
    assert poly0.bounds == pytest.approx((100.0, 100.0, 300.0, 300.0), abs=0.5)


def test_cost_down_dnp_add_into_bom_no_and_rf_exemptions(tmp_path: Path) -> None:
    """Regression: components with EasyEDA `'Add into BOM': 'no'` / `'Mounted': 'no'` must be skipped as DNP in cost_down."""
    pcb_path = _write_synthetic_pcb(
        tmp_path / "cd_proj" / "pcb" / "PCB1.epcb2",
        [
            _rec("COMPONENT", "c1", 20, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "C1", "Value": "22pF", "Voltage Rating": "50V", "Supplier Footprint": "0402", "Supplier Part": "C999991", "JLCPCB Part Class": "Extended Part", "Footprint": "fp_0402"}}),
            _rec("COMPONENT", "c2", 21, {"layerId": 1, "x": 200, "y": 100, "angle": 0, "attrs": {"Designator": "C2", "Value": "100nF C0G", "Voltage Rating": "50V", "Dielectric": "C0G", "Supplier Footprint": "0402", "Supplier Part": "C999992", "JLCPCB Part Class": "Extended Part", "Footprint": "fp_0402"}}),
            _rec("COMPONENT", "r1", 22, {"layerId": 1, "x": 300, "y": 100, "angle": 0, "attrs": {"Designator": "R1", "Value": "10kΩ", "Tolerance": "±1%", "Supplier Footprint": "0402", "Supplier Part": "C999993", "JLCPCB Part Class": "Extended Part", "Footprint": "fp_0402"}}),
            _rec("COMPONENT", "r2", 23, {"layerId": 1, "x": 400, "y": 100, "angle": 0, "attrs": {"Designator": "R2", "Value": "10kΩ", "Tolerance": "±5%", "Supplier Footprint": "0402", "Supplier Part": "C999994", "JLCPCB Part Class": "Extended Part", "Footprint": "fp_0402"}}),
            _rec("COMPONENT", "c3", 24, {"layerId": 1, "x": 500, "y": 100, "angle": 0, "attrs": {"Designator": "C3", "Value": "100nF", "Voltage Rating": "6.3V", "Supplier Footprint": "0402", "Supplier Part": "C999995", "JLCPCB Part Class": "Extended Part", "Footprint": "fp_0402"}}),
            _rec("COMPONENT", "c4", 25, {"layerId": 1, "x": 600, "y": 100, "angle": 0, "attrs": {"Designator": "C4", "Value": "100nF", "Voltage Rating": "50V", "Supplier Footprint": "0402", "Supplier Part": "C999996", "JLCPCB Part Class": "Extended Part", "Add into BOM": "no", "Footprint": "fp_0402"}}),
            _rec("COMPONENT", "c5", 26, {"layerId": 1, "x": 700, "y": 100, "angle": 0, "attrs": {"Designator": "C5", "Value": "100nF", "Voltage Rating": "50V", "Supplier Footprint": "0402", "Supplier Part": "C999997", "JLCPCB Part Class": "Extended Part", "Mounted": "no", "Footprint": "fp_0402"}}),
        ],
    )
    doc = parse_epcb2(pcb_path)
    rep = analyze_cost_down_basic_bom(doc, protected_designators={"C3"}, protected_min_voltage_by_des={"C3": 25.0})
    actions = {e.designator: e.action for e in rep.entries}
    assert actions.get("C1") != "auto_swap_basic"
    assert actions.get("C2") != "auto_swap_basic"
    assert actions.get("R1") != "auto_swap_basic"
    assert actions.get("R2") == "auto_swap_basic"
    assert actions.get("C3") == "skip_protected"
    assert "C4" not in actions
    assert "C5" not in actions


def test_gpio_remap_zero_pin_exhaustion_and_esp32_s3_uart0_guard(tmp_path: Path) -> None:
    proj = tmp_path / "s3_exhaust"
    lines = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","client":"test","uuid":"sym_s3","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "docType": 2}),
        _rec("PIN", "sp1", 2, {"partId": "p", "x": -100, "y": 0, "length": 10, "rotation": 0}),
        _rec("ATTR", "spa1", 3, {"partId": "p", "parentId": "sp1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "spa2", 4, {"partId": "p", "parentId": "sp1", "key": "Pin Name", "value": "GPIO36"}),
        _rec("PIN", "sp2", 5, {"partId": "p", "x": -100, "y": 20, "length": 10, "rotation": 0}),
        _rec("ATTR", "spa3", 6, {"partId": "p", "parentId": "sp2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "spa4", 7, {"partId": "p", "parentId": "sp2", "key": "Pin Name", "value": "U0TXD/GPIO43"}),
        _rec("PIN", "sp3", 8, {"partId": "p", "x": -100, "y": 40, "length": 10, "rotation": 0}),
        _rec("ATTR", "spa5", 9, {"partId": "p", "parentId": "sp3", "key": "Pin Number", "value": "3"}),
        _rec("ATTR", "spa6", 10, {"partId": "p", "parentId": "sp3", "key": "Pin Name", "value": "U0RXD/GPIO44"}),
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","client":"test","uuid":"dev_s3","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N8R8", "attributes": {"Symbol": "sym_s3", "Footprint": "fp_s3"}}),
        '{"type":"DOCHEAD"}||{"docType":"FOOTPRINT","client":"test","uuid":"fp_s3","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "ESP32-S3-FP"}),
        _rec("PAD", "e1", 2, {"num": "1", "centerX": -50, "centerY": 0, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "e2", 3, {"num": "2", "centerX": -50, "centerY": 40, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        _rec("PAD", "e3", 4, {"num": "3", "centerX": -50, "centerY": 80, "layerId": 1, "defaultPad": {"padType": "RECT", "width": 20, "height": 20}}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","client":"test","uuid":"pcb_s3","updateTime":1,"version":"1","editVersion":"2.3.0","user":{}}|',
        _rec("META", "META", 1, {"title": "S3_TEST"}),
        _rec("COMPONENT", "u1", 10, {"layerId": 1, "x": 400, "y": 400, "angle": 0, "attrs": {"Designator": "U1", "Device": "dev_s3", "Footprint": "fp_s3", "DeviceName": "ESP32-S3-WROOM-1-N8R8"}}),
        _rec("PAD_NET", '["PAD_NET","u1","1","e1"]', 11, {"padNet": "SENSOR_SDA"}),
        _rec("COMPONENT", "r1", 12, {"layerId": 1, "x": 200, "y": 400, "angle": 0, "attrs": {"Designator": "R1", "Footprint": "fp_s3", "Value": "10k"}}),
        _rec("PAD_NET", '["PAD_NET","r1","1","e1"]', 13, {"padNet": "SENSOR_SDA"}),
    ]
    pcb_p = proj / "pcb" / "PCB1.epcb2"
    pcb_p.parent.mkdir(parents=True, exist_ok=True)
    pcb_p.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")

    doc = parse_epcb2(pcb_p)
    _, safe_default, _ = find_safe_idle_gpios(doc, "u1", allow_uart0_pins=False)
    _, safe_uart0, _ = find_safe_idle_gpios(doc, "u1", allow_uart0_pins=True)
    assert safe_default == []
    assert {c.gpio_number for c in safe_uart0} == {43, 44}

    plan = plan_board_reshape(proj, allow_uart0_pins=False)
    gpio_items = [it for it in plan["items"] if it["domain"] == "gpio_remap"]
    assert len(gpio_items) == 1
    assert gpio_items[0]["tier"] == "MANUAL_REVIEW"
    assert gpio_items[0]["automatable"] is False


# ---------------------------------------------------------------------------
# 3. Real Project Stress Check (4 benchmark cases + LAB5)
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "rel_path",
    [
        "cases/esp32_2g4_4layer",
        "cases/lora_subg_split_gnd",
        "cases/usb_hs_diff_4layer",
        "cases/crowded_rf_self_heal_4layer",
        "output/user_labs/LAB5",
    ],
)
def test_real_projects_plan_and_execute_stress(tmp_path: Path, rel_path: str) -> None:
    src = REPO_ROOT / rel_path
    if not src.exists():
        if rel_path.startswith("output/"):
            pytest.skip(f"Optional untracked local fixture not present: {rel_path}")
        raise FileNotFoundError(f"Tracked benchmark fixture missing: {src}")
    plan_dir = tmp_path / "plan"
    exec_dir = tmp_path / "exec"
    plan = plan_board_reshape(src, output_dir=plan_dir)
    res = execute_board_reshape(src, exec_dir, plan_dict=plan, confirmed=True)
    assert res["executed"] is True
    after_doc = parse_epcb2(res["patched_epcb2"])
    assert len(after_doc.components) > 0
    for sf in res.get("patched_schematic_files", []):
        parse_esch2(sf)
