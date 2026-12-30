"""Part 2 Track 3 tests: Full-Pin Bidirectional SCH<->PCB Netlist Consistency Audit."""

from __future__ import annotations

import json
import zipfile
from pathlib import Path
from typing import Any

from rf_pilot.engine.circuit_digest import extract_circuit_digest
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.sch_pcb_parity import RULE_SCH_PCB_NETLIST_MISMATCH, audit_sch_pcb_parity
from rf_pilot.eprj3.parser import parse_epcb2


REPO_ROOT = Path(__file__).resolve().parents[1]
LAB1_EPRU = REPO_ROOT / "output" / "lab1_live_check" / "Lab1.epru"
RESHAPE_CASE = REPO_ROOT / "cases" / "full_board_reshape_4layer"


def _rec(rtype: str, rid: str, ticket: int, inner: dict[str, Any] | None) -> str:
    outer = json.dumps({"type": rtype, "ticket": ticket, "id": rid}, separators=(",", ":"), ensure_ascii=False)
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'), ensure_ascii=False)}|"


def _sym_lines(sym_uuid: str, title: str, pins: list[tuple[str, str, float, float]]) -> list[str]:
    out = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SYMBOL", "uuid": sym_uuid, "client": "t"}),
        _rec("META", "META", 2, {"title": title, "docType": 2}),
        _rec("PART", "pid1", 3, {"BBOX": [-30, -40, 30, 40], "title": ""}),
    ]
    tk = 10
    for pnum, pname, lx, ly in pins:
        pid = f"pin_{pnum}"
        out.append(_rec("PIN", pid, tk, {"partId": "pid1", "x": lx, "y": ly, "length": 10.0, "rotation": 0}))
        out.append(_rec("ATTR", f"{pid}_n", tk + 1, {"parentId": pid, "key": "Pin Number", "value": pnum}))
        out.append(_rec("ATTR", f"{pid}_m", tk + 2, {"parentId": pid, "key": "Pin Name", "value": pname}))
        tk += 5
    return out


def _sch_comp_and_wires(
    cid: str,
    des: str,
    sym_uuid: str,
    dev_uuid: str,
    cx: float,
    cy: float,
    pin_wires: list[tuple[str, float, float, str]],
    tk0: int,
) -> tuple[list[str], int]:
    """Emit COMPONENT + ATTRs + WIRE/LINEs where empty `net` creates an unlabeled anonymous wire."""
    lines = [
        _rec("COMPONENT", cid, tk0, {"partId": "pid1", "x": cx, "y": cy, "rotation": 0, "isMirror": False, "attrs": {}}),
        _rec("ATTR", f"{cid}_d", tk0 + 1, {"parentId": cid, "key": "Designator", "value": des}),
        _rec("ATTR", f"{cid}_s", tk0 + 2, {"parentId": cid, "key": "Symbol", "value": sym_uuid}),
        _rec("ATTR", f"{cid}_v", tk0 + 3, {"parentId": cid, "key": "Device", "value": dev_uuid}),
    ]
    tk = tk0 + 10
    for pnum, lx, ly, net in pin_wires:
        wx, wy = cx + lx, cy + ly
        if net is None:
            continue
        wid = f"w_{cid}_{pnum}"
        dx = -40.0 if lx < 0 else 40.0
        lines.append(_rec("WIRE", wid, tk, {"line": [f"ln_{wid}"]}))
        lines.append(_rec("LINE", f"ln_{wid}", tk + 1, {"lineGroup": wid, "startX": wx, "startY": wy, "endX": wx + dx, "endY": wy}))
        if net:
            lines.append(_rec("ATTR", f"an_{wid}", tk + 2, {"parentId": wid, "key": "NET", "value": net}))
        tk += 5
    return lines, tk


def _build_two_page_project(
    root: Path,
    *,
    pcb_overrides: dict[tuple[str, str], str] | None = None,
    extra_pcb_lines: list[str] | None = None,
    omit_pcb_comp: str | None = None,
) -> tuple[Path, Path]:
    """Create a 2-page `.eprj3` project with named nets + anonymous `$1Nxx` nets + U1 + JP1 + R1 + C1."""
    (root / "library").mkdir(parents=True, exist_ok=True)
    (root / "sch" / "S1").mkdir(parents=True, exist_ok=True)
    (root / "pcb").mkdir(parents=True, exist_ok=True)
    eprj3 = root / "demo.eprj3"
    eprj3.write_text('{"name":"demo"}', encoding="utf-8")

    # Symbols & Devices in library/demo.elib2
    lib_lines: list[str] = []
    lib_lines += _sym_lines("sym_u1", "MCU_4P", [("1", "VDD", -20, 20), ("2", "GND", -20, 0), ("3", "SPI_MOSI", 20, 20), ("4", "NODE_A", 20, 0)])
    lib_lines += _sym_lines("sym_jp1", "Header 4", [("1", "1", -20, 30), ("2", "2", -20, 10), ("3", "3", -20, -10), ("4", "4", -20, -30)])
    lib_lines += _sym_lines("sym_2p", "PASSIVE_2P", [("1", "1", -20, 0), ("2", "2", 20, 0)])
    for du, su, title in [("dev_u1", "sym_u1", "STM32F405"), ("dev_jp1", "sym_jp1", "Header 4"), ("dev_r1", "sym_2p", "10k"), ("dev_c1", "sym_2p", "100nF")]:
        lib_lines.append(_rec("DOCHEAD", "DOCHEAD", 1, {"docType": "DEVICE", "uuid": du, "client": "t"}))
        lib_lines.append(_rec("META", "META", 2, {"title": title, "attributes": {"Symbol": su}}))
    (root / "library" / "demo.elib2").write_text("\n".join(lib_lines) + "\n", encoding="utf-8")

    # Page 1: U1 (with pin 4 connected via anonymous wire w_anon_p1 to R1.1!) + R1
    p1_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg1", "client": "t"}),
        _rec("META", "META", 2, {"title": "MCU_Page"}),
    ]
    c_u1, tk = _sch_comp_and_wires("sc_u1", "U1", "sym_u1", "dev_u1", 100.0, 200.0, [("1", -20, 20, "3V3"), ("2", -20, 0, "GND"), ("3", 20, 20, "SPI_MOSI")], 10)
    p1_lines += c_u1
    c_r1, tk = _sch_comp_and_wires("sc_r1", "R1", "sym_2p", "dev_r1", 240.0, 200.0, [("2", 20, 0, "GND")], tk)
    p1_lines += c_r1
    # Unlabeled wire connecting U1.4 (120, 200) -> R1.1 (220, 200)
    p1_lines.append(_rec("WIRE", "w_u1_r1_anon", tk, {"line": ["ln_anon_1"]}))
    p1_lines.append(_rec("LINE", "ln_anon_1", tk + 1, {"lineGroup": "w_u1_r1_anon", "startX": 120.0, "startY": 200.0, "endX": 220.0, "endY": 200.0}))
    (root / "sch" / "S1" / "P1.esch2").write_text("\n".join(p1_lines) + "\n", encoding="utf-8")

    # Page 2: JP1 (4 pins: 1..4) + C1 (bridging 3V3/GND and SPI_MOSI across pages)
    p2_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "SCH_PAGE", "uuid": "pg2", "client": "t"}),
        _rec("META", "META", 2, {"title": "IO_Page"}),
    ]
    c_jp1, tk2 = _sch_comp_and_wires(
        "sc_jp1", "JP1", "sym_jp1", "dev_jp1", 100.0, 200.0,
        [("1", -20, 30, "3V3"), ("2", -20, 10, "SPI_MOSI"), ("3", -20, -10, "$1N12"), ("4", -20, -30, "GND")],
        10,
    )
    p2_lines += c_jp1
    c_c1, tk2 = _sch_comp_and_wires(
        "sc_c1", "C1", "sym_2p", "dev_c1", 300.0, 200.0,
        [("1", -20, 0, "$1N12"), ("2", 20, 0, "GND")],
        tk2,
    )
    p2_lines += c_c1
    (root / "sch" / "S1" / "P2.esch2").write_text("\n".join(p2_lines) + "\n", encoding="utf-8")

    # PCB
    ov = pcb_overrides or {}
    pcb_pins = {
        ("U1", "1"): ov.get(("U1", "1"), "3V3"),
        ("U1", "2"): ov.get(("U1", "2"), "GND"),
        ("U1", "3"): ov.get(("U1", "3"), "SPI_MOSI"),
        ("U1", "4"): ov.get(("U1", "4"), "$1N99"),
        ("R1", "1"): ov.get(("R1", "1"), "$1N99"),
        ("R1", "2"): ov.get(("R1", "2"), "GND"),
        ("JP1", "1"): ov.get(("JP1", "1"), "3V3"),
        ("JP1", "2"): ov.get(("JP1", "2"), "SPI_MOSI"),
        ("JP1", "3"): ov.get(("JP1", "3"), "$1N45"),
        ("JP1", "4"): ov.get(("JP1", "4"), "GND"),
        ("C1", "1"): ov.get(("C1", "1"), "$1N45"),
        ("C1", "2"): ov.get(("C1", "2"), "GND"),
    }
    pcb_lines = [
        _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "pcb_demo", "client": "t"}),
        _rec("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 3, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
    ]
    comps = [
        ("pc_u1", "U1", "dev_u1", 300.0, 300.0, ["1", "2", "3", "4"]),
        ("pc_r1", "R1", "dev_r1", 500.0, 300.0, ["1", "2"]),
        ("pc_jp1", "JP1", "dev_jp1", 700.0, 300.0, ["1", "2", "3", "4"]),
        ("pc_c1", "C1", "dev_c1", 900.0, 300.0, ["1", "2"]),
    ]
    ptk = 10
    for cid, des, du, cx, cy, pnums in comps:
        if des == omit_pcb_comp:
            continue
        pcb_lines.append(_rec("COMPONENT", cid, ptk, {"layerId": 1, "x": cx, "y": cy, "angle": 0, "attrs": {"Designator": des, "Device": du}}))
        ptk += 1
        for idx_p, pn in enumerate(pnums):
            net_v = pcb_pins[(des, pn)]
            pcb_lines.append(_rec("PAD", f"{cid}p{pn}", ptk, {"netName": net_v, "layerId": 1, "num": pn, "centerX": cx + idx_p * 30.0, "centerY": cy, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 18, "height": 18}}))
            pcb_lines.append(_rec("PAD_NET", f'["PAD_NET","{cid}","{pn}","p{pn}"]', ptk + 1, {"padNet": net_v}))
            ptk += 2
    if extra_pcb_lines:
        pcb_lines.extend(extra_pcb_lines)
    pcb_path = root / "pcb" / "PCB1.epcb2"
    pcb_path.write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")
    return eprj3, pcb_path


def test_standalone_pcb_without_schematic_returns_unavailable_zero_alarms(tmp_path: Path) -> None:
    """PCB-only `.epcb2` (like H610) gracefully returns available=False, status=no_schematic, and 0 parity findings."""
    pcb = tmp_path / "standalone.epcb2"
    pcb.write_text(
        "\n".join([
            _rec("DOCHEAD", "DOCHEAD", 1, {"docType": "PCB", "uuid": "solo", "client": "t"}),
            _rec("LAYER", '["LAYER",1]', 2, {"layerType": "TOP", "layerName": "Top", "use": True}),
            _rec("COMPONENT", "c1", 3, {"layerId": 1, "x": 100, "y": 100, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "STM32"}}),
            _rec("PAD", "c1p1", 4, {"netName": "3V3", "layerId": 1, "num": "1", "centerX": 100, "centerY": 100, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 18, "height": 18}}),
        ]) + "\n",
        encoding="utf-8",
    )
    res = audit_sch_pcb_parity(pcb)
    assert res["available"] is False
    assert res["status"] == "no_schematic"
    assert res["mismatch_count"] == 0
    assert res["findings"] == []

    doc = parse_epcb2(pcb)
    rep = run_preflight_audit(doc)
    assert rep.parity["available"] is False
    assert rep.sch_pcb_parity_issue_count == 0
    assert not any(f.code == RULE_SCH_PCB_NETLIST_MISMATCH for f in rep.findings)

    digest = extract_circuit_digest(doc, include_review_packet=False)
    assert digest["schematic_summary"]["available"] is False
    assert digest["sch_pcb_parity"]["available"] is False


def test_cross_page_anonymous_isomorphism_and_ic_connector_summary_matched(tmp_path: Path) -> None:
    """Matching named nets + isomorphic anonymous nets (`$1N12`<->`$1N45` & unlabeled wire<->`$1N99`) produce 0 mismatches."""
    eprj3, pcb_path = _build_two_page_project(tmp_path / "clean_proj")
    res = audit_sch_pcb_parity(eprj3)
    assert res["available"] is True
    assert res["status"] == "matched"
    assert res["page_count"] == 2
    assert res["mismatch_count"] == 0
    assert res["findings"] == []

    by_des = {item["designator"]: item for item in res["ic_and_connector_summary"]}
    assert set(by_des.keys()) == {"JP1", "U1"}
    assert by_des["JP1"]["matched"] is True
    assert by_des["JP1"]["sch_pin_count"] == 4
    assert set(by_des["JP1"]["sch_pins"].keys()) == {"1", "2", "3", "4"}
    assert by_des["U1"]["matched"] is True
    assert by_des["U1"]["sch_pin_count"] == 4

    doc = parse_epcb2(pcb_path)
    rep = run_preflight_audit(doc)
    assert rep.parity["available"] is True
    assert rep.parity["mismatch_count"] == 0
    assert rep.sch_pcb_parity_issue_count == 0

    digest = extract_circuit_digest(doc, include_review_packet=False)
    assert digest["schematic_summary"]["available"] is True
    assert digest["schematic_summary"]["page_count"] == 2
    assert digest["sch_pcb_parity"]["mismatch_count"] == 0


def test_named_and_anonymous_topology_mismatches_emit_critical_findings(tmp_path: Path) -> None:
    """Detect named net conflict, anonymous net extra-pin topology break, and missing component via preflight & digest."""
    # 1. Named net mismatch (U1.3 SPI_MOSI -> SPI_MISO, JP1.1 3V3 -> GND) + anonymous extra-pin mismatch (C1.1 -> $1N99)
    eprj_bad, pcb_bad = _build_two_page_project(
        tmp_path / "bad_nets",
        pcb_overrides={
            ("U1", "3"): "SPI_MISO",
            ("JP1", "1"): "GND",
            ("C1", "1"): "$1N99",
        },
    )
    res_bad = audit_sch_pcb_parity(eprj_bad)
    assert res_bad["available"] is True
    assert res_bad["status"] == "mismatch"
    assert res_bad["mismatch_count"] >= 3
    kinds = {m["kind"] for m in res_bad["mismatches"]}
    assert "named_net_mismatch" in kinds
    assert "anonymous_topology_mismatch" in kinds

    by_des = {item["designator"]: item for item in res_bad["ic_and_connector_summary"]}
    assert by_des["U1"]["matched"] is False
    assert by_des["JP1"]["matched"] is False

    doc_bad = parse_epcb2(pcb_bad)
    rep_bad = run_preflight_audit(doc_bad)
    parity_findings = [f for f in rep_bad.findings if f.code == RULE_SCH_PCB_NETLIST_MISMATCH]
    assert parity_findings
    assert all(f.severity == "CRITICAL" and f.confidence == "CONFIRMED" for f in parity_findings)
    assert rep_bad.bringup_ready is False
    assert rep_bad.parity["mismatch_count"] >= 3

    digest_bad = extract_circuit_digest(doc_bad, include_review_packet=False)
    assert digest_bad["sch_pcb_parity"]["mismatch_count"] >= 3

    # 2. Missing component on PCB + harmless mechanical EP pad tied to GND immunity
    _, pcb_miss = _build_two_page_project(
        tmp_path / "missing_comp",
        omit_pcb_comp="R1",
        extra_pcb_lines=[
            _rec("PAD", "pc_u1_ep", 99, {"netName": "GND", "layerId": 1, "num": "EP", "centerX": 300.0, "centerY": 320.0, "padAngle": 0, "defaultPad": {"padType": "RECT", "width": 40, "height": 40}}),
        ],
    )
    res_miss = audit_sch_pcb_parity(pcb_miss)
    assert any(m["kind"] == "missing_on_pcb" and m["designator"] == "R1" for m in res_miss["mismatches"])
    assert not any(m["designator"] == "U1" and m["pin"] == "EP" for m in res_miss["mismatches"])


def test_epro2_archive_and_extracted_directory_support(tmp_path: Path) -> None:
    """Verify `.epro2` zip archive and extracted directory forms both run full parity audit cleanly."""
    src_dir = tmp_path / "src_proj"
    _, pcb_path = _build_two_page_project(src_dir)
    # Build single-epru .epro2 archive by combining library + sch P1 + pcb into one .epru inside .epro2
    epru_lines = (
        (src_dir / "library" / "demo.elib2").read_text(encoding="utf-8").splitlines()
        + (src_dir / "sch" / "S1" / "P1.esch2").read_text(encoding="utf-8").splitlines()
        + (src_dir / "sch" / "S1" / "P2.esch2").read_text(encoding="utf-8").splitlines()
        + pcb_path.read_text(encoding="utf-8").splitlines()
    )
    epro2_path = tmp_path / "bundle.epro2"
    with zipfile.ZipFile(epro2_path, "w") as zf:
        zf.writestr("bundle.epru", "\n".join(epru_lines) + "\n")

    res_zip = audit_sch_pcb_parity(epro2_path)
    assert res_zip["available"] is True
    assert res_zip["status"] == "matched"
    assert res_zip["mismatch_count"] == 0

    extracted = tmp_path / "extracted_epro2"
    extracted.mkdir()
    with zipfile.ZipFile(epro2_path, "r") as zf:
        zf.extractall(extracted)
    res_dir = audit_sch_pcb_parity(extracted)
    assert res_dir["available"] is True
    assert res_dir["mismatch_count"] == 0

    # Explicit sch_path override
    res_explicit = audit_sch_pcb_parity(pcb_path, sch_path=src_dir / "sch" / "S1")
    assert res_explicit["available"] is True
    assert res_explicit["mismatch_count"] == 0


def test_real_fixtures_lab1_and_reshape_zero_mismatch() -> None:
    """Verify real `.epru` and `.eprj3` reference fixtures pass with 0 SCH<->PCB mismatches."""
    if LAB1_EPRU.is_file():
        res_lab1 = audit_sch_pcb_parity(LAB1_EPRU)
        assert res_lab1["available"] is True
        assert res_lab1["mismatch_count"] == 0
    if RESHAPE_CASE.is_dir():
        res_reshape = audit_sch_pcb_parity(RESHAPE_CASE)
        assert res_reshape["available"] is True
        assert res_reshape["mismatch_count"] == 0
