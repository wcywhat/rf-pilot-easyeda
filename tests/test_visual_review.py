"""Tests for Multimodal Visual Board Review & True EasyEDA Pro High-Resolution PNG Exporter."""

from __future__ import annotations

import hashlib
import io
import json
import shutil
import urllib.request
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from PIL import Image

from rf_pilot.eda.lceda_cli import LcedaCli, detect_lceda_executable
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.engine.self_heal import sanitize_v3_schema_files
from rf_pilot.engine.visual_review import (
    export_project_visual_pngs,
    inspect_visual_aesthetics,
    visual_board_review,
)
from rf_pilot.eprj3.parser import SafeEpcb2Patcher, parse_epcb2
from rf_pilot.eprj3.sch_parser import SafeEschPatcher, parse_esch2

ROOT = Path(__file__).resolve().parents[1]
RESHAPE_CASE = ROOT / "cases" / "full_board_reshape_4layer"
DEMO_OUT_DIR = ROOT / "output" / "visual_review_demo"


def _project_tree_sha256(proj_dir: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    for p in sorted(proj_dir.rglob("*")):
        if p.is_file():
            out[str(p.relative_to(proj_dir))] = hashlib.sha256(p.read_bytes()).hexdigest()
    return out


def _assert_rich_png(png_path: str | Path, *, min_width: int = 800, min_variance: float = 50.0) -> tuple[int, int, float]:
    p = Path(png_path)
    assert p.is_file(), f"Expected PNG file does not exist: {p}"
    raw = p.read_bytes()
    assert raw[:8] == b"\x89PNG\r\n\x1a\n"
    with Image.open(io.BytesIO(raw)) as im:
        rgb = np.asarray(im.convert("RGB"), dtype=np.float32)
        h, w, _ = rgb.shape
        var = float(np.var(rgb))
    assert w >= min_width, f"PNG {p.name} width {w} < {min_width}"
    assert h >= 200, f"PNG {p.name} height {h} < 200"
    assert var > min_variance, f"PNG {p.name} pixel variance {var:.2f} <= {min_variance}"
    return w, h, var


def _build_defective_visual_project(dest_dir: Path) -> Path:
    """Clone `full_board_reshape_4layer` into `dest_dir` and inject human-eye SCH + PCB visual defects."""
    if dest_dir.exists():
        shutil.rmtree(dest_dir)
    shutil.copytree(RESHAPE_CASE, dest_dir)

    # 1) Schematic: place R1 Designator directly on top of R1's connected wire
    sch_file = next(dest_dir.rglob("*.esch2"))
    sdoc = parse_esch2(sch_file)
    sp = SafeEschPatcher(sdoc)
    r1_sch = sdoc.get_component("R1")
    assert r1_sch is not None
    aid_r1, _, ad_r1 = r1_sch.child_attrs["Designator"]
    pid = r1_sch.page_uuid or sp._default_page_uuid
    wx, wy = next(iter(sdoc.get_component_pin_tips(r1_sch.id).values()))
    sp._queue_line(
        sp._format_record(
            "ATTR",
            aid_r1,
            sp._alloc_ticket(pid),
            dict(ad_r1, x=round(wx - 6.0, 2), y=round(wy + 3.0, 2), rotation=0, align="LEFT_BOTTOM", valueVisible=True),
        ),
        pid,
    )
    sp.write_to_file(sch_file)

    # 2) PCB: visible silkscreens with zero pad overlap (Rule #78 clean!) yet:
    #    - R1 silkscreen drifted ~180 mil away right next to U1 (AMBIGUOUS_SILKSCREEN_OWNERSHIP + >115 mil drift)
    #    - C2 silkscreen rotated upside-down at 180 deg
    pcb_file = next(dest_dir.rglob("*.epcb2"))
    pdoc = parse_epcb2(pcb_file)
    pp = SafeEpcb2Patcher(pdoc)
    clean_pos = {
        "U1": (334.0, 490.0, 0.0),
        "U2": (595.0, 185.0, 0.0),
        "C1": (375.0, 62.0, 0.0),
        "C3": (645.0, 495.0, 0.0),
        "L1": (825.0, 495.0, 0.0),
        "ANT1": (1300.0, 680.0, 0.0),
    }
    for comp in pdoc.components.values():
        for rec in pdoc.compacted_records.values():
            if (
                rec.rec_type == "ATTR"
                and isinstance(rec.data, dict)
                and rec.data.get("parentId") == comp.id
                and rec.data.get("key") == "Designator"
            ):
                des = str(rec.data.get("value") or "").strip()
                na = dict(rec.data, valueVisible=True, origin="LEFT_BOTTOM")
                if des == "R1":
                    # R1 is at (140, 460); place silkscreen ~180 mil away at (315, 555) above U1 (zero pad overlap!)
                    na.update({"x": 315.0, "y": 555.0, "angle": 0.0})
                elif des == "C2":
                    # C2 is at (400, 220); place upside-down 180 deg at (425, 295) clear of pads
                    na.update({"x": 425.0, "y": 295.0, "angle": 180.0})
                elif des in clean_pos:
                    cx, cy, ca = clean_pos[des]
                    na.update({"x": cx, "y": cy, "angle": ca})
                else:
                    na["valueVisible"] = False
                rec.data = na
                pp._pending_lines.append(pp._format_record("ATTR", rec.rec_id, pp._alloc_ticket(), na))

    raw_pcb = pcb_file.read_text(encoding="utf-8").splitlines()
    ins = pdoc.pcb_block_end_line
    pcb_file.write_bytes(("\n".join(raw_pcb[:ins] + pp._pending_lines + raw_pcb[ins:]) + "\n").encode("utf-8"))
    sanitize_v3_schema_files(sch_file, pcb_file)
    return dest_dir


def test_synthetic_visual_defects_hitl_gate_and_auto_refinement(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    """Test 1: SCH text-on-wire + 180-mil drifted ambiguous PCB silkscreen + 180° upside-down silkscreen."""
    # Force deterministic offline Pillow geometry export in fast unit test so Test 1 runs <3s even offline,
    # while still running official `lceda-pro format validate` on repaired .esch2 & .epcb2!
    for k in ("GEMINI_API_KEY", "OPENAI_API_KEY", "RF_PILOT_VISION_API_KEY"):
        monkeypatch.delenv(k, raising=False)
    import rf_pilot.engine.visual_review as vr_mod

    orig_export = vr_mod.export_project_visual_pngs
    monkeypatch.setattr(vr_mod, "export_project_visual_pngs", lambda *a, **kw: orig_export(*a, **{**kw, "prefer_lceda": False}))

    proj_dir = _build_defective_visual_project(tmp_path / "synthetic_proj")
    before_hash = _project_tree_sha256(proj_dir)

    # Confirm Rule #77/#78 in electrical/DFM preflight did NOT catch R1's drifted pad-clear silkscreen
    pf = run_preflight_audit(parse_epcb2(next(proj_dir.rglob("*.epcb2"))))
    pf_silk_hits = [f for f in pf.findings if f.code in ("SILKSCREEN_OVERLAP_PAD", "SILKSCREEN_OUT_OF_BOARD") and "R1" in f.designators]
    assert pf_silk_hits == [], f"Expected Rule #77/#78 to miss pad-clear drifted R1 silkscreen, got {pf_silk_hits}"

    # 1) HITL Preview (`confirmed=False`): flags all 3 defect classes and mutates NOTHING
    preview_out = tmp_path / "preview_out"
    res_preview = visual_board_review(
        proj_dir,
        output_dir=preview_out,
        auto_refine=True,
        confirmed=False,
        max_silk_drift_mil=115.0,
    )
    assert res_preview["ok"] is True
    assert res_preview["status"] == "CONFIRMATION_REQUIRED"
    assert res_preview["project_mutated"] is False
    assert res_preview["vision_mode"] == "geometric_aesthetic_offline_fallback"
    assert _project_tree_sha256(proj_dir) == before_hash
    assert not (preview_out / "refined_project").exists()

    codes_before = {f["code"] for f in res_preview["before_visual_findings"]}
    subcodes_before = {f.get("subcode") for f in res_preview["before_visual_findings"]}
    assert "SCH_LABEL_OVERLAPS_WIRE_OR_PIN" in codes_before
    assert "PCB_SILKSCREEN_DRIFTED_TOO_FAR" in codes_before
    assert "AMBIGUOUS_SILKSCREEN_OWNERSHIP" in subcodes_before
    assert "PCB_SILKSCREEN_CHAOTIC_ORIENTATION" in codes_before
    assert len(res_preview["proposed_repairs"]) >= 3

    # Truthy non-boolean `confirmed="yes"` must ALSO be blocked by strict literal-bool gate
    res_nonbool = visual_board_review(proj_dir, output_dir=tmp_path / "nonbool_out", confirmed="yes")  # type: ignore[arg-type]
    assert res_nonbool["status"] == "CONFIRMATION_REQUIRED"
    assert _project_tree_sha256(proj_dir) == before_hash

    # 2) Confirmed Execution (`confirmed=True`): fixes all defects (`after_visual_issue_count == 0`)
    exec_out = tmp_path / "exec_out"
    res_exec = visual_board_review(
        proj_dir,
        output_dir=exec_out,
        auto_refine=True,
        confirmed=True,
        max_silk_drift_mil=115.0,
    )
    assert res_exec["ok"] is True
    assert res_exec["status"] == "REFINED"
    assert _project_tree_sha256(proj_dir) == before_hash  # Original project still untouched!
    assert res_exec["after_visual_issue_count"] == 0, f"Remaining visual issues: {res_exec['after_visual_findings']}"

    refined_dir = Path(res_exec["refined_project_dir"])
    assert refined_dir.is_dir()
    refined_sch = next(refined_dir.rglob("*.esch2"))
    refined_pcb = next(refined_dir.rglob("*.epcb2"))
    assert Path(res_exec["report_html_path"]).is_file()
    _assert_rich_png(res_exec["before_vs_after_closeup_png"], min_width=1000, min_variance=50.0)

    if detect_lceda_executable() is not None:
        cli = LcedaCli()
        fv_sch = cli.format_validate(refined_sch)
        fv_pcb = cli.format_validate(refined_pcb)
        assert fv_sch.ok and fv_sch.error_count == 0, f"SCH format errors: {fv_sch.problems}"
        assert fv_pcb.ok and fv_pcb.error_count == 0, f"PCB format errors: {fv_pcb.problems}"
        assert res_exec["validation"]["format_ok"] is True
        assert res_exec["validation"]["sch_format_errors"] == 0
        assert res_exec["validation"]["pcb_format_errors"] == 0


def test_passive_cluster_fallback_renderer_and_multimodal_llm_hybrid(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Verify 4th defect class (passive cluster ragged silkscreen), Pillow true-geometry renderer, and Vision LLM merge."""
    proj_dir = tmp_path / "cluster_proj"
    shutil.copytree(RESHAPE_CASE, proj_dir)

    # Add an aligned 3-resistor array (R10, R11, R12) with ragged silkscreen baselines & mixed 0°/90° angle
    stage_src = tmp_path / "cluster_seed"
    shutil.copytree(RESHAPE_CASE, stage_src)
    pdoc_seed = parse_epcb2(next(stage_src.rglob("*.epcb2")))
    pp_seed = SafeEpcb2Patcher(pdoc_seed)
    pp_seed.add_passive_component_pcb("R10", "4.7k", "0402", "C25900", "0402WGF4701TCE", 920.0, 220.0, "3V3", "GND")
    pp_seed.add_passive_component_pcb("R11", "4.7k", "0402", "C25900", "0402WGF4701TCE", 1010.0, 220.0, "3V3", "GND")
    pp_seed.add_passive_component_pcb("R12", "4.7k", "0402", "C25900", "0402WGF4701TCE", 1100.0, 220.0, "3V3", "GND")
    pcb_file = pp_seed.write_to_project(proj_dir)

    pdoc = parse_epcb2(pcb_file)
    pp = SafeEpcb2Patcher(pdoc)
    by_des = {(c.designator or "").upper(): c for c in pdoc.components.values()}
    assert pp.set_component_designator_pos(by_des["R10"], 905.0, 255.0, angle=0.0)
    assert pp.set_component_designator_pos(by_des["R11"], 995.0, 145.0, angle=90.0)  # ragged + 90 deg outlier!
    assert pp.set_component_designator_pos(by_des["R12"], 1085.0, 255.0, angle=0.0)
    raw_pcb = pcb_file.read_text(encoding="utf-8").splitlines()
    ins = pdoc.pcb_block_end_line
    pcb_file.write_bytes(("\n".join(raw_pcb[:ins] + pp._pending_lines + raw_pcb[ins:]) + "\n").encode("utf-8"))
    sanitize_v3_schema_files(None, pcb_file)

    findings = inspect_visual_aesthetics(proj_dir)
    codes = {f.code for f in findings}
    assert "PCB_PASSIVE_CLUSTER_MISALIGNED" in codes
    assert "PCB_SILKSCREEN_CHAOTIC_ORIENTATION" in codes

    # Test deterministic Pillow high-DPI true-geometry fallback renderer (`prefer_lceda=False`)
    fb_out = tmp_path / "pillow_fb"
    fb_exp = export_project_visual_pngs(
        proj_dir,
        output_dir=fb_out,
        prefix="offline",
        zoom_regions=[{"name": "array", "left": 840, "right": 1200, "bottom": 100, "top": 340}],
        prefer_lceda=False,
    )
    assert fb_exp["renderer"] == "pillow_true_geometry_fallback"
    _assert_rich_png(fb_exp["pcb_full_png"], min_width=1200, min_variance=50.0)
    _assert_rich_png(fb_exp["pcb_zoom_pngs"]["array"], min_width=1200, min_variance=50.0)
    _assert_rich_png(fb_exp["sch_pngs"][0], min_width=1200, min_variance=50.0)

    # Test zero-SDK multimodal vision LLM JSON merge via monkeypatched GEMINI_API_KEY + urlopen
    monkeypatch.setenv("GEMINI_API_KEY", "test-dummy-gemini-key")

    class _FakeResp:
        def __enter__(self) -> _FakeResp:
            return self

        def __exit__(self, *args: Any) -> None:
            return None

        def read(self) -> bytes:
            payload = {
                "candidates": [
                    {
                        "content": {
                            "parts": [
                                {
                                    "text": json.dumps(
                                        {
                                            "findings": [
                                                {
                                                    "code": "PCB_PASSIVE_CLUSTER_MISALIGNED",
                                                    "severity": "WARNING",
                                                    "domain": "PCB",
                                                    "designators": ["R99"],
                                                    "message": "Vision model noted marginal spacing near header.",
                                                }
                                            ],
                                            "summary": "Vision check completed.",
                                        }
                                    )
                                }
                            ]
                        }
                    }
                ]
            }
            return json.dumps(payload).encode("utf-8")

    import rf_pilot.engine.visual_review as vr_mod

    orig_export = vr_mod.export_project_visual_pngs
    monkeypatch.setattr(vr_mod, "export_project_visual_pngs", lambda *a, **kw: orig_export(*a, **{**kw, "prefer_lceda": False}))
    monkeypatch.setattr(urllib.request, "urlopen", lambda req, timeout=25: _FakeResp())
    res_llm = visual_board_review(proj_dir, output_dir=tmp_path / "llm_out", auto_refine=False, vision_provider="gemini")
    assert res_llm["status"] == "AUDIT_ONLY"
    assert res_llm["vision_mode"].startswith("multimodal_llm_hybrid:gemini:")
    assert any("R99" in (f.get("designators") or []) for f in res_llm["before_visual_findings"])


@pytest.mark.skipif(detect_lceda_executable() is None, reason="lceda-pro not available in environment")
def test_live_lceda_highres_png_export_and_persisted_demo() -> None:
    """Test 2: Live `lceda-pro` high-res PNG export & visual refinement persisted to `output/visual_review_demo/`."""
    if DEMO_OUT_DIR.exists():
        shutil.rmtree(DEMO_OUT_DIR)
    input_copy = DEMO_OUT_DIR / "input_project"
    _build_defective_visual_project(input_copy)

    res = visual_board_review(
        input_copy,
        output_dir=DEMO_OUT_DIR,
        auto_refine=True,
        confirmed=True,
        vision_provider="offline",
        max_silk_drift_mil=115.0,
    )

    assert res["ok"] is True
    assert res["status"] == "REFINED"
    assert res["renderer"].startswith("lceda_pro_native")
    assert res["before_visual_issue_count"] >= 3
    assert res["after_visual_issue_count"] == 0, f"Expected 0 after visual issues, got {res['after_visual_findings']}"
    assert res["validation"]["ran"] is True
    assert res["validation"]["format_ok"] is True
    assert res["validation"]["sch_format_errors"] == 0
    assert res["validation"]["pcb_format_errors"] == 0

    # Verify all real exported PNGs exist, width >= 800px, and non-blank pixel variance > 50
    for sch_p in res["before_pngs"]["sch_pngs"] + res["after_pngs"]["sch_pngs"]:
        _assert_rich_png(sch_p, min_width=800, min_variance=50.0)
    _assert_rich_png(res["before_pngs"]["pcb_full_png"], min_width=800, min_variance=50.0)
    _assert_rich_png(res["after_pngs"]["pcb_full_png"], min_width=800, min_variance=50.0)
    _assert_rich_png(res["before_pngs"]["closeup_png"], min_width=800, min_variance=50.0)
    _assert_rich_png(res["after_pngs"]["closeup_png"], min_width=800, min_variance=50.0)
    cw, _, cvar = _assert_rich_png(res["before_vs_after_closeup_png"], min_width=1600, min_variance=50.0)
    assert cw >= 1600 and cvar > 50.0
    assert Path(res["report_html_path"]).is_file()

    # Ensure zero leaked headless CLI sessions remain alive pointing at DEMO_OUT_DIR
    alive_demo = [
        s
        for s in LcedaCli().list_sessions()
        if s.get("status") == "alive" and "visual_review_demo" in str(s.get("path") or "")
    ]
    assert alive_demo == [], f"Leaked lceda-pro session(s): {alive_demo}"


def test_eprj3_manifest_file_path_resolves_sibling_pcb_and_sch(tmp_path: Path) -> None:
    """Passing a `.eprj3` manifest FILE path directly (not just parent folder) must stage sibling `pcb/` and `sch/`."""
    eprj3_file = next(RESHAPE_CASE.glob("*.eprj3"))
    exp = export_project_visual_pngs(
        eprj3_file,
        output_dir=tmp_path / "eprj3_file_export",
        prefix="chk",
        prefer_lceda=False,
    )
    assert exp["ok"] is True
    assert exp["pcb_full_png"] is not None and Path(exp["pcb_full_png"]).is_file()
    assert len(exp["sch_pngs"]) >= 1 and all(Path(p).is_file() for p in exp["sch_pngs"])


def test_rt006a_via_overlap_detection_and_never_move_silk_onto_via(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """RT-006a: Detect `PCB_SILKSCREEN_OVERLAP_VIA` and NEVER move clean cluster siblings onto vias/pads/neighbors."""
    import rf_pilot.engine.visual_review as vr_mod
    from rf_pilot.engine.preflight import designator_text_polygon
    from rf_pilot.eprj3.geometry import via_to_geometry
    from shapely.ops import unary_union

    for k in ("GEMINI_API_KEY", "OPENAI_API_KEY", "RF_PILOT_VISION_API_KEY"):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setattr(vr_mod, "detect_lceda_executable", lambda: None)

    seed_dir = tmp_path / "via_seed"
    shutil.copytree(RESHAPE_CASE, seed_dir)
    pdoc0 = parse_epcb2(next(seed_dir.rglob("*.epcb2")))
    pp0 = SafeEpcb2Patcher(pdoc0)
    # Create an aligned 3-cap passive cluster C20, C21, C22
    pp0.add_passive_component_pcb("C20", "100nF", "0402", "C1525", "CL05B104KO5NNNC", 920.0, 320.0, "3V3", "GND")
    pp0.add_passive_component_pcb("C21", "100nF", "0402", "C1525", "CL05B104KO5NNNC", 1010.0, 320.0, "3V3", "GND")
    pp0.add_passive_component_pcb("C22", "100nF", "0402", "C1525", "CL05B104KO5NNNC", 1100.0, 320.0, "3V3", "GND")
    # Place vias directly blocking C22's top & bottom cluster slots + a via under U2's starting silkscreen
    pp0.add_stitching_via(1100.0, 360.0, net_name="GND")
    pp0.add_stitching_via(1100.0, 272.0, net_name="GND")
    pp0.add_stitching_via(615.0, 205.0, net_name="GND")

    proj_dir = tmp_path / "via_proj"
    pcb_file = pp0.write_to_project(proj_dir)
    pdoc = parse_epcb2(pcb_file)
    pp = SafeEpcb2Patcher(pdoc)
    by_des = {(c.designator or "").upper(): c for c in pdoc.components.values()}
    # Ensure U2's Designator ATTR is visible (RESHAPE_CASE defaults U2 Designator to valueVisible=False)
    for arec in pdoc.compacted_records.values():
        if arec.rec_type == "ATTR" and isinstance(arec.data, dict) and arec.data.get("parentId") == by_des["U2"].id and arec.data.get("key") == "Designator":
            arec.data = dict(arec.data, valueVisible=True)
    # U2 silkscreen placed directly ON TOP of via (615, 205) -> must emit PCB_SILKSCREEN_OVERLAP_VIA!
    assert pp.set_component_designator_pos(by_des["U2"], 595.0, 192.0, angle=0.0)
    # C20 has 180-deg chaotic orientation (triggers cluster refinement for C20/C21/C22)
    assert pp.set_component_designator_pos(by_des["C20"], 900.0, 352.0, angle=180.0)
    assert pp.set_component_designator_pos(by_des["C21"], 985.0, 352.0, angle=0.0)
    # C22 starts clear of vias to the right of C22 body while vias block C22's top (1100,360) & bottom (1100,272)
    assert pp.set_component_designator_pos(by_des["C22"], 1142.0, 304.0, angle=0.0)
    raw_pcb = pcb_file.read_text(encoding="utf-8").splitlines()
    ins = pdoc.pcb_block_end_line
    pcb_file.write_bytes(("\n".join(raw_pcb[:ins] + pp._pending_lines + raw_pcb[ins:]) + "\n").encode("utf-8"))
    sanitize_v3_schema_files(None, pcb_file)

    findings = inspect_visual_aesthetics(proj_dir)
    via_findings = [f for f in findings if f.code == "PCB_SILKSCREEN_OVERLAP_VIA"]
    assert any("U2" in f.designators for f in via_findings), f"Expected U2 via overlap finding, got {findings}"
    assert not any("C22" in f.designators for f in via_findings)

    res_preview = visual_board_review(proj_dir, output_dir=tmp_path / "preview_via", confirmed=False)
    assert any(p["code"] == "PCB_SILKSCREEN_OVERLAP_VIA" for p in res_preview["proposed_repairs"])

    res_exec = visual_board_review(proj_dir, output_dir=tmp_path / "exec_via", confirmed=True)
    assert res_exec["status"] == "REFINED"
    assert not any(f["code"] == "PCB_SILKSCREEN_OVERLAP_VIA" for f in res_exec["after_visual_findings"])
    after_doc = parse_epcb2(next(Path(res_exec["refined_project_dir"]).rglob("*.epcb2")))
    via_raw_u = unary_union([via_to_geometry(v) for v in after_doc.vias.values()])
    for rec in after_doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator" and rec.data.get("valueVisible") is not False:
            des = str(rec.data.get("value") or "").strip()
            tp = designator_text_polygon(rec.data)
            if des in ("U2", "C20", "C21", "C22") and tp is not None:
                ov = float(tp.intersection(via_raw_u).area) if tp.intersects(via_raw_u) else 0.0
                assert ov == 0.0, f"Refined silkscreen {des} overlapped via (area={ov:.2f} mil^2)!"


def test_rt006b_closeup_framing_from_repairs_and_clean_subtitle_truncation(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """RT-006b: Post-repair closeup covers BOTH old & new text bounds + >=85 mil margin; subtitle truncates cleanly."""
    import rf_pilot.engine.visual_review as vr_mod
    from rf_pilot.engine.preflight import designator_text_polygon

    for k in ("GEMINI_API_KEY", "OPENAI_API_KEY", "RF_PILOT_VISION_API_KEY"):
        monkeypatch.delenv(k, raising=False)
    monkeypatch.setattr(vr_mod, "detect_lceda_executable", lambda: None)

    captured_zooms: list[tuple[str, list[dict[str, Any]]]] = []
    orig_export = vr_mod.export_project_visual_pngs

    def _spy_export(*args: Any, **kwargs: Any) -> dict[str, Any]:
        captured_zooms.append((str(kwargs.get("prefix") or ""), list(kwargs.get("zoom_regions") or [])))
        return orig_export(*args, **{**kwargs, "prefer_lceda": False})

    monkeypatch.setattr(vr_mod, "export_project_visual_pngs", _spy_export)

    proj_dir = _build_defective_visual_project(tmp_path / "framing_proj")
    res = visual_board_review(proj_dir, output_dir=tmp_path / "framing_out", confirmed=True)
    assert res["status"] == "REFINED"
    assert len(captured_zooms) == 2
    assert captured_zooms[0][0] == "before" and captured_zooms[1][0] == "after"
    assert captured_zooms[0][1] == captured_zooms[1][1] and len(captured_zooms[0][1]) == 1

    zr = captured_zooms[0][1][0]
    after_doc = parse_epcb2(next(Path(res["refined_project_dir"]).rglob("*.epcb2")))
    pcb_rep_des = {str(r["designator"]).upper() for r in res["repairs_applied"] if r.get("domain") == "PCB"}
    # At least one cluster of repaired PCB items must have >= 85 mil margin around its new silkscreen polygon
    margins_ok = False
    for rec in after_doc.compacted_records.values():
        if rec.rec_type == "ATTR" and isinstance(rec.data, dict) and rec.data.get("key") == "Designator":
            du = str(rec.data.get("value") or "").strip().upper()
            if du in pcb_rep_des:
                tp = designator_text_polygon(rec.data)
                assert tp is not None
                bx0, by0, bx1, by1 = tp.bounds
                if (bx0 - zr["left"] >= 85.0) and (zr["right"] - bx1 >= 85.0) and (by0 - zr["bottom"] >= 85.0) and (zr["top"] - by1 >= 85.0):
                    margins_ok = True
    assert margins_ok, f"Expected >= 85 mil margin around repaired silkscreen in zoom box {zr}"

    # Verify clean subtitle formatting with > 10 items (zero mid-token cut, zero dangling comma)
    many_repairs = [{"domain": "PCB", "designator": f"C{i}"} for i in range(1, 26)]
    sub = vr_mod._format_repair_subtitle(many_repairs)
    assert "(+" in sub and "more)" in sub
    assert not sub.endswith(",") and ", (+" not in sub
    assert "C1, C2, C3" in sub


def test_rt006c_top_layer_activation_silk_cap_and_pcb_first_native_export(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """RT-006c: Top-layer `selectLayer(1)`, `len(silks) <= 80` cap, PCB-first invoke, and `pcb_ok` native WebGL acceptance."""
    import base64 as _b64
    import rf_pilot.engine.visual_review as vr_mod

    # Generate a valid high-variance 1000x700 PNG byte payload for mocked WebGL output
    rng = np.random.default_rng(42)
    arr = rng.integers(10, 245, size=(700, 1000, 3), dtype=np.uint8)
    buf = io.BytesIO()
    Image.fromarray(arr, mode="RGB").save(buf, format="PNG")
    fake_png_b64 = _b64.b64encode(buf.getvalue()).decode("ascii")

    # Build a standalone PCB with 85 visible ATTRs lacking `path` (0 schematics, like RK3566 standalone .epcb2)
    seed_dir = tmp_path / "large_pcb_only"
    seed_dir.mkdir(parents=True, exist_ok=True)
    shutil.copy2(next(RESHAPE_CASE.rglob("*.epcb2")), seed_dir / "board.epcb2")
    pdoc = parse_epcb2(seed_dir / "board.epcb2")
    pp = SafeEpcb2Patcher(pdoc)
    for idx in range(1, 86):
        pp.add_passive_component_pcb(f"R{100 + idx}", "10k", "0402", "C25744", "0402WGF1002TCE", 120.0 + (idx % 12) * 80.0, 120.0 + (idx // 12) * 75.0, "3V3", "GND")
    raw_lines = (seed_dir / "board.epcb2").read_text(encoding="utf-8").splitlines()
    ins = pdoc.pcb_block_end_line
    (seed_dir / "board.epcb2").write_bytes(("\n".join(raw_lines[:ins] + pp._pending_lines + raw_lines[ins:]) + "\n").encode("utf-8"))
    sanitize_v3_schema_files(None, seed_dir / "board.epcb2")

    invoked_scripts: list[str] = []

    class _MockLcedaCli:
        def open_project(self, path: Path, headless: bool = True) -> str:
            return "mock-sid-1"

        def invoke(self, sid: str, js: str, timeout: int = 60) -> dict[str, Any]:
            invoked_scripts.append(js)
            if "return {sch:p.length,pcb:b.length}" in js:
                return {"value": {"sch": 0, "pcb": 1}}
            if "pcbFull" in js:
                return {
                    "value": {
                        "pcbFull": {"name": "pcb.png", "type": "image/png", "b64": fake_png_b64},
                        "pcbZooms": [{"name": "closeup", "img": {"name": "z.png", "type": "image/png", "b64": fake_png_b64}}],
                        "errors": [],
                    }
                }
            return {"value": []}

        def close_session(self, sid: str, destroy: bool = True) -> None:
            return None

    monkeypatch.setattr(vr_mod, "detect_lceda_executable", lambda: Path("C:/mock/lceda-pro.exe"))
    monkeypatch.setattr(vr_mod, "LcedaCli", _MockLcedaCli)

    out_exp = export_project_visual_pngs(
        seed_dir / "board.epcb2",
        output_dir=tmp_path / "native_mock_out",
        zoom_regions=[{"name": "closeup", "left": 100, "right": 500, "bottom": 100, "top": 400}],
        prefer_lceda=True,
    )
    assert out_exp["renderer"] == "lceda_pro_native_headless"
    assert out_exp["pcb_full_png"] is not None and Path(out_exp["pcb_full_png"]).is_file()
    assert "closeup" in out_exp["pcb_zoom_pngs"]

    pcb_scripts = [s for s in invoked_scripts if "pcbFull" in s]
    assert len(pcb_scripts) == 1
    assert "selectLayer?.(1)" in pcb_scripts[0]
    assert '"silks": []' in pcb_scripts[0], "Expected >80 silk_specs to be omitted (`silks: []`) so getAll() is skipped"
    assert "Array.isArray(req.silks) && req.silks.length > 0" in pcb_scripts[0]

