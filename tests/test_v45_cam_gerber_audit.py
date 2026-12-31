"""v4.5 Phase B1 — pure-Python Gerber/Excellon CAM audit (post-drill copper, mask-vs-silk, flipped assembly)."""

from __future__ import annotations

import math
import zipfile
from pathlib import Path

import pytest

from rf_pilot.engine.cam_gerber_audit import (
    audit_cam_gerber_pack,
    load_cam_gerber_pack,
    parse_excellon_drill,
    parse_gerber_layer,
    render_cam_assembly_views,
)

_THREE_PHASE = Path(
    r"c:\Users\Lenovo\.gemini\antigravity\scratch\rf_hardware_journey\output\v45_verify\00_original\three_phase_bridge\three_phase_bridge.epro2"
)

_HDR_MM = "%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\n"
_HDR_IN = "%FSLAX46Y46*%\n%MOIN*%\n%LPD*%\n"


def _c(v_mm: float) -> str:
    return str(int(round(v_mm * 1_000_000)))


def _flash(x: float, y: float) -> str:
    return f"X{_c(x)}Y{_c(y)}D03*\n"


def _outline_gko() -> str:
    pts = [(0, 0), (10, 0), (10, 10), (0, 10), (0, 0)]
    body = f"X{_c(pts[0][0])}Y{_c(pts[0][1])}D02*\n" + "".join(f"X{_c(x)}Y{_c(y)}D01*\n" for x, y in pts[1:])
    return _HDR_MM + "%ADD10C,0.100000*%\nD10*\n" + body + "M02*\n"


def _write_cam_folder(root: Path, *, bottom_pad_x: float | None = 2.0) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    # Top copper: healthy 2.0 mm pad @ (3,3) [drill 0.6] + broken 1.0 mm pad @ (5,5) [drill 0.95]
    top = _HDR_MM + "%ADD10C,2.000000*%\n%ADD11C,1.000000*%\nD10*\n" + _flash(3, 3) + "D11*\n" + _flash(5, 5) + "M02*\n"
    (root / "Gerber_TopLayer.GTL").write_text(top, encoding="utf-8")
    bot = (
        _HDR_MM + "%ADD10C,2.000000*%\n%ADD11C,1.000000*%\n%ADD12C,1.200000*%\nD10*\n" + _flash(3, 3) + "D11*\n" + _flash(5, 5)
        + ("D12*\n" + _flash(bottom_pad_x, 8) if bottom_pad_x is not None else "") + "M02*\n"
    )
    (root / "Gerber_BottomLayer.GBL").write_text(bot, encoding="utf-8")
    # Top mask opening @ (8,8) d=1.5 mm, top silk line crossing it horizontally (w=0.2 mm)
    (root / "Gerber_TopSolderMaskLayer.GTS").write_text(_HDR_MM + "%ADD10C,1.500000*%\nD10*\n" + _flash(8, 8) + "M02*\n", encoding="utf-8")
    silk = _HDR_MM + "%ADD10C,0.200000*%\nD10*\n" + f"X{_c(7)}Y{_c(8)}D02*\nX{_c(9)}Y{_c(8)}D01*\n" + "M02*\n"
    (root / "Gerber_TopSilkscreenLayer.GTO").write_text(silk, encoding="utf-8")
    (root / "Gerber_BoardOutlineLayer.GKO").write_text(_outline_gko(), encoding="utf-8")
    drl = "M48\nMETRIC,TZ\nT1C0.600\nT2C0.950\n%\nT1\nX3.000Y3.000\nT2\nX5.000Y5.000\nM30\n"
    (root / "Drill_PTH_Through.DRL").write_text(drl, encoding="utf-8")
    return root


def test_rs274x_units_apertures_regions_clear_polarity_and_arcs() -> None:
    # Metric vs inch rectangle flash must yield identical mm area
    mm = parse_gerber_layer(_HDR_MM + "%ADD10R,2.540000X1.270000*%\nD10*\n" + _flash(5, 5) + "M02*\n", canonical_name="top_copper")
    inch = parse_gerber_layer(_HDR_IN + "%ADD10R,0.100000X0.050000*%\nD10*\nX500000Y500000D03*\nM02*\n", canonical_name="top_copper")
    assert mm.geometry.area == pytest.approx(2.54 * 1.27, rel=1e-3)
    assert inch.geometry.area == pytest.approx(2.54 * 1.27, rel=1e-3)

    # Obround + polygon apertures parse to non-empty shapes
    ob = parse_gerber_layer(_HDR_MM + "%ADD12O,2.000000X1.000000*%\nD12*\n" + _flash(1, 1) + "M02*\n")
    pg = parse_gerber_layer(_HDR_MM + "%ADD13P,2.000000X6*%\nD13*\n" + _flash(1, 1) + "M02*\n")
    assert 1.5 < ob.geometry.area < 2.0
    assert 2.4 < pg.geometry.area < 2.7  # regular hexagon circumscribed d=2 -> 2.598 mm2

    # G36/G37 4x4 mm region with a %LPC% clear 1 mm hole punched in the middle
    region = (
        _HDR_MM + "%ADD10C,1.000000*%\nG36*\n"
        + f"X{_c(0)}Y{_c(0)}D02*\nG01*\nX{_c(4)}Y{_c(0)}D01*\nX{_c(4)}Y{_c(4)}D01*\nX{_c(0)}Y{_c(4)}D01*\nX{_c(0)}Y{_c(0)}D01*\nG37*\n"
        + "%LPC*%\nD10*\n" + _flash(2, 2) + "M02*\n"
    )
    rg = parse_gerber_layer(region)
    assert rg.geometry.area == pytest.approx(16.0 - math.pi * 0.25, rel=2e-2)

    # G75 multi-quadrant CCW quarter arc (center offset I/J) stays within its quadrant bounds
    arc = parse_gerber_layer(
        _HDR_MM + "%ADD10C,0.200000*%\nD10*\nG75*\n" + f"X{_c(2)}Y{_c(0)}D02*\nG03*\nX{_c(0)}Y{_c(2)}I{_c(-2)}J0D01*\n" + "M02*\n"
    )
    x0, y0, x1, y1 = arc.geometry.bounds
    assert x1 == pytest.approx(2.1, abs=0.02) and y1 == pytest.approx(2.1, abs=0.02)
    assert x0 > -0.15 and y0 > -0.15  # never sweeps the long way round


def test_excellon_metric_and_g85_slot() -> None:
    hits = parse_excellon_drill("M48\nMETRIC,TZ\nT1C0.800\n%\nT1\nX1.000Y2.000\nX3.000Y2.000G85X5.000Y2.000\nM30\n", plated=False)
    assert len(hits) == 2
    assert all(h.diameter_mm == pytest.approx(0.8) for h in hits)
    assert not any(h.plated for h in hits)
    slot = max(hits, key=lambda h: h.to_geometry(16).area)
    assert slot.to_geometry(16).bounds[2] - slot.to_geometry(16).bounds[0] == pytest.approx(2.8, abs=0.05)


@pytest.mark.parametrize("as_zip", [False, True])
def test_post_drill_ring_and_mask_silk_collision_folder_and_zip(tmp_path: Path, as_zip: bool) -> None:
    folder = _write_cam_folder(tmp_path / "cam")
    src: Path = folder
    if as_zip:
        src = tmp_path / "gerber.zip"
        with zipfile.ZipFile(src, "w") as zf:
            for f in folder.iterdir():
                zf.write(f, arcname=f.name)
    res = audit_cam_gerber_pack(src, output_dir=tmp_path / "out", render_images=True)
    assert res["ok"] is True
    assert res["source_mode"] == "gerber_excellon"
    rings = [f for f in res["findings"] if f["code"] == "CAM_POST_DRILL_BROKEN_ANNULAR_RING"]
    assert rings and all(f["severity"] == "CRITICAL" for f in rings)
    assert all(abs(f["location_mm"][0] - 5.0) < 0.05 and abs(f["location_mm"][1] - 5.0) < 0.05 for f in rings)
    silk = [f for f in res["findings"] if f["code"] == "CAM_SILKSCREEN_ON_SOLDER_MASK"]
    assert silk and abs(silk[0]["location_mm"][0] - 8.0) < 0.8
    imgs = res["rendered_images"]
    for key in ("top_assembly", "bottom_assembly_flipped", "mask_silk_overlay"):
        assert Path(imgs[key]).is_file() and Path(imgs[key]).stat().st_size > 1000


def test_flipped_bottom_assembly_is_true_horizontal_mirror(tmp_path: Path) -> None:
    from PIL import Image, ImageChops

    with_pad = load_cam_gerber_pack(_write_cam_folder(tmp_path / "a", bottom_pad_x=2.0))
    no_pad = load_cam_gerber_pack(_write_cam_folder(tmp_path / "b", bottom_pad_x=None))
    ia = render_cam_assembly_views(with_pad, tmp_path / "ra", max_zoom_crops=0)["bottom_assembly_flipped"]
    ib = render_cam_assembly_views(no_pad, tmp_path / "rb", max_zoom_crops=0)["bottom_assembly_flipped"]
    a, b = Image.open(ia).convert("RGB"), Image.open(ib).convert("RGB")
    # Ignore the title/legend header strip (it embeds the source path, which differs between fixtures)
    hdr = 100
    bbox = ImageChops.difference(a.crop((0, hdr, a.width, a.height)), b.crop((0, hdr, b.width, b.height))).getbbox()
    assert bbox is not None, "bottom pad must change the flipped render"
    cx = 0.5 * (bbox[0] + bbox[2])
    # Pad sits at x=2 mm (left 20% of a centred 10 mm board) -> must land in the RIGHT half once flipped
    assert cx > 0.62 * a.width


@pytest.mark.skipif(not _THREE_PHASE.exists(), reason="three_phase_bridge isolated copy not present")
def test_real_board_epcb2_projection_has_no_false_critical_necks(tmp_path: Path) -> None:
    res = audit_cam_gerber_pack(_THREE_PHASE, output_dir=tmp_path, render_images=True, max_zoom_crops=2)
    assert res["ok"] is True and res["source_mode"] == "epcb2_cam_projection"
    # Regression: pour-corner / board-edge residues must NOT be reported as drill-induced CRITICAL necks
    assert not [f for f in res["findings"] if f["severity"] == "CRITICAL"]
    assert Path(res["rendered_images"]["bottom_assembly_flipped"]).is_file()


def test_rs274x_aperture_macro_roundrect_dual_drill_dedup_and_modal_d03(tmp_path: Path) -> None:
    """P0-1/P0-2/P1-5 regression: EasyEDA %AMRoundRect macro, dual PTH+Via drill dedup, and modal D03 flash."""
    from rf_pilot.engine.cam_gerber_parser import parse_gerber_layer

    # 1. %AMRoundRect macro (exact EasyEDA Pro v4.1.140 GTS syntax) must produce ~2.19 mm^2 pad, NOT 0.008 mm^2 dot!
    gts = (
        "%FSLAX45Y45*%\n%MOMM*%\n"
        "%AMRoundRect*1,1,$1,$2,$3*1,1,$1,$4,$5*1,1,$1,0-$2,0-$3*1,1,$1,0-$4,0-$5*"
        "20,1,$1,$2,$3,$4,$5,0*20,1,$1,$4,$5,0-$2,0-$3,0*20,1,$1,0-$2,0-$3,0-$4,0-$5,0*20,1,$1,0-$4,0-$5,$2,$3,0*"
        "4,1,4,$2,$3,$4,$5,0-$2,0-$3,0-$4,0-$5,$2,$3,0*%\n"
        "%ADD14RoundRect,0.1016X-0.675X-0.705X-0.675X0.705*%\n"
        "D14*\nX500000Y500000D03*\nX800000Y500000*\nM02*\n"  # 2nd coord tests modal D03 flash!
    )
    lyr = parse_gerber_layer(gts, canonical_name="top_solder_mask")
    assert lyr.flash_count == 2
    assert 4.1 <= lyr.geometry.area <= 4.6, f"Expected two ~2.19 mm^2 RoundRect pads, got {lyr.geometry.area:.4f} mm^2"

    # 2. Silkscreen crossing the RoundRect mask opening must be caught + dual drill files must deduplicate healthy 0.30/0.46 mm via
    cam_dir = tmp_path / "easyeda_cam"
    cam_dir.mkdir()
    (cam_dir / "Gerber_BoardOutlineLayer.GKO").write_text(
        "%FSLAX45Y45*%\n%MOMM*%\n%ADD10C,0.1*%\nD10*\nX0Y0D02*\nX1200000Y0D01*\nX1200000Y1000000D01*\nX0Y1000000D01*\nX0Y0D01*\nM02*\n",
        encoding="utf-8",
    )
    (cam_dir / "Gerber_TopLayer.GTL").write_text(
        "%FSLAX45Y45*%\n%MOMM*%\n%ADD10C,0.46*%\nD10*\nX200000Y200000D03*\nM02*\n",
        encoding="utf-8",
    )
    (cam_dir / "Gerber_TopSolderMaskLayer.GTS").write_text(gts, encoding="utf-8")
    (cam_dir / "Gerber_TopSilkscreenLayer.GTO").write_text(
        "%FSLAX45Y45*%\n%MOMM*%\n%ADD10C,0.20*%\nD10*\nX420000Y500000D02*\nX580000Y500000D01*\nM02*\n",
        encoding="utf-8",
    )
    drl = "M48\nMETRIC,TZ\nT1C0.300\n%\nT1\nX2000Y2000\nM30\n"
    (cam_dir / "Drill_PTH_Through.DRL").write_text(drl, encoding="utf-8")
    (cam_dir / "Drill_PTH_Through_Via.DRL").write_text(drl, encoding="utf-8")

    pack = load_cam_gerber_pack(cam_dir)
    assert len(pack.drills) == 1, f"Duplicate via drill must deduplicate to 1, got {len(pack.drills)}"
    res = audit_cam_gerber_pack(cam_dir, render_images=False)
    assert any(f["code"] == "CAM_SILKSCREEN_ON_SOLDER_MASK" for f in res["findings"])
    assert not any(f["code"] == "CAM_POST_DRILL_COPPER_NECK_EROSION" for f in res["findings"])
