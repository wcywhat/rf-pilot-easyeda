"""Unit tests verifying all 5 advanced RF-engineer-grade diagnostic rules & auto-return-via repair."""

from pathlib import Path

from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.analyzer import analyze_rf_pcb
from rf_pilot.engine.fixer import apply_rf_optimization


CASE1_PCB = Path(__file__).resolve().parents[1] / "cases" / "esp32_2g4_4layer" / "pcb" / "PCB1.epcb2"


def _clone_with_extra_lines(tmp_path: Path, name: str, extra_records: list[str]) -> Path:
    raw = CASE1_PCB.read_text(encoding="utf-8")
    p = tmp_path / name
    p.write_text(raw.rstrip() + "\n" + "\n".join(extra_records) + "\n", encoding="utf-8", newline="\n")
    return p


def test_real_measured_coplanar_gap_switches_between_cpwg_and_microstrip(tmp_path: Path):
    # Add top-layer GND POURED polygon 10 mil south of rf_seg_1 (y=360, w=6 -> bottom edge y=357 -> pour top at y=347)
    close_top_gnd = _clone_with_extra_lines(
        tmp_path,
        "close_gnd.epcb2",
        [
            '{"type":"POUR","ticket":90,"id":"pour_top_gnd"}||{"netName":"GND","layerId":1,"width":1,"name":"TOP_GND","order":0,"path":[["R",260,200,380,147,0,0]],"pourType":{"pourType":"SOLID","fineness":8},"keepIsland":false,"locked":false}|',
            '{"type":"POURED","ticket":91,"id":"[\\"POURED\\",\\"pour_top_gnd\\"]"}||{"pourFill":[{"strokeWidth":0,"fill":true,"path":[[260,200,"L",640,200,640,347,260,347,260,200]]}]}|',
        ],
    )
    rep_close = analyze_rf_pcb(parse_epcb2(close_top_gnd), net_name="RF_ANT", stackup_name="JLC04161H-7628")
    seg1_close = next(s for s in rep_close.segments if s.line_id == "rf_seg_1")
    assert seg1_close.mode == "cpwg"
    assert seg1_close.measured_gap_mil is not None and abs(seg1_close.measured_gap_mil - 10.0) < 0.5

    # Now place top-layer GND far away (> 5 * H ~ 42 mil): at y=200..260 (distance ~97 mil) -> pure Microstrip!
    far_top_gnd = _clone_with_extra_lines(
        tmp_path,
        "far_gnd.epcb2",
        [
            '{"type":"POUR","ticket":90,"id":"pour_top_gnd"}||{"netName":"GND","layerId":1,"width":1,"name":"TOP_GND","order":0,"path":[["R",260,200,380,60,0,0]],"pourType":{"pourType":"SOLID","fineness":8},"keepIsland":false,"locked":false}|',
            '{"type":"POURED","ticket":91,"id":"[\\"POURED\\",\\"pour_top_gnd\\"]"}||{"pourFill":[{"strokeWidth":0,"fill":true,"path":[[260,200,"L",640,200,640,260,260,260,260,200]]}]}|',
        ],
    )
    rep_far = analyze_rf_pcb(parse_epcb2(far_top_gnd), net_name="RF_ANT", stackup_name="JLC04161H-7628")
    seg1_far = next(s for s in rep_far.segments if s.line_id == "rf_seg_1")
    assert seg1_far.mode == "microstrip"
    assert seg1_far.measured_gap_mil is None


def test_crosstalk_3w_3h_flags_nearby_noisy_clock(tmp_path: Path):
    # Place SPI_CLK parallel only 18 mil away from rf_seg_1 (y=360)
    pcb = _clone_with_extra_lines(
        tmp_path,
        "xtalk.epcb2",
        [
            '{"type":"LINE","ticket":95,"id":"clk_aggressor"}||{"partitionId":"","groupId":0,"netName":"SPI_CLK_FAST","layerId":1,"startX":300,"startY":385,"endX":500,"endY":385,"width":6.0,"locked":false,"zIndex":-1}|',
        ],
    )
    rep = analyze_rf_pcb(parse_epcb2(pcb), net_name="RF_ANT", stackup_name="JLC04161H-7628")
    assert rep.crosstalk_violation_count >= 1
    xt = [d for d in rep.defects if d.code == "CROSSTALK_3W_VIOLATION"]
    assert any(d.severity == "CRITICAL" and d.metrics["aggressor_net"] == "SPI_CLK_FAST" for d in xt)


def test_open_rf_stub_detection_computes_notch_frequency(tmp_path: Path):
    # Attach a 200 mil (~5.08 mm) dangling stub at the T-junction (640, 360)
    pcb = _clone_with_extra_lines(
        tmp_path,
        "stub.epcb2",
        [
            '{"type":"LINE","ticket":96,"id":"rf_bad_stub"}||{"partitionId":"","groupId":0,"netName":"RF_ANT","layerId":1,"startX":640,"startY":360,"endX":840,"endY":360,"width":6.0,"locked":false,"zIndex":-1}|',
        ],
    )
    rep = analyze_rf_pcb(parse_epcb2(pcb), net_name="RF_ANT", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    assert rep.stub_count == 1
    stub = next(d for d in rep.defects if d.code == "RF_STUB_DETECTED")
    assert stub.severity == "CRITICAL"
    # 5.08 mm open stub on Er_eff ~3.2 -> quarter-wave notch around ~8.3 GHz
    assert 6.5 <= stub.metrics["notch_freq_ghz"] <= 10.5


def test_missing_return_via_detected_and_autofixed(tmp_path: Path):
    # Add an RF_ANT layer-transition via at (450, 360) with no nearby GND via
    pcb = _clone_with_extra_lines(
        tmp_path,
        "retvia.epcb2",
        [
            '{"type":"VIA","ticket":97,"id":"rf_trans_via"}||{"netName":"RF_ANT","centerX":450,"centerY":360,"holeDiameter":11.811,"viaDiameter":23.622,"viaType":"NORMAL","locked":false}|',
        ],
    )
    doc = parse_epcb2(pcb)
    rep_before = analyze_rf_pcb(doc, net_name="RF_ANT", stackup_name="JLC04161H-7628")
    assert rep_before.missing_return_via_count == 1

    # Fixer must auto-add symmetric GND return-path vias and drop missing_return_via_count to 0
    summary = apply_rf_optimization(
        doc,
        output_project_dir=tmp_path / "fixed_retvia",
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    assert summary.after.missing_return_via_count == 0
    assert summary.offline_drc.passed is True


def test_oversized_rf_pad_antipad_and_shunt_gnd_inductance(tmp_path: Path):
    # 1) Add an oversized 55 mil SMA launch pad over L2 GND plane
    # 2) Add a shunt capacitor C_SHUNT with RF_ANT pad + GND pad far (> 40 mil) from any GND via
    pcb = _clone_with_extra_lines(
        tmp_path,
        "pads.epcb2",
        [
            '{"type":"PAD","ticket":98,"id":"pad_sma_center"}||{"netName":"RF_ANT","layerId":1,"num":"1","centerX":800,"centerY":620,"padAngle":0,"defaultPad":{"padType":"RECT","width":55,"height":40,"radius":0}}|',
            '{"type":"COMPONENT","ticket":99,"id":"comp_c_shunt"}||{"layerId":1,"x":400,"y":360,"angle":0,"attrs":{"Designator":"C_SHUNT"}}|',
            '{"type":"PAD","ticket":100,"id":"comp_c_shunte1"}||{"netName":"RF_ANT","layerId":1,"num":"1","centerX":400,"centerY":360,"padAngle":0,"defaultPad":{"padType":"RECT","width":16,"height":16,"radius":0}}|',
            '{"type":"PAD","ticket":101,"id":"comp_c_shunte2"}||{"netName":"GND","layerId":1,"num":"2","centerX":400,"centerY":320,"padAngle":0,"defaultPad":{"padType":"RECT","width":16,"height":16,"radius":0}}|',
        ],
    )
    rep = analyze_rf_pcb(parse_epcb2(pcb), net_name="RF_ANT", freq_ghz=2.45, stackup_name="JLC04161H-7628")
    codes = {d.code for d in rep.defects}
    assert "PAD_DISCONTINUITY_ANTIPAD" in codes
    assert "HIGH_GND_RETURN_INDUCTANCE" in codes
    ind_def = next(d for d in rep.defects if d.code == "HIGH_GND_RETURN_INDUCTANCE")
    assert ind_def.metrics["est_reactance_ohm"] > 5.0
