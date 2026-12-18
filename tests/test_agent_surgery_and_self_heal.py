"""Tests for board-level surgery, MCU pinmux/header/ECO generation, Case 4 Agent self-healing, and MCP host trace archiving."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from rf_pilot.agent.benchmark import archive_mcp_host_benchmark
from rf_pilot.agent.orchestrator import run_rf_agent
from rf_pilot.agent.providers import ChatTurnResponse, ToolCallItem
from rf_pilot.eprj3.parser import parse_epcb2
from rf_pilot.engine.preflight import run_preflight_audit
from rf_pilot.mcp_server import (
    apply_board_fix_json,
    mcp_apply_diff_pair_fix,
    mcp_apply_rf_fix,
    search_lcsc_part_json,
    sync_bom_and_run_erc_json,
)


CASES_DIR = Path(__file__).resolve().parents[1] / "cases"


def _rec(t: str, rid: str, ticket: int, inner: dict | None) -> str:
    outer = json.dumps({"type": t, "ticket": ticket, "id": rid}, separators=(",", ":"))
    if inner is None:
        return f"{outer}|||"
    return f"{outer}||{json.dumps(inner, separators=(',', ':'))}|"


def _pad_dict(net: str, layer: int, num: str, cx: float, cy: float, w: float = 24.0, h: float = 24.0) -> dict:
    return {
        "netName": net,
        "layerId": layer,
        "num": num,
        "centerX": cx,
        "centerY": cy,
        "padAngle": 0,
        "defaultPad": {"padType": "RECT", "width": w, "height": h},
    }


def _rect_poly_path(x0: float, y0: float, x1: float, y1: float) -> list:
    return [[x0, y0, "L", x1, y0, x1, y1, x0, y1, x0, y1 * 0 + y0]]


def test_board_surgery_fixes_module_antenna_power_trunk_hs_via_and_generates_eco_and_pins(tmp_path: Path) -> None:
    """Verify board-wide surgery fixes ESP32 antenna intrusion, skinny power trunk, HS return via, and writes ECO.md + board_pins.h."""
    pcb = tmp_path / "esp32_full_rev.epcb2"
    recs = [
        '{"type":"DOCHEAD"}||{"docType":"SYMBOL","uuid":"sym_esp32s3","client":"t"}|',
        _rec("ATTR", "a1", 1, {"parentId": "p1", "key": "Pin Number", "value": "1"}),
        _rec("ATTR", "a2", 2, {"parentId": "p1", "key": "Pin Name", "value": "GND"}),
        _rec("ATTR", "a3", 3, {"parentId": "p2", "key": "Pin Number", "value": "2"}),
        _rec("ATTR", "a4", 4, {"parentId": "p2", "key": "Pin Name", "value": "3V3"}),
        _rec("ATTR", "a5", 5, {"parentId": "p10", "key": "Pin Number", "value": "10"}),
        _rec("ATTR", "a6", 6, {"parentId": "p10", "key": "Pin Name", "value": "IO12"}),
        _rec("ATTR", "a7", 7, {"parentId": "p28", "key": "Pin Number", "value": "28"}),
        _rec("ATTR", "a8", 8, {"parentId": "p28", "key": "Pin Name", "value": "IO36"}),
        '{"type":"DOCHEAD"}||{"docType":"DEVICE","uuid":"dev_esp32s3","client":"t"}|',
        _rec("META", "META", 1, {"title": "ESP32-S3-WROOM-1-N16R8", "attributes": {"Symbol": "sym_esp32s3", "Manufacturer Part": "ESP32-S3-WROOM-1-N16R8"}}),
        '{"type":"DOCHEAD"}||{"docType":"PCB","uuid":"pcb_rev","client":"t"}|',
        _rec("LAYER", '["LAYER",1]', 1, {"layerType": "TOP", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",15]', 2, {"layerType": "PLANE", "layerName": "Inner1_GND", "use": True}),
        _rec("LAYER", '["LAYER",16]', 3, {"layerType": "PLANE", "layerName": "Inner2_GND", "use": True}),
        _rec("LAYER", '["LAYER",2]', 4, {"layerType": "BOTTOM", "layerName": "Bottom", "use": True}),
        _rec("POLY", "bo", 5, {"layerId": 11, "polyType": "BOARD_OUTLINE", "width": 6.0, "path": _rect_poly_path(0, 0, 2000, 1600)}),
        # L15 & L16 GND pours invading ESP32 antenna zone around (1000, 1150)
        _rec("POUR", "pr15", 6, {"netName": "GND", "layerId": 15, "path": _rect_poly_path(0, 0, 2000, 1600)}),
        _rec("POUR", "pr16", 7, {"netName": "GND", "layerId": 16, "path": _rect_poly_path(0, 0, 2000, 1600)}),
        # Components: USB1 (12V/5V source), U1 (ESP32-S3-WROOM-1-N16R8 at 1000, 700), U2 (external sensor on IO36!), C1 (10V cap on 12V rail!)
        _rec("COMPONENT", "usb1__", 10, {"layerId": 1, "x": 200, "y": 700, "angle": 0, "attrs": {"Designator": "USB1", "DeviceName": "TYPE-C", "Device": ""}}),
        _rec("COMPONENT", "u_esp_", 11, {"layerId": 1, "x": 1000, "y": 700, "angle": 0, "attrs": {"Designator": "U1", "DeviceName": "ESP32-S3-WROOM-1-N16R8", "Device": "dev_esp32s3"}}),
        _rec("COMPONENT", "u_sens", 12, {"layerId": 1, "x": 1500, "y": 700, "angle": 0, "attrs": {"Designator": "U2", "DeviceName": "BME280"}}),
        _rec("COMPONENT", "c_bad_", 13, {"layerId": 1, "x": 350, "y": 500, "angle": 0, "attrs": {"Designator": "C1", "DeviceName": "CL10A106KP8NNNC", "Value": "10uF", "Supplier Footprint": "0603"}}),
        # Pads & PAD_NETs
        _rec("PAD", "usb1__p1", 20, _pad_dict("5V_BUS", 1, "1", 200, 700)),
        _rec("PAD", "u_esp_p2", 21, _pad_dict("5V_BUS", 1, "2", 900, 700)),
        _rec("PAD", "u_esp_p1", 22, _pad_dict("GND", 1, "1", 900, 650)),
        _rec("PAD", "u_esp_p10", 23, _pad_dict("SPI_CLK", 1, "10", 1100, 650)),
        _rec("PAD", "u_esp_p28", 24, _pad_dict("EXT_PSRAM_COLLIDE", 1, "28", 1100, 700)),
        _rec("PAD", "u_sensp1", 25, _pad_dict("EXT_PSRAM_COLLIDE", 1, "1", 1500, 700)),
        _rec("PAD", "u_sensp2", 26, _pad_dict("SPI_CLK", 2, "2", 1600, 650)),
        _rec("PAD", "c_bad_p1", 27, _pad_dict("12V_IN", 1, "1", 350, 520)),
        _rec("PAD", "c_bad_p2", 28, _pad_dict("GND", 1, "2", 350, 480)),
        _rec("PAD_NET", '["PAD_NET","usb1__","1","up1"]', 30, {"padNet": "5V_BUS"}),
        _rec("PAD_NET", '["PAD_NET","u_esp_","2","ep2"]', 31, {"padNet": "5V_BUS"}),
        _rec("PAD_NET", '["PAD_NET","u_esp_","1","ep1"]', 32, {"padNet": "GND"}),
        _rec("PAD_NET", '["PAD_NET","u_esp_","10","ep10"]', 33, {"padNet": "SPI_CLK"}),
        _rec("PAD_NET", '["PAD_NET","u_esp_","28","ep28"]', 34, {"padNet": "EXT_PSRAM_COLLIDE"}),
        # Give U1 >= 8 pins in PAD_NET so it qualifies as major load IC & multi-pin MCU
        *[
            _rec("PAD_NET", json.dumps(["PAD_NET", "u_esp_", str(30 + k), f"ex{k}"], separators=(",", ":")), 35 + k, {"padNet": f"GPIO_EXTRA_{k}"})
            for k in range(6)
        ],
        _rec("PAD_NET", '["PAD_NET","u_sens","1","sp1"]', 45, {"padNet": "EXT_PSRAM_COLLIDE"}),
        _rec("PAD_NET", '["PAD_NET","u_sens","2","sp2"]', 46, {"padNet": "SPI_CLK"}),
        _rec("PAD_NET", '["PAD_NET","c_bad_","1","cp1"]', 47, {"padNet": "12V_IN"}),
        _rec("PAD_NET", '["PAD_NET","c_bad_","2","cp2"]', 48, {"padNet": "GND"}),
        # Skinny 8-mil 5V_BUS power trunk in open space -> triggers POWER_TRUNK_NECKDOWN
        _rec("LINE", "pwr_skinny", 50, {"netName": "5V_BUS", "layerId": 1, "startX": 200, "startY": 700, "endX": 900, "endY": 700, "width": 8.0}),
        # Connect EXT_PSRAM_COLLIDE and GND so no UNROUTED_NET noise
        _rec("LINE", "psram_ln", 51, {"netName": "EXT_PSRAM_COLLIDE", "layerId": 1, "startX": 1100, "startY": 700, "endX": 1500, "endY": 700, "width": 8.0}),
        _rec("LINE", "gnd_ln", 52, {"netName": "GND", "layerId": 1, "startX": 350, "startY": 480, "endX": 900, "endY": 650, "width": 20.0}),
        # SPI_CLK transitions L1 -> L2 via at (1350, 650) with NO nearby GND via!
        _rec("LINE", "clk_1", 53, {"netName": "SPI_CLK", "layerId": 1, "startX": 1100, "startY": 650, "endX": 1350, "endY": 650, "width": 6.0}),
        _rec("VIA", "clk_v", 54, {"netName": "SPI_CLK", "centerX": 1350, "centerY": 650, "holeDiameter": 12.0, "viaDiameter": 24.0, "viaType": "NORMAL"}),
        _rec("LINE", "clk_2", 55, {"netName": "SPI_CLK", "layerId": 2, "startX": 1350, "startY": 650, "endX": 1600, "endY": 650, "width": 6.0}),
    ]
    pcb.write_text("\n".join(recs) + "\n", encoding="utf-8")

    before_codes = {f.code for f in run_preflight_audit(parse_epcb2(pcb)).findings}
    assert "MCU_OCTAL_PSRAM_PIN_CONFLICT" in before_codes
    assert "MODULE_ANTENNA_KEEPOUT_VIOLATION" in before_codes
    assert "POWER_TRUNK_NECKDOWN" in before_codes
    assert "HS_VIA_MISSING_RETURN_VIA" in before_codes
    assert "CAP_VOLTAGE_OVERSTRESS" in before_codes

    out_dir = tmp_path / "board_fixed"
    res = apply_board_fix_json(
        project_path=str(pcb),
        output_dir=str(out_dir),
        write_stackup_name="JLC04161H-7628",
        target_power_width_mil=22.0,
    )
    assert res["antenna_keepouts_added"] == 4
    assert res["power_segments_widened"] >= 1
    assert res["hs_return_vias_added"] == 1
    assert res["stackup_written"] == "JLC04161H-7628"
    assert len(res["lcsc_bom_recommendations"]) >= 1

    # Re-verify patched PCB: antenna intrusion, power neckdown, and missing HS return via are ALL eliminated!
    after_codes = {f.code for f in run_preflight_audit(parse_epcb2(res["output_epcb2"])).findings}
    assert "MODULE_ANTENNA_KEEPOUT_VIOLATION" not in after_codes
    assert "POWER_TRUNK_NECKDOWN" not in after_codes
    assert "HS_VIA_MISSING_RETURN_VIA" not in after_codes

    eco_txt = Path(res["eco_markdown_path"]).read_text(encoding="utf-8")
    assert "工程变更记录单" in eco_txt
    assert "C" in eco_txt and "25V" in eco_txt

    pins_txt = Path(res["firmware_header_path"]).read_text(encoding="utf-8")
    assert "#define PIN_SPI_CLK" in pins_txt and "12" in pins_txt

    # Verify standalone LCSC part search returns real C-numbers with Basic Part priority
    lcsc_res = search_lcsc_part_json(value="5.1kΩ", package="0603")
    assert lcsc_res["ok"] is True
    assert any(c["lcsc_id"].startswith("C") for c in lcsc_res["candidates"])


class _CrowdedSelfHealingAgentDouble:
    """Agent LLM double demonstrating genuine multi-turn stackup self-healing on Case 4."""

    vendor_id = "google"
    model_name = "gemini-2.5-pro"

    def chat(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]]) -> ChatTurnResponse:
        tool_msgs = [m for m in messages if m["role"] == "tool"]
        user_msg = next(m["content"] for m in messages if m["role"] == "user")
        proj = str(CASES_DIR / "crowded_rf_self_heal_4layer")
        out_root = user_msg.split("OUT=")[1].strip()

        if len(tool_msgs) == 0:
            # Turn 1: Try standard free 7628 stackup first
            return ChatTurnResponse(
                content="先尝试标准嘉立创 JLC04161H-7628 叠层修补 RF_ANT。",
                tool_calls=[
                    ToolCallItem(
                        "call_1",
                        "apply_rf_fix",
                        {
                            "project_path": proj,
                            "output_dir": f"{out_root}/try_7628",
                            "net_name": "RF_ANT",
                            "freq_ghz": 2.45,
                            "stackup_name": "JLC04161H-7628",
                        },
                    )
                ],
                model_version="gemini-2.5-pro",
            )

        if len(tool_msgs) == 1:
            first_res = json.loads(tool_msgs[0]["content"])
            assert first_res["acceptance_passed"] is False
            assert len(first_res["width_clamped_segments"]) >= 1
            # Turn 2: Inspect available thin stackups after observing width clamping (`max_safe_width_mil = 7.2`)!
            return ChatTurnResponse(
                content="发现 7628 叠层 50Ω 线宽被邻近 3V3_PWR 障碍物钳位在 7.2 mil 导致阻抗高达 ~67Ω，查询更薄介质叠层。",
                tool_calls=[ToolCallItem("call_2", "list_stackups", {})],
                model_version="gemini-2.5-pro",
            )

        if len(tool_msgs) == 2:
            # Turn 3: Switch to thin-prepreg JLC04161H-3313 (~6.75 mil <= 7.2 mil!) and re-apply RF fix
            return ChatTurnResponse(
                content="切换至 JLC04161H-3313 薄介质叠层（介质厚 0.10mm，50Ω 线宽约 6.75 mil <= 7.2 mil 通道上限）重新修补！",
                tool_calls=[
                    ToolCallItem(
                        "call_3",
                        "apply_rf_fix",
                        {
                            "project_path": proj,
                            "output_dir": f"{out_root}/healed_3313",
                            "net_name": "RF_ANT",
                            "freq_ghz": 2.45,
                            "stackup_name": "JLC04161H-3313",
                        },
                    )
                ],
                model_version="gemini-2.5-pro",
            )

        final_res = json.loads(tool_msgs[-1]["content"])
        assert final_res["acceptance_passed"] is True
        return ChatTurnResponse(
            content="已通过自主切换 JLC04161H-3313 叠层将拥挤通道 RF_ANT 精准收敛至 50.0Ω 且零碰撞通过 DRC！",
            tool_calls=[],
            model_version="gemini-2.5-pro",
        )


def test_case4_crowded_rf_agent_multi_turn_stackup_self_healing(tmp_path: Path) -> None:
    """Verify Case 4 fails 50Ω on thick 7628 due to tight neighbor clearance and self-heals to 50.0Ω on thin 3313."""
    res = run_rf_agent(
        provider=_CrowdedSelfHealingAgentDouble(),
        user_prompt=f"请优化拥挤射频板 Case 4 至 50Ω OUT={tmp_path.as_posix()}",
        output_dir=tmp_path / "agent_case4",
    )
    assert res.acceptance_passed is True
    assert res.turns == 4
    assert res.tool_calls_executed == 3
    assert res.last_fix_result is not None
    assert res.last_fix_result["width_clamped_segments"] == []
    assert abs(res.last_fix_result["after_avg_z0"] - 50.0) <= 2.5


def test_mcp_host_trace_recording_and_leaderboard_archiving(tmp_path: Path, monkeypatch) -> None:
    """Verify MCP tool invocations auto-record JSONL traces and archive cleanly into LEADERBOARD.md."""
    trace_file = tmp_path / "mcp_trace.jsonl"
    monkeypatch.setenv("RF_PILOT_MCP_TRACE_FILE", str(trace_file))

    mcp_apply_rf_fix(
        project_path=str(CASES_DIR / "esp32_2g4_4layer"),
        output_dir=str(tmp_path / "c1"),
        net_name="RF_ANT",
        freq_ghz=2.45,
        stackup_name="JLC04161H-7628",
    )
    mcp_apply_rf_fix(
        project_path=str(CASES_DIR / "lora_subg_split_gnd"),
        output_dir=str(tmp_path / "c2"),
        net_name="LORA_RF",
        freq_ghz=0.868,
        stackup_name="JLC04161H-7628",
    )
    mcp_apply_diff_pair_fix(
        project_path=str(CASES_DIR / "usb_hs_diff_4layer"),
        output_dir=str(tmp_path / "c3"),
        pos_net="USB_DP",
        neg_net="USB_DM",
        freq_ghz=0.48,
        target_zdiff_ohm=90.0,
        stackup_name="JLC04161H-7628",
    )
    assert trace_file.is_file()
    assert len(trace_file.read_text(encoding="utf-8").splitlines()) == 3

    bench_dir = tmp_path / "benchmarks"
    summary = archive_mcp_host_benchmark(
        vendor_id="google",
        host_name="Google Antigravity",
        model_version="gemini-antigravity-host",
        bench_dir=bench_dir,
        trace_file=trace_file,
    )
    assert summary.unique_passing_vendors == 1
    assert summary.passing_vendors == ["google"]
    lb = (bench_dir / "LEADERBOARD.md").read_text(encoding="utf-8")
    assert "**✅ PASS (计 1 家)** [宿主:Google Antigravity]" in lb


def test_three_way_sch_pcb_bom_sync_auto_upgrades_overstressed_cap_and_skips_dnp(tmp_path: Path) -> None:
    """Verify 3-way sync patches .esch2 + .epcb2, clears CAP_VOLTAGE_OVERSTRESS, and exports JLCPCB SMT BOM CSV."""
    proj_dir = tmp_path / "rev_proj"
    (proj_dir / "pcb").mkdir(parents=True)
    (proj_dir / "sch").mkdir(parents=True)

    # Schematic page with C1 (10uF / 10V on +12V_IN), R1 (missing Value -> explicit upgrade), and C_DNP (DNP)
    sch_lines = [
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"SCH_PAGE","uuid":"sch_p1","client":"test"}|',
        _rec("COMPONENT", "sc_c1", 1, {"x": 100, "y": 100}),
        _rec("ATTR", "sa_c1_des", 2, {"parentId": "sc_c1", "key": "Designator", "value": "C1", "valueVisible": True}),
        _rec("ATTR", "sa_c1_val", 3, {"parentId": "sc_c1", "key": "Value", "value": "10uF", "valueVisible": True}),
        _rec("ATTR", "sa_c1_vr", 4, {"parentId": "sc_c1", "key": "Voltage Rating", "value": "10V", "valueVisible": False}),
        _rec("ATTR", "sa_c1_sp", 5, {"parentId": "sc_c1", "key": "Supplier Part", "value": "C19702", "valueVisible": False}),
        _rec("COMPONENT", "sc_r1", 6, {"x": 200, "y": 100}),
        _rec("ATTR", "sa_r1_des", 7, {"parentId": "sc_r1", "key": "Designator", "value": "R1", "valueVisible": True}),
        _rec("COMPONENT", "sc_dnp", 8, {"x": 300, "y": 100}),
        _rec("ATTR", "sa_dnp_des", 9, {"parentId": "sc_dnp", "key": "Designator", "value": "C99", "valueVisible": True}),
        _rec("ATTR", "sa_dnp_val", 10, {"parentId": "sc_dnp", "key": "Value", "value": "DNP", "valueVisible": True}),
    ]
    (proj_dir / "sch" / "P1.esch2").write_text("\n".join(sch_lines) + "\n", encoding="utf-8")

    # PCB with C1 across +12V_IN and GND, R1 across 3V3 and I2C_SDA, C99 as DNP
    pcb_lines = [
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"FOOTPRINT","uuid":"fp0603","client":"test"}|',
        _rec("PAD", "fp1", 1, _pad_dict("", 1, "1", -28.0, 0.0)),
        _rec("PAD", "fp2", 2, _pad_dict("", 1, "2", 28.0, 0.0)),
        '{"type":"DOCHEAD","version":"3.0"}||{"docType":"PCB","uuid":"pcb_u1","client":"test"}|',
        _rec("LAYER", '["LAYER",1]', 10, {"layerId": 1, "layerType": "SIGNAL", "layerName": "Top", "use": True}),
        _rec("LAYER", '["LAYER",2]', 11, {"layerId": 2, "layerType": "SIGNAL", "layerName": "Bottom", "use": True}),
        _rec("LINE", "bo1", 12, {"netName": "", "layerId": 11, "startX": 0, "startY": 0, "endX": 1200, "endY": 0, "width": 6}),
        _rec("LINE", "bo2", 13, {"netName": "", "layerId": 11, "startX": 1200, "startY": 0, "endX": 1200, "endY": 900, "width": 6}),
        _rec("LINE", "bo3", 14, {"netName": "", "layerId": 11, "startX": 1200, "startY": 900, "endX": 0, "endY": 900, "width": 6}),
        _rec("LINE", "bo4", 15, {"netName": "", "layerId": 11, "startX": 0, "startY": 900, "endX": 0, "endY": 0, "width": 6}),
        _rec(
            "COMPONENT",
            "pc_c1",
            20,
            {
                "layerId": 1,
                "x": 300,
                "y": 300,
                "angle": 0,
                "attrs": {"Designator": "C1", "Footprint": "fp0603", "FootprintName": "C0603", "Value": "10uF", "Voltage Rating": "10V"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","pc_c1","1","fp1"]', 21, {"padNet": "+12V_IN"}),
        _rec("PAD_NET", '["PAD_NET","pc_c1","2","fp2"]', 22, {"padNet": "GND"}),
        _rec(
            "COMPONENT",
            "pc_r1",
            23,
            {
                "layerId": 1,
                "x": 500,
                "y": 300,
                "angle": 0,
                "attrs": {"Designator": "R1", "Footprint": "fp0603", "FootprintName": "R0603"},
            },
        ),
        _rec("PAD_NET", '["PAD_NET","pc_r1","1","fp1"]', 24, {"padNet": "+3V3"}),
        _rec("PAD_NET", '["PAD_NET","pc_r1","2","fp2"]', 25, {"padNet": "I2C_SDA"}),
        _rec(
            "COMPONENT",
            "pc_dnp",
            26,
            {
                "layerId": 1,
                "x": 700,
                "y": 300,
                "angle": 0,
                "attrs": {"Designator": "C99", "Footprint": "fp0603", "FootprintName": "C0603", "Value": "DNP"},
            },
        ),
    ]
    (proj_dir / "pcb" / "PCB1.epcb2").write_text("\n".join(pcb_lines) + "\n", encoding="utf-8")

    # Before sync: C1 triggers CAP_VOLTAGE_OVERSTRESS (10V < 12V) and R1 triggers PASSIVE_VALUE_MISSING
    before_doc = parse_epcb2(proj_dir / "pcb" / "PCB1.epcb2")
    before_codes = {f.code for f in run_preflight_audit(before_doc).findings}
    assert "CAP_VOLTAGE_OVERSTRESS" in before_codes
    assert "PASSIVE_VALUE_MISSING" in before_codes

    # Execute 3-way sync: C1 auto-upgraded from findings (>=25V MLCC), R1 explicitly populated with 4.7kΩ Basic Part C25890
    sync_out = tmp_path / "sync_out"
    res = sync_bom_and_run_erc_json(
        project_path=str(proj_dir),
        output_dir=str(sync_out),
        replacements=[{"designator": "R1", "lcsc_id": "C25890", "value": "4.7kΩ", "reason": "补齐 I2C_SDA 上拉电阻参数"}],
        auto_from_findings=True,
        validate_erc_drc=False,
    )
    assert res["synced_components_count"] == 2
    assert set(res["pcb_updated_designators"]) == {"C1", "R1"}

    # Re-parse patched project: both CAP_VOLTAGE_OVERSTRESS and PASSIVE_VALUE_MISSING must be 100% eliminated!
    after_doc = parse_epcb2(res["patched_epcb2"])
    after_codes = {f.code for f in run_preflight_audit(after_doc).findings}
    assert "CAP_VOLTAGE_OVERSTRESS" not in after_codes
    assert "PASSIVE_VALUE_MISSING" not in after_codes

    # Patched schematic P1.esch2 must contain the updated 25V rating and C25890 Supplier Part via monotonic ticket
    patched_sch_txt = Path(res["patched_schematic_files"][0]).read_text(encoding="utf-8")
    assert '"value":"25V"' in patched_sch_txt
    assert '"value":"C25890"' in patched_sch_txt
    assert '"value":"4.7kΩ"' in patched_sch_txt

    # Production JLCPCB SMT BOM CSV must include C1 (25V) and R1 (C25890), and MUST exclude DNP part C99!
    bom_csv_txt = Path(res["bom_jlcpcb_smt"]["bom_csv_path"]).read_text(encoding="utf-8-sig")
    assert "Comment,Designator,Footprint,LCSC Part #" in bom_csv_txt
    assert "C25890" in bom_csv_txt
    assert "25V" in bom_csv_txt
    assert "C99" not in bom_csv_txt
    assert res["bom_jlcpcb_smt"]["skipped_dnp_designators"] == ["C99"]
