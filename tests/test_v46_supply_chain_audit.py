"""Unit and real-board tests for v4.6 Supply Chain Risk, Multi-Volume Costing,
Safe Passive Consolidation & Optional External Lifecycle Audit (`supply_chain_audit.py`).
"""

from __future__ import annotations

import hashlib
import logging
import urllib.error
import urllib.parse
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument, parse_epcb2
from rf_pilot.engine.lcsc_pricing import LcscPartQuote
from rf_pilot.engine.supply_chain_audit import (
    audit_supply_chain,
    format_supply_chain_markdown,
    query_optional_external_lifecycle,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
REAL_BOARD_EPCB2 = REPO_ROOT / "cases" / "full_board_reshape_4layer" / "pcb" / "PCB1.epcb2"


def _make_doc(
    components: list[tuple[str, str, dict[str, Any], dict[str, str]]],
    *,
    pin_meta: dict[str, dict[str, dict[str, str]]] | None = None,
    source_path: Path | None = None,
) -> PcbDocument:
    """Build an in-memory synthetic `PcbDocument` for deterministic supply-chain tests."""
    doc = PcbDocument(
        source_path=source_path or Path("synthetic_board/pcb/PCB1.epcb2"),
        doc_uuid="test_doc_uuid",
        client="EasyEDA-Pro-Test",
        max_ticket=len(components) + 10,
        pcb_block_end_line=0,
    )
    for idx, (cid, des, attrs, pins) in enumerate(components):
        full_attrs = {"Designator": des, "Add into BOM": "yes", **attrs}
        doc.components[cid] = ComponentPrimitive(
            id=cid, ticket=idx + 1, layer_id=1, x=100.0 * (idx + 1), y=100.0, angle=0.0, designator=des, attrs=full_attrs,
        )
        if pins:
            doc.component_pin_nets[cid] = dict(pins)
    if pin_meta:
        doc.component_pin_meta = {cid: {p: dict(v) for p, v in pm.items()} for cid, pm in pin_meta.items()}
    return doc


def _codes_by_des(report: dict[str, Any]) -> dict[str, set[str]]:
    out: dict[str, set[str]] = {}
    for f in report["findings"]:
        for d in f["designators"]:
            out.setdefault(d, set()).add(f["code"])
    return out


# ---------------------------------------------------------------------------
# 1. Risk Findings, DNP Exclusion & Honest Offline Behavior
# ---------------------------------------------------------------------------
def test_risk_findings_oos_eol_nrnd_low_stock_missing_single_source_and_dnp() -> None:
    doc = _make_doc(
        [
            # Out-of-stock Extended resistor (has Basic drop-in 10k 0402 -> C25744)
            ("c_r1", "R1", {"Value": "10kΩ", "Package": "0402", "Supplier Part": "C888001", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_1"}),
            # Low-stock Basic cap (qty=2 per board -> max(500, 2*1000)=2000 threshold; stock=1200 -> LOW_STOCK)
            ("c_c1", "C1", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
            ("c_c2", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
            # Curated local EOL sensor IC (MPU-6050) missing Supplier Part -> EOL + MISSING + SINGLE_SOURCE
            ("c_u1", "U1", {"Value": "MPU-6050", "Manufacturer Part": "MPU-6050", "Package": "QFN-24", "DeviceTags": ["芯片"]}, {"1": "3V3", "2": "GND", "3": "SDA", "4": "SCL", "5": "INT"}),
            # NRND wireless IC via override + documented Alternate Part (suppresses SC_SINGLE_SOURCE_ACTIVE_IC)
            ("c_u2", "U2", {"Value": "SX1278", "Manufacturer Part": "SX1278IMLTRT", "Supplier Part": "C888002", "JLCPCB Part Class": "Extended Part", "Alternate Part": "SX1268", "DeviceTags": ["芯片"]}, {"1": "3V3", "2": "GND", "3": "SPI_SCK", "4": "SPI_MISO", "5": "SPI_MOSI"}),
            # Verified cross-referenced LDO (AMS1117-3.3 has same-package UMW alternate -> NOT single-source!)
            ("c_u3", "U3", {"Value": "AMS1117-3.3", "Manufacturer Part": "AMS1117-3.3", "Supplier Part": "C6186", "Package": "SOT-223", "JLCPCB Part Class": "Basic Part", "DeviceTags": ["线性稳压器"]}, {"1": "5V", "2": "3V3", "3": "GND"}),
            # DNP resistor -> MUST be excluded completely
            ("c_r_dnp", "R99", {"Value": "DNP", "Package": "0402", "Supplier Part": "C888099", "Add into BOM": "no"}, {"1": "3V3", "2": "GND"}),
        ]
    )

    overrides = {
        "C888001": {"stock_qty": 0, "unit_price_cny": 0.05, "jlcpcb_part_class": "Extended Part"},
        "C14663": LcscPartQuote(lcsc_id="C14663", mpn="CC0603KRX7R9BB104", jlcpcb_part_class="Basic Part", is_basic_part=True, unit_price_cny=0.015, stock_qty=1200, stock_status="verified_live", pricing_source="live_lceda_lcsc"),
        "C888002": {"stock_qty": 50000, "unit_price_cny": 12.0, "lifecycle": "NRND", "jlcpcb_part_class": "Extended Part"},
        "C6186": {"stock_qty": 250000, "unit_price_cny": 0.35, "lifecycle": "ACTIVE", "jlcpcb_part_class": "Basic Part"},
    }

    report = audit_supply_chain(doc, volumes=(5, 100, 1000), quote_overrides=overrides)
    assert report["ok"] is True
    assert report["summary"]["total_populated_placements"] == 6
    assert report["summary"]["dnp_skipped_count"] == 1

    by_des = _codes_by_des(report)
    assert "R99" not in by_des
    assert "SC_OUT_OF_STOCK" in by_des["R1"]
    assert "SC_EXTENDED_FEEDER_HOTSPOT" in by_des["R1"]
    assert "SC_LOW_STOCK" in by_des["C1"] and "SC_LOW_STOCK" in by_des["C2"]
    assert "SC_PART_EOL_OR_OBSOLETE" in by_des["U1"]
    assert "SC_MISSING_SUPPLIER_PART" in by_des["U1"]
    assert "SC_SINGLE_SOURCE_ACTIVE_IC" in by_des["U1"]
    assert "SC_PART_NRND_OR_LTB" in by_des["U2"]
    assert "SC_SINGLE_SOURCE_ACTIVE_IC" not in by_des["U2"]  # suppressed by Alternate Part attr
    assert "SC_SINGLE_SOURCE_ACTIVE_IC" not in by_des.get("U3", set())  # verified xref exists

    # Verify severities & standardized schema fields on every finding
    sev_by_code = {f["code"]: f["severity"] for f in report["findings"]}
    assert sev_by_code["SC_OUT_OF_STOCK"] == "CRITICAL"
    assert sev_by_code["SC_PART_EOL_OR_OBSOLETE"] == "CRITICAL"
    assert sev_by_code["SC_PART_NRND_OR_LTB"] == "WARNING"
    assert sev_by_code["SC_LOW_STOCK"] == "WARNING"
    assert sev_by_code["SC_MISSING_SUPPLIER_PART"] == "WARNING"
    assert sev_by_code["SC_SINGLE_SOURCE_ACTIVE_IC"] == "INFO"
    for f in report["findings"]:
        assert {"code", "severity", "designators", "lcsc_id", "mpn", "summary", "recommendation", "metrics"} <= set(f.keys())

    # Extended feeder hotspot ranking: R1 (Basic drop-in, ¥20 savings) ranks above U2 (no Basic drop-in, ¥0)
    hs = report["extended_feeder_hotspots"]
    assert len(hs) == 2
    assert hs[0]["designators"] == ["R1"]
    assert hs[0]["has_basic_drop_in"] is True
    assert hs[0]["potential_feeder_savings_cny"] == 20.0
    assert hs[1]["designators"] == ["U2"]
    assert hs[1]["has_basic_drop_in"] is False


def test_honest_offline_never_fabricates_live_stock() -> None:
    doc = _make_doc(
        [
            ("c_c1", "C1", {"Value": "100nF", "Package": "0603", "Supplier Part": "C14663"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    report = audit_supply_chain(doc, allow_live=False, allow_network=False, offline_only=True)
    line = report["bom_lines"][0]
    assert line["lcsc_id"] == "C14663"
    assert line["part_class"] == "Basic Part"
    assert line["stock_qty"] is None
    assert line["stock_risk"] == "UNVERIFIED"
    assert line["stock_status"] == "unverified_offline"
    assert report["summary"]["has_unverified_offline_stock"] is True
    assert any("UNVERIFIED" in d for d in report["honesty_disclosures"])


# ---------------------------------------------------------------------------
# 2. Multi-Volume Tiered Pricing & Savings Breakdown
# ---------------------------------------------------------------------------
def test_multi_volume_tiered_pricing_and_savings_calculation() -> None:
    doc = _make_doc(
        [
            # 2x Extended 10k 0402 resistor -> auto-swappable to Basic C25744
            ("c_r1", "R1", {"Value": "10kΩ", "Package": "0402", "Supplier Part": "C888101", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_A"}),
            ("c_r2", "R2", {"Value": "10kΩ", "Package": "0402", "Supplier Part": "C888101", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_B"}),
            # 1x Active IC with tiered pricing across 5 / 100 / 1000
            ("c_u1", "U1", {"Value": "MCU_X", "Manufacturer Part": "MCU_X", "Supplier Part": "C888102", "JLCPCB Part Class": "Extended Part", "DeviceTags": ["芯片"]}, {"1": "3V3", "2": "GND", "3": "GPIO_A", "4": "GPIO_B", "5": "RST"}),
            # 1x Unpriced connector (tests unpriced_part_count & pricing_completeness_pct)
            ("c_j1", "J1", {"Value": "HDR_4P", "Package": "HDR-4P", "DeviceTags": ["连接器"]}, {"1": "3V3", "2": "GND"}),
        ]
    )

    overrides = {
        "C888101": {
            "jlcpcb_part_class": "Extended Part",
            "stock_qty": 100000,
            "tiered_price": [
                {"min_qty": 1, "max_qty": 99, "unit_price_cny": 0.10},
                {"min_qty": 100, "max_qty": 999, "unit_price_cny": 0.05},
                {"min_qty": 1000, "max_qty": None, "unit_price_cny": 0.02},
            ],
        },
        "C888102": {
            "jlcpcb_part_class": "Extended Part",
            "stock_qty": 50000,
            "tiered_price": [
                {"min_qty": 1, "max_qty": 49, "unit_price_cny": 10.0},
                {"min_qty": 50, "max_qty": 499, "unit_price_cny": 8.0},
                {"min_qty": 500, "max_qty": None, "unit_price_cny": 6.0},
            ],
        },
        # Override replacement Basic part C25744 price so savings math is exact
        "C25744": {
            "jlcpcb_part_class": "Basic Part",
            "unit_price_cny": 0.01,
            "stock_qty": 500000,
        },
    }

    report = audit_supply_chain(doc, volumes=(5, 100, 1000), quote_overrides=overrides, feeder_fee_cny=20.0)
    assert report["unpriced_part_count"] == 1
    assert report["pricing_completeness_pct"] == pytest.approx(66.7, abs=0.1)

    vb = {row["volume"]: row for row in report["volume_breakdown"]}
    # Volume 5: R1+R2 qty=10 (tier 1..99 -> 0.10 => 1.00), U1 qty=5 (tier 1..49 -> 10.0 => 50.00); ext_fee = 2*20 = 40.0
    assert vb[5]["parts_subtotal_batch_cny"] == pytest.approx(51.0)
    assert vb[5]["extended_feeder_fee_cny"] == pytest.approx(40.0)
    assert vb[5]["total_estimated_cny"] == pytest.approx(91.0)
    # Savings at vol=5: feeder ¥20 (C888101 -> C25744) + unit (0.10 - 0.01) * 10 = ¥0.90 -> ¥20.90
    assert vb[5]["basic_swap_feeder_savings_cny"] == pytest.approx(20.0)
    assert vb[5]["unit_price_savings_cny"] == pytest.approx(0.90)
    assert vb[5]["estimated_savings_cny"] == pytest.approx(20.90)

    # Volume 100: R1+R2 qty=200 (tier 100..999 -> 0.05 => 10.0), U1 qty=100 (tier 50..499 -> 8.0 => 800.0); ext_fee = 40.0
    assert vb[100]["parts_subtotal_batch_cny"] == pytest.approx(810.0)
    assert vb[100]["total_estimated_cny"] == pytest.approx(850.0)
    assert vb[100]["unit_price_savings_cny"] == pytest.approx((0.05 - 0.01) * 200)
    assert vb[100]["estimated_savings_cny"] == pytest.approx(28.0)

    # Volume 1000: R1+R2 qty=2000 (tier 1000+ -> 0.02 => 40.0), U1 qty=1000 (tier 500+ -> 6.0 => 6000.0); ext_fee = 40.0
    assert vb[1000]["parts_subtotal_batch_cny"] == pytest.approx(6040.0)
    assert vb[1000]["total_estimated_cny"] == pytest.approx(6080.0)
    assert vb[1000]["unit_price_savings_cny"] == pytest.approx((0.02 - 0.01) * 2000)
    assert vb[1000]["estimated_savings_cny"] == pytest.approx(40.0)
    assert vb[1000]["cost_per_board_cny"] < vb[100]["cost_per_board_cny"] < vb[5]["cost_per_board_cny"]


# ---------------------------------------------------------------------------
# 3. Safe Passive Consolidation & Strict Physics Exemptions
# ---------------------------------------------------------------------------
def test_passive_consolidation_catches_safe_package_and_pullup_fragmentation() -> None:
    doc = _make_doc(
        [
            # Safe Detector A: 100nF in 0603 Basic (50V) and 0402 Extended (16V) on 3V3 digital rails
            ("c_c1", "C1", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
            ("c_c2", "C2", {"Value": "100nF", "Package": "0402", "Voltage Rating": "16V", "Supplier Part": "C888201", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
            # Safe Detector B: digital pull-up 4.7k (Extended) & pull-down 5.1k (Basic) on digital nets
            ("c_r1", "R1", {"Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C888202", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "I2C_SDA"}),
            ("c_r2", "R2", {"Value": "5.1kΩ", "Package": "0402", "Supplier Part": "C25905", "JLCPCB Part Class": "Basic Part"}, {"1": "GND", "2": "BOOT0"}),
        ]
    )

    report = audit_supply_chain(doc)
    cons = report["consolidation_opportunities"]
    by_type = {c["consolidation_type"]: c for c in cons}

    assert "same_value_package_unification" in by_type
    ca = by_type["same_value_package_unification"]
    assert ca["source_designators"] == ["C2"]
    assert ca["target_designators"] == ["C1"]
    assert ca["target_package"] == "0603"
    assert ca["eliminates_extended_feeder"] is True
    assert ca["estimated_feeder_savings_cny"] == 20.0

    assert "pullup_pulldown_value_unification" in by_type
    cb = by_type["pullup_pulldown_value_unification"]
    assert cb["source_designators"] == ["R1"]
    assert cb["target_designators"] == ["R2"]
    assert cb["eliminates_extended_feeder"] is True
    assert cb["estimated_feeder_savings_cny"] == 20.0


def test_passive_consolidation_strictly_exempts_rf_opamp_fb_precision_c0g_typec_and_voltage_derating() -> None:
    doc = _make_doc(
        [
            # Reference Basic parts that might tempt an unsafe consolidator:
            ("c_c_base", "C10", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
            ("c_c_16v", "C11", {"Value": "10uF", "Package": "0402", "Voltage Rating": "16V", "Supplier Part": "C15525", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
            ("c_r_base", "R10", {"Value": "5.1kΩ", "Package": "0402", "Supplier Part": "C25905", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_OK"}),

            # 1. RF chain capacitor (100nF 0402 on RF_ANT <-> RF_CHIP) -> MUST BE EXEMPT
            ("c_ant", "ANT1", {"Value": "2.4GHz_Antenna", "FootprintName": "SMA_EDGE", "DeviceTags": ["连接器"]}, {"1": "RF_ANT", "2": "GND"}),
            ("c_rf_ic", "U_RF", {"Value": "ESP32-S3", "Manufacturer Part": "ESP32-S3", "DeviceTags": ["芯片"]}, {"1": "RF_CHIP", "2": "3V3", "3": "GND", "4": "GPIO_OK", "5": "BOOT"}),
            ("c_c_rf", "C_RF", {"Value": "100nF", "Package": "0402", "Voltage Rating": "50V", "Supplier Part": "C888301", "JLCPCB Part Class": "Extended Part"}, {"1": "RF_ANT", "2": "RF_CHIP"}),

            # 2. C0G/NP0 dielectric capacitor (100nF 0402 C0G) -> MUST BE EXEMPT
            ("c_c_c0g", "C_C0G", {"Value": "100nF", "Package": "0402", "Dielectric": "C0G", "Voltage Rating": "50V", "Supplier Part": "C888302", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),

            # 3. Voltage derating violation: 10uF 0805 50V on +24V rail (needs >= 36V) vs 16V Basic C11 -> MUST BE EXEMPT
            ("c_c_24v", "C_24V", {"Value": "10uF", "Package": "0805", "Voltage Rating": "50V", "Supplier Part": "C888303", "JLCPCB Part Class": "Extended Part"}, {"1": "+24V", "2": "GND"}),

            # 4. Op-amp feedback/gain resistor (4.7kΩ on LM358 IN- / OUT) -> MUST BE EXEMPT
            ("c_opamp", "U_AMP", {"Value": "LM358DR", "Manufacturer Part": "LM358DR", "DeviceTags": ["芯片"]}, {"1": "AMP_OUT", "2": "AMP_INV", "3": "AMP_POS", "4": "GND", "8": "5V"}),
            ("c_r_amp", "R_AMP", {"Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C888304", "JLCPCB Part Class": "Extended Part"}, {"1": "AMP_INV", "2": "GND"}),

            # 5. Regulator feedback divider resistors on FB net (4.7kΩ & 4.7kΩ) -> MUST BE EXEMPT
            ("c_reg", "U_BUCK", {"Value": "TPS5430", "Manufacturer Part": "TPS5430DDAR", "DeviceTags": ["DC-DC"]}, {"1": "BOOT", "5": "VSENSE", "7": "5V", "8": "GND"}),
            ("c_r_fb1", "R_FB1", {"Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C888305", "JLCPCB Part Class": "Extended Part"}, {"1": "5V", "2": "BUCK_FB"}),
            ("c_r_fb2", "R_FB2", {"Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C888306", "JLCPCB Part Class": "Extended Part"}, {"1": "BUCK_FB", "2": "GND"}),

            # 6. Precision <= 1% resistor (4.7kΩ ±1%) -> MUST BE EXEMPT
            ("c_r_1pct", "R_PREC", {"Value": "4.7kΩ", "Tolerance": "1%", "Package": "0402", "Supplier Part": "C888307", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_P1"}),

            # 7. E96 precision resistor (4.99kΩ) -> MUST BE EXEMPT
            ("c_r_e96", "R_E96", {"Value": "4.99kΩ", "Package": "0402", "Supplier Part": "C888308", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_P2"}),

            # 8. USB Type-C CC1 5.1kΩ resistor -> MUST BE EXEMPT (even if 4.7k digital pull-up exists)
            ("c_r_cc1", "R_CC1", {"Value": "5.1kΩ", "Package": "0603", "Supplier Part": "C888309", "JLCPCB Part Class": "Extended Part"}, {"1": "USB_CC1", "2": "GND"}),
        ],
        pin_meta={
            "c_reg": {"5": {"name": "FB", "net": "BUCK_FB"}},
        },
    )

    report = audit_supply_chain(doc)
    protected_des = {"C_RF", "C_C0G", "C_24V", "R_AMP", "R_FB1", "R_FB2", "R_PREC", "R_E96", "R_CC1"}
    for opp in report["consolidation_opportunities"]:
        touched = set(opp["source_designators"]) | set(opp["target_designators"])
        assert not (touched & protected_des), f"Unsafe consolidation touched protected parts: {opp}"
    assert report["consolidation_opportunities"] == []


# ---------------------------------------------------------------------------
# 4. Optional External Lifecycle Bridge (DigiKey & Mouser)
# ---------------------------------------------------------------------------
def test_external_lifecycle_unconfigured_and_offline_degrade_cleanly(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.delenv("DIGIKEY_CLIENT_ID", raising=False)
    monkeypatch.delenv("DIGIKEY_CLIENT_SECRET", raising=False)
    monkeypatch.delenv("MOUSER_API_KEY", raising=False)

    # Unconfigured with allow_network=True -> None, zero errors
    assert query_optional_external_lifecycle("STM32F103C8T6", allow_network=True) is None

    # Configured but allow_network=False -> None, and spy callables MUST NOT be invoked
    called: list[str] = []
    res = query_optional_external_lifecycle(
        "STM32F103C8T6",
        digikey_creds=("id", "sec"),
        mouser_api_key="mkey",
        http_get=lambda *a, **k: called.append("get") or {},
        http_post=lambda *a, **k: called.append("post") or {},
        allow_network=False,
    )
    assert res is None
    assert called == []


def test_external_lifecycle_digikey_and_mouser_mock_parsing_and_integration() -> None:
    post_calls: list[str] = []
    get_calls: list[str] = []

    def _mock_dk_post(url: str, payload: dict[str, Any], headers: dict[str, str]) -> dict[str, Any]:
        post_calls.append(url)
        return {"access_token": "tok_123"}

    def _mock_dk_get(url: str, headers: dict[str, str]) -> dict[str, Any]:
        get_calls.append(url)
        assert headers["Authorization"] == "Bearer tok_123"
        assert headers["X-DIGIKEY-Client-Id"] == "dk_id"
        if "OLD_IC_1" in url:
            return {"Product": {"ManufacturerProductNumber": "OLD_IC_1", "ProductStatus": {"Status": "Obsolete"}, "QuantityAvailable": 0}}
        return {"Product": {"ManufacturerProductNumber": "NRND_IC_2", "ProductStatus": {"Status": "Not For New Designs"}, "QuantityAvailable": 450}}

    dk_obs = query_optional_external_lifecycle(
        "OLD_IC_1", digikey_creds=("dk_id", "dk_sec"), http_post=_mock_dk_post, http_get=_mock_dk_get, allow_network=True,
    )
    assert dk_obs == {"mpn": "OLD_IC_1", "lifecycle": "OBSOLETE", "raw_status": "Obsolete", "stock_qty": 0, "source": "digikey"}

    dk_nrnd = query_optional_external_lifecycle(
        "NRND_IC_2", digikey_creds=("dk_id", "dk_sec"), http_post=_mock_dk_post, http_get=_mock_dk_get, allow_network=True,
    )
    assert dk_nrnd is not None and dk_nrnd["lifecycle"] == "NRND" and dk_nrnd["source"] == "digikey"
    assert len(post_calls) == 2 and len(get_calls) == 2

    # Mouser mock + DigiKey failure fallback -> Mouser succeeds cleanly
    def _failing_dk_get(url: str, headers: dict[str, str]) -> dict[str, Any]:
        raise urllib.error.URLError("simulated digikey outage")

    def _mock_mouser_post(url: str, payload: dict[str, Any], headers: dict[str, str]) -> dict[str, Any]:
        if "oauth2/token" in url:
            return {"access_token": "tok_fallback"}
        return {
            "SearchResults": {
                "Parts": [
                    {
                        "ManufacturerPartNumber": "MOUSER_EOL_9",
                        "LifecycleStatus": "End of Life",
                        "AvailabilityInStock": "12",
                        "SuggestedReplacement": "MOUSER_NEW_10",
                    }
                ]
            }
        }

    m_res = query_optional_external_lifecycle(
        "MOUSER_EOL_9",
        digikey_creds=("dk_id", "dk_sec"),
        mouser_api_key="m_key",
        http_get=_failing_dk_get,
        http_post=_mock_mouser_post,
        allow_network=True,
    )
    assert m_res == {
        "mpn": "MOUSER_EOL_9",
        "lifecycle": "OBSOLETE",
        "raw_status": "End of Life",
        "stock_qty": 12,
        "suggested_replacement": "MOUSER_NEW_10",
        "source": "mouser",
    }

    # End-to-end integration inside audit_supply_chain via external_providers
    doc = _make_doc(
        [
            ("c_u1", "U1", {"Value": "CUSTOM_EOL_IC", "Manufacturer Part": "OLD_IC_1", "Supplier Part": "C888501", "DeviceTags": ["芯片"]}, {"1": "3V3", "2": "GND", "3": "IO1", "4": "IO2", "5": "IO3"}),
            ("c_u2", "U2", {"Value": "CUSTOM_NRND_IC", "Manufacturer Part": "NRND_IC_2", "Supplier Part": "C888502", "DeviceTags": ["芯片"]}, {"1": "3V3", "2": "GND", "3": "IO1", "4": "IO2", "5": "IO3"}),
        ]
    )
    rep = audit_supply_chain(
        doc,
        external_providers=[
            {"name": "digikey", "client_id": "dk_id", "client_secret": "dk_sec", "http_post": _mock_dk_post, "http_get": _mock_dk_get, "allow_network": True}
        ],
    )
    by_des = _codes_by_des(rep)
    assert "SC_PART_EOL_OR_OBSOLETE" in by_des["U1"]
    assert "SC_PART_NRND_OR_LTB" in by_des["U2"]
    assert rep["external_lifecycle_results"]["OLD_IC_1"]["source"] == "digikey"
    md = format_supply_chain_markdown(rep)
    assert "SC_PART_EOL_OR_OBSOLETE" in md and "SC_PART_NRND_OR_LTB" in md


# ---------------------------------------------------------------------------
# 5. Read-Only Real-Board Test (`cases/full_board_reshape_4layer/pcb/PCB1.epcb2`)
# ---------------------------------------------------------------------------
def test_real_board_full_board_reshape_4layer_read_only() -> None:
    assert REAL_BOARD_EPCB2.is_file()
    before_sha = hashlib.sha256(REAL_BOARD_EPCB2.read_bytes()).hexdigest()

    doc = parse_epcb2(REAL_BOARD_EPCB2)
    report = audit_supply_chain(doc, volumes=(5, 100, 1000), allow_live=False, allow_network=False, offline_only=True)

    # Strict immutability guarantee on cases/
    after_sha = hashlib.sha256(REAL_BOARD_EPCB2.read_bytes()).hexdigest()
    assert after_sha == before_sha

    assert report["ok"] is True
    assert report["project_name"] == "full_board_reshape_4layer"
    assert report["summary"]["total_populated_placements"] == 10
    assert report["summary"]["dnp_skipped_count"] == 1  # R2 is DNP
    assert report["summary"]["extended_part_lines"] == 6
    assert report["summary"]["missing_supplier_part_lines"] == 4
    assert report["summary"]["has_unverified_offline_stock"] is True
    assert report["summary"]["stock_risk_counts"]["UNVERIFIED"] == 10

    by_des = _codes_by_des(report)
    assert "R2" not in by_des
    assert "SC_MISSING_SUPPLIER_PART" in by_des["U1"]
    assert "SC_MISSING_SUPPLIER_PART" in by_des["U2"]
    assert "SC_SINGLE_SOURCE_ACTIVE_IC" in by_des["U1"]  # ESP32-S3-WROOM-1 has no same-pkg xref
    assert "SC_SINGLE_SOURCE_ACTIVE_IC" not in by_des["U2"]  # AMS1117-3.3 has verified same-pkg xref

    # Extended feeder hotspots ranked with Basic drop-ins (C1, C2, R1) first
    top3_des = {h["designators"][0] for h in report["extended_feeder_hotspots"][:3]}
    assert top3_des == {"C1", "C2", "R1"}
    assert all(h["has_basic_drop_in"] and h["potential_feeder_savings_cny"] == 20.0 for h in report["extended_feeder_hotspots"][:3])

    # RF matching passives C3 (10pF C0G) and L1 (3.9nH) MUST NEVER be consolidated
    for opp in report["consolidation_opportunities"]:
        touched = set(opp["source_designators"]) | set(opp["target_designators"])
        assert "C3" not in touched and "L1" not in touched
        # If C1 (10V) and C4 (25V) on +12V are consolidated, direction MUST be C1 -> C4 (25V >= 18V), NEVER C4 -> C1 (10V)!
        if {"C1", "C4"} <= touched:
            assert opp["source_designators"] == ["C1"]
            assert opp["target_designators"] == ["C4"]

    # Multi-volume breakdown includes all 3 volumes with ¥120 feeder fee & ¥60 Basic swap savings
    assert [row["volume"] for row in report["volume_breakdown"]] == [5, 100, 1000]
    for row in report["volume_breakdown"]:
        assert row["extended_feeder_fee_cny"] == pytest.approx(120.0)
        assert row["basic_swap_feeder_savings_cny"] == pytest.approx(60.0)

    md = format_supply_chain_markdown(report)
    assert "full_board_reshape_4layer" in md
    assert "UNVERIFIED" in md
    assert "| 5 |" in md and "| 100 |" in md and "| 1000 |" in md


def test_empty_board_and_env_var_external_lifecycle_pickup(monkeypatch: pytest.MonkeyPatch) -> None:
    empty_doc = _make_doc([])
    rep = audit_supply_chain(empty_doc, volumes=(5, 100, 1000))
    assert rep["ok"] is True
    assert rep["summary"]["total_populated_placements"] == 0
    assert rep["unpriced_part_count"] == 0
    assert rep["pricing_completeness_pct"] == 100.0
    assert len(rep["volume_breakdown"]) == 3
    assert all(r["total_estimated_cny"] == 0.0 for r in rep["volume_breakdown"])
    assert format_supply_chain_markdown(rep).startswith("# 供应链风险与多批量成本审计报告")

    # Verify env vars DIGIKEY_CLIENT_ID / DIGIKEY_CLIENT_SECRET / MOUSER_API_KEY are read when creds omitted
    monkeypatch.delenv("DIGIKEY_CLIENT_ID", raising=False)
    monkeypatch.delenv("DIGIKEY_CLIENT_SECRET", raising=False)
    monkeypatch.setenv("MOUSER_API_KEY", "env_mouser_key")
    seen_urls: list[str] = []

    def _mock_post(url: str, payload: dict[str, Any], headers: dict[str, str]) -> dict[str, Any]:
        seen_urls.append(url)
        return {"SearchResults": {"Parts": [{"ManufacturerPartNumber": "ENV_PART", "LifecycleStatus": "Not Recommended for New Designs", "AvailabilityInStock": "88"}]}}

    res = query_optional_external_lifecycle("ENV_PART", http_post=_mock_post, allow_network=True)
    assert res is not None
    assert res["lifecycle"] == "NRND"
    assert res["source"] == "mouser"
    assert res["stock_qty"] == 88
    assert seen_urls and "apiKey=env_mouser_key" in seen_urls[0]


def test_no_double_counting_savings_between_basic_swap_and_consolidation() -> None:
    # C1 (100nF 0603 Basic) + C2 (100nF 0402 Extended) -> C2 can BOTH swap to Basic 0402 AND consolidate to C1 0603.
    # Total feeder savings for C2 MUST be counted ONCE (¥20), NEVER twice (¥40)!
    doc = _make_doc(
        [
            ("c_c1", "C1", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Supplier Part": "C14663", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
            ("c_c2", "C2", {"Value": "100nF", "Package": "0402", "Voltage Rating": "16V", "Supplier Part": "C888901", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    rep = audit_supply_chain(doc, volumes=(5, 100), feeder_fee_cny=20.0)
    assert len(rep["consolidation_opportunities"]) == 1
    for row in rep["volume_breakdown"]:
        assert row["extended_feeder_fee_cny"] == 20.0
        assert row["basic_swap_feeder_savings_cny"] + row["consolidation_feeder_savings_cny"] <= 20.0


# ---------------------------------------------------------------------------
# 6. Red-Team Regression Tests (P1-2 Safe Consolidation & P2-1 Secret Redaction)
# ---------------------------------------------------------------------------
def test_refuse_resistor_package_downsizing_1206_to_0402() -> None:
    # Detector A: same value 10k, 1206 (0.25W) Extended vs 0402 (0.0625W) Basic -> MUST refuse downsizing!
    doc_a = _make_doc(
        [
            ("c_r_big", "R1", {"Value": "10kΩ", "Package": "1206", "Supplier Part": "C888601", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_1"}),
            ("c_r_small", "R2", {"Value": "10kΩ", "Package": "0402", "Supplier Part": "C25744", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_2"}),
        ]
    )
    assert audit_supply_chain(doc_a)["consolidation_opportunities"] == []

    # Detector B: near-equivalent digital pull-ups 4.7k 1206 Extended vs 5.1k 0402 Basic -> MUST refuse downsizing!
    doc_b = _make_doc(
        [
            ("c_r_big", "R1", {"Value": "4.7kΩ", "Package": "1206", "Supplier Part": "C888602", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_3"}),
            ("c_r_small", "R2", {"Value": "5.1kΩ", "Package": "0402", "Supplier Part": "C25905", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_4"}),
        ]
    )
    assert audit_supply_chain(doc_b)["consolidation_opportunities"] == []

    # Upsizing 0402 Extended -> 1206 Basic IS safe and allowed
    doc_up = _make_doc(
        [
            ("c_r_small", "R1", {"Value": "10kΩ", "Package": "0402", "Supplier Part": "C888603", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_5"}),
            ("c_r_big", "R2", {"Value": "10kΩ", "Package": "1206", "Supplier Part": "C888604", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_6"}),
        ]
    )
    opps = audit_supply_chain(doc_up)["consolidation_opportunities"]
    assert len(opps) == 1
    assert opps[0]["source_designators"] == ["R1"] and opps[0]["target_designators"] == ["R2"]


def test_refuse_capacitor_dielectric_downgrade_x7r_to_y5v_and_x5r() -> None:
    # X7R (LCSC Part Name) -> Y5V (Description) Basic target: voltage & package upsizing safe, MUST refuse dielectric downgrade!
    doc_x7r_y5v = _make_doc(
        [
            ("c_x7r", "C1", {"Value": "100nF", "Package": "0402", "Voltage Rating": "50V", "LCSC Part Name": "0402 100nF 50V X7R", "Supplier Part": "C888611", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
            ("c_y5v", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Description": "0603 100nF 50V Y5V", "Supplier Part": "C888612", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert audit_supply_chain(doc_x7r_y5v)["consolidation_opportunities"] == []

    # X7R (Value) -> X5R (decoded from Samsung Manufacturer Part CL10A...) Basic target -> MUST refuse!
    doc_x7r_x5r = _make_doc(
        [
            ("c_x7r", "C1", {"Value": "100nF X7R", "Package": "0402", "Voltage Rating": "50V", "Supplier Part": "C888613", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
            ("c_x5r", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Manufacturer Part": "CL10A104KB8NNNC", "Supplier Part": "C888614", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert audit_supply_chain(doc_x7r_x5r)["consolidation_opportunities"] == []

    # X5R -> Z5U Basic target -> MUST refuse!
    doc_x5r_z5u = _make_doc(
        [
            ("c_x5r", "C1", {"Value": "100nF", "Package": "0402", "Voltage Rating": "50V", "Description": "X5R MLCC", "Supplier Part": "C888615", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
            ("c_z5u", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "LCSC Part Name": "0603 100nF 50V Z5U", "Supplier Part": "C888616", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert audit_supply_chain(doc_x5r_z5u)["consolidation_opportunities"] == []

    # Dielectric upgrade Y5V Extended -> X7R Basic IS safe and allowed
    doc_upgrade = _make_doc(
        [
            ("c_y5v", "C1", {"Value": "100nF", "Package": "0402", "Voltage Rating": "50V", "Description": "Y5V", "Supplier Part": "C888617", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
            ("c_x7r", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "50V", "Description": "X7R", "Supplier Part": "C888618", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    opps = audit_supply_chain(doc_upgrade)["consolidation_opportunities"]
    assert len(opps) == 1
    assert opps[0]["source_designators"] == ["C1"] and opps[0]["target_designators"] == ["C2"]


def test_refuse_unknown_voltage_10uf_0805_to_6v3_0402_and_bulk_cap_shrink() -> None:
    # Exact Red-Team case: Unknown-voltage 10uF 0805 -> 10uF 6.3V 0402 MUST be refused!
    doc_exact = _make_doc(
        [
            ("c_unk", "C1", {"Value": "10uF", "Package": "0805", "Supplier Part": "C888711", "JLCPCB Part Class": "Extended Part"}, {"1": "SIG_NODE", "2": "GND"}),
            ("c_lowv", "C2", {"Value": "10uF", "Package": "0402", "Voltage Rating": "6.3V", "Supplier Part": "C888712", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert audit_supply_chain(doc_exact)["consolidation_opportunities"] == []

    # Independent unknown-voltage guard check (non-bulk 100nF upsizing 0402 -> 0603):
    # Target 6.3V (< 25V) MUST be refused when source rail & cap voltage are both unknown!
    doc_unk_low = _make_doc(
        [
            ("c_unk", "C1", {"Value": "100nF", "Package": "0402", "Supplier Part": "C888713", "JLCPCB Part Class": "Extended Part"}, {"1": "SIG_NODE", "2": "GND"}),
            ("c_6v3", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "6.3V", "Supplier Part": "C888714", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert audit_supply_chain(doc_unk_low)["consolidation_opportunities"] == []

    # Conservative >= 25V target IS accepted when source voltage is unknown (and package is upsized)
    doc_unk_25v = _make_doc(
        [
            ("c_unk", "C1", {"Value": "100nF", "Package": "0402", "Supplier Part": "C888715", "JLCPCB Part Class": "Extended Part"}, {"1": "SIG_NODE", "2": "GND"}),
            ("c_25v", "C2", {"Value": "100nF", "Package": "0603", "Voltage Rating": "25V", "Supplier Part": "C888716", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert len(audit_supply_chain(doc_unk_25v)["consolidation_opportunities"]) == 1

    # Independent bulk capacitor (>= 1uF) shrink guard check: even with known 3V3 rail, 25V rating & X5R dielectric,
    # shrinking 10uF 0805 -> 0402 MUST be refused due to DC-bias derating collapse!
    doc_bulk_shrink = _make_doc(
        [
            ("c_0805", "C1", {"Value": "10uF", "Package": "0805", "Voltage Rating": "16V", "Dielectric": "X5R", "Supplier Part": "C888717", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GND"}),
            ("c_0402", "C2", {"Value": "10uF", "Package": "0402", "Voltage Rating": "25V", "Dielectric": "X5R", "Supplier Part": "C888718", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GND"}),
        ]
    )
    assert audit_supply_chain(doc_bulk_shrink)["consolidation_opportunities"] == []


def test_detector_a_target_sku_cannot_be_consumed_by_detector_b() -> None:
    # R1 (4.7k 0402 Extended) merges into R2 (4.7k 0603 Basic, C888802) in Detector A.
    # R3..R5 (5.1k 0603 Basic, C888803, qty=3) outranks C888802 in Detector B (same 0603 package, 5.1/4.7 <= 1.25),
    # yet Detector B MUST NOT select Detector A's target SKU (C888802) as a source SKU to merge away!
    doc = _make_doc(
        [
            ("c_r1", "R1", {"Value": "4.7kΩ", "Package": "0402", "Supplier Part": "C888801", "JLCPCB Part Class": "Extended Part"}, {"1": "3V3", "2": "GPIO_1"}),
            ("c_r2", "R2", {"Value": "4.7kΩ", "Package": "0603", "Supplier Part": "C888802", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_2"}),
            ("c_r3", "R3", {"Value": "5.1kΩ", "Package": "0603", "Supplier Part": "C888803", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_3"}),
            ("c_r4", "R4", {"Value": "5.1kΩ", "Package": "0603", "Supplier Part": "C888803", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_4"}),
            ("c_r5", "R5", {"Value": "5.1kΩ", "Package": "0603", "Supplier Part": "C888803", "JLCPCB Part Class": "Basic Part"}, {"1": "3V3", "2": "GPIO_5"}),
        ]
    )
    opps = audit_supply_chain(doc)["consolidation_opportunities"]
    det_a = [o for o in opps if o["consolidation_type"] == "same_value_package_unification"]
    assert len(det_a) == 1
    assert det_a[0]["source_bom_key"] == "C888801"
    assert det_a[0]["target_bom_key"] == "C888802"
    assert all(o["source_bom_key"] != "C888802" for o in opps)


def test_mouser_api_key_redacted_from_debug_exception_logs(caplog: pytest.LogCaptureFixture) -> None:
    secret_plain = "MOUSER_SUPER_SECRET_KEY_98765"
    secret_encoded = "mkey+with/special=chars&99"

    def _make_failing_post(raw_secret: str) -> Any:
        def _failing_post(url: str, payload: dict[str, Any], headers: dict[str, str]) -> dict[str, Any]:
            raise urllib.error.URLError(f"request failed for {url} (raw={raw_secret})")
        return _failing_post

    with caplog.at_level(logging.DEBUG, logger="rf_pilot.engine.supply_chain_audit"):
        res1 = query_optional_external_lifecycle("STM32F103C8T6", mouser_api_key=secret_plain, http_post=_make_failing_post(secret_plain), allow_network=True)
        res2 = query_optional_external_lifecycle("STM32F103C8T6", mouser_api_key=secret_encoded, http_post=_make_failing_post(secret_encoded), allow_network=True)

    assert res1 is None and res2 is None
    assert "Mouser lifecycle query failed" in caplog.text
    assert "apiKey=[REDACTED]" in caplog.text
    assert secret_plain not in caplog.text
    assert secret_encoded not in caplog.text
    assert urllib.parse.quote(secret_encoded, safe="") not in caplog.text

