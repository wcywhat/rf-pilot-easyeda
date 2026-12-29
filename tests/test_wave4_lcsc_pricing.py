"""Unit tests for Wave-4 Item #7: Real-Time LCSC Stock & Tiered Pricing Backfill."""

from __future__ import annotations

import json
import urllib.error
from pathlib import Path
from typing import Any

import pytest

from rf_pilot.engine.lcsc_pricing import (
    DEFAULT_USD_TO_CNY_RATE,
    JLCPCB_EXTENDED_PART_FEE_CNY,
    LcscPartQuote,
    classify_stock_risk,
    clear_lcsc_pricing_cache,
    enrich_reshape_items_with_lcsc_pricing,
    fetch_lcsc_quote,
    fetch_lcsc_quotes,
    format_eco_pricing_markdown,
    normalize_lcsc_id,
    normalize_lifecycle,
    normalize_tiered_price,
    resolve_tiered_unit_price,
)


class _FakeLcedaCli:
    """Deterministic fake `LcedaCli` recording invoke counts and returning canned batch payloads."""

    def __init__(
        self,
        *,
        alive_session: dict[str, Any] | None = None,
        invoke_handler: Any = None,
    ) -> None:
        self.alive_session = alive_session
        self.invoke_handler = invoke_handler
        self.invoke_calls: list[tuple[str, str, int]] = []

    def _pick_alive_session(self, session_id: str | None = None) -> dict[str, Any] | None:
        if self.alive_session is None:
            return None
        if session_id and str(self.alive_session.get("sessionId")) != str(session_id):
            return None
        return self.alive_session

    def invoke(self, session_id: str, code: str, timeout: int = 45) -> dict[str, Any]:
        self.invoke_calls.append((session_id, code, timeout))
        if self.invoke_handler is None:
            return {"ok": True, "value": {"ok": True, "devices": [], "apiById": {}}}
        return self.invoke_handler(session_id, code, timeout)


def test_normalize_helpers_and_tiered_price_interpolation() -> None:
    assert normalize_lcsc_id(" c14663 ") == "C14663"
    assert normalize_lcsc_id("C0123") == ""
    assert normalize_lcsc_id("INVALID") == ""

    raw_tiers = [
        {"ladder": 30, "cnyPrice": 0.02},
        {"ladder": 1, "cnyPrice": 0.05},
        {"ladder": 10, "cnyPrice": 0.035},
        {"ladder": 100, "cnyPrice": 0.015},
    ]
    tiers = normalize_tiered_price(raw_tiers)
    assert tiers == [
        {"min_qty": 1, "max_qty": 9, "unit_price_cny": 0.05},
        {"min_qty": 10, "max_qty": 29, "unit_price_cny": 0.035},
        {"min_qty": 30, "max_qty": 99, "unit_price_cny": 0.02},
        {"min_qty": 100, "max_qty": None, "unit_price_cny": 0.015},
    ]

    assert resolve_tiered_unit_price(tiers, order_qty=1) == pytest.approx(0.05)
    assert resolve_tiered_unit_price(tiers, order_qty=5) == pytest.approx(0.05)
    assert resolve_tiered_unit_price(tiers, order_qty=9) == pytest.approx(0.05)
    assert resolve_tiered_unit_price(tiers, order_qty=10) == pytest.approx(0.035)
    assert resolve_tiered_unit_price(tiers, order_qty=29) == pytest.approx(0.035)
    assert resolve_tiered_unit_price(tiers, order_qty=30) == pytest.approx(0.02)
    assert resolve_tiered_unit_price(tiers, order_qty=250) == pytest.approx(0.015)
    assert resolve_tiered_unit_price(tiers, order_qty=0) == pytest.approx(0.05)

    # Below-MOQ order falls back cleanly to first tier
    moq_tiers = normalize_tiered_price([{"min_qty": 10, "max_qty": 49, "unit_price_cny": 0.12}, {"min_qty": 50, "unit_price_cny": 0.08}])
    assert resolve_tiered_unit_price(moq_tiers, order_qty=3) == pytest.approx(0.12)

    # USD tiers & string tier syntax
    usd_tiers = normalize_tiered_price([{"startNumber": 1, "endNumber": -1, "usdPrice": 0.10}], usd_to_cny_rate=7.25)
    assert usd_tiers == [{"min_qty": 1, "max_qty": None, "unit_price_cny": pytest.approx(0.725)}]
    str_tiers = normalize_tiered_price("1+:¥0.08, 10+:¥0.05")
    assert len(str_tiers) == 2
    assert resolve_tiered_unit_price(str_tiers, order_qty=15) == pytest.approx(0.05)


def test_stock_risk_classification_and_lifecycle() -> None:
    assert classify_stock_risk(None) == "UNVERIFIED"
    assert classify_stock_risk(0) == "OUT_OF_STOCK"
    assert classify_stock_risk(-3) == "OUT_OF_STOCK"
    assert classify_stock_risk(499, order_qty=5, low_stock_threshold=500) == "LOW_STOCK"
    assert classify_stock_risk(500, order_qty=5, low_stock_threshold=500) == "IN_STOCK"
    assert classify_stock_risk(999, order_qty=200, low_stock_threshold=500) == "LOW_STOCK"
    assert classify_stock_risk(1000, order_qty=200, low_stock_threshold=500) == "IN_STOCK"

    assert normalize_lifecycle("Active") == "ACTIVE"
    assert normalize_lifecycle("NRND - Not Recommended for New Designs") == "NRND"
    assert normalize_lifecycle("Discontinued") == "OBSOLETE"
    assert normalize_lifecycle("", extra={"isStopSale": True}) == "OBSOLETE"
    assert normalize_lifecycle("", description="器件已停产") == "OBSOLETE"
    assert normalize_lifecycle("") == "UNKNOWN"


def test_honest_offline_fallback_never_fabricates_live_stock(tmp_path: Path) -> None:
    cache_file = tmp_path / "offline_cache.json"
    # C14663 exists in _OFFLINE_VERIFIED_JLCPCB_CATALOG (which has static stock=2100000)
    quotes = fetch_lcsc_quotes(
        ["C14663", "C9876543"],
        order_qty=10,
        allow_live=False,
        cache_path=cache_file,
    )

    q_known = quotes["C14663"]
    assert isinstance(q_known, LcscPartQuote)
    assert q_known.mpn == "CC0603KRX7R9BB104"
    assert q_known.jlcpcb_part_class == "Basic Part"
    assert q_known.is_basic_part is True
    assert q_known.unit_price_cny is not None and q_known.unit_price_cny == pytest.approx(round(0.0020 * DEFAULT_USD_TO_CNY_RATE, 4))
    assert q_known.tiered_price == []
    # IRON HONESTY RULE: static catalog stock must NEVER be returned as live stock!
    assert q_known.stock_qty is None
    assert q_known.stock_risk == "UNVERIFIED"
    assert q_known.pricing_source == "offline_reference_catalog"
    assert q_known.stock_status == "unverified_offline"
    assert q_known.fetched_at_epoch is None
    assert "未核验" in q_known.warning

    q_unknown = quotes["C9876543"]
    assert q_unknown.mpn == ""
    assert q_unknown.unit_price_cny is None
    assert q_unknown.stock_qty is None
    assert q_unknown.stock_risk == "UNVERIFIED"
    assert q_unknown.pricing_source == "offline_reference_catalog"
    assert q_unknown.stock_status == "unverified_offline"
    # Offline fallbacks must NOT be written into live cache
    assert not cache_file.exists()


def test_tier1_live_lceda_batch_parsing_and_mixed_shapes(tmp_path: Path) -> None:
    cache_file = tmp_path / "live_cache.json"

    def _fake_invoke(sid: str, js: str, timeout: int) -> dict[str, Any]:
        assert "eda.lib_Device.getByLcscIds" in js
        assert "eda.sys_ClientUrl.request" in js
        return {
            "ok": True,
            "value": {
                "ok": True,
                "devices": [
                    # Shape A: full priceList + stockNumber directly on device record
                    {
                        "supplierId": "C14663",
                        "name": "CC0603KRX7R9BB104",
                        "stockNumber": 125000,
                        "componentLibraryType": "base",
                        "priceList": [
                            {"startNumber": 1, "endNumber": 9, "productPrice": 0.02},
                            {"startNumber": 10, "endNumber": 99, "productPrice": 0.012},
                            {"startNumber": 100, "endNumber": -1, "productPrice": 0.008},
                        ],
                        "otherProperty": {
                            "Supplier Part": "C14663",
                            "Manufacturer Part": "CC0603KRX7R9BB104",
                            "JLCPCB Part Class": "Basic Part",
                        },
                    },
                    # Shape B: metadata only in device, price/stock returned via apiById
                    {
                        "supplierId": "C8598",
                        "otherProperty": {
                            "Supplier Part": "C8598",
                            "Manufacturer Part": "TPS54302DDCR",
                            "JLCPCB Part Class": "Extended Part",
                        },
                    },
                    # Shape C: zero stock + obsolete part
                    {
                        "supplierId": "C55555",
                        "stockNumber": 0,
                        "componentLibraryType": "expand",
                        "productStatus": "OBSOLETE",
                        "priceList": [{"ladder": 1, "cnyPrice": 3.5}],
                        "otherProperty": {"Manufacturer Part": "OLD-REG-123"},
                    },
                    # Shape D: live price returned WITHOUT stock -> must remain unverified_offline!
                    {
                        "supplierId": "C77777",
                        "componentLibraryType": "base",
                        "priceList": [{"ladder": 1, "cnyPrice": 0.09}],
                        "otherProperty": {"Manufacturer Part": "NO-STOCK-FIELD"},
                    },
                ],
                "apiById": {
                    "C8598": {
                        "code": 200,
                        "result": {
                            "productCode": "C8598",
                            "productModel": "TPS54302DDCR",
                            "stockNumber": 320,
                            "componentLibraryType": "expand",
                            "isStopSale": False,
                            "productPriceList": [
                                {"ladder": 1, "cnyPrice": 3.2},
                                {"ladder": 10, "cnyPrice": 2.75},
                                {"ladder": 30, "cnyPrice": 2.4},
                            ],
                        },
                    }
                },
            },
        }

    fake_cli = _FakeLcedaCli(alive_session={"sessionId": "sess-42", "status": "alive"}, invoke_handler=_fake_invoke)
    quotes = fetch_lcsc_quotes(
        ["C14663", "C8598", "C55555", "C77777", "C14663"],  # duplicate C14663 deduplicated
        order_qty=10,
        allow_live=True,
        cache_path=cache_file,
        cli_factory=lambda: fake_cli,
        now_epoch=1_700_000_000.0,
    )

    # Zero N+1 queries: single batched invoke for all 4 unique parts
    assert len(fake_cli.invoke_calls) == 1
    assert fake_cli.invoke_calls[0][0] == "sess-42"

    q_cap = quotes["C14663"]
    assert q_cap.pricing_source == "live_lceda_lcsc"
    assert q_cap.stock_status == "verified_live"
    assert q_cap.is_basic_part is True
    assert q_cap.stock_qty == 125000
    assert q_cap.stock_risk == "IN_STOCK"
    assert q_cap.unit_price_cny == pytest.approx(0.012)
    assert len(q_cap.tiered_price) == 3

    q_buck = quotes["C8598"]
    assert q_buck.pricing_source == "live_lceda_lcsc"
    assert q_buck.stock_status == "verified_live"
    assert q_buck.jlcpcb_part_class == "Extended Part"
    assert q_buck.is_basic_part is False
    assert q_buck.stock_qty == 320
    assert q_buck.stock_risk == "LOW_STOCK"
    assert q_buck.lifecycle == "ACTIVE"
    assert q_buck.unit_price_cny == pytest.approx(2.75)

    q_oos = quotes["C55555"]
    assert q_oos.stock_qty == 0
    assert q_oos.stock_risk == "OUT_OF_STOCK"
    assert q_oos.lifecycle == "OBSOLETE"
    assert q_oos.stock_status == "verified_live"

    q_nostock = quotes["C77777"]
    assert q_nostock.unit_price_cny == pytest.approx(0.09)
    assert q_nostock.stock_qty is None
    assert q_nostock.stock_risk == "UNVERIFIED"
    assert q_nostock.stock_status == "unverified_offline"


def test_ttl_cache_hit_disk_reload_and_expiry(tmp_path: Path) -> None:
    cache_file = tmp_path / "ttl_cache.json"
    t0 = 1_750_000_000.0

    def _invoke_v1(sid: str, js: str, timeout: int) -> dict[str, Any]:
        return {
            "ok": True,
            "value": {
                "ok": True,
                "devices": [
                    {
                        "supplierId": "C25804",
                        "stockNumber": 800,
                        "componentLibraryType": "base",
                        "priceList": [
                            {"ladder": 1, "cnyPrice": 0.01},
                            {"ladder": 100, "cnyPrice": 0.005},
                        ],
                        "otherProperty": {"Manufacturer Part": "0603WAF1002T5E"},
                    }
                ],
                "apiById": {},
            },
        }

    cli_v1 = _FakeLcedaCli(alive_session={"sessionId": "s1", "status": "alive"}, invoke_handler=_invoke_v1)
    q1 = fetch_lcsc_quote(
        "C25804",
        order_qty=5,
        allow_live=True,
        cache_path=cache_file,
        cache_ttl_seconds=3600.0,
        cli_factory=lambda: cli_v1,
        now_epoch=t0,
    )
    assert q1.pricing_source == "live_lceda_lcsc"
    assert q1.stock_status == "verified_live"
    assert q1.unit_price_cny == pytest.approx(0.01)
    assert q1.stock_risk == "IN_STOCK"
    assert cache_file.is_file()

    # Clear process-local memory map to force reload from disk JSON cache
    clear_lcsc_pricing_cache()
    cli_should_not_run = _FakeLcedaCli(alive_session={"sessionId": "s1", "status": "alive"}, invoke_handler=_invoke_v1)
    q2 = fetch_lcsc_quote(
        "C25804",
        order_qty=200,  # crosses tier 100+ AND raises low-stock floor to 200*5=1000 > 800!
        allow_live=True,
        cache_path=cache_file,
        cache_ttl_seconds=3600.0,
        cli_factory=lambda: cli_should_not_run,
        now_epoch=t0 + 1800.0,
    )
    assert len(cli_should_not_run.invoke_calls) == 0
    assert q2.pricing_source == "local_cache"
    assert q2.stock_status == "cached_live"
    assert q2.unit_price_cny == pytest.approx(0.005)
    assert q2.stock_risk == "LOW_STOCK"

    # After TTL expires (t0 + 3601s):
    # (a) with allow_live=False -> honest offline fallback
    q3_offline = fetch_lcsc_quote(
        "C25804",
        order_qty=5,
        allow_live=False,
        cache_path=cache_file,
        cache_ttl_seconds=3600.0,
        now_epoch=t0 + 3601.0,
    )
    assert q3_offline.pricing_source == "offline_reference_catalog"
    assert q3_offline.stock_status == "unverified_offline"
    assert q3_offline.stock_qty is None
    assert q3_offline.stock_risk == "UNVERIFIED"

    # (b) with allow_live=True -> re-queries EasyEDA session
    cli_v2 = _FakeLcedaCli(alive_session={"sessionId": "s2", "status": "alive"}, invoke_handler=_invoke_v1)
    q4_refetched = fetch_lcsc_quote(
        "C25804",
        order_qty=5,
        allow_live=True,
        cache_path=cache_file,
        cache_ttl_seconds=3600.0,
        cli_factory=lambda: cli_v2,
        now_epoch=t0 + 3605.0,
    )
    assert len(cli_v2.invoke_calls) == 1
    assert q4_refetched.pricing_source == "live_lceda_lcsc"
    assert q4_refetched.fetched_at_epoch == pytest.approx(t0 + 3605.0)

    # Corrupt cache file is safely handled without crashing
    cache_file.write_text("{corrupt json", encoding="utf-8")
    clear_lcsc_pricing_cache()
    q_corrupt = fetch_lcsc_quote("C25804", allow_live=False, cache_path=cache_file, now_epoch=t0 + 3610.0)
    assert q_corrupt.pricing_source == "offline_reference_catalog"
    assert q_corrupt.stock_qty is None


def test_tier2_public_http_strictly_gated_and_fallback(tmp_path: Path) -> None:
    cache_file = tmp_path / "net_cache.json"
    calls: list[str] = []

    def _fake_http(url: str, timeout_s: float) -> dict[str, Any]:
        calls.append(url)
        return {
            "code": 200,
            "result": {
                "productCode": "C15850",
                "productModel": "CL21A106KAYNNNE",
                "stockNumber": 54000,
                "componentLibraryType": "base",
                "productPriceList": [{"ladder": 1, "cnyPrice": 0.08}, {"ladder": 10, "cnyPrice": 0.06}],
            },
        }

    no_session_cli = _FakeLcedaCli(alive_session=None)

    # Disabled when allow_live=False or offline_only=True or allow_network=False
    q_off = fetch_lcsc_quote(
        "C15850",
        allow_live=False,
        allow_network=True,
        cache_path=cache_file,
        http_fetcher=_fake_http,
    )
    assert calls == []
    assert q_off.pricing_source == "offline_reference_catalog"

    q_strict_off = fetch_lcsc_quote(
        "C15850",
        allow_live=True,
        allow_network=True,
        offline_only=True,
        cache_path=cache_file,
        cli_factory=lambda: no_session_cli,
        http_fetcher=_fake_http,
    )
    assert calls == []
    assert q_strict_off.pricing_source == "offline_reference_catalog"

    # Enabled when allow_live=True, allow_network=True, no EasyEDA window running
    q_net = fetch_lcsc_quote(
        "C15850",
        order_qty=10,
        allow_live=True,
        allow_network=True,
        cache_path=cache_file,
        cli_factory=lambda: no_session_cli,
        http_fetcher=_fake_http,
        now_epoch=1_760_000_000.0,
    )
    assert len(calls) == 1
    assert "C15850" in calls[0]
    assert q_net.pricing_source == "live_lcsc_public_api"
    assert q_net.stock_status == "verified_live"
    assert q_net.stock_qty == 54000
    assert q_net.unit_price_cny == pytest.approx(0.06)

    # HTTP failure falls back honestly to Tier 3 without fabricating stock
    def _failing_http(url: str, timeout_s: float) -> dict[str, Any]:
        raise urllib.error.URLError("network down")

    q_fail = fetch_lcsc_quote(
        "C14663",
        allow_live=True,
        allow_network=True,
        cache_path=cache_file,
        cli_factory=lambda: no_session_cli,
        http_fetcher=_failing_http,
        now_epoch=1_760_000_010.0,
    )
    assert q_fail.pricing_source == "offline_reference_catalog"
    assert q_fail.stock_status == "unverified_offline"
    assert q_fail.stock_qty is None
    assert "公开接口请求失败" in q_fail.warning


def test_enrich_reshape_items_cost_delta_extended_fee_and_markdown(tmp_path: Path) -> None:
    cache_file = tmp_path / "eco_cache.json"

    def _fake_batch(sid: str, js: str, timeout: int) -> dict[str, Any]:
        return {
            "ok": True,
            "value": {
                "ok": True,
                "devices": [
                    {
                        "supplierId": "C96446",
                        "stockNumber": 48000,
                        "componentLibraryType": "base",
                        "priceList": [
                            {"ladder": 1, "cnyPrice": 0.08},
                            {"ladder": 10, "cnyPrice": 0.06},
                        ],
                        "otherProperty": {"Manufacturer Part": "CL10A106MA8NRNC"},
                    },
                    {
                        "supplierId": "C3038124",
                        "stockNumber": 12000,
                        "componentLibraryType": "expand",
                        "priceList": [
                            {"ladder": 1, "cnyPrice": 0.25},
                            {"ladder": 10, "cnyPrice": 0.20},
                        ],
                        "otherProperty": {"Manufacturer Part": "CM105X5R106M25AT"},
                    },
                    {
                        "supplierId": "C8598",
                        "stockNumber": 240,
                        "componentLibraryType": "expand",
                        "priceList": [
                            {"ladder": 1, "cnyPrice": 3.00},
                            {"ladder": 10, "cnyPrice": 2.50},
                        ],
                        "otherProperty": {"Manufacturer Part": "TPS54302DDCR"},
                    },
                    {
                        "supplierId": "C44444",
                        "stockNumber": 0,
                        "componentLibraryType": "base",
                        "productStatus": "OBSOLETE",
                        "priceList": [{"ladder": 1, "cnyPrice": 0.15}],
                        "otherProperty": {"Manufacturer Part": "EOL-CAP-0402"},
                    },
                ],
                "apiById": {},
            },
        }

    fake_cli = _FakeLcedaCli(alive_session={"sessionId": "eco-1", "status": "alive"}, invoke_handler=_fake_batch)

    items: list[dict[str, Any]] = [
        # Item 1 & 2: Two designators swapping the SAME old Extended part C3038124 -> Basic C96446
        # Should deduplicate the saved Extended loading fee to -20 CNY (not -40)!
        {
            "item_id": "RSH-001",
            "tier": "P2_OPTIMIZE",
            "domain": "cost_down",
            "designators": ["C1"],
            "execution_mode": "bom_3way_sync",
            "params": {
                "designator": "C1",
                "old_lcsc_id": "C3038124",
                "lcsc_id": "C96446",
                "jlcpcb_part_class": "Basic Part",
            },
        },
        {
            "item_id": "RSH-002",
            "tier": "P2_OPTIMIZE",
            "domain": "cost_down",
            "designators": ["C2"],
            "execution_mode": "bom_3way_sync",
            "params": {
                "designator": "C2",
                "old_lcsc_id": "C3038124",
                "lcsc_id": "C96446",
                "jlcpcb_part_class": "Basic Part",
            },
        },
        # Item 3: New Extended Buck IC added (low stock: 240 < 500) -> +20 CNY loading fee
        {
            "item_id": "RSH-003",
            "tier": "P1_RECOMMENDED",
            "domain": "power_upgrade",
            "designators": ["U2"],
            "execution_mode": "sch_primitive_patch",
            "params": {
                "op": "add_regulator",
                "lcsc_id": "C8598",
                "jlcpcb_part_class": "Extended Part",
            },
        },
        # Item 4: Top-level lcsc_id target that is OUT_OF_STOCK + OBSOLETE
        {
            "item_id": "RSH-004",
            "tier": "P0_CRITICAL",
            "domain": "bom_rlc",
            "designators": ["C9"],
            "execution_mode": "sch_primitive_patch",
            "lcsc_id": "C44444",
            "params": {},
        },
        # Item 5: Non-BOM geometry item (must be ignored cleanly)
        {
            "item_id": "RSH-005",
            "tier": "P1_RECOMMENDED",
            "domain": "rf_si_emc",
            "designators": [],
            "execution_mode": "pcb_geometry_fix",
            "params": {"op": "add_hs_return_vias"},
        },
    ]

    # board_qty=5: total C96446 demand = 2/board * 5 = 10 pcs -> tier 10+ (0.06 CNY)
    # C3038124 per item = 1/board * 5 = 5 pcs -> tier 1+ (0.25 CNY)
    # C8598 = 1/board * 5 = 5 pcs -> tier 1+ (3.00 CNY), stock=240 -> LOW_STOCK
    # C44444 = 1/board * 5 = 5 pcs -> 0.15 CNY, stock=0 & OBSOLETE -> needs_alternative_part=True
    summary = enrich_reshape_items_with_lcsc_pricing(
        items,
        board_qty=5,
        allow_live=True,
        cache_path=cache_file,
        cli_factory=lambda: fake_cli,
        now_epoch=1_770_000_000.0,
    )

    assert len(fake_cli.invoke_calls) == 1
    assert summary["enriched_item_count"] == 4
    assert summary["unique_lcsc_count"] == 4
    assert summary["stock_risk_counts"] == {
        "IN_STOCK": 2,
        "LOW_STOCK": 1,
        "OUT_OF_STOCK": 1,
        "UNVERIFIED": 0,
    }
    assert summary["pricing_source_summary"] == {"live_lceda_lcsc": 4}
    assert summary["needs_alternative_part_count"] == 1
    assert summary["flagged_designators"] == ["C9"]

    # New parts cost per board = 0.06 + 0.06 + 3.00 + 0.15 = 3.27 CNY
    assert summary["total_new_parts_cost_cny_per_board"] == pytest.approx(3.27)
    # BOM cost delta = (0.06 - 0.25)*2 + 3.00 + 0.15 = 2.77 CNY/board
    assert summary["estimated_bom_cost_delta_cny_per_board"] == pytest.approx(2.77)
    # Extended fee delta: 1 unique Extended saved (C3038124 -> -20) + 1 unique Extended added (C8598 -> +20) = 0.0
    assert summary["extended_parts_saved_count"] == 1
    assert summary["extended_parts_added_count"] == 1
    assert summary["extended_part_fee_delta_cny"] == pytest.approx(0.0)

    # Verify both top-level convenience fields & pricing dict injected on items
    assert items[0]["unit_price_cny"] == pytest.approx(0.06)
    assert items[0]["stock_qty"] == 48000
    assert items[0]["stock_risk"] == "IN_STOCK"
    assert items[0]["pricing_source"] == "live_lceda_lcsc"
    assert items[0]["stock_status"] == "verified_live"
    assert items[0]["needs_alternative_part"] is False
    assert items[0]["pricing"]["old_lcsc_id"] == "C3038124"

    assert items[2]["stock_risk"] == "LOW_STOCK"
    assert items[2]["needs_alternative_part"] is False
    assert "stock_warning" in items[2]

    assert items[3]["stock_risk"] == "OUT_OF_STOCK"
    assert items[3]["needs_alternative_part"] is True
    assert "find_alternative_part" in items[3]["stock_warning"]
    assert "pricing" not in items[4]

    md = format_eco_pricing_markdown(items, summary)
    assert "| 位号 | 目标料号 | 库类型 | 单价(CNY) | 阶梯价 | 库存与风险 | 数据来源 |" in md
    assert "`C96446` (CL10A106MA8NRNC)" in md
    assert "`C8598` (TPS54302DDCR)" in md
    assert "`C44444` (EOL-CAP-0402)" in md
    assert "缺货/停产警报" in md
    assert "⚠ 需替代" in md
    assert "嘉立创EDA实时" in md


def test_extended_fee_saving_and_unpriced_delta_honesty(tmp_path: Path) -> None:
    cache_file = tmp_path / "honest_delta_cache.json"
    items: list[dict[str, Any]] = [
        # Cost-down swap without known old_lcsc_id price -> delta MUST be None, fee delta MUST be -20.0
        {
            "item_id": "RSH-010",
            "tier": "P2_OPTIMIZE",
            "domain": "cost_down",
            "finding_codes": ["COST_DOWN_EXTENDED_PART"],
            "designators": ["R1"],
            "execution_mode": "bom_3way_sync",
            "params": {
                "designator": "R1",
                "old_lcsc_id": "C9991111",  # unpriced unknown extended part
                "old_jlcpcb_part_class": "Extended Part",
                "lcsc_id": "C25804",
                "jlcpcb_part_class": "Basic Part",
            },
        },
        # Second unique extended part saved -> another -20.0 => total -40.0 CNY
        {
            "item_id": "RSH-011",
            "tier": "P2_OPTIMIZE",
            "domain": "cost_down",
            "finding_codes": ["COST_DOWN_EXTENDED_PART"],
            "designators": ["R2"],
            "execution_mode": "bom_3way_sync",
            "params": {
                "designator": "R2",
                "old_lcsc_id": "C9992222",
                "old_jlcpcb_part_class": "Extended Part",
                "lcsc_id": "C23162",
                "jlcpcb_part_class": "Basic Part",
            },
        },
    ]

    summary = enrich_reshape_items_with_lcsc_pricing(
        items,
        board_qty=5,
        allow_live=False,
        cache_path=cache_file,
    )
    assert summary["estimated_bom_cost_delta_cny_per_board"] is None
    assert summary["extended_parts_saved_count"] == 2
    assert summary["extended_part_fee_delta_cny"] == pytest.approx(-2.0 * JLCPCB_EXTENDED_PART_FEE_CNY)
    assert summary["stock_risk_counts"]["UNVERIFIED"] == 2
    assert summary["stock_status_summary"] == {"unverified_offline": 2}

    md = format_eco_pricing_markdown(items, summary)
    assert "诚实声明" in md
    assert "unverified_offline" in md
    assert "离线参考目录" in md

    # Empty BOM plan renders graceful message
    empty_md = format_eco_pricing_markdown([], {"board_qty": 5})
    assert "无涉及立创商城 C 编号" in empty_md


def test_disk_cache_json_structure_never_leaks_offline_entries(tmp_path: Path) -> None:
    cache_file = tmp_path / "verify_schema.json"
    # Live call returns only 1 of 2 requested parts; second falls back to offline
    def _partial_invoke(sid: str, js: str, timeout: int) -> dict[str, Any]:
        return {
            "ok": True,
            "value": {
                "ok": True,
                "devices": [
                    {
                        "supplierId": "C14663",
                        "stockNumber": 99999,
                        "componentLibraryType": "base",
                        "priceList": [{"ladder": 1, "cnyPrice": 0.015}],
                    }
                ],
                "apiById": {},
            },
        }

    cli = _FakeLcedaCli(alive_session={"sessionId": "s9", "status": "alive"}, invoke_handler=_partial_invoke)
    res = fetch_lcsc_quotes(
        ["C14663", "C15850"],
        allow_live=True,
        cache_path=cache_file,
        cli_factory=lambda: cli,
        now_epoch=1_780_000_000.0,
    )
    assert res["C14663"].pricing_source == "live_lceda_lcsc"
    assert res["C15850"].pricing_source == "offline_reference_catalog"
    assert res["C15850"].stock_qty is None

    disk_data = json.loads(cache_file.read_text(encoding="utf-8"))
    assert "C14663" in disk_data["entries"]
    assert "C15850" not in disk_data["entries"]


def test_tier1_cli_errors_and_multibatch_chunking(tmp_path: Path) -> None:
    cache_file = tmp_path / "err_batch_cache.json"

    # (a) CLI instantiation failure / invoke timeout degrades honestly to Tier 3 without fabricating stock
    def _boom_factory() -> Any:
        raise FileNotFoundError("lceda-pro not installed")

    q_err = fetch_lcsc_quote("C14663", allow_live=True, cache_path=cache_file, cli_factory=_boom_factory)
    assert q_err.pricing_source == "offline_reference_catalog"
    assert q_err.stock_status == "unverified_offline"
    assert q_err.stock_qty is None
    assert "FileNotFoundError" in q_err.warning

    def _timeout_invoke(sid: str, js: str, timeout: int) -> dict[str, Any]:
        raise TimeoutError("batch timed out")

    cli_to = _FakeLcedaCli(alive_session={"sessionId": "s-to", "status": "alive"}, invoke_handler=_timeout_invoke)
    q_to = fetch_lcsc_quote("C14663", allow_live=True, cache_path=cache_file, cli_factory=lambda: cli_to)
    assert q_to.pricing_source == "offline_reference_catalog"
    assert q_to.stock_qty is None
    assert "TimeoutError" in q_to.warning

    # (b) 25 unique IDs chunk cleanly into 2 batched invokes (20 + 5), not 25 N+1 queries
    ids_25 = [f"C{10000 + i}" for i in range(25)]

    def _batch_handler(sid: str, js: str, timeout: int) -> dict[str, Any]:
        devs = [
            {"supplierId": cid, "stockNumber": 2000, "componentLibraryType": "base", "priceList": [{"ladder": 1, "cnyPrice": 0.05}]}
            for cid in ids_25
            if cid in js
        ]
        return {"ok": True, "value": {"ok": True, "devices": devs, "apiById": {}}}

    cli_multi = _FakeLcedaCli(alive_session={"sessionId": "s-mb", "status": "alive"}, invoke_handler=_batch_handler)
    res = fetch_lcsc_quotes(ids_25, allow_live=True, cache_path=tmp_path / "mb_cache.json", cli_factory=lambda: cli_multi, now_epoch=1_790_000_000.0)
    assert len(cli_multi.invoke_calls) == 2
    assert len(res) == 25
    assert all(q.pricing_source == "live_lceda_lcsc" and q.stock_risk == "IN_STOCK" for q in res.values())

