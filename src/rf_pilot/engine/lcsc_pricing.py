"""Real-Time LCSC Stock & Tiered Pricing Backfill with Honest Offline Fallback.

Multi-tier quote fetching pipeline for EasyEDA / JLCPCB BOM & ECO workflows:
1. Local short-TTL in-memory + disk JSON cache (default TTL = 3600s under `~/.rfpilot/`).
2. Tier 1 — Live EasyEDA session (`eda.lib_Device.getByLcscIds` + `eda.sys_ClientUrl.request`
   in batched JS invocations, zero N+1 queries, tight timeout).
3. Tier 2 — Optional direct LCSC public JSON HTTP fallback (strictly disabled unless
   `allow_live=True` and `allow_network=True` and `offline_only=False`).
4. Tier 3 — Honest offline reference fallback backed by `rf_pilot.data.verified_parts`:
   returns verified MPN, Basic/Extended class, and optional reference CNY guidance,
   while strictly setting `pricing_source="offline_reference_catalog"`,
   `stock_status="unverified_offline"`, `stock_qty=None`, and `stock_risk="UNVERIFIED"`.
   Static catalog stock numbers are NEVER fabricated as live inventory.
"""

from __future__ import annotations

import json
import logging
import math
import re
import subprocess
import time
import urllib.error
import urllib.parse
import urllib.request
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable

from ..data.verified_parts import lookup_verified_part

logger = logging.getLogger(__name__)

DEFAULT_CACHE_TTL_SECONDS: float = 3600.0
DEFAULT_LOW_STOCK_THRESHOLD: int = 500
DEFAULT_USD_TO_CNY_RATE: float = 7.25
JLCPCB_EXTENDED_PART_FEE_CNY: float = 20.0
DEFAULT_BATCH_SIZE: int = 20
DEFAULT_TIMEOUT_SECONDS: float = 8.0
LCSC_PUBLIC_DETAIL_URL: str = "https://wmsc.lcsc.com/ftps/wm/product/detail?productCode="

_LCSC_ID_RE = re.compile(r"^C[1-9]\d{1,9}$")
_PRICE_NUM_RE = re.compile(r"(\d+(?:\.\d+)?)")
_TIER_PAIR_RE = re.compile(r"(\d+)\s*\+?\s*[:=]\s*([¥￥$]?\s*\d+(?:\.\d+)?)")
_OBSOLETE_RE = re.compile(r"\b(?:OBSOLETE|EOL|DISCONTINUED|END[\s_-]+OF[\s_-]+LIFE)\b|停产|下架|退市", re.IGNORECASE)
_NRND_RE = re.compile(r"\b(?:NRND|NOT[\s_-]+RECOMMENDED|LAST[\s_-]+TIME[\s_-]+BUY|LTB)\b|不推荐新设计", re.IGNORECASE)
_ACTIVE_RE = re.compile(r"\b(?:ACTIVE|PRODUCTION|IN[\s_-]+PRODUCTION|ON[\s_-]*SALE|NORMAL)\b|在售|正常|量产", re.IGNORECASE)

# Process-local cache partitioned by resolved disk cache path so tests stay isolated.
_MEMORY_CACHE: dict[str, dict[str, dict[str, Any]]] = {}
_STOCK_KEYS = ("stockNumber", "stock_qty", "stockQty", "stock", "stockCount", "inventory", "totalStock", "Stock")
_TIER_KEYS = ("productPriceList", "priceList", "tiered_price", "tieredPrice", "prices", "ladderPrices")
_SCALAR_PRICE_KEYS = (
    ("unit_price_cny", "CNY"), ("cnyPrice", "CNY"), ("cny_price", "CNY"), ("priceCny", "CNY"),
    ("productPrice", "CNY"), ("price", "CNY"), ("Price", "CNY"), ("usdPrice", "USD"), ("price_usd", "USD"),
)
_SOURCE_LABELS = {
    "live_lceda_lcsc": "嘉立创EDA实时 (`live_lceda_lcsc`)",
    "live_lcsc_public_api": "立创公开API (`live_lcsc_public_api`)",
    "local_cache": "本地缓存 (`local_cache`)",
    "offline_reference_catalog": "离线参考目录 (`offline_reference_catalog`)",
}


def default_cache_path() -> Path:
    """Return the default user-level cache file path (never inside repo or cases/)."""
    return Path.home() / ".rfpilot" / "lcsc_pricing_cache.json"


@dataclass
class LcscPartQuote:
    """Normalized pricing, stock risk, and lifecycle quote for a single LCSC part."""

    lcsc_id: str
    mpn: str = ""
    jlcpcb_part_class: str = ""  # "Basic Part" | "Extended Part" | ""
    is_basic_part: bool = False
    unit_price_cny: float | None = None
    tiered_price: list[dict[str, Any]] = field(default_factory=list)
    stock_qty: int | None = None
    stock_risk: str = "UNVERIFIED"  # "IN_STOCK" | "LOW_STOCK" | "OUT_OF_STOCK" | "UNVERIFIED"
    lifecycle: str = "UNKNOWN"  # "ACTIVE" | "NRND" | "OBSOLETE" | "UNKNOWN"
    pricing_source: str = "offline_reference_catalog"
    stock_status: str = "unverified_offline"  # "verified_live" | "cached_live" | "unverified_offline"
    fetched_at_epoch: float | None = None
    warning: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> LcscPartQuote:
        tiered_raw = data.get("tiered_price")
        tiered = [dict(t) for t in tiered_raw if isinstance(t, dict)] if isinstance(tiered_raw, list) else []
        p_raw, f_raw = data.get("unit_price_cny"), data.get("fetched_at_epoch")
        hint = data.get("is_basic_part") if isinstance(data.get("is_basic_part"), bool) else None
        p_cls, is_basic = normalize_part_class(data.get("jlcpcb_part_class", ""), is_basic_hint=hint)
        return cls(
            lcsc_id=normalize_lcsc_id(data.get("lcsc_id", "")) or str(data.get("lcsc_id", "")).strip().upper(),
            mpn=str(data.get("mpn") or "").strip(), jlcpcb_part_class=p_cls, is_basic_part=is_basic,
            unit_price_cny=round(float(p_raw), 6) if _is_finite_num(p_raw) else None,
            tiered_price=tiered, stock_qty=_parse_stock_int(data.get("stock_qty")),
            stock_risk=str(data.get("stock_risk") or "UNVERIFIED"), lifecycle=str(data.get("lifecycle") or "UNKNOWN"),
            pricing_source=str(data.get("pricing_source") or "offline_reference_catalog"),
            stock_status=str(data.get("stock_status") or "unverified_offline"),
            fetched_at_epoch=float(f_raw) if _is_finite_num(f_raw) else None, warning=str(data.get("warning") or ""),
        )


def _is_finite_num(val: Any) -> bool:
    return isinstance(val, (int, float)) and not isinstance(val, bool) and math.isfinite(float(val))


def _first_non_none(mapping: dict[str, Any], keys: tuple[str, ...]) -> Any:
    return next((mapping[k] for k in keys if mapping.get(k) is not None), None)


def _norm_currency(raw: Any, default: str = "CNY") -> str:
    curr = str(raw or default).strip().upper()
    return "USD" if curr == "$" else ("CNY" if curr in ("¥", "￥", "RMB", "") else curr)


def normalize_lcsc_id(raw: Any) -> str:
    """Normalize a candidate LCSC C-number (`C14663`), returning `""` if invalid."""
    text = str(raw or "").strip().upper()
    return text if _LCSC_ID_RE.fullmatch(text) else ""


def normalize_part_class(raw: Any, *, is_basic_hint: bool | None = None) -> tuple[str, bool]:
    """Normalize JLCPCB library classification to `("Basic Part"|"Extended Part"|"", bool)`."""
    text = str(raw or "").strip()
    low = text.lower()
    if low in ("base", "basic", "basic part", "basic_part") or "basic" in low or "基础" in text:
        return "Basic Part", True
    if any(tok in low for tok in ("expand", "extended", "preferred")) or "扩展" in text or "优选" in text:
        return "Extended Part", False
    if is_basic_hint is not None:
        return ("Basic Part", True) if is_basic_hint else ("Extended Part", False)
    return "", False


def _parse_stock_int(raw: Any) -> int | None:
    """Parse an integer stock count without confusing booleans or empty strings with zero."""
    if raw is None or isinstance(raw, bool):
        return None
    if isinstance(raw, int):
        return raw
    if isinstance(raw, float):
        return int(raw) if math.isfinite(raw) else None
    text = str(raw).strip().replace(",", "").replace(" ", "")
    if re.fullmatch(r"-?\d+", text):
        return int(text)
    return int(float(text)) if re.fullmatch(r"-?\d+\.\d+", text) else None


def _parse_price_with_currency(
    raw: Any, *, default_currency: str = "CNY", usd_to_cny_rate: float = DEFAULT_USD_TO_CNY_RATE
) -> float | None:
    """Parse a positive numeric price and convert USD values to CNY when indicated."""
    if raw is None or isinstance(raw, bool):
        return None
    currency = _norm_currency(default_currency)
    if isinstance(raw, (int, float)):
        val = float(raw)
    else:
        text = str(raw).strip().replace(",", "")
        if not text:
            return None
        if "$" in text or "USD" in text.upper():
            currency = "USD"
        elif any(sym in text.upper() for sym in ("¥", "￥", "CNY", "RMB")):
            currency = "CNY"
        m = _PRICE_NUM_RE.search(text)
        val = float(m.group(1)) if m else -1.0
    if not math.isfinite(val) or val <= 0.0:
        return None
    return round(val * usd_to_cny_rate if currency == "USD" else val, 6)


def normalize_tiered_price(
    raw_tiers: Any, *, currency: str = "CNY", usd_to_cny_rate: float = DEFAULT_USD_TO_CNY_RATE
) -> list[dict[str, Any]]:
    """Normalize LCSC / EasyEDA tiered price lists into sorted canonical tier dicts."""
    parsed: list[tuple[int, int | None, float]] = []
    if isinstance(raw_tiers, str):
        for m in _TIER_PAIR_RE.finditer(raw_tiers):
            min_q, p_cny = int(m.group(1)), _parse_price_with_currency(m.group(2), default_currency=currency, usd_to_cny_rate=usd_to_cny_rate)
            if min_q >= 1 and p_cny is not None:
                parsed.append((min_q, None, p_cny))
    elif isinstance(raw_tiers, list):
        for entry in raw_tiers:
            if not isinstance(entry, dict):
                continue
            min_q = _parse_stock_int(_first_non_none(entry, ("min_qty", "minQty", "startNumber", "ladder", "qty", "min")))
            if min_q is None or min_q < 1:
                continue
            max_q = _parse_stock_int(_first_non_none(entry, ("max_qty", "maxQty", "endNumber", "max")))
            max_q = None if (max_q is not None and (max_q <= 0 or max_q < min_q)) else max_q
            e_curr = _norm_currency(_first_non_none(entry, ("currency", "currencyType", "currencySymbol")), currency)
            p_cny = next(
                (p for keys, ch in (
                    (("unit_price_cny", "cnyPrice", "cny_price", "rmbPrice", "priceCny"), "CNY"),
                    (("currencyPrice", "productPrice", "price", "unitPrice"), e_curr),
                    (("usdPrice", "usd_price", "price_usd"), "USD"),
                ) if (rp := _first_non_none(entry, keys)) is not None and (p := _parse_price_with_currency(rp, default_currency=ch, usd_to_cny_rate=usd_to_cny_rate)) is not None),
                None,
            )
            if p_cny is not None:
                parsed.append((min_q, max_q, p_cny))
    if not parsed:
        return []
    deduped: list[list[Any]] = []
    for min_q, max_q, p_cny in sorted(parsed, key=lambda t: t[0]):
        if deduped and deduped[-1][0] == min_q:
            deduped[-1] = [min_q, max_q, p_cny]
        else:
            deduped.append([min_q, max_q, p_cny])
    for idx in range(len(deduped) - 1):
        if deduped[idx][1] is None and deduped[idx + 1][0] > deduped[idx][0]:
            deduped[idx][1] = deduped[idx + 1][0] - 1
    return [{"min_qty": int(mn), "max_qty": int(mx) if mx is not None else None, "unit_price_cny": round(float(pr), 6)} for mn, mx, pr in deduped]


def resolve_tiered_unit_price(
    tiered_price: list[dict[str, Any]], order_qty: int = 1, fallback_price_cny: float | None = None
) -> float | None:
    """Resolve unit price (CNY) for `order_qty` across normalized price tiers."""
    tiers = sorted(
        (t for t in tiered_price if isinstance(t, dict) and t.get("min_qty") is not None and t.get("unit_price_cny") is not None),
        key=lambda t: int(t["min_qty"]),
    )
    if not tiers:
        return round(float(fallback_price_cny), 6) if fallback_price_cny is not None else None
    qty = int(order_qty) if order_qty is not None else 0
    if qty <= 0 or qty < int(tiers[0]["min_qty"]):
        return round(float(tiers[0]["unit_price_cny"]), 6)
    for tier in tiers:
        mn, mx = int(tier["min_qty"]), tier.get("max_qty")
        if qty >= mn and (mx is None or qty <= int(mx)):
            return round(float(tier["unit_price_cny"]), 6)
    chosen = max((t for t in tiers if int(t["min_qty"]) <= qty), key=lambda t: int(t["min_qty"]), default=tiers[0])
    return round(float(chosen["unit_price_cny"]), 6)


def classify_stock_risk(
    stock_qty: int | None, *, order_qty: int = 5, low_stock_threshold: int = DEFAULT_LOW_STOCK_THRESHOLD
) -> str:
    """Classify inventory risk as `UNVERIFIED`, `OUT_OF_STOCK`, `LOW_STOCK`, or `IN_STOCK`."""
    if stock_qty is None:
        return "UNVERIFIED"
    if stock_qty <= 0:
        return "OUT_OF_STOCK"
    return "LOW_STOCK" if stock_qty < max(int(low_stock_threshold), max(1, int(order_qty)) * 5) else "IN_STOCK"


def normalize_lifecycle(raw: Any, *, description: str = "", extra: dict[str, Any] | None = None) -> str:
    """Normalize part lifecycle status to `ACTIVE`, `NRND`, `OBSOLETE`, or `UNKNOWN`."""
    ex = extra if isinstance(extra, dict) else {}
    if ex.get("isStopSale") is True or ex.get("isOffShelf") is True or ex.get("discontinued") is True:
        return "OBSOLETE"
    joined = " ".join(
        str(x) for x in (raw, ex.get("lifecycle"), ex.get("productStatus"), ex.get("partStatus"), ex.get("status"), description) if str(x or "").strip()
    )
    if _OBSOLETE_RE.search(joined):
        return "OBSOLETE"
    if _NRND_RE.search(joined):
        return "NRND"
    if _ACTIVE_RE.search(joined) or ex.get("isOnSale") is True or ex.get("isStopSale") is False:
        return "ACTIVE"
    return "UNKNOWN"


# ---------------------------------------------------------------------------
# Short-TTL Local Disk + In-Memory Cache
# ---------------------------------------------------------------------------
def clear_lcsc_pricing_cache(cache_path: str | Path | None = None) -> None:
    """Clear in-memory (and optional disk) LCSC pricing cache entries."""
    if cache_path is None:
        _MEMORY_CACHE.clear()
        return
    p = Path(cache_path)
    _MEMORY_CACHE.pop(str(p.resolve()), None)
    if p.is_file():
        try:
            p.unlink()
        except OSError as exc:
            logger.debug("Could not unlink cache file %s: %s", p, exc)


def _load_disk_cache(path: Path) -> dict[str, dict[str, Any]]:
    ckey = str(path.resolve())
    if ckey in _MEMORY_CACHE:
        return _MEMORY_CACHE[ckey]
    loaded: dict[str, dict[str, Any]] = {}
    if path.is_file():
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            entries = raw.get("entries") if isinstance(raw, dict) and isinstance(raw.get("entries"), dict) else raw
            if isinstance(entries, dict):
                loaded = {nc: dict(v) for k, v in entries.items() if (nc := normalize_lcsc_id(k)) and isinstance(v, dict)}
        except (OSError, json.JSONDecodeError, ValueError, TypeError) as exc:
            logger.debug("Ignoring unreadable LCSC pricing cache at %s (%s)", path, exc)
    _MEMORY_CACHE[ckey] = loaded
    return loaded


def _save_disk_cache(path: Path, entries: dict[str, dict[str, Any]]) -> None:
    _MEMORY_CACHE[str(path.resolve())] = dict(entries)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = path.with_suffix(path.suffix + ".tmp")
        tmp_path.write_text(json.dumps({"schema_version": 1, "entries": entries}, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp_path.replace(path)
    except OSError as exc:
        logger.warning("Failed to persist LCSC pricing cache to %s: %s", path, exc)


def _is_cacheable_live_quote(quote: LcscPartQuote) -> bool:
    return (
        quote.pricing_source in ("live_lceda_lcsc", "live_lcsc_public_api")
        and quote.fetched_at_epoch is not None
        and (quote.stock_status == "verified_live" or quote.unit_price_cny is not None or bool(quote.tiered_price))
    )


# ---------------------------------------------------------------------------
# Tier 1 (Live EasyEDA Session) & Tier 2 (Optional Public HTTP)
# ---------------------------------------------------------------------------
def _build_live_lcsc_pricing_js(lcsc_ids: list[str], *, timeout_ms: int = 8000) -> str:
    """Build a batched EasyEDA JS script querying `lib_Device.getByLcscIds` + `sys_ClientUrl.request`."""
    return (
        f"const lcscIds = {json.dumps(lcsc_ids, ensure_ascii=False)}, timeoutMs = {int(max(1000, timeout_ms))}, urlPrefix = {json.dumps(LCSC_PUBLIC_DETAIL_URL, ensure_ascii=False)};\n"
        "const withTimeout = (p, ms, fb) => Promise.race([Promise.resolve(p).catch(() => fb), new Promise((r) => setTimeout(() => r(fb), ms))]);\n"
        "let devices = [];\n"
        "try { if (typeof eda !== 'undefined' && eda.lib_Device && eda.lib_Device.getByLcscIds) { const raw = await withTimeout(eda.lib_Device.getByLcscIds(lcscIds), timeoutMs, []); if (Array.isArray(raw)) devices = raw; } } catch (_e) { devices = []; }\n"
        "const byId = {};\n"
        "for (const d of devices) { if (!d || typeof d !== 'object') continue; const op = (d.otherProperty && typeof d.otherProperty === 'object') ? d.otherProperty : {}; const cid = String(d.supplierId || op['Supplier Part'] || d.lcscId || '').trim().toUpperCase(); if (cid) byId[cid] = d; }\n"
        "const hasLive = (d) => { if (!d || typeof d !== 'object') return false; const op = (d.otherProperty && typeof d.otherProperty === 'object') ? d.otherProperty : {}; return ((d.stockNumber != null || d.stock != null || (op['Stock'] !== undefined && op['Stock'] !== '')) && ((Array.isArray(d.priceList) && d.priceList.length > 0) || (Array.isArray(d.productPriceList) && d.productPriceList.length > 0) || (op['Price'] !== undefined && op['Price'] !== ''))); };\n"
        "const apiById = {};\n"
        "if (typeof eda !== 'undefined' && eda.sys_ClientUrl && eda.sys_ClientUrl.request) {\n"
        "  await Promise.all(lcscIds.filter((c) => !hasLive(byId[c])).map(async (cid) => {\n"
        "    try { const resp = await withTimeout(eda.sys_ClientUrl.request(urlPrefix + encodeURIComponent(cid), 'GET'), timeoutMs, null); if (resp && Number(resp.status || 0) === 200 && resp.text) { const txt = await withTimeout(resp.text(), timeoutMs, ''); if (txt) apiById[cid] = JSON.parse(txt); } } catch (_e) {}\n"
        "  }));\n"
        "}\n"
        "return { ok: true, devices, apiById };\n"
    )


def _unwrap_payload(raw: Any) -> dict[str, Any]:
    if not isinstance(raw, dict):
        return {}
    return next((raw[k] for k in ("result", "data", "product", "detail") if isinstance(raw.get(k), dict)), raw)


def _parse_live_part_record(
    lcsc_id: str,
    *,
    device_meta: dict[str, Any] | None = None,
    api_payload: dict[str, Any] | None = None,
    source: str,
    order_qty: int,
    low_stock_threshold: int,
    usd_to_cny_rate: float,
    now_epoch: float,
) -> LcscPartQuote | None:
    """Parse EasyEDA device metadata and/or LCSC JSON payload into a live `LcscPartQuote`."""
    dev = _unwrap_payload(device_meta) if isinstance(device_meta, dict) else {}
    api = _unwrap_payload(api_payload) if isinstance(api_payload, dict) else {}
    if not dev and not api:
        return None
    op = dev.get("otherProperty") if isinstance(dev.get("otherProperty"), dict) else {}
    sources = (api, dev, op)

    mpn = str(_first_non_none(api, ("productModel", "mpn", "manufacturerPart")) or op.get("Manufacturer Part") or _first_non_none(dev, ("mpn", "manufacturerId", "name")) or "").strip()
    cls_raw = (
        _first_non_none(api, ("componentLibraryType", "jlcpcbPartClass", "jlcpcb_part_class", "partClass"))
        or op.get("JLCPCB Part Class")
        or _first_non_none(dev, ("componentLibraryType", "jlcpcbPartClass", "jlcpcb_part_class"))
        or ""
    )
    is_basic_hint = next((d[k] for d in (api, dev) for k in ("isBasicPart", "is_basic_part") if isinstance(d.get(k), bool)), None)
    part_class, is_basic = normalize_part_class(cls_raw, is_basic_hint=is_basic_hint)

    stock_qty = next((ps for d in sources for k in _STOCK_KEYS if k in d and (ps := _parse_stock_int(d.get(k))) is not None), None)
    if stock_qty is None:
        sz_s = _parse_stock_int(api.get("szStockNumber") if "szStockNumber" in api else dev.get("szStockNumber"))
        js_s = _parse_stock_int(api.get("jsStockNumber") if "jsStockNumber" in api else dev.get("jsStockNumber"))
        if sz_s is not None or js_s is not None:
            stock_qty = (sz_s or 0) + (js_s or 0)

    tiered = next(
        (
            t for d in sources
            for tk in _TIER_KEYS
            if d.get(tk) and (t := normalize_tiered_price(d.get(tk), currency=_norm_currency(_first_non_none(d, ("currency", "currencyType", "currencySymbol")), "CNY"), usd_to_cny_rate=usd_to_cny_rate))
        ),
        [],
    )
    if not tiered and isinstance(op.get("Price"), str) and ":" in str(op.get("Price")):
        tiered = normalize_tiered_price(op.get("Price"), currency="CNY", usd_to_cny_rate=usd_to_cny_rate)

    scalar_price = None if tiered else next(
        (p for d in sources for pk, pc in _SCALAR_PRICE_KEYS if d.get(pk) is not None and (p := _parse_price_with_currency(d.get(pk), default_currency=pc, usd_to_cny_rate=usd_to_cny_rate)) is not None),
        None,
    )
    unit_price = resolve_tiered_unit_price(tiered, order_qty=order_qty, fallback_price_cny=scalar_price)
    if stock_qty is None and unit_price is None and not tiered:
        return None

    desc = str(api.get("productIntroEn") or api.get("description") or op.get("Description") or dev.get("description") or "")
    lifecycle = normalize_lifecycle(
        api.get("lifecycle") or api.get("productStatus") or op.get("Lifecycle") or op.get("Part Status") or dev.get("lifecycle"),
        description=desc, extra={**op, **dev, **api},
    )
    stock_risk = classify_stock_risk(stock_qty, order_qty=order_qty, low_stock_threshold=low_stock_threshold)
    if not part_class or not mpn:
        vpart = lookup_verified_part(lcsc_id)
        if vpart:
            mpn = mpn or str(vpart.get("mpn") or "").strip()
            if not part_class:
                vhint = vpart.get("is_basic_part") if isinstance(vpart.get("is_basic_part"), bool) else None
                part_class, is_basic = normalize_part_class(vpart.get("jlcpcb_part_class") or vpart.get("part_class") or "", is_basic_hint=vhint)

    warn_parts = [w for w in (
        "实时库存为 0 (OUT_OF_STOCK)，请立即更换替代料号" if stock_risk == "OUT_OF_STOCK" else (f"实时库存偏低 ({stock_qty} pcs < 安全阈值)" if stock_risk == "LOW_STOCK" else ""),
        "器件生命周期为停产/下架 (OBSOLETE)，禁止新设计选用" if lifecycle == "OBSOLETE" else ("器件状态为不推荐新设计 (NRND)" if lifecycle == "NRND" else ""),
    ) if w]
    return LcscPartQuote(
        lcsc_id=lcsc_id, mpn=mpn, jlcpcb_part_class=part_class, is_basic_part=is_basic,
        unit_price_cny=unit_price, tiered_price=tiered, stock_qty=stock_qty, stock_risk=stock_risk,
        lifecycle=lifecycle, pricing_source=source, stock_status="verified_live" if stock_qty is not None else "unverified_offline",
        fetched_at_epoch=now_epoch, warning="；".join(warn_parts),
    )


def _fetch_tier1_via_lceda(
    lcsc_ids: list[str], *, order_qty: int, low_stock_threshold: int, usd_to_cny_rate: float,
    timeout_s: float, now_epoch: float, cli_factory: Any = None, session_id: str | None = None,
) -> tuple[dict[str, LcscPartQuote], str]:
    """Tier 1: Batch-query active EasyEDA session via `LcedaCli.invoke`."""
    try:
        if cli_factory is not None:
            cli = cli_factory() if callable(cli_factory) else cli_factory
        else:
            from ..eda import lceda_cli as _lceda_facade

            cli = _lceda_facade.LcedaCli()
        chosen = cli._pick_alive_session(session_id)
    except (FileNotFoundError, OSError, RuntimeError, ValueError, TypeError, subprocess.SubprocessError) as exc:
        msg = f"EasyEDA CLI 会话不可用 ({type(exc).__name__}: {exc})"
        logger.debug("%s", msg)
        return {}, msg

    if not chosen or not chosen.get("sessionId"):
        return {}, "未检测到正在运行的嘉立创EDA客户端会话"
    sid = str(chosen["sessionId"])
    quotes: dict[str, LcscPartQuote] = {}
    errors: list[str] = []

    for start in range(0, len(lcsc_ids), DEFAULT_BATCH_SIZE):
        batch = lcsc_ids[start : start + DEFAULT_BATCH_SIZE]
        js = _build_live_lcsc_pricing_js(batch, timeout_ms=int(timeout_s * 1000))
        try:
            inv = cli.invoke(sid, js, timeout=max(10, int(math.ceil(timeout_s)) + 4))
        except (FileNotFoundError, OSError, RuntimeError, ValueError, TypeError, subprocess.SubprocessError, TimeoutError) as exc:
            errors.append(f"EasyEDA 批量查价失败 ({type(exc).__name__}: {exc})")
            logger.debug("Tier 1 batch invoke failed: %s", exc)
            continue

        val = inv.get("value") if isinstance(inv, dict) and isinstance(inv.get("value"), dict) else (inv if isinstance(inv, dict) else {})
        raw_devs, raw_api = val.get("devices") or val.get("items") or [], val.get("apiById") or val.get("api_by_id") or val.get("quotes") or {}
        dev_by_id: dict[str, dict[str, Any]] = {}
        if isinstance(raw_devs, list):
            for dev in raw_devs:
                if not isinstance(dev, dict):
                    continue
                op = dev.get("otherProperty") if isinstance(dev.get("otherProperty"), dict) else {}
                cid = normalize_lcsc_id(_first_non_none(dev, ("supplierId", "lcsc_id", "lcscId", "productCode")) or op.get("Supplier Part"))
                if cid:
                    dev_by_id[cid] = dev
        elif isinstance(raw_devs, dict):
            dev_by_id = {nc: v for k, v in raw_devs.items() if (nc := normalize_lcsc_id(k)) and isinstance(v, dict)}
        api_by_id = {nc: v for k, v in raw_api.items() if (nc := normalize_lcsc_id(k)) and isinstance(v, dict)} if isinstance(raw_api, dict) else {}

        for cid in batch:
            q = _parse_live_part_record(
                cid, device_meta=dev_by_id.get(cid), api_payload=api_by_id.get(cid), source="live_lceda_lcsc",
                order_qty=order_qty, low_stock_threshold=low_stock_threshold, usd_to_cny_rate=usd_to_cny_rate, now_epoch=now_epoch,
            )
            if q is not None:
                quotes[cid] = q
    return quotes, "；".join(errors)


def _default_http_json_fetcher(url: str, timeout_s: float) -> dict[str, Any]:
    req = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0 (compatible; RF-Pilot-EasyEDA/1.0)", "Accept": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        parsed = json.loads(resp.read().decode("utf-8", errors="replace"))
    return parsed if isinstance(parsed, dict) else {}


def _fetch_tier2_via_public_http(
    lcsc_ids: list[str], *, order_qty: int, low_stock_threshold: int, usd_to_cny_rate: float,
    timeout_s: float, now_epoch: float, http_fetcher: Callable[[str, float], dict[str, Any]] | None = None,
) -> tuple[dict[str, LcscPartQuote], str]:
    """Tier 2: Optional direct public HTTP fallback (only when `allow_live=True` & `allow_network=True`)."""
    fetcher = http_fetcher or _default_http_json_fetcher
    quotes: dict[str, LcscPartQuote] = {}
    errors: list[str] = []
    for cid in lcsc_ids:
        try:
            payload = fetcher(LCSC_PUBLIC_DETAIL_URL + urllib.parse.quote(cid), timeout_s)
        except (urllib.error.URLError, TimeoutError, OSError, json.JSONDecodeError, ValueError, TypeError) as exc:
            errors.append(f"{cid}: 公开接口请求失败 ({type(exc).__name__})")
            logger.debug("Tier 2 public HTTP failed for %s: %s", cid, exc)
            continue
        q = _parse_live_part_record(
            cid, api_payload=payload, source="live_lcsc_public_api", order_qty=order_qty,
            low_stock_threshold=low_stock_threshold, usd_to_cny_rate=usd_to_cny_rate, now_epoch=now_epoch,
        )
        if q is not None:
            quotes[cid] = q
    return quotes, "；".join(errors[:3])


def _build_tier3_offline_quote(lcsc_id: str, *, usd_to_cny_rate: float = DEFAULT_USD_TO_CNY_RATE, live_note: str = "") -> LcscPartQuote:
    """Tier 3: Honest offline reference fallback — NEVER fabricates live stock counts."""
    verified = lookup_verified_part(lcsc_id)
    mpn, part_class, is_basic, ref_price = "", "", False, None
    if verified:
        mpn = str(verified.get("mpn") or "").strip()
        vhint = verified.get("is_basic_part") if isinstance(verified.get("is_basic_part"), bool) else None
        part_class, is_basic = normalize_part_class(verified.get("jlcpcb_part_class") or verified.get("part_class") or "", is_basic_hint=vhint)
        if verified.get("reference_price_cny") is not None:
            ref_price = _parse_price_with_currency(verified.get("reference_price_cny"), default_currency="CNY")
        elif verified.get("price_usd") is not None:
            ref_price = _parse_price_with_currency(verified.get("price_usd"), default_currency="USD", usd_to_cny_rate=usd_to_cny_rate)
        elif verified.get("source") == "power_topology_res_0603":
            ref_price = round(0.0009 * usd_to_cny_rate, 6)

    if verified and ref_price is not None:
        disclosure = "离线参考目录估价（非实时阶梯价），实时库存未核验"
    elif verified:
        disclosure = "离线参考目录仅含基础型号/库类型，单价与实时库存未核验"
    else:
        disclosure = "未联网且离线参考目录未收录该料号，单价与实时库存未核验"
    if live_note:
        disclosure = f"{disclosure}（{live_note}）"
    return LcscPartQuote(
        lcsc_id=lcsc_id, mpn=mpn, jlcpcb_part_class=part_class, is_basic_part=is_basic,
        unit_price_cny=round(ref_price, 4) if ref_price is not None else None, tiered_price=[],
        stock_qty=None, stock_risk="UNVERIFIED", lifecycle="UNKNOWN",
        pricing_source="offline_reference_catalog", stock_status="unverified_offline",
        fetched_at_epoch=None, warning=disclosure,
    )


# ---------------------------------------------------------------------------
# Public Batch & Single Quote Fetch API
# ---------------------------------------------------------------------------
def fetch_lcsc_quotes(
    lcsc_ids: list[str] | tuple[str, ...] | set[str], *,
    order_qty: int = 5, allow_live: bool = False, allow_network: bool = False, offline_only: bool = False,
    low_stock_threshold: int = DEFAULT_LOW_STOCK_THRESHOLD, cache_path: str | Path | None = None,
    cache_ttl_seconds: float = DEFAULT_CACHE_TTL_SECONDS, use_cache: bool = True, cli_factory: Any = None,
    session_id: str | None = None, timeout_s: float = DEFAULT_TIMEOUT_SECONDS,
    usd_to_cny_rate: float = DEFAULT_USD_TO_CNY_RATE, now_epoch: float | None = None,
    http_fetcher: Callable[[str, float], dict[str, Any]] | None = None,
) -> dict[str, LcscPartQuote]:
    """Batch-fetch LCSC pricing & stock quotes with cache + Tier 1/2 live + honest Tier 3 fallback."""
    ordered_ids = list(dict.fromkeys(cid for raw in lcsc_ids if (cid := normalize_lcsc_id(raw))))
    if not ordered_ids:
        return {}
    now = float(now_epoch) if now_epoch is not None else time.time()
    quotes: dict[str, LcscPartQuote] = {}
    resolved_cache = Path(cache_path) if cache_path is not None else default_cache_path()
    cache_entries: dict[str, dict[str, Any]] = {}
    cache_dirty = False

    if use_cache and not offline_only:
        cache_entries = _load_disk_cache(resolved_cache)
        ttl_s = max(0.0, float(cache_ttl_seconds))
        for cid in ordered_ids:
            if not isinstance(cache_entries.get(cid), dict):
                continue
            cq = LcscPartQuote.from_dict(cache_entries[cid])
            if cq.fetched_at_epoch is None or not (0.0 <= now - cq.fetched_at_epoch <= ttl_s):
                continue
            quotes[cid] = LcscPartQuote(
                lcsc_id=cid, mpn=cq.mpn, jlcpcb_part_class=cq.jlcpcb_part_class, is_basic_part=cq.is_basic_part,
                unit_price_cny=resolve_tiered_unit_price(cq.tiered_price, order_qty=order_qty, fallback_price_cny=cq.unit_price_cny),
                tiered_price=list(cq.tiered_price), stock_qty=cq.stock_qty,
                stock_risk=classify_stock_risk(cq.stock_qty, order_qty=order_qty, low_stock_threshold=low_stock_threshold),
                lifecycle=cq.lifecycle, pricing_source="local_cache",
                stock_status="cached_live" if cq.stock_qty is not None else "unverified_offline",
                fetched_at_epoch=cq.fetched_at_epoch, warning=cq.warning,
            )

    missing_ids, live_notes = [cid for cid in ordered_ids if cid not in quotes], []
    if missing_ids and allow_live and not offline_only:
        t1_q, t1_note = _fetch_tier1_via_lceda(
            missing_ids, order_qty=order_qty, low_stock_threshold=low_stock_threshold,
            usd_to_cny_rate=usd_to_cny_rate, timeout_s=timeout_s, now_epoch=now, cli_factory=cli_factory, session_id=session_id,
        )
        if t1_note:
            live_notes.append(t1_note)
        live_batch = dict(t1_q)
        still_missing = [cid for cid in missing_ids if cid not in live_batch]
        if still_missing and allow_network:
            t2_q, t2_note = _fetch_tier2_via_public_http(
                still_missing, order_qty=order_qty, low_stock_threshold=low_stock_threshold,
                usd_to_cny_rate=usd_to_cny_rate, timeout_s=timeout_s, now_epoch=now, http_fetcher=http_fetcher,
            )
            if t2_note:
                live_notes.append(t2_note)
            live_batch.update(t2_q)
        for cid, q in live_batch.items():
            quotes[cid] = q
            if use_cache and _is_cacheable_live_quote(q):
                cache_entries[cid], cache_dirty = q.to_dict(), True

    if cache_dirty and use_cache and not offline_only:
        _save_disk_cache(resolved_cache, cache_entries)

    note_str = "；".join(n for n in live_notes if n)
    for cid in ordered_ids:
        if cid not in quotes:
            quotes[cid] = _build_tier3_offline_quote(cid, usd_to_cny_rate=usd_to_cny_rate, live_note=note_str)
    return quotes


def fetch_lcsc_quote(lcsc_id: str, **kwargs: Any) -> LcscPartQuote:
    """Convenience single-part wrapper around `fetch_lcsc_quotes`."""
    cid = normalize_lcsc_id(lcsc_id)
    if not cid:
        return LcscPartQuote(lcsc_id=str(lcsc_id or "").strip().upper(), warning="无效的立创料号格式（期望如 C14663）")
    return fetch_lcsc_quotes([cid], **kwargs)[cid]


# ---------------------------------------------------------------------------
# ECO & Reshape Proposal Enrichment + Markdown Rendering
# ---------------------------------------------------------------------------
def _extract_item_lcsc_ids(item: dict[str, Any]) -> tuple[str, str]:
    params = item.get("params") if isinstance(item.get("params"), dict) else {}
    target_cands = (
        params.get("lcsc_id"), item.get("lcsc_id"), params.get("new_lcsc_id"),
        params["candidate"].get("lcsc_id") if isinstance(params.get("candidate"), dict) else None,
        params["recommended_part"].get("lcsc_id") if isinstance(params.get("recommended_part"), dict) else None,
    )
    old_cands = (params.get("old_lcsc_id"), item.get("old_lcsc_id"), params.get("current_lcsc_id"), item.get("current_lcsc_id"), params.get("from_lcsc_id"))
    return next((nc for c in target_cands if (nc := normalize_lcsc_id(c))), ""), next((nc for c in old_cands if (nc := normalize_lcsc_id(c))), "")


def _item_qty_per_board(item: dict[str, Any]) -> int:
    params = item.get("params") if isinstance(item.get("params"), dict) else {}
    for qraw in (params.get("quantity"), item.get("quantity")):
        q = _parse_stock_int(qraw)
        if q is not None and q >= 1:
            return q
    des = item.get("designators")
    return len(des) if isinstance(des, list) and len(des) >= 1 else 1


def _is_item_new_addition(item: dict[str, Any], old_lcsc_id: str) -> bool:
    if old_lcsc_id:
        return False
    params = item.get("params") if isinstance(item.get("params"), dict) else {}
    return bool(
        item.get("is_addition") is True or params.get("is_addition") is True
        or str(params.get("op") or "").strip().lower().startswith(("add_", "insert_"))
        or str(item.get("execution_mode") or "") == "sch_primitive_patch"
    )


def _resolve_part_extended_flags(item: dict[str, Any], old_quote: LcscPartQuote | None, new_quote: LcscPartQuote) -> tuple[bool | None, bool | None]:
    params = item.get("params") if isinstance(item.get("params"), dict) else {}
    old_is_ext: bool | None = None
    if params.get("counts_toward_feeder_savings") is False or item.get("counts_toward_feeder_savings") is False:
        old_is_ext = False
    if old_is_ext is None:
        for raw_cls in (params.get("old_jlcpcb_part_class"), item.get("old_jlcpcb_part_class"), params.get("current_class"), item.get("current_class")):
            raw_s = str(raw_cls or "").strip().lower()
            if "unset" in raw_s or "missing" in raw_s:
                old_is_ext = False
                break
            cls_n, is_b = normalize_part_class(raw_cls)
            if cls_n:
                old_is_ext = not is_b
                break
    if old_is_ext is None and old_quote is not None and old_quote.jlcpcb_part_class:
        old_is_ext = not old_quote.is_basic_part
    if old_is_ext is None and ("COST_DOWN_EXTENDED_PART" in {str(c) for c in (item.get("finding_codes") or [])} or "Extended Part -> Basic Part" in str(params.get("reason") or "")):
        old_is_ext = True

    if new_quote.jlcpcb_part_class:
        return old_is_ext, not new_quote.is_basic_part
    cls_n, is_b = normalize_part_class(params.get("jlcpcb_part_class") or item.get("jlcpcb_part_class") or "")
    return old_is_ext, ((not is_b) if cls_n else None)


def enrich_reshape_items_with_lcsc_pricing(
    items: list[dict[str, Any]], *,
    board_qty: int = 5, allow_live: bool = False, cache_path: Path | None = None, cli_factory: Any = None,
    allow_network: bool = False, offline_only: bool = False, use_cache: bool = True,
    cache_ttl_seconds: float = DEFAULT_CACHE_TTL_SECONDS, low_stock_threshold: int = DEFAULT_LOW_STOCK_THRESHOLD,
    session_id: str | None = None, now_epoch: float | None = None,
    http_fetcher: Callable[[str, float], dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Batch-enrich reshape/ECO proposal items with LCSC stock, tiered pricing & BOM cost delta."""
    qty_boards = max(1, int(board_qty))
    item_refs: list[tuple[dict[str, Any], str, str, int]] = []
    unique_ids: list[str] = []
    seen_ids: set[str] = set()
    total_qty_pb: dict[str, int] = {}
    for item in items:
        if not isinstance(item, dict):
            continue
        target_cid, old_cid = _extract_item_lcsc_ids(item)
        if not target_cid:
            continue
        q_pb = _item_qty_per_board(item)
        item_refs.append((item, target_cid, old_cid, q_pb))
        total_qty_pb[target_cid] = total_qty_pb.get(target_cid, 0) + q_pb
        for cid in (target_cid, old_cid):
            if cid and cid not in seen_ids:
                seen_ids.add(cid)
                unique_ids.append(cid)

    quotes = fetch_lcsc_quotes(
        unique_ids, order_qty=qty_boards, allow_live=allow_live, allow_network=allow_network,
        offline_only=offline_only, low_stock_threshold=low_stock_threshold, cache_path=cache_path,
        cache_ttl_seconds=cache_ttl_seconds, use_cache=use_cache, cli_factory=cli_factory,
        session_id=session_id, now_epoch=now_epoch, http_fetcher=http_fetcher,
    )

    risk_counts = {"IN_STOCK": 0, "LOW_STOCK": 0, "OUT_OF_STOCK": 0, "UNVERIFIED": 0}
    source_summary: dict[str, int] = {}
    stock_status_summary: dict[str, int] = {}
    saved_ext_keys, added_ext_keys = set(), set()
    flagged_designators, batch_warnings = [], []
    new_cost_accum, delta_accum = 0.0, 0.0
    has_any_new_price, priced_delta_items, unpriced_delta_items, needs_alt_count = False, 0, 0, 0

    for idx, (item, target_cid, old_cid, q_pb) in enumerate(item_refs):
        base_q = quotes[target_cid]
        eff_qty = max(1, total_qty_pb.get(target_cid, q_pb) * qty_boards)
        unit_price = resolve_tiered_unit_price(base_q.tiered_price, order_qty=eff_qty, fallback_price_cny=base_q.unit_price_cny)
        stock_risk = classify_stock_risk(base_q.stock_qty, order_qty=eff_qty, low_stock_threshold=low_stock_threshold)
        old_q = quotes.get(old_cid) if old_cid else None
        old_price = resolve_tiered_unit_price(old_q.tiered_price, order_qty=max(1, q_pb * qty_boards), fallback_price_cny=old_q.unit_price_cny) if old_q else None

        line_cost = round(unit_price * q_pb, 6) if unit_price is not None else None
        if line_cost is not None:
            new_cost_accum, has_any_new_price = new_cost_accum + line_cost, True

        item_delta: float | None = None
        if old_cid or _is_item_new_addition(item, old_cid):
            if unit_price is not None and (not old_cid or old_price is not None):
                item_delta = round((unit_price - (old_price or 0.0)) * q_pb, 6)
                delta_accum, priced_delta_items = delta_accum + item_delta, priced_delta_items + 1
            else:
                unpriced_delta_items += 1

        old_is_ext, new_is_ext = _resolve_part_extended_flags(item, old_q, base_q)
        if target_cid != old_cid:
            if old_is_ext is True and new_is_ext is False:
                item_params = item.get("params") if isinstance(item.get("params"), dict) else {}
                old_mpn_key = str(item_params.get("old_mpn") or item.get("old_mpn") or "").strip().upper()
                dedup_ext_key = old_cid or (f"MPN:{old_mpn_key}" if old_mpn_key else f"__item_{item.get('item_id') or idx}")
                saved_ext_keys.add(dedup_ext_key)
            elif new_is_ext is True and old_is_ext is not True:
                added_ext_keys.add(target_cid)

        des_list = [str(d) for d in (item.get("designators") or []) if str(d).strip()]
        des_label = ", ".join(des_list) if des_list else str((item.get("params") or {}).get("designator") or target_cid)
        needs_alt = stock_risk == "OUT_OF_STOCK" or base_q.lifecycle == "OBSOLETE"
        stock_warning = ""
        if needs_alt:
            needs_alt_count += 1
            flagged_designators.extend(des_list or [des_label])
            reasons = [r for r in ("实时缺货 (OUT_OF_STOCK, stock=0)" if stock_risk == "OUT_OF_STOCK" else "", "已停产/下架 (OBSOLETE)" if base_q.lifecycle == "OBSOLETE" else "") if r]
            stock_warning = f"{des_label} 目标料号 {target_cid} {' 且 '.join(reasons)}，需调用 find_alternative_part 更换替代料号！"
            batch_warnings.append(stock_warning)
        elif stock_risk == "LOW_STOCK" or base_q.lifecycle == "NRND":
            adv = [a for a in (f"库存偏低 ({base_q.stock_qty} pcs)" if stock_risk == "LOW_STOCK" else "", "生命周期 NRND" if base_q.lifecycle == "NRND" else "") if a]
            stock_warning = f"{des_label} ({target_cid}): {'，'.join(adv)}，建议提前备选替代料。"

        item["pricing"] = {
            **base_q.to_dict(), "unit_price_cny": unit_price, "stock_risk": stock_risk, "qty_per_board": q_pb,
            "order_qty": eff_qty, "line_cost_cny_per_board": line_cost, "old_lcsc_id": old_cid,
            "old_unit_price_cny": old_price, "cost_delta_cny_per_board": item_delta,
            "needs_alternative_part": needs_alt, "stock_warning": stock_warning,
        }
        item.update({
            "unit_price_cny": unit_price, "tiered_price": list(base_q.tiered_price), "stock_qty": base_q.stock_qty,
            "stock_risk": stock_risk, "pricing_source": base_q.pricing_source, "stock_status": base_q.stock_status,
            "needs_alternative_part": needs_alt,
        })
        if stock_warning:
            item["stock_warning"] = stock_warning

        risk_counts[stock_risk] = risk_counts.get(stock_risk, 0) + 1
        source_summary[base_q.pricing_source] = source_summary.get(base_q.pricing_source, 0) + 1
        stock_status_summary[base_q.stock_status] = stock_status_summary.get(base_q.stock_status, 0) + 1

    net_added_ext, net_saved_ext = added_ext_keys - saved_ext_keys, saved_ext_keys - added_ext_keys
    total_new_pb = round(new_cost_accum, 4) if has_any_new_price else None
    if stock_status_summary.get("unverified_offline", 0) > 0:
        batch_warnings.append(f"共 {stock_status_summary['unverified_offline']} 项物料当前为离线参考模式 (unverified_offline)，实时库存未核验。")
    return {
        "board_qty": qty_boards, "enriched_item_count": len(item_refs), "unique_lcsc_count": len(unique_ids),
        "total_new_parts_cost_cny_per_board": total_new_pb,
        "total_new_parts_cost_cny_batch": round(total_new_pb * qty_boards, 4) if total_new_pb is not None else None,
        "estimated_bom_cost_delta_cny_per_board": round(delta_accum, 4) if (priced_delta_items > 0 and unpriced_delta_items == 0) else None,
        "priced_delta_item_count": priced_delta_items, "unpriced_delta_item_count": unpriced_delta_items,
        "extended_part_fee_delta_cny": round((len(net_added_ext) - len(net_saved_ext)) * JLCPCB_EXTENDED_PART_FEE_CNY, 2),
        "extended_parts_saved_count": len(net_saved_ext), "extended_parts_added_count": len(net_added_ext),
        "stock_risk_counts": risk_counts, "needs_alternative_part_count": needs_alt_count,
        "flagged_designators": sorted(set(flagged_designators)), "pricing_source_summary": source_summary,
        "stock_status_summary": stock_status_summary, "quotes": {cid: q.to_dict() for cid, q in quotes.items()},
        "warnings": batch_warnings,
    }


def _fmt_cny(val: float | None, *, signed: bool = False) -> str:
    if val is None:
        return "未核验"
    v = float(val)
    prec = 4 if abs(v) < 1.0 else 2
    if not signed:
        return f"¥{v:.{prec}f}"
    return f"{'+' if v > 0 else ('-' if v < 0 else '')}¥{abs(v):.{prec}f}"


def _fmt_tiered_cell(tiered_price: list[dict[str, Any]], pricing_source: str) -> str:
    if not tiered_price:
        return "离线参考(无阶梯)" if pricing_source == "offline_reference_catalog" else "-"
    chunks = [f"{t['min_qty']}+: {_fmt_cny(float(t['unit_price_cny']))}" for t in tiered_price[:3] if t.get("min_qty") is not None and t.get("unit_price_cny") is not None]
    if len(tiered_price) > 3:
        chunks.append("...")
    return " / ".join(chunks) if chunks else "-"


def format_eco_pricing_markdown(items: list[dict[str, Any]], summary: dict[str, Any]) -> str:
    """Render a crisp Chinese/English Markdown table section ready for `ECO.md` & `reshape_plan.md`."""
    enriched = [it for it in items if isinstance(it, dict) and isinstance(it.get("pricing"), dict)]
    lines = ["## 立创商城料号库存与阶梯价格核验 (LCSC Stock & Tiered Pricing)", ""]
    if not enriched:
        return "\n".join([*lines, "- 本次方案无涉及立创商城 C 编号替换或新增的 BOM 物料项。"]) + "\n"

    rc = dict(summary.get("stock_risk_counts") or {})
    src_map, st_map = dict(summary.get("pricing_source_summary") or {}), dict(summary.get("stock_status_summary") or {})
    bom_delta = summary.get("estimated_bom_cost_delta_cny_per_board")
    delta_txt = f"`{_fmt_cny(bom_delta, signed=True)}/板`" if bom_delta is not None else "`未核验`"
    lines.extend([
        f"- **批量核算基数**: `{int(summary.get('board_qty') or 5)}` 片 | 涉及物料项 `{len(enriched)}` 项（去重 `{summary.get('unique_lcsc_count', len(enriched))}` 颗）",
        f"- **目标物料单板成本**: `{_fmt_cny(summary.get('total_new_parts_cost_cny_per_board'))}/板`（预估单板 BOM 差价：{delta_txt}）",
        f"- **嘉立创 SMT 扩展库换料费变化**: `{_fmt_cny(float(summary.get('extended_part_fee_delta_cny') or 0.0), signed=True)}`（约 ¥20/款参考值，以嘉立创 SMT 下单实时计价为准：去重省去 `{int(summary.get('extended_parts_saved_count') or 0)}` 款 / 新增 `{int(summary.get('extended_parts_added_count') or 0)}` 款）",
        f"- **库存风险分布**: `IN_STOCK={rc.get('IN_STOCK', 0)}`, `LOW_STOCK={rc.get('LOW_STOCK', 0)}`, `OUT_OF_STOCK={rc.get('OUT_OF_STOCK', 0)}`, `UNVERIFIED={rc.get('UNVERIFIED', 0)}`",
        f"- **数据来源分布**: {', '.join(f'`{k}`={v}' for k, v in sorted(src_map.items())) or '-'}",
        "",
    ])
    if st_map.get("unverified_offline", 0) > 0:
        lines.extend(["> **诚实声明**：离线参考目录不包含实时立创库存，标记为 `UNVERIFIED` / `unverified_offline` 的料号请在打板前通过嘉立创EDA在线核验库存与阶梯价。", ""])
    flagged = [it for it in enriched if it.get("needs_alternative_part")]
    if flagged:
        toks = [f"`{', '.join(it.get('designators') or []) or it.get('item_id', '?')}` (`{it['pricing'].get('lcsc_id', '')}`)" for it in flagged]
        lines.extend([f"> **缺货/停产警报**：{', '.join(toks)} 存在缺货或停产风险，请调用 `find_alternative_part` 更换替代料号！", ""])

    lines.extend(["| 位号 | 目标料号 | 库类型 | 单价(CNY) | 阶梯价 | 库存与风险 | 数据来源 |", "|---|---|---|---|---|---|---|"])
    for it in enriched:
        p = it["pricing"]
        des_str = ", ".join(str(d) for d in (it.get("designators") or []) if str(d).strip()) or str((it.get("params") or {}).get("designator") or it.get("item_id") or "-")
        cid, mpn = str(p.get("lcsc_id") or "-"), str(p.get("mpn") or "").strip()
        pcls = str(p.get("jlcpcb_part_class") or "")
        cls_cell = "基础库 (Basic)" if pcls == "Basic Part" else ("扩展库 (Extended)" if pcls == "Extended Part" else "未知")
        stock_qty, s_risk, lc = p.get("stock_qty"), str(p.get("stock_risk") or "UNVERIFIED"), str(p.get("lifecycle") or "UNKNOWN")
        stock_cell = (f"未核验 (`{s_risk}`)" if stock_qty is None else f"{int(stock_qty):,} (`{s_risk}`)") + (f" [{lc}]" if lc in ("OBSOLETE", "NRND") else "") + (" ⚠ 需替代" if it.get("needs_alternative_part") else "")
        src = str(p.get("pricing_source") or "offline_reference_catalog")
        lines.append(f"| {des_str} | {f'`{cid}` ({mpn})' if mpn else f'`{cid}`'} | {cls_cell} | {_fmt_cny(p.get('unit_price_cny'))} | {_fmt_tiered_cell(list(p.get('tiered_price') or []), src)} | {stock_cell} | {_SOURCE_LABELS.get(src, f'`{src}`')} |")
    return "\n".join(lines) + "\n"


__all__ = [
    "DEFAULT_BATCH_SIZE", "DEFAULT_CACHE_TTL_SECONDS", "DEFAULT_LOW_STOCK_THRESHOLD",
    "DEFAULT_TIMEOUT_SECONDS", "DEFAULT_USD_TO_CNY_RATE", "JLCPCB_EXTENDED_PART_FEE_CNY",
    "LCSC_PUBLIC_DETAIL_URL", "LcscPartQuote", "classify_stock_risk", "clear_lcsc_pricing_cache",
    "default_cache_path", "enrich_reshape_items_with_lcsc_pricing", "fetch_lcsc_quote",
    "fetch_lcsc_quotes", "format_eco_pricing_markdown", "normalize_lcsc_id",
    "normalize_lifecycle", "normalize_part_class", "normalize_tiered_price", "resolve_tiered_unit_price",
]
