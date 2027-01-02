"""Deterministic Supply Chain Risk, Multi-Volume Costing, Passive Consolidation & External Lifecycle Audit.

1. Populated BOM extraction (excluding DNP/NC & mechanical testpoints/fiducials).
2. Quote enrichment via `fetch_lcsc_quotes`, `quote_overrides`, and optional DigiKey/Mouser
   external lifecycle checks (honest offline behavior: NEVER fabricates live stock).
3. Standardized findings: `SC_OUT_OF_STOCK`, `SC_PART_EOL_OR_OBSOLETE`, `SC_PART_NRND_OR_LTB`,
   `SC_LOW_STOCK`, `SC_EXTENDED_FEEDER_HOTSPOT`, `SC_MISSING_SUPPLIER_PART`, `SC_SINGLE_SOURCE_ACTIVE_IC`.
4. Multi-volume tiered BOM & JLCPCB SMT extended-feeder cost breakdown + post-optimization savings.
5. Safe passive BOM consolidation with strict physics exemptions (RF chains, op-amp nodes,
   feedback/sense/divider nets, <=1% / E96 / C0G-NP0, USB-C CC, and capacitor voltage derating).
"""

from __future__ import annotations

import json
import logging
import math
import os
import re
import urllib.error
import urllib.parse
import urllib.request
from collections import defaultdict
from typing import Any, Callable

from rf_pilot.data.verified_parts import lookup_verified_part
from rf_pilot.eprj3.parser import ComponentPrimitive, PcbDocument

from .cost_down import (
    _PACKAGE_ORDER, _build_comp_pad_map, _classify_part_library, _extract_smd_package,
    _is_effective_dnp, _is_potentiometer_or_variable_resistor, _parse_dielectric,
    _parse_tolerance_pct, analyze_cost_down_basic_bom,
)
from .lcsc_pricing import (
    DEFAULT_LOW_STOCK_THRESHOLD, DEFAULT_TIMEOUT_SECONDS, DEFAULT_USD_TO_CNY_RATE,
    JLCPCB_EXTENDED_PART_FEE_CNY, LcscPartQuote, classify_stock_risk, fetch_lcsc_quotes,
    normalize_lcsc_id, normalize_lifecycle, normalize_tiered_price, resolve_tiered_unit_price,
)
from .pi_emc import _is_gnd_net, _is_power_net
from .rf_chain import RF_NET_KEYWORDS, _build_comp_net_maps, _extract_device_name, discover_rf_chains
from .rlc_audit import (
    _infer_nominal_rail_voltage, classify_component_role, format_capacitance, format_inductance,
    format_resistance, parse_capacitance_farad, parse_capacitor_voltage_rating,
    parse_inductance_henry, parse_resistance_ohm,
)
from .supply_chain_alt import _VERIFIED_XREF_DB, _decode_dielectric_from_text, _lookup_xref_part

logger = logging.getLogger(__name__)

DIGIKEY_TOKEN_URL = "https://api.digikey.com/v1/oauth2/token"
DIGIKEY_PRODUCT_URL = "https://api.digikey.com/products/v4/search/{mpn}/productdetails"
MOUSER_SEARCH_URL = "https://api.mouser.com/api/v1/search/partnumber"

_SEV_RANK = {"CRITICAL": 0, "WARNING": 1, "INFO": 2}
_STD_CONSOL_PKGS = frozenset(_PACKAGE_ORDER[:6])
_PKG_RANK = {p: i for i, p in enumerate(_PACKAGE_ORDER)}
_DIEL_RANK = {"NP0/C0G": 4, "C0G": 4, "NP0": 4, "NPO": 4, "U2J": 4, "X7R": 3, "X7S": 2, "X7T": 2, "X6S": 2, "X5R": 2, "Y5V": 1, "Z5U": 1}
_BULK_CAP_MIN_F = 1e-6 * (1.0 - 1e-9)
_UNKNOWN_CAP_SAFE_V = 25.0
_API_KEY_PARAM_RE = re.compile(r"(apiKey=)[^&\s'\"\)\]>]+", re.IGNORECASE)
_E24_MANT = (1.0, 1.1, 1.2, 1.3, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4, 2.7, 3.0, 3.3, 3.6, 3.9, 4.3, 4.7, 5.1, 5.6, 6.2, 6.8, 7.5, 8.2, 9.1)
_OPAMP_KW = ("OPA", "OP07", "LM358", "LMV358", "LM324", "LM321", "TL07", "TL08", "TL972", "NE5532", "AD8", "THS", "LMH", "INA2", "INA1", "MCP6", "TLV9", "TLV2", "GS855", "COS358", "SGM8", "SGM3", "RS8", "OPAMP", "OP-AMP", "运放", "运算放大器", "比较器")
_OPAMP_PINS = frozenset({"IN+", "IN-", "1IN+", "1IN-", "2IN+", "2IN-", "NONINV", "INV", "RG", "RG1", "RG2", "1OUT", "2OUT"})
_FB_PINS = frozenset({"FB", "VFB", "ADJ", "ADJUST", "FEEDBACK", "VREF", "REF", "SENSE", "VSENSE", "ISENSE", "COMP", "SS", "RT", "CT", "RSET", "ISET", "ILIM", "UVLO", "OVP"})
_FB_NET_RE = re.compile(r"(?:^|[_\-\s])(?:FB|VFB|ADJ|ADJUST|FEEDBACK|VREF|REF|SENSE|ISENSE|VSENSE|CSENSE|ISNS|VSNS|IMON|VMON|COMP|UVLO|OVP|DIV|ADC_IN|AIN|BAT_DET|VBAT_MON|VBUS_DET)(?:$|[_\-\s0-9])", re.IGNORECASE)
_OPAMP_NET_RE = re.compile(r"(?:^|[_\-\s])(?:OPAMP|AMP|GAIN|FILT|FILTER|LPF|HPF|BPF|INVERT|NONINV|DAC_OUT)(?:$|[_\-\s0-9])", re.IGNORECASE)
_TYPEC_CC_RE = re.compile(r"(?:^|[_\-\s])(?:USB_?|TYPEC_?)?CC[12]?(?:$|[_\-\s])", re.IGNORECASE)
_ALT_ATTR_KEYS = ("Alternate Part", "Alternate", "Second Source", "Alternative MPN", "Alt Part", "Alt LCSC")
_EXT_OBS_RE = re.compile(r"\b(?:OBSOLETE|EOL|END[\s_-]+OF[\s_-]+LIFE|DISCONTINUED)\b", re.IGNORECASE)
_EXT_NRND_RE = re.compile(r"\b(?:NOT[\s_-]+FOR[\s_-]+NEW[\s_-]+DESIGNS?|NRND|NOT[\s_-]+RECOMMENDED|LAST[\s_-]+TIME[\s_-]+BUY|LTB)\b", re.IGNORECASE)
_EXT_ACT_RE = re.compile(r"\b(?:ACTIVE|NEW[\s_-]+PRODUCT|PRODUCTION|IN[\s_-]+PRODUCTION)\b", re.IGNORECASE)

# Curated local watchlist for widely recognized obsolete/NRND parts (used only when live/external lifecycle is UNKNOWN).
_CURATED_LIFECYCLE_WATCHLIST: tuple[tuple[str, str, str], ...] = (
    ("MPU6050", "OBSOLETE", "ICM-42688-P / QMI8658C"), ("MPU-6050", "OBSOLETE", "ICM-42688-P / QMI8658C"), ("MPU9250", "OBSOLETE", "ICM-20948 / BMI270+BMM150"), ("MPU-9250", "OBSOLETE", "ICM-20948 / BMI270+BMM150"),
    ("BMP180", "OBSOLETE", "BMP390 / SPL06-001"), ("SHT10", "OBSOLETE", "SHT40 / SHT30"), ("SHT11", "OBSOLETE", "SHT40 / SHT30"), ("SHT15", "OBSOLETE", "SHT40 / SHT30"),
    ("SHT20", "OBSOLETE", "SHT40 / SHT30"), ("SHT21", "OBSOLETE", "SHT40 / SHT30"), ("SIM800", "OBSOLETE", "Air780E / EC800M"), ("SIM900", "OBSOLETE", "Air780E / EC800M"),
    ("PL2303HX", "OBSOLETE", "CH340C / CH343P / CP2102N"), ("PL2303TA", "OBSOLETE", "CH340C / CH343P / CP2102N"), ("LM3914", "OBSOLETE", "MCU ADC + LED Driver"), ("LM3915", "OBSOLETE", "MCU ADC + LED Driver"),
    ("ADS7843", "OBSOLETE", "XPT2046"), ("SI4703", "OBSOLETE", "RDA5807M / Si4705"), ("NRF24L01+", "NRND", "nRF52840 / nRF54L15"), ("NRF24L01", "OBSOLETE", "nRF52840 / nRF54L15"),
    ("ESP8266", "NRND", "ESP32-C3 / ESP32-S3"), ("ESP-12F", "NRND", "ESP32-C3-MINI-1 / ESP32-S3"), ("ESP-12E", "NRND", "ESP32-C3-MINI-1 / ESP32-S3"), ("ESP32-WROOM-32D", "NRND", "ESP32-WROOM-32E"),
    ("BMP280", "NRND", "BMP390 / BMP388"), ("BNO055", "NRND", "BNO085 / BHI260AP"), ("SX1278", "NRND", "SX1268 / LLCC68"), ("SX1276", "NRND", "SX1262 / LLCC68"),
)


def _clean_text(raw: Any) -> str:
    s = "" if raw is None else str(raw).strip()
    if not s or s.startswith("={"):
        return ""
    if s.startswith("{"):
        try:
            obj = json.loads(s)
            return str(obj["name"]).strip() if isinstance(obj, dict) and obj.get("name") else s
        except json.JSONDecodeError:
            return s
    return s


def _doc_project_name(doc: PcbDocument) -> str:
    sp = getattr(doc, "source_path", None)
    return "PCB" if sp is None else (sp.parent.parent.name if sp.parent.name.lower() == "pcb" else sp.stem)


def _normalize_ext_lifecycle(raw: Any, *, extra: dict[str, Any] | None = None) -> str:
    ex = extra if isinstance(extra, dict) else {}
    if ex.get("EndOfLife") is True or ex.get("Discontinued") is True or ex.get("discontinued") is True:
        return "OBSOLETE"
    raw_str = raw.get("Status") if isinstance(raw, dict) else raw
    text = " ".join(str(x) for x in (raw_str, ex.get("LifecycleStatus"), ex.get("status")) if str(x or "").strip())
    if _EXT_OBS_RE.search(text):
        return "OBSOLETE"
    return "NRND" if _EXT_NRND_RE.search(text) else ("ACTIVE" if _EXT_ACT_RE.search(text) else normalize_lifecycle(raw_str, extra=ex))


def _parse_int(raw: Any) -> int | None:
    if raw is None or isinstance(raw, bool):
        return None
    if isinstance(raw, (int, float)):
        return int(raw) if math.isfinite(float(raw)) else None
    m = re.search(r"(\d[\d,]*)", str(raw))
    return int(m.group(1).replace(",", "")) if m else None


def _mk_finding(code: str, severity: str, designators: list[str], lcsc_id: str, mpn: str, summary: str, recommendation: str, metrics: dict[str, Any]) -> dict[str, Any]:
    return {"code": code, "severity": severity, "designators": designators, "lcsc_id": lcsc_id, "mpn": mpn, "summary": summary, "recommendation": recommendation, "metrics": metrics}


# === 1. Optional External Lifecycle Bridge (DigiKey / Mouser) ===
def _coerce_json_dict(raw: Any) -> dict[str, Any]:
    if isinstance(raw, dict):
        return raw
    if isinstance(raw, (str, bytes)):
        try:
            p = json.loads(raw.decode("utf-8") if isinstance(raw, bytes) else raw)
            return p if isinstance(p, dict) else {}
        except (ValueError, UnicodeDecodeError):
            return {}
    return {}


def _http_request(url: str, headers: dict[str, str], *, payload: dict[str, Any] | None = None, form: bool = False) -> dict[str, Any]:
    hdrs, data = dict(headers), None
    if payload is not None:
        data = urllib.parse.urlencode(payload).encode("utf-8") if form else json.dumps(payload).encode("utf-8")
        hdrs.setdefault("Content-Type", "application/x-www-form-urlencoded" if form else "application/json")
    with urllib.request.urlopen(urllib.request.Request(url, data=data, headers=hdrs, method="POST" if payload is not None else "GET"), timeout=DEFAULT_TIMEOUT_SECONDS) as resp:
        return _coerce_json_dict(resp.read())


def _call_mock_http(fn: Callable[..., Any], url: str, headers: dict[str, str], payload: dict[str, Any] | None = None) -> dict[str, Any]:
    attempts = ((lambda: fn(url, payload, headers), lambda: fn(url, json=payload, headers=headers), lambda: fn(url, payload)) if payload is not None else (lambda: fn(url, headers), lambda: fn(url, headers=headers), lambda: fn(url)))
    for call in attempts:
        try:
            return _coerce_json_dict(call())
        except TypeError:
            continue
    return {}


def _parse_digikey_payload(mpn: str, payload: dict[str, Any]) -> dict[str, Any] | None:
    prod = payload.get("Product")
    if not isinstance(prod, dict):
        prods = payload.get("Products")
        prod = next((p for p in prods if isinstance(p, dict) and str(p.get("ManufacturerProductNumber") or "").strip().upper() == mpn.upper()), prods[0]) if (isinstance(prods, list) and prods and isinstance(prods[0], dict)) else (payload if any(k in payload for k in ("ProductStatus", "Discontinued", "EndOfLife")) else None)
    if not isinstance(prod, dict):
        return None
    raw_st_obj = prod.get("ProductStatus")
    raw_st, lc = str(raw_st_obj.get("Status") if isinstance(raw_st_obj, dict) else (raw_st_obj or "")).strip(), _normalize_ext_lifecycle(raw_st_obj, extra=prod)
    if lc == "UNKNOWN" and not raw_st and prod.get("QuantityAvailable") is None:
        return None
    return {"mpn": str(prod.get("ManufacturerProductNumber") or mpn).strip(), "lifecycle": lc, "raw_status": raw_st, "stock_qty": _parse_int(prod.get("QuantityAvailable")), "source": "digikey"}


def _parse_mouser_payload(mpn: str, payload: dict[str, Any]) -> dict[str, Any] | None:
    sr = payload.get("SearchResults") if isinstance(payload.get("SearchResults"), dict) else payload
    parts = sr.get("Parts") if isinstance(sr, dict) else None
    part = next((p for p in parts if isinstance(p, dict) and str(p.get("ManufacturerPartNumber") or "").strip().upper() == mpn.upper()), parts[0] if isinstance(parts[0], dict) else None) if (isinstance(parts, list) and parts) else (sr if isinstance(sr, dict) and any(k in sr for k in ("LifecycleStatus", "AvailabilityInStock", "Availability")) else None)
    if not isinstance(part, dict):
        return None
    raw_st, stock = str(part.get("LifecycleStatus") or "").strip(), _parse_int(part.get("AvailabilityInStock") or part.get("Availability"))
    lc = _normalize_ext_lifecycle(raw_st, extra=part)
    if lc == "UNKNOWN" and not raw_st and stock is None:
        return None
    return {"mpn": str(part.get("ManufacturerPartNumber") or mpn).strip(), "lifecycle": lc, "raw_status": raw_st, "stock_qty": stock, "suggested_replacement": str(part.get("SuggestedReplacement") or "").strip(), "source": "mouser"}


def _redact_secret(text: str, *secrets: str) -> str:
    out = _API_KEY_PARAM_RE.sub(r"\1[REDACTED]", str(text))
    for sec in secrets:
        if sec:
            out = out.replace(sec, "[REDACTED]")
            quoted = urllib.parse.quote(sec, safe="")
            if quoted != sec:
                out = out.replace(quoted, "[REDACTED]")
    return out


def query_optional_external_lifecycle(
    mpn: str, *, digikey_creds: tuple[str, str] | None = None, mouser_api_key: str | None = None,
    http_get: Callable[..., Any] | None = None, http_post: Callable[..., Any] | None = None, allow_network: bool = False,
) -> dict[str, Any] | None:
    """Query DigiKey / Mouser lifecycle status when configured and `allow_network=True`; degrades cleanly to `None`."""
    clean_mpn = str(mpn or "").strip()
    if not clean_mpn or not allow_network:
        return None
    dk_id, dk_sec = (str(digikey_creds[0] or "").strip(), str(digikey_creds[1] or "").strip()) if (digikey_creds is not None and len(digikey_creds) == 2) else (os.environ.get("DIGIKEY_CLIENT_ID", "").strip(), os.environ.get("DIGIKEY_CLIENT_SECRET", "").strip())
    m_key = str(mouser_api_key).strip() if mouser_api_key is not None else os.environ.get("MOUSER_API_KEY", "").strip()
    if not ((dk_id and dk_sec) or m_key):
        return None
    if dk_id and dk_sec:
        token = ""
        try:
            tok_body = {"client_id": dk_id, "client_secret": dk_sec, "grant_type": "client_credentials"}
            token = str(_call_mock_http(http_post, DIGIKEY_TOKEN_URL, {"Accept": "application/json"}, tok_body).get("access_token") or "") if http_post is not None else (str(_http_request(DIGIKEY_TOKEN_URL, {"Accept": "application/json"}, payload=tok_body, form=True).get("access_token") or "") if http_get is None else "injected_mock_token")
            if token:
                url, hdrs = DIGIKEY_PRODUCT_URL.format(mpn=urllib.parse.quote(clean_mpn, safe="")), {"Authorization": f"Bearer {token}", "X-DIGIKEY-Client-Id": dk_id, "Accept": "application/json"}
                dk_payload = _call_mock_http(http_get, url, hdrs) if http_get is not None else _http_request(url, hdrs)
                if (parsed_dk := _parse_digikey_payload(clean_mpn, dk_payload)) is not None:
                    return parsed_dk
        except (urllib.error.URLError, TimeoutError, OSError, ValueError, TypeError, KeyError) as exc:
            logger.debug("DigiKey lifecycle query failed for %s: %s", clean_mpn, _redact_secret(str(exc), dk_sec, token))
    if m_key and (http_post is not None or http_get is None):
        try:
            url, body, hdrs = f"{MOUSER_SEARCH_URL}?apiKey={urllib.parse.quote(m_key, safe='')}", {"SearchByPartRequest": {"mouserPartNumber": clean_mpn, "partSearchOptions": "Exact"}}, {"Accept": "application/json", "Content-Type": "application/json"}
            m_payload = _call_mock_http(http_post, url, hdrs, body) if http_post is not None else _http_request(url, hdrs, payload=body)
            if (parsed_m := _parse_mouser_payload(clean_mpn, m_payload)) is not None:
                return parsed_m
        except (urllib.error.URLError, TimeoutError, OSError, ValueError, TypeError, KeyError) as exc:
            logger.debug("Mouser lifecycle query failed for %s: %s", clean_mpn, _redact_secret(str(exc), m_key))
    return None


def _lookup_curated_lifecycle(mpn: str) -> tuple[str, str]:
    u = re.sub(r"\s+", "", (mpn or "").strip().upper())
    return next(((st, repl) for tok, st, repl in _CURATED_LIFECYCLE_WATCHLIST if u and tok.upper() in u), ("UNKNOWN", ""))


# === 2. Quote Overrides & External Provider Routing ===
def _merge_quote_override(base: LcscPartQuote, raw_ov: LcscPartQuote | dict[str, Any], *, low_stock_threshold: int) -> LcscPartQuote:
    if isinstance(raw_ov, LcscPartQuote):
        q = LcscPartQuote.from_dict(raw_ov.to_dict())
        q.mpn = q.mpn or base.mpn
        if not q.jlcpcb_part_class and base.jlcpcb_part_class:
            q.jlcpcb_part_class, q.is_basic_part = base.jlcpcb_part_class, base.is_basic_part
        if q.unit_price_cny is None and not q.tiered_price:
            q.unit_price_cny, q.tiered_price = base.unit_price_cny, list(base.tiered_price)
        if q.stock_qty is not None and q.stock_risk == "UNVERIFIED":
            q.stock_risk = classify_stock_risk(q.stock_qty, order_qty=1, low_stock_threshold=low_stock_threshold)
            q.stock_status = "verified_live" if q.stock_status == "unverified_offline" else q.stock_status
        return q
    ov, merged = dict(raw_ov), base.to_dict()
    if (rt := ov.get("tiered_price")) is not None:
        merged["tiered_price"] = [dict(t) for t in rt if isinstance(t, dict)] if (isinstance(rt, list) and rt and isinstance(rt[0], dict) and "min_qty" in rt[0] and "unit_price_cny" in rt[0]) else normalize_tiered_price(rt)
    merged.update({k: ov[k] for k in ("lcsc_id", "mpn", "jlcpcb_part_class", "is_basic_part", "unit_price_cny", "stock_qty", "stock_risk", "lifecycle", "pricing_source", "stock_status", "warning") if ov.get(k) is not None})
    if ov.get("lifecycle") is not None:
        merged["lifecycle"] = _normalize_ext_lifecycle(ov["lifecycle"])
    if ov.get("stock_qty") is not None:
        merged["stock_risk"] = ov.get("stock_risk") or classify_stock_risk(int(ov["stock_qty"]), order_qty=1, low_stock_threshold=low_stock_threshold)
        merged["stock_status"] = ov.get("stock_status") or "verified_live"
    merged["pricing_source"] = ov.get("pricing_source") or "quote_override"
    q = LcscPartQuote.from_dict(merged)
    if q.unit_price_cny is None and q.tiered_price:
        q.unit_price_cny = resolve_tiered_unit_price(q.tiered_price, order_qty=1)
    return q


def _query_external_providers(mpn: str, *, providers: list[Any] | None, allow_network: bool, offline_only: bool) -> dict[str, Any] | None:
    if not mpn:
        return None
    if providers is None:
        return query_optional_external_lifecycle(mpn, allow_network=True) if (allow_network and not offline_only) else None
    for prov in providers:
        try:
            res: Any = None
            if callable(prov):
                res = prov(mpn)
            elif isinstance(prov, dict):
                pn, net_ok = str(prov.get("name") or prov.get("provider") or "").strip().lower(), bool(prov.get("allow_network", allow_network and not offline_only))
                dk_c = (str(prov.get("client_id") or ""), str(prov.get("client_secret") or "")) if pn == "digikey" else (("", "") if pn == "mouser" else prov.get("digikey_creds"))
                m_k = "" if pn == "digikey" else (str(prov.get("api_key") or "") if pn == "mouser" else prov.get("mouser_api_key"))
                res = query_optional_external_lifecycle(mpn, digikey_creds=dk_c, mouser_api_key=m_k, http_get=prov.get("http_get"), http_post=prov.get("http_post"), allow_network=net_ok)
            elif isinstance(prov, str) and allow_network and not offline_only:
                pl = prov.strip().lower()
                res = query_optional_external_lifecycle(mpn, digikey_creds=None if pl == "digikey" else ("", ""), mouser_api_key=None if pl == "mouser" else "", allow_network=True)
            elif hasattr(prov, "query") and callable(prov.query):
                res = prov.query(mpn)
            elif hasattr(prov, "lookup_lifecycle") and callable(prov.lookup_lifecycle):
                res = prov.lookup_lifecycle(mpn)
            if isinstance(res, dict) and res:
                return {"mpn": str(res.get("mpn") or mpn), "lifecycle": _normalize_ext_lifecycle(res.get("lifecycle") or res.get("status") or res.get("raw_status"), extra=res), "raw_status": str(res.get("raw_status") or res.get("lifecycle") or ""), "stock_qty": _parse_int(res.get("stock_qty")), "suggested_replacement": str(res.get("suggested_replacement") or ""), "source": str(res.get("source") or "external_provider")}
        except (ValueError, TypeError, RuntimeError, OSError, KeyError) as exc:
            logger.debug("External lifecycle provider failed for %s: %s", mpn, _redact_secret(str(exc)))
    return None


# === 3. Physics-Exempt Passive Consolidation Engine ===
def _is_e24_value(ohms: float) -> bool:
    if ohms <= 0.0:
        return True
    mant = ohms / (10.0 ** math.floor(math.log10(ohms)))
    return min(abs((1.0 if mant >= 9.95 else mant) - e) / e for e in _E24_MANT) <= 0.006


def _is_opamp_ic(comp: ComponentPrimitive, pin_meta: dict[str, dict[str, Any]]) -> bool:
    blob = " ".join((_extract_device_name(comp), _clean_text(comp.attrs.get("Manufacturer Part")), _clean_text(comp.attrs.get("Value")), " ".join(str(t) for t in (comp.attrs.get("DeviceTags") or [])))).upper()
    if any(kw in blob for kw in _OPAMP_KW):
        return True
    pnames = {str(info.get("name") or "").strip().upper() for info in pin_meta.values()}
    return bool(pnames & _OPAMP_PINS) and any(p.endswith(("IN+", "IN-")) for p in pnames)


def _build_consolidation_ctx(doc: PcbDocument, comp_pins: dict[str, dict[str, str]], net_to_comps: dict[str, set[str]], roles: dict[str, str]) -> dict[str, Any]:
    rf_cids, rf_nets_u = set(), set()
    for ch in (discover_rf_chains(doc, max_hops=6).get("chains") or []):
        if ch.get("chain_category") != "rf_high_freq":
            continue
        rf_cids.update(str(it["comp_id"]) for it in (ch.get("series_components") or []) + (ch.get("shunt_components") or []) + (ch.get("bias_feed_components") or []) if isinstance(it, dict) and it.get("comp_id"))
        rf_nets_u.update(str(ni["net_name"]).upper() for ni in (ch.get("nets") or []) if isinstance(ni, dict) and ni.get("net_name"))

    opamp_u, fb_u, cc_u, xtal_u, led_u, div_cids = set(), set(), set(), set(), set(), set()
    for cid, comp in doc.components.items():
        if _is_effective_dnp(comp):
            continue
        role, pmap, pmeta = roles.get(cid, "other"), comp_pins.get(cid, {}), doc.component_pin_meta.get(cid, {})
        sigs = {n.upper() for n in pmap.values() if n and not _is_gnd_net(n) and not _is_power_net(n)}
        if role == "ic" and _is_opamp_ic(comp, pmeta):
            opamp_u |= sigs
        elif role == "crystal":
            xtal_u |= sigs
        elif role == "led":
            led_u |= sigs
        for pnum, info in pmeta.items():
            pn, nv = str(info.get("name") or "").strip().upper(), str(info.get("net") or pmap.get(pnum) or "").strip()
            if nv and not _is_gnd_net(nv) and not _is_power_net(nv):
                if pn in _FB_PINS:
                    fb_u.add(nv.upper())
                if pn in ("CC1", "CC2", "CC"):
                    cc_u.add(nv.upper())

    for net, cids in net_to_comps.items():
        if not net or _is_gnd_net(net) or _is_power_net(net):
            continue
        gnd_rs, hi_rs = [], []
        for rc in cids:
            if roles.get(rc) == "resistor" and rc in doc.components and not _is_effective_dnp(doc.components[rc]):
                other = [n for n in comp_pins.get(rc, {}).values() if n and n != net]
                if len(other) == 1:
                    (gnd_rs if _is_gnd_net(other[0]) else hi_rs).append(rc)
        if gnd_rs and hi_rs:
            div_cids.update(gnd_rs + hi_rs)
    return {"rf_cids": rf_cids, "rf_nets_u": rf_nets_u, "opamp_u": opamp_u, "fb_u": fb_u, "cc_u": cc_u, "xtal_u": xtal_u, "led_u": led_u, "div_cids": div_cids, "comp_pads": _build_comp_pad_map(doc)}


def _extract_cap_dielectric(comp: ComponentPrimitive, mpn: str, vp: dict[str, Any] | None) -> str:
    diel = _parse_dielectric(comp)
    if not diel:
        blob = " ".join(_clean_text(comp.attrs.get(k)) for k in ("Dielectric", "Temperature Coefficient", "Value", "Description", "LCSC Part Name", "Manufacturer Part", "Name"))
        diel = _decode_dielectric_from_text(f"{blob} {mpn}")
    if not diel and vp:
        diel = _decode_dielectric_from_text(f"{vp.get('dielectric') or ''} {vp.get('mpn') or ''} {vp.get('description') or ''}")
    return diel


def _passive_exemptions(item: dict[str, Any], comp: ComponentPrimitive, ctx: dict[str, Any]) -> list[str]:
    cid, role, pkg, nets = item["comp_id"], item["role"], item["package"], item["nets"]
    if role not in ("resistor", "capacitor"):
        return ["non_rc_role"]
    nets_u, pads = {n.upper() for n in nets if n}, ctx["comp_pads"].get(cid, [])
    diel = (item.get("dielectric") or _parse_dielectric(comp) or _decode_dielectric_from_text(f"{item['mpn']} {item['value']}")) if role == "capacitor" else ""
    tol = _parse_tolerance_pct(comp)
    checks = (
        (pkg not in _STD_CONSOL_PKGS, "non_standard_smd_package"),
        ((pads and len(pads) != 2) or any(p.layer_id == 12 or bool(p.hole) for p in pads), "non_2pin_smd_footprint"),
        (role == "resistor" and _is_potentiometer_or_variable_resistor(comp), "potentiometer_or_array"),
        (cid in ctx["rf_cids"] or bool(nets_u & ctx["rf_nets_u"]) or any(any(kw in nu for kw in RF_NET_KEYWORDS) for nu in nets_u), "rf_chain_protected"),
        (bool(nets_u & ctx["opamp_u"]) or any(_OPAMP_NET_RE.search(n) for n in nets), "opamp_feedback_or_filter_node"),
        (bool(nets_u & ctx["fb_u"]) or cid in ctx["div_cids"] or any(_FB_NET_RE.search(n) for n in nets), "feedback_divider_or_sense_net"),
        (bool(nets_u & ctx["cc_u"]) or any(_TYPEC_CC_RE.search(n) for n in nets), "usb_typec_cc_spec_resistor"),
        (bool(nets_u & ctx["xtal_u"]), "crystal_load_or_bias"),
        (tol is not None and tol <= 1.0, "precision_tolerance_le_1pct"),
        (role == "resistor" and bool(item["value_si"]) and not _is_e24_value(item["value_si"]), "e96_precision_value"),
        (role == "capacitor" and diel in ("NP0/C0G", "C0G", "NP0", "NPO", "U2J"), "c0g_np0_precision_dielectric"),
        (role == "capacitor" and item["value_si"] is not None and item["value_si"] < 100e-12, "sub_100pf_rf_or_timing_cap"),
    )
    return [code for cond, code in checks if cond]


def _cap_voltage_safe(src_items: list[dict[str, Any]], tgt_v: float | None) -> bool:
    if tgt_v is None:
        return False
    for s in src_items:
        floor_v = s["required_min_v"] if s["required_min_v"] is not None else (s["voltage_v"] if s["voltage_v"] is not None else _UNKNOWN_CAP_SAFE_V)
        if tgt_v + 1e-6 < floor_v:
            return False
    return True


def _is_pkg_downsize(src_items: list[dict[str, Any]], tgt_items: list[dict[str, Any]]) -> bool:
    sr = max((_PKG_RANK.get(x["package"], -1) for x in src_items), default=-1)
    tr = min((_PKG_RANK.get(x["package"], -1) for x in tgt_items), default=-1)
    return sr >= 0 and tr >= 0 and tr < sr


def _item_diel_rank(it: dict[str, Any], bom_by_key: dict[str, dict[str, Any]]) -> int:
    diel = it.get("dielectric") or _decode_dielectric_from_text(str(bom_by_key[it["bom_key"]].get("mpn") or ""))
    return _DIEL_RANK.get(diel, 0)


def _cap_dielectric_safe(src_items: list[dict[str, Any]], tgt_items: list[dict[str, Any]], bom_by_key: dict[str, dict[str, Any]]) -> bool:
    max_src = max((_item_diel_rank(x, bom_by_key) for x in src_items), default=0)
    min_tgt = min((r for x in tgt_items if (r := _item_diel_rank(x, bom_by_key)) > 0), default=0)
    return min_tgt >= max_src if max_src > 0 else min_tgt != 1


def _mk_consol_opp(ctype: str, role: str, sk: str, tk: str, sitems: list[dict[str, Any]], titems: list[dict[str, Any]], sline: dict[str, Any], tline: dict[str, Any], fee_cny: float, checks: list[str], summary: str, rec: str) -> dict[str, Any]:
    elim_ext = sline["part_class"] == "Extended Part"
    return {
        "consolidation_type": ctype, "role": role, "source_bom_key": sk, "target_bom_key": tk,
        "source_designators": sorted(x["designator"] for x in sitems), "target_designators": sorted(x["designator"] for x in titems),
        "source_lcsc_id": sline["lcsc_id"], "target_lcsc_id": tline["lcsc_id"],
        "source_package": sitems[0]["package"], "target_package": titems[0]["package"],
        "source_value": sline["value"], "target_value": tline["value"],
        "source_part_class": sline["part_class"], "target_part_class": tline["part_class"],
        "package_change_required": sitems[0]["package"] != titems[0]["package"],
        "eliminates_extended_feeder": elim_ext, "estimated_feeder_savings_cny": round(fee_cny, 2) if elim_ext else 0.0,
        "safety_checks": checks, "summary": summary, "recommendation": rec,
    }


def _detect_passive_consolidations(populated: list[dict[str, Any]], bom_by_key: dict[str, dict[str, Any]], doc: PcbDocument, ctx: dict[str, Any], *, feeder_fee_cny: float) -> list[dict[str, Any]]:
    opps: list[dict[str, Any]] = []
    sku_cids: dict[str, set[str]] = defaultdict(set)
    for it in populated:
        sku_cids[it["bom_key"]].add(it["comp_id"])
    safe_rc = [it for it in populated if it["role"] in ("resistor", "capacitor") and it["value_si"] and it["value_si"] > 0.0 and not _passive_exemptions(it, doc.components[it["comp_id"]], ctx)]
    consumed: set[str] = set()
    protected_target_skus: set[str] = set()

    # Detector A: Same-value, same-role SMD passives split across standard SMD packages
    by_rv: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for it in safe_rc:
        by_rv[(it["role"], f"{it['value_si']:.3e}")].append(it)
    for (role, _vb), group in sorted(by_rv.items()):
        by_sku: dict[str, list[dict[str, Any]]] = defaultdict(list)
        for it in group:
            by_sku[it["bom_key"]].append(it)
        if len(by_sku) < 2 or len({xs[0]["package"] for xs in by_sku.values()}) < 2:
            continue
        ranked = sorted(by_sku, key=lambda k: (0 if bom_by_key[k]["part_class"] == "Basic Part" else 1, bom_by_key[k]["unit_price_cny"] if bom_by_key[k]["unit_price_cny"] is not None else 999.0, -bom_by_key[k]["qty"], -(max((x["voltage_v"] or 0.0) for x in by_sku[k])) if role == "capacitor" else 0.0, k))
        for tk in ranked:
            if tk in consumed:
                continue
            tline, titems = bom_by_key[tk], by_sku[tk]
            tv, tpkg, merged = min((x["voltage_v"] for x in titems if x["voltage_v"] is not None), default=None), titems[0]["package"], False
            for sk, sitems in sorted(by_sku.items()):
                sline = bom_by_key[sk]
                if sk == tk or sk in consumed or sk in protected_target_skus or sitems[0]["package"] == tpkg or {x["comp_id"] for x in sitems} != sku_cids[sk]:
                    continue
                if sline["part_class"] == "Basic Part" and tline["part_class"] != "Basic Part":
                    continue
                if role == "resistor" and _is_pkg_downsize(sitems, titems):
                    continue
                if role == "capacitor" and (not _cap_voltage_safe(sitems, tv) or not _cap_dielectric_safe(sitems, titems, bom_by_key) or ((sitems[0]["value_si"] or 0.0) >= _BULK_CAP_MIN_F and _is_pkg_downsize(sitems, titems))):
                    continue
                sp, tp = sline["unit_price_cny"], tline["unit_price_cny"]
                if not (sline["part_class"] == "Extended Part" or tline["part_class"] == "Basic Part" or (sp is not None and tp is not None and tp <= sp)):
                    continue
                consumed.add(sk)
                protected_target_skus.add(tk)
                merged = True
                sdes = ",".join(sorted(x["designator"] for x in sitems))
                fsave = round(feeder_fee_cny, 2) if sline["part_class"] == "Extended Part" else 0.0
                opps.append(_mk_consol_opp(
                    "same_value_package_unification", role, sk, tk, sitems, titems, sline, tline, feeder_fee_cny,
                    ["non_rf", "non_opamp", "non_feedback_divider", "non_precision_e24"] + (["voltage_derating_verified", "dielectric_class_verified"] if role == "capacitor" else ["no_resistor_downsize"]),
                    f"同值{role}封装碎片化：{sdes} ({sitems[0]['package']} {sline['value']}) 可统一至板上已有 {tpkg} {tline['value']} ({tline['lcsc_id'] or tline['mpn'] or tk}, {tline['part_class']})",
                    f"将 {sdes} 封装由 {sitems[0]['package']} 统一为 {tpkg} 并共用 {tline['lcsc_id'] or tline['mpn'] or tk}" + (f"（可省扩展库换料费 ¥{fsave:g}）。" if fsave else "。"),
                ))
            if merged:
                break

    # Detector B: Near-equivalent non-precision digital pull-up / pull-down resistors (1kΩ..100kΩ, ratio <= 1.25)
    pull_by_sku: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for it in safe_rc:
        if it["role"] != "resistor" or it["bom_key"] in consumed or not (1000.0 <= (it["value_si"] or 0.0) <= 100_000.0) or len(it["nets"]) != 2:
            continue
        n0, n1 = it["nets"]
        t0, t1 = (_is_power_net(n0) or _is_gnd_net(n0)), (_is_power_net(n1) or _is_gnd_net(n1))
        if t0 != t1 and (n1 if t0 else n0).upper() not in ctx["led_u"]:
            pull_by_sku[it["bom_key"]].append(it)
    pure_pulls = sorted((k for k, xs in pull_by_sku.items() if {x["comp_id"] for x in xs} == sku_cids[k]), key=lambda k: (0 if bom_by_key[k]["part_class"] == "Basic Part" else 1, -bom_by_key[k]["qty"], bom_by_key[k]["unit_price_cny"] if bom_by_key[k]["unit_price_cny"] is not None else 999.0, k))
    used_pulls: set[str] = set()
    for i, tk in enumerate(pure_pulls):
        if tk in used_pulls:
            continue
        tline, titems, t_ohm = bom_by_key[tk], pull_by_sku[tk], pull_by_sku[tk][0]["value_si"]
        for sk in pure_pulls[i + 1 :]:
            if sk in used_pulls or sk in consumed or sk in protected_target_skus:
                continue
            sline, sitems, s_ohm = bom_by_key[sk], pull_by_sku[sk], pull_by_sku[sk][0]["value_si"]
            if not s_ohm or not t_ohm or abs(s_ohm - t_ohm) / max(s_ohm, t_ohm) < 0.005 or max(s_ohm, t_ohm) / min(s_ohm, t_ohm) > 1.25:
                continue
            if (sline["part_class"] == "Basic Part" and tline["part_class"] != "Basic Part") or _is_pkg_downsize(sitems, titems):
                continue
            used_pulls.add(sk)
            consumed.add(sk)
            sdes, tdes = ",".join(sorted(x["designator"] for x in sitems)), ",".join(sorted(x["designator"] for x in titems))
            fsave = round(feeder_fee_cny, 2) if sline["part_class"] == "Extended Part" else 0.0
            opps.append(_mk_consol_opp(
                "pullup_pulldown_value_unification", "resistor", sk, tk, sitems, titems, sline, tline, feeder_fee_cny,
                ["digital_pullup_pulldown_only", "non_rf", "non_opamp", "non_feedback_divider", "non_precision_e24", "non_typec_cc"],
                f"数字上下拉阻值近等合并：{sdes} ({sline['value']}) 与 {tdes} ({tline['value']}) 均为非精密数字上下拉，可统一为 {tline['value']}",
                f"将 {sdes} 统一为 {tline['value']} ({tline['lcsc_id'] or tline['mpn'] or tk}) 以消除 1 种 BOM 料卷" + (f"（可省扩展库换料费 ¥{fsave:g}）。" if fsave else "。"),
            ))
    return opps


def _has_same_pkg_xref_alt(lcsc_id: str, mpn: str) -> bool:
    spec = _lookup_xref_part(lcsc_id or mpn)
    if spec is None:
        return False
    bpkg = spec.package.upper().replace("-EP", "")
    return any(o.family == spec.family and o.mpn != spec.mpn and o.package.upper().replace("-EP", "") == bpkg for o in _VERIFIED_XREF_DB)


# === 4. Main Supply-Chain Audit Entrypoint ===
def _extract_populated_bom(doc: PcbDocument, comp_pins: dict[str, dict[str, str]], roles: dict[str, str]) -> tuple[list[dict[str, Any]], int]:
    populated, dnp_skipped = [], 0
    for cid, comp in sorted(doc.components.items(), key=lambda kv: ((kv[1].designator or kv[0]), kv[0])):
        des, role = (comp.designator or "").strip(), roles.get(cid, "other")
        if not des or des.startswith("={") or (role == "testpoint_or_jumper" and (any(k in str(comp.attrs.get("FootprintName") or "").upper() for k in ("TESTPOINT", "TP-", "FIDUCIAL", "HOLE", "MOUNT")) or des.upper().startswith(("TP", "FID", "MH")))):
            continue
        if _is_effective_dnp(comp):
            dnp_skipped += 1
            continue
        lcsc_id = normalize_lcsc_id(comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part"))
        mpn = _clean_text(comp.attrs.get("Manufacturer Part")) or ((_clean_text(comp.attrs.get("Value")) or _extract_device_name(comp)) if role in ("ic", "ldo", "dcdc", "transistor", "diode", "tvs_esd", "crystal") else "")
        pkg = _extract_smd_package(comp) or _clean_text(comp.attrs.get("Supplier Footprint") or comp.attrs.get("Package") or comp.attrs.get("FootprintName"))
        val_si, val_str = None, _clean_text(comp.attrs.get("Value"))
        if role == "resistor" and (rv := parse_resistance_ohm(comp)) is not None:
            val_si, val_str = rv, format_resistance(rv)
        elif role == "capacitor" and (cv := parse_capacitance_farad(comp)) is not None:
            val_si, val_str = cv, format_capacitance(cv)
        elif role == "inductor" and (lv := parse_inductance_henry(comp)) is not None:
            val_si, val_str = lv, format_inductance(lv)
        nets = sorted({n for n in comp_pins.get(cid, {}).values() if n})
        rails = [v for n in nets if (v := _infer_nominal_rail_voltage(n)) is not None]
        vp = lookup_verified_part(lcsc_id) if (role == "capacitor" and lcsc_id) else None
        cap_v = parse_capacitor_voltage_rating(comp) if role == "capacitor" else None
        if role == "capacitor" and cap_v is None and vp and vp.get("voltage_v") is not None:
            cap_v = float(vp["voltage_v"])
        cap_diel = _extract_cap_dielectric(comp, mpn, vp) if role == "capacitor" else ""
        populated.append({"comp_id": cid, "designator": des, "lcsc_id": lcsc_id, "mpn": mpn, "package": pkg, "value": val_str, "value_si": val_si, "role": role, "part_class_attr": _classify_part_library(comp, lcsc_id), "bom_key": lcsc_id or f"UNSET:{role}|{mpn.upper()}|{val_str.upper()}|{pkg.upper()}", "nets": nets, "voltage_v": cap_v, "required_min_v": round(1.5 * max(rails), 3) if (role == "capacitor" and rails) else None, "dielectric": cap_diel, "has_doc_alt": any(bool(_clean_text(comp.attrs.get(k))) for k in _ALT_ATTR_KEYS)})
    return populated, dnp_skipped


def audit_supply_chain(
    doc: PcbDocument, *, volumes: tuple[int, ...] = (5, 100, 1000), allow_live: bool = False,
    allow_network: bool = False, offline_only: bool = True, external_providers: list[Any] | None = None,
    quote_overrides: dict[str, LcscPartQuote | dict[str, Any]] | None = None, feeder_fee_cny: float = JLCPCB_EXTENDED_PART_FEE_CNY,
) -> dict[str, Any]:
    """Run full BOM supply-chain risk, multi-volume cost, consolidation & external lifecycle audit."""
    norm_vols = tuple(dict.fromkeys(int(v) for v in volumes if isinstance(v, int) and not isinstance(v, bool) and v > 0)) or (5, 100, 1000)
    max_vol, fee_cny = max(norm_vols), max(0.0, float(feeder_fee_cny))
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    populated, dnp_skipped = _extract_populated_bom(doc, comp_pins, roles)

    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for it in populated:
        groups[it["bom_key"]].append(it)
    base_quotes = fetch_lcsc_quotes(sorted({it["lcsc_id"] for it in populated if it["lcsc_id"]}), order_qty=norm_vols[0], allow_live=allow_live, allow_network=allow_network, offline_only=offline_only, use_cache=not offline_only)
    norm_ov = {nk: v for k, v in (quote_overrides or {}).items() if (nk := normalize_lcsc_id(k) or str(k).strip().upper())}

    bom_lines, bom_by_key, ext_cache, ext_results = [], {}, {}, {}
    for bkey, items in sorted(groups.items()):
        first, qty, des = items[0], len(items), sorted(x["designator"] for x in items)
        lcsc_id, mpn = first["lcsc_id"], next((x["mpn"] for x in items if x["mpn"]), "")
        q = base_quotes.get(lcsc_id) if lcsc_id else LcscPartQuote(lcsc_id="", mpn=mpn)
        assert q is not None
        if ov_k := (lcsc_id if (lcsc_id and lcsc_id in norm_ov) else (mpn.upper() if mpn.upper() in norm_ov else "")):
            q = _merge_quote_override(q, norm_ov[ov_k], low_stock_threshold=max(DEFAULT_LOW_STOCK_THRESHOLD, qty * max_vol))
        eff_mpn, eff_cls = (mpn or q.mpn), (q.jlcpcb_part_class or (first["part_class_attr"] if lcsc_id else "Unset / Missing Supplier Part"))
        ext_res = None
        if eff_mpn:
            mk = eff_mpn.upper()
            if mk not in ext_cache:
                ext_cache[mk] = _query_external_providers(eff_mpn, providers=external_providers, allow_network=allow_network, offline_only=offline_only)
            if (ext_res := ext_cache[mk]) is not None:
                ext_results[eff_mpn] = ext_res
        lc, lc_src, raw_lc, ext_repl, repl = q.lifecycle, q.pricing_source, "", "", ""
        if ext_res and ext_res.get("lifecycle") in ("ACTIVE", "NRND", "OBSOLETE"):
            if lc == "UNKNOWN" or ext_res["lifecycle"] == "OBSOLETE" or (ext_res["lifecycle"] == "NRND" and lc == "ACTIVE"):
                lc, lc_src, raw_lc = str(ext_res["lifecycle"]), str(ext_res.get("source") or "external_provider"), str(ext_res.get("raw_status") or "")
            ext_repl = repl = str(ext_res.get("suggested_replacement") or "")
        if lc == "UNKNOWN" and eff_mpn:
            cur_lc, cur_repl = _lookup_curated_lifecycle(eff_mpn)
            if cur_lc != "UNKNOWN":
                lc, lc_src, repl = cur_lc, "curated_local_eol_table", (repl or cur_repl)
        thr, sq = max(DEFAULT_LOW_STOCK_THRESHOLD, qty * max_vol), q.stock_qty
        srisk = "UNVERIFIED" if sq is None else ("OUT_OF_STOCK" if sq <= 0 else ("LOW_STOCK" if sq < thr else "IN_STOCK"))
        up_by_vol = {v: resolve_tiered_unit_price(q.tiered_price, order_qty=qty * v, fallback_price_cny=q.unit_price_cny) for v in norm_vols}
        line = {"bom_key": bkey, "designators": des, "lcsc_id": lcsc_id, "mpn": eff_mpn, "package": first["package"], "value": first["value"], "role": first["role"], "qty": qty, "part_class": eff_cls, "unit_price_cny": up_by_vol[norm_vols[0]], "unit_price_by_volume": up_by_vol, "tiered_price": list(q.tiered_price), "stock_qty": sq, "stock_risk": srisk, "stock_status": q.stock_status, "pricing_source": q.pricing_source, "lifecycle": lc, "lifecycle_source": lc_src, "raw_lifecycle_status": raw_lc, "suggested_replacement": repl, "has_documented_alternate": any(x["has_doc_alt"] for x in items) or bool(ext_repl)}
        bom_lines.append(line)
        bom_by_key[bkey] = line

    cd_rep = analyze_cost_down_basic_bom(doc, allow_live_lookup=False)
    cd_by_des, elim_cd = {e.designator.upper(): e for e in cd_rep.entries}, set(cd_rep.eliminated_extended_part_keys)
    consolidations = _detect_passive_consolidations(populated, bom_by_key, doc, _build_consolidation_ctx(doc, comp_pins, net_to_comps, roles), feeder_fee_cny=fee_cny)

    swap_q_by_des: dict[str, tuple[str, LcscPartQuote | None, float | None]] = {}
    for e in cd_rep.entries:
        if e.action == "auto_swap_basic" and isinstance(e.recommended_candidate, dict):
            rcid = normalize_lcsc_id(e.recommended_candidate.get("lcsc_id"))
            if rcid in norm_ov:
                oq = _merge_quote_override(LcscPartQuote(lcsc_id=rcid), norm_ov[rcid], low_stock_threshold=DEFAULT_LOW_STOCK_THRESHOLD)
                swap_q_by_des[e.designator.upper()] = (rcid, oq, oq.unit_price_cny)
            else:
                vp = lookup_verified_part(rcid) if rcid else None
                pusd = e.recommended_candidate.get("price_usd") or (vp.get("price_usd") if vp else None)
                swap_q_by_des[e.designator.upper()] = (rcid, None, round(float(pusd) * DEFAULT_USD_TO_CNY_RATE, 6) if pusd is not None else None)

    def _swap_price(des_u: str, order_qty: int) -> float | None:
        _, oq, fb = swap_q_by_des.get(des_u, ("", None, None))
        return resolve_tiered_unit_price(oq.tiered_price, order_qty=order_qty, fallback_price_cny=oq.unit_price_cny) if oq else fb

    findings, hotspots = [], []
    for line in bom_lines:
        des, cid, mpn, qty = line["designators"], line["lcsc_id"], line["mpn"], line["qty"]
        lbl = f"{','.join(des)} ({cid or mpn or line['value']})"
        if line["stock_risk"] == "OUT_OF_STOCK":
            findings.append(_mk_finding("SC_OUT_OF_STOCK", "CRITICAL", des, cid, mpn, f"{lbl} 库存为 0 (OUT_OF_STOCK)，无法下单贴片。", "立即调用 find_alternative_part 选择 Pin-to-Pin 现货或基础库替代料。", {"stock_qty": line["stock_qty"], "qty_per_board": qty, "max_volume_required": qty * max_vol, "pricing_source": line["pricing_source"]}))
        elif line["stock_risk"] == "LOW_STOCK":
            thr = max(DEFAULT_LOW_STOCK_THRESHOLD, qty * max_vol)
            findings.append(_mk_finding("SC_LOW_STOCK", "WARNING", des, cid, mpn, f"{lbl} 库存偏低（当前 {line['stock_qty']} pcs < 安全阈值 {thr} pcs）。", "核实交期并提前准备第二供应商或基础库备选料号。", {"stock_qty": line["stock_qty"], "threshold_qty": thr, "qty_per_board": qty, "max_volume": max_vol, "coverage_boards": int(line["stock_qty"]) // max(1, qty)}))
        if line["lifecycle"] in ("OBSOLETE", "NRND"):
            is_obs, repl = line["lifecycle"] == "OBSOLETE", line["suggested_replacement"]
            findings.append(_mk_finding("SC_PART_EOL_OR_OBSOLETE" if is_obs else "SC_PART_NRND_OR_LTB", "CRITICAL" if is_obs else "WARNING", des, cid, mpn, f"{lbl} 生命周期为 {'停产/EOL (OBSOLETE' if is_obs else '不推荐新设计/LTB (NRND'}, 来源: {line['lifecycle_source']})。", f"{'禁止新设计继续选用，请立即更换在产替代料' if is_obs else '量产前建议评估迁移至新一代在产型号'}{f'（参考: {repl}）' if repl else ''}。", {"lifecycle": line["lifecycle"], "lifecycle_source": line["lifecycle_source"], "raw_status": line["raw_lifecycle_status"], "qty_per_board": qty}))
        if not cid:
            findings.append(_mk_finding("SC_MISSING_SUPPLIER_PART", "WARNING", des, "", mpn, f"{lbl} 缺少立创 Supplier Part (C 编号)，无法自动匹配 SMT 贴片料号。", "在原理图/BOM 中补齐已验证的 LCSC C 编号（优先基础库）。", {"qty_per_board": qty, "role": line["role"], "package": line["package"], "value": line["value"]}))
        if line["role"] in ("ic", "ldo", "dcdc") and not line["has_documented_alternate"] and not _has_same_pkg_xref_alt(cid, mpn):
            findings.append(_mk_finding("SC_SINGLE_SOURCE_ACTIVE_IC", "INFO", des, cid, mpn, f"有源器件 {lbl} 当前无已登记第二供应商或同封装 Pin-to-Pin 交叉参考替代料。", "在 BOM 备注 Alternate Part 或调用 find_alternative_part 建立备选供应方案。", {"role": line["role"], "qty_per_board": qty, "package": line["package"]}))
        if line["part_class"] == "Extended Part":
            cd_ms = [cd_by_des[d.upper()] for d in des if d.upper() in cd_by_des]
            all_auto = bool(cd_ms) and len(cd_ms) == len(des) and all(e.action == "auto_swap_basic" for e in cd_ms)
            elim_f = all_auto or ((cid or (f"MPN:{mpn.upper()}" if mpn else "")) in elim_cd)
            rec = cd_ms[0].recommended_candidate if (cd_ms and cd_ms[0].recommended_candidate) else {}
            fsave = round(fee_cny, 2) if elim_f else 0.0
            cur_p, new_p = line["unit_price_by_volume"].get(max_vol), (_swap_price(des[0].upper(), qty * max_vol) if all_auto else None)
            usave = round((cur_p - new_p) * qty * max_vol, 2) if (all_auto and cur_p is not None and new_p is not None) else 0.0
            hotspots.append({"bom_key": line["bom_key"], "designators": des, "lcsc_id": cid, "mpn": mpn, "package": line["package"], "value": line["value"], "qty": qty, "feeder_fee_cny": round(fee_cny, 2), "has_basic_drop_in": elim_f, "recommended_basic_lcsc_id": str(rec.get("lcsc_id") or ""), "recommended_basic_mpn": str(rec.get("mpn") or ""), "potential_feeder_savings_cny": fsave, "potential_total_savings_at_max_vol_cny": round(fsave + max(0.0, usave), 2)})

    hotspots.sort(key=lambda h: (-h["potential_feeder_savings_cny"], -h["potential_total_savings_at_max_vol_cny"], -h["qty"], h["lcsc_id"], h["bom_key"]))
    for rank, hs in enumerate(hotspots, start=1):
        rid = hs["recommended_basic_lcsc_id"]
        findings.append(_mk_finding("SC_EXTENDED_FEEDER_HOTSPOT", "WARNING" if hs["has_basic_drop_in"] else "INFO", hs["designators"], hs["lcsc_id"], hs["mpn"], f"扩展库换料费热点 #{rank}：{','.join(hs['designators'])} ({hs['lcsc_id'] or hs['mpn']}) 产生 ¥{hs['feeder_fee_cny']:g} 换料费" + (f"，同封装基础库直替 {rid} 可省 ¥{hs['potential_feeder_savings_cny']:g}" if hs["has_basic_drop_in"] else "（暂未找到免改板基础库直替）"), f"替换为嘉立创基础库 {rid} ({hs['recommended_basic_mpn']}) 免除扩展库换料费。" if hs["has_basic_drop_in"] else "核查是否可通过封装调整或人工评估替代基础库料号。", {"rank": rank, "feeder_fee_cny": hs["feeder_fee_cny"], "has_basic_drop_in": hs["has_basic_drop_in"], "potential_feeder_savings_cny": hs["potential_feeder_savings_cny"], "potential_total_savings_at_max_vol_cny": hs["potential_total_savings_at_max_vol_cny"], "recommended_basic_lcsc_id": rid, "qty_per_board": hs["qty"]}))
    findings.sort(key=lambda f: (_SEV_RANK.get(f["severity"], 9), f["code"], int(f.get("metrics", {}).get("rank", 0)), ",".join(f["designators"])))

    ext_keys = {bl["bom_key"] for bl in bom_lines if bl["part_class"] == "Extended Part"}
    swap_ext_keys = {h["bom_key"] for h in hotspots if h["has_basic_drop_in"]}
    cons_ext_keys = {c["source_bom_key"] for c in consolidations if c["eliminates_extended_feeder"] and c["source_bom_key"] not in swap_ext_keys}
    swapped_des = set(swap_q_by_des.keys())

    volume_breakdown = []
    for vol in norm_vols:
        parts_pb = parts_batch = unit_save = 0.0
        priced = unpriced = 0
        for line in bom_lines:
            if (up := line["unit_price_by_volume"].get(vol)) is not None:
                priced += 1
                parts_pb += up * line["qty"]
                parts_batch += up * line["qty"] * vol
                for d in line["designators"]:
                    if d.upper() in swapped_des and (np := _swap_price(d.upper(), line["qty"] * vol)) is not None:
                        unit_save += (up - np) * vol
            else:
                unpriced += 1
        for c in consolidations:
            if not any(d.upper() in swapped_des for d in c["source_designators"]):
                sp, tp = bom_by_key[c["source_bom_key"]]["unit_price_by_volume"].get(vol), bom_by_key[c["target_bom_key"]]["unit_price_by_volume"].get(vol)
                if sp is not None and tp is not None:
                    unit_save += (sp - tp) * len(c["source_designators"]) * vol
        ext_fee, bf_save, cf_save = round(len(ext_keys) * fee_cny, 2), round(len(swap_ext_keys) * fee_cny, 2), round(len(cons_ext_keys) * fee_cny, 2)
        total_est, tot_save = round(parts_batch + ext_fee, 2), round(bf_save + cf_save + unit_save, 2)
        volume_breakdown.append({"volume": vol, "parts_subtotal_per_board_cny": round(parts_pb, 4), "parts_subtotal_batch_cny": round(parts_batch, 2), "unique_extended_parts": len(ext_keys), "extended_feeder_fee_cny": ext_fee, "total_estimated_cny": total_est, "cost_per_board_cny": round(total_est / vol, 4), "basic_swap_feeder_savings_cny": bf_save, "consolidation_feeder_savings_cny": cf_save, "unit_price_savings_cny": round(unit_save, 2), "estimated_savings_cny": tot_save, "optimized_total_estimated_cny": round(max(0.0, total_est - max(0.0, tot_save)), 2), "priced_part_count": priced, "unpriced_part_count": unpriced, "pricing_completeness_pct": round(100.0 * priced / len(bom_lines), 1) if bom_lines else 100.0})

    stock_cnt = {k: sum(1 for bl in bom_lines if bl["stock_risk"] == k) for k in ("IN_STOCK", "LOW_STOCK", "OUT_OF_STOCK", "UNVERIFIED")}
    lc_cnt = {k: sum(1 for bl in bom_lines if bl["lifecycle"] == k) for k in ("ACTIVE", "NRND", "OBSOLETE", "UNKNOWN")}
    find_cnt = {s: sum(1 for f in findings if f["severity"] == s) for s in ("CRITICAL", "WARNING", "INFO")}
    vb0 = volume_breakdown[0]
    disclosures = [d for d in (
        f"共 {stock_cnt['UNVERIFIED']} 种物料处于离线/未核验库存状态 (UNVERIFIED)，系统未编造实时库存数，请在打板前联网核实。" if stock_cnt["UNVERIFIED"] else "",
        f"共 {vb0['unpriced_part_count']}/{len(bom_lines)} 种物料缺少单价（定价完整度 {vb0['pricing_completeness_pct']}%），成本小计仅含已定价物料。" if vb0["unpriced_part_count"] else "",
    ) if d]
    return {
        "ok": True, "project_name": _doc_project_name(doc), "volumes": list(norm_vols), "feeder_fee_cny": round(fee_cny, 2),
        "offline_only": bool(offline_only), "allow_live": bool(allow_live), "allow_network": bool(allow_network),
        "unpriced_part_count": vb0["unpriced_part_count"], "pricing_completeness_pct": vb0["pricing_completeness_pct"],
        "summary": {"total_populated_placements": len(populated), "dnp_skipped_count": dnp_skipped, "unique_bom_lines": len(bom_lines), "basic_part_lines": sum(1 for bl in bom_lines if bl["part_class"] == "Basic Part"), "extended_part_lines": len(ext_keys), "missing_supplier_part_lines": sum(1 for bl in bom_lines if not bl["lcsc_id"]), "priced_part_count": vb0["priced_part_count"], "unpriced_part_count": vb0["unpriced_part_count"], "pricing_completeness_pct": vb0["pricing_completeness_pct"], "stock_risk_counts": stock_cnt, "lifecycle_counts": lc_cnt, "finding_counts": find_cnt, "extended_feeder_hotspot_count": len(hotspots), "consolidation_opportunity_count": len(consolidations), "has_unverified_offline_stock": stock_cnt["UNVERIFIED"] > 0},
        "bom_lines": bom_lines, "findings": findings, "volume_breakdown": volume_breakdown, "extended_feeder_hotspots": hotspots,
        "consolidation_opportunities": consolidations, "external_lifecycle_results": ext_results,
        "cost_down_summary": {"auto_swappable_count": cd_rep.auto_swappable_count, "manual_review_count": cd_rep.manual_review_count, "unique_extended_parts_eliminated": cd_rep.unique_extended_parts_eliminated, "estimated_feeder_savings_cny": cd_rep.estimated_feeder_savings_cny},
        "honesty_disclosures": disclosures,
    }


# === 5. Markdown Report Renderer ===
def format_supply_chain_markdown(report: dict[str, Any]) -> str:
    """Render a structured Chinese/English Markdown report from `audit_supply_chain` output."""
    s = dict(report.get("summary") or {})
    fc, sr = dict(s.get("finding_counts") or {}), dict(s.get("stock_risk_counts") or {})
    lines = [
        f"# 供应链风险与多批量成本审计报告 ({report.get('project_name') or 'PCB'})", "",
        "## 概览 (Executive Summary)",
        f"- **贴装物料**: `{s.get('total_populated_placements', 0)}` 颗 / `{s.get('unique_bom_lines', 0)}` 种 BOM 料号（跳过 DNP: `{s.get('dnp_skipped_count', 0)}` 颗）",
        f"- **库类型分布**: 基础库 `{s.get('basic_part_lines', 0)}` | 扩展库 `{s.get('extended_part_lines', 0)}` | 缺失立创编号 `{s.get('missing_supplier_part_lines', 0)}`",
        f"- **定价完整度**: `{s.get('pricing_completeness_pct', 0.0)}%`（未定价 `{s.get('unpriced_part_count', 0)}` 种）",
        f"- **库存核验分布**: `IN_STOCK={sr.get('IN_STOCK', 0)}`, `LOW_STOCK={sr.get('LOW_STOCK', 0)}`, `OUT_OF_STOCK={sr.get('OUT_OF_STOCK', 0)}`, `UNVERIFIED={sr.get('UNVERIFIED', 0)}`",
        f"- **风险发现汇总**: `CRITICAL={fc.get('CRITICAL', 0)}`, `WARNING={fc.get('WARNING', 0)}`, `INFO={fc.get('INFO', 0)}`", "",
    ]
    for disc in report.get("honesty_disclosures") or []:
        lines.extend([f"> **诚实声明**：{disc}", ""])
    if vb := (report.get("volume_breakdown") or []):
        lines.extend(["## 多批量 BOM 与 SMT 成本核算 (Multi-Volume Cost Breakdown)", "", "| 批量 (片) | 器件小计 (CNY) | 扩展库换料费 (CNY) | 预估总价 (CNY) | 单板均价 (CNY) | 预估优化可省 (CNY) | 定价完整度 |", "|---:|---:|---:|---:|---:|---:|---:|", *(f"| {r['volume']} | ¥{r['parts_subtotal_batch_cny']:.2f} | ¥{r['extended_feeder_fee_cny']:.2f} | ¥{r['total_estimated_cny']:.2f} | ¥{r['cost_per_board_cny']:.2f} | ¥{r['estimated_savings_cny']:.2f} | {r['pricing_completeness_pct']:.1f}% |" for r in vb), ""])
    if findings := (report.get("findings") or []):
        lines.extend(["## 供应链风险清单 (Supply-Chain Findings)", "", "| 级别 | 代码 | 位号 | 料号/型号 | 摘要 | 建议 |", "|---|---|---|---|---|---|", *(f"| `{f['severity']}` | `{f['code']}` | {', '.join(f.get('designators') or [])} | {' / '.join(x for x in (f.get('lcsc_id'), f.get('mpn')) if x) or '-'} | {f['summary']} | {f['recommendation']} |" for f in findings), ""])
    if cons := (report.get("consolidation_opportunities") or []):
        lines.extend(["## 安全 BOM 无源器件合并建议 (Safe Passive Consolidation)", "", "| 类型 | 原位号 (原规格) | 目标规格/料号 | 换封装 | 可省换料费 | 说明 |", "|---|---|---|---|---:|---|", *(f"| `{c['consolidation_type']}` | {', '.join(c['source_designators'])} ({c['source_package']} {c['source_value']}) | {c['target_package']} {c['target_value']} (`{c['target_lcsc_id'] or c['target_bom_key']}`) | {'是' if c['package_change_required'] else '否'} | ¥{c['estimated_feeder_savings_cny']:.2f} | {c['summary']} |" for c in cons), ""])
    return "\n".join(lines)


__all__ = ["DIGIKEY_PRODUCT_URL", "DIGIKEY_TOKEN_URL", "MOUSER_SEARCH_URL", "audit_supply_chain", "format_supply_chain_markdown", "query_optional_external_lifecycle"]
