"""Unified Verified Parts Catalog Registry & Cross-Module Integrity Auditor.

Provides a single inspection & validation facade across ALL embedded verified
JLCPCB/LCSC catalogs in RF-Pilot:
  1. `lceda_lcsc._OFFLINE_VERIFIED_JLCPCB_CATALOG`
  2. `pdn_impedance._LCSC_DECAP_CATALOG`
  3. `supply_chain_alt._VERIFIED_XREF_DB`
  4. `supply_chain_alt._DC_BIAS_SAFE_MLCC_POOL`
  5. `power_topology.REGULATOR_CATALOG`
  6. `power_topology._JLC_BASIC_RES_0603`
  7. `interface_expansion._ESD_CATALOG` & `_ZERO_OHM_BASIC`

Guarantees LCSC IDs, MPNs, packages, values, dielectrics, voltage ratings,
part classes (`Basic Part` vs `Extended Part`), and IC pinouts can NEVER drift.
"""

from __future__ import annotations

import re
from typing import Any

from ..eda.lceda_lcsc import _OFFLINE_VERIFIED_JLCPCB_CATALOG
from ..engine.pdn_impedance import _LCSC_DECAP_CATALOG
from ..engine.supply_chain_alt import _DC_BIAS_SAFE_MLCC_POOL, _VERIFIED_XREF_DB

_LCSC_ID_RE = re.compile(r"^C\d{3,9}$")
_FAKE_LCSC_RE = re.compile(r"^C99\d{4,}$")  # 6+ digit mock placeholders (allows genuine 4-digit C9900)


def get_verified_passive_catalog() -> tuple[dict[str, Any], ...]:
    """Return the canonical offline verified JLCPCB/LCSC passive & reference catalog."""
    return _OFFLINE_VERIFIED_JLCPCB_CATALOG


def get_verified_pdn_decap_catalog() -> tuple[Any, ...]:
    """Return the canonical verified PDN MLCC decoupling catalog."""
    return _LCSC_DECAP_CATALOG


def get_verified_ic_xref_catalog() -> tuple[Any, ...]:
    """Return the canonical verified IC pinout & cross-reference database."""
    return _VERIFIED_XREF_DB


def get_verified_pinout(lcsc_id_or_mpn: str) -> dict[str, str] | None:
    """Return `{pin_number: pin_role}` for a verified LCSC discrete/IC part (e.g., C72043 -> {'1': 'K', '2': 'A'})."""
    key = (lcsc_id_or_mpn or "").strip().upper()
    if not key:
        return None
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if str(item.get("lcsc_id", "")).upper() == key or str(item.get("mpn", "")).upper() == key:
            pins = item.get("pins")
            if isinstance(pins, (list, tuple)) and pins:
                return {str(p[0]).strip(): str(p[1]).strip() for p in pins}
    for ic in _VERIFIED_XREF_DB:
        if str(ic.lcsc_id or "").upper() == key or str(ic.mpn or "").upper() == key:
            if ic.pins:
                return {str(p[0]).strip(): str(p[1]).strip() for p in ic.pins}
    return None


def _norm_pin_role(role: str) -> str:
    r = (role or "").strip().upper()
    return "BST" if r == "BOOT" else r


def _decode_eia4_ohm(mpn: str) -> float | None:
    m = re.search(r"0603WAF(\d{3})(\d)T5E", (mpn or "").upper())
    if not m:
        return None
    return float(int(m.group(1))) * (10.0 ** int(m.group(2)))


def _parse_cap_uf_from_value(val: str) -> float | None:
    s = (val or "").strip().upper().replace("Μ", "U").replace("µ", "U")
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([PNU])F", s)
    if not m:
        return None
    v = float(m.group(1))
    mult = {"P": 1e-6, "N": 1e-3, "U": 1.0}[m.group(2)]
    return v * mult


def lookup_verified_part(lcsc_id: str) -> dict[str, Any] | None:
    """Look up a verified part by LCSC `Cxxxxxx` ID across all 7 embedded catalogs."""
    key = (lcsc_id or "").strip().upper()
    if not key:
        return None
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if str(item.get("lcsc_id", "")).upper() == key:
            return {"source": "jlcpcb_passive_catalog", **dict(item)}
    for cap in _LCSC_DECAP_CATALOG:
        if str(cap.lcsc_part).upper() == key:
            return {
                "source": "pdn_decap_catalog",
                "lcsc_id": cap.lcsc_part,
                "mpn": cap.mpn,
                "value": cap.value_label,
                "package": cap.package,
                "voltage_v": float(cap.rated_v),
                "dielectric": cap.dielectric,
                "is_basic_part": True,
                "part_class": "Basic Part",
            }
    for ml_id, ml_mpn, ml_mfr, ml_pkg, ml_uf, ml_vr, ml_diel in _DC_BIAS_SAFE_MLCC_POOL:
        if ml_id.upper() == key:
            return {
                "source": "dc_bias_safe_mlcc_pool",
                "lcsc_id": ml_id,
                "mpn": ml_mpn,
                "manufacturer": ml_mfr,
                "value": f"{ml_uf:g}uF",
                "package": ml_pkg,
                "voltage_v": float(ml_vr),
                "voltage_rating": f"{ml_vr:g}V",
                "dielectric": ml_diel,
                "is_basic_part": True,
                "part_class": "Basic Part",
            }
    for ic in _VERIFIED_XREF_DB:
        if str(ic.lcsc_id).upper() == key:
            return {
                "source": "ic_xref_db",
                "lcsc_id": ic.lcsc_id,
                "mpn": ic.mpn,
                "manufacturer": ic.manufacturer,
                "package": ic.package,
                "family": ic.family,
                "part_class": ic.part_class,
                "is_basic_part": ic.part_class == "Basic Part",
                "pins": list(ic.pins),
            }

    from ..engine.interface_expansion import _ESD_CATALOG
    from ..engine.power_topology import REGULATOR_CATALOG, _JLC_BASIC_RES_0603, _fmt_ohm

    for reg in REGULATOR_CATALOG.values():
        if str(reg.lcsc_id).upper() == key:
            return {
                "source": "power_topology_regulator_catalog",
                "lcsc_id": reg.lcsc_id,
                "mpn": reg.part_number,
                "manufacturer": reg.manufacturer,
                "package": reg.package,
                "part_class": reg.part_class,
                "is_basic_part": reg.part_class == "Basic Part",
            }
    for ohms, (r_lcsc, r_mpn) in _JLC_BASIC_RES_0603.items():
        if r_lcsc.upper() == key:
            return {
                "source": "power_topology_res_0603",
                "lcsc_id": r_lcsc,
                "mpn": r_mpn,
                "manufacturer": "UNI-ROYAL",
                "value": f"{_fmt_ohm(float(ohms))}Ω" if not _fmt_ohm(float(ohms)).endswith("R") else f"{ohms}Ω",
                "package": "0603",
                "part_class": "Basic Part",
                "is_basic_part": True,
            }
    for esd in _ESD_CATALOG.values():
        if str(esd.get("lcsc_id", "")).upper() == key:
            return {
                "source": "interface_esd_catalog",
                "lcsc_id": esd["lcsc_id"],
                "mpn": esd["mpn"],
                "package": esd["package"],
                "part_class": esd.get("part_class", "Basic Part"),
                "is_basic_part": esd.get("part_class") == "Basic Part",
            }
    return None


def _check_lcsc_id(lid: str, label: str, errors: list[str]) -> bool:
    if not _LCSC_ID_RE.fullmatch(lid) or _FAKE_LCSC_RE.fullmatch(lid):
        errors.append(f"{label}: invalid or placeholder LCSC ID {lid!r}")
        return False
    return True


def audit_parts_catalog_integrity() -> list[str]:
    """Audit all 7 embedded LCSC/JLCPCB part tables for drift, collisions, fake IDs & pinout bugs."""
    errors: list[str] = []

    # 1. Main JLCPCB verified passive catalog
    by_lcsc_main: dict[str, dict[str, Any]] = {}
    for idx, item in enumerate(_OFFLINE_VERIFIED_JLCPCB_CATALOG):
        lid = str(item.get("lcsc_id") or "").strip().upper()
        if not _check_lcsc_id(lid, f"main_catalog[{idx}]", errors):
            continue
        if lid in by_lcsc_main:
            errors.append(f"main_catalog: duplicate LCSC ID {lid}")
        by_lcsc_main[lid] = item
        if not str(item.get("mpn") or "").strip():
            errors.append(f"main_catalog[{lid}]: empty MPN")
        if not str(item.get("package") or "").strip():
            errors.append(f"main_catalog[{lid}]: empty package")
        if not str(item.get("value") or "").strip():
            errors.append(f"main_catalog[{lid}]: empty value")
        if float(item.get("price_usd", 0.0) or 0.0) <= 0.0:
            errors.append(f"main_catalog[{lid}]: non-positive price_usd")
        if int(item.get("stock", 0) or 0) <= 0:
            errors.append(f"main_catalog[{lid}]: non-positive stock")
        raw_pins = item.get("pins")
        if raw_pins is not None:
            if not isinstance(raw_pins, (list, tuple)) or not raw_pins:
                errors.append(f"main_catalog[{lid}]: invalid pins metadata")
            else:
                p_nums = [str(p[0]).strip() for p in raw_pins]
                if len(p_nums) != len(set(p_nums)) or any(not pn for pn in p_nums):
                    errors.append(f"main_catalog[{lid}]: duplicate/blank pin numbers {p_nums}")
                if any(not str(p[1]).strip() for p in raw_pins):
                    errors.append(f"main_catalog[{lid}]: blank pin role in {raw_pins}")

    # 2. PDN decoupling catalog cross-checked against main catalog
    seen_pdn: set[str] = set()
    for cap in _LCSC_DECAP_CATALOG:
        lid = str(cap.lcsc_part or "").strip().upper()
        if not _check_lcsc_id(lid, "pdn_catalog", errors):
            continue
        if lid in seen_pdn:
            errors.append(f"pdn_catalog: duplicate LCSC ID {lid}")
        seen_pdn.add(lid)
        if cap.c_nom_f <= 0.0 or cap.rated_v <= 0.0:
            errors.append(f"pdn_catalog[{lid}]: non-positive capacitance or rated voltage")
        if lid in by_lcsc_main:
            m = by_lcsc_main[lid]
            if str(cap.package).upper() != str(m.get("package", "")).upper():
                errors.append(f"drift[{lid}]: pdn package={cap.package} != main package={m.get('package')}")
            if abs(float(cap.rated_v) - float(m.get("voltage_v") or 0.0)) > 1e-6:
                errors.append(f"drift[{lid}]: pdn rated_v={cap.rated_v} != main voltage_v={m.get('voltage_v')}")
            if str(cap.dielectric).upper() != str(m.get("dielectric", "")).upper():
                errors.append(f"drift[{lid}]: pdn dielectric={cap.dielectric} != main dielectric={m.get('dielectric')}")
            if str(cap.mpn).upper() != str(m.get("mpn", "")).upper():
                errors.append(f"drift[{lid}]: pdn mpn={cap.mpn} != main mpn={m.get('mpn')}")
            m_uf = _parse_cap_uf_from_value(str(m.get("value") or ""))
            if m_uf is not None and abs(cap.c_nom_f * 1e6 - m_uf) / max(m_uf, 1e-9) > 1e-3:
                errors.append(f"drift[{lid}]: pdn c_nom_uf={cap.c_nom_f * 1e6:g} != main value={m.get('value')}")
            if not bool(m.get("is_basic_part")):
                errors.append(f"drift[{lid}]: pdn catalog assumes Basic Part but main has is_basic_part={m.get('is_basic_part')}")

    # 3. DC-bias safe MLCC pool cross-checked against main catalog
    seen_dc_mlcc: set[str] = set()
    for lid_raw, mpn, mfr, pkg, nom_uf, vr, diel in _DC_BIAS_SAFE_MLCC_POOL:
        lid = lid_raw.strip().upper()
        if not _check_lcsc_id(lid, "dc_bias_mlcc_pool", errors):
            continue
        if lid in seen_dc_mlcc:
            errors.append(f"dc_bias_mlcc_pool: duplicate LCSC ID {lid}")
        seen_dc_mlcc.add(lid)
        if not mfr.strip() or nom_uf <= 0.0 or vr <= 0.0:
            errors.append(f"dc_bias_mlcc_pool[{lid}]: invalid manufacturer/capacitance/voltage")
        if lid in by_lcsc_main:
            m = by_lcsc_main[lid]
            if pkg.upper() != str(m.get("package", "")).upper():
                errors.append(f"drift[{lid}]: dc_bias_pool pkg={pkg} != main pkg={m.get('package')}")
            if mpn.upper() != str(m.get("mpn", "")).upper():
                errors.append(f"drift[{lid}]: dc_bias_pool mpn={mpn} != main mpn={m.get('mpn')}")
            if abs(float(vr) - float(m.get("voltage_v") or 0.0)) > 1e-6:
                errors.append(f"drift[{lid}]: dc_bias_pool vr={vr} != main vr={m.get('voltage_v')}")
            if diel.upper() != str(m.get("dielectric", "")).upper():
                errors.append(f"drift[{lid}]: dc_bias_pool diel={diel} != main diel={m.get('dielectric')}")
            m_uf = _parse_cap_uf_from_value(str(m.get("value") or ""))
            if m_uf is not None and abs(nom_uf - m_uf) / max(m_uf, 1e-9) > 1e-3:
                errors.append(f"drift[{lid}]: dc_bias_pool nom_uf={nom_uf} != main value={m.get('value')}")
            if not bool(m.get("is_basic_part")):
                errors.append(f"drift[{lid}]: dc_bias_pool assumes Basic Part but main has is_basic_part={m.get('is_basic_part')}")

    # 4. IC Cross-Reference DB integrity
    seen_mpns: set[str] = set()
    by_lcsc_xref: dict[str, Any] = {}
    for ic in _VERIFIED_XREF_DB:
        mpn_u = str(ic.mpn or "").strip().upper()
        if not mpn_u:
            errors.append("xref_db: entry with empty MPN")
            continue
        if mpn_u in seen_mpns:
            errors.append(f"xref_db: duplicate MPN {mpn_u}")
        seen_mpns.add(mpn_u)
        lid = str(ic.lcsc_id or "").strip().upper()
        if lid:
            if _check_lcsc_id(lid, f"xref_db[{mpn_u}]", errors):
                if lid in by_lcsc_xref:
                    errors.append(f"xref_db: duplicate LCSC ID {lid}")
                by_lcsc_xref[lid] = ic
        if ic.vin_min_v is not None and ic.vin_max_v is not None and ic.vin_min_v > ic.vin_max_v:
            errors.append(f"xref_db[{mpn_u}]: vin_min_v ({ic.vin_min_v}) > vin_max_v ({ic.vin_max_v})")
        if ic.pins:
            pin_nums = [str(p[0]).strip() for p in ic.pins]
            if len(pin_nums) != len(set(pin_nums)):
                errors.append(f"xref_db[{mpn_u}]: duplicate pin numbers {pin_nums}")
            if any(not str(p[1]).strip() for p in ic.pins):
                errors.append(f"xref_db[{mpn_u}]: blank pin function name in pinout")
        if lid and lid in by_lcsc_main:
            m = by_lcsc_main[lid]
            if str(ic.package).upper() != str(m.get("package", "")).upper():
                errors.append(f"drift[{lid}]: xref package={ic.package} != main package={m.get('package')}")
            main_is_basic = bool(m.get("is_basic_part"))
            xref_is_basic = ic.part_class == "Basic Part"
            if main_is_basic != xref_is_basic:
                errors.append(f"drift[{lid}]: xref part_class={ic.part_class} != main is_basic_part={main_is_basic}")

    # 5. Power topology regulator catalog + 0603 E24 resistor table
    from ..engine.power_topology import REGULATOR_CATALOG, _JLC_BASIC_RES_0603

    for reg_key, reg in REGULATOR_CATALOG.items():
        lid = str(reg.lcsc_id or "").strip().upper()
        if not _check_lcsc_id(lid, f"power_topology.REGULATOR_CATALOG[{reg_key}]", errors):
            continue
        if lid in by_lcsc_xref:
            xc = by_lcsc_xref[lid]
            if str(reg.package).upper() != str(xc.package).upper():
                errors.append(f"drift[{lid}]: regulator package={reg.package} != xref package={xc.package}")
            if str(reg.part_class).upper() != str(xc.part_class).upper():
                errors.append(f"drift[{lid}]: regulator part_class={reg.part_class} != xref part_class={xc.part_class}")
            if reg.vref_v is not None and xc.vref_v is not None and abs(float(reg.vref_v) - float(xc.vref_v)) > 1e-4:
                errors.append(f"drift[{lid}]: regulator vref_v={reg.vref_v} != xref vref_v={xc.vref_v}")
            if reg.f_sw_khz > 0.0 and xc.fsw_khz is not None and abs(float(reg.f_sw_khz) - float(xc.fsw_khz)) > 1e-3:
                errors.append(f"drift[{lid}]: regulator f_sw_khz={reg.f_sw_khz} != xref fsw_khz={xc.fsw_khz}")
            if reg.pins and xc.pins:
                reg_pins_n = {str(k).strip(): _norm_pin_role(v) for k, v in reg.pins.items()}
                xc_pins_n = {str(k).strip(): _norm_pin_role(v) for k, v in xc.pins}
                if reg_pins_n != xc_pins_n:
                    errors.append(f"drift[{lid}]: regulator pins={reg_pins_n} != xref pins={xc_pins_n}")
        if lid in by_lcsc_main:
            m = by_lcsc_main[lid]
            if str(reg.package).upper() != str(m.get("package", "")).upper():
                errors.append(f"drift[{lid}]: regulator package={reg.package} != main package={m.get('package')}")

    seen_res0603: dict[str, int] = {}
    for ohms, (r_lcsc, r_mpn) in _JLC_BASIC_RES_0603.items():
        lid = r_lcsc.strip().upper()
        if not _check_lcsc_id(lid, f"power_topology._JLC_BASIC_RES_0603[{ohms}]", errors):
            continue
        if lid in seen_res0603:
            errors.append(f"power_topology._JLC_BASIC_RES_0603: duplicate LCSC ID {lid} for {seen_res0603[lid]}Ω and {ohms}Ω")
        seen_res0603[lid] = ohms
        eia_ohms = _decode_eia4_ohm(r_mpn)
        if eia_ohms is not None and abs(eia_ohms - float(ohms)) > 1e-3:
            errors.append(f"power_topology._JLC_BASIC_RES_0603[{ohms}Ω]: EIA MPN {r_mpn} decodes to {eia_ohms:g}Ω")
        if lid in by_lcsc_main:
            m = by_lcsc_main[lid]
            if str(m.get("mpn", "")).upper() != r_mpn.strip().upper():
                errors.append(
                    f"drift[{lid}]: power_topology res_0603[{ohms}Ω] mpn={r_mpn} != main catalog mpn={m.get('mpn')} ({m.get('value')})"
                )
            if str(m.get("package", "")).upper() != "0603":
                errors.append(f"drift[{lid}]: power_topology res_0603 package mismatch vs main={m.get('package')}")

    # 6. Interface expansion 0-ohm jumpers & ESD catalog cross-checked against main + xref
    from ..engine.interface_expansion import _ESD_CATALOG, _ZERO_OHM_BASIC

    for pkg_k, (z_lcsc, z_mpn) in _ZERO_OHM_BASIC.items():
        lid = z_lcsc.strip().upper()
        if lid not in by_lcsc_main:
            errors.append(f"interface_expansion._ZERO_OHM_BASIC[{pkg_k}]: {lid} missing in main catalog")
        else:
            m = by_lcsc_main[lid]
            if str(m.get("package", "")).upper() != pkg_k.upper():
                errors.append(f"drift[{lid}]: _ZERO_OHM_BASIC pkg={pkg_k} != main pkg={m.get('package')}")
            if str(m.get("mpn", "")).upper() != z_mpn.upper():
                errors.append(f"drift[{lid}]: _ZERO_OHM_BASIC mpn={z_mpn} != main mpn={m.get('mpn')}")

    for esd_key, esd in _ESD_CATALOG.items():
        lid = str(esd.get("lcsc_id") or "").strip().upper()
        if not _check_lcsc_id(lid, f"interface_expansion._ESD_CATALOG[{esd_key}]", errors):
            continue
        if lid in by_lcsc_xref:
            xc = by_lcsc_xref[lid]
            if str(esd.get("package", "")).upper() != str(xc.package).upper():
                errors.append(f"drift[{lid}]: _ESD_CATALOG[{esd_key}] pkg={esd.get('package')} != xref pkg={xc.package}")
            if re.sub(r"[^A-Z0-9]", "", str(esd.get("mpn", "")).upper()) not in re.sub(r"[^A-Z0-9]", "", str(xc.mpn).upper()) and re.sub(r"[^A-Z0-9]", "", str(xc.mpn).upper()) not in re.sub(r"[^A-Z0-9]", "", str(esd.get("mpn", "")).upper()):
                errors.append(f"drift[{lid}]: _ESD_CATALOG[{esd_key}] mpn={esd.get('mpn')} != xref mpn={xc.mpn}")

    return errors
