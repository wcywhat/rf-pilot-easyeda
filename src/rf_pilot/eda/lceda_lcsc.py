"""LCSC Mall live System Library search, PDF datasheet fetcher & verified offline catalog.

Split out of `eda/lceda_cli.py`.
"""

from __future__ import annotations

import json
import logging
import subprocess
import re
from pathlib import Path
from typing import Any

logger = logging.getLogger(__name__)


class _LcedaLcscMixin:
    """Mixin providing live EasyEDA System Library search and LCSC datasheet fetching."""

    def search_lcsc_devices(
        self,
        keyword: str = "",
        value: str = "",
        package: str = "",
        min_voltage_v: float | None = None,
        prefer_basic: bool = True,
        limit: int = 8,
        session_id: str | None = None,
    ) -> dict[str, Any]:
        """Query official EasyEDA LCSC System Library for real C-number parts (Basic Part prioritized)."""
        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError("No alive EasyEDA session available for live LCSC library search")

        sid = str(chosen["sessionId"])
        req_obj = {
            "keyword": keyword.strip(),
            "value": value.strip(),
            "package": package.strip(),
            "pageSize": max(25, limit * 5),
        }
        js = f"""
        const req = {json.dumps(req_obj, ensure_ascii=False)};
        const sysId = await eda.lib_LibrariesList.getSystemLibraryUuid();
        let rawItems = [];
        if (req.package || req.value) {{
          const props = {{}};
          if (req.package) props.supplierFootprint = req.package;
          if (req.value) props.value = req.value;
          try {{
            const byProp = await eda.lib_Device.searchByProperties(props, sysId, undefined, undefined, req.pageSize, 1);
            if (Array.isArray(byProp)) rawItems.push(...byProp);
          }} catch (e) {{}}
        }}
        if (rawItems.length < 6 || req.keyword) {{
          const kw = [req.keyword, req.value, req.package].filter(Boolean).join(' ').trim();
          if (kw) {{
            try {{
              const byKw = await eda.lib_Device.search(kw, sysId, undefined, undefined, req.pageSize, 1);
              if (Array.isArray(byKw)) rawItems.push(...byKw);
            }} catch (e) {{}}
          }}
        }}
        return {{ ok: true, sysId, items: rawItems }};
        """
        res = self.invoke(sid, js, timeout=30)
        val = res.get("value") or {}
        raw_items = val.get("items") or []

        seen_c: set[str] = set()
        candidates: list[dict[str, Any]] = []
        for it in raw_items:
            if not isinstance(it, dict):
                continue
            op = it.get("otherProperty") if isinstance(it.get("otherProperty"), dict) else {}
            c_id = str(it.get("supplierId") or op.get("Supplier Part") or "").strip()
            # Filter out empty IDs and C99* community pseudo-numbers
            if not re.match(r"^C[1-8]\d{1,8}$", c_id):
                continue
            if c_id in seen_c:
                continue
            seen_c.add(c_id)

            v_str = str(op.get("Voltage Rating") or op.get("Voltage - Supply") or "").strip()
            parsed_v: float | None = None
            vm = re.search(r"(\d+(?:\.\d+)?)\s*V\b", v_str, re.IGNORECASE)
            if vm:
                parsed_v = float(vm.group(1))
            elif min_voltage_v is not None:
                # Also try extracting voltage from description/Supplier Footprint like "10uF/25V"
                alt_s = f"{it.get('name', '')} {op.get('Supplier Footprint', '')} {op.get('Description', '')}"
                vm2 = re.search(r"(\d+(?:\.\d+)?)\s*V\b", alt_s, re.IGNORECASE)
                if vm2:
                    parsed_v = float(vm2.group(1))

            if min_voltage_v is not None:
                if parsed_v is None or parsed_v + 1e-6 < min_voltage_v:
                    continue

            fp_label = str(
                op.get("Supplier Footprint") or it.get("footprintName") or (it.get("footprint") or {}).get("name") or ""
            ).strip()
            if package and package.upper() not in fp_label.upper() and package.upper() not in str(it.get("name", "")).upper():
                continue

            part_cls = str(op.get("JLCPCB Part Class") or "Extended Part").strip()
            val_label = str(
                op.get("Value")
                or op.get("Capacitance")
                or op.get("Resistance")
                or op.get("Inductance")
                or value
            ).strip()
            candidates.append(
                {
                    "lcsc_id": c_id,
                    "mpn": str(op.get("Manufacturer Part") or it.get("name") or "").strip(),
                    "manufacturer": str(op.get("Manufacturer") or it.get("manufacturer") or "").strip(),
                    "package": fp_label,
                    "value": val_label,
                    "voltage_rating": v_str or (f"{parsed_v:g}V" if parsed_v else ""),
                    "voltage_v": parsed_v,
                    "jlcpcb_part_class": part_cls,
                    "is_basic_part": part_cls.lower().startswith("basic"),
                    "datasheet_url": str(op.get("Datasheet") or "").strip(),
                    "description": str(op.get("Description") or it.get("description") or "").strip(),
                }
            )

        if prefer_basic:
            candidates.sort(key=lambda x: (0 if x["is_basic_part"] else 1, len(x["lcsc_id"])))
        return {
            "ok": True,
            "source": "live_easyeda_lcsc_library",
            "session_id": sid,
            "query": {"keyword": keyword, "value": value, "package": package, "min_voltage_v": min_voltage_v},
            "total_matched": len(candidates),
            "candidates": candidates[: max(1, limit)],
        }

    def fetch_lcsc_catalog_metadata(
        self,
        lcsc_ids: list[str],
        *,
        session_id: str | None = None,
        fallback_project: str | Path | None = None,
    ) -> dict[str, dict[str, Any]]:
        """Batch-fetch official LCSC System Library `source` and `otherProperty` metadata (read-only)."""
        clean_ids: list[str] = []
        seen: set[str] = set()
        for cid in lcsc_ids:
            u = str(cid or "").strip().upper()
            if re.fullmatch(r"C\d{3,10}", u) and u not in seen:
                seen.add(u)
                clean_ids.append(u)
        if not clean_ids:
            return {}

        chosen = self._pick_alive_session(session_id)
        opened_headless = False
        sid = str(chosen["sessionId"]) if chosen is not None else ""
        if not sid and fallback_project is not None:
            sid = self.open_project(fallback_project, headless=True)
            opened_headless = True
        if not sid:
            return {}

        out: dict[str, dict[str, Any]] = {}
        try:
            for i in range(0, len(clean_ids), 10):
                batch = clean_ids[i : i + 10]
                js = f"""
                const ids = {json.dumps(batch)};
                let items = [];
                try {{
                  if (eda.lib_Device && eda.lib_Device.getByLcscIds) {{
                    const res = await Promise.race([
                      eda.lib_Device.getByLcscIds(ids),
                      new Promise(r => setTimeout(() => r([]), 15000)),
                    ]);
                    if (Array.isArray(res)) items = res;
                  }}
                }} catch (e) {{ items = []; }}
                const got = new Set(items.map(d => String((d && (d.supplierId || (d.otherProperty && d.otherProperty['Supplier Part']))) || '').toUpperCase()));
                for (const id of ids) {{
                  if (got.has(id.toUpperCase())) continue;
                  try {{
                    if (eda.lib_Device && eda.lib_Device.getByLcscIds) {{
                      const r1 = await Promise.race([eda.lib_Device.getByLcscIds([id]), new Promise(r => setTimeout(() => r([]), 8000))]);
                      if (Array.isArray(r1) && r1.length) items.push(...r1);
                    }}
                  }} catch (e) {{}}
                }}
                return items.map(d => ({{
                  uuid: d && d.uuid ? String(d.uuid) : '',
                  libraryUuid: d && d.libraryUuid ? String(d.libraryUuid) : '',
                  name: d && d.name ? String(d.name) : '',
                  supplierId: d && d.supplierId ? String(d.supplierId) : '',
                  description: d && d.description ? String(d.description) : '',
                  otherProperty: (d && d.otherProperty && typeof d.otherProperty === 'object') ? d.otherProperty : {{}},
                }}));
                """
                inv = self.invoke(sid, js, timeout=20)
                for row in (inv.get("value") or []):
                    if not isinstance(row, dict):
                        continue
                    op = row.get("otherProperty") if isinstance(row.get("otherProperty"), dict) else {}
                    cid = str(row.get("supplierId") or op.get("Supplier Part") or "").strip().upper()
                    if not cid:
                        continue
                    duuid = str(row.get("uuid") or "").strip()
                    luuid = str(row.get("libraryUuid") or "").strip()
                    src = f"{duuid}|{luuid}" if (duuid and luuid) else ""
                    out[cid] = {
                        "lcsc_id": cid,
                        "source": src,
                        "title": str(row.get("name") or op.get("Manufacturer Part") or "").strip(),
                        "description": str(row.get("description") or "").strip(),
                        "otherProperty": dict(op),
                    }
        finally:
            if opened_headless and sid:
                self.close_session(sid, destroy=True)
        return out

    def fetch_lcsc_device_and_datasheet(
        self,
        query_or_lcsc_id: str,
        *,
        cache_dir: str | Path = "output/datasheet_cache",
        download_pdf: bool = True,
        session_id: str | None = None,
    ) -> dict[str, Any]:
        """Query EasyEDA System Library for a chip/part, extract its full symbol pin table, and auto-fetch its official LCSC PDF datasheet."""
        import urllib.request
        from ..eprj3.parser import parse_epcb2_line

        q = str(query_or_lcsc_id or "").strip()
        if not q:
            raise ValueError("query_or_lcsc_id 不能为空")

        chosen = self._pick_alive_session(session_id)
        if chosen is None:
            raise RuntimeError(
                "未检测到正在运行的嘉立创EDA客户端会话。请先打开嘉立创EDA专业版，或直接提供本地 PDF/MD 数据手册路径。"
            )
        sid = str(chosen["sessionId"])
        is_lcsc_id = bool(re.fullmatch(r"C\d{3,10}", q, re.IGNORECASE))

        js_search = f"""
        const q = {json.dumps(q, ensure_ascii=False)};
        const isLcsc = {json.dumps(is_lcsc_id)};
        let items = [];
        for (let _qTry = 0; _qTry < 3; _qTry++) {{
          if (_qTry > 0) await new Promise(r => setTimeout(r, 900));
          try {{
            if (isLcsc && eda.lib_Device && eda.lib_Device.getByLcscIds) {{
              items = (await eda.lib_Device.getByLcscIds([q.toUpperCase()])) || [];
            }}
          }} catch (e) {{ items = []; }}
          if (!Array.isArray(items) || items.length === 0) {{
            try {{
              items = (await eda.lib_Device.search(q, undefined, undefined, undefined, 12, 1)) || [];
            }} catch (e) {{ items = []; }}
          }}
          if (Array.isArray(items) && items.length > 0) break;
        }}
        if (!Array.isArray(items) || items.length === 0) {{
          return {{ ok: false, error: '在嘉立创系统库中未找到匹配器件: ' + q }};
        }}

        const qUp = q.toUpperCase();
        const isDevBoardQuery = /BOARD|LITE|DEV|KIT|EVB|开发板|核心板/.test(qUp);
        const scoreItem = (it) => {{
          const op = (it && it.otherProperty) || {{}};
          const mpn = String(op['Manufacturer Part'] || it.manufacturerId || it.name || '').trim().toUpperCase();
          const cid = String(it.supplierId || op['Supplier Part'] || '').trim().toUpperCase();
          const clsStr = JSON.stringify(it.classification || '');
          const isDevBoard = /开发板|开发工具/.test(clsStr);
          let sc = 0;
          if (cid === qUp || mpn === qUp) sc += 100;
          else if (mpn.startsWith(qUp)) sc += 60;
          else if (mpn.includes(qUp)) sc += 30;
          if (isDevBoard && !isDevBoardQuery) sc -= 80;
          if (op['Datasheet']) sc += 15;
          if (it.symbolUuid) sc += 10;
          if (/^C99/.test(cid)) sc -= 50;
          return sc;
        }};
        items.sort((a, b) => scoreItem(b) - scoreItem(a));
        const best = items[0];
        const op = (best && best.otherProperty) || {{}};

        let symSrc = '';
        const symUuid = best.symbolUuid || (best.symbol && best.symbol.uuid) || op['Symbol'] || '';
        let libUuid = best.libraryUuid || (best.symbol && best.symbol.libraryUuid) || '';
        if (!libUuid && eda.lib_LibrariesList && eda.lib_LibrariesList.getSystemLibraryUuid) {{
          try {{ libUuid = (await eda.lib_LibrariesList.getSystemLibraryUuid()) || ''; }} catch (e) {{}}
        }}
        if (symUuid && eda.lib_Symbol && eda.lib_Symbol.getDocumentSource) {{
          for (let _sTry = 0; _sTry < 4; _sTry++) {{
            if (_sTry > 0) await new Promise(r => setTimeout(r, 800));
            try {{
              const _symRes = await Promise.race([
                eda.lib_Symbol.getDocumentSource(symUuid, libUuid || undefined),
                new Promise(r => setTimeout(() => r(''), 15000)),
              ]);
              symSrc = (typeof _symRes === 'string') ? _symRes : '';
            }} catch (e) {{ symSrc = ''; }}
            if (typeof symSrc === 'string' && symSrc.includes('ATTR')) break;
          }}
        }}

        const dsUrl = String(op['Datasheet'] || '').trim();
        let pdfUrl = '';
        let dsHttpStatus = null;
        if ({json.dumps(bool(download_pdf))} && dsUrl) {{
          if (/\\.pdf(\\?|$)/i.test(dsUrl)) {{
            pdfUrl = dsUrl;
            dsHttpStatus = 200;
          }} else if (eda.sys_ClientUrl && eda.sys_ClientUrl.request) {{
            try {{
              const resp = await eda.sys_ClientUrl.request(dsUrl, 'GET');
              dsHttpStatus = resp ? Number(resp.status || 0) : 0;
              if (resp && resp.text && dsHttpStatus === 200) {{
                const htmlTxt = await resp.text();
                const m = htmlTxt.match(/https?:\\/\\/[^\\s'"<>]+?\\.pdf(?:\\?[^\\s'"<>]*)?/gi) || [];
                const uniq = Array.from(new Set(m));
                const pref = uniq.find(u => /atta\\.szlcsc\\.com|datasheet|pdf\\/source/i.test(u)) || uniq[0] || '';
                pdfUrl = pref;
              }}
            }} catch (e) {{
              dsHttpStatus = -1;
            }}
          }}
        }}

        return {{
          ok: true,
          device: {{
            uuid: best.uuid || '',
            libraryUuid: best.libraryUuid || '',
            name: best.name || '',
            mpn: String(op['Manufacturer Part'] || best.manufacturerId || best.name || '').trim(),
            lcsc_id: String(best.supplierId || op['Supplier Part'] || '').trim().toUpperCase(),
            manufacturer: String(op['Manufacturer'] || best.manufacturer || '').trim(),
            package: String(op['Supplier Footprint'] || best.footprintName || (best.footprint && best.footprint.name) || '').trim(),
            jlcpcb_part_class: String(op['JLCPCB Part Class'] || 'Extended Part').trim(),
            classification: best.classification || [],
            description: String(op['Description'] || best.description || '').trim(),
            datasheet_page_url: dsUrl,
            other_property: op,
          }},
          symSrc,
          pdfUrl,
          dsHttpStatus,
        }};
        """
        inv = self.invoke(sid, js_search, timeout=75)
        val = inv.get("value") or {}
        if not inv.get("ok") or not val.get("ok"):
            raise RuntimeError(str(val.get("error") or inv.get("error") or f"查询嘉立创系统库失败: {q}"))

        dev = val["device"]
        sym_src = str(val.get("symSrc") or "")
        # Extract real symbol pins from V3 SYMBOL source
        pin_attrs: dict[str, dict[str, str]] = {}
        for raw_ln in sym_src.splitlines():
            parsed = parse_epcb2_line(raw_ln)
            if parsed is None:
                continue
            outer, inner = parsed
            if outer.get("type") == "ATTR" and isinstance(inner, dict):
                pid = str(inner.get("parentId") or "")
                k = str(inner.get("key") or "")
                if pid and k in ("Number", "Name", "Pin Number", "Pin Name", "Pin Type"):
                    pin_attrs.setdefault(pid, {})[k] = str(inner.get("value") or "").strip()

        symbol_pins: list[dict[str, str]] = []
        seen_pnums: set[str] = set()
        for attr_map in pin_attrs.values():
            pnum = attr_map.get("Pin Number") or attr_map.get("Number") or ""
            pname = attr_map.get("Pin Name") or attr_map.get("Name") or ""
            ptype = attr_map.get("Pin Type") or ""
            if pnum and pnum not in seen_pnums:
                seen_pnums.add(pnum)
                symbol_pins.append({"pin_number": pnum, "pin_name": pname, "pin_type": ptype})
        symbol_pins.sort(key=lambda x: (int(x["pin_number"]) if x["pin_number"].isdigit() else 999999, x["pin_number"]))

        pdf_url = str(val.get("pdfUrl") or "").strip()
        downloaded_pdf_path = ""
        pdf_download_status = "skipped"
        if download_pdf:
            cdir = Path(cache_dir)
            cdir.mkdir(parents=True, exist_ok=True)
            safe_mpn = re.sub(r"[^A-Za-z0-9_.\-]+", "_", dev.get("mpn") or q)[:64]
            safe_cid = re.sub(r"[^A-Za-z0-9]+", "", dev.get("lcsc_id") or "")
            fname = f"{safe_mpn}_{safe_cid}.pdf" if safe_cid else f"{safe_mpn}.pdf"
            cached_pdf = cdir / fname
            if cached_pdf.is_file() and cached_pdf.stat().st_size > 1024 and cached_pdf.read_bytes()[:5] == b"%PDF-":
                downloaded_pdf_path = str(cached_pdf)
                pdf_download_status = "cached"
            elif pdf_url:
                try:
                    req = urllib.request.Request(pdf_url, headers={"User-Agent": "Mozilla/5.0"})
                    with urllib.request.urlopen(req, timeout=35) as resp:
                        pdf_bytes = resp.read()
                    if len(pdf_bytes) > 1024 and pdf_bytes[:5] == b"%PDF-":
                        cached_pdf.write_bytes(pdf_bytes)
                        downloaded_pdf_path = str(cached_pdf)
                        pdf_download_status = "downloaded"
                    else:
                        pdf_download_status = "non_pdf_response"
                except Exception as exc:
                    pdf_download_status = f"download_failed:{type(exc).__name__}"
            else:
                pdf_download_status = "no_pdf_url_found"

        return {
            "ok": True,
            "source": "live_easyeda_lcsc_library",
            "session_id": sid,
            "device": dev,
            "symbol_pin_count": len(symbol_pins),
            "symbol_pins": symbol_pins,
            "datasheet_page_url": dev.get("datasheet_page_url") or "",
            "pdf_url": pdf_url,
            "downloaded_pdf_path": downloaded_pdf_path,
            "pdf_download_status": pdf_download_status,
        }


_OFFLINE_VERIFIED_JLCPCB_CATALOG: tuple[dict[str, Any], ...] = (
    # --- Capacitors (0402 / 0603 / 0805 / 1206) ---
    {"lcsc_id": "C32949", "mpn": "CL05C100JB5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "10pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0018, "description": "0402 10pF 50V C0G ±5% 晶振负载/射频电容 (SMT基础库)"},
    {"lcsc_id": "C1547", "mpn": "0402CG120J500NT", "manufacturer": "FH", "package": "0402", "value": "12pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 280000, "price_usd": 0.0015, "description": "0402 12pF 50V C0G ±5% 晶振负载/射频隔直电容 (SMT基础库)"},
    {"lcsc_id": "C1554", "mpn": "0402CG200J500NT", "manufacturer": "FH", "package": "0402", "value": "20pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 260000, "price_usd": 0.0015, "description": "0402 20pF 50V C0G ±5% 晶振负载/射频匹配电容 (SMT基础库)"},
    {"lcsc_id": "C1555", "mpn": "0402CG220J500NT", "manufacturer": "FH", "package": "0402", "value": "22pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0015, "description": "0402 22pF 50V C0G ±5% 晶振负载电容 (SMT基础库)"},
    {"lcsc_id": "C1523", "mpn": "0402B102K500NT", "manufacturer": "FH", "package": "0402", "value": "1nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0012, "description": "0402 1nF 50V X7R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C1525", "mpn": "CL05B104KO5NNNC", "manufacturer": "Samsung", "package": "0402", "value": "100nF", "voltage_rating": "16V", "voltage_v": 16.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1850000, "price_usd": 0.0014, "description": "0402 100nF 16V X7R ±10% 高频退耦电容 (SMT基础库)"},
    {"lcsc_id": "C307331", "mpn": "CL05B104KB54PNC", "manufacturer": "Samsung", "package": "0402", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 620000, "price_usd": 0.0022, "description": "0402 100nF 50V X7R ±10% 高耐压退耦电容 (SMT基础库)"},
    {"lcsc_id": "C52923", "mpn": "CL05A105KA5NQNC", "manufacturer": "Samsung", "package": "0402", "value": "1uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 740000, "price_usd": 0.0026, "description": "0402 1uF 25V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C23733", "mpn": "CL05A475MP5NRNC", "manufacturer": "Samsung", "package": "0402", "value": "4.7uF", "voltage_rating": "10V", "voltage_v": 10.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 310000, "price_usd": 0.0042, "description": "0402 4.7uF 10V X5R ±20% MLCC (SMT基础库)"},
    {"lcsc_id": "C15525", "mpn": "CL05A106MQ5NUNC", "manufacturer": "Samsung", "package": "0402", "value": "10uF", "voltage_rating": "6.3V", "voltage_v": 6.3, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 290000, "price_usd": 0.0055, "description": "0402 10uF 6.3V X5R ±20% MLCC (SMT基础库)"},
    {"lcsc_id": "C1634", "mpn": "CL10C100JB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "10pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 240000, "price_usd": 0.0021, "description": "0603 10pF 50V C0G ±5% 晶振负载电容 (SMT基础库)"},
    {"lcsc_id": "C1653", "mpn": "CL10C220JB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "22pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 320000, "price_usd": 0.0021, "description": "0603 22pF 50V C0G ±5% 晶振负载电容 (SMT基础库)"},
    {"lcsc_id": "C14663", "mpn": "CC0603KRX7R9BB104", "manufacturer": "YAGEO", "package": "0603", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 2100000, "price_usd": 0.0020, "description": "0603 100nF 50V X7R ±10% 高频退耦/缝合电容 (SMT基础库)"},
    {"lcsc_id": "C15849", "mpn": "CL10A105KB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "1uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 680000, "price_usd": 0.0038, "description": "0603 1uF 50V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C23630", "mpn": "CL10A225KO8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "2.2uF", "voltage_rating": "16V", "voltage_v": 16.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 410000, "price_usd": 0.0039, "description": "0603 2.2uF 16V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C19666", "mpn": "CL10A475KO8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "4.7uF", "voltage_rating": "16V", "voltage_v": 16.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 520000, "price_usd": 0.0052, "description": "0603 4.7uF 16V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C19702", "mpn": "CL10A106KP8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "10uF", "voltage_rating": "10V", "voltage_v": 10.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 890000, "price_usd": 0.0061, "description": "0603 10uF 10V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C96446", "mpn": "CL10A106MA8NRNC", "manufacturer": "Samsung", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 460000, "price_usd": 0.0088, "description": "0603 10uF 25V X5R ±20% MLCC (嘉立创SMT基础库)"},
    {"lcsc_id": "C49678", "mpn": "CC0805KRX7R9BB104", "manufacturer": "YAGEO", "package": "0805", "value": "100nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 350000, "price_usd": 0.0031, "description": "0805 100nF 50V X7R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C28323", "mpn": "CL21B105KBFNNNE", "manufacturer": "Samsung", "package": "0805", "value": "1uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 310000, "price_usd": 0.0068, "description": "0805 1uF 50V X7R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C1779", "mpn": "CL21A475KAQNNNE", "manufacturer": "Samsung", "package": "0805", "value": "4.7uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 430000, "price_usd": 0.0079, "description": "0805 4.7uF 25V X5R ±10% MLCC (SMT基础库)"},
    {"lcsc_id": "C15850", "mpn": "CL21A106KAYNNNE", "manufacturer": "Samsung", "package": "0805", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 950000, "price_usd": 0.0095, "description": "0805 10uF 25V X5R ±10% 电源滤波电容 (SMT基础库)"},
    {"lcsc_id": "C440198", "mpn": "GRM21BR61H106KE43L", "manufacturer": "muRata", "package": "0805", "value": "10uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 220000, "price_usd": 0.0185, "description": "0805 10uF 50V X5R ±10% 高压电源滤波电容 (SMT基础库)"},
    {"lcsc_id": "C45783", "mpn": "CL21A226MAQNNNE", "manufacturer": "Samsung", "package": "0805", "value": "22uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0165, "description": "0805 22uF 25V X5R ±20% 电源储能电容 (SMT基础库)"},
    {"lcsc_id": "C12891", "mpn": "CL31A226KAHNNNE", "manufacturer": "Samsung", "package": "1206", "value": "22uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 260000, "price_usd": 0.0220, "description": "1206 22uF 25V X5R ±10% 大容量电源电容 (SMT基础库)"},
    # --- Resistors 0402 (UNI-ROYAL Basic Parts) ---
    {"lcsc_id": "C17168", "mpn": "0402WGF0000TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "0Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1400000, "price_usd": 0.0007, "description": "0402 0Ω ±1% 跨接/射频直通电阻 (SMT基础库)"},
    {"lcsc_id": "C25077", "mpn": "0402WGF100JTCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "10Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 620000, "price_usd": 0.0008, "description": "0402 10Ω ±5% 串阻/阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C25092", "mpn": "0402WGF220JTCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "22Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 780000, "price_usd": 0.0008, "description": "0402 22Ω ±5% USB/SPI 源端串联匹配电阻 (SMT基础库)"},
    {"lcsc_id": "C25105", "mpn": "0402WGF330JTCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "33Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 710000, "price_usd": 0.0008, "description": "0402 33Ω ±5% 高速时钟串联端接电阻 (SMT基础库)"},
    {"lcsc_id": "C25076", "mpn": "0402WGF1000TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "100Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 890000, "price_usd": 0.0008, "description": "0402 100Ω ±1% 差分终端/信号阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C25091", "mpn": "0402WGF2200TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "220Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 540000, "price_usd": 0.0008, "description": "0402 220Ω ±1% 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C25104", "mpn": "0402WGF3300TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "330Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 490000, "price_usd": 0.0008, "description": "0402 330Ω ±1% LED 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C25117", "mpn": "0402WGF4700TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "470Ω", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 530000, "price_usd": 0.0008, "description": "0402 470Ω ±1% 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C11702", "mpn": "0402WGF1001TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "1kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1250000, "price_usd": 0.0008, "description": "0402 1kΩ ±1% 通用偏置/限流电阻 (SMT基础库)"},
    {"lcsc_id": "C25879", "mpn": "0402WGF2201TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "2.2kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 690000, "price_usd": 0.0008, "description": "0402 2.2kΩ ±1% I2C 上拉/分压电阻 (SMT基础库)"},
    {"lcsc_id": "C25890", "mpn": "0402WGF3301TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "3.3kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 470000, "price_usd": 0.0008, "description": "0402 3.3kΩ ±1% 精密分压电阻 (SMT基础库)"},
    {"lcsc_id": "C25900", "mpn": "0402WGF4701TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "4.7kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1180000, "price_usd": 0.0008, "description": "0402 4.7kΩ ±1% I2C 上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25905", "mpn": "0402WGF5101TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "5.1kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 920000, "price_usd": 0.0008, "description": "0402 5.1kΩ ±1% Type-C CC1/CC2 独立下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25744", "mpn": "0402WGF1002TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "10kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1950000, "price_usd": 0.0008, "description": "0402 10kΩ ±1% 通用上拉/下拉/复位电阻 (SMT基础库)"},
    {"lcsc_id": "C25768", "mpn": "0402WGF2202TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "22kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 480000, "price_usd": 0.0008, "description": "0402 22kΩ ±1% 分压/偏置电阻 (SMT基础库)"},
    {"lcsc_id": "C25792", "mpn": "0402WGF4702TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "47kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 530000, "price_usd": 0.0008, "description": "0402 47kΩ ±1% 偏置/上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25794", "mpn": "0402WGF5102TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "51kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0008, "description": "0402 51kΩ ±1% 分压电阻 (SMT基础库)"},
    {"lcsc_id": "C25741", "mpn": "0402WGF1003TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "100kΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1120000, "price_usd": 0.0008, "description": "0402 100kΩ ±1% 使能/弱下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C26083", "mpn": "0402WGF1004TCE", "manufacturer": "UNI-ROYAL", "package": "0402", "value": "1MΩ", "voltage_rating": "50V", "voltage_v": 50.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0009, "description": "0402 1MΩ ±1% 晶振并联/高阻偏置电阻 (SMT基础库)"},
    # --- Resistors 0603 & 0805 (UNI-ROYAL Basic Parts) ---
    {"lcsc_id": "C21189", "mpn": "0603WAF0000T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "0Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1650000, "price_usd": 0.0009, "description": "0603 0Ω ±1% 单点分地跨接/射频直通电阻 (SMT基础库)"},
    {"lcsc_id": "C22859", "mpn": "0603WAF100JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "10Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 640000, "price_usd": 0.0009, "description": "0603 10Ω ±5% 串阻/阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C23345", "mpn": "0603WAF220JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "22Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 710000, "price_usd": 0.0009, "description": "0603 22Ω ±5% USB/信号串联匹配电阻 (SMT基础库)"},
    {"lcsc_id": "C23140", "mpn": "0603WAF330JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "33Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 590000, "price_usd": 0.0009, "description": "0603 33Ω ±5% 高速线端接电阻 (SMT基础库)"},
    {"lcsc_id": "C23182", "mpn": "0603WAF470JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "47Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 520000, "price_usd": 0.0009, "description": "0603 47Ω ±5% 通用匹配电阻 (SMT基础库)"},
    {"lcsc_id": "C22775", "mpn": "0603WAF1000T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "100Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 880000, "price_usd": 0.0009, "description": "0603 100Ω ±1% 差分终端/信号阻尼电阻 (SMT基础库)"},
    {"lcsc_id": "C22962", "mpn": "0603WAF2200T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "220Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0009, "description": "0603 220Ω ±1% 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C23138", "mpn": "0603WAF3300T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "330Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 470000, "price_usd": 0.0009, "description": "0603 330Ω ±1% LED 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C23179", "mpn": "0603WAF4700T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "470Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 560000, "price_usd": 0.0009, "description": "0603 470Ω ±1% LED 限流电阻 (SMT基础库)"},
    {"lcsc_id": "C21190", "mpn": "0603WAF1001T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1450000, "price_usd": 0.0009, "description": "0603 1kΩ ±1% 通用偏置/限流电阻 (SMT基础库)"},
    {"lcsc_id": "C4190", "mpn": "0603WAF2201T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "2.2kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 760000, "price_usd": 0.0009, "description": "0603 2.2kΩ ±1% I2C 上拉/分压电阻 (SMT基础库)"},
    {"lcsc_id": "C22978", "mpn": "0603WAF3301T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "3.3kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 490000, "price_usd": 0.0009, "description": "0603 3.3kΩ ±1% 精密分压电阻 (SMT基础库)"},
    {"lcsc_id": "C23162", "mpn": "0603WAF4701T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "4.7kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1320000, "price_usd": 0.0009, "description": "0603 4.7kΩ ±1% I2C 总线标准上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C23186", "mpn": "0603WAF5101T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "5.1kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 960000, "price_usd": 0.0009, "description": "0603 5.1kΩ ±1% Type-C CC1/CC2 标准独立下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25804", "mpn": "0603WAF1002T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "10kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 2300000, "price_usd": 0.0009, "description": "0603 10kΩ ±1% 通用上拉/下拉/复位电阻 (SMT基础库)"},
    {"lcsc_id": "C31850", "mpn": "0603WAF2202T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "22kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 540000, "price_usd": 0.0009, "description": "0603 22kΩ ±1% 分压/偏置电阻 (SMT基础库)"},
    {"lcsc_id": "C25819", "mpn": "0603WAF4702T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "47kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 580000, "price_usd": 0.0009, "description": "0603 47kΩ ±1% 偏置/上拉电阻 (SMT基础库)"},
    {"lcsc_id": "C25803", "mpn": "0603WAF1003T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "100kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 1240000, "price_usd": 0.0009, "description": "0603 100kΩ ±1% 使能/弱下拉电阻 (SMT基础库)"},
    {"lcsc_id": "C22935", "mpn": "0603WAF1004T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1MΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 430000, "price_usd": 0.0010, "description": "0603 1MΩ ±1% 晶振并联/高阻偏置电阻 (SMT基础库)"},
    # --- Verified 0603 ±1% E96 Precision Resistors ---
    {"lcsc_id": "C22844", "mpn": "0603WAF1621T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1.62kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 190000, "price_usd": 0.0011, "description": "0603 1.62kΩ ±1% 100mW E96精密分压电阻"},
    {"lcsc_id": "C23041", "mpn": "0603WAF4121T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "4.12kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 210000, "price_usd": 0.0011, "description": "0603 4.12kΩ ±1% 100mW E96精密分压电阻"},
    {"lcsc_id": "C862285", "mpn": "RT0603BRE077K15L", "manufacturer": "YAGEO", "package": "0603", "value": "7.15kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 85000, "price_usd": 0.0038, "description": "0603 7.15kΩ ±0.1% 100mW E96精密薄膜电阻"},
    {"lcsc_id": "C14892", "mpn": "0603WAF8451T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "8.45kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 160000, "price_usd": 0.0011, "description": "0603 8.45kΩ ±1% 100mW E96精密分压电阻"},
    {"lcsc_id": "C123417", "mpn": "RC0603FR-0712K1L", "manufacturer": "YAGEO", "package": "0603", "value": "12.1kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 140000, "price_usd": 0.0022, "description": "0603 12.1kΩ ±1% 100mW E96精密厚膜电阻"},
    {"lcsc_id": "C22819", "mpn": "0603WAF1742T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "17.4kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 175000, "price_usd": 0.0011, "description": "0603 17.4kΩ ±1% 100mW E96精密分压电阻"},
    {"lcsc_id": "C22989", "mpn": "0603WAF2802T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "28kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 185000, "price_usd": 0.0011, "description": "0603 28kΩ ±1% 100mW E96精密分压电阻"},
    {"lcsc_id": "C861068", "mpn": "RT0603BRD07102KL", "manufacturer": "YAGEO", "package": "0603", "value": "102kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 75000, "price_usd": 0.0038, "description": "0603 102kΩ ±0.1% 100mW E96精密薄膜电阻"},
    {"lcsc_id": "C17477", "mpn": "0805W8F0000T5E", "manufacturer": "UNI-ROYAL", "package": "0805", "value": "0Ω", "voltage_rating": "150V", "voltage_v": 150.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 620000, "price_usd": 0.0014, "description": "0805 0Ω ±1% 大电流跨接电阻 (SMT基础库)"},
    {"lcsc_id": "C17513", "mpn": "0805W8F1001T5E", "manufacturer": "UNI-ROYAL", "package": "0805", "value": "1kΩ", "voltage_rating": "150V", "voltage_v": 150.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 480000, "price_usd": 0.0014, "description": "0805 1kΩ ±1% 功率限流电阻 (SMT基础库)"},
    {"lcsc_id": "C17414", "mpn": "0805W8F1002T5E", "manufacturer": "UNI-ROYAL", "package": "0805", "value": "10kΩ", "voltage_rating": "150V", "voltage_v": 150.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 690000, "price_usd": 0.0014, "description": "0805 10kΩ ±1% 通用大功率电阻 (SMT基础库)"},
    # --- RF Inductors & Power Upgrade Reference Parts ---
    {"lcsc_id": "C76548", "mpn": "SDFL1005Q3N9STFM", "manufacturer": "Sunlord", "package": "0402", "value": "3.9nH", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 120000, "price_usd": 0.0095, "description": "0402 3.9nH 高Q射频高频叠层电感 (SMT基础库)"},
    {"lcsc_id": "C76550", "mpn": "SDFL1005Q6N8STFM", "manufacturer": "Sunlord", "package": "0402", "value": "6.8nH", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 115000, "price_usd": 0.0095, "description": "0402 6.8nH 高Q射频高频叠层电感 (SMT基础库)"},
    {"lcsc_id": "C3038124", "mpn": "CM105X5R106M25AT", "manufacturer": "KYOCERA AVX", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 45000, "price_usd": 0.0280, "description": "0603 10uF 25V X5R ±20% MLCC (扩展库备选)"},
    {"lcsc_id": "C5360828", "mpn": "TCC0603X5R106M250CT", "manufacturer": "CCTC", "package": "0603", "value": "10uF", "voltage_rating": "25V", "voltage_v": 25.0, "dielectric": "X5R", "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 32000, "price_usd": 0.0210, "description": "0603 10uF 25V X5R ±20% MLCC (扩展库备选)"},
    {"lcsc_id": "C8598", "mpn": "TPS54302DDCR", "manufacturer": "TI", "package": "SOT-23-6", "value": "4.5V~28V 3A", "voltage_rating": "28V", "voltage_v": 28.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 18000, "price_usd": 0.4200, "description": "SOT-23-6 28V 3A 同步降压 DC-DC (替代高压差发热 LDO)"},
    # --- Verified M1 Power Protection, LED, Zener, Ferrite Bead, Potentiometer, E24 0603 & MLCCs ---
    {"lcsc_id": "C1002", "mpn": "GZ1608D601TF", "manufacturer": "Sunlord", "package": "0603", "value": "600Ω@100MHz", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 450000, "price_usd": 0.0042, "pins": [("1", "1"), ("2", "2")], "description": "0603 600Ω@100MHz ±25% DCR=0.45Ω 磁珠 (SMT基础库)"},
    {"lcsc_id": "C74335", "mpn": "UPZ1608U471-1R5TF", "manufacturer": "Sunlord", "package": "0603", "value": "470Ω@100MHz", "voltage_rating": "", "voltage_v": None, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 180000, "price_usd": 0.0095, "pins": [("1", "1"), ("2", "2")], "description": "0603 470Ω@100MHz ±25% 1.5A DCR=120mΩ 大电流电源磁珠"},
    {"lcsc_id": "C525334", "mpn": "FS18X105K500PBG", "manufacturer": "PSA", "package": "0603", "value": "1uF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 150000, "price_usd": 0.0085, "description": "0603 1uF 50V X7R ±10% 宽压输入滤波电容"},
    {"lcsc_id": "C15127", "mpn": "AO3401A", "manufacturer": "Alpha & Omega", "package": "SOT-23", "value": "-30V -4A PMOS", "voltage_rating": "30V", "voltage_v": 30.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 720000, "price_usd": 0.0420, "pins": [("1", "G"), ("2", "S"), ("3", "D")], "description": "SOT-23 -30V -4A P-MOSFET 防反接保护管 (SMT基础库 1=G,2=S,3=D)"},
    {"lcsc_id": "C72043", "mpn": "19-217/GHC-YR1S2/3T", "manufacturer": "EVERLIGHT", "package": "0603", "value": "Green LED", "voltage_rating": "3.3V", "voltage_v": 3.3, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 380000, "price_usd": 0.0110, "pins": [("1", "K"), ("2", "A")], "description": "0603 翠绿色 LED Vf=3.3V (EasyEDA System Library Pin1=C/K, Pin2=A)"},
    {"lcsc_id": "C12624", "mpn": "KT-0603G", "manufacturer": "KENTO", "package": "0603", "value": "Green LED", "voltage_rating": "2.8V", "voltage_v": 2.8, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 220000, "price_usd": 0.0085, "pins": [("1", "K"), ("2", "A")], "description": "0603 翠绿色 LED Vf=2.5~3.0V 低压轨适用 (Pin1=K, Pin2=A)"},
    {"lcsc_id": "C213123", "mpn": "BZT52C10", "manufacturer": "FMS", "package": "SOD-123", "value": "10V", "voltage_rating": "10V", "voltage_v": 10.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 95000, "price_usd": 0.0120, "pins": [("1", "K"), ("2", "A")], "description": "SOD-123 10V 350mW 稳压二极管 PMOS 栅极钳位 (Pin1=K, Pin2=A)"},
    {"lcsc_id": "C707140", "mpn": "BZT52C10", "manufacturer": "Slkor", "package": "SOD-123", "value": "10V", "voltage_rating": "10V", "voltage_v": 10.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 140000, "price_usd": 0.0100, "pins": [("1", "K"), ("2", "A")], "description": "SOD-123 10V 500mW 稳压二极管 PMOS 栅极钳位 (Pin1=K, Pin2=A)"},
    {"lcsc_id": "C34845", "mpn": "3296W-1-203LF", "manufacturer": "BOURNS", "package": "3296W", "value": "20kΩ", "voltage_rating": "300V", "voltage_v": 300.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 28000, "price_usd": 0.2400, "pins": [("1", "1"), ("2", "W"), ("3", "3")], "description": "SIP-3P 20kΩ ±10% 500mW 多圈精密电位器 (Pin1=1, Pin2=Wiper, Pin3=3)"},
    {"lcsc_id": "C14858", "mpn": "CL10C101JB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "100pF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "C0G", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 610000, "price_usd": 0.0022, "description": "0603 100pF 50V C0G ±5% 高频射频旁路电容 (SMT基础库)"},
    {"lcsc_id": "C1588", "mpn": "CL10B102KB8NNNC", "manufacturer": "Samsung", "package": "0603", "value": "1nF", "voltage_rating": "50V", "voltage_v": 50.0, "dielectric": "X7R", "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 920000, "price_usd": 0.0018, "description": "0603 1nF 50V X7R ±10% 射频退耦电容 (SMT基础库)"},
    {"lcsc_id": "C22810", "mpn": "0603WAF150JT5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "15Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 210000, "price_usd": 0.0011, "description": "0603 15Ω ±5% 运放环外隔离电阻"},
    {"lcsc_id": "C22808", "mpn": "0603WAF1500T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "150Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 380000, "price_usd": 0.0009, "description": "0603 150Ω ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23204", "mpn": "0603WAF5600T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "560Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0009, "description": "0603 560Ω ±1% LED限流/分压电阻 (SMT基础库)"},
    {"lcsc_id": "C23228", "mpn": "0603WAF6800T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "680Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0009, "description": "0603 680Ω ±1% LED限流电阻 (SMT基础库)"},
    {"lcsc_id": "C23241", "mpn": "0603WAF7500T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "750Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 260000, "price_usd": 0.0011, "description": "0603 750Ω ±1% 100mW 精密钳位/分压电阻"},
    {"lcsc_id": "C23108", "mpn": "0603WAF7680T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "768Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 240000, "price_usd": 0.0011, "description": "0603 768Ω ±1% 100mW 精密钳位/分压电阻"},
    {"lcsc_id": "C23111", "mpn": "0603WAF7870T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "787Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 210000, "price_usd": 0.0011, "description": "0603 787Ω ±1% 100mW 精密钳位/分压电阻"},
    {"lcsc_id": "C23253", "mpn": "0603WAF8200T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "820Ω", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 350000, "price_usd": 0.0009, "description": "0603 820Ω ±1% LED限流电阻 (SMT基础库)"},
    {"lcsc_id": "C22765", "mpn": "0603WAF1201T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1.2kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 410000, "price_usd": 0.0009, "description": "0603 1.2kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22843", "mpn": "0603WAF1501T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1.5kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 490000, "price_usd": 0.0009, "description": "0603 1.5kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C4177", "mpn": "0603WAF1801T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "1.8kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 430000, "price_usd": 0.0009, "description": "0603 1.8kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22975", "mpn": "0603WAF2001T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "2kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 520000, "price_usd": 0.0009, "description": "0603 2kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C13167", "mpn": "0603WAF2701T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "2.7kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 440000, "price_usd": 0.0009, "description": "0603 2.7kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23018", "mpn": "0603WAF3901T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "3.9kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 380000, "price_usd": 0.0009, "description": "0603 3.9kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23212", "mpn": "0603WAF6801T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "6.8kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 470000, "price_usd": 0.0009, "description": "0603 6.8kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23254", "mpn": "0603WAF8201T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "8.2kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 430000, "price_usd": 0.0009, "description": "0603 8.2kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22790", "mpn": "0603WAF1202T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "12kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 460000, "price_usd": 0.0009, "description": "0603 12kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22809", "mpn": "0603WAF1502T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "15kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0009, "description": "0603 15kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C25809", "mpn": "0603WAF1802T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "18kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 440000, "price_usd": 0.0009, "description": "0603 18kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C4184", "mpn": "0603WAF2002T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "20kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 590000, "price_usd": 0.0009, "description": "0603 20kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22894", "mpn": "0603WAF2402T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "24kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0009, "description": "0603 24kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22967", "mpn": "0603WAF2702T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "27kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0009, "description": "0603 27kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22984", "mpn": "0603WAF3002T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "30kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 450000, "price_usd": 0.0009, "description": "0603 30kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C4216", "mpn": "0603WAF3302T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "33kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 530000, "price_usd": 0.0009, "description": "0603 33kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C22995", "mpn": "0603WAF3602T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "36kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 370000, "price_usd": 0.0009, "description": "0603 36kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23026", "mpn": "0603WAF3902T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "39kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 410000, "price_usd": 0.0009, "description": "0603 39kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23050", "mpn": "0603WAF4302T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "43kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 360000, "price_usd": 0.0009, "description": "0603 43kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23196", "mpn": "0603WAF5102T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "51kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 510000, "price_usd": 0.0009, "description": "0603 51kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23206", "mpn": "0603WAF5602T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "56kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 420000, "price_usd": 0.0009, "description": "0603 56kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23216", "mpn": "0603WAF6202T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "62kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 350000, "price_usd": 0.0009, "description": "0603 62kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23231", "mpn": "0603WAF6802T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "68kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 440000, "price_usd": 0.0009, "description": "0603 68kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23244", "mpn": "0603WAF7502T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "75kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 380000, "price_usd": 0.0009, "description": "0603 75kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23257", "mpn": "0603WAF8202T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "82kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 390000, "price_usd": 0.0009, "description": "0603 82kΩ ±1% 电阻 (SMT基础库)"},
    {"lcsc_id": "C23266", "mpn": "0603WAF9102T5E", "manufacturer": "UNI-ROYAL", "package": "0603", "value": "91kΩ", "voltage_rating": "75V", "voltage_v": 75.0, "jlcpcb_part_class": "Basic Part", "part_class": "Basic Part", "is_basic_part": True, "stock": 360000, "price_usd": 0.0009, "description": "0603 91kΩ ±1% 电阻 (SMT基础库)"},
    # --- Verified M3 1206 250mW High-Power Resistors (for RESISTOR_POWER_DERATING_EXCEEDED upgrades) ---
    {"lcsc_id": "C17965", "mpn": "1206W4F470JT5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "47Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 220000, "price_usd": 0.0032, "description": "1206 47Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17989", "mpn": "1206W4F511JT5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "51.1Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 180000, "price_usd": 0.0035, "description": "1206 51.1Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17946", "mpn": "1206W4F1000T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "100Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 350000, "price_usd": 0.0032, "description": "1206 100Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17954", "mpn": "1206W4F1500T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "150Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 240000, "price_usd": 0.0032, "description": "1206 150Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17959", "mpn": "1206W4F2000T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "200Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 210000, "price_usd": 0.0032, "description": "1206 200Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17964", "mpn": "1206W4F3300T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "330Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 260000, "price_usd": 0.0032, "description": "1206 330Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17967", "mpn": "1206W4F4700T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "470Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 290000, "price_usd": 0.0032, "description": "1206 470Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17970", "mpn": "1206W4F5100T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "510Ω", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 230000, "price_usd": 0.0032, "description": "1206 510Ω ±1% 250mW 功率电阻"},
    {"lcsc_id": "C17941", "mpn": "1206W4F1001T5E", "manufacturer": "UNI-ROYAL", "package": "1206", "value": "1kΩ", "voltage_rating": "200V", "voltage_v": 200.0, "jlcpcb_part_class": "Extended Part", "part_class": "Extended Part", "is_basic_part": False, "stock": 390000, "price_usd": 0.0032, "description": "1206 1kΩ ±1% 250mW 功率电阻"},
)


def _norm_part_value_token(raw: str) -> str:
    s = str(raw or "").strip().upper().replace("Ω", "OHM").replace(" ", "")
    if re.fullmatch(r"\d+(?:\.\d+)?R", s):
        s = s[:-1] + "OHM"
    elif re.fullmatch(r"\d+(?:\.\d+)?[KM]", s):
        s = s + "OHM"
    elif re.fullmatch(r"\d+(?:\.\d+)?OHM", s):
        pass
    s = s.replace("0.1UF", "100NF").replace("0.01UF", "10NF").replace("0.001UF", "1NF")
    return s


def search_lcsc_components(
    keyword: str = "",
    value: str = "",
    package: str = "",
    min_voltage_v: float | None = None,
    prefer_basic: bool = True,
    limit: int = 8,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Search real LCSC Mall parts via live EasyEDA System Library, with verified offline catalog fallback."""
    live_fallback_warning: str | None = None
    try:
        from . import lceda_cli as _facade
        cli = _facade.LcedaCli()
        live_res = cli.search_lcsc_devices(
            keyword=keyword,
            value=value,
            package=package,
            min_voltage_v=min_voltage_v,
            prefer_basic=prefer_basic,
            limit=limit,
            session_id=session_id,
        )
        if live_res.get("candidates"):
            return live_res
    except (FileNotFoundError, OSError, RuntimeError, ValueError, TypeError, subprocess.SubprocessError) as exc:
        live_fallback_warning = f"Live EasyEDA LCSC search unavailable ({type(exc).__name__}: {exc}); fell back to verified offline catalog."
        logger.debug("%s", live_fallback_warning)

    # Deterministic offline fallback against verified JLCPCB SMT reference catalog
    norm_val = _norm_part_value_token(value)
    kw_tokens = [t.upper() for t in f"{keyword} {package}".split() if t.strip()]
    matched: list[dict[str, Any]] = []
    for item in _OFFLINE_VERIFIED_JLCPCB_CATALOG:
        if package and package.upper() not in item["package"].upper():
            continue
        if min_voltage_v is not None:
            vv = item.get("voltage_v")
            if vv is None or vv + 1e-6 < min_voltage_v:
                continue
        if norm_val and _norm_part_value_token(item["value"]) != norm_val:
            continue
        blob = f"{item['lcsc_id']} {item['mpn']} {item['package']} {item['value']} {item['voltage_rating']} {item['description']}".upper()
        if kw_tokens and not all(tok.replace("Ω", "").replace("OHM", "") in blob.replace("Ω", "") for tok in kw_tokens if len(tok) >= 2):
            continue
        matched.append(dict(item))
    if prefer_basic:
        matched.sort(key=lambda x: (0 if x["is_basic_part"] else 1, x["lcsc_id"]))
    return {
        "ok": True,
        "source": "offline_jlcpcb_reference_catalog",
        "query": {"keyword": keyword, "value": value, "package": package, "min_voltage_v": min_voltage_v},
        "total_matched": len(matched),
        "candidates": matched[: max(1, limit)],
        **({"warnings": [live_fallback_warning]} if live_fallback_warning else {}),
    }


def fetch_lcsc_device_datasheet(
    query_or_lcsc_id: str,
    *,
    cache_dir: str | Path = "output/datasheet_cache",
    download_pdf: bool = True,
    session_id: str | None = None,
) -> dict[str, Any]:
    """Fetch official LCSC device specs, complete symbol pin table, and cached PDF datasheet via live EasyEDA Pro."""
    from . import lceda_cli as _facade
    cli = _facade.LcedaCli()
    return cli.fetch_lcsc_device_and_datasheet(
        query_or_lcsc_id,
        cache_dir=cache_dir,
        download_pdf=download_pdf,
        session_id=session_id,
    )
