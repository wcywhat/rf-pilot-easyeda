"""Evolvable Hardware Pitfall Memory, Zero-Hardcoded Custom Profiles & Package Pinout Auditor.

Implements Wave-4 Items #14 and #2 with zero external runtime dependencies beyond stdlib:
1. Layered pure-Python YAML pitfall memory (`default_pitfalls.yaml` -> `~/.rfpilot/pitfalls.yaml`
   -> project `rfpilot.pitfalls.yaml`) with lossless round-trip serialization.
2. Pure-Python Okapi BM25 (`k1=1.5, b=0.75`) bilingual (English + Chinese) pitfall search.
3. Zero-hardcoded data-driven custom engineer profiles (`default_profiles.yaml` + user/project
   extensions) with multi-inheritance, cycle detection, multi-profile composition, and
   non-destructive finding prioritization.
4. Deterministic `PACKAGE_PINOUT_MISMATCH` audit against verified JEDEC/datasheet pinouts.
5. Unified `manage_pitfall_memory(...)` backend for MCP & CLI integration.
"""

from __future__ import annotations

import copy
import json
import logging
import math
import re
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.errors import GEOSException

logger = logging.getLogger(__name__)

from ..eprj3.geometry import is_ground_net_name
from ..eprj3.parser import ComponentPrimitive, PadPrimitive, PcbDocument, find_epcb2_files, pad_belongs_to_comp_id, parse_epcb2
from .ir_drop import infer_rail_nominal_voltage, is_positive_power_rail
from .rf_chain import _build_comp_net_maps, _extract_device_name
from .rlc_audit import is_component_dnp, parse_capacitance_farad, parse_resistance_ohm
from .team_rules import TeamRulesValidationError, _parse_yaml_quoted_string, _parse_yaml_scalar, _strip_yaml_comment

RULE_PITFALL_HIT = "PITFALL_MEMORY_HIT"
RULE_PACKAGE_PINOUT_MISMATCH = "PACKAGE_PINOUT_MISMATCH"

_DATA_DIR = Path(__file__).resolve().parents[1] / "data"
DEFAULT_PITFALLS_PATH = _DATA_DIR / "default_pitfalls.yaml"
DEFAULT_PROFILES_PATH = _DATA_DIR / "default_profiles.yaml"
PROJECT_PITFALL_FILENAMES: tuple[str, ...] = ("rfpilot.pitfalls.yaml", ".rfpilot.pitfalls.yaml", "rfpilot.pitfalls.yml")
PROJECT_PROFILE_FILENAMES: tuple[str, ...] = ("rfpilot.profiles.yaml", ".rfpilot.profiles.yaml", "rfpilot.profiles.yml")
_KNOWN_FILE_SUFFIXES = {".epcb2", ".eprj3", ".epru", ".epro2", ".esch2", ".yaml", ".yml", ".json"}
_VALID_SEVERITIES = ("CRITICAL", "WARNING", "INFO")
_SEVERITY_RANK = {"CRITICAL": 0, "WARNING": 1, "INFO": 2}
_SEVERITY_BASE_SCORE = {"CRITICAL": 100.0, "WARNING": 50.0, "INFO": 10.0}
_PLAIN_SAFE_RE = re.compile(r"^[A-Za-z0-9_./+-]+$")
_MC_KEYS = ("part_regex", "package_regex", "net_regex", "pin_condition")


class PitfallMemoryError(ValueError):
    """Raised when pitfall memory or YAML persistence fails validation."""


class ProfileResolutionError(PitfallMemoryError):
    """Raised when engineer profile resolution encounters missing parents or cycles."""


@dataclass
class PitfallEntry:
    id: str
    title: str
    severity: str = "WARNING"
    category: str = "pitfall_memory"
    tags: list[str] = field(default_factory=list)
    enabled: bool = True
    match_criteria: dict[str, str] = field(default_factory=dict)
    symptom_keywords: list[str] = field(default_factory=list)
    root_cause: str = ""
    recommendation: str = ""
    source: str = "builtin"
    source_layer: str = "builtin"

    def to_dict(self, *, include_layer: bool = True) -> dict[str, Any]:
        out = asdict(self)
        out["match_criteria"] = {k: str(self.match_criteria.get(k, "")) for k in _MC_KEYS}
        if not include_layer:
            out.pop("source_layer", None)
        return out


@dataclass
class PitfallFinding:
    code: str
    severity: str
    confidence: str
    category: str
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class EngineerProfile:
    profile_name: str
    display_name: str = ""
    description: str = ""
    extends: list[str] = field(default_factory=list)
    priority_categories: dict[str, float] = field(default_factory=dict)
    fast_scan_categories: list[str] = field(default_factory=list)
    pitfall_tags: list[str] = field(default_factory=list)
    preferred_packages: list[str] = field(default_factory=list)
    forbidden_packages: list[str] = field(default_factory=list)
    preferred_parts: list[str] = field(default_factory=list)
    report_focus_notes: list[str] = field(default_factory=list)
    source: str = "builtin"
    is_builtin: bool = False

    def to_dict(self, *, include_meta: bool = True) -> dict[str, Any]:
        out = asdict(self)
        out["display_name"] = self.display_name or self.profile_name
        if not include_meta:
            out.pop("source", None)
            out.pop("is_builtin", None)
        return out


@dataclass
class ResolvedEngineerProfile:
    profile_name: str
    display_name: str
    description: str
    requested_spec: list[str]
    inheritance_chain: list[str]
    priority_categories: dict[str, float]
    fast_scan_categories: list[str]
    pitfall_tags: list[str]
    preferred_packages: list[str]
    forbidden_packages: list[str]
    preferred_parts: list[str]
    report_focus_notes: list[str]

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


# ---------------------------------------------------------------------------
# Pure-Python YAML Parser & Serializer (Lists-of-Dicts + Block Scalars + Round-Trip)
# ---------------------------------------------------------------------------

def _try_split_kv(text_l: str) -> tuple[str, str] | None:
    if not text_l or text_l[0] in ("[", "{"):
        return None
    q, esc = None, False
    for i, ch in enumerate(text_l):
        if esc:
            esc = False
        elif q == '"' and ch == "\\":
            esc = True
        elif q:
            q = None if ch == q else q
        elif ch in ("'", '"') and i == 0:
            q = ch
        elif ch == ":" and (i + 1 == len(text_l) or text_l[i + 1].isspace()):
            if not (rk := text_l[:i].strip()):
                return None
            try:
                return (_parse_yaml_quoted_string(rk) if rk[0] in ("'", '"') else rk), text_l[i + 1 :].strip()
            except TeamRulesValidationError as exc:
                raise PitfallMemoryError(str(exc)) from exc
    return None


def parse_yaml_document(text: str) -> dict[str, Any]:
    """Parse YAML mappings, lists of dicts, flow literals & block scalars deterministically."""
    clean = text.lstrip("\ufeff")
    if not clean.strip():
        return {}
    raw_lines, tokens = clean.splitlines(), []
    for idx, raw in enumerate(raw_lines, start=1):
        if "\t" in raw[: len(raw) - len(raw.lstrip(" \t"))]:
            raise PitfallMemoryError(f"Line {idx}: Tabs are forbidden in YAML indentation.")
        if (nc := _strip_yaml_comment(raw)).strip() and nc.strip() not in ("---", "..."):
            tokens.append((idx, len(nc) - len(nc.lstrip(" ")), nc.strip()))
    if not tokens:
        return {}

    def _scalar(tok: str) -> Any:
        s = tok.strip()
        if s.startswith('"') and "\\u" in s:
            try:
                if isinstance(v := json.loads(s), str):
                    return v
            except json.JSONDecodeError:
                pass
        try:
            return _parse_yaml_scalar(s)
        except TeamRulesValidationError as exc:
            raise PitfallMemoryError(str(exc)) from exc

    if tokens[0][2].startswith("{"):
        parsed = _scalar(clean.strip())
        if not isinstance(parsed, dict):
            raise PitfallMemoryError("YAML root must be a mapping.")
        return parsed

    def _block_scalar(start_idx: int, parent_ind: int, style: str) -> tuple[str, int]:
        raw_start, collected, block_ind, last_ln = tokens[start_idx - 1][0], [], None, tokens[start_idx - 1][0]
        for ln_no in range(raw_start + 1, len(raw_lines) + 1):
            rline = raw_lines[ln_no - 1]
            if not rline.strip():
                collected.append("")
            else:
                ind = len(rline) - len(rline.lstrip(" "))
                if ind <= parent_ind:
                    break
                block_ind = ind if block_ind is None else block_ind
                collected.append(rline[min(block_ind, ind) :])
            last_ln = ln_no
        while collected and collected[-1] == "":
            collected.pop()
        txt = (" ".join(p or "\n" for p in collected) if style.startswith(">") else "\n".join(collected)) + ("" if style.endswith("-") or not collected else "\n")
        pos = start_idx
        while pos < len(tokens) and tokens[pos][0] <= last_ln:
            pos += 1
        return txt, pos

    def _parse_val(vs: str, pos: int, key_ind: int) -> tuple[Any, int]:
        if vs in ("|", "|-", ">", ">-"):
            return _block_scalar(pos, key_ind, vs)
        if vs:
            return _scalar(vs), pos
        if pos < len(tokens) and (tokens[pos][1] > key_ind or (tokens[pos][1] == key_ind and (tokens[pos][2].startswith("- ") or tokens[pos][2] == "-"))):
            return _parse_block(pos, tokens[pos][1])
        return None, pos

    def _parse_map(pos: int, base_ind: int, initial: dict[str, Any] | None = None) -> tuple[dict[str, Any], int]:
        mp: dict[str, Any] = {} if initial is None else initial
        while pos < len(tokens):
            ln_no, ind, content = tokens[pos]
            if ind < base_ind or content.startswith("- ") or content == "-":
                break
            if ind > base_ind:
                raise PitfallMemoryError(f"Line {ln_no}: Unexpected mapping indentation ({ind} > {base_ind}).")
            if (kv := _try_split_kv(content)) is None:
                raise PitfallMemoryError(f"Line {ln_no}: Expected 'key: value' entry, got {content!r}.")
            if kv[0] in mp:
                raise PitfallMemoryError(f"Line {ln_no}: Duplicate YAML key '{kv[0]}'.")
            mp[kv[0]], pos = _parse_val(kv[1], pos + 1, base_ind)
        return mp, pos

    def _parse_block(pos: int, base_ind: int) -> tuple[Any, int]:
        if not (tokens[pos][2].startswith("- ") or tokens[pos][2] == "-"):
            return _parse_map(pos, base_ind)
        items: list[Any] = []
        while pos < len(tokens):
            ln_no, ind, txt = tokens[pos]
            if ind < base_ind or not (txt.startswith("- ") or txt == "-"):
                break
            if ind > base_ind:
                raise PitfallMemoryError(f"Line {ln_no}: Unexpected list indentation ({ind} > {base_ind}).")
            rest = txt[2:].lstrip() if txt.startswith("- ") else ""
            item_ind = base_ind + 2 + (len(txt[2:]) - len(rest) if txt.startswith("- ") else 0)
            pos += 1
            if not rest:
                child, pos = _parse_block(pos, tokens[pos][1]) if (pos < len(tokens) and tokens[pos][1] > base_ind) else (None, pos)
                items.append(child)
            elif (kv := _try_split_kv(rest)) is not None:
                v0, pos = _parse_val(kv[1], pos, item_ind)
                imap: dict[str, Any] = {kv[0]: v0}
                if pos < len(tokens) and tokens[pos][1] == item_ind and not tokens[pos][2].startswith("- "):
                    imap, pos = _parse_map(pos, item_ind, initial=imap)
                items.append(imap)
            else:
                items.append(_scalar(rest))
        return items, pos

    root, next_pos = _parse_block(0, tokens[0][1])
    if next_pos != len(tokens) or not isinstance(root, dict):
        raise PitfallMemoryError("Invalid YAML root or trailing unparsed content.")
    return root


def _fmt_yaml_scalar(val: Any) -> str:
    if val is None or isinstance(val, (bool, int)):
        return "null" if val is None else (("true" if val else "false") if isinstance(val, bool) else str(val))
    if isinstance(val, float):
        if not math.isfinite(val):
            raise PitfallMemoryError(f"Cannot serialize non-finite float: {val}")
        return f"{val:g}"
    s = str(val)
    if (
        not s
        or s.lower() in ("true", "false", "null", "none", "~", "inf", "+inf", "-inf", ".inf", "+.inf", "-.inf", "nan", ".nan")
        or re.fullmatch(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?|0\d+", s)
        or s[0] in ("-", "?", ":", "#", "&", "*", "!", "|", ">", "'", '"', "%", "@", "`", "[", "{")
        or not _PLAIN_SAFE_RE.fullmatch(s)
    ):
        return json.dumps(s, ensure_ascii=False)
    return s


def dump_yaml_document(data: dict[str, Any]) -> str:
    """Serialize a dict to deterministic human-readable YAML with exact round-trip fidelity."""
    lines: list[str] = []

    def _emit_dict(d: dict[str, Any], ind: int) -> None:
        pad = " " * ind
        for k, v in d.items():
            ks = _fmt_yaml_scalar(str(k))
            if isinstance(v, dict):
                lines.append(f"{pad}{ks}: {{}}" if not v else f"{pad}{ks}:")
                if v:
                    _emit_dict(v, ind + 2)
            elif isinstance(v, list):
                if not v or (all(not isinstance(x, (dict, list)) for x in v) and len(v) <= 8 and sum(len(str(x)) for x in v) <= 72):
                    lines.append(f"{pad}{ks}: [{', '.join(_fmt_yaml_scalar(x) for x in v)}]")
                else:
                    lines.append(f"{pad}{ks}:")
                    _emit_list(v, ind + 2)
            else:
                lines.append(f"{pad}{ks}: {_fmt_yaml_scalar(v)}")

    def _emit_list(items: list[Any], ind: int) -> None:
        pad = " " * ind
        for it in items:
            if isinstance(it, dict) and it:
                kvs = list(it.items())
                k0s, v0 = _fmt_yaml_scalar(str(kvs[0][0])), kvs[0][1]
                if isinstance(v0, (dict, list)) and v0:
                    lines.append(f"{pad}- {k0s}:")
                    (_emit_dict if isinstance(v0, dict) else _emit_list)(v0, ind + 4)
                else:
                    lines.append(f"{pad}- {k0s}: {'{}' if v0 == {} else ('[]' if v0 == [] else _fmt_yaml_scalar(v0))}")
                if len(kvs) > 1:
                    _emit_dict(dict(kvs[1:]), ind + 2)
            elif isinstance(it, list) and it:
                lines.append(f"{pad}-")
                _emit_list(it, ind + 2)
            else:
                lines.append(f"{pad}- {'{}' if it == {} else ('[]' if it == [] else _fmt_yaml_scalar(it))}")

    _emit_dict(data, 0)
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------
# Store Helpers, Pitfall Memory & Bilingual Okapi BM25 Retrieval
# ---------------------------------------------------------------------------

def _resolve_store_paths(project_path: str | Path | None, user_store_path: str | Path | None, proj_fns: tuple[str, ...], user_fn: str) -> tuple[Path, Path | None, Path | None]:
    if user_store_path is None:
        up = Path.home() / ".rfpilot" / user_fn
    else:
        p = Path(user_store_path)
        other = "pitfall" if user_fn == "profiles.yaml" else "profile"
        up = (p.with_name(user_fn) if other in p.name.lower() else p) if p.suffix.lower() in (".yaml", ".yml") else (p / user_fn)
    root: Path | None = None
    if project_path:
        pp0 = Path(project_path)
        cur = pp0 if pp0.is_dir() else (pp0.parent if pp0.is_file() or pp0.suffix.lower() in _KNOWN_FILE_SUFFIXES else pp0)
        root = cur.parent if cur.name.lower() in ("pcb", "sheet") else cur
    pp = next((root / fn for fn in proj_fns if (root / fn).is_file()), None) if (root and root.is_dir()) else None
    return up, pp, root


def _target_store_path(scope: str, project_path: str | Path | None, user_store_path: str | Path | None, proj_fns: tuple[str, ...], user_fn: str) -> Path:
    sc = (scope or "project").strip().lower()
    up, pp, root = _resolve_store_paths(project_path, user_store_path, proj_fns, user_fn)
    if sc == "user":
        return up
    if sc != "project" or root is None:
        raise PitfallMemoryError(f"Invalid scope '{scope}' or missing project_path.")
    return pp or (root / proj_fns[0])


def _str_list(val: Any) -> list[str]:
    if val is None:
        return []
    return [str(x).strip() for x in (val if isinstance(val, (list, tuple)) else (val,)) if str(x).strip()]


def _dedup_ordered(items: list[str]) -> list[str]:
    seen: set[str] = set()
    return [it for it in items if it and it.lower() not in seen and not seen.add(it.lower())]


def _read_yaml_records(path: Path, key: str) -> list[dict[str, Any]]:
    if not path.is_file() or (raw := parse_yaml_document(path.read_text(encoding="utf-8-sig")).get(key)) is None:
        return []
    if isinstance(raw, list):
        return [it for it in raw if isinstance(it, dict)]
    if isinstance(raw, dict) and key == "profiles":
        return [{**v, "profile_name": str(v.get("profile_name") or k)} for k, v in raw.items() if isinstance(v, dict)]
    raise PitfallMemoryError(f"'{path}': '{key}' must be a list of mappings.")


def _upsert_yaml_record(target: Path, root_key: str, id_keys: tuple[str, ...], item_id: str, payload: dict[str, Any], *, partial: bool = False) -> bool:
    existing, updated = _read_yaml_records(target, root_key), False
    for idx, it in enumerate(existing):
        if next((str(it.get(k) or "").strip() for k in id_keys if it.get(k)), "") == item_id:
            if partial:
                it.update(payload)
            else:
                existing[idx] = payload
            updated = True
            break
    if not updated:
        existing.append(payload)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(dump_yaml_document({"schema_version": 1, root_key: existing}), encoding="utf-8")
    return updated


def _entry_from_dict(raw: dict[str, Any], *, layer: str, base: PitfallEntry | None = None) -> PitfallEntry:
    if not (pid := str(raw.get("id") or (base.id if base else "")).strip()):
        raise PitfallMemoryError("Pitfall entry is missing required non-empty 'id'.")
    sev = str(raw.get("severity") or (base.severity if base else "WARNING")).strip().upper()
    if sev not in _VALID_SEVERITIES:
        raise PitfallMemoryError(f"Pitfall '{pid}' has invalid severity '{sev}'.")
    mc = dict(base.match_criteria) if base else {}
    for src in (raw.get("match_criteria") if isinstance(raw.get("match_criteria"), dict) else {}, raw):
        for k in _MC_KEYS:
            if src.get(k) is not None:
                mc[k] = str(src[k])
    return PitfallEntry(
        id=pid, title=str(raw["title"]).strip() if raw.get("title") is not None else (base.title if base else pid),
        severity=sev, category=str(raw["category"]).strip() if raw.get("category") else (base.category if base else "pitfall_memory"),
        tags=_str_list(raw["tags"]) if "tags" in raw else (list(base.tags) if base else []),
        enabled=bool(raw["enabled"]) if "enabled" in raw else (base.enabled if base else True),
        match_criteria={k: str(mc.get(k, "")) for k in _MC_KEYS},
        symptom_keywords=_str_list(raw["symptom_keywords"]) if "symptom_keywords" in raw else (list(base.symptom_keywords) if base else []),
        root_cause=str(raw["root_cause"]).strip() if raw.get("root_cause") is not None else (base.root_cause if base else ""),
        recommendation=str(raw["recommendation"]).strip() if raw.get("recommendation") is not None else (base.recommendation if base else ""),
        source=str(raw["source"]).strip() if raw.get("source") else (base.source if base else layer), source_layer=layer,
    )


def load_pitfalls(*, project_path: str | Path | None = None, user_store_path: str | Path | None = None, include_disabled: bool = False) -> list[PitfallEntry]:
    """Load and layer pitfalls: built-in -> user (`~/.rfpilot/pitfalls.yaml`) -> project (`rfpilot.pitfalls.yaml`)."""
    up, pp, _ = _resolve_store_paths(project_path, user_store_path, PROJECT_PITFALL_FILENAMES, "pitfalls.yaml")
    merged: dict[str, PitfallEntry] = {}
    for layer_name, path in (("builtin", DEFAULT_PITFALLS_PATH), ("user", up), ("project", pp)):
        if path and path.is_file():
            for raw in _read_yaml_records(path, "pitfalls"):
                if pid := str(raw.get("id") or "").strip():
                    merged[pid] = _entry_from_dict(raw, layer=layer_name, base=merged.get(pid))
    return list(merged.values()) if include_disabled else [e for e in merged.values() if e.enabled]


def _tokenize_bilingual(text: str) -> list[str]:
    tokens: list[str] = []
    for tok in re.findall(r"[a-z0-9]+(?:[._+-][a-z0-9]+)*", (text or "").lower()):
        tokens.append(tok)
        if len(parts := [p for p in re.split(r"[._+-]+", tok) if p]) > 1:
            tokens.extend(parts)
    for run in re.findall(r"[\u4e00-\u9fff]+", text or ""):
        tokens.extend(run)
        tokens.extend(run[i : i + 2] for i in range(len(run) - 1))
    return tokens


def search_pitfalls_bm25(
    query: str, *, pitfalls: list[PitfallEntry] | None = None, project_path: str | Path | None = None,
    user_store_path: str | Path | None = None, top_k: int = 5, category: str | None = None,
    tag: str | None = None, profile: str | list[str] | ResolvedEngineerProfile | None = None,
    include_disabled: bool = False, k1: float = 1.5, b: float = 0.75,
) -> list[dict[str, Any]]:
    """Rank pitfalls using zero-dependency Okapi BM25 (`k1=1.5, b=0.75`) across EN + ZH tokens."""
    corpus = list(pitfalls) if pitfalls is not None else load_pitfalls(project_path=project_path, user_store_path=user_store_path, include_disabled=include_disabled)
    corpus = [e for e in corpus if (not category or e.category.lower() == category.strip().lower()) and (not tag or any(t.lower() == tag.strip().lower() for t in e.tags))]
    if not corpus:
        return []
    if not (q_tokens := list(dict.fromkeys(_tokenize_bilingual(query)))):
        return [{"score": 0.0, "matched_terms": [], "pitfall": e.to_dict()} for e in corpus[: max(1, int(top_k))]]
    rprof = profile if isinstance(profile, ResolvedEngineerProfile) else (resolve_engineer_profile(profile, project_path=project_path, user_store_path=user_store_path) if profile else None)
    doc_tokens = [_tokenize_bilingual(f"{e.id} {e.title} {e.title} {e.category} {' '.join(e.tags)} {' '.join(e.symptom_keywords)} {' '.join(e.symptom_keywords)} {e.root_cause} {e.recommendation} {e.match_criteria.get('part_regex', '')} {e.match_criteria.get('package_regex', '')}") for e in corpus]
    n_docs, avgdl = len(doc_tokens), sum(len(dt) for dt in doc_tokens) / max(1, len(doc_tokens))
    tfs = [Counter(dt) for dt in doc_tokens]
    df = Counter(tok for tf in tfs for tok in tf)
    prof_tags = {t.lower() for t in (rprof.pitfall_tags if rprof else [])}
    scored: list[tuple[float, list[str], PitfallEntry]] = []
    for entry, dt, tf in zip(corpus, doc_tokens, tfs):
        matched = [qt for qt in q_tokens if tf[qt] > 0]
        score = sum(math.log(1.0 + (n_docs - df[qt] + 0.5) / (df[qt] + 0.5)) * (tf[qt] * (k1 + 1.0)) / (tf[qt] + k1 * (1.0 - b + b * (len(dt) / max(1.0, avgdl)))) for qt in matched)
        if score > 0.0:
            if rprof is not None:
                score *= (1.15 if (prof_tags and any(t.lower() in prof_tags for t in entry.tags)) else 1.0) * (1.0 + 0.1 * max(0.0, rprof.priority_categories.get(entry.category, 1.0) - 1.0))
            scored.append((score, matched, entry))
    scored.sort(key=lambda t: (-t[0], _SEVERITY_RANK.get(t[2].severity, 9), t[2].id))
    return [{"score": round(sc, 4), "matched_terms": mt[:12], "pitfall": ent.to_dict()} for sc, mt, ent in scored[: max(1, int(top_k))]]


def add_pitfall(entry_data: dict[str, Any], *, scope: str = "project", project_path: str | Path | None = None, user_store_path: str | Path | None = None) -> dict[str, Any]:
    """Validate and persist a new or updated pitfall entry into user or project YAML."""
    if not isinstance(entry_data, dict):
        raise PitfallMemoryError("pitfall_data must be a mapping/dict.")
    target = _target_store_path(scope, project_path, user_store_path, PROJECT_PITFALL_FILENAMES, "pitfalls.yaml")
    entry = _entry_from_dict(entry_data, layer=scope)
    for rk in ("part_regex", "package_regex", "net_regex"):
        if entry.match_criteria.get(rk):
            try:
                re.compile(entry.match_criteria[rk])
            except re.error as exc:
                raise PitfallMemoryError(f"Invalid regex in match_criteria.{rk}: {exc}") from exc
    updated = _upsert_yaml_record(target, "pitfalls", ("id",), entry.id, entry.to_dict(include_layer=False))
    return {"ok": True, "updated": updated, "store_path": str(target), "pitfall": entry.to_dict()}


def set_pitfall_enabled(pitfall_id: str, enabled: bool, *, scope: str = "project", project_path: str | Path | None = None, user_store_path: str | Path | None = None) -> dict[str, Any]:
    """Enable or disable a pitfall by ID via user/project YAML override without mutating built-ins."""
    pid = (pitfall_id or "").strip()
    if not pid:
        raise PitfallMemoryError("pitfall_id must be a non-empty string.")
    if pid not in {e.id for e in load_pitfalls(project_path=project_path, user_store_path=user_store_path, include_disabled=True)}:
        raise PitfallMemoryError(f"Pitfall '{pid}' not found.")
    target = _target_store_path(scope, project_path, user_store_path, PROJECT_PITFALL_FILENAMES, "pitfalls.yaml")
    _upsert_yaml_record(target, "pitfalls", ("id",), pid, {"id": pid, "enabled": bool(enabled)}, partial=True)
    return {"ok": True, "pitfall_id": pid, "enabled": bool(enabled), "store_path": str(target)}


# ---------------------------------------------------------------------------
# Zero-Hardcoded Data-Driven Engineer Profiles (Multi-Inheritance + Composition)
# ---------------------------------------------------------------------------

def _profile_from_dict(raw: dict[str, Any], *, source: str, is_builtin: bool) -> EngineerProfile:
    pname = str(raw.get("profile_name") or raw.get("name") or "").strip()
    if not pname:
        raise ProfileResolutionError("Profile definition requires non-empty 'profile_name'.")
    prio_raw = raw.get("priority_categories") or {}
    if not isinstance(prio_raw, dict):
        raise ProfileResolutionError(f"Profile '{pname}': 'priority_categories' must be a mapping.")
    prio: dict[str, float] = {}
    for k, v in prio_raw.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) < 0.0:
            raise ProfileResolutionError(f"Profile '{pname}': invalid weight for '{k}': {v!r}.")
        prio[str(k).strip()] = float(v)
    return EngineerProfile(
        profile_name=pname, display_name=str(raw.get("display_name") or pname).strip(),
        description=str(raw.get("description") or "").strip(), extends=_str_list(raw.get("extends")),
        priority_categories=prio, fast_scan_categories=_str_list(raw.get("fast_scan_categories")),
        pitfall_tags=_str_list(raw.get("pitfall_tags")), preferred_packages=_str_list(raw.get("preferred_packages")),
        forbidden_packages=_str_list(raw.get("forbidden_packages")), preferred_parts=_str_list(raw.get("preferred_parts")),
        report_focus_notes=_str_list(raw.get("report_focus_notes")), source=source, is_builtin=is_builtin,
    )


def load_profiles(*, project_path: str | Path | None = None, user_store_path: str | Path | None = None) -> dict[str, EngineerProfile]:
    """Load built-in, user, and project engineer profiles strictly from YAML data files."""
    up, pp, _ = _resolve_store_paths(project_path, user_store_path, PROJECT_PROFILE_FILENAMES, "profiles.yaml")
    profiles: dict[str, EngineerProfile] = {}
    for layer_name, is_builtin, path in (("builtin", True, DEFAULT_PROFILES_PATH), ("user", False, up), ("project", False, pp)):
        if path and path.is_file():
            for raw in _read_yaml_records(path, "profiles"):
                prof = _profile_from_dict(raw, source=layer_name, is_builtin=is_builtin)
                if prof.profile_name in profiles and profiles[prof.profile_name].is_builtin:
                    prof.is_builtin = True
                profiles[prof.profile_name] = prof
    return profiles


def resolve_engineer_profile(
    profile_spec: str | list[str] | tuple[str, ...] | None, *, project_path: str | Path | None = None,
    user_store_path: str | Path | None = None, catalog: dict[str, EngineerProfile] | None = None,
) -> ResolvedEngineerProfile:
    """Resolve one or multiple engineer profiles via generic recursive inheritance & merge."""
    profiles = dict(catalog) if catalog is not None else load_profiles(project_path=project_path, user_store_path=user_store_path)
    default_req = ["full"] if "full" in profiles else ([next(iter(profiles))] if profiles else [])
    requested = default_req if profile_spec is None else ([str(p).strip() for p in (re.split(r"[,+]", profile_spec) if isinstance(profile_spec, str) else profile_spec) if str(p).strip()] or default_req)
    if not requested:
        return ResolvedEngineerProfile("default", "Default", "", [], [], {}, [], [], [], [], [], [])

    memo: dict[str, ResolvedEngineerProfile] = {}

    def _resolve_one(name: str, visiting: list[str]) -> ResolvedEngineerProfile:
        if name in memo:
            return memo[name]
        if name in visiting:
            raise ProfileResolutionError(f"Circular profile inheritance detected: {' -> '.join(visiting[visiting.index(name) :] + [name])}")
        if (prof := profiles.get(name)) is None:
            raise ProfileResolutionError(f"Unknown engineer profile '{name}'. Available: {sorted(profiles.keys())}")
        visiting.append(name)
        parents = [_resolve_one(p, visiting) for p in prof.extends]
        visiting.pop()
        prio = {**{k: v for p in parents for k, v in p.priority_categories.items()}, **prof.priority_categories}
        ml = lambda a: _dedup_ordered([x for p in parents for x in getattr(p, a)] + list(getattr(prof, a)))  # noqa: E731
        memo[name] = ResolvedEngineerProfile(
            prof.profile_name, prof.display_name or prof.profile_name, prof.description, [prof.profile_name],
            _dedup_ordered([c for p in parents for c in p.inheritance_chain] + [prof.profile_name]), prio,
            _dedup_ordered(prof.fast_scan_categories or [c for p in parents for c in p.fast_scan_categories]),
            ml("pitfall_tags"), ml("preferred_packages"), ml("forbidden_packages"), ml("preferred_parts"), ml("report_focus_notes"),
        )
        return memo[name]

    rlist = [_resolve_one(n, []) for n in requested]
    if len(rlist) == 1:
        return rlist[0]
    merged_prio: dict[str, float] = {}
    for rp in rlist:
        for cat, w in rp.priority_categories.items():
            merged_prio[cat] = max(merged_prio.get(cat, 0.0), w)
    mc = lambda a: _dedup_ordered([x for rp in rlist for x in getattr(rp, a)])  # noqa: E731
    return ResolvedEngineerProfile(
        "+".join(requested), " + ".join(rp.display_name for rp in rlist),
        "; ".join(rp.description for rp in rlist if rp.description), requested,
        mc("inheritance_chain"), merged_prio, mc("fast_scan_categories"), mc("pitfall_tags"),
        mc("preferred_packages"), mc("forbidden_packages"), mc("preferred_parts"), mc("report_focus_notes"),
    )


def save_custom_profile(profile_data: dict[str, Any], *, scope: str = "project", project_path: str | Path | None = None, user_store_path: str | Path | None = None) -> dict[str, Any]:
    """Validate (including inheritance cycle detection) and persist a custom engineer profile."""
    if not isinstance(profile_data, dict):
        raise ProfileResolutionError("profile_data must be a mapping/dict.")
    prof = _profile_from_dict(profile_data, source=scope, is_builtin=False)
    catalog = load_profiles(project_path=project_path, user_store_path=user_store_path)
    catalog[prof.profile_name] = prof
    resolved = resolve_engineer_profile(prof.profile_name, catalog=catalog)
    target = _target_store_path(scope, project_path, user_store_path, PROJECT_PROFILE_FILENAMES, "profiles.yaml")
    updated = _upsert_yaml_record(target, "profiles", ("profile_name", "name"), prof.profile_name, prof.to_dict(include_meta=False))
    return {"ok": True, "updated": updated, "store_path": str(target), "profile": prof.to_dict(), "resolved": resolved.to_dict()}


def delete_custom_profile(profile_name: str, *, scope: str = "project", project_path: str | Path | None = None, user_store_path: str | Path | None = None) -> dict[str, Any]:
    """Delete a custom profile from project or user store; refuses deleting built-in defaults."""
    pname = (profile_name or "").strip()
    if not pname:
        return {"ok": False, "error": "profile_name must be a non-empty string."}
    if pname in {str(it.get("profile_name") or "").strip() for it in _read_yaml_records(DEFAULT_PROFILES_PATH, "profiles")}:
        return {"ok": False, "error": f"Cannot delete built-in default profile '{pname}'."}
    target = _target_store_path(scope, project_path, user_store_path, PROJECT_PROFILE_FILENAMES, "profiles.yaml")
    existing = _read_yaml_records(target, "profiles")
    kept = [it for it in existing if str(it.get("profile_name") or it.get("name") or "").strip() != pname]
    if len(kept) == len(existing):
        return {"ok": False, "error": f"Custom profile '{pname}' not found in {scope} store ({target})."}
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(dump_yaml_document({"schema_version": 1, "profiles": kept}), encoding="utf-8")
    return {"ok": True, "deleted": pname, "store_path": str(target)}


def build_profile_focus_metadata(resolved_profile: ResolvedEngineerProfile, *, fast_scan: bool = False, total_findings: int = 0, kept_findings: int = 0) -> dict[str, Any]:
    """Build concise profile focus metadata for reports & JSON responses."""
    return {
        **{k: getattr(resolved_profile, k) for k in ("profile_name", "display_name", "inheritance_chain", "fast_scan_categories", "pitfall_tags", "preferred_packages", "forbidden_packages", "report_focus_notes")},
        "fast_scan": bool(fast_scan), "total_findings": int(total_findings), "kept_findings": int(kept_findings),
    }


def apply_profile_to_findings(findings: list[Any], resolved_profile: ResolvedEngineerProfile, *, fast_scan: bool = False) -> list[Any]:
    """Prioritize (and optionally fast-scan filter) findings using a resolved engineer profile."""
    fast_set = {c.lower() for c in resolved_profile.fast_scan_categories}
    ranked: list[tuple[int, float, int, Any]] = []
    for idx, f in enumerate(findings):
        is_d = isinstance(f, dict)
        sev = str(f.get("severity") if is_d else getattr(f, "severity", "WARNING")).upper()
        conf = str(f.get("confidence") if is_d else getattr(f, "confidence", "")).upper()
        cat = str(f.get("category") if is_d else getattr(f, "category", "")).strip()
        if fast_scan and fast_set and cat.lower() not in fast_set:
            continue
        w = float(resolved_profile.priority_categories.get(cat, 1.0))
        score = round((_SEVERITY_BASE_SCORE.get(sev, 25.0) + (5.0 if conf == "CONFIRMED" else 0.0)) * w, 2)
        meta = {"active_profile": resolved_profile.profile_name, "profile_category_weight": round(w, 3), "profile_priority_score": score, "profile_focus_match": bool(cat in resolved_profile.priority_categories and w > 1.0)}
        if is_d:
            item_out: Any = {**f, "metrics": {**(f.get("metrics") or {}), **meta}}
        else:
            item_out = copy.copy(f)
            item_out.metrics = {**(getattr(item_out, "metrics", None) or {}), **meta}
        ranked.append((_SEVERITY_RANK.get(sev, 9), -score, idx, item_out))
    ranked.sort(key=lambda t: (t[0], t[1], t[2]))
    return [t[3] for t in ranked]


# ---------------------------------------------------------------------------
# Item #2: Verified Package-to-Pinout Truth Table & Mismatch Auditor
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class PinoutSpec:
    family_name: str
    part_pattern: str
    package_name: str
    package_pattern: str
    pins: dict[str, str]
    kind: str  # "pos_reg" | "neg_reg" | "ch340" | "nmos" | "pmos"
    notes: str = ""
    exclude_part_pattern: str = ""


PACKAGE_PINOUT_TRUTH_TABLE: tuple[PinoutSpec, ...] = (
    PinoutSpec("LM317", r"(?i)\bLM317[A-Z0-9-]*\b", "TO-220", r"(?i)TO-?220", {"1": "ADJ", "2": "VOUT", "3": "VIN", "4": "VOUT"}, "pos_reg", "LM317 TO-220: 1=ADJ, 2/TAB=VOUT, 3=VIN"),
    PinoutSpec("LM317", r"(?i)\bLM317[A-Z0-9-]*\b", "TO-252/DPAK", r"(?i)(?:TO-?252|DPAK|TO-?263|D2PAK)", {"1": "ADJ", "2": "VOUT", "3": "VIN", "4": "VOUT"}, "pos_reg", "LM317 TO-252(DPAK): 1=ADJ, 2/TAB=VOUT, 3=VIN"),
    PinoutSpec("LM317", r"(?i)\bLM317[A-Z0-9-]*\b", "SOT-223", r"(?i)SOT-?223", {"1": "ADJ", "2": "VOUT", "3": "VIN", "4": "VOUT"}, "pos_reg", "LM317 SOT-223: 1=ADJ, 2/4=VOUT, 3=VIN"),
    PinoutSpec("LM317", r"(?i)\bLM317[A-Z0-9-]*\b", "TO-92", r"(?i)TO-?92", {"1": "ADJ", "2": "VOUT", "3": "VIN"}, "pos_reg", "LM317 TO-92 (onsemi/ST front-view: 1=ADJ, 2=VOUT, 3=VIN; verify vendor datasheet for TI LP)"),
    PinoutSpec("LM317", r"(?i)\bLM317[A-Z0-9-]*\b", "SOIC-8", r"(?i)(?:SOIC-?8|SOP-?8)", {"1": "VIN", "2": "VOUT", "3": "VOUT", "4": "ADJ", "6": "VOUT", "7": "VOUT"}, "pos_reg", "LM317L SOIC-8: 1=VIN, 2/3/6/7=VOUT, 4=ADJ (TI/ST/onsemi D-pkg)"),
    PinoutSpec("AMS1117", r"(?i)\b(?:AMS|LM|TLV|LD|NCP)1117[A-Z0-9.-]*\b", "SOT-223/TO-252/TO-220", r"(?i)(?:SOT-?223|TO-?252|DPAK|TO-?220|SOT-?89)", {"1": "GND_OR_ADJ", "2": "VOUT", "3": "VIN", "4": "VOUT"}, "pos_reg", "1117 family: 1=GND/ADJ, 2/4=VOUT, 3=VIN"),
    PinoutSpec("78Lxx", r"(?i)\b(?:LM|L|MC|UA|CJ)?78L(?:05|06|08|09|12|15|33)[A-Z0-9-]*\b", "TO-92", r"(?i)TO-?92", {"1": "VOUT", "2": "GND", "3": "VIN"}, "pos_reg", "78Lxx TO-92: 1=VOUT, 2=GND, 3=VIN (reversed vs 7805 TO-220)"),
    PinoutSpec("78Lxx", r"(?i)\b(?:LM|L|MC|UA|CJ)?78L(?:05|06|08|09|12|15|33)[A-Z0-9-]*\b", "SOT-89", r"(?i)SOT-?89", {"1": "VOUT", "2": "GND", "3": "VIN"}, "pos_reg", "78Lxx SOT-89: 1=VOUT, 2=GND, 3=VIN"),
    PinoutSpec("78Lxx", r"(?i)\b(?:LM|L|MC|UA|CJ)?78L(?:05|06|08|09|12|15|33)[A-Z0-9-]*\b", "SOIC-8", r"(?i)(?:SOIC-?8|SOP-?8)", {"1": "VOUT", "2": "GND", "3": "GND", "6": "GND", "7": "GND", "8": "VIN"}, "pos_reg", "78Lxx SOIC-8: 1=VOUT, 2/3/6/7=GND, 8=VIN"),
    PinoutSpec("78xx", r"(?i)\b(?:LM|L|MC|UA|CJ)?78(?:M)?(?:05|06|08|09|12|15|24)[A-Z0-9-]*\b", "TO-220/TO-252", r"(?i)(?:TO-?220|TO-?252|DPAK|TO-?263|D2PAK)", {"1": "VIN", "2": "GND", "3": "VOUT", "4": "GND"}, "pos_reg", "78xx TO-220/TO-252: 1=VIN, 2/TAB=GND, 3=VOUT", exclude_part_pattern=r"(?i)78L"),
    PinoutSpec("79xx", r"(?i)\b(?:LM|L|MC|UA)?79(?:05|08|09|12|15)[A-Z0-9-]*\b", "TO-220/TO-252", r"(?i)(?:TO-?220|TO-?252|DPAK)", {"1": "GND", "2": "VIN", "3": "VOUT"}, "neg_reg", "79xx negative regulator: 1=GND, 2/TAB=VIN, 3=VOUT"),
    PinoutSpec("XC6206/HT7333", r"(?i)\b(?:XC6206|ME6206|HT73\d{2}|HT75\d{2})[A-Z0-9-]*\b", "SOT-23", r"(?i)SOT-?23(?:-?3)?(?![0-9-])", {"1": "GND", "2": "VOUT", "3": "VIN"}, "pos_reg", "XC6206/HT7333 SOT-23: 1=GND, 2=VOUT, 3=VIN"),
    PinoutSpec("XC6206/HT7333", r"(?i)\b(?:XC6206|ME6206|HT73\d{2}|HT75\d{2})[A-Z0-9-]*\b", "SOT-89", r"(?i)SOT-?89", {"1": "GND", "2": "VIN", "3": "VOUT"}, "pos_reg", "XC6206/HT7333 SOT-89: 1=GND, 2=VIN, 3=VOUT (pins 2/3 swapped vs SOT-23)"),
    PinoutSpec("SOT23-5-LDO", r"(?i)\b(?:ME6211|AP2112|RT9013|RT9193|LP2985|SGM2019|XC6210)[A-Z0-9-]*\b", "SOT-23-5", r"(?i)SOT-?23-?5", {"1": "VIN", "2": "GND", "3": "EN", "5": "VOUT"}, "pos_reg", "SOT-23-5 LDO: 1=VIN, 2=GND, 3=EN, 4=NC/BP, 5=VOUT"),
    PinoutSpec("CH340G/C", r"(?i)\bCH340[GCB]\b", "SOP-16", r"(?i)(?:SOP-?16|SOIC-?16)", {"1": "GND", "4": "V3", "5": "UD+", "6": "UD-", "16": "VCC"}, "ch340", "CH340G/C SOP-16: 1=GND, 4=V3, 16=VCC"),
    PinoutSpec("CH340N", r"(?i)\bCH340N\b", "SOP-8", r"(?i)(?:SOP-?8|SOIC-?8)", {"1": "UD+", "2": "UD-", "3": "GND", "5": "VCC", "8": "V3"}, "ch340", "CH340N SOP-8: 3=GND, 5=VCC, 8=V3 (differs from CH340E/X/K 10-pin: 7=VCC, 10=V3)"),
    PinoutSpec("CH340E/X/K", r"(?i)\bCH340[EXK]\b", "MSOP-10/ESSOP-10", r"(?i)(?:MSOP-?10|VSSOP-?10|ESSOP-?10|ESOP-?10|SOP-?10|SSOP-?10)", {"1": "UD+", "2": "UD-", "3": "GND", "7": "VCC", "8": "TXD", "9": "RXD", "10": "V3"}, "ch340", "CH340E/X/K 10-pin (MSOP-10/ESSOP-10): 3=GND, 7=VCC, 8=TXD, 9=RXD, 10=V3 (differs from CH340N SOP-8: 5=VCC, 8=V3)"),
    PinoutSpec("SOT23-NMOS", r"(?i)\b(?:AO3400|AO3402|SI2302|2N7002|BSS138|IRLML2502)[A-Z0-9-]*\b", "SOT-23", r"(?i)SOT-?23(?:-?3)?(?![0-9-])", {"1": "GATE", "2": "SOURCE", "3": "DRAIN"}, "nmos", "SOT-23 N-MOSFET: 1=G, 2=S, 3=D"),
    PinoutSpec("SOT23-PMOS", r"(?i)\b(?:AO3401|AO3407|SI2301|SI2305|BSS84|IRLML6402)[A-Z0-9-]*\b", "SOT-23", r"(?i)SOT-?23(?:-?3)?(?![0-9-])", {"1": "GATE", "2": "SOURCE", "3": "DRAIN"}, "pmos", "SOT-23 P-MOSFET: 1=G, 2=S, 3=D"),
)

_SYM_ROLE_MAP = {
    "GND": "GND", "VSS": "GND", "COM": "GND", "GROUND": "GND", "DGND": "GND", "AGND": "GND", "PGND": "GND",
    "ADJ": "ADJ", "VADJ": "ADJ", "FB": "ADJ", "VFB": "ADJ", "ADJUST": "ADJ", "GND/ADJ": "GND_OR_ADJ", "ADJ/GND": "GND_OR_ADJ",
    "VOUT": "VOUT", "OUT": "VOUT", "VO": "VOUT", "OUTPUT": "VOUT", "VIN": "VIN", "IN": "VIN", "VI": "VIN", "INPUT": "VIN",
    "V3": "V3", "V33": "V3", "EN": "EN", "CE": "EN", "SHDN": "EN", "ON": "EN", "ENABLE": "EN",
    "UD+": "UD+", "DP": "UD+", "D+": "UD+", "USB_DP": "UD+", "UD-": "UD-", "DM": "UD-", "D-": "UD-", "USB_DM": "UD-",
    "TXD": "TXD", "TX": "TXD", "RXD": "RXD", "RX": "RXD",
}
_FET_ROLE_MAP = {"G": "GATE", "GATE": "GATE", "S": "SOURCE", "SRC": "SOURCE", "SOURCE": "SOURCE", "D": "DRAIN", "DRN": "DRAIN", "DRAIN": "DRAIN", "B": "BJT_B", "BASE": "BJT_B", "C": "BJT_C", "COLLECTOR": "BJT_C", "E": "BJT_E", "EMITTER": "BJT_E"}


def _is_dnp(comp: ComponentPrimitive) -> bool:
    return is_component_dnp(comp) or str(comp.attrs.get("Add into BOM") or "").strip().lower() in ("no", "false", "0") or bool(re.search(r"(?i)\b(?:DNP|DNI|DNS|NO[-_ ]?FIT)\b", str(comp.attrs.get("Value") or "")))


def _part_blob(comp: ComponentPrimitive) -> str:
    return " ".join(s for s in [_extract_device_name(comp), *(str(comp.attrs.get(k) or "").strip() for k in ("Manufacturer Part", "DeviceName", "Device", "Value", "LCSC Part Name", "Name"))] if s)


def _pkg_blob(comp: ComponentPrimitive) -> str:
    return " ".join(str(comp.attrs.get(k) or "").strip() for k in ("Supplier Footprint", "Footprint", "FootprintName", "Package") if comp.attrs.get(k))


def _collect_comp_pin_nets(doc: PcbDocument) -> tuple[dict[str, dict[str, str]], dict[str, set[str]], dict[str, list[PadPrimitive]]]:
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    comp_pads: dict[str, list[PadPrimitive]] = {cid: [] for cid in doc.components}
    b4: dict[str, list[str]] = {}
    short: list[str] = []
    for cid in sorted(doc.components.keys(), key=len, reverse=True):
        (b4.setdefault(cid[:4], []) if len(cid) >= 4 else short).append(cid)
    grid: dict[tuple[int, int], list[tuple[str, float, float]]] | None = None
    for pad in doc.pads.values():
        cands = (b4.get(pad.id[:4], []) if len(pad.id) > 4 else []) + short
        mcid = next((c for c in cands if pad_belongs_to_comp_id(pad.id, c)), None)
        if mcid is None and doc.components:
            if grid is None:
                grid = {}
                for cid, c in doc.components.items():
                    grid.setdefault((int(c.x // 60.0), int(c.y // 60.0)), []).append((cid, c.x, c.y))
            gx, gy = int(pad.center_x // 60.0), int(pad.center_y // 60.0)
            best = min(((math.hypot(pad.center_x - cx, pad.center_y - cy), cid) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for cid, cx, cy in grid.get((gx + dx, gy + dy), ())), default=(999.0, ""))
            if best[0] < 60.0:
                mcid = best[1]
        if mcid is not None:
            comp_pads.setdefault(mcid, []).append(pad)
            pnum = str(pad.num or "").strip()
            if pnum and pad.net_name and pnum not in comp_pins.get(mcid, {}):
                comp_pins.setdefault(mcid, {})[pnum] = pad.net_name
                net_to_comps.setdefault(pad.net_name, set()).add(mcid)
    return comp_pins, net_to_comps, comp_pads


def _match_pinout_spec(part_blob: str, pkg_blob: str) -> PinoutSpec | None:
    if not part_blob or not pkg_blob:
        return None
    return next((s for s in PACKAGE_PINOUT_TRUTH_TABLE if not (s.exclude_part_pattern and re.search(s.exclude_part_pattern, part_blob)) and re.search(s.part_pattern, part_blob) and re.search(s.package_pattern, pkg_blob)), None)


def audit_package_pinout_mismatches(doc: PcbDocument) -> list[PitfallFinding]:
    """Audit schematic symbol pin names & connected PCB nets against verified physical package pinouts."""
    findings: list[PitfallFinding] = []
    comp_pins, _, _ = _collect_comp_pin_nets(doc)
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        if _is_dnp(comp) or (spec := _match_pinout_spec(_part_blob(comp), _pkg_blob(comp))) is None:
            continue
        des, pin_meta, pin_nets, reasons = (comp.designator or cid).strip(), doc.component_pin_meta.get(cid, {}), comp_pins.get(cid, {}), []

        for pnum, exp in spec.pins.items():
            sname = str((pin_meta.get(pnum) or {}).get("name") or "").strip()
            u = sname.upper()
            act = None if (not u or re.fullmatch(r"\d+", u)) else (("VCC" if spec.kind == "ch340" else "VIN") if u in ("VCC", "VDD") else (_FET_ROLE_MAP[u] if spec.kind in ("nmos", "pmos") and u in _FET_ROLE_MAP else _SYM_ROLE_MAP.get(u)))
            if act is not None and act != exp and not (exp == "GND_OR_ADJ" and act in ("GND", "ADJ")) and not (act == "GND_OR_ADJ" and exp in ("GND", "ADJ")):
                reasons.append(f"Pin {pnum}: symbol='{sname}' ({act}) contradicts {spec.package_name} expected {exp}")

        if spec.kind == "pos_reg":
            vin_vs: list[tuple[str, float]] = []
            vout_vs: list[tuple[str, float]] = []
            for pnum, role in spec.pins.items():
                if not (net := (pin_nets.get(pnum) or "").strip()):
                    continue
                if role in ("GND", "GND_OR_ADJ") and is_positive_power_rail(net):
                    reasons.append(f"Pin {pnum} (expected {role}) wired to positive power rail '{net}'")
                elif role in ("VIN", "VOUT"):
                    if is_ground_net_name(net):
                        reasons.append(f"Pin {pnum} (expected {role}) shorted to GND '{net}'")
                    elif (v := infer_rail_nominal_voltage(net)) is not None:
                        (vin_vs if role == "VIN" else vout_vs).append((net, v))
                elif role == "ADJ" and is_positive_power_rail(net) and (va := infer_rail_nominal_voltage(net)) is not None and va >= 4.5:
                    reasons.append(f"Pin {pnum} (expected ADJ) wired directly to high power rail '{net}' ({va:g}V)")
            if vin_vs and vout_vs:
                in_n, in_v = max(vin_vs, key=lambda x: x[1])
                out_n, out_v = max(vout_vs, key=lambda x: x[1])
                if out_v > in_v + 0.5:
                    reasons.append(f"Voltage inversion: expected VOUT '{out_n}' ({out_v:g}V) > expected VIN '{in_n}' ({in_v:g}V)")
        elif spec.kind == "neg_reg":
            for pnum, role in spec.pins.items():
                if not (net := (pin_nets.get(pnum) or "").strip()):
                    continue
                if role == "GND" and (is_positive_power_rail(net) or re.search(r"(?i)(?:^|[_-])(?:-\d|VEE|VNEG|NEG_)", net)):
                    reasons.append(f"Pin {pnum} (expected GND) wired to power rail '{net}'")
                elif role in ("VIN", "VOUT") and is_ground_net_name(net):
                    reasons.append(f"Pin {pnum} (expected {role}) wired to GND '{net}'")
        elif spec.kind == "ch340":
            for pnum, role in spec.pins.items():
                if not (net := (pin_nets.get(pnum) or "").strip()):
                    continue
                if role == "GND" and is_positive_power_rail(net):
                    reasons.append(f"Pin {pnum} (expected GND) wired to power rail '{net}'")
                elif role in ("VCC", "V3") and is_ground_net_name(net):
                    reasons.append(f"Pin {pnum} (expected {role}) shorted to GND '{net}'")
            p5, p7 = (pin_nets.get("5") or "").strip(), (pin_nets.get("7") or "").strip()
            if spec.family_name == "CH340E/X/K" and is_positive_power_rail(p5) and not is_positive_power_rail(p7):
                reasons.append(f"CH340E/X/K 10-pin expects Pin 7=VCC, but Pin 5 is wired to power '{p5}' (CH340N SOP-8 pinout swap)")
            elif spec.family_name == "CH340N" and is_positive_power_rail(p7) and not is_positive_power_rail(p5):
                reasons.append(f"CH340N SOP-8 expects Pin 5=VCC, but Pin 7 is wired to power '{p7}' (CH340E/X/K 10-pin pinout swap)")
        elif spec.kind in ("nmos", "pmos"):
            gn, sn, dn = (pin_nets.get("1") or "").strip(), (pin_nets.get("2") or "").strip(), (pin_nets.get("3") or "").strip()
            if spec.kind == "nmos" and (vg := infer_rail_nominal_voltage(gn) if gn else None) is not None and vg >= 4.5 and is_ground_net_name(dn) and sn and not is_ground_net_name(sn):
                reasons.append(f"N-MOS Pin 1(G)='{gn}' ({vg:g}V) with Pin 3(D)='{dn}' (GND) & Pin 2(S)='{sn}' suggests swapped pinout")
            elif spec.kind == "pmos" and is_ground_net_name(sn) and (vd := infer_rail_nominal_voltage(dn) if dn else None) is not None and vd >= 3.0:
                reasons.append(f"P-MOS Pin 2(S) shorted to GND '{sn}' while Pin 3(D)='{dn}' ({vd:g}V) forward-biases body diode")

        if reasons:
            findings.append(PitfallFinding(
                RULE_PACKAGE_PINOUT_MISMATCH, "CRITICAL", "CONFIRMED", "package_pinout",
                f"封装引脚错序风险 [{des} / {spec.family_name} @ {spec.package_name}]：{'；'.join(reasons[:3])}。核验标准：{spec.notes}",
                [des], next((n for n in pin_nets.values() if n), ""), (round(comp.x, 2), round(comp.y, 2)),
                {"family": spec.family_name, "package": spec.package_name, "expected_pinout": dict(spec.pins), "reasons": reasons},
            ))
    return findings


# ---------------------------------------------------------------------------
# Deterministic Pitfall Rule Evaluators & Board Auditor
# ---------------------------------------------------------------------------

def _is_passive(comp: ComponentPrimitive, pblob: str, kind: str) -> bool:
    des_u = (comp.designator or "").strip().upper()
    return (bool(re.match(r"^R\d+", des_u)) or "RES" in pblob.upper()) if kind == "R" else (bool(re.match(r"^C\d+", des_u)) or "CAP" in pblob.upper())


def _find_pin(cid: str, doc: PcbDocument, pin_nets: dict[str, str], names: tuple[str, ...], fallback: str = "") -> tuple[str, str]:
    tset = {n.upper() for n in names}
    for pnum, info in doc.component_pin_meta.get(cid, {}).items():
        if str(info.get("name") or "").strip().upper() in tset:
            return pnum, (pin_nets.get(pnum) or "").strip()
    return (fallback, (pin_nets.get(fallback) or "").strip()) if (fallback and fallback in pin_nets) else ("", "")


def _net_passives_to_gnd(net: str, doc: PcbDocument, cp: dict[str, dict[str, str]], n2c: dict[str, set[str]], kind: str) -> list[ComponentPrimitive]:
    return [
        c for o in n2c.get(net, ())
        if (c := doc.components.get(o)) is not None and not _is_dnp(c) and _is_passive(c, _part_blob(c), kind)
        and any(n.upper() == net.upper() for n in cp.get(o, {}).values() if n)
        and any(is_ground_net_name(n) for n in cp.get(o, {}).values() if n)
    ]


def _hit(e: PitfallEntry, msg: str, conf: str, *, des: list[str] | None = None, net: str = "", loc: tuple[float, float] | None = None, sev: str | None = None, extra: dict[str, Any] | None = None) -> PitfallFinding:
    return PitfallFinding(
        RULE_PITFALL_HIT, sev or e.severity, conf, e.category, msg, list(des or []), net, loc,
        {"pitfall_id": e.id, "pitfall_title": e.title, "recommendation": e.recommendation, "source_layer": e.source_layer, **(extra or {})},
    )


def _eval_pitfall_entry(
    e: PitfallEntry, doc: PcbDocument, active: list[tuple[str, ComponentPrimitive, str, str, str, tuple[float, float]]],
    cp: dict[str, dict[str, str]], n2c: dict[str, set[str]], pads_map: dict[str, list[PadPrimitive]],
) -> list[PitfallFinding]:
    cond = (e.match_criteria.get("pin_condition") or "").strip().lower()
    out: list[PitfallFinding] = []

    if cond == "ch340_v3_wiring":
        pat = e.match_criteria.get("part_regex") or r"(?i)\bCH340[A-Z0-9]*\b"
        for cid, _, des, pblob, kblob, loc in active:
            if not re.search(pat, pblob):
                continue
            pins, spec = cp.get(cid, {}), _match_pinout_spec(pblob, kblob)
            _, vcc_net = _find_pin(cid, doc, pins, ("VCC", "VDD"), next((k for k, v in (spec.pins.items() if spec else ()) if v == "VCC"), ""))
            v3_p, v3_net = _find_pin(cid, doc, pins, ("V3", "V33"), next((k for k, v in (spec.pins.items() if spec else ()) if v == "V3"), ""))
            if (vcc_v := infer_rail_nominal_voltage(vcc_net) if vcc_net else None) is None:
                continue
            v3_v = infer_rail_nominal_voltage(v3_net) if v3_net else None
            if vcc_v >= 4.5:
                if v3_net and (v3_net.upper() == vcc_net.upper() or (v3_v is not None and v3_v >= 4.5)):
                    out.append(_hit(e, f"CH340 V3致命接错：{des} ({vcc_v:g}V) 将 V3 (Pin {v3_p or '?'}) 接到了 5V '{v3_net}'，应仅经 100nF 电容接 GND。", "CONFIRMED", des=[des], net=v3_net, loc=loc, extra={"vcc_v": vcc_v, "v3_net": v3_net}))
                elif not v3_net:
                    out.append(_hit(e, f"CH340 V3悬空：{des} ({vcc_v:g}V) 的 V3 引脚未接 100nF 退耦电容到 GND。", "CONFIRMED", des=[des], net=vcc_net, loc=loc, extra={"vcc_v": vcc_v, "v3_net": ""}))
                elif not is_ground_net_name(v3_net) and len(doc.components) >= 2 and not _net_passives_to_gnd(v3_net, doc, cp, n2c, "C"):
                    out.append(_hit(e, f"CH340 V3缺少退耦电容：{des} ({vcc_v:g}V) 的 V3 '{v3_net}' 未检测到对 GND 的 100nF 电容。", "NEEDS_MANUAL_CHECK", sev="WARNING", des=[des], net=v3_net, loc=loc, extra={"vcc_v": vcc_v, "v3_net": v3_net}))
            elif 2.9 <= vcc_v <= 3.7 and not (v3_net and (v3_net.upper() == vcc_net.upper() or (v3_v is not None and 2.9 <= v3_v <= 3.7))):
                out.append(_hit(e, f"CH340 3.3V供电V3未短接：{des} 由 {vcc_net} 供电但 V3 为 '{v3_net or '悬空'}'，3.3V 模式 V3 必须直连 3.3V。", "CONFIRMED", des=[des], net=v3_net or vcc_net, loc=loc, extra={"vcc_v": vcc_v, "v3_net": v3_net}))

    elif cond == "usb_typec_cc_pulldown":
        pd_re = re.compile(r"(?i)(?:FUSB30[23]|CH224|TPS659|TPS257|CYPD|TUSB32|STUSB|HUSB|LDR6|PTN5150|IP2721|WUSB3801|CC1608|TCPC|SC200|PD.?CTRL)")
        conn_re = re.compile(r"(?i)(?:TYPE.?C|USB.?C|USBC|RECEPT|CONN|JACK|PORT)")
        for cid, comp, des, pblob, _, loc in active:
            if pd_re.search(pblob) or (des.upper().startswith("U") and not conn_re.search(pblob)):
                continue
            pins = cp.get(cid, {})
            c1p, c1n = _find_pin(cid, doc, pins, ("CC1",))
            c2p, c2n = _find_pin(cid, doc, pins, ("CC2",))
            if not (c1p and c2p):
                continue
            if c1n and c2n and c1n.upper() == c2n.upper():
                out.append(_hit(e, f"USB Type-C CC1/CC2 短接违规：{des} 的 CC1 与 CC2 共用网络 '{c1n}'，双头 C-to-C 线将无 5V 输出，必须各自独立接 5.1kΩ 下拉。", "CONFIRMED", des=[des], net=c1n, loc=loc, extra={"cc1_net": c1n, "cc2_net": c2n}))
                continue
            if any(
                pd_re.search(_part_blob(doc.components[o]))
                or (not _is_passive(doc.components[o], _part_blob(doc.components[o]), "R") and not _is_passive(doc.components[o], _part_blob(doc.components[o]), "C") and len(cp.get(o, {})) >= 8 and any(str(pi.get("name") or "").strip().upper() in ("CC1", "CC2") for pi in doc.component_pin_meta.get(o, {}).values()))
                for n in (c1n, c2n) if n for o in n2c.get(n, ()) if o in doc.components and o != cid and not _is_dnp(doc.components[o])
            ):
                continue
            missing = [f"{lbl}(悬空)" if not net else f"{lbl}('{net}' 无 5.1kΩ 下拉)" for lbl, net in (("CC1", c1n), ("CC2", c2n)) if not net or not any((r := parse_resistance_ohm(rc)) is not None and 4500.0 <= r <= 5700.0 for rc in _net_passives_to_gnd(net, doc, cp, n2c, "R"))]
            if missing:
                out.append(_hit(e, f"USB Type-C CC 下拉异常：{des} 缺少独立 5.1kΩ 下拉到 GND（{', '.join(missing)}）。", "CONFIRMED", des=[des], net=c1n or c2n, loc=loc, extra={"missing": missing}))

    elif cond == "resistor_0402_power_derating":
        for cid, comp, des, pblob, kblob, loc in active:
            if not _is_passive(comp, pblob, "R") or not re.search(r"(?i)(?<![0-9])0402(?![0-9])", kblob):
                continue
            ohms, nets = parse_resistance_ohm(comp), [n.strip() for n in cp.get(cid, {}).values() if n and n.strip()]
            pwr_vs = [v for n in nets if not is_ground_net_name(n) and (v := infer_rail_nominal_voltage(n)) is not None and v >= 3.0]
            if ohms and ohms > 0.0 and any(is_ground_net_name(n) for n in nets) and pwr_vs:
                v_max = max(pwr_vs)
                p_w = (v_max * v_max) / ohms
                if p_w > 0.03125:
                    out.append(_hit(e, f"0402 电阻功率降额超标：{des} ({ohms:g}Ω @ {v_max:g}V) 静态功耗 {p_w * 1000:.1f} mW 超过 50% 降额红线 31.3 mW，建议升级 0603/0805。", "CONFIRMED", sev="CRITICAL" if p_w > 0.0625 else "WARNING", des=[des], net=next((n for n in nets if not is_ground_net_name(n)), ""), loc=loc, extra={"resistance_ohm": ohms, "voltage_v": v_max, "power_mw": round(p_w * 1000, 2)}))

    elif cond == "opamp_class_b_vref_buffer":
        pat, vref_re = e.match_criteria.get("part_regex") or r"(?i)\bLM(?:321|358|324)[A-Z0-9-]*\b", re.compile(r"(?i)(?:VREF|VGND|VMID|2V5|2\.5V|1V65|HALF|AGND_REF|BIAS)")
        for cid, _, des, pblob, _, loc in active:
            if not re.search(pat, pblob):
                continue
            pins, meta = cp.get(cid, {}), doc.component_pin_meta.get(cid, {})
            out_nets = [(pins.get(p) or "").strip() for p, i in meta.items() if str(i.get("name") or "").strip().upper().startswith("OUT") or str(i.get("name") or "").strip().upper() in ("VOUT", "OUTPUT")]
            in_m = {(pins.get(p) or "").strip().upper() for p, i in meta.items() if str(i.get("name") or "").strip().upper() in ("IN-", "-IN", "IN1-", "IN2-", "INA-", "INB-")}
            for net in (n for n in out_nets if n and (vref_re.search(n) or n.upper() in in_m)):
                if not any((r := parse_resistance_ohm(rc)) is not None and 200.0 <= r <= 4700.0 for rc in _net_passives_to_gnd(net, doc, cp, n2c, "R")):
                    out.append(_hit(e, f"乙类运放虚地交越死区风险：{des} 缓冲输出 '{net}' 未检测到 1kΩ–2.2kΩ 对地假负载下拉电阻，电流换向时易在后级产生交越台阶。", "NEEDS_MANUAL_CHECK", des=[des], net=net, loc=loc))

    elif cond == "through_hole_sma_rf":
        rf_re = re.compile(r"(?i)(?:RF|ANT|50OHM|LNA|PA|SMA|COAX|TX|RX)")
        for cid, _, des, pblob, kblob, loc in active:
            blob = f"{pblob} {kblob}".upper()
            if "SMA" not in blob or any(k in blob for k in ("EDGE", "ENDLAUNCH", "END-LAUNCH", "SMD", "SIDE")):
                continue
            is_th = any(k in blob for k in ("TH", "DIP", "STRAIGHT", "VERTICAL", "THROUGH")) or any(p.hole is not None and not is_ground_net_name(p.net_name) for p in pads_map.get(cid, []))
            sig = [n for n in cp.get(cid, {}).values() if n and not is_ground_net_name(n)]
            if is_th and any(rf_re.search(n) for n in sig):
                out.append(_hit(e, f"直插立式 SMA 阻抗突变风险：{des} 为通孔直插 SMA 且连接射频网络 '{sig[0]}'，建议改用侧插贴片 SMA 并加 L2 反焊盘。", "CONFIRMED", des=[des], net=sig[0], loc=loc))

    elif cond == "ac_coupling_missing_bias":
        ana_re, in_re = re.compile(r"(?i)(?:OPAMP|LM358|LM324|LM321|TL07|TL08|TL97|OPA\d|NE5532|MCP60|MCP32|ADS1|ADC|AD8\d{2})"), re.compile(r"(?i)^(?:IN\+|IN-|\+IN|-IN|IN\d[+-]|AIN\d*|ADC_IN\d*)$")
        for cid, _, des, pblob, _, loc in active:
            if not ana_re.search(pblob):
                continue
            pins = cp.get(cid, {})
            for pnum, info in doc.component_pin_meta.get(cid, {}).items():
                pname, net = str(info.get("name") or "").strip(), (pins.get(pnum) or "").strip()
                if not in_re.fullmatch(pname) or not net or is_ground_net_name(net) or is_positive_power_rail(net):
                    continue
                others = [doc.components[o] for o in n2c.get(net, ()) if o in doc.components and o != cid and not _is_dnp(doc.components[o])]
                if others and all(_is_passive(o, _part_blob(o), "C") for o in others):
                    out.append(_hit(e, f"隔直电容后缺失直流偏置：{des} 输入脚 {pname} ('{net}') 仅接电容无偏置电阻，易因偏置电流漂移撞轨。", "NEEDS_MANUAL_CHECK", des=[des, *(o.designator or o.id for o in others[:2])], net=net, loc=loc))

    elif cond == "unused_opamp_floating":
        pat, ch_re = e.match_criteria.get("part_regex") or r"(?i)\b(?:LM358|LM324|TL072|TL074|TL972|NE5532|OPA2\d{3}|OPA4\d{3})\b", re.compile(r"(?i)^(?:IN|OUT)([1-4A-D])([+-])?$")
        for cid, _, des, pblob, _, loc in active:
            if not re.search(pat, pblob):
                continue
            pins, chs = cp.get(cid, {}), {}
            for pnum, info in doc.component_pin_meta.get(cid, {}).items():
                if m := ch_re.fullmatch(str(info.get("name") or "").strip()):
                    chs.setdefault(m.group(1).upper(), {})[f"IN{m.group(2)}" if m.group(2) else "OUT"] = (pins.get(pnum) or "").strip()
            flt = sorted(c for c, mp in chs.items() if "IN+" in mp and "IN-" in mp and not mp.get("IN+") and not mp.get("IN-"))
            if len(chs) >= 2 and any(any(mp.values()) for mp in chs.values()) and flt:
                out.append(_hit(e, f"闲置运放通道悬空：{des} 通道 {', '.join(flt)} 的 IN+/IN- 未端接，易引发轨到轨自激振荡与串扰。", "CONFIRMED", des=[des], loc=loc, extra={"floating_channels": flt}))

    elif cond == "floating_control_pin":
        ctrl = {"EN", "CE", "SHDN", "BOOT0", "NRST", "RESET", "RST", "NRESET"}
        for cid, comp, des, pblob, _, loc in active:
            if _is_passive(comp, pblob, "C") or _is_passive(comp, pblob, "R") or re.match(r"^(?:J|P|H|CN|CON|TP|SW|KEY|BTN)\d", des.upper()):
                continue
            pins = cp.get(cid, {})
            for pnum, info in doc.component_pin_meta.get(cid, {}).items():
                pname = str(info.get("name") or "").strip().upper()
                if pname not in ctrl:
                    continue
                net = (pins.get(pnum) or "").strip()
                if not net or (not is_positive_power_rail(net) and not is_ground_net_name(net) and not any(o != cid for o in n2c.get(net, ()))):
                    out.append(_hit(e, f"高阻控制引脚悬空：{des} 的 {pname} (Pin {pnum}) 未连接上拉/下拉或驱动网络，易导致随机掉电或启动失败。", "CONFIRMED", des=[des], net=net, loc=loc, extra={"pin_num": pnum, "pin_name": pname}))

    elif cond == "split_gnd_ferrite_bridge":
        for cid, _, des, pblob, _, loc in active:
            if not (des.upper().startswith("FB") or any(k in pblob.upper() for k in ("FERRITE", "BEAD", "BLM", "MPZ"))):
                continue
            gnds = sorted({n.strip().upper() for n in cp.get(cid, {}).values() if n and is_ground_net_name(n)})
            if len(gnds) >= 2:
                out.append(_hit(e, f"分割地磁珠桥接陷阱：{des} 用磁珠连接不同地平面 {' / '.join(gnds)}，高频易引发地弹与 EMI 超标，建议统一地平面或单点 0Ω 桥接。", "CONFIRMED", des=[des], net="/".join(gnds), loc=loc, extra={"ground_domains": gnds}))

    elif cond == "decap_asymmetric_thermal":
        from shapely.geometry import Point, box as shapely_box
        from rf_pilot.eprj3.geometry import fill_to_geometry, parse_complex_polygon

        lines_by_ln: dict[tuple[int, str], list[tuple[float, float, float, float, float]]] = {}
        for ln in doc.lines.values():
            if ln.net_name:
                lines_by_ln.setdefault((ln.layer_id, ln.net_name.upper()), []).append(
                    (ln.start_x, ln.start_y, ln.end_x, ln.end_y, float(ln.width))
                )
        solid_geoms_by_ln: dict[tuple[int, str], list[tuple[tuple[float, float, float, float], Any]]] = {}
        for fl in doc.fills.values():
            if fl.fill_style == 0 and fl.net_name:
                try:
                    fg = fill_to_geometry(fl)
                except (ValueError, TypeError, GEOSException) as exc:
                    logger.debug("Skipping malformed FILL %s in pitfall audit: %s", fl.id, exc)
                    fg = None
                if (fg is None or fg.is_empty) and len(fl.path) == 4 and all(isinstance(v, (int, float)) for v in fl.path):
                    x0, y0, x1, y1 = (float(v) for v in fl.path)
                    fg = shapely_box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
                if fg is not None and not fg.is_empty:
                    solid_geoms_by_ln.setdefault((fl.layer_id, fl.net_name.upper()), []).append((fg.bounds, fg))
        for pr in doc.pours.values():
            if pr.net_name and pr.raw:
                meta_txt = " ".join(f"{k}:{v}" for k, v in pr.raw.items() if k not in ("path", "pourFill")).upper()
                if any(k in meta_txt for k in ("DIRECT", "SPOKE: FALSE", "THERMAL: FALSE", "DIRECT_CONNECT")):
                    try:
                        pg = parse_complex_polygon(pr.path)
                    except (ValueError, TypeError, GEOSException) as exc:
                        logger.debug("Skipping malformed POUR %s in pitfall audit: %s", pr.id, exc)
                        pg = None
                    if pg is not None and not pg.is_empty:
                        solid_geoms_by_ln.setdefault((pr.layer_id, pr.net_name.upper()), []).append((pg.bounds, pg))

        def _pad_is_direct_solid(p: PadPrimitive) -> bool:
            if str((p.raw or {}).get("connectMode") or "").upper() == "DIRECT":
                return True
            cands = solid_geoms_by_ln.get((p.layer_id, (p.net_name or "").upper()))
            if not cands:
                return False
            pt = Point(p.center_x, p.center_y)
            return any(bx0 <= p.center_x <= bx1 and by0 <= p.center_y <= by1 and g.contains(pt) for (bx0, by0, bx1, by1), g in cands)

        tombstone_hits: list[tuple[str, str, tuple[float, float], list[float], list[bool]]] = []
        for cid, comp, des, pblob, kblob, loc in active:
            if not (_is_passive(comp, pblob, "C") or _is_passive(comp, pblob, "R")) or not re.search(r"(?i)(?<![0-9])(?:0402|0603)(?![0-9])", kblob):
                continue
            pads = [p for p in pads_map.get(cid, []) if p.hole is None]
            if len(pads) != 2:
                continue
            (w1, s1), (w2, s2) = [
                (max((w for sx, sy, ex, ey, w in lines_by_ln.get((p.layer_id, (p.net_name or "").upper()), ()) if min(math.hypot(sx - p.center_x, sy - p.center_y), math.hypot(ex - p.center_x, ey - p.center_y)) <= 20.0), default=0.0), _pad_is_direct_solid(p))
                for p in pads
            ]
            if ((s1 != s2) and min(w1 if not s1 else 999.0, w2 if not s2 else 999.0) <= 10.0) or (w1 > 0 and w2 > 0 and max(w1, w2) >= 28.0 and min(w1, w2) <= 8.0 and max(w1, w2) / min(w1, w2) >= 3.5):
                tombstone_hits.append((des, pads[0].net_name or pads[1].net_name, loc, [round(w1, 2), round(w2, 2)], [s1, s2]))
        if len(tombstone_hits) <= 3:
            for des, tnet, loc, pws, pds in tombstone_hits:
                out.append(_hit(e, f"贴片器件散热不均立碑风险：{des} 两端焊盘铜箔热容严重不对称，回流焊易发生立碑或虚焊，请启用十字花热焊盘。", "CONFIRMED", des=[des], net=tnet, loc=loc, extra={"pad_widths_mil": pws, "pad_direct_solid": pds}))
        else:
            all_des = [h[0] for h in tombstone_hits]
            out.append(_hit(e, f"贴片器件散热不均立碑风险：共 {len(tombstone_hits)} 颗贴片器件（{', '.join(all_des[:6])} 等）两端焊盘铜箔热容严重不对称，建议统一启用十字花热焊盘（DIVERGENCE）。", "CONFIRMED", des=all_des[:10], net=tombstone_hits[0][1], loc=tombstone_hits[0][2], extra={"affected_count": len(tombstone_hits), "affected_designators": all_des[:25]}))

    elif cond == "legacy_ldo_mlcc_esr":
        pat, cer_re, dmp_re = e.match_criteria.get("part_regex") or r"(?i)\b(?:AMS1117|LM1117|LD1117|NCP1117)[A-Z0-9-]*\b", re.compile(r"(?i)(?:MLCC|X5R|X7R|X6S|C0G|NP0|CERAMIC)"), re.compile(r"(?i)(?:TANT|TAJ[A-E]|ELEC|ALUM|POLYMER|ESR)")
        for cid, _, des, pblob, _, loc in active:
            if not re.search(pat, pblob):
                continue
            _, vout = _find_pin(cid, doc, cp.get(cid, {}), ("VOUT", "OUT", "VO"), "2")
            if not vout or is_ground_net_name(vout):
                continue
            caps = _net_passives_to_gnd(vout, doc, cp, n2c, "C")
            blobs = [f"{_part_blob(c)} {c.attrs.get('Description', '')}" for c in caps]
            if caps and all(cer_re.search(b) for b in blobs) and not any(dmp_re.search(b) for b in blobs):
                out.append(_hit(e, f"老型号 1117 纯 MLCC 输出振荡风险：{des} 输出 '{vout}' 仅使用超低 ESR 陶瓷电容（{', '.join(c.designator or c.id for c in caps[:3])}），建议改用钽电容/串联阻尼电阻或陶瓷稳定 LDO。", "NEEDS_MANUAL_CHECK", des=[des, *(c.designator or c.id for c in caps[:3])], net=vout, loc=loc))

    elif cond == "rf_series_cap_srf":
        rf_re = re.compile(r"(?i)(?:RF|ANT|50OHM|LNA|PA)")
        for cid, comp, des, pblob, kblob, loc in active:
            if not _is_passive(comp, pblob, "C") or not re.search(r"(?i)(?<![0-9])(?:0603|0805|1206)(?![0-9])", kblob):
                continue
            nets = [n.strip() for n in cp.get(cid, {}).values() if n and n.strip()]
            if len(nets) >= 2 and not any(is_ground_net_name(n) or is_positive_power_rail(n) for n in nets) and any(rf_re.search(n) for n in nets) and (cf := parse_capacitance_farad(comp)) is not None and cf >= 9.5e-11:
                out.append(_hit(e, f"射频隔直电容超自谐振频率风险：{des} ({cf * 1e12:g}pF, {kblob}) 串联在射频网络 '{nets[0]}'，建议改用 0402 10–22pF C0G 电容。", "CONFIRMED", des=[des], net=nets[0], loc=loc, extra={"capacitance_pf": round(cf * 1e12, 2)}))

    elif cond in ("", "regex_match"):
        mc = e.match_criteria
        part_re, pkg_re, net_re = mc.get("part_regex", "").strip(), mc.get("package_regex", "").strip(), mc.get("net_regex", "").strip()
        try:
            cp_re, ck_re, cn_re = (re.compile(part_re) if part_re else None), (re.compile(pkg_re) if pkg_re else None), (re.compile(net_re) if net_re else None)
        except re.error as exc:
            raise PitfallMemoryError(f"Pitfall '{e.id}' has invalid regex: {exc}") from exc
        if cp_re or ck_re or cn_re:
            if not cp_re and not ck_re and cn_re:
                out.extend(_hit(e, f"踩坑记忆库命中 [{e.id}]：网络 '{net}' 触发「{e.title}」。建议：{e.recommendation}", "NEEDS_MANUAL_CHECK", net=net) for net in sorted({n for pm in cp.values() for n in pm.values() if n}) if cn_re.search(net))
            else:
                for cid, _, des, pblob, kblob, loc in active:
                    if (cp_re and not cp_re.search(pblob)) or (ck_re and not ck_re.search(kblob)):
                        continue
                    mnet = next((n for n in cp.get(cid, {}).values() if n and cn_re.search(n)), "") if cn_re else ""
                    if cn_re and not mnet:
                        continue
                    out.append(_hit(e, f"踩坑记忆库命中 [{e.id}]：{des} 触发「{e.title}」。建议：{e.recommendation}", "CONFIRMED" if (cp_re and ck_re) else "NEEDS_MANUAL_CHECK", des=[des], net=mnet, loc=loc))
    return out


def audit_board_pitfalls(
    doc: PcbDocument, *, project_path: str | Path | None = None, profile: str | list[str] | ResolvedEngineerProfile | None = None,
    user_store_path: str | Path | None = None, fast_scan: bool = False, include_pinout_audit: bool = True,
) -> list[PitfallFinding]:
    """Run layered deterministic pitfall rules + package pinout audit, optionally prioritized by profile."""
    proj = project_path if project_path is not None else getattr(doc, "source_path", None)
    all_entries = load_pitfalls(project_path=proj, user_store_path=user_store_path, include_disabled=True)
    entries, disabled_ids = [e for e in all_entries if e.enabled], {e.id for e in all_entries if not e.enabled}
    comp_pins, net_to_comps, comp_pads = _collect_comp_pin_nets(doc)
    active = [(cid, c, (c.designator or cid).strip(), _part_blob(c), _pkg_blob(c), (round(c.x, 2), round(c.y, 2))) for cid, c in doc.components.items() if not _is_dnp(c)]

    findings: list[PitfallFinding] = []
    if include_pinout_audit and any(e.match_criteria.get("pin_condition") == "pinout_truth_table" for e in entries):
        for pf in audit_package_pinout_mismatches(doc):
            fam = str(pf.metrics.get("family") or "")
            if (fam == "LM317" and "lm317_package_pinout_swap" in disabled_ids) or (fam != "LM317" and "linear_reg_package_pinout_mismatch" in disabled_ids):
                continue
            findings.append(pf)
    for entry in entries:
        if (entry.match_criteria.get("pin_condition") or "").strip().lower() != "pinout_truth_table":
            findings.extend(_eval_pitfall_entry(entry, doc, active, comp_pins, net_to_comps, comp_pads))
    if profile is not None:
        rprof = profile if isinstance(profile, ResolvedEngineerProfile) else resolve_engineer_profile(profile, project_path=proj, user_store_path=user_store_path)
        return apply_profile_to_findings(findings, rprof, fast_scan=fast_scan)
    return findings


# ---------------------------------------------------------------------------
# Unified Tool Backend (MCP `#39 manage_pitfall_memory` & CLI `rf-pilot pitfalls`)
# ---------------------------------------------------------------------------

def manage_pitfall_memory(
    action: str, *, query: str = "", pitfall_id: str = "", pitfall_data: dict[str, Any] | None = None,
    profile: str | list[str] | None = None, profile_data: dict[str, Any] | None = None, profile_name: str = "",
    project_path: str | Path | None = None, doc: PcbDocument | None = None, scope: str = "project",
    category: str = "", tag: str = "", severity: str = "", top_k: int = 5, fast_scan: bool = False,
    include_disabled: bool = False, user_store_path: str | Path | None = None,
) -> dict[str, Any]:
    """Unified JSON-serializable backend for Pitfall Memory & Custom Engineer Profiles."""
    act = (action or "").strip().lower()
    try:
        if act == "list":
            entries = load_pitfalls(project_path=project_path, user_store_path=user_store_path, include_disabled=include_disabled)
            entries = [e for e in entries if (not category or e.category.lower() == category.strip().lower()) and (not severity or e.severity.upper() == severity.strip().upper()) and (not tag or any(t.lower() == tag.strip().lower() for t in e.tags))]
            return {"ok": True, "action": act, "count": len(entries), "pitfalls": [e.to_dict() for e in entries]}
        if act == "search":
            hits = search_pitfalls_bm25(query, project_path=project_path, user_store_path=user_store_path, top_k=top_k, category=category or None, tag=tag or None, profile=profile, include_disabled=include_disabled)
            return {"ok": True, "action": act, "query": query, "count": len(hits), "results": hits}
        if act == "add":
            return {"action": act, **add_pitfall(pitfall_data or {}, scope=scope, project_path=project_path, user_store_path=user_store_path)}
        if act in ("disable", "enable"):
            return {"action": act, **set_pitfall_enabled(pitfall_id, enabled=(act == "enable"), scope=scope, project_path=project_path, user_store_path=user_store_path)}
        if act == "audit":
            if (target_doc := doc) is None:
                if not project_path or not (epcb2s := find_epcb2_files(project_path)):
                    return {"ok": False, "action": act, "error": "audit requires doc or a valid EasyEDA project_path."}
                target_doc = parse_epcb2(epcb2s[0])
            proj_ctx = project_path or target_doc.source_path
            rprof = resolve_engineer_profile(profile, project_path=proj_ctx, user_store_path=user_store_path) if profile is not None else None
            raw_fs = audit_board_pitfalls(target_doc, project_path=proj_ctx, profile=None, user_store_path=user_store_path)
            final_fs = apply_profile_to_findings(raw_fs, rprof, fast_scan=fast_scan) if rprof is not None else raw_fs
            out: dict[str, Any] = {"ok": True, "action": act, "finding_count": len(final_fs), "pinout_mismatch_count": sum(1 for f in final_fs if f.code == RULE_PACKAGE_PINOUT_MISMATCH), "findings": [f.to_dict() for f in final_fs]}
            if rprof is not None:
                out["engineer_profile"] = build_profile_focus_metadata(rprof, fast_scan=fast_scan, total_findings=len(raw_fs), kept_findings=len(final_fs))
            return out
        if act == "list_profiles":
            profs = load_profiles(project_path=project_path, user_store_path=user_store_path)
            return {"ok": True, "action": act, "count": len(profs), "profiles": [p.to_dict() for p in profs.values()]}
        if act == "resolve_profile":
            return {"ok": True, "action": act, "profile": resolve_engineer_profile(profile if profile is not None else (profile_name or None), project_path=project_path, user_store_path=user_store_path).to_dict()}
        if act == "save_profile":
            return {"action": act, **save_custom_profile(profile_data or {}, scope=scope, project_path=project_path, user_store_path=user_store_path)}
        if act == "delete_profile":
            return {"action": act, **delete_custom_profile(profile_name or (profile if isinstance(profile, str) else ""), scope=scope, project_path=project_path, user_store_path=user_store_path)}
        return {"ok": False, "action": act, "error": f"Unknown action '{action}'. Expected: list, search, add, disable, enable, audit, list_profiles, resolve_profile, save_profile, delete_profile."}
    except (PitfallMemoryError, FileNotFoundError, OSError, ValueError, re.error) as exc:
        return {"ok": False, "action": act, "error": str(exc)}
