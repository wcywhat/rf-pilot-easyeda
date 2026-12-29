"""Project / Team Engineering Rules Charter (`rfpilot.rules.yaml`) loader, validator & auditor.

Allows hardware teams to codify house design rules (forbidden packages like `0201`/`BGA`,
default PCB fab process limits, preferred/blacklisted LCSC or MPN parts, silkscreen
minimum font size, and steady-state thermal temperature-rise ceilings) in a zero-dependency
YAML file placed in any EasyEDA project directory.

Key invariants:
- Pure-Python deterministic YAML subset parser (zero external dependency required in
  `pyproject.toml`; identical strict duplicate-key/tab validation across all environments).
- Team rules strictly TIGHTEN `BoardConstraintSet` floors and NEVER relax physical limits.
- Strictly deterministic validation: rejects malformed schemas, duplicate keys, tabs,
  and non-finite values with `TeamRulesValidationError`.
"""

from __future__ import annotations

import fnmatch
import json
import logging
import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from shapely.errors import GEOSException
from shapely.strtree import STRtree

from ..eprj3.geometry import (
    arc_to_geometry,
    fill_to_geometry,
    line_to_geometry,
    pad_to_geometry,
    via_to_geometry,
)
from ..eprj3.parser import PcbDocument
from .fixer import _board_bounds_polygon
from .rlc_audit import is_component_dnp

logger = logging.getLogger(__name__)

TEAM_RULES_FILENAMES: tuple[str, ...] = ("rfpilot.rules.yaml", ".rfpilot.rules.yaml", "rfpilot.rules.yml")

RULE_FORBIDDEN_PACKAGE = "TEAM_RULE_FORBIDDEN_PACKAGE"
RULE_FORBIDDEN_PART = "TEAM_RULE_FORBIDDEN_PART"
RULE_FAB_PROCESS = "TEAM_RULE_FAB_PROCESS_VIOLATION"
RULE_SILKSCREEN_TOO_SMALL = "TEAM_RULE_SILKSCREEN_TOO_SMALL"
RULE_THERMAL_LIMIT = "TEAM_RULE_THERMAL_LIMIT_EXCEEDED"

_FAMILY_PREFIX_PACKAGES = ("BGA", "QFN", "DFN", "CSP", "LGA", "WLCSP")
_KNOWN_FILE_SUFFIXES = {".epcb2", ".eprj3", ".epru", ".epro2", ".esch2", ".yaml", ".yml", ".json"}


class TeamRulesValidationError(ValueError):
    """Raised when an `rfpilot.rules.yaml` file fails syntax or schema validation."""


@dataclass(frozen=True)
class FabProcessLimits:
    default_fab: str = "JLCPCB"
    min_trace_mil: float = 5.0
    min_space_mil: float = 5.0
    min_via_drill_mil: float = 11.8
    min_annular_ring_mil: float = 3.9
    min_edge_clearance_mil: float = 11.8


@dataclass(frozen=True)
class SilkscreenLimits:
    min_font_size_mil: float = 25.0
    min_line_width_mil: float = 4.5


@dataclass(frozen=True)
class ThermalLimits:
    ambient_c: float = 25.0
    max_tj_warn_c: float = 100.0
    max_tj_critical_c: float = 125.0
    max_temp_rise_c: float = 75.0


@dataclass(frozen=True)
class TeamRulesConfig:
    schema_version: int = 1
    team_name: str = ""
    source_path: str | None = None
    engineer_profile: tuple[str, ...] = ()
    forbidden_packages: tuple[str, ...] = ()
    fab_process_limits: FabProcessLimits = field(default_factory=FabProcessLimits)
    preferred_parts_whitelist: tuple[str, ...] = ()
    forbidden_parts_blacklist: tuple[str, ...] = ()
    silkscreen: SilkscreenLimits = field(default_factory=SilkscreenLimits)
    thermal: ThermalLimits = field(default_factory=ThermalLimits)

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "team_name": self.team_name,
            "source_path": self.source_path,
            "engineer_profile": list(self.engineer_profile),
            "forbidden_packages": list(self.forbidden_packages),
            "fab_process_limits": asdict(self.fab_process_limits),
            "preferred_parts_whitelist": list(self.preferred_parts_whitelist),
            "forbidden_parts_blacklist": list(self.forbidden_parts_blacklist),
            "silkscreen": asdict(self.silkscreen),
            "thermal": asdict(self.thermal),
        }


@dataclass
class TeamRuleIssue:
    code: str
    severity: str
    confidence: str
    category: str
    message: str
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# Pure-Python YAML subset parser (zero external dependency; PyYAML auto-used if available)
# ---------------------------------------------------------------------------

def _strip_yaml_comment(raw: str) -> str:
    in_single = False
    in_double = False
    escaped = False
    for i, ch in enumerate(raw):
        if escaped:
            escaped = False
            continue
        if in_double and ch == "\\":
            escaped = True
            continue
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            if i == 0 or raw[i - 1].isspace():
                return raw[:i].rstrip()
    return raw.rstrip()


def _split_top_level(inner: str, sep: str = ",") -> list[str]:
    parts: list[str] = []
    buf: list[str] = []
    q: str | None = None
    depth = 0
    escaped = False
    for ch in inner:
        if escaped:
            buf.append(ch)
            escaped = False
            continue
        if q == '"' and ch == "\\":
            buf.append(ch)
            escaped = True
            continue
        if q:
            buf.append(ch)
            if ch == q:
                q = None
            continue
        if ch in ("'", '"'):
            q = ch
            buf.append(ch)
        elif ch in ("[", "{"):
            depth += 1
            buf.append(ch)
        elif ch in ("]", "}"):
            depth = max(0, depth - 1)
            buf.append(ch)
        elif ch == sep and depth == 0:
            parts.append("".join(buf).strip())
            buf = []
        else:
            buf.append(ch)
    if q is not None:
        raise TeamRulesValidationError(f"Unterminated quoted string in YAML: {inner!r}")
    if buf:
        parts.append("".join(buf).strip())
    return parts


def _split_key_value_line(text_l: str, ln_no: int) -> tuple[str, str]:
    """Split a YAML `key: value` entry while respecting quoted keys containing colons."""
    q: str | None = None
    escaped = False
    for i, ch in enumerate(text_l):
        if escaped:
            escaped = False
            continue
        if q == '"' and ch == "\\":
            escaped = True
            continue
        if q:
            if ch == q:
                q = None
            continue
        if ch in ("'", '"') and i == 0:
            q = ch
            continue
        if ch == ":":
            if i + 1 == len(text_l) or text_l[i + 1].isspace():
                raw_key = text_l[:i].strip()
                val_part = text_l[i + 1 :].strip()
                parsed_key = _parse_yaml_quoted_or_plain_key(raw_key, ln_no)
                return parsed_key, val_part
    raise TeamRulesValidationError(f"Line {ln_no}: Expected 'key: value' mapping entry, got {text_l!r}.")


def _parse_yaml_quoted_string(s: str) -> str:
    quote = s[0]
    if quote == '"':
        # Find the matching closing quote, respecting backslash escapes
        out: list[str] = []
        i = 1
        while i < len(s):
            ch = s[i]
            if ch == "\\":
                if i + 1 >= len(s):
                    raise TeamRulesValidationError(f"Invalid trailing backslash in double-quoted string: {s!r}")
                nxt = s[i + 1]
                esc_map = {'"': '"', "\\": "\\", "n": "\n", "t": "\t", "r": "\r", "/": "/"}
                out.append(esc_map.get(nxt, nxt))
                i += 2
                continue
            if ch == '"':
                if i != len(s) - 1:
                    raise TeamRulesValidationError(f"Unexpected trailing characters after quoted string: {s!r}")
                return "".join(out)
            out.append(ch)
            i += 1
        raise TeamRulesValidationError(f"Unterminated double-quoted string: {s!r}")
    # Single-quoted YAML string (`''` escapes a literal `'`)
    out_s: list[str] = []
    i = 1
    while i < len(s):
        ch = s[i]
        if ch == "'":
            if i + 1 < len(s) and s[i + 1] == "'":
                out_s.append("'")
                i += 2
                continue
            if i != len(s) - 1:
                raise TeamRulesValidationError(f"Unexpected trailing characters after single-quoted string: {s!r}")
            return "".join(out_s)
        out_s.append(ch)
        i += 1
    raise TeamRulesValidationError(f"Unterminated single-quoted string: {s!r}")


def _parse_yaml_quoted_or_plain_key(raw_key: str, ln_no: int) -> str:
    if not raw_key:
        raise TeamRulesValidationError(f"Line {ln_no}: Empty mapping key.")
    if raw_key[0] in ('"', "'"):
        key = _parse_yaml_quoted_string(raw_key)
    else:
        key = raw_key
    if not key.strip():
        raise TeamRulesValidationError(f"Line {ln_no}: Empty mapping key.")
    return key


_SPECIAL_FLOATS: dict[str, float] = {
    ".nan": float("nan"),
    "nan": float("nan"),
    ".inf": float("inf"),
    "+.inf": float("inf"),
    "inf": float("inf"),
    "+inf": float("inf"),
    "-.inf": float("-inf"),
    "-inf": float("-inf"),
}


def _json_loads_no_duplicates(s: str) -> Any:
    def _pairs_hook(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        out: dict[str, Any] = {}
        for k, v in pairs:
            if k in out:
                raise TeamRulesValidationError(f"Duplicate key '{k}' in JSON/YAML mapping.")
            out[k] = v
        return out

    return json.loads(s, object_pairs_hook=_pairs_hook)


def _assert_single_delimited_container(s: str, open_ch: str, close_ch: str) -> None:
    """Verify `s` begins with `open_ch` and closes with its matching `close_ch` at the final character."""
    depth = 0
    q: str | None = None
    escaped = False
    for idx, ch in enumerate(s):
        if escaped:
            escaped = False
            continue
        if q == '"' and ch == "\\":
            escaped = True
            continue
        if q:
            if ch == q:
                q = None
            continue
        if ch in ("'", '"'):
            q = ch
        elif ch == open_ch:
            depth += 1
        elif ch == close_ch:
            depth -= 1
            if depth == 0 and idx != len(s) - 1:
                raise TeamRulesValidationError(
                    f"Unexpected trailing characters after closing '{close_ch}' in YAML: {s!r}"
                )
    if depth != 0 or q is not None:
        raise TeamRulesValidationError(f"Unbalanced '{open_ch}...{close_ch}' container in YAML: {s!r}")


def _parse_inline_mapping(s: str) -> dict[str, Any]:
    _assert_single_delimited_container(s, "{", "}")
    inner = s[1:-1].strip()
    if not inner:
        return {}
    # Fast path for valid strict JSON mappings (rejecting duplicate keys!)
    try:
        parsed = _json_loads_no_duplicates(s)
        if isinstance(parsed, dict):
            return parsed
    except json.JSONDecodeError:
        pass
    # YAML flow mapping: `{ ambient_c: 30, max_tj_warn_c: 90 }`
    out: dict[str, Any] = {}
    for entry in _split_top_level(inner, sep=","):
        if not entry:
            continue
        k, v_str = _split_key_value_line(entry, 0)
        if k in out:
            raise TeamRulesValidationError(f"Duplicate key '{k}' in inline YAML mapping.")
        out[k] = _parse_yaml_scalar(v_str) if v_str else None
    return out


def _parse_yaml_scalar(token: str) -> Any:
    s = token.strip()
    if not s or s.lower() in ("null", "~", "none"):
        return None
    if s[0] in ('"', "'"):
        return _parse_yaml_quoted_string(s)
    if s.lower() == "true":
        return True
    if s.lower() == "false":
        return False
    if s.startswith("[") and s.endswith("]"):
        _assert_single_delimited_container(s, "[", "]")
        inner = s[1:-1].strip()
        if not inner:
            return []
        return [_parse_yaml_scalar(p) for p in _split_top_level(inner, sep=",") if p]
    if s.startswith("{") and s.endswith("}"):
        return _parse_inline_mapping(s)
    # Preserve leading-zero multi-digit codes (e.g. unquoted SMD packages `0201`, `01005`, `0402`) as strings!
    if re.fullmatch(r"0\d+", s):
        return s
    if re.fullmatch(r"[+-]?\d+", s):
        return int(s)
    if re.fullmatch(r"[+-]?(?:(?:\d+\.\d*|\.\d+)(?:[eE][+-]?\d+)?|\d+[eE][+-]?\d+)", s):
        return float(s)
    if s.lower() in _SPECIAL_FLOATS:
        return _SPECIAL_FLOATS[s.lower()]
    return s


def _parse_yaml_lite(text: str) -> dict[str, Any]:
    """Deterministic pure-Python YAML parser supporting nested/inline mappings, lists & scalars."""
    clean_text = text.lstrip("\ufeff")
    stripped = clean_text.strip()
    if not stripped:
        return {}
    if stripped.startswith("{"):
        parsed = _parse_inline_mapping(stripped)
        if not isinstance(parsed, dict):
            raise TeamRulesValidationError("Root of rfpilot.rules.yaml must be a mapping/object.")
        return parsed

    cleaned_lines: list[tuple[int, int, str]] = []
    for idx, raw_line in enumerate(clean_text.splitlines(), start=1):
        if "\t" in raw_line[: len(raw_line) - len(raw_line.lstrip(" \t"))]:
            raise TeamRulesValidationError(f"Line {idx}: Tabs are forbidden in YAML indentation.")
        no_comment = _strip_yaml_comment(raw_line)
        if not no_comment.strip() or no_comment.strip() in ("---", "..."):
            continue
        indent = len(no_comment) - len(no_comment.lstrip(" "))
        cleaned_lines.append((idx, indent, no_comment.strip()))

    if not cleaned_lines:
        return {}

    def _parse_block(pos: int, base_indent: int) -> tuple[Any, int]:
        ln_no, indent, content = cleaned_lines[pos]
        if content.startswith("- ") or content == "-":
            items: list[Any] = []
            while pos < len(cleaned_lines):
                ln_no, ind, text_l = cleaned_lines[pos]
                if ind < base_indent:
                    break
                if ind > base_indent:
                    raise TeamRulesValidationError(f"Line {ln_no}: Unexpected list indentation ({ind} > {base_indent}).")
                if not (text_l.startswith("- ") or text_l == "-"):
                    break
                rest = text_l[2:].strip() if text_l.startswith("- ") else ""
                pos += 1
                if rest:
                    items.append(_parse_yaml_scalar(rest))
                elif pos < len(cleaned_lines) and cleaned_lines[pos][1] > base_indent:
                    child, pos = _parse_block(pos, cleaned_lines[pos][1])
                    items.append(child)
                else:
                    items.append(None)
            return items, pos

        mapping: dict[str, Any] = {}
        while pos < len(cleaned_lines):
            ln_no, ind, text_l = cleaned_lines[pos]
            if ind < base_indent:
                break
            if ind > base_indent:
                raise TeamRulesValidationError(f"Line {ln_no}: Unexpected mapping indentation ({ind} > {base_indent}).")
            if text_l.startswith("- "):
                break
            key, val_str = _split_key_value_line(text_l, ln_no)
            if key in mapping:
                raise TeamRulesValidationError(f"Line {ln_no}: Duplicate key '{key}' in rfpilot.rules.yaml.")
            pos += 1
            if val_str:
                mapping[key] = _parse_yaml_scalar(val_str)
            elif pos < len(cleaned_lines) and cleaned_lines[pos][1] > base_indent:
                child, pos = _parse_block(pos, cleaned_lines[pos][1])
                mapping[key] = child
            else:
                mapping[key] = None
        return mapping, pos

    result, next_pos = _parse_block(0, cleaned_lines[0][1])
    if next_pos != len(cleaned_lines):
        raise TeamRulesValidationError(f"Line {cleaned_lines[next_pos][0]}: Trailing unparsed YAML block.")
    if not isinstance(result, dict):
        raise TeamRulesValidationError("Root of rfpilot.rules.yaml must be a mapping/object.")
    return result


def parse_yaml_text(text: str) -> dict[str, Any]:
    """Parse YAML text deterministically with identical strict rules whether PyYAML is installed or not."""
    clean_text = text.lstrip("\ufeff")
    # Enforce tab indentation check consistently before any parser runs
    for idx, raw_line in enumerate(clean_text.splitlines(), start=1):
        if "\t" in raw_line[: len(raw_line) - len(raw_line.lstrip(" \t"))]:
            raise TeamRulesValidationError(f"Line {idx}: Tabs are forbidden in YAML indentation.")
    return _parse_yaml_lite(clean_text)


# ---------------------------------------------------------------------------
# Strict Schema Validation
# ---------------------------------------------------------------------------

_ALLOWED_TOP_KEYS = {
    "schema_version",
    "team_name",
    "engineer_profile",
    "forbidden_packages",
    "fab_process_limits",
    "preferred_parts_whitelist",
    "forbidden_parts_blacklist",
    "silkscreen",
    "thermal",
}
_ALLOWED_FAB_KEYS = {
    "default_fab",
    "min_trace_mil",
    "min_space_mil",
    "min_via_drill_mil",
    "min_annular_ring_mil",
    "min_edge_clearance_mil",
}
_ALLOWED_SILK_KEYS = {"min_font_size_mil", "min_line_width_mil"}
_ALLOWED_THERMAL_KEYS = {"ambient_c", "max_tj_warn_c", "max_tj_critical_c", "max_temp_rise_c"}


def _as_positive_float(val: Any, field_name: str, *, allow_zero: bool = False) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise TeamRulesValidationError(f"Field '{field_name}' must be a number, got {type(val).__name__}.")
    fv = float(val)
    if not math.isfinite(fv):
        raise TeamRulesValidationError(f"Field '{field_name}' must be a finite number, got {fv}.")
    if (allow_zero and fv < 0.0) or (not allow_zero and fv <= 0.0):
        raise TeamRulesValidationError(f"Field '{field_name}' must be {'>= 0' if allow_zero else '> 0'}, got {fv}.")
    return fv


def _as_bounded_float(val: Any, field_name: str, *, min_val: float, max_val: float) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise TeamRulesValidationError(f"Field '{field_name}' must be a number, got {type(val).__name__}.")
    fv = float(val)
    if not math.isfinite(fv) or fv < min_val or fv > max_val:
        raise TeamRulesValidationError(f"Field '{field_name}' must be within [{min_val}, {max_val}], got {fv}.")
    return fv


def _as_optional_str(val: Any, field_name: str, *, default: str = "", allow_empty: bool = True) -> str:
    if val is None:
        return default
    if not isinstance(val, str):
        raise TeamRulesValidationError(f"Field '{field_name}' must be a string, got {type(val).__name__}.")
    s = val.strip()
    if not allow_empty and not s:
        raise TeamRulesValidationError(f"Field '{field_name}' must be a non-empty string.")
    return s


def _as_str_tuple(val: Any, field_name: str) -> tuple[str, ...]:
    if val is None:
        return ()
    if not isinstance(val, (list, tuple)):
        raise TeamRulesValidationError(f"Field '{field_name}' must be a list of strings, got {type(val).__name__}.")
    out: list[str] = []
    for item in val:
        if not isinstance(item, (str, int, float)) or isinstance(item, bool):
            raise TeamRulesValidationError(f"Field '{field_name}' entries must be strings, got {item!r}.")
        s = str(item).strip()
        if s:
            out.append(s)
    return tuple(out)


def validate_team_rules_dict(data: dict[str, Any], *, source_path: str | None = None) -> TeamRulesConfig:
    """Validate a raw parsed dict against the `rfpilot.rules.yaml` v1 schema."""
    if not isinstance(data, dict):
        raise TeamRulesValidationError("Team rules must be a mapping/dict.")
    unknown_top = sorted(set(data.keys()) - _ALLOWED_TOP_KEYS)
    if unknown_top:
        raise TeamRulesValidationError(f"Unknown top-level key(s) in rfpilot.rules.yaml: {', '.join(unknown_top)}")

    schema_ver = data.get("schema_version", 1)
    if isinstance(schema_ver, bool) or not isinstance(schema_ver, int) or schema_ver != 1:
        raise TeamRulesValidationError(f"Unsupported schema_version={schema_ver!r} (expected integer 1).")

    team_name = _as_optional_str(data.get("team_name"), "team_name", default="", allow_empty=True)
    raw_ep = data.get("engineer_profile")
    if raw_ep is None:
        engineer_profile: tuple[str, ...] = ()
    elif isinstance(raw_ep, str):
        engineer_profile = tuple(tok.strip() for tok in raw_ep.split(",") if tok.strip())
    else:
        engineer_profile = _as_str_tuple(raw_ep, "engineer_profile")
    forbidden_packages = _as_str_tuple(data.get("forbidden_packages"), "forbidden_packages")
    preferred_parts = _as_str_tuple(data.get("preferred_parts_whitelist"), "preferred_parts_whitelist")
    forbidden_parts = _as_str_tuple(data.get("forbidden_parts_blacklist"), "forbidden_parts_blacklist")

    fab_raw = data.get("fab_process_limits")
    if fab_raw is None:
        fab_raw = {}
    if not isinstance(fab_raw, dict):
        raise TeamRulesValidationError("'fab_process_limits' must be a mapping.")
    unk_fab = sorted(set(fab_raw.keys()) - _ALLOWED_FAB_KEYS)
    if unk_fab:
        raise TeamRulesValidationError(f"Unknown fab_process_limits key(s): {', '.join(unk_fab)}")
    fab = FabProcessLimits(
        default_fab=_as_optional_str(
            fab_raw.get("default_fab"), "fab_process_limits.default_fab", default="JLCPCB", allow_empty=False
        ),
        min_trace_mil=_as_positive_float(fab_raw.get("min_trace_mil", 5.0), "fab_process_limits.min_trace_mil"),
        min_space_mil=_as_positive_float(fab_raw.get("min_space_mil", 5.0), "fab_process_limits.min_space_mil"),
        min_via_drill_mil=_as_positive_float(fab_raw.get("min_via_drill_mil", 11.8), "fab_process_limits.min_via_drill_mil"),
        min_annular_ring_mil=_as_positive_float(
            fab_raw.get("min_annular_ring_mil", 3.9), "fab_process_limits.min_annular_ring_mil"
        ),
        min_edge_clearance_mil=_as_positive_float(
            fab_raw.get("min_edge_clearance_mil", 11.8), "fab_process_limits.min_edge_clearance_mil", allow_zero=True
        ),
    )

    silk_raw = data.get("silkscreen")
    if silk_raw is None:
        silk_raw = {}
    if not isinstance(silk_raw, dict):
        raise TeamRulesValidationError("'silkscreen' must be a mapping.")
    unk_silk = sorted(set(silk_raw.keys()) - _ALLOWED_SILK_KEYS)
    if unk_silk:
        raise TeamRulesValidationError(f"Unknown silkscreen key(s): {', '.join(unk_silk)}")
    silk = SilkscreenLimits(
        min_font_size_mil=_as_positive_float(silk_raw.get("min_font_size_mil", 25.0), "silkscreen.min_font_size_mil"),
        min_line_width_mil=_as_positive_float(silk_raw.get("min_line_width_mil", 4.5), "silkscreen.min_line_width_mil"),
    )

    thm_raw = data.get("thermal")
    if thm_raw is None:
        thm_raw = {}
    if not isinstance(thm_raw, dict):
        raise TeamRulesValidationError("'thermal' must be a mapping.")
    unk_thm = sorted(set(thm_raw.keys()) - _ALLOWED_THERMAL_KEYS)
    if unk_thm:
        raise TeamRulesValidationError(f"Unknown thermal key(s): {', '.join(unk_thm)}")
    amb_c = _as_bounded_float(thm_raw.get("ambient_c", 25.0), "thermal.ambient_c", min_val=-55.0, max_val=150.0)
    warn_c = _as_positive_float(thm_raw.get("max_tj_warn_c", 100.0), "thermal.max_tj_warn_c")
    crit_c = _as_positive_float(thm_raw.get("max_tj_critical_c", 125.0), "thermal.max_tj_critical_c")
    rise_c = _as_positive_float(thm_raw.get("max_temp_rise_c", 75.0), "thermal.max_temp_rise_c")
    if warn_c >= crit_c:
        raise TeamRulesValidationError(
            f"thermal.max_tj_warn_c ({warn_c}) must be strictly less than thermal.max_tj_critical_c ({crit_c})."
        )
    thermal = ThermalLimits(
        ambient_c=amb_c,
        max_tj_warn_c=warn_c,
        max_tj_critical_c=crit_c,
        max_temp_rise_c=rise_c,
    )

    return TeamRulesConfig(
        schema_version=schema_ver,
        team_name=team_name,
        source_path=source_path,
        engineer_profile=engineer_profile,
        forbidden_packages=forbidden_packages,
        fab_process_limits=fab,
        preferred_parts_whitelist=preferred_parts,
        forbidden_parts_blacklist=forbidden_parts,
        silkscreen=silk,
        thermal=thermal,
    )


def discover_team_rules(project_or_file: str | Path | None) -> Path | None:
    """Locate `rfpilot.rules.yaml` in the project directory or immediate parent (stopping at `.git`)."""
    if not project_or_file:
        return None
    p = Path(project_or_file)
    if p.is_dir():
        cur = p
    elif p.is_file():
        cur = p.parent
    elif p.suffix.lower() in _KNOWN_FILE_SUFFIXES:
        cur = p.parent
    else:
        cur = p
    if cur.name.lower() in ("pcb", "sheet"):
        candidates_dirs = [cur, cur.parent]
    else:
        candidates_dirs = [cur]
    # Walk up at most 2 levels above project root, stopping before exiting a git repo
    walk_dir = candidates_dirs[-1]
    for _ in range(2):
        if (walk_dir / ".git").exists():
            break
        parent = walk_dir.parent
        if parent == walk_dir:
            break
        candidates_dirs.append(parent)
        walk_dir = parent

    seen: set[Path] = set()
    for d in candidates_dirs:
        if d in seen or not d.is_dir():
            continue
        seen.add(d)
        for fname in TEAM_RULES_FILENAMES:
            cand = d / fname
            if cand.is_file():
                return cand
    return None


def load_team_rules(source: str | Path | dict[str, Any] | TeamRulesConfig) -> TeamRulesConfig:
    """Load and validate team rules from a file path, dict, or existing `TeamRulesConfig`."""
    if isinstance(source, TeamRulesConfig):
        return source
    if isinstance(source, dict):
        return validate_team_rules_dict(source)
    p = Path(source)
    if not p.is_file():
        raise FileNotFoundError(f"Team rules file not found: {p}")
    raw = parse_yaml_text(p.read_text(encoding="utf-8-sig"))
    return validate_team_rules_dict(raw, source_path=str(p))


def resolve_team_rules_for_doc(
    doc: PcbDocument,
    *,
    team_rules: TeamRulesConfig | dict[str, Any] | None = None,
    team_rules_path: str | Path | None = None,
) -> TeamRulesConfig | None:
    """Resolve explicit or auto-discovered `TeamRulesConfig` for a parsed `PcbDocument`."""
    if team_rules is not None:
        return load_team_rules(team_rules)
    if team_rules_path is not None:
        return load_team_rules(team_rules_path)
    discovered = discover_team_rules(getattr(doc, "source_path", None))
    if discovered is None:
        return None
    return load_team_rules(discovered)


# ---------------------------------------------------------------------------
# Matching & Preflight Audit Helpers
# ---------------------------------------------------------------------------

def _package_matches_forbidden(pkg_blob: str, forbidden_token: str) -> bool:
    blob_u = (pkg_blob or "").upper()
    tok_u = (forbidden_token or "").strip().upper()
    if not blob_u or not tok_u:
        return False
    # Numeric SMD size codes: "0201" matches "R0201", "C0201", "0201_R", NOT "10201"
    if re.fullmatch(r"\d{4,5}", tok_u):
        return bool(re.search(rf"(?<![0-9]){re.escape(tok_u)}(?![0-9])", blob_u))
    # IC package families: "BGA" matches "BGA-64", "TFBGA256", "FBGA-96", "PBGA", "LFBGA", "UFBGA", "DSBGA", "VFBGA", "CABGA", "FCBGA"
    if tok_u in _FAMILY_PREFIX_PACKAGES:
        return bool(
            re.search(
                rf"(?<![A-Z0-9])(?:TF|FB|PB|LF|UF|VF|DS|WL|CA|CT|FC|VQ|TQ|MQ|HV|CB|EB|SB|W|U|V|L|F|P|T|H|M|C)?{re.escape(tok_u)}(?![A-Z])",
                blob_u,
            )
        )
    return bool(re.search(rf"(?<![A-Z0-9]){re.escape(tok_u)}(?![A-Z0-9])", blob_u))


def _part_matches_pattern(lcsc_id: str, mpn: str, value: str, pattern: str) -> bool:
    pat_u = (pattern or "").strip().upper()
    if not pat_u:
        return False
    lcsc_u = (lcsc_id or "").strip().upper()
    mpn_u = (mpn or "").strip().upper()
    val_u = (value or "").strip().upper()
    if any(ch in pat_u for ch in ("*", "?", "[")):
        return any(fnmatch.fnmatch(cand, pat_u) for cand in (lcsc_u, mpn_u, val_u) if cand)
    if re.fullmatch(r"C\d{3,}", pat_u):
        return lcsc_u == pat_u
    if pat_u == mpn_u:
        return True
    # Match explicit token boundary inside MPN (e.g. "BANNED-PART-X" or "TPS5430"), never arbitrary numeric substrings
    if mpn_u and re.search(rf"(?<![A-Z0-9]){re.escape(pat_u)}(?![A-Z0-9])", mpn_u):
        return True
    return bool(val_u and pat_u == val_u and not re.fullmatch(r"\d+(?:\.\d+)?[PNUµMKGRΩFHV%]*", pat_u))


def is_part_preferred(lcsc_id: str, mpn: str, rules: TeamRulesConfig | None) -> bool:
    if rules is None or not rules.preferred_parts_whitelist:
        return False
    return any(_part_matches_pattern(lcsc_id, mpn, "", p) for p in rules.preferred_parts_whitelist)


def is_part_forbidden(lcsc_id: str, mpn: str, rules: TeamRulesConfig | None, value: str = "") -> bool:
    if rules is None or not rules.forbidden_parts_blacklist:
        return False
    return any(_part_matches_pattern(lcsc_id, mpn, value, p) for p in rules.forbidden_parts_blacklist)


_MAX_OFFLINE_SPACING_PRIMS = 4000
_MAX_SPACING_VIOLATIONS_PER_LAYER = 200


def _safe_fill_geometry(fill: Any) -> Any | None:
    """Safely convert a solid/hatched copper FILL primitive (`fill_style in (0, 1, 2)`) with finite bounds."""
    if getattr(fill, "fill_style", 0) not in (0, 1, 2):
        return None
    try:
        fg = fill_to_geometry(fill)
    except (GEOSException, ValueError, TypeError) as exc:
        logger.warning("Skipping malformed FILL geometry '%s' in team_rules audit: %s", getattr(fill, "id", "?"), exc)
        return None
    if fg is None or fg.is_empty:
        return None
    if not all(math.isfinite(b) for b in fg.bounds):
        return None
    return fg


def _audit_inter_net_spacing(
    doc: PcbDocument,
    cu_layers: set[int],
    min_space_mil: float,
    default_fab: str,
) -> TeamRuleIssue | None:
    """Fast STRtree inter-net copper spacing check against `fab.min_space_mil` (lines, arcs, pads, vias, fills)."""
    if min_space_mil <= 0.0:
        return None
    layer_items: dict[int, list[tuple[Any, str, tuple[float, float]]]] = {lid: [] for lid in cu_layers}
    for ln in doc.lines.values():
        nu = (ln.net_name or "").strip().upper()
        if ln.layer_id in layer_items and nu:
            lg = line_to_geometry(ln)
            if not lg.is_empty and all(math.isfinite(b) for b in lg.bounds):
                layer_items[ln.layer_id].append(
                    (lg, nu, (0.5 * (ln.start_x + ln.end_x), 0.5 * (ln.start_y + ln.end_y)))
                )
    for arc in doc.arcs.values():
        nu = (arc.net_name or "").strip().upper()
        if arc.layer_id in layer_items and nu:
            ag = arc_to_geometry(arc)
            if not ag.is_empty and all(math.isfinite(b) for b in ag.bounds):
                layer_items[arc.layer_id].append(
                    (ag, nu, (0.5 * (arc.start_x + arc.end_x), 0.5 * (arc.start_y + arc.end_y)))
                )
    for pad in doc.pads.values():
        nu = (pad.net_name or "").strip().upper()
        if not nu:
            continue
        target_lids = cu_layers if pad.layer_id == 12 else ({pad.layer_id} & cu_layers)
        if not target_lids:
            continue
        pg = pad_to_geometry(pad)
        if pg.is_empty or not all(math.isfinite(b) for b in pg.bounds):
            continue
        for lid in target_lids:
            layer_items[lid].append((pg, nu, (pad.center_x, pad.center_y)))
    for via in doc.vias.values():
        nu = (via.net_name or "").strip().upper()
        if not nu:
            continue
        vg = via_to_geometry(via)
        if vg.is_empty or not all(math.isfinite(b) for b in vg.bounds):
            continue
        for lid in cu_layers:
            layer_items[lid].append((vg, nu, (via.center_x, via.center_y)))
    for fill in getattr(doc, "fills", {}).values():
        nu = (fill.net_name or "").strip().upper()
        if fill.layer_id in layer_items and nu:
            fg = _safe_fill_geometry(fill)
            if fg is not None:
                rp = fg.representative_point()
                layer_items[fill.layer_id].append((fg, nu, (float(rp.x), float(rp.y))))

    violations: list[tuple[float, str, tuple[float, float]]] = []
    skipped_dense_layers: list[dict[str, int]] = []
    truncated = False
    for lid, items in sorted(layer_items.items()):
        if len(items) < 2:
            continue
        if len(items) > _MAX_OFFLINE_SPACING_PRIMS:
            skipped_dense_layers.append({"layer_id": int(lid), "primitive_count": len(items)})
            logger.warning(
                "Offline team_rules inter-net spacing skipped dense layer L%d (%d primitives > %d limit); "
                "run native EasyEDA DRC for full clearance sign-off.",
                lid,
                len(items),
                _MAX_OFFLINE_SPACING_PRIMS,
            )
            continue
        geoms = [it[0] for it in items]
        tree = STRtree(geoms)
        layer_viol_count = 0
        for i, (g_i, net_i, xy_i) in enumerate(items):
            if layer_viol_count >= _MAX_SPACING_VIOLATIONS_PER_LAYER:
                truncated = True
                break
            try:
                q_box = g_i.buffer(min_space_mil)
            except GEOSException as exc:
                logger.warning("Skipping geometry buffer error on L%d (%s): %s", lid, net_i, exc)
                continue
            for j in tree.query(q_box):
                j_idx = int(j)
                if j_idx <= i:
                    continue
                g_j, net_j, _ = items[j_idx]
                if net_i == net_j:
                    continue
                try:
                    dist = float(g_i.distance(g_j))
                except GEOSException as exc:
                    logger.warning("Skipping geometry distance error on L%d (%s/%s): %s", lid, net_i, net_j, exc)
                    continue
                if math.isfinite(dist) and dist + 1e-6 < min_space_mil:
                    violations.append((dist, f"{net_i}/{net_j}", xy_i))
                    layer_viol_count += 1
                    if layer_viol_count >= _MAX_SPACING_VIOLATIONS_PER_LAYER:
                        truncated = True
                        break
    if not violations:
        if skipped_dense_layers:
            layer_desc = ", ".join(f"L{d['layer_id']}({d['primitive_count']}图元)" for d in skipped_dense_layers)
            return TeamRuleIssue(
                code=RULE_FAB_PROCESS,
                severity="INFO",
                confidence="NEEDS_MANUAL_CHECK",
                category="team_rules",
                message=(
                    f"板厂工艺线距离线快检跳过超高密铜层（{layer_desc} > {_MAX_OFFLINE_SPACING_PRIMS} 图元上限），"
                    f"请运行嘉立创EDA原生 DRC 完成全层 {min_space_mil:.2f} mil 线距签核。"
                ),
                metrics={
                    "violation": "min_space_mil_skipped_dense",
                    "skipped_dense_layers": skipped_dense_layers,
                    "limit_prims": _MAX_OFFLINE_SPACING_PRIMS,
                    "limit_mil": min_space_mil,
                    "fab": default_fab,
                },
            )
        return None
    violations.sort(key=lambda t: t[0])
    w_dist, w_net, w_xy = violations[0]
    metrics_d: dict[str, Any] = {
        "violation": "min_space_mil",
        "count": len(violations),
        "min_found_mil": round(w_dist, 3),
        "limit_mil": min_space_mil,
        "fab": default_fab,
    }
    if truncated:
        metrics_d["truncated"] = True
    if skipped_dense_layers:
        metrics_d["skipped_dense_layers"] = skipped_dense_layers
    return TeamRuleIssue(
        code=RULE_FAB_PROCESS,
        severity="CRITICAL" if w_dist < 0.75 * min_space_mil else "WARNING",
        confidence="CONFIRMED",
        category="team_rules",
        message=(
            f"板厂工艺线距违规（{default_fab}）：共 {len(violations)} 处异网铜皮/焊盘间距低于团队最小间距 "
            f"{min_space_mil:.2f} mil（最小 {w_dist:.2f} mil，网络 {w_net}）。"
        ),
        net_name=w_net,
        location_mil=(round(w_xy[0], 2), round(w_xy[1], 2)),
        metrics=metrics_d,
    )


def audit_team_rules_for_preflight(
    doc: PcbDocument,
    rules: TeamRulesConfig | None,
    *,
    thermal_report: Any | None = None,
    base_thermal_findings: list[Any] | None = None,
) -> list[TeamRuleIssue]:
    """Evaluate all team-charter rules (`rfpilot.rules.yaml`) against `doc`."""
    if rules is None:
        return []
    issues: list[TeamRuleIssue] = []

    comp_by_id = dict(doc.components)
    comp_by_des = {(c.designator or "").strip().upper(): c for c in doc.components.values() if c.designator}

    # 1. Forbidden packages & blacklisted parts
    for comp in doc.components.values():
        if is_component_dnp(comp):
            continue
        des = (comp.designator or comp.id).strip()
        pkg_blob = " ".join(
            str(comp.attrs.get(k) or "")
            for k in ("Supplier Footprint", "Footprint", "FootprintName", "Package")
            if comp.attrs.get(k)
        )
        lcsc_id = str(
            comp.attrs.get("Supplier Part") or comp.attrs.get("LCSC Part") or comp.attrs.get("LCSC") or ""
        ).strip()
        mpn = str(
            comp.attrs.get("Manufacturer Part")
            or comp.attrs.get("DeviceName")
            or comp.attrs.get("Device")
            or ""
        ).strip()
        val = str(comp.attrs.get("Value") or comp.attrs.get("Name") or "").strip()

        for fp in rules.forbidden_packages:
            if _package_matches_forbidden(pkg_blob, fp):
                issues.append(
                    TeamRuleIssue(
                        code=RULE_FORBIDDEN_PACKAGE,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="team_rules",
                        message=(
                            f"团队规范禁封违规：{des} 使用了团队明令禁止的封装 '{fp}' "
                            f"（实际封装属性：{pkg_blob.strip()}），请更换为团队允许封装。"
                        ),
                        designators=[des],
                        location_mil=(round(comp.x, 2), round(comp.y, 2)),
                        metrics={"forbidden_package": fp, "actual_package": pkg_blob.strip(), "rules_file": rules.source_path},
                    )
                )
                break

        for bp in rules.forbidden_parts_blacklist:
            if _part_matches_pattern(lcsc_id, mpn, val, bp):
                issues.append(
                    TeamRuleIssue(
                        code=RULE_FORBIDDEN_PART,
                        severity="CRITICAL",
                        confidence="CONFIRMED",
                        category="team_rules",
                        message=(
                            f"团队黑名单器件拦截：{des}（MPN={mpn or val or '?'}, LCSC={lcsc_id or '未标'}）"
                            f"命中团队禁用料单 '{bp}'，请替换为优选料单型号。"
                        ),
                        designators=[des],
                        location_mil=(round(comp.x, 2), round(comp.y, 2)),
                        metrics={"blacklist_pattern": bp, "lcsc_id": lcsc_id, "mpn": mpn, "rules_file": rules.source_path},
                    )
                )
                break

    # 2. Fab process limits (min trace width incl. arcs, min space, via drill, annular ring, edge clearance)
    fab = rules.fab_process_limits
    cu_layers = set(doc.copper_layer_ids() or [1, 2])
    thin_traces: list[tuple[float, str, tuple[float, float]]] = []
    for ln in doc.lines.values():
        if ln.layer_id in cu_layers and ln.width > 0.0 and ln.width + 1e-6 < fab.min_trace_mil:
            thin_traces.append((ln.width, ln.net_name or "", (0.5 * (ln.start_x + ln.end_x), 0.5 * (ln.start_y + ln.end_y))))
    for arc in doc.arcs.values():
        if arc.layer_id in cu_layers and arc.width > 0.0 and arc.width + 1e-6 < fab.min_trace_mil:
            thin_traces.append((arc.width, arc.net_name or "", (0.5 * (arc.start_x + arc.end_x), 0.5 * (arc.start_y + arc.end_y))))
    if thin_traces:
        thin_traces.sort(key=lambda t: t[0])
        w_min, w_net, w_xy = thin_traces[0]
        issues.append(
            TeamRuleIssue(
                code=RULE_FAB_PROCESS,
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="team_rules",
                message=(
                    f"板厂工艺线宽违规（{fab.default_fab}）：共 {len(thin_traces)} 段铜线/圆弧低于团队最小线宽 "
                    f"{fab.min_trace_mil:.2f} mil（最细 {w_min:.2f} mil，网络 '{w_net or '?'}'）。"
                ),
                net_name=w_net,
                location_mil=(round(w_xy[0], 2), round(w_xy[1], 2)),
                metrics={
                    "violation": "min_trace_mil",
                    "count": len(thin_traces),
                    "min_found_mil": round(w_min, 3),
                    "limit_mil": fab.min_trace_mil,
                    "fab": fab.default_fab,
                },
            )
        )

    space_issue = _audit_inter_net_spacing(doc, cu_layers, fab.min_space_mil, fab.default_fab)
    if space_issue is not None:
        issues.append(space_issue)

    small_drills = [v for v in doc.vias.values() if v.hole_diameter > 0.0 and v.hole_diameter + 1e-6 < fab.min_via_drill_mil]
    if small_drills:
        worst_v = min(small_drills, key=lambda v: v.hole_diameter)
        issues.append(
            TeamRuleIssue(
                code=RULE_FAB_PROCESS,
                severity="CRITICAL",
                confidence="CONFIRMED",
                category="team_rules",
                message=(
                    f"板厂工艺过孔孔径违规（{fab.default_fab}）：共 {len(small_drills)} 颗过孔钻孔小于 "
                    f"{fab.min_via_drill_mil:.2f} mil（最小 {worst_v.hole_diameter:.2f} mil）。"
                ),
                net_name=worst_v.net_name or "",
                location_mil=(round(worst_v.center_x, 2), round(worst_v.center_y, 2)),
                metrics={
                    "violation": "min_via_drill_mil",
                    "count": len(small_drills),
                    "min_found_mil": round(worst_v.hole_diameter, 3),
                    "limit_mil": fab.min_via_drill_mil,
                    "fab": fab.default_fab,
                },
            )
        )

    small_annular = [
        v for v in doc.vias.values()
        if v.via_diameter > 0.0 and v.hole_diameter > 0.0
        and 0.5 * (v.via_diameter - v.hole_diameter) + 1e-6 < fab.min_annular_ring_mil
    ]
    if small_annular:
        worst_a = min(small_annular, key=lambda v: 0.5 * (v.via_diameter - v.hole_diameter))
        ring = round(0.5 * (worst_a.via_diameter - worst_a.hole_diameter), 3)
        issues.append(
            TeamRuleIssue(
                code=RULE_FAB_PROCESS,
                severity="WARNING",
                confidence="CONFIRMED",
                category="team_rules",
                message=(
                    f"板厂工艺焊环违规（{fab.default_fab}）：共 {len(small_annular)} 颗过孔焊环宽度低于 "
                    f"{fab.min_annular_ring_mil:.2f} mil（最小 {ring:.2f} mil）。"
                ),
                net_name=worst_a.net_name or "",
                location_mil=(round(worst_a.center_x, 2), round(worst_a.center_y, 2)),
                metrics={
                    "violation": "min_annular_ring_mil",
                    "count": len(small_annular),
                    "min_found_mil": ring,
                    "limit_mil": fab.min_annular_ring_mil,
                    "fab": fab.default_fab,
                },
            )
        )

    bpoly = _board_bounds_polygon(doc)
    if bpoly is not None and not bpoly.is_empty and fab.min_edge_clearance_mil > 0.0:
        safe_inner = bpoly.buffer(-fab.min_edge_clearance_mil)
        if not safe_inner.is_empty:
            edge_hits: list[tuple[float, str, tuple[float, float]]] = []
            boundary = bpoly.boundary
            for ln in doc.lines.values():
                if ln.layer_id not in cu_layers:
                    continue
                lg = line_to_geometry(ln)
                if not safe_inner.contains(lg) and bpoly.intersects(lg):
                    dist = float(lg.distance(boundary))
                    if dist + 1e-6 < fab.min_edge_clearance_mil:
                        edge_hits.append((dist, ln.net_name or "", (0.5 * (ln.start_x + ln.end_x), 0.5 * (ln.start_y + ln.end_y))))
            for arc in doc.arcs.values():
                if arc.layer_id not in cu_layers:
                    continue
                ag = arc_to_geometry(arc)
                if not safe_inner.contains(ag) and bpoly.intersects(ag):
                    dist = float(ag.distance(boundary))
                    if dist + 1e-6 < fab.min_edge_clearance_mil:
                        edge_hits.append((dist, arc.net_name or "", (0.5 * (arc.start_x + arc.end_x), 0.5 * (arc.start_y + arc.end_y))))
            for pad in doc.pads.values():
                if pad.layer_id not in cu_layers and pad.layer_id != 12:
                    continue
                pg = pad_to_geometry(pad)
                if not safe_inner.contains(pg) and bpoly.intersects(pg):
                    dist = float(pg.distance(boundary))
                    if dist + 1e-6 < fab.min_edge_clearance_mil:
                        edge_hits.append((dist, pad.net_name or "", (pad.center_x, pad.center_y)))
            for via in doc.vias.values():
                vg = via_to_geometry(via)
                if not safe_inner.contains(vg) and bpoly.intersects(vg):
                    dist = float(vg.distance(boundary))
                    if dist + 1e-6 < fab.min_edge_clearance_mil:
                        edge_hits.append((dist, via.net_name or "", (via.center_x, via.center_y)))
            for fill in getattr(doc, "fills", {}).values():
                if fill.layer_id not in cu_layers:
                    continue
                fg = _safe_fill_geometry(fill)
                if fg is not None and not safe_inner.contains(fg) and bpoly.intersects(fg):
                    try:
                        dist = float(fg.distance(boundary))
                    except GEOSException as exc:
                        logger.warning("Skipping FILL edge distance error '%s': %s", getattr(fill, "id", "?"), exc)
                        continue
                    if math.isfinite(dist) and dist + 1e-6 < fab.min_edge_clearance_mil:
                        rp = fg.representative_point()
                        edge_hits.append((dist, (fill.net_name or "").strip(), (float(rp.x), float(rp.y))))
            if edge_hits:
                edge_hits.sort(key=lambda t: t[0])
                w_dist, w_net, w_xy = edge_hits[0]
                issues.append(
                    TeamRuleIssue(
                        code=RULE_FAB_PROCESS,
                        severity="WARNING",
                        confidence="CONFIRMED",
                        category="team_rules",
                        message=(
                            f"板边铜距违规（{fab.default_fab}）：共 {len(edge_hits)} 处铜皮/焊盘/过孔距板框小于 "
                            f"{fab.min_edge_clearance_mil:.2f} mil（最近 {w_dist:.2f} mil）。"
                        ),
                        net_name=w_net or "",
                        location_mil=(round(w_xy[0], 2), round(w_xy[1], 2)),
                        metrics={
                            "violation": "min_edge_clearance_mil",
                            "count": len(edge_hits),
                            "min_found_mil": round(w_dist, 3),
                            "limit_mil": fab.min_edge_clearance_mil,
                        },
                    )
                )

    # 3. Silkscreen minimum font height / stroke width (with component fallback when ATTR x/y is None)
    silk = rules.silkscreen
    small_silk_des: list[tuple[str, float | None, float | None, tuple[float, float], bool, bool]] = []
    for rec in doc.compacted_records.values():
        if rec.rec_type != "ATTR" or not isinstance(rec.data, dict):
            continue
        ad = rec.data
        if str(ad.get("key") or "") != "Designator":
            continue
        if ad.get("valueVisible") is False:
            continue
        des = str(ad.get("value") or "").strip()
        if not des:
            continue
        raw_h = ad.get("fontSize")
        if raw_h is None:
            raw_h = ad.get("height")
        raw_w = ad.get("strokeWidth")
        if raw_w is None:
            raw_w = ad.get("lineWidth")
        try:
            fh = float(raw_h) if raw_h is not None else None
        except (TypeError, ValueError):
            fh = None
        try:
            fw = float(raw_w) if raw_w is not None else None
        except (TypeError, ValueError):
            fw = None
        h_bad = fh is not None and fh > 0.0 and fh + 1e-6 < silk.min_font_size_mil
        w_bad = fw is not None and fw > 0.0 and fw + 1e-6 < silk.min_line_width_mil
        if h_bad or w_bad:
            raw_x = ad.get("x")
            raw_y = ad.get("y")
            owner = comp_by_id.get(str(ad.get("parentId") or "")) or comp_by_des.get(des.upper())
            if raw_x is not None and raw_y is not None:
                try:
                    ax, ay = float(raw_x), float(raw_y)
                except (TypeError, ValueError):
                    ax, ay = (owner.x, owner.y) if owner is not None else (0.0, 0.0)
            elif owner is not None:
                ax, ay = float(owner.x), float(owner.y)
            else:
                ax, ay = 0.0, 0.0
            small_silk_des.append((des, fh, fw, (ax, ay), h_bad, w_bad))

    if small_silk_des:
        h_items = [t for t in small_silk_des if t[4] and t[1] is not None]
        w_items = [t for t in small_silk_des if t[5] and t[2] is not None]
        worst_h = min(h_items, key=lambda t: float(t[1] or 9999.0)) if h_items else None
        worst_w = min(w_items, key=lambda t: float(t[2] or 9999.0)) if w_items else None
        rep_item = worst_h or worst_w or small_silk_des[0]
        detail_parts: list[str] = []
        if worst_h is not None:
            detail_parts.append(f"最小字高 {worst_h[1]:.1f} mil < {silk.min_font_size_mil:.1f} mil ({worst_h[0]})")
        if worst_w is not None:
            detail_parts.append(f"最小线宽 {worst_w[2]:.1f} mil < {silk.min_line_width_mil:.1f} mil ({worst_w[0]})")
        issues.append(
            TeamRuleIssue(
                code=RULE_SILKSCREEN_TOO_SMALL,
                severity="WARNING",
                confidence="CONFIRMED",
                category="team_rules",
                message=f"丝印字号/线宽低于团队下限：共 {len(small_silk_des)} 处位号丝印不达标（{'；'.join(detail_parts)}）。",
                designators=[t[0] for t in small_silk_des[:10]],
                location_mil=(round(rep_item[3][0], 2), round(rep_item[3][1], 2)),
                metrics={
                    "count": len(small_silk_des),
                    "min_font_size_found_mil": round(float(worst_h[1]), 2) if worst_h is not None else None,
                    "min_line_width_found_mil": round(float(worst_w[2]), 2) if worst_w is not None else None,
                    "min_font_size_limit_mil": silk.min_font_size_mil,
                    "min_line_width_limit_mil": silk.min_line_width_mil,
                },
            )
        )

    # 4. Thermal ceiling check against team limits (reuse report when ambient matches; avoid redundant duplicate when thresholds identical)
    thm = rules.thermal
    base_sev_by_des: dict[str, str] = {}
    for bf in base_thermal_findings or []:
        if getattr(bf, "code", "") == "THERMAL_RUNAWAY_RISK":
            for bd in getattr(bf, "designators", []) or []:
                base_sev_by_des[str(bd).upper()] = str(getattr(bf, "severity", ""))

    # Reuse passed thermal_report ONLY if its ambient matches thm.ambient_c; otherwise compute at thm.ambient_c
    rep_ambient = getattr(thermal_report, "ambient_temp_c", None)
    if rep_ambient is None and hasattr(thermal_report, "thermal"):
        rep_ambient = getattr(thermal_report.thermal, "ambient_temp_c", None)
    if thermal_report is None or (rep_ambient is not None and abs(float(rep_ambient) - thm.ambient_c) > 0.25):
        from .thermal_mcad import audit_board_thermals

        thermal_report = audit_board_thermals(
            doc,
            ambient_temp_c=thm.ambient_c,
            tj_warn_c=thm.max_tj_warn_c,
            tj_max_c=thm.max_tj_critical_c,
        )
        eval_ambient = thm.ambient_c
    else:
        eval_ambient = float(rep_ambient) if rep_ambient is not None else thm.ambient_c

    profiles_list = getattr(thermal_report, "profiles", None)
    if profiles_list is None and hasattr(thermal_report, "thermal"):
        profiles_list = getattr(thermal_report.thermal, "profiles", None)
    is_stricter_than_base = (
        abs(thm.ambient_c - 25.0) > 0.25
        or thm.max_tj_warn_c < 100.0 - 1e-6
        or thm.max_tj_critical_c < 125.0 - 1e-6
        or thm.max_temp_rise_c < 75.0 - 1e-6
    )
    rise_crit_margin = max(thm.max_tj_critical_c - thm.max_tj_warn_c, 15.0)
    for prof in profiles_list or []:
        tj = float(getattr(prof, "tj_c", 0.0))
        dt = max(0.0, tj - eval_ambient)
        if tj >= thm.max_tj_critical_c or dt >= thm.max_temp_rise_c + rise_crit_margin:
            sev = "CRITICAL"
        elif tj >= thm.max_tj_warn_c or dt >= thm.max_temp_rise_c:
            sev = "WARNING"
        else:
            continue
        des = str(getattr(prof, "designator", ""))
        # Avoid redundant duplicate finding when base thermal_mcad already emitted same/higher severity with identical defaults
        if not is_stricter_than_base and des.upper() in base_sev_by_des:
            b_sev = base_sev_by_des[des.upper()]
            if b_sev == sev or b_sev == "CRITICAL":
                continue
        issues.append(
            TeamRuleIssue(
                code=RULE_THERMAL_LIMIT,
                severity=sev,
                confidence="NEEDS_MANUAL_CHECK",
                category="team_rules",
                message=(
                    f"团队热上限预警：{des} 估算结温 T_J={tj:.1f}°C（温升 ΔT={dt:.1f}°C，T_amb={eval_ambient:.0f}°C），"
                    f"超出团队红线（告警 {thm.max_tj_warn_c:.0f}°C / 致命 {thm.max_tj_critical_c:.0f}°C / 最大温升 {thm.max_temp_rise_c:.0f}°C）。"
                ),
                designators=[des] if des else [],
                location_mil=getattr(prof, "center_xy", None),
                metrics={
                    "tj_estimated_c": round(tj, 1),
                    "delta_t_c": round(dt, 1),
                    "ambient_c": eval_ambient,
                    "max_tj_warn_c": thm.max_tj_warn_c,
                    "max_tj_critical_c": thm.max_tj_critical_c,
                    "max_temp_rise_c": thm.max_temp_rise_c,
                },
            )
        )

    return issues
