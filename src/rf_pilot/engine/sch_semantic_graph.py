"""Cross-Page Multi-.esch2 Electrical Semantic Graph & Deterministic Hardware Logic Auditor.

Bridges multi-page / multi-file EasyEDA Pro V3 schematics (`.esch2` / `.epru` / `.epro2`) and
companion PCB netlists (`.epcb2`) into a unified cross-page electrical semantic graph
(`CrossPageSemanticGraph`), then enforces 4 deterministic deep hardware logic sign-off rules:

1. `CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT`:
   - (1a) Cross-voltage I/O level conflict (`|V_IO_A - V_IO_B| >= 1.1V`, e.g. `3.3V <-> 1.8V`)
     without inline level shifter / divider / AC-coupling, with multi-rail `VCCIO`/`VDDIO` awareness.
   - (1b) `5.0V` output or `5.0V` pull-up resistor directly into a `3.3V` non-5V-tolerant pin
     (verified against `ingest_mcu_datasheet(..., allow_live_lcsc=False)` + silicon family rules).
   - (1c) Power-off back-powering leakage (`ALWAYS_ON -> SWITCHED`) through upper ESD clamp diodes.
2. `I2C_SLAVE_ADDRESS_COLLISION`:
   - Deterministic 7-bit I2C slave address resolution across 45+ real-world peripherals + explicit
     `I2C_Address` attributes, tracing `ADDR`/`AD0`/`SA0`/`SDO`/`A0..A2` straps directly or via
     `<= 100 kΩ` pull-up/pull-down resistors, recognizing `TCA9548A`/`PCA9548A` downstream mux
     bus isolation and `VL53L0X` independent `XSHUT` boot-time address reassignment.
3. `PMIC_POWER_SEQUENCING_VIOLATION`:
   - Directed power-enable / power-good (`PG -> EN`, `VOUT -> EN`, `VOUT -> VIN`, `EN` RC `τ = R*C`)
     graph cycle/deadlock detection, `V_EN > V_IN + 0.5V` LV CMOS enable-before-input overvoltage,
     and reversed `VDD_IO -> VDD_CORE` discrete sequencing on `core_before_io` SoCs/FPGAs.
4. `ANALOG_ADC_FRONTEND_LOGIC_ERROR`:
   - (4a) Resistive ADC divider over-range (`V_adc_max > V_ref + 0.15V`) with E24 divider fix.
   - (4b) Direct over-rail analog input (`> V_CC+ + 0.3V`) or negative rail into single-supply `+IN`.
   - (4c) Unfiltered dedicated external `VREF+` / `AREF` / `VREFP` pin (`0` caps `>= 10 nF` to GND).
"""

from __future__ import annotations

import json
import math
import re
import zipfile
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from rf_pilot.eprj3.geometry import is_ground_net_name
from rf_pilot.eprj3.parser import (
    ComponentPrimitive,
    PcbDocument,
    RawRecord,
    find_epcb2_files,
    pad_belongs_to_comp_id,
    parse_epcb2,
    parse_epcb2_line,
)
from rf_pilot.eprj3.sch_parser import (
    SchComponent,
    SchematicDocument,
    SchPageInfo,
    SchSymbolPin,
    SchWireGroup,
    SchWireSegment,
    _extract_device_title_from_raw,
    _extract_device_uuid_from_raw,
    _is_net_flag_component,
    _point_on_segment,
    filter_symbol_pins_for_component,
    find_esch2_files,
    parse_esch2,
    transform_symbol_pin,
)
from .ir_drop import infer_rail_nominal_voltage, is_positive_power_rail
from .rf_chain import _build_comp_net_maps
from .rlc_audit import (
    classify_component_role,
    is_component_dnp,
    parse_capacitance_farad,
    parse_resistance_ohm,
)


# ---------------------------------------------------------------------------
# Constants, Silicon Tables & Deterministic Patterns
# ---------------------------------------------------------------------------

RULE_CROSS_DOMAIN = "CROSS_DOMAIN_LEVEL_OR_BACKPOWER_CONFLICT"
RULE_I2C_COLLISION = "I2C_SLAVE_ADDRESS_COLLISION"
RULE_PMIC_SEQUENCE = "PMIC_POWER_SEQUENCING_VIOLATION"
RULE_ANALOG_FRONTEND = "ANALOG_ADC_FRONTEND_LOGIC_ERROR"

_ANON_LOCAL_NET_RE = re.compile(r"^\$\d*N\d+$", re.IGNORECASE)
_HIER_LOCAL_NET_RE = re.compile(r"^\$\d+I\d+\\\$?\d*N\d+$", re.IGNORECASE)
_E24_MANTISSAS = (
    1.0, 1.1, 1.2, 1.3, 1.5, 1.6, 1.8, 2.0, 2.2, 2.4, 2.7, 3.0,
    3.3, 3.6, 3.9, 4.3, 4.7, 5.1, 5.6, 6.2, 6.8, 7.5, 8.2, 9.1,
)

_INTEGRATED_PMIC_RE = re.compile(
    r"(?:RK809|RK808|RK817|RK806|AXP\d{3,4}|TPS65\d{2,4}|MAX77\d{3}|TG28|MP547\d|"
    r"PCA945\d|BD718\d{2}|DA906\d|LP875\d|MT63\d{2}|PF8100|PF8200)",
    re.IGNORECASE,
)

_LOAD_SWITCH_RE = re.compile(
    r"(?:TPS229\d{2}|SY6280|TPS259\d{2}|AP228\d{2}|AP2151|AP2191|MT9700|"
    r"SGM25\d{2}|NCP380|STMPS21\d{2}|FPF2\d{3}|RT9742|WS46\d{2})",
    re.IGNORECASE,
)

_LEVEL_SHIFTER_OR_IOFF_RE = re.compile(
    r"(?:TXS010\d|TXB010\d|PCA9306|TCA9406|PCA9517|TCA9517|PCA9509|LSF010\d|LSF020\d|"
    r"SN74AVC|74AVC|SN74LVC|74LVC|74LV1T|74LV4T|ADUM\d{4}|ISO7\d{3}|SI86\d{2}|"
    r"PC817|EL817|TLP\d{3,4}|6N137|HCPL\d{3,4})",
    re.IGNORECASE,
)

_REG_NOT_OPAMP_RE = re.compile(
    r"(?:TLV1117|TLV7\d{2,4}|TLV6\d{3,4}|TLV8\d{2,3}|LM317|LM1117|AMS1117|LD1117|LT30\d{2})",
    re.IGNORECASE,
)

_EXTRA_DCDC_RE = re.compile(
    r"\b(?:TCS452\d|SYR8\d{3}|FAN53555|MP88\d{2}|MP21\d{2}|MP23\d{2}|MP24\d{2}|MP1584|"
    r"TLV62\d{3}|TPS62\d{3}|TPS54\d{2,3}|TPS56\d{2,3}|LMR\d{4}|LM25\d{2}|"
    r"SY80\d{2}|SY81\d{2}|SY82\d{2}|ETA34\d{2}|RT80\d{2}|RT62\d{2}|JW5\d{3}|SCT2\d{3}|AOZ12\d{2})",
    re.IGNORECASE,
)

_EXTRA_LDO_RE = re.compile(
    r"\b(?:TLV7(?!0[1-4]\d)\d{2,4}|TPS7\d{2,4}|LP5907|LP2985|SGM20\d{2}|RT9193|RT9013|XC62\d{2}|ME62\d{2}|"
    r"AP2112|AP73\d{2}|MCP17\d{2}|MIC52\d{2}|LT30\d{2}|LD1117|L78\d{2}|78M\d{2})",
    re.IGNORECASE,
)

_OPAMP_MPN_RE = re.compile(
    r"(?:LM358|LM324|LM321|LMV358|LMV321|LMV324|OPA\d{3,4}|TL07\d|TL08\d|TL97\d|"
    r"NE5532|MC3307\d|MCP60\d{1,2}|AD8\d{2,3}|ADA4\d{3}|OP07|OP27|TP2314|"
    r"TLV(?:237|27|900|906|07|246|411)\d|SGM8\d{2,3}|GS8\d{2,3}|RS8\d{2,3})",
    re.IGNORECASE,
)

_CURRENT_SENSE_AMP_RE = re.compile(
    r"(?:INA18\d|INA19\d|INA21\d|INA22\d|INA23\d|INA24\d|INA28\d|INA3221|MAX408\d|AD821\d)",
    re.IGNORECASE,
)

_ADC_IC_RE = re.compile(
    r"(?:ADS111\d|ADS101\d|ADS12\d{2}|ADS7\d{3}|ADS8\d{3}|MCP320\d|MCP300\d|MCP342\d|"
    r"AD717\d|AD719\d|AD760\d|AD768\d|AD77\d{2}|LTC24\d{2}|LTC23\d{2}|HX711|CS1237)",
    re.IGNORECASE,
)

_DAC_IC_RE = re.compile(
    r"(?:DAC8\d{3}|DAC7\d{3}|AD56\d{2}|AD57\d{2}|MCP472\d|MCP48\d{2}|MCP49\d{2}|TLV56\d{2})",
    re.IGNORECASE,
)

_VREF_IC_RE = re.compile(
    r"(?:TL431|TLV431|LM4040|MCP1541|MCP1525|REF30\d{2}|REF50\d{2}|ADR45\d{2}|ADR0\d|LTC6655)",
    re.IGNORECASE,
)

_WIDE_VIN_REG_RE = re.compile(
    r"(?:TPS54\d{2,3}|TPS56\d{2,3}|MP1584|MP23\d{2}|MP24\d{2}|MPM3515|LM2596|LM2576|"
    r"SY8113|SY8120|SY82\d{2}|XL40\d{2}|XL1509|GM1205|LT3045|LT3094|ADP5071|"
    r"SCT2\d{3}|JW5\d{3}|AOZ12\d{2}|RT62\d{2}|78M\d{2}|L78\d{2}|LM317)",
    re.IGNORECASE,
)

_STRICT_NON_FT_FAMILIES_RE = re.compile(
    r"(?:ESP32|ESP8266|RP2040|NRF52|NRF51|NRF53|CH32V003|RK356\d|RK3588|RK33\d{2}|"
    r"H616|H618|H610|ATSAMD\d{2}|BME280|BMP280|MPU6050|MPU6500|MPU9250|SSD1306|"
    r"VL53L0X|VL53L1X|W25Q\d{2,3}|ADS1115|ADS1015|AT24C\d+|TMP102|TMP112|SHT3\d)",
    re.IGNORECASE,
)

_DEVBOARD_3V3_MODULE_RE = re.compile(
    r"(?:SKYSTAR|天空星|DEVKIT|COREBOARD|PICO|LCKFB.*(?:STM32|GD32|ESP32)|"
    r"(?:STM32|GD32|ESP32|RP2040).*(?:LITE|CORE|EVK|MINI|MODULE)|"
    r"TFT.*(?:屏|模块|MOD|LCD)|OLED.*(?:屏|模块|MOD)|(?:1\.8|1\.44|1\.3|0\.96|2\.4)寸.*(?:TFT|OLED|LCD))",
    re.IGNORECASE,
)

_DUAL_DOMAIN_TRANSCEIVER_RE = re.compile(
    r"(?:75232|75185|MAX232|MAX3232|SP3232|ICL3232|ST3232|GD75232|UTC75232|"
    r"CH340|CH341|CH343|CH9102|CP210\d|FT232|FT2232|"
    r"TJA10\d{2}|MCP2551|MCP256\d|SN65HVD\d+|SIT65HVD\d+|SIT10\d{2}|"
    r"MAX485|MAX3485|SIT3485|SP3485|THVD\d+|"
    r"ULN2003|ULN2803|DRV88\d{2}|TB6612|A3967|A4988|TMC22\d{2}|L298N?)",
    re.IGNORECASE,
)

_PASSIVE_CONNECTOR_DES_RE = re.compile(
    r"^(?:J|P|H|CN|CON|CONN|HDR|FPC|FFC|USB|TYPEC|HDMI|VGA|DP|RJ|LAN|ETH|SD|TF|SIM|"
    r"DIMM|SODIMM|SLOT|SOCK|SU|COM|JACK|DC|BAT|PWR|FAN|ATX|PCIE|M2|SATA|SMA|BNC|IPEX|ANT)\d+[A-Z]?$",
    re.IGNORECASE,
)

_CORE_FIRST_SOC_RE = re.compile(
    r"(?:XC7A|XC7K|XC7Z|ZYNQ|ARTIX|KINTEX|SPARTAN|CYCLONE|MAX10|ECP5|ICE40|TMS320|AM335|AM57|IMX[68])",
    re.IGNORECASE,
)

_PMOS_MPN_RE = re.compile(
    r"(?:AO3401|AO3407|AO3415|SI2301|SI2305|SI2333|CJ2301|CJ3401|DMP2\d{3}|DMP3\d{3}|BSS84|FDS4435|IRF4905|PMOS|P-MOS)",
    re.IGNORECASE,
)


# ---------------------------------------------------------------------------
# Public Dataclasses
# ---------------------------------------------------------------------------

@dataclass
class SemanticAuditIssue:
    """Finding schema 1:1 compatible with `PreflightFinding`."""

    code: str
    severity: str  # "CRITICAL" | "WARNING" | "INFO"
    confidence: str  # "CONFIRMED" | "NEEDS_MANUAL_CHECK"
    category: str = "sch_semantics"
    message: str = ""
    designators: list[str] = field(default_factory=list)
    net_name: str = ""
    location_mil: tuple[float, float] | None = None
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class SemanticDevice:
    designator: str
    part_name: str
    value: str
    role: str
    unit_count: int = 1
    comp_ids: list[str] = field(default_factory=list)
    attrs: dict[str, Any] = field(default_factory=dict)
    pin_nets: dict[str, str] = field(default_factory=dict)
    pin_names: dict[str, str] = field(default_factory=dict)
    pin_types: dict[str, str] = field(default_factory=dict)
    pin_units: dict[str, str] = field(default_factory=dict)
    positive_rails: list[str] = field(default_factory=list)
    ground_or_neg_rails: list[str] = field(default_factory=list)
    io_voltages: list[float] = field(default_factory=list)
    supply_max_v: float | None = None
    supply_min_v: float = 0.0
    power_domain: str = "ALWAYS_ON"  # "ALWAYS_ON" | "SWITCHED" | "MIXED" | "PASSIVE"
    pages: list[str] = field(default_factory=list)
    location_mil: tuple[float, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class CrossPageNet:
    name: str
    nominal_voltage_v: float | None = None
    is_power_rail: bool = False
    is_ground: bool = False
    is_negative_rail: bool = False
    power_domain: str = "SIGNAL"  # "ALWAYS_ON" | "SWITCHED" | "GND" | "SIGNAL"
    pages: list[str] = field(default_factory=list)
    pins: list[tuple[str, str, str]] = field(default_factory=list)  # (designator, pin_num, pin_name)
    is_cross_page: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "nominal_voltage_v": self.nominal_voltage_v,
            "is_power_rail": self.is_power_rail,
            "is_ground": self.is_ground,
            "is_negative_rail": self.is_negative_rail,
            "power_domain": self.power_domain,
            "pages": list(self.pages),
            "pin_count": len(self.pins),
            "pins": [
                {"designator": d, "pin_number": pn, "pin_name": pnm}
                for d, pn, pnm in self.pins
            ],
            "is_cross_page": self.is_cross_page,
        }


@dataclass
class CrossPageSemanticGraph:
    project_name: str
    source_mode: str  # "sch+pcb" | "sch_only" | "pcb_fallback"
    sch_file_count: int
    page_count: int
    devices: dict[str, SemanticDevice] = field(default_factory=dict)
    nets: dict[str, CrossPageNet] = field(default_factory=dict)
    rail_voltages: dict[str, float] = field(default_factory=dict)
    rail_domains: dict[str, str] = field(default_factory=dict)
    cross_page_nets_bridged: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "project_name": self.project_name,
            "source_mode": self.source_mode,
            "sch_file_count": self.sch_file_count,
            "page_count": self.page_count,
            "device_count": len(self.devices),
            "net_count": len(self.nets),
            "cross_page_nets_bridged": list(self.cross_page_nets_bridged),
            "rail_voltages": dict(self.rail_voltages),
            "rail_domains": dict(self.rail_domains),
            "devices": {k: v.to_dict() for k, v in self.devices.items()},
            "nets": {k: v.to_dict() for k, v in self.nets.items()},
        }


@dataclass
class SchematicSemanticReport:
    project_name: str
    source_mode: str
    sch_file_count: int
    page_count: int
    device_count: int
    net_count: int
    cross_page_nets_bridged: list[str] = field(default_factory=list)
    i2c_buses: list[dict[str, Any]] = field(default_factory=list)
    power_sequence_edges: list[dict[str, Any]] = field(default_factory=list)
    device_domains: list[dict[str, Any]] = field(default_factory=list)
    critical_count: int = 0
    warning_count: int = 0
    info_count: int = 0
    passed: bool = True
    issues: list[SemanticAuditIssue] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "project_name": self.project_name,
            "source_mode": self.source_mode,
            "sch_file_count": self.sch_file_count,
            "page_count": self.page_count,
            "device_count": self.device_count,
            "net_count": self.net_count,
            "cross_page_nets_bridged": list(self.cross_page_nets_bridged),
            "i2c_buses": list(self.i2c_buses),
            "power_sequence_edges": list(self.power_sequence_edges),
            "device_domains": list(self.device_domains),
            "critical_count": self.critical_count,
            "warning_count": self.warning_count,
            "info_count": self.info_count,
            "passed": self.passed,
            "issues": [it.to_dict() for it in self.issues],
        }


# ---------------------------------------------------------------------------
# Fast Multi-File .esch2 Loader (Deduplicates Embedded Libraries Across Pages)
# ---------------------------------------------------------------------------

class _UnionFind:
    def __init__(self) -> None:
        self.parent: dict[str, str] = {}

    def add(self, x: str) -> None:
        if x not in self.parent:
            self.parent[x] = x

    def find(self, x: str) -> str:
        if x not in self.parent:
            self.parent[x] = x
            return x
        root = x
        while self.parent[root] != root:
            root = self.parent[root]
        cur = x
        while self.parent[cur] != root:
            nxt = self.parent[cur]
            self.parent[cur] = root
            cur = nxt
        return root

    def union(self, a: str, b: str) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[rb] = ra


_SCH_SEMANTIC_RECORD_BYTES_RE = re.compile(
    rb'"type"\s*:\s*"(?:DOCHEAD|META|CANVAS|PIN|ATTR|COMPONENT|WIRE|LINE)"'
)


def _filter_sch_bytes_to_lines(raw_bytes: bytes) -> list[str]:
    """Fast C-level byte pre-filter skipping BLOB/FOOTPRINT/drawing records before UTF-8 decode.

    Slices strictly up to the V3 outer-header `||` delimiter so reordered JSON keys can never
    be truncated and inner-payload text never causes false matches.
    """
    keep_re = _SCH_SEMANTIC_RECORD_BYTES_RE
    out: list[str] = []
    for ln in raw_bytes.splitlines():
        if not ln:
            continue
        sep = ln.find(b"||")
        hdr = ln[:sep] if sep != -1 else ln[:256]
        if keep_re.search(hdr) is not None:
            out.append(ln.decode("utf-8", errors="replace"))
    return out


def _read_lines_from_sch_file(path: Path) -> list[str]:
    if not path.is_file():
        return []
    raw_bytes = path.read_bytes()
    if path.suffix.lower() == ".epro2" or raw_bytes[:4] == b"PK\x03\x04":
        import io as _io

        with zipfile.ZipFile(_io.BytesIO(raw_bytes), "r") as zf:
            names = zf.namelist()
            target = next(
                (n for n in names if n.lower().endswith(".epru")),
                next((n for n in names if n.lower().endswith(".esch2")), None),
            )
            if not target:
                return []
            return _filter_sch_bytes_to_lines(zf.read(target))
    return _filter_sch_bytes_to_lines(raw_bytes)


def _stream_parse_multi_esch2(esch2_files: list[Path], proj_root: Path | None) -> list[SchematicDocument]:
    """Parse multi-page `.esch2` sets rapidly for read-only semantic graph extraction.

    Deduplicates repeated SYMBOL/DEVICE blocks across files and pre-filters non-electrical
    records; returned `SchematicDocument` instances are strictly read-only (line indices
    reflect filtered records and must not be passed to `SafeEschPatcher`).
    """
    symbol_records: dict[str, dict[tuple[str, str], RawRecord]] = {}
    symbol_meta: dict[str, dict[str, Any]] = {}
    device_meta: dict[str, dict[str, Any]] = {}
    completed_syms: set[str] = set()
    completed_devs: set[str] = set()

    def _scan_lines(
        lines_src: list[str],
        collect_sch: bool,
    ) -> list[tuple[int, int, str, str, dict[tuple[str, str], RawRecord], int]]:
        cur_type = ""
        cur_uuid = ""
        cur_client = ""
        skip_block = False
        in_sch = False
        sch_start = 0
        sch_records: dict[tuple[str, str], RawRecord] = {}
        sch_max_t = 0
        blocks: list[tuple[int, int, str, str, dict[tuple[str, str], RawRecord], int]] = []

        for idx, raw_line in enumerate(lines_src):
            if not raw_line:
                continue
            if '"DOCHEAD"' in raw_line:
                parsed_dh = parse_epcb2_line(raw_line)
                if parsed_dh is not None and str(parsed_dh[0].get("type", "")) == "DOCHEAD":
                    if in_sch:
                        blocks.append((sch_start, idx, cur_uuid, cur_client, sch_records, sch_max_t))
                        in_sch = False
                    if cur_type == "SYMBOL" and cur_uuid and not skip_block:
                        completed_syms.add(cur_uuid)
                    elif cur_type == "DEVICE" and cur_uuid and not skip_block:
                        completed_devs.add(cur_uuid)
                    inner_dh = parsed_dh[1]
                    if isinstance(inner_dh, dict):
                        cur_type = str(inner_dh.get("docType", ""))
                        cur_uuid = str(inner_dh.get("uuid", ""))
                        cur_client = str(inner_dh.get("client", ""))
                    else:
                        cur_type, cur_uuid, cur_client = "", "", ""
                    if cur_type in ("FOOTPRINT", "PCB", "BLOB", "3D_MODEL"):
                        skip_block = True
                    elif cur_type == "SYMBOL":
                        skip_block = bool(cur_uuid and cur_uuid in completed_syms)
                    elif cur_type == "DEVICE":
                        skip_block = bool(cur_uuid and cur_uuid in completed_devs)
                    elif collect_sch and cur_type in ("SCH_PAGE", "SCHEMATIC"):
                        skip_block = False
                        in_sch = True
                        sch_start = idx
                        sch_records = {}
                        sch_max_t = 0
                    else:
                        skip_block = True
                    continue

            if skip_block:
                continue

            if cur_type == "SYMBOL":
                if '"META"' not in raw_line and '"PIN"' not in raw_line and '"ATTR"' not in raw_line:
                    continue
                parsed = parse_epcb2_line(raw_line)
                if parsed is None:
                    continue
                outer, inner = parsed
                rtype = str(outer.get("type", ""))
                ticket = int(outer.get("ticket", 0) or 0)
                rec_id = str(outer.get("id", rtype))
                if rtype == "META" and isinstance(inner, dict):
                    symbol_meta[cur_uuid] = dict(inner)
                elif rtype in ("PIN", "ATTR"):
                    bucket = symbol_records.setdefault(cur_uuid, {})
                    key = (rtype, rec_id)
                    cand = RawRecord(cur_type, cur_uuid, cur_client, rtype, rec_id, ticket, inner, idx)
                    prev = bucket.get(key)
                    if prev is None or cand.ticket >= prev.ticket:
                        bucket[key] = cand
            elif cur_type == "DEVICE":
                if '"META"' not in raw_line:
                    continue
                parsed = parse_epcb2_line(raw_line)
                if parsed is None:
                    continue
                outer, inner = parsed
                if str(outer.get("type", "")) == "META" and isinstance(inner, dict):
                    device_meta[cur_uuid] = dict(inner)
            elif in_sch:
                if (
                    '"ATTR"' not in raw_line
                    and '"LINE"' not in raw_line
                    and '"WIRE"' not in raw_line
                    and '"COMPONENT"' not in raw_line
                    and '"META"' not in raw_line
                    and '"CANVAS"' not in raw_line
                ):
                    continue
                parsed = parse_epcb2_line(raw_line)
                if parsed is None:
                    continue
                outer, inner = parsed
                rtype = str(outer.get("type", ""))
                ticket = int(outer.get("ticket", 0) or 0)
                if ticket > sch_max_t:
                    sch_max_t = ticket
                rec_id = str(outer.get("id", rtype))
                key = (rtype, rec_id)
                cand = RawRecord(cur_type, cur_uuid, cur_client, rtype, rec_id, ticket, inner, idx)
                prev = sch_records.get(key)
                if prev is None or cand.ticket > prev.ticket or (
                    cand.ticket == prev.ticket and cand.client <= prev.client
                ):
                    sch_records[key] = cand

        if in_sch:
            blocks.append((sch_start, len(lines_src), cur_uuid, cur_client, sch_records, sch_max_t))
        if cur_type == "SYMBOL" and cur_uuid and not skip_block:
            completed_syms.add(cur_uuid)
        elif cur_type == "DEVICE" and cur_uuid and not skip_block:
            completed_devs.add(cur_uuid)
        return blocks

    if proj_root is not None and proj_root.is_dir():
        for ext in (".elib2", ".esym2", ".edev2"):
            for lib_f in sorted(proj_root.rglob(f"*{ext}")):
                try:
                    _scan_lines(_filter_sch_bytes_to_lines(lib_f.read_bytes()), collect_sch=False)
                except OSError:
                    continue

    raw_file_blocks: list[tuple[Path, int, list[tuple[int, int, str, str, dict[tuple[str, str], RawRecord], int]]]] = []
    for fpath in esch2_files:
        try:
            flines = _read_lines_from_sch_file(fpath)
        except (OSError, zipfile.BadZipFile):
            continue
        fblocks = _scan_lines(flines, collect_sch=True)
        raw_file_blocks.append((fpath, len(flines), fblocks))

    symbol_pins: dict[str, dict[str, SchSymbolPin]] = {}
    for sym_uuid, recs in symbol_records.items():
        live_sym = {k: v for k, v in recs.items() if v.data is not None}
        pin_attrs_by_eid: dict[str, dict[str, str]] = {}
        for rec in live_sym.values():
            if rec.rec_type == "ATTR" and rec.data:
                pid = str(rec.data.get("parentId") or "")
                kname = str(rec.data.get("key") or "")
                if pid and kname in ("Pin Number", "Pin Name", "Pin Type"):
                    pin_attrs_by_eid.setdefault(pid, {})[kname] = str(rec.data.get("value") or "")
        pins_map: dict[str, SchSymbolPin] = {}
        for rec in live_sym.values():
            if rec.rec_type == "PIN" and rec.data:
                pmeta = pin_attrs_by_eid.get(rec.rec_id, {})
                pnum = pmeta.get("Pin Number", "").strip() or rec.rec_id
                pname = pmeta.get("Pin Name", "").strip() or pnum
                ptype = pmeta.get("Pin Type", "Undefined").strip() or "Undefined"
                pins_map[rec.rec_id] = SchSymbolPin(
                    pin_id=rec.rec_id,
                    x=float(rec.data.get("x", 0.0) or 0.0),
                    y=float(rec.data.get("y", 0.0) or 0.0),
                    length=float(rec.data.get("length", 10.0) or 0.0),
                    rotation=float(rec.data.get("rotation", 0.0) or 0.0),
                    pin_number=pnum,
                    pin_name=pname,
                    pin_type=ptype,
                    raw=dict(rec.data),
                    part_id=str(rec.data.get("partId") or ""),
                )
        if pins_map:
            symbol_pins[sym_uuid] = pins_map

    docs: list[SchematicDocument] = []
    for fpath, total_ln, sch_blocks in raw_file_blocks:
        if not sch_blocks:
            continue
        f_start, f_end, f_uuid, f_client, _, _ = sch_blocks[0]
        doc = SchematicDocument(
            source_path=fpath,
            doc_uuid=f_uuid,
            client=f_client,
            max_ticket=max(b[5] for b in sch_blocks),
            sch_block_start_line=f_start,
            sch_block_end_line=f_end if f_end <= total_ln else total_ln,
            symbol_pins=symbol_pins,
            symbol_meta=symbol_meta,
            device_meta=device_meta,
        )
        for b_start, b_end, p_uuid, p_client, p_records, p_max_t in sch_blocks:
            live = {k: v for k, v in p_records.items() if v.data is not None}
            meta_rec = live.get(("META", "META"))
            page_title = str(meta_rec.data.get("title") or "") if (meta_rec and meta_rec.data) else ""
            doc.pages[p_uuid] = SchPageInfo(
                doc_uuid=p_uuid,
                client=p_client,
                title=page_title,
                max_ticket=p_max_t,
                block_start_line=b_start,
                block_end_line=b_end,
                compacted_records=live,
            )
            canvas_rec = live.get(("CANVAS", "CANVAS"))
            page_canvas_y_up = bool(
                canvas_rec
                and canvas_rec.data
                and str(canvas_rec.data.get("yAxisDirection") or "").strip().lower() == "up"
            )
            page_comps: dict[str, SchComponent] = {}
            page_wires: dict[str, SchWireGroup] = {}
            pending_lines: list[RawRecord] = []
            pending_attrs: list[RawRecord] = []
            for rec in sorted(live.values(), key=lambda r: r.line_index):
                d = rec.data
                assert d is not None
                t = rec.rec_type
                if t == "COMPONENT":
                    comp_ydir = str(d.get("yAxisDirection") or "").strip().lower()
                    comp_y_up = (comp_ydir == "up") or (not comp_ydir and page_canvas_y_up)
                    page_comps[rec.rec_id] = SchComponent(
                        id=rec.rec_id,
                        ticket=rec.ticket,
                        part_id=str(d.get("partId") or ""),
                        x=float(d.get("x", 0.0) or 0.0),
                        y=float(d.get("y", 0.0) or 0.0),
                        rotation=float(d.get("rotation", 0.0) or 0.0),
                        is_mirror=bool(d.get("isMirror", False)),
                        attrs=dict(d.get("attrs") or {}),
                        page_uuid=p_uuid,
                        raw=dict(d),
                        y_axis_up=comp_y_up,
                    )
                elif t == "WIRE":
                    page_wires[rec.rec_id] = SchWireGroup(
                        id=rec.rec_id,
                        ticket=rec.ticket,
                        page_uuid=p_uuid,
                        raw=dict(d),
                    )
                elif t == "LINE":
                    pending_lines.append(rec)
                elif t == "ATTR":
                    pending_attrs.append(rec)

            for rec in pending_lines:
                d = rec.data
                assert d is not None
                lg = str(d.get("lineGroup") or "")
                if lg and lg in page_wires:
                    page_wires[lg].segments.append(
                        SchWireSegment(
                            id=rec.rec_id,
                            ticket=rec.ticket,
                            line_group=lg,
                            start_x=float(d.get("startX", 0.0) or 0.0),
                            start_y=float(d.get("startY", 0.0) or 0.0),
                            end_x=float(d.get("endX", 0.0) or 0.0),
                            end_y=float(d.get("endY", 0.0) or 0.0),
                            page_uuid=p_uuid,
                            raw=dict(d),
                        )
                    )

            comp_ids_sorted = sorted(page_comps.keys(), key=len, reverse=True)
            for rec in pending_attrs:
                d = rec.data
                assert d is not None
                pid = str(d.get("parentId") or "")
                kname = str(d.get("key") or "")
                val = d.get("value")
                if not pid or not kname:
                    continue
                if pid in page_comps:
                    comp = page_comps[pid]
                    comp.child_attrs[kname] = (rec.rec_id, val, dict(d))
                    if val is not None and str(val) != "":
                        comp.attrs[kname] = val
                elif pid in page_wires:
                    if kname == "NET":
                        page_wires[pid].net_name = str(val or "").strip()
                        page_wires[pid].net_attr_id = rec.rec_id
                else:
                    for cid in comp_ids_sorted:
                        if pid.startswith(cid) and len(pid) > len(cid):
                            rest = pid[len(cid):]
                            pin_eid = rest[1:] if rest.startswith("-") else rest
                            if pin_eid:
                                page_comps[cid].pin_attrs.setdefault(pin_eid, {})[kname] = (
                                    rec.rec_id,
                                    val,
                                    dict(d),
                                )
                            break

            for comp in page_comps.values():
                sym_uuid = str(comp.attrs.get("Symbol") or "").strip()
                dev_uuid = _extract_device_uuid_from_raw(comp.attrs)
                dmeta = device_meta.get(dev_uuid, {})
                if not sym_uuid and isinstance(dmeta.get("attributes"), dict):
                    sym_uuid = str(dmeta["attributes"].get("Symbol") or "").strip()
                smeta = symbol_meta.get(sym_uuid, {})
                if isinstance(dmeta.get("attributes"), dict):
                    for dk, dv in dmeta["attributes"].items():
                        if dv is not None and str(dv).strip() != "" and not str(dv).startswith("={"):
                            cur = comp.attrs.get(dk)
                            if cur is None or str(cur).strip() == "":
                                comp.attrs[dk] = dv
                raw_des = str(comp.attrs.get("Designator") or "").strip()
                comp.designator = "" if raw_des.startswith("={") else raw_des
                comp.name = str(comp.attrs.get("Name") or "").strip()
                comp.value = str(comp.attrs.get("Value") or "").strip()
                comp.unique_id = str(comp.attrs.get("Unique ID") or "").strip()
                comp.symbol_uuid = sym_uuid
                comp.device_uuid = dev_uuid
                comp.is_drawing_frame = (
                    "@Project Name" in comp.attrs
                    or smeta.get("docType") == 20
                    or _extract_device_title_from_raw(comp.attrs).startswith("Drawing-Symbol")
                )
                comp.is_net_flag = _is_net_flag_component(comp.attrs, smeta, dmeta)
                if comp.is_net_flag:
                    comp.global_net_name = str(
                        comp.attrs.get("Global Net Name") or comp.attrs.get("Name") or ""
                    ).strip()
                doc.components[comp.id] = comp

            for wg in page_wires.values():
                if wg.net_name:
                    wg.resolved_net = wg.net_name
                doc.wires[wg.id] = wg
        docs.append(doc)
    return docs


def _resolve_inputs(
    project_or_doc: str | Path | PcbDocument,
    sch_docs: list[SchematicDocument] | None = None,
) -> tuple[PcbDocument | None, list[SchematicDocument], str]:
    """Resolve `(pcb_doc, sch_docs_list, project_name)` safely with zero crash when `.esch2` or `.epcb2` is absent."""
    pcb_doc: PcbDocument | None = None
    proj_root: Path | None = None
    proj_name = "unknown_project"

    if isinstance(project_or_doc, PcbDocument):
        pcb_doc = project_or_doc
        src_p = pcb_doc.source_path
        proj_root = (
            src_p.parent.parent
            if src_p.parent.name.lower() in ("pcb", "pcb_variants")
            else src_p.parent
        )
        proj_name = (
            src_p.parent.parent.name
            if src_p.parent.name.lower() in ("pcb", "pcb_variants")
            else src_p.stem
        )
        if sch_docs is not None:
            return pcb_doc, list(sch_docs), proj_name

        esch_candidates: list[Path] = []
        if src_p.is_file() and src_p.suffix.lower() in (".epru", ".epro2"):
            esch_candidates = [src_p]
        elif proj_root.is_dir():
            try:
                esch_candidates = find_esch2_files(proj_root)
            except FileNotFoundError:
                esch_candidates = []
    else:
        in_p = Path(project_or_doc)
        if in_p.is_file():
            suf = in_p.suffix.lower()
            if suf == ".epcb2":
                pcb_doc = parse_epcb2(in_p)
                proj_root = (
                    in_p.parent.parent
                    if in_p.parent.name.lower() in ("pcb", "pcb_variants")
                    else in_p.parent
                )
                proj_name = proj_root.name if proj_root.name else in_p.stem
            elif suf == ".eprj3":
                proj_root = in_p.parent
                proj_name = in_p.stem
            elif suf in (".esch2", ".epru", ".epro2"):
                proj_root = in_p.parent
                proj_name = in_p.stem
                if suf in (".epru", ".epro2"):
                    try:
                        pcb_doc = parse_epcb2(in_p)
                    except (FileNotFoundError, ValueError, OSError):
                        pcb_doc = None
                if sch_docs is None:
                    return pcb_doc, [parse_esch2(in_p)], proj_name
            else:
                proj_root = in_p.parent
                proj_name = in_p.stem
        else:
            eprj_matches = [p for p in in_p.rglob("*.eprj3") if "_raw_extracted" not in str(p)] if in_p.is_dir() else []
            proj_root = eprj_matches[0].parent if len(eprj_matches) == 1 else in_p
            proj_name = eprj_matches[0].stem if len(eprj_matches) == 1 else in_p.name

        if pcb_doc is None and proj_root is not None and proj_root.is_dir():
            try:
                pcb_files = [f for f in find_epcb2_files(proj_root) if "_raw_extracted" not in str(f)] or find_epcb2_files(proj_root)
                if pcb_files:
                    pcb_doc = parse_epcb2(pcb_files[0])
            except (FileNotFoundError, ValueError, OSError):
                pcb_doc = None

        if sch_docs is not None:
            return pcb_doc, list(sch_docs), proj_name

        esch_candidates = []
        if proj_root is not None and proj_root.is_dir():
            try:
                esch_candidates = find_esch2_files(proj_root)
            except FileNotFoundError:
                esch_candidates = []

    non_raw = [f for f in esch_candidates if "_raw_extracted" not in str(f)]
    if non_raw:
        esch_candidates = non_raw

    if not esch_candidates:
        return pcb_doc, [], proj_name

    total_bytes = 0
    for f in esch_candidates:
        try:
            total_bytes += f.stat().st_size
        except OSError:
            continue

    if len(esch_candidates) == 1 and total_bytes <= 6_000_000:
        try:
            return pcb_doc, [parse_esch2(esch_candidates[0])], proj_name
        except (OSError, ValueError, zipfile.BadZipFile):
            return pcb_doc, [], proj_name

    if len(esch_candidates) <= 4 and total_bytes <= 6_000_000:
        loaded: list[SchematicDocument] = []
        for ef in esch_candidates:
            try:
                loaded.append(parse_esch2(ef))
            except (OSError, ValueError, zipfile.BadZipFile):
                continue
        return pcb_doc, loaded, proj_name

    return pcb_doc, _stream_parse_multi_esch2(esch_candidates, proj_root), proj_name


# ---------------------------------------------------------------------------
# Net Connector, DNP, Multi-Unit Merging & Role Classification Helpers
# ---------------------------------------------------------------------------

def _extract_net_connector_label(
    comp: SchComponent,
    sym_meta: dict[str, dict[str, Any]],
    dev_meta: dict[str, dict[str, Any]],
) -> str:
    """Return global/cross-page net label if `comp` is a NetFlag, Power/Ground symbol, or NetPort."""
    if comp.is_drawing_frame:
        return ""
    smeta = sym_meta.get(comp.symbol_uuid, {})
    dmeta = dev_meta.get(comp.device_uuid, {})
    if smeta.get("docType") == 20:
        return ""
    dtags = [str(t) for t in (dmeta.get("tags") or [])]
    if "图纸" in dtags:
        return ""

    is_port_or_flag = (
        comp.is_net_flag
        or smeta.get("docType") in (18, 19)
        or any(t in ("网络标识", "网络端口", "NetFlag", "NetPort", "Port") for t in dtags)
    )
    if not is_port_or_flag and not comp.designator:
        desc = str(comp.attrs.get("Description") or "").strip().lower()
        dev_title = _extract_device_title_from_raw(comp.attrs).lower()
        stitle = str(smeta.get("title") or "").strip().lower()
        if (
            desc.startswith(("netport", "power-", "ground-", "netflag", "port-", "sheetport"))
            or dev_title.startswith(("netport", "power-", "ground-", "netflag", "port"))
            or stitle.startswith(("netport", "power-", "ground-", "netflag"))
            or bool(str(comp.attrs.get("Global Net Name") or "").strip())
        ):
            is_port_or_flag = True

    if not is_port_or_flag:
        return ""

    for raw_cand in (
        comp.global_net_name,
        comp.attrs.get("Global Net Name"),
        comp.name,
        comp.attrs.get("Name"),
        comp.value,
    ):
        if raw_cand is not None:
            s = str(raw_cand).strip()
            if s and not s.startswith("={"):
                return s
    return ""


def _is_attrs_dnp(attrs: dict[str, Any], designator: str = "") -> bool:
    for bom_key in ("Add into BOM", "BOM", "Include in BOM"):
        v = attrs.get(bom_key)
        if v is not None and str(v).strip().lower() in ("false", "0", "no", "否"):
            return True
    proxy = ComponentPrimitive(
        id=designator or "tmp",
        ticket=0,
        layer_id=1,
        x=0.0,
        y=0.0,
        angle=0.0,
        designator=designator,
        attrs=attrs,
    )
    return is_component_dnp(proxy)


def _normalize_base_designator(
    raw_des: str,
    part_id: str,
    all_raw_des_upper: set[str],
    pcb_des_upper: set[str],
) -> str:
    """Normalize multi-unit schematic designators (`U1.1`, `U1.A`, `U1A`/`U1B`) into canonical base `U1`."""
    s = raw_des.strip()
    if not s or "?" in s:
        return ""
    m_dot = re.fullmatch(r"([A-Za-z]+\d+)\.(?:\d+|[A-Za-z])", s)
    if m_dot:
        return m_dot.group(1).upper()

    u = s.upper()
    if u in pcb_des_upper:
        return u

    m_alpha = re.fullmatch(r"([A-Z]+\d+)([A-H])", u)
    if m_alpha:
        base, suffix = m_alpha.group(1), m_alpha.group(2)
        sibling = f"{base}{'B' if suffix == 'A' else 'A'}"
        has_multi_part_id = bool(re.search(r"(?:\.\d+|PART\s*[A-H]|UNIT\s*[A-H])$", part_id.strip(), re.IGNORECASE))
        if base in pcb_des_upper or base in all_raw_des_upper or sibling in all_raw_des_upper or has_multi_part_id:
            return base
    return u


def _resolve_best_part_name(attrs: dict[str, Any], value: str, fallback_name: str) -> str:
    for key in ("Manufacturer Part", "LCSC Part Name", "DeviceTitle", "DeviceName", "Name", "Value"):
        raw = attrs.get(key)
        if raw is None:
            continue
        s = str(raw).strip()
        if not s or s.startswith("={"):
            continue
        if s.startswith("{"):
            try:
                parsed_name = str(json.loads(s).get("name") or "").strip()
                if parsed_name and not parsed_name.startswith("={"):
                    return parsed_name
            except json.JSONDecodeError:
                continue
            continue
        return s
    return value or fallback_name


def _has_opamp_pins(pin_names: dict[str, str]) -> bool:
    u_names = {pn.strip().upper() for pn in pin_names.values() if pn}
    has_pos = any(
        n in ("+IN", "IN+", "VIN+", "INP", "+INA", "INA+", "IN1+", "+IN1", "+IN/A", "+IN A", "NON-INV")
        for n in u_names
    )
    has_neg = any(
        n in ("-IN", "IN-", "IN–", "VIN-", "INN", "-INA", "INA-", "IN1-", "-IN1", "-IN/A", "-IN A", "INV")
        for n in u_names
    )
    has_out = any(
        n in ("OUT", "VOUT", "OUT1", "OUTA", "OUT/A", "OUT A", "OUTPUT")
        for n in u_names
    )
    return has_pos and has_neg and has_out


def _classify_semantic_device_role(
    designator: str,
    part_name: str,
    value: str,
    attrs: dict[str, Any],
    pin_nets: dict[str, str],
    pin_names: dict[str, str],
) -> str:
    proxy_doc = PcbDocument(
        source_path=Path("semantic_proxy.epcb2"),
        doc_uuid="proxy",
        client="proxy",
        max_ticket=1,
        pcb_block_end_line=1,
    )
    proxy_comp = ComponentPrimitive(
        id=designator,
        ticket=1,
        layer_id=1,
        x=0.0,
        y=0.0,
        angle=0.0,
        designator=designator,
        attrs=attrs,
    )
    proxy_doc.components[designator] = proxy_comp
    proxy_doc.component_pin_nets[designator] = dict(pin_nets)
    base_role = classify_component_role(proxy_doc, designator, {designator: pin_nets})

    u_des = designator.upper()
    combined = " ".join(
        str(x)
        for x in (
            part_name,
            value,
            attrs.get("Manufacturer Part") or "",
            attrs.get("LCSC Part Name") or "",
            attrs.get("Description") or "",
            " ".join(str(t) for t in (attrs.get("DeviceTags") or [])),
        )
        if x
    ).upper()

    if _PASSIVE_CONNECTOR_DES_RE.match(u_des) or any(
        kw in combined
        for kw in (
            "FPC-", "FFC-", "DIMM", "SODIMM", "RJ45", "DB9", "CONN-", "CONNECTOR", "PINHEADER",
            "PZ254", "PZ127", "PH254", "XH254", "KF2510", "KF301", "AFC01", "AFE03", "2X20",
            "连接器", "排针", "排母", "卡座", "插座",
        )
    ):
        if not _DEVBOARD_3V3_MODULE_RE.search(combined) and not u_des.startswith("EVK"):
            return "connector"

    if base_role in ("resistor", "capacitor", "inductor", "ferrite_bead", "crystal", "led", "switch", "testpoint_or_jumper", "tvs_esd", "diode", "connector"):
        if base_role == "resistor" and (u_des.startswith(("RN", "RP")) or "排阻" in combined or len(pin_nets) >= 6):
            return "resistor_array"
        return base_role

    if u_des.startswith(("RN", "RP")) or ("排阻" in combined and len(pin_nets) >= 4):
        return "resistor_array"
    mpn_only = " ".join(
        str(x)
        for x in (part_name, value, attrs.get("Manufacturer Part") or "", attrs.get("LCSC Part Name") or "")
        if x
    ).upper()
    if _INTEGRATED_PMIC_RE.search(combined):
        return "pmic"
    if _LOAD_SWITCH_RE.search(combined):
        return "load_switch"
    if _LEVEL_SHIFTER_OR_IOFF_RE.search(combined):
        return "level_shifter"
    if _VREF_IC_RE.search(combined):
        return "voltage_ref"
    if _EXTRA_DCDC_RE.search(mpn_only):
        return "dcdc"
    if _EXTRA_LDO_RE.search(mpn_only):
        return "ldo"
    if base_role in ("ldo", "dcdc"):
        return base_role
    if not _REG_NOT_OPAMP_RE.search(combined) and not _CURRENT_SENSE_AMP_RE.search(combined):
        if _OPAMP_MPN_RE.search(combined) or _has_opamp_pins(pin_names):
            return "opamp"
    if _ADC_IC_RE.search(combined):
        return "adc"
    if _DAC_IC_RE.search(combined):
        return "dac"
    if base_role == "transistor":
        return "transistor"
    # Pin-signature fallback for discrete buck/LDO symbols whose MPN is custom or unlisted
    if u_des.startswith(("U", "IC", "VR", "REG")) and 3 <= len(pin_names) <= 12:
        u_pnames = {pn.strip().upper() for pn in pin_names.values() if pn}
        has_excl_pin = any(
            p in ("SCL", "SDA", "TX", "RX", "TXD", "RXD", "MOSI", "MISO", "SCLK", "D+", "D-", "DP", "DM", "HO", "LO", "VS", "FLG", "FAULT", "OC")
            for p in u_pnames
        )
        has_vin = any(p in ("VIN", "PVIN", "AVIN") for p in u_pnames)
        has_sw = any(p in ("SW", "LX") for p in u_pnames)
        has_vout = any(p in ("VOUT", "VO") for p in u_pnames)
        has_reg_ctrl = any(p in ("FB", "VFB", "ADJ", "PG", "PGOOD") for p in u_pnames)
        if not has_excl_pin and has_vin and has_reg_ctrl and (has_sw or has_vout):
            return "dcdc" if has_sw else "ldo"
    if base_role == "ic" or u_des.startswith(("U", "IC", "EVK")):
        return "ic"
    return base_role


# ---------------------------------------------------------------------------
# Signed Rail Voltage & Power-Gating Domain Inference
# ---------------------------------------------------------------------------

def _is_gnd_rail_name(net_name: str) -> bool:
    s = (net_name or "").strip()
    if not s or s.startswith("-"):
        return False
    u = s.upper()
    if re.match(r"^(?:VEE|VNEG|NEG[_0-9]|N\d+V)", u):
        return False
    return is_ground_net_name(s) or u in {"VSS", "VSSA", "VSSD", "AVSS", "DVSS", "GNDA", "GNDD", "PGND", "SGND"}


def _infer_signed_rail_voltage_from_name(net_name: str) -> float | None:
    """Infer signed DC nominal voltage (V) from net name (`+3.3V` -> `3.3`, `-5VA` -> `-5.0`, `GND` -> `0.0`)."""
    s = (net_name or "").strip()
    if not s or _ANON_LOCAL_NET_RE.match(s) or _HIER_LOCAL_NET_RE.match(s) or s.startswith("__LOCAL_"):
        return None
    u = s.upper()

    # 1. Explicit negative voltage rails (-5V, -5VA, -12V, -3V3, VEE_5V, N12V)
    m_neg_dec = re.match(r"^-\s*(\d{1,2}(?:\.\d+)?)\s*V(?:A|D|CC|EE|SS|_|$)", u)
    if m_neg_dec:
        return -float(m_neg_dec.group(1))
    m_neg_v = re.match(r"^-\s*(\d{1,2})V(\d{1,2})(?:A|D|_|$)", u)
    if m_neg_v:
        return -float(f"{m_neg_v.group(1)}.{m_neg_v.group(2)}")
    m_vee = re.match(r"^(?:VEE|VNEG|NEG)[_-]?(\d{1,2}(?:\.\d+)?)V?$", u)
    if m_vee:
        return -float(m_vee.group(1))
    m_nv = re.match(r"^N(\d{1,2})V(\d)?$", u)
    if m_nv:
        frac = m_nv.group(2)
        return -float(f"{m_nv.group(1)}.{frac}" if frac else m_nv.group(1))
    if u in ("VEE", "-VCC", "-VS"):
        return -5.0

    # 2. Ground nets
    if _is_gnd_rail_name(s):
        return 0.0

    # Exclude obvious digital / analog signal names containing voltage substrings (e.g. 3V3_I2C_SCL, 5V_UART_RX, VDD3V3_EN, SENSOR_1V8_DAT)
    has_sig_tok = bool(
        re.search(
            r"(?:^|_)(?:SCL|SDA|EN|ENABLE|PG|PGOOD|PWRGD|RST|NRST|RESET|IRQ|INT|ADC|PWM|TX|RX|TXD|RXD|UART|SPI|I2C|GPIO|CLK|MOSI|MISO|DAT|DATA|SIG|CTRL|DET|SENSE|LED)(?:_|\d|#|$)",
            u,
        )
    )
    if has_sig_tok:
        return None

    # 3. Exact decimal volt pattern (e.g. 4.096V, +3.3V, VCC+3.3V, 1.8V)
    m_dec = re.search(r"(?<![0-9])(\d{1,2}\.\d+)\s*V(?:A|D|CC|DD|OUT|IN|BUS|SYS|REF|_|$)", u)
    if m_dec:
        val = float(m_dec.group(1))
        if 0.4 <= val <= 60.0:
            return val

    # 4. XVY compact pattern (e.g. +3V3D, +5V5A, VCC0V6_DDR, AUDIO_3V3_SW, CAM_DVDD_1V5_SW, 1V8)
    m_xvy = re.search(r"(?<![0-9])(\d{1,2})V(\d{1,2})(?![0-9])", u)
    if m_xvy:
        val = float(f"{m_xvy.group(1)}.{m_xvy.group(2)}")
        if 0.4 <= val <= 60.0:
            return val

    # 5. Integer volt rail (e.g. +5V, 5V, +12V, +13VA, +10VA, OTG_VBUS_5V, VCC12V_DCIN)
    m_int = re.search(r"(?:^|[+_\-])(\d{1,2})V(?:A|D|CC|DD|OUT|IN|BUS|SYS|REF|_|$)", u)
    if m_int:
        val = float(m_int.group(1))
        if 1.0 <= val <= 60.0:
            return val

    # 6. Standard named rails without digits (including motherboard/DDR rails with EasyEDA `#N` suffixes)
    u_base = u.split("#")[0].strip()
    if u_base in ("VDD_CPU", "VDD_ARM", "VDD_BIG", "VDD_LIT", "VDD_GPU", "VDD_LOGIC", "VDD_NPU", "VDD_CORE", "VDD_SOC", "VCORE", "+VCCCORE", "+VCCGT", "+VCCSA"):
        return 0.9
    if u_base in ("VCC_DDR", "VDD_DDR", "VDD2_DDR", "VDDQ_DDR"):
        return 1.1
    if u_base in ("V_SM", "+V_SM", "+VDDQ", "VDDQ", "+1.2V_DDR", "V_DDR"):
        return 1.2
    if u_base in ("+VTT", "VTT", "VTT_DDR", "+VTT_DDR", "VCC0V6_DDR"):
        return 0.6
    if u_base.startswith(("+VCC", "+VDD")) and not any(k in u_base for k in ("EN", "PG", "PWRGD")):
        if "IO" in u_base:
            return None  # Do not assume x86 1.05V for generic +VDDIO/+VCCIO without explicit voltage digits
        return 3.3
    if "VBUS" in u_base and not any(k in u_base for k in ("DET", "SENSE", "EN", "FLT", "OC")):
        return 5.0
    if u_base in ("VBAT", "VSYS", "TG28_VSYS", "TG28_VBAT+", "LCD_VBAT"):
        return 3.8
    if is_positive_power_rail(u_base):
        v_ir = infer_rail_nominal_voltage(u_base)
        if v_ir is not None:
            return v_ir
    return None


def _infer_fixed_regulator_vout(dev: SemanticDevice) -> float | None:
    out_attr = dev.attrs.get("Output Voltage")
    if out_attr not in (None, ""):
        m_oa = re.search(r"(-?\d+(?:\.\d+)?)\s*V", str(out_attr), re.IGNORECASE)
        if m_oa:
            v = float(m_oa.group(1))
            if 0.5 <= abs(v) <= 48.0:
                return v

    u = f"{dev.part_name} {dev.value} {dev.attrs.get('LCSC Part Name') or ''}".upper()
    # Negative 79xx regulators
    m_79 = re.search(r"(?:LM|L|MC)?79(?:L|M)?(05|08|09|12|15)\b", u)
    if m_79:
        return -float(int(m_79.group(1)))
    # Positive 78xx regulators
    m_78 = re.search(r"(?:LM|L|MC)?78(?:L|M)?(05|08|09|12|15)\b", u)
    if m_78:
        return float(int(m_78.group(1)))
    # XC6206P182MR -> 1.8V, XC6206P332MR -> 3.3V, ME6211C33 -> 3.3V, HT7333 -> 3.3V, HT7550 -> 5.0V
    m_xc = re.search(r"XC62\d{2}P(\d{2})\d", u)
    if m_xc:
        c = m_xc.group(1)
        return float(f"{c[0]}.{c[1]}")
    m_me = re.search(r"(?:ME62\d{2}|RT9013|AP2112|SGM20\d{2}|MIC52\d{2}|MCP170\d)[A-Z\-]*?(12|15|18|25|28|30|33|50)(?:[^0-9]|$)", u)
    if m_me:
        c = m_me.group(1)
        return float(f"{c[0]}.{c[1]}")
    m_ht = re.search(r"HT7[35](18|25|30|33|36|50)\b", u)
    if m_ht:
        c = m_ht.group(1)
        return float(f"{c[0]}.{c[1]}")
    m_tlv = re.search(r"TLV7\d{2}(12|15|18|25|28|30|33)\b", u)
    if m_tlv:
        c = m_tlv.group(1)
        return float(f"{c[0]}.{c[1]}")
    # Precision references: MCP1541 -> 4.096V, MCP1525 -> 2.5V, REF3025/REF5025/ADR4525 -> 2.5V, REF3033 -> 3.3V, REF5040 -> 4.096V, LTC6655*-5 -> 5.0V
    if "MCP1541" in u or "REF3040" in u or "REF5040" in u or "ADR4540" in u:
        return 4.096
    if "MCP1525" in u or "REF3025" in u or "REF5025" in u or "ADR4525" in u or "LM4040-2.5" in u:
        return 2.5
    if "REF3030" in u or "REF5030" in u:
        return 3.0
    if "REF3033" in u or "REF5033" in u or "ADR4533" in u:
        return 3.3
    if "REF5050" in u or "ADR4550" in u or re.search(r"LTC6655[A-Z0-9]*-5\b", u):
        return 5.0
    if "LTC6655" in u and "-2.5" in u:
        return 2.5
    # Dash suffix: AMS1117-3.3, LP5907MFX-3.3, CJT1117B-3.3, TP5108E23E-28, AMS1117-1.8
    m_dash = re.search(r"[-_](1\.2|1\.5|1\.8|2\.5|2\.8|3\.0|3\.3|5\.0)(?:V|[^0-9.]|$)", u)
    if m_dash:
        return float(m_dash.group(1))
    m_code = re.search(r"(?:1117|5907|5108|6206|6211|2112|9013)[A-Z0-9]*[-_](12|15|18|25|28|30|33|50)(?:[^0-9]|$)", u)
    if m_code:
        c = m_code.group(1)
        return float(f"{c[0]}.{c[1]}")
    return None


def _regulator_vfb_reference(part_text: str) -> float:
    u = part_text.upper()
    if any(k in u for k in ("LM317", "1117")):
        return 1.25
    if any(k in u for k in ("LM2596", "LM2576")):
        return 1.23
    if "TPS5430" in u or "TPS5450" in u:
        return 1.221
    if any(k in u for k in ("MP1584", "MP2359", "MP2307", "TPS54", "ADP5071", "XL40", "AOZ12")):
        return 0.80
    if "TPS56" in u:
        return 0.768
    return 0.60


def _device_resistor_ohm(dev: SemanticDevice) -> float | None:
    proxy = ComponentPrimitive(
        id=dev.designator,
        ticket=0,
        layer_id=1,
        x=0.0,
        y=0.0,
        angle=0.0,
        designator=dev.designator,
        attrs=dev.attrs,
    )
    return parse_resistance_ohm(proxy)


def _device_capacitance_farad(dev: SemanticDevice) -> float | None:
    proxy = ComponentPrimitive(
        id=dev.designator,
        ticket=0,
        layer_id=1,
        x=0.0,
        y=0.0,
        angle=0.0,
        designator=dev.designator,
        attrs=dev.attrs,
    )
    return parse_capacitance_farad(proxy)


def _extract_resistor_pairs(devices: dict[str, SemanticDevice]) -> list[tuple[str, str, str, float | None, bool]]:
    """Return `[(designator, net_a, net_b, r_ohm, is_discrete_2pin)]` across discrete resistors & 8-pin arrays."""
    pairs: list[tuple[str, str, str, float | None, bool]] = []
    for des, dev in devices.items():
        if dev.role == "resistor":
            nets = [n for n in dev.pin_nets.values() if n]
            if len(nets) == 2 and nets[0] != nets[1]:
                pairs.append((des, nets[0], nets[1], _device_resistor_ohm(dev), True))
        elif dev.role == "resistor_array":
            rv = _device_resistor_ohm(dev)
            if set(dev.pin_nets.keys()) >= {"1", "2", "3", "4", "5", "6", "7", "8"} and len(dev.pin_nets) == 8:
                for p_a, p_b in (("1", "8"), ("2", "7"), ("3", "6"), ("4", "5")):
                    na, nb = dev.pin_nets.get(p_a, ""), dev.pin_nets.get(p_b, "")
                    if na and nb and na != nb:
                        pairs.append((des, na, nb, rv, False))
    return pairs


def _find_regulator_pins(
    dev: SemanticDevice,
    rail_voltages: dict[str, float],
    inductor_bridges: dict[str, list[tuple[str, str]]],
) -> dict[str, Any]:
    """Extract `vin_nets`, `vout_nets`, `en_pins` `[(pnum, pname, net)]`, `pg_pins` `[(pnum, pname, net)]`, `fb_pins`."""
    vin_nets: list[str] = []
    vout_nets: list[str] = []
    sw_nets: list[str] = []
    en_pins: list[tuple[str, str, str]] = []
    pg_pins: list[tuple[str, str, str]] = []
    fb_pins: list[tuple[str, str, str]] = []

    for pnum, net in dev.pin_nets.items():
        if not net:
            continue
        pname = (dev.pin_names.get(pnum) or "").strip()
        up = pname.upper()
        if _is_gnd_rail_name(net) or up in ("GND", "AGND", "PGND", "VSS", "EP", "EPAD"):
            continue
        if up in ("PG", "PGOOD", "PWRGD", "POK", "PWROK", "PGOD"):
            pg_pins.append((pnum, pname, net))
        elif up in ("EN", "EN1", "EN2", "CE", "RUN", "ON", "SHDN", "SHDN#", "~SHDN", "/SHDN", "EN/UV", "~EN", "EN#"):
            en_pins.append((pnum, pname, net))
        elif up.startswith("EN/SYNC") and not any(k in net.upper() for k in ("CLK", "SYNC")):
            en_pins.append((pnum, pname, net))
        elif up in ("FB", "FB1", "FB2", "VFB", "ADJ", "ADJUST", "FEEDBACK"):
            fb_pins.append((pnum, pname, net))
        elif up in ("SW", "SW1", "SW2", "LX", "LX1", "LX2", "PH"):
            sw_nets.append(net)
        elif any(up == k or up.startswith(k) for k in ("VOUT", "OUT", "VO")):
            vout_nets.append(net)
        elif any(up == k or up.startswith(k) for k in ("VIN", "IN", "PVIN", "AVIN", "INBK", "VBAT", "VCC", "VDD")):
            vin_nets.append(net)

    for swn in sw_nets:
        for _, far_net in inductor_bridges.get(swn, []):
            if not _is_gnd_rail_name(far_net) and far_net not in vout_nets:
                vout_nets.append(far_net)

    # Fallback when bare PCB has empty pin names (e.g. SOT23-5 buck or SOT-223 LDO)
    if not vin_nets and not vout_nets and dev.role in ("ldo", "dcdc"):
        cand_rails = []
        for net in set(dev.pin_nets.values()):
            if net and not _is_gnd_rail_name(net):
                v = rail_voltages.get(net)
                if v is not None and v > 0:
                    cand_rails.append((v, net))
        for pnum, net in dev.pin_nets.items():
            if net and net in inductor_bridges:
                for _, far_net in inductor_bridges[net]:
                    fv = rail_voltages.get(far_net)
                    if fv is not None and fv > 0:
                        cand_rails.append((fv, far_net))
        cand_rails.sort(reverse=True)
        uniq = []
        seen_n: set[str] = set()
        for v, n in cand_rails:
            if n not in seen_n:
                seen_n.add(n)
                uniq.append((v, n))
        if len(uniq) >= 2:
            is_boost = bool(re.search(r"BOOST|MT3608|TPS61|SY720|XL60|SX1308|ISL9113", dev.part_name, re.IGNORECASE))
            if is_boost:
                vin_nets.append(uniq[-1][1])
                vout_nets.append(uniq[0][1])
            else:
                vin_nets.append(uniq[0][1])
                vout_nets.append(uniq[-1][1])

    return {
        "vin_nets": vin_nets,
        "vout_nets": vout_nets,
        "en_pins": en_pins,
        "pg_pins": pg_pins,
        "fb_pins": fb_pins,
    }


# ---------------------------------------------------------------------------
# 1. Build Cross-Page Electrical Semantic Graph
# ---------------------------------------------------------------------------

def build_cross_page_schematic_graph(
    project_or_doc: str | Path | PcbDocument,
    sch_docs: list[SchematicDocument] | None = None,
) -> CrossPageSemanticGraph:
    """Build a unified cross-page multi-`.esch2` (+ optional `.epcb2`) electrical semantic graph."""
    pcb_doc, loaded_sch_docs, proj_name = _resolve_inputs(project_or_doc, sch_docs=sch_docs)

    has_sch = any(bool(sd.components) for sd in loaded_sch_docs)
    has_pcb = pcb_doc is not None and bool(pcb_doc.components)
    source_mode = "sch+pcb" if (has_sch and has_pcb) else ("sch_only" if has_sch else "pcb_fallback")

    # Merge symbol_pins, symbol_meta, device_meta across ALL loaded schematic docs
    merged_sym_pins: dict[str, dict[str, SchSymbolPin]] = {}
    merged_sym_meta: dict[str, dict[str, Any]] = {}
    merged_dev_meta: dict[str, dict[str, Any]] = {}
    for sd in loaded_sch_docs:
        merged_sym_pins.update(sd.symbol_pins)
        merged_sym_meta.update(sd.symbol_meta)
        merged_dev_meta.update(sd.device_meta)

    # Pre-extract PCB component maps when PCB is available
    pcb_comp_by_des: dict[str, ComponentPrimitive] = {}
    pcb_pins_by_des: dict[str, dict[str, str]] = {}
    pcb_meta_by_des: dict[str, dict[str, dict[str, str]]] = {}
    if pcb_doc is not None:
        comp_pins_pcb, _ = _build_comp_net_maps(pcb_doc)
        # Enrich from expanded pads in O(N_pads) via 4-char/2-char prefix buckets if PAD_NET was omitted
        if pcb_doc.pads:
            b4: dict[str, list[str]] = defaultdict(list)
            b2: dict[str, list[str]] = defaultdict(list)
            short_cids: list[str] = []
            for cid_k in sorted(pcb_doc.components.keys(), key=len, reverse=True):
                if len(cid_k) >= 4:
                    b4[cid_k[:4]].append(cid_k)
                elif len(cid_k) >= 2:
                    b2[cid_k[:2]].append(cid_k)
                elif cid_k:
                    short_cids.append(cid_k)
            for pad in pcb_doc.pads.values():
                if not pad.net_name:
                    continue
                pid_s = pad.id
                owner_cid = None
                if len(pid_s) > 4 and pid_s[:4] in b4:
                    owner_cid = next((c for c in b4[pid_s[:4]] if pad_belongs_to_comp_id(pid_s, c)), None)
                if owner_cid is None and len(pid_s) > 2 and pid_s[:2] in b2:
                    owner_cid = next((c for c in b2[pid_s[:2]] if pad_belongs_to_comp_id(pid_s, c)), None)
                if owner_cid is None and short_cids:
                    owner_cid = next((c for c in short_cids if pad_belongs_to_comp_id(pid_s, c)), None)
                if owner_cid:
                    comp_pins_pcb.setdefault(owner_cid, {}).setdefault(pad.num or pad.id, pad.net_name)
        for cid, pcomp in pcb_doc.components.items():
            if is_component_dnp(pcomp):
                continue
            pdes = (pcomp.designator or cid).strip().upper()
            if not pdes:
                continue
            pcb_comp_by_des[pdes] = pcomp
            pcb_pins_by_des[pdes] = dict(comp_pins_pcb.get(cid, {}))
            pcb_meta_by_des[pdes] = dict(pcb_doc.component_pin_meta.get(cid, {}))

    pcb_des_upper = set(pcb_comp_by_des.keys())
    all_raw_sch_des_upper: set[str] = set()
    for sd in loaded_sch_docs:
        for sc in sd.components.values():
            if sc.designator and "?" not in sc.designator:
                all_raw_sch_des_upper.add(sc.designator.strip().upper())

    net_uf = _UnionFind()
    net_label_candidates: dict[str, set[str]] = defaultdict(set)
    page_keys_seen: set[str] = set()
    net_token_pages: dict[str, set[str]] = defaultdict(set)

    # Schematic component unit records before merging into SemanticDevice
    unit_records: dict[str, list[tuple[SchComponent, str, dict[str, str], dict[str, SchSymbolPin]]]] = defaultdict(list)

    for doc_idx, sd in enumerate(loaded_sch_docs):
        page_ids = list(sd.pages.keys()) or [sd.doc_uuid or f"doc_{doc_idx}"]
        for p_uuid in page_ids:
            pinfo = sd.pages.get(p_uuid)
            page_label = (
                f"{sd.source_path.stem}:{pinfo.title}"
                if (pinfo and pinfo.title and pinfo.title != sd.source_path.stem)
                else sd.source_path.stem
            )
            page_key = f"{doc_idx}:{p_uuid or page_label}"
            page_keys_seen.add(page_key)

            p_comps = [
                c for c in sd.components.values()
                if (not c.page_uuid or c.page_uuid == p_uuid or len(page_ids) == 1)
            ]
            p_wires = [
                w for w in sd.wires.values()
                if (not w.page_uuid or w.page_uuid == p_uuid or len(page_ids) == 1)
            ]

            # Page-level geometric + wire connectivity Union-Find (tol = 0.6 in 10-mil sch units)
            local_uf = _UnionFind()
            wire_Segs: list[tuple[str, SchWireSegment]] = []
            point_nodes: list[tuple[str, float, float]] = []
            local_labels: dict[str, list[tuple[int, str]]] = defaultdict(list)  # node -> [(priority, net_token)]

            def _scoped_wire_token(raw_net: str) -> tuple[int, str]:
                rn = raw_net.strip()
                if _ANON_LOCAL_NET_RE.match(rn) or _HIER_LOCAL_NET_RE.match(rn):
                    return (2, f"__SCHPAGE_{doc_idx}_{p_uuid[:8]}:{rn}")
                return (1, f"GLOBAL:{rn}")

            for wg in p_wires:
                wnode = f"W:{wg.id}"
                local_uf.add(wnode)
                w_net = (wg.resolved_net or wg.net_name or "").strip()
                if w_net:
                    prio, tok = _scoped_wire_token(w_net)
                    local_labels[wnode].append((prio, tok))
                for seg in wg.segments:
                    wire_Segs.append((wnode, seg))
                    point_nodes.append((wnode, seg.start_x, seg.start_y))
                    point_nodes.append((wnode, seg.end_x, seg.end_y))

            # NetFlags & NetPorts
            real_page_comps: list[SchComponent] = []
            for comp in p_comps:
                if comp.is_drawing_frame or merged_sym_meta.get(comp.symbol_uuid, {}).get("docType") == 20:
                    continue
                nf_label = _extract_net_connector_label(comp, merged_sym_meta, merged_dev_meta)
                if nf_label:
                    nf_node = f"NF:{comp.id}"
                    local_uf.add(nf_node)
                    local_labels[nf_node].append((0, f"GLOBAL:{nf_label}"))
                    sym_pins = filter_symbol_pins_for_component(
                        merged_sym_pins.get(comp.symbol_uuid, {}), comp
                    )
                    pts = (
                        [
                            transform_symbol_pin(
                                pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                            )
                            for pin in sym_pins.values()
                        ]
                        if sym_pins
                        else [(comp.x, comp.y)]
                    )
                    for px, py in pts:
                        point_nodes.append((nf_node, px, py))
                else:
                    if not comp.designator or "?" in comp.designator:
                        continue
                    if _is_attrs_dnp(comp.attrs, comp.designator):
                        continue
                    real_page_comps.append(comp)

            # Component pin tips (filtered by `partId` for multi-unit symbols)
            comp_pin_nodes: dict[tuple[str, str], str] = {}
            comp_pin_overrides: dict[tuple[str, str], str] = {}
            for comp in real_page_comps:
                sym_pins = filter_symbol_pins_for_component(
                    merged_sym_pins.get(comp.symbol_uuid, {}), comp
                )
                for pin in sym_pins.values():
                    pnum = (pin.pin_number or pin.pin_id).strip()
                    p_override = comp.pin_attrs.get(pin.pin_id, {}).get("NET")
                    if p_override and p_override[1] is not None and str(p_override[1]).strip():
                        ov_net = str(p_override[1]).strip()
                        _, tok = _scoped_wire_token(ov_net)
                        comp_pin_overrides[(comp.id, pnum)] = tok
                        continue
                    pnode = f"P:{comp.id}:{pnum}"
                    local_uf.add(pnode)
                    comp_pin_nodes[(comp.id, pnum)] = pnode
                    px, py = transform_symbol_pin(
                        pin, comp.x, comp.y, comp.rotation, comp.is_mirror, y_axis_up=comp.y_axis_up
                    )
                    point_nodes.append((pnode, px, py))

            # Spatial grid bucketing (cell size 4.0 sch units) for O(N) point-point and point-segment joins at tol=0.6
            tol = 0.6
            pt_grid: dict[tuple[int, int], list[tuple[str, float, float]]] = defaultdict(list)
            for nid, px, py in point_nodes:
                gx, gy = int(math.floor(px / 4.0)), int(math.floor(py / 4.0))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        for onid, opx, opy in pt_grid.get((gx + dx, gy + dy), ()):
                            if nid != onid and math.hypot(px - opx, py - opy) <= tol:
                                local_uf.union(nid, onid)
                pt_grid[(gx, gy)].append((nid, px, py))

            for wnode, seg in wire_Segs:
                x0 = int(math.floor((min(seg.start_x, seg.end_x) - tol) / 4.0))
                x1 = int(math.floor((max(seg.start_x, seg.end_x) + tol) / 4.0))
                y0 = int(math.floor((min(seg.start_y, seg.end_y) - tol) / 4.0))
                y1 = int(math.floor((max(seg.start_y, seg.end_y) + tol) / 4.0))
                if (x1 - x0 + 1) * (y1 - y0 + 1) <= 2500:
                    for gx in range(x0, x1 + 1):
                        for gy in range(y0, y1 + 1):
                            for nid, px, py in pt_grid.get((gx, gy), ()):
                                if nid != wnode and _point_on_segment(
                                    px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol
                                ):
                                    local_uf.union(wnode, nid)
                else:
                    for nid, px, py in point_nodes:
                        if nid != wnode and _point_on_segment(
                            px, py, seg.start_x, seg.start_y, seg.end_x, seg.end_y, tol=tol
                        ):
                            local_uf.union(wnode, nid)

            # Collect labels & pin membership per connected local island
            island_labels: dict[str, list[tuple[int, str]]] = defaultdict(list)
            island_member_count: dict[str, int] = defaultdict(int)
            for nid in local_uf.parent:
                root = local_uf.find(nid)
                island_member_count[root] += 1
                if nid in local_labels:
                    island_labels[root].extend(local_labels[nid])

            island_token: dict[str, str] = {}
            for idx_isl, (root, cnt) in enumerate(island_member_count.items()):
                lbls = sorted(island_labels.get(root, []), key=lambda it: (it[0], it[1]))
                if lbls:
                    primary_tok = lbls[0][1]
                    net_uf.add(primary_tok)
                    for _, other_tok in lbls[1:]:
                        net_uf.add(other_tok)
                        net_uf.union(primary_tok, other_tok)
                    island_token[root] = primary_tok
                elif cnt >= 2:
                    syn_tok = f"__LOCAL_P{doc_idx}_{p_uuid[:6]}_{idx_isl}"
                    net_uf.add(syn_tok)
                    island_token[root] = syn_tok

            # Record resolved pin tokens for each schematic component on this page
            for comp in real_page_comps:
                base_des = _normalize_base_designator(comp.designator, comp.part_id, all_raw_sch_des_upper, pcb_des_upper)
                if not base_des:
                    continue
                sym_pins = filter_symbol_pins_for_component(
                    merged_sym_pins.get(comp.symbol_uuid, {}), comp
                )
                pin_tok_map: dict[str, str] = {}
                for pin in sym_pins.values():
                    pnum = (pin.pin_number or pin.pin_id).strip()
                    tok = ""
                    if (comp.id, pnum) in comp_pin_overrides:
                        tok = comp_pin_overrides[(comp.id, pnum)]
                        net_uf.add(tok)
                    elif (comp.id, pnum) in comp_pin_nodes:
                        root = local_uf.find(comp_pin_nodes[(comp.id, pnum)])
                        tok = island_token.get(root, "")
                    if tok:
                        pin_tok_map[pnum] = tok
                        net_token_pages[tok].add(page_label)
                unit_records[base_des].append((comp, page_label, pin_tok_map, sym_pins))

    # Cross-correlate with PCB `component_pin_nets` by `(designator, pin_number)`,
    # guarding against 2-pin passive pin swaps and NEVER merging distinct power/ground rails!
    for base_des, pmap in pcb_pins_by_des.items():
        for pnum, pcb_net in pmap.items():
            if not pcb_net:
                continue
            pcb_tok = f"PCB:{pcb_net}"
            net_uf.add(pcb_tok)
            net_label_candidates[pcb_tok].add(pcb_net)

    for base_des, units in unit_records.items():
        for comp, _, pin_tok_map, _ in units:
            for pnum, sch_tok in pin_tok_map.items():
                if sch_tok.startswith("GLOBAL:"):
                    net_label_candidates[sch_tok].add(sch_tok[len("GLOBAL:"):])
                elif sch_tok.startswith("__SCHPAGE_"):
                    net_label_candidates[sch_tok].add(sch_tok.split(":", 1)[1])
                else:
                    net_label_candidates[sch_tok].add(sch_tok)

    def _is_named_rail_label(lbl: str) -> bool:
        s = lbl.strip()
        if not s or s.startswith("__") or _ANON_LOCAL_NET_RE.match(s) or _HIER_LOCAL_NET_RE.match(s):
            return False
        return (
            _is_gnd_rail_name(s)
            or is_positive_power_rail(s)
            or _infer_signed_rail_voltage_from_name(s) is not None
        )

    root_labels: dict[str, set[str]] = defaultdict(set)
    root_pcb_rails: dict[str, set[str]] = defaultdict(set)
    for tok in list(net_uf.parent.keys()):
        rt = net_uf.find(tok)
        if tok.startswith("GLOBAL:"):
            root_labels[rt].add(tok[len("GLOBAL:"):])
        elif tok.startswith("PCB:"):
            pnet_raw = tok[len("PCB:"):]
            root_labels[rt].add(pnet_raw)
            if _is_named_rail_label(pnet_raw):
                root_pcb_rails[rt].add(pnet_raw.strip().upper())
        if tok in net_label_candidates:
            root_labels[rt].update(net_label_candidates[tok])

    def _rail_sig(labels: set[str]) -> tuple[bool, set[float], bool]:
        has_gnd = False
        vs: set[float] = set()
        has_nonzero_rail = False
        for lbl in labels:
            s = lbl.strip()
            if not s or s.startswith("__") or _ANON_LOCAL_NET_RE.match(s) or _HIER_LOCAL_NET_RE.match(s):
                continue
            if _is_gnd_rail_name(s):
                has_gnd = True
                vs.add(0.0)
                continue
            v = _infer_signed_rail_voltage_from_name(s)
            if v is not None:
                vs.add(v)
                if v != 0.0:
                    has_nonzero_rail = True
            elif is_positive_power_rail(s):
                has_nonzero_rail = True
        return has_gnd, vs, has_nonzero_rail

    def _roots_conflict_on_rails(ra: str, rb: str) -> bool:
        if ra == rb:
            return False
        la = root_labels.get(ra, set())
        lb = root_labels.get(rb, set())
        gnd_a, vs_a, nz_a = _rail_sig(la)
        gnd_b, vs_b, nz_b = _rail_sig(lb)
        if (gnd_a and nz_b) or (gnd_b and nz_a):
            return True
        if vs_a and vs_b:
            for va in vs_a:
                for vb in vs_b:
                    if abs(va - vb) > 0.15:
                        return True
        pr_a = root_pcb_rails.get(ra, set())
        pr_b = root_pcb_rails.get(rb, set())
        if pr_a and pr_b and pr_a.isdisjoint(pr_b):
            return True
        return False

    def _safe_union_sch_pcb(tok_a: str, tok_b: str) -> bool:
        net_uf.add(tok_a)
        net_uf.add(tok_b)
        ra, rb = net_uf.find(tok_a), net_uf.find(tok_b)
        if ra == rb:
            return True
        if _roots_conflict_on_rails(ra, rb):
            return False
        net_uf.union(ra, rb)
        nr = net_uf.find(ra)
        other = rb if nr == ra else ra
        root_labels[nr].update(root_labels.pop(other, set()))
        root_pcb_rails[nr].update(root_pcb_rails.pop(other, set()))
        return True

    def _is_nonpolarized_2pin_passive(des: str, comp: SchComponent) -> bool:
        if not re.match(r"^(?:R|C|L|FB)\d", des.upper()):
            return False
        desc_u = " ".join(
            str(x)
            for x in (
                comp.value,
                comp.name,
                comp.attrs.get("Manufacturer Part") or "",
                comp.attrs.get("DeviceName") or "",
                comp.attrs.get("Description") or "",
            )
            if x
        ).upper()
        if des.upper().startswith("C") and any(
            pol in desc_u for pol in ("ELECTROLYTIC", "TANTALUM", "ALUMINUM", "电解", "钽电容", "POLAR")
        ):
            return False
        return True

    for base_des, units in unit_records.items():
        pcb_pmap = pcb_pins_by_des.get(base_des, {})
        if not pcb_pmap:
            continue
        for comp, _, pin_tok_map, _ in units:
            if (
                len(units) == 1
                and len(pin_tok_map) == 2
                and len(pcb_pmap) == 2
                and _is_nonpolarized_2pin_passive(base_des, comp)
            ):
                sch_pnums = sorted(pin_tok_map.keys())
                if all(pn in pcb_pmap and pcb_pmap[pn] for pn in sch_pnums):
                    p0, p1 = sch_pnums[0], sch_pnums[1]
                    direct_pairs = [(p0, pin_tok_map[p0], f"PCB:{pcb_pmap[p0]}"), (p1, pin_tok_map[p1], f"PCB:{pcb_pmap[p1]}")]
                    swap_pairs = [(p0, pin_tok_map[p0], f"PCB:{pcb_pmap[p1]}"), (p1, pin_tok_map[p1], f"PCB:{pcb_pmap[p0]}")]

                    def _score_pairs(pairs: list[tuple[str, str, str]]) -> tuple[int, int]:
                        conflicts = 0
                        exact_matches = 0
                        for _, st, pt in pairs:
                            rs, rp = net_uf.find(st), net_uf.find(pt)
                            if _roots_conflict_on_rails(rs, rp):
                                conflicts += 1
                            p_raw = pt[len("PCB:"):].strip().upper()
                            if p_raw and not _ANON_LOCAL_NET_RE.match(p_raw):
                                s_lbls_u = {x.strip().upper() for x in root_labels.get(rs, set())}
                                if p_raw in s_lbls_u:
                                    exact_matches += 1
                        return (conflicts, -exact_matches)

                    chosen = direct_pairs
                    if _score_pairs(swap_pairs) < _score_pairs(direct_pairs) and _score_pairs(swap_pairs)[0] == 0:
                        chosen = swap_pairs
                    for _, sch_tok, pcb_tok in chosen:
                        _safe_union_sch_pcb(sch_tok, pcb_tok)
                    continue

            for pnum, sch_tok in pin_tok_map.items():
                pcb_net = pcb_pmap.get(pnum, "")
                if pcb_net:
                    _safe_union_sch_pcb(sch_tok, f"PCB:{pcb_net}")

    # Align identical non-anonymous global net names between SCH (`GLOBAL:<X>`) and PCB (`PCB:<X>`)
    # (prevents split `GND` / `GND#2` when a schematic lacks embedded symbol definitions).
    all_uf_tokens = set(net_uf.parent.keys())
    for tok in sorted(all_uf_tokens):
        if tok.startswith("GLOBAL:"):
            gname = tok[len("GLOBAL:"):]
            if gname and not _ANON_LOCAL_NET_RE.match(gname) and not _HIER_LOCAL_NET_RE.match(gname):
                pcb_cand = f"PCB:{gname}"
                if pcb_cand in all_uf_tokens:
                    _safe_union_sch_pcb(tok, pcb_cand)

    # Choose canonical human-readable net name for each unified net root
    root_candidates: dict[str, set[str]] = defaultdict(set)
    for tok in list(net_uf.parent.keys()):
        root = net_uf.find(tok)
        if tok.startswith("GLOBAL:"):
            root_candidates[root].add(tok[len("GLOBAL:"):])
        elif tok.startswith("PCB:"):
            root_candidates[root].add(tok[len("PCB:"):])
        elif tok in net_label_candidates:
            root_candidates[root].update(net_label_candidates[tok])
        else:
            root_candidates[root].add(tok)

    def _net_name_rank(cand: str) -> tuple[int, int, str]:
        if cand.startswith("__LOCAL_") or cand.startswith("__SCHPAGE_"):
            return (3, len(cand), cand)
        if _ANON_LOCAL_NET_RE.match(cand) or _HIER_LOCAL_NET_RE.match(cand):
            return (2, len(cand), cand)
        if _is_gnd_rail_name(cand) or _infer_signed_rail_voltage_from_name(cand) is not None:
            return (0, len(cand), cand)
        return (1, len(cand), cand)

    root_to_canon_net: dict[str, str] = {}
    used_canon_names: set[str] = set()
    for root, cands in sorted(root_candidates.items(), key=lambda kv: kv[0]):
        best = sorted(cands, key=_net_name_rank)[0]
        final_name = best
        suffix_i = 2
        while final_name in used_canon_names:
            final_name = f"{best}#{suffix_i}"
            suffix_i += 1
        used_canon_names.add(final_name)
        root_to_canon_net[root] = final_name

    def _canon_net(tok: str) -> str:
        if not tok:
            return ""
        return root_to_canon_net.get(net_uf.find(tok), tok)

    # Merge multi-unit schematic symbols + PCB component metadata into unified `SemanticDevice`s
    devices: dict[str, SemanticDevice] = {}
    all_designators = sorted(set(unit_records.keys()) | set(pcb_comp_by_des.keys()))
    for des in all_designators:
        units = unit_records.get(des, [])
        pcomp = pcb_comp_by_des.get(des)
        merged_attrs: dict[str, Any] = {}
        if pcomp is not None:
            merged_attrs.update(pcomp.attrs)

        comp_ids: list[str] = []
        pages_set: list[str] = []
        pin_nets: dict[str, str] = {}
        pin_names: dict[str, str] = {}
        pin_types: dict[str, str] = {}
        pin_units: dict[str, str] = {}
        val_str = ""
        name_str = ""
        sch_xy: tuple[float, float] | None = None

        for sc, page_lbl, ptok_map, sym_pins in units:
            comp_ids.append(sc.id)
            if page_lbl and page_lbl not in pages_set:
                pages_set.append(page_lbl)
            if sch_xy is None:
                sch_xy = (round(sc.x * 10.0, 1), round(sc.y * 10.0, 1))
            dmeta = merged_dev_meta.get(sc.device_uuid, {})
            if dmeta.get("tags") and "DeviceTags" not in merged_attrs:
                merged_attrs["DeviceTags"] = list(dmeta["tags"])
            if dmeta.get("title") and "DeviceTitle" not in merged_attrs:
                merged_attrs["DeviceTitle"] = str(dmeta["title"])
            for ak, av in sc.attrs.items():
                if av is not None and str(av).strip() != "" and not str(av).startswith("={"):
                    if ak not in merged_attrs or str(merged_attrs[ak]).strip() in ("", "None"):
                        merged_attrs[ak] = av
            if sc.value and not sc.value.startswith("={") and not val_str:
                val_str = sc.value
            if sc.name and not sc.name.startswith("={") and not name_str:
                name_str = sc.name

            for pin in sym_pins.values():
                pnum = (pin.pin_number or pin.pin_id).strip()
                pin_names.setdefault(pnum, (pin.pin_name or pnum).strip())
                pin_types.setdefault(pnum, (pin.pin_type or "Undefined").strip())
                if sc.part_id:
                    pin_units.setdefault(pnum, sc.part_id)
                tok = ptok_map.get(pnum, "")
                if tok:
                    pin_nets[pnum] = _canon_net(tok)

        # Merge / backfill from PCB `component_pin_nets` and `component_pin_meta`
        if pcomp is not None:
            if pcomp.id not in comp_ids:
                comp_ids.append(pcomp.id)
            for pnum, pmeta in pcb_meta_by_des.get(des, {}).items():
                if pmeta.get("name") and (pnum not in pin_names or pin_names[pnum] == pnum):
                    pin_names[pnum] = pmeta["name"]
                if pmeta.get("type") and (pnum not in pin_types or pin_types[pnum] == "Undefined"):
                    pin_types[pnum] = pmeta["type"]
            for pnum, pnet in pcb_pins_by_des.get(des, {}).items():
                if pnet and not pin_nets.get(pnum):
                    pin_nets[pnum] = _canon_net(f"PCB:{pnet}")

        if _is_attrs_dnp(merged_attrs, des):
            continue

        if not val_str:
            raw_v = merged_attrs.get("Value")
            if raw_v is not None and not str(raw_v).strip().startswith("={"):
                val_str = str(raw_v).strip()
        part_name = _resolve_best_part_name(merged_attrs, val_str, name_str or des)
        role = _classify_semantic_device_role(des, part_name, val_str, merged_attrs, pin_nets, pin_names)
        loc_mil = (round(pcomp.x, 1), round(pcomp.y, 1)) if pcomp is not None else sch_xy

        devices[des] = SemanticDevice(
            designator=des,
            part_name=part_name,
            value=val_str,
            role=role,
            unit_count=max(len(units), 1),
            comp_ids=comp_ids,
            attrs=merged_attrs,
            pin_nets=pin_nets,
            pin_names=pin_names,
            pin_types=pin_types,
            pin_units=pin_units,
            pages=pages_set,
            location_mil=loc_mil,
        )

    # Assemble CrossPageNet map and cross-page bridge inventory
    canon_net_pages: dict[str, set[str]] = defaultdict(set)
    for tok, pset in net_token_pages.items():
        cn = _canon_net(tok)
        if cn:
            canon_net_pages[cn].update(pset)

    nets: dict[str, CrossPageNet] = {}
    for des, dev in devices.items():
        for pnum, nname in dev.pin_nets.items():
            if not nname:
                continue
            cnet = nets.get(nname)
            if cnet is None:
                cnet = CrossPageNet(name=nname)
                nets[nname] = cnet
            cnet.pins.append((des, pnum, dev.pin_names.get(pnum, pnum)))
            for pg in dev.pages:
                canon_net_pages[nname].add(pg)

    cross_page_bridged: list[str] = []
    for nname, cnet in nets.items():
        pgs = sorted(canon_net_pages.get(nname, set()))
        cnet.pages = pgs
        cnet.is_cross_page = len(pgs) >= 2
        if cnet.is_cross_page:
            cross_page_bridged.append(nname)
    cross_page_bridged.sort()

    # Resolve signed rail voltages & power-gating domains ("ALWAYS_ON" vs "SWITCHED")
    rail_voltages: dict[str, float] = {}
    for nname in nets:
        v_inferred = _infer_signed_rail_voltage_from_name(nname)
        if v_inferred is not None:
            rail_voltages[nname] = v_inferred

    # Build passive bridge maps (inductors, ferrite beads, fuses, discrete resistors)
    inductor_bridges: dict[str, list[tuple[str, str]]] = defaultdict(list)
    bead_or_fuse_bridges: list[tuple[str, str, str]] = []
    resistor_pairs = _extract_resistor_pairs(devices)
    discrete_r_by_net: dict[str, list[tuple[str, float, str]]] = defaultdict(list)

    for rdes, na, nb, rohm, is_disc in resistor_pairs:
        if is_disc and rohm is not None:
            discrete_r_by_net[na].append((rdes, rohm, nb))
            discrete_r_by_net[nb].append((rdes, rohm, na))
            if rohm == 0.0:
                bead_or_fuse_bridges.append((rdes, na, nb))

    for des, dev in devices.items():
        p_nets = list({n for n in dev.pin_nets.values() if n})
        if len(p_nets) == 2:
            n0, n1 = p_nets[0], p_nets[1]
            if dev.role == "inductor":
                inductor_bridges[n0].append((des, n1))
                inductor_bridges[n1].append((des, n0))
            elif dev.role == "ferrite_bead" or des.startswith(("F", "FB")) or "BSMD" in dev.part_name.upper():
                bead_or_fuse_bridges.append((des, n0, n1))

    # Infer regulator / reference output voltages from fixed part numbers & FB/ADJ dividers
    for des, dev in devices.items():
        if dev.role in ("ldo", "dcdc", "voltage_ref"):
            v_fixed = _infer_fixed_regulator_vout(dev)
            rinfo = _find_regulator_pins(dev, rail_voltages, inductor_bridges)
            out_candidates = list(rinfo["vout_nets"])
            if dev.role == "voltage_ref" and not out_candidates:
                for pnum, net in dev.pin_nets.items():
                    up = (dev.pin_names.get(pnum) or "").upper()
                    if net and not _is_gnd_rail_name(net) and any(k in up for k in ("OUT", "VOUT", "CATHODE", "K", "VREF")):
                        out_candidates.append(net)
            if v_fixed is not None:
                for onet in out_candidates:
                    if onet not in rail_voltages:
                        rail_voltages[onet] = v_fixed
            # FB / ADJ divider computation when output voltage not yet resolved by name
            for _, _, fb_net in rinfo["fb_pins"]:
                r_legs = discrete_r_by_net.get(fb_net, [])
                bot_legs = [(rd, rv) for rd, rv, on in r_legs if rail_voltages.get(on) == 0.0 and rv > 0]
                top_legs = [(rd, rv, on) for rd, rv, on in r_legs if rail_voltages.get(on) != 0.0 and rv > 0 and on != fb_net]
                if len(bot_legs) == 1 and len(top_legs) == 1:
                    r_bot = bot_legs[0][1]
                    r_top, out_rail = top_legs[0][1], top_legs[0][2]
                    v_fb = _regulator_vfb_reference(f"{dev.part_name} {dev.value}")
                    v_calc = round(v_fb * (1.0 + r_top / r_bot), 3)
                    if out_rail not in rail_voltages and 0.5 <= v_calc <= 48.0:
                        rail_voltages[out_rail] = v_calc
            # TL431 shunt reference voltage calculation
            if "431" in dev.part_name.upper():
                ref_net = ""
                cath_net = ""
                for pnum, net in dev.pin_nets.items():
                    up = (dev.pin_names.get(pnum) or "").upper()
                    if up in ("REF", "R", "ADJ"):
                        ref_net = net
                    elif up in ("K", "C", "CATHODE", "VKA"):
                        cath_net = net
                if cath_net and cath_net not in rail_voltages:
                    if ref_net == cath_net:
                        rail_voltages[cath_net] = 2.495
                    elif ref_net:
                        r_legs = discrete_r_by_net.get(ref_net, [])
                        bot = [rv for _, rv, on in r_legs if rail_voltages.get(on) == 0.0 and rv > 0]
                        top = [rv for _, rv, on in r_legs if on == cath_net and rv > 0]
                        if len(bot) == 1 and len(top) == 1:
                            rail_voltages[cath_net] = round(2.495 * (1.0 + top[0] / bot[0]), 3)

    # Propagate rail voltages through ferrite beads, fuses, LC filters, load switches, high-side P-MOS, and RC supply filter resistors (<= 100 Ω)
    sw_nodes = {
        net
        for dev in devices.values()
        if dev.role in ("dcdc", "pmic")
        for pnum, net in dev.pin_nets.items()
        if net and (dev.pin_names.get(pnum) or "").strip().upper() in ("SW", "SW1", "SW2", "LX", "LX1", "LX2", "PH")
    }

    def _net_feeds_power_pin(net_name: str) -> bool:
        cnet = nets.get(net_name)
        if cnet is None:
            return False
        for d_des, pnum, pname in cnet.pins:
            dv = devices.get(d_des)
            if dv is None or dv.role in ("resistor", "capacitor", "inductor", "ferrite_bead"):
                continue
            up = pname.strip().upper()
            ptype = (dv.pin_types.get(pnum) or "").upper()
            if ptype == "POWER" or any(
                up.startswith(k) for k in ("VDD", "VCC", "AVDD", "DVDD", "PVDD", "VIO", "IOVDD", "IOVCC", "+VS", "-VS", "V+", "V-", "+V", "-V", "VEE")
            ):
                return True
        return False

    rail_domains: dict[str, str] = {}
    for nname, v in rail_voltages.items():
        rail_domains[nname] = "GND" if v == 0.0 else "ALWAYS_ON"

    def _is_net_controlled_by_gpio(ctrl_net: str, vin_set: set[str], active_low: bool = False) -> bool:
        if not ctrl_net:
            return False
        if not active_low and ctrl_net in vin_set:
            return False
        if active_low and rail_voltages.get(ctrl_net) == 0.0:
            return False
        if rail_domains.get(ctrl_net) == "SWITCHED":
            return True
        cnet = nets.get(ctrl_net)
        if cnet is None:
            return False
        has_active_driver = False
        for d_des, pnum, pname in cnet.pins:
            dv = devices.get(d_des)
            if dv is None:
                continue
            if dv.role in ("ic", "pmic"):
                up = pname.strip().upper()
                if up not in ("EN", "ON", "CE", "SHDN", "SHDN#", "~EN", "VIN", "IN"):
                    has_active_driver = True
                    break
            elif dv.role == "transistor":
                up = pname.strip().upper()
                if up in ("D", "DRAIN", "C", "COLLECTOR", "3"):
                    has_active_driver = True
                    break
        if has_active_driver:
            return True
        # Check if ctrl_net is ONLY pulled via resistor to VIN (or GND for active_low) -> NOT switched!
        r_legs = discrete_r_by_net.get(ctrl_net, [])
        if r_legs:
            if not active_low and all(on in vin_set or rail_voltages.get(on) == 0.0 for _, _, on in r_legs):
                if any(on in vin_set for _, _, on in r_legs):
                    return False
        return False

    # Iterative propagation of voltages and power-gating domains
    for _ in range(4):
        # 1) Beads / 0R / fuses
        for _, na, nb in bead_or_fuse_bridges:
            if na in rail_voltages and rail_voltages[na] != 0.0 and nb not in rail_voltages:
                rail_voltages[nb] = rail_voltages[na]
                rail_domains[nb] = rail_domains.get(na, "ALWAYS_ON")
            elif nb in rail_voltages and rail_voltages[nb] != 0.0 and na not in rail_voltages:
                rail_voltages[na] = rail_voltages[nb]
                rail_domains[na] = rail_domains.get(nb, "ALWAYS_ON")
            elif na in rail_domains and nb in rail_domains:
                if rail_domains[na] == "SWITCHED" and nb not in ("GND",) and _ANON_LOCAL_NET_RE.match(nb):
                    rail_domains[nb] = "SWITCHED"
                elif rail_domains[nb] == "SWITCHED" and na not in ("GND",) and _ANON_LOCAL_NET_RE.match(na):
                    rail_domains[na] = "SWITCHED"

        # 2) Non-SW DC filter inductors & small RC power supply filter resistors (R <= 100 Ω feeding IC power pins!)
        for na, lb_list in inductor_bridges.items():
            if na in sw_nodes or na not in rail_voltages or rail_voltages[na] == 0.0:
                continue
            for _, nb in lb_list:
                if nb not in sw_nodes and nb not in rail_voltages and _net_feeds_power_pin(nb):
                    rail_voltages[nb] = rail_voltages[na]
                    rail_domains[nb] = rail_domains.get(na, "ALWAYS_ON")

        for rdes, na, nb, rohm, is_disc in resistor_pairs:
            if not is_disc or rohm is None or rohm > 100.0:
                continue
            if na in rail_voltages and rail_voltages[na] != 0.0 and nb not in rail_voltages and _net_feeds_power_pin(nb):
                rail_voltages[nb] = rail_voltages[na]
                rail_domains[nb] = rail_domains.get(na, "ALWAYS_ON")
            elif nb in rail_voltages and rail_voltages[nb] != 0.0 and na not in rail_voltages and _net_feeds_power_pin(na):
                rail_voltages[na] = rail_voltages[nb]
                rail_domains[na] = rail_domains.get(nb, "ALWAYS_ON")

        # 3) Load switches, discrete P-MOS high-side switches, and EN-gated discrete regulators
        for des, dev in devices.items():
            if dev.role == "load_switch":
                rinfo = _find_regulator_pins(dev, rail_voltages, inductor_bridges)
                vins = [n for n in rinfo["vin_nets"] if n in rail_voltages and rail_voltages[n] > 0]
                vouts = rinfo["vout_nets"]
                if not vins or not vouts:
                    # Fallback by pin names or voltage for 5-pin load switch (e.g. SY6280 5:IN, 1:OUT, 4:EN)
                    p5, p1, p4 = dev.pin_nets.get("5", ""), dev.pin_nets.get("1", ""), dev.pin_nets.get("4", "")
                    if p5 in rail_voltages and rail_voltages[p5] > 0 and p1:
                        vins = [p5]
                        vouts = [p1]
                        if p4 and not rinfo["en_pins"]:
                            rinfo["en_pins"].append(("4", "EN", p4))
                if vins and vouts:
                    vin_v = rail_voltages[vins[0]]
                    vin_dom = rail_domains.get(vins[0], "ALWAYS_ON")
                    is_sw = vin_dom == "SWITCHED"
                    for _, epname, enet in rinfo["en_pins"]:
                        act_low = epname.strip().upper().startswith(("~", "/", "N")) or epname.strip().upper().endswith("#")
                        if _is_net_controlled_by_gpio(enet, set(vins), active_low=act_low):
                            is_sw = True
                    for onet in vouts:
                        rail_voltages.setdefault(onet, vin_v)
                        rail_domains[onet] = "SWITCHED" if is_sw else vin_dom

            elif dev.role == "transistor" and len(dev.pin_nets) == 3:
                is_pmos = bool(_PMOS_MPN_RE.search(f"{dev.part_name} {dev.value}"))
                g_net, s_net, d_net = "", "", ""
                for pnum, net in dev.pin_nets.items():
                    up = (dev.pin_names.get(pnum) or "").strip().upper()
                    if up in ("G", "GATE"):
                        g_net = net
                    elif up in ("S", "SOURCE"):
                        s_net = net
                    elif up in ("D", "DRAIN"):
                        d_net = net
                if not (g_net and s_net and d_net) and is_pmos:
                    g_net, s_net, d_net = dev.pin_nets.get("1", ""), dev.pin_nets.get("2", ""), dev.pin_nets.get("3", "")
                if (is_pmos or (s_net in rail_voltages and rail_voltages[s_net] > 1.0)) and g_net and s_net and d_net:
                    sv = rail_voltages.get(s_net)
                    if sv is not None and sv > 1.0 and not _is_gnd_rail_name(d_net) and _net_feeds_power_pin(d_net):
                        rail_voltages.setdefault(d_net, sv)
                        if _is_net_controlled_by_gpio(g_net, {s_net}, active_low=True):
                            rail_domains[d_net] = "SWITCHED"

            elif dev.role in ("ldo", "dcdc"):
                rinfo = _find_regulator_pins(dev, rail_voltages, inductor_bridges)
                vins = [n for n in rinfo["vin_nets"] if n in rail_voltages and rail_voltages[n] != 0.0]
                vouts = rinfo["vout_nets"]
                vin_dom = "SWITCHED" if (vins and all(rail_domains.get(v) == "SWITCHED" for v in vins)) else "ALWAYS_ON"
                is_sw = vin_dom == "SWITCHED"
                for _, epname, enet in rinfo["en_pins"]:
                    act_low = epname.strip().upper().startswith(("~", "/")) or epname.strip().upper().endswith("#")
                    if _is_net_controlled_by_gpio(enet, set(vins), active_low=act_low):
                        is_sw = True
                for onet in vouts:
                    u_on = onet.upper()
                    if any(ao_tok in u_on for ao_tok in ("_AO", "_STBY", "_RTC", "_PMU", "_ALWAYS", "_MAIN", "VRTC", "VBACKUP")):
                        rail_domains[onet] = "ALWAYS_ON"
                    elif is_sw:
                        rail_domains[onet] = "SWITCHED"
                    elif onet in rail_voltages:
                        rail_domains.setdefault(onet, "ALWAYS_ON")

    # Populate CrossPageNet electrical properties
    for nname, cnet in nets.items():
        v = rail_voltages.get(nname)
        cnet.nominal_voltage_v = v
        if v is not None:
            if v == 0.0:
                cnet.is_ground = True
                cnet.power_domain = "GND"
            elif v < 0.0:
                cnet.is_negative_rail = True
                cnet.is_power_rail = True
                cnet.power_domain = rail_domains.get(nname, "ALWAYS_ON")
            else:
                cnet.is_power_rail = True
                cnet.power_domain = rail_domains.get(nname, "ALWAYS_ON")

    # Resolve each SemanticDevice's positive/negative supply rails, I/O voltages, and power-gating domain
    for des, dev in devices.items():
        if dev.role in ("resistor", "resistor_array", "capacitor", "inductor", "ferrite_bead", "crystal", "testpoint_or_jumper", "switch"):
            dev.power_domain = "PASSIVE"
            continue

        pos_rails: list[str] = []
        neg_or_gnd_rails: list[str] = []
        explicit_io_vs: list[float] = []
        general_pos_vs: list[tuple[str, str, float]] = []  # (pin_name_upper, rail_name, v)
        neg_vs: list[float] = []

        for pnum, nname in dev.pin_nets.items():
            if not nname:
                continue
            pname_u = (dev.pin_names.get(pnum) or "").strip().upper()
            ptype_u = (dev.pin_types.get(pnum) or "").strip().upper()
            v = rail_voltages.get(nname)
            if v is None:
                continue

            # Ignore signal/sense/enable/analog-input pins that happen to touch a power/negative rail (e.g. +IN=-5V, I2C ADDR=VDD, EN=VIN!)
            is_non_supply_pin = (
                any(
                    pname_u == k or pname_u.startswith(k)
                    for k in (
                        "ADDR", "AD0", "ADD0", "SA0", "SDO", "A0", "A1", "A2", "CS", "CS#", "CSB",
                        "EN", "CE", "ON", "SHDN", "RESET", "RST", "NRST", "BOOT", "WP", "HOLD",
                        "VBUS_DET", "VBUS_SENSE", "OTG_VBUS", "P407", "VREF", "REF+", "AREF", "VREFP",
                        "IN+", "IN-", "+IN", "-IN", "AIN", "SW", "LX", "OUT", "VOUT", "FB", "PG",
                    )
                )
                and ptype_u != "POWER"
            )
            if is_non_supply_pin:
                continue

            if v <= 0.0:
                is_neg_supply_pin = (
                    ptype_u == "POWER"
                    or any(
                        pname_u == k or pname_u.startswith(k)
                        for k in (
                            "GND", "AGND", "DGND", "PGND", "SGND", "VSS", "VSSA", "VSSD", "AVSS", "DVSS",
                            "VEE", "VNEG", "V-", "-V", "-VS", "VS-", "VN", "EP", "EPAD",
                        )
                    )
                    or (pname_u in ("", pnum.upper()) and (v == 0.0 or nets[nname].is_power_rail))
                )
                if not is_neg_supply_pin:
                    continue
                if nname not in neg_or_gnd_rails:
                    neg_or_gnd_rails.append(nname)
                neg_vs.append(v)
                continue

            is_supply_pin = (
                ptype_u == "POWER"
                or any(
                    pname_u == k or pname_u.startswith(k)
                    for k in (
                        "VDD", "VCC", "VIO", "IOVDD", "IOVCC", "OVDD", "DVDD", "AVDD", "PVDD",
                        "3V3", "3.3V", "5V", "+5V", "V+", "+VS", "+V", "VP", "VBAT", "VSYS", "VIN", "IN", "POWER",
                    )
                )
                or (pname_u in ("", pnum.upper()) and nets[nname].is_power_rail)
            )
            if not is_supply_pin:
                continue

            if nname not in pos_rails:
                pos_rails.append(nname)
            general_pos_vs.append((pname_u, nname, v))
            if any(
                k in pname_u
                for k in ("VIO", "VDDIO", "VCCIO", "IOVDD", "IOVCC", "OVDD", "VDDPST", "VDD_SPI", "DVDD", "VDDQ", "VDD2")
            ) or any(k in nname.upper() for k in ("VCCIO", "VDDIO", "_VIO", "VCC_DDR", "VDD_DDR", "VDDQ", "VDD2")):
                if 0.6 <= v <= 5.6 and v not in explicit_io_vs:
                    explicit_io_vs.append(v)

        dev.positive_rails = pos_rails
        dev.ground_or_neg_rails = neg_or_gnd_rails
        if general_pos_vs:
            dev.supply_max_v = max(v for _, _, v in general_pos_vs)
        if neg_vs:
            dev.supply_min_v = min(neg_vs)

        # Resolve I/O domain voltage set
        full_title = f"{dev.designator} {dev.part_name} {dev.value}"
        if _DEVBOARD_3V3_MODULE_RE.search(full_title) or dev.designator.startswith("EVK"):
            dev.io_voltages = [3.3]
        elif _DUAL_DOMAIN_TRANSCEIVER_RE.search(full_title):
            logic_vs = sorted({round(v, 2) for _, _, v in general_pos_vs if 1.65 <= v <= 5.6} | {3.3, 5.0})
            dev.io_voltages = logic_vs
        elif "CP2102" in full_title.upper() or "FT232R" in full_title.upper():
            dev.io_voltages = [3.3]
        elif explicit_io_vs:
            dev.io_voltages = sorted(explicit_io_vs)
        else:
            # Filter out sub-1.15V non-DDR core/VCAP rails and >=6.0V motor/analog HV stages when logic rails exist
            non_core = [
                v for pn_u, rn, v in general_pos_vs
                if not (
                    v <= 1.15
                    and "DDR" not in f"{pn_u} {rn.upper()}"
                    and "VDDQ" not in f"{pn_u} {rn.upper()}"
                    and any(
                        ck in f"{pn_u} {rn.upper()}"
                        for ck in ("CORE", "CPU", "GPU", "NPU", "LOGIC", "ARM", "VCAP", "VCL", "0V9", "0V8", "0V6", "VTT")
                    )
                )
            ]
            logic_range = sorted({round(v, 2) for v in non_core if 1.05 <= v <= 5.6})
            if logic_range:
                dev.io_voltages = logic_range
            elif non_core:
                dev.io_voltages = sorted({round(v, 2) for v in non_core})

        # Resolve device power-gating domain ("ALWAYS_ON" | "SWITCHED" | "MIXED")
        io_rail_doms: set[str] = set()
        for pn_u, rn, v in general_pos_vs:
            if explicit_io_vs and v not in explicit_io_vs:
                continue
            io_rail_doms.add(rail_domains.get(rn, "ALWAYS_ON"))
        if not io_rail_doms and pos_rails:
            io_rail_doms = {rail_domains.get(rn, "ALWAYS_ON") for rn in pos_rails}

        if io_rail_doms == {"SWITCHED"}:
            dev.power_domain = "SWITCHED"
        elif "SWITCHED" in io_rail_doms and "ALWAYS_ON" in io_rail_doms:
            dev.power_domain = "MIXED"
        else:
            dev.power_domain = "ALWAYS_ON"

    page_total = len(page_keys_seen) if page_keys_seen else (1 if has_pcb else 0)
    return CrossPageSemanticGraph(
        project_name=proj_name,
        source_mode=source_mode,
        sch_file_count=len(loaded_sch_docs),
        page_count=page_total,
        devices=devices,
        nets=nets,
        rail_voltages=rail_voltages,
        rail_domains=rail_domains,
        cross_page_nets_bridged=cross_page_bridged,
    )
