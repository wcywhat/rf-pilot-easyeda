"""Hardware-Capability Peripheral-Instance Pinmux Solver & Incremental Min-System Spec Synthesizer (<= 1,500 lines)."""
from __future__ import annotations

import math, re
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any
from shapely.geometry import LineString, Point, box as shapely_box
from shapely.ops import unary_union

from ..eprj3.geometry import is_ground_net_name, parse_complex_polygon
from ..eprj3.parser import PcbDocument, pad_belongs_to_comp_id
from .datasheet_ingest import McuDatasheetProfile
from .island_partition import BoardIslandPartition, BoundaryPort, _comp_blob_upper, _comp_display_name, _is_regulator_component
from .mcu_contract import (
    VERIFIED_JLCPCB_PARTS,
    McuHardwareContract,
    PinCapabilitySpec,
    extract_mcu_hardware_contract,
)


# ---------------------------------------------------------------------------
# 1. Dataclasses
# ---------------------------------------------------------------------------
@dataclass
class PinAssignment:
    net_name: str
    target_pin_number: str
    target_pin_name: str
    required_capability: str
    matched_capability: str
    bus_group: str
    island_id: str
    target_side: str
    cost: float
    five_volt_warning: str = ""
    peripheral_instance: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class PinmuxSolveResult:
    assignments: list[PinAssignment] = field(default_factory=list)
    pin_to_net: dict[str, str] = field(default_factory=dict)
    net_to_pin: dict[str, str] = field(default_factory=dict)
    unmatched_ports: list[dict[str, Any]] = field(default_factory=list)
    resource_conflicts: list[str] = field(default_factory=list)
    five_volt_warnings: list[str] = field(default_factory=list)
    bus_coherence_summary: dict[str, Any] = field(default_factory=dict)
    total_cost: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "assignments": [a.to_dict() for a in self.assignments],
            "pin_to_net": dict(self.pin_to_net),
            "net_to_pin": dict(self.net_to_pin),
            "unmatched_ports": list(self.unmatched_ports),
            "resource_conflicts": list(self.resource_conflicts),
            "five_volt_warnings": list(self.five_volt_warnings),
            "bus_coherence_summary": dict(self.bus_coherence_summary),
            "total_cost": round(self.total_cost, 3),
        }


# ---------------------------------------------------------------------------
# 2. Peripheral-Instance Parsing & Capability Enrichment
# ---------------------------------------------------------------------------
_CORE_FAMILY_ROLES: dict[str, frozenset[str]] = {
    "SPI": frozenset({"SPI_SCK", "SPI_MOSI", "SPI_MISO"}),
    "I2C": frozenset({"I2C_SCL", "I2C_SDA"}),
    "I2S": frozenset({"I2S_BCLK", "I2S_WS", "I2S_SD"}),
    "UART": frozenset({"UART_TX", "UART_RX"}),
}

_ROLE_TO_FAMILY: dict[str, str] = {
    role: fam for fam, roles in _CORE_FAMILY_ROLES.items() for role in roles
}

_INST_TOKEN_PATTERNS: tuple[tuple[re.Pattern[str], str, str], ...] = (
    (re.compile(r"^(SPI\d+)_(?:SCK|CLK)$"), "SPI", "SPI_SCK"),
    (re.compile(r"^(SPI\d+)_MOSI$"), "SPI", "SPI_MOSI"),
    (re.compile(r"^(SPI\d+)_MISO$"), "SPI", "SPI_MISO"),
    (re.compile(r"^(SPI\d+)_(?:NSS|CS)$"), "SPI", "SPI_CS"),
    (re.compile(r"^(I2C\d+)_SCL$"), "I2C", "I2C_SCL"),
    (re.compile(r"^(I2C\d+)_SDA$"), "I2C", "I2C_SDA"),
    (re.compile(r"^(I2S\d+)_(?:CK|BCLK|SCK)$"), "I2S", "I2S_BCLK"),
    (re.compile(r"^(I2S\d+)_WS$"), "I2S", "I2S_WS"),
    (re.compile(r"^(I2S\d+)_SD$"), "I2S", "I2S_SD"),
    (re.compile(r"^(?:US?ART)(\d+)_TX$"), "UART", "UART_TX"),
    (re.compile(r"^(?:US?ART)(\d+)_RX$"), "UART", "UART_RX"),
)

# Standard Cortex-M / STM32 port-bank fallback map (used when PDF lacks Table 9 instance tags)
_PORT_BANK_INST_ROLES: dict[str, tuple[tuple[str, str], ...]] = {
    "PA4": (("SPI1", "SPI_CS"), ("SPI3", "SPI_CS"), ("I2S3", "I2S_WS")),
    "PA5": (("SPI1", "SPI_SCK"),),
    "PA6": (("SPI1", "SPI_MISO"),),
    "PA7": (("SPI1", "SPI_MOSI"),),
    "PA8": (("I2C3", "I2C_SCL"),),
    "PA9": (("UART1", "UART_TX"),),
    "PA10": (("UART1", "UART_RX"),),
    "PA2": (("UART2", "UART_TX"),),
    "PA3": (("UART2", "UART_RX"),),
    "PB3": (("SPI1", "SPI_SCK"), ("SPI3", "SPI_SCK"), ("I2S3", "I2S_BCLK")),
    "PB4": (("SPI1", "SPI_MISO"), ("SPI3", "SPI_MISO")),
    "PB5": (("SPI1", "SPI_MOSI"), ("SPI3", "SPI_MOSI"), ("I2S3", "I2S_SD")),
    "PB6": (("I2C1", "I2C_SCL"), ("UART1", "UART_TX")),
    "PB7": (("I2C1", "I2C_SDA"), ("UART1", "UART_RX")),
    "PB8": (("I2C1", "I2C_SCL"),),
    "PB9": (("I2C1", "I2C_SDA"), ("SPI2", "SPI_CS"), ("I2S2", "I2S_WS")),
    "PB10": (("I2C2", "I2C_SCL"), ("SPI2", "SPI_SCK"), ("I2S2", "I2S_BCLK"), ("UART3", "UART_TX")),
    "PB11": (("I2C2", "I2C_SDA"), ("UART3", "UART_RX")),
    "PB12": (("SPI2", "SPI_CS"), ("I2S2", "I2S_WS")),
    "PB13": (("SPI2", "SPI_SCK"), ("I2S2", "I2S_BCLK")),
    "PB14": (("SPI2", "SPI_MISO"),),
    "PB15": (("SPI2", "SPI_MOSI"), ("I2S2", "I2S_SD")),
    "PC2": (("SPI2", "SPI_MISO"),),
    "PC3": (("SPI2", "SPI_MOSI"), ("I2S2", "I2S_SD")),
    "PC6": (("UART6", "UART_TX"),),
    "PC7": (("UART6", "UART_RX"),),
    "PC9": (("I2C3", "I2C_SDA"),),
    "PC10": (("SPI3", "SPI_SCK"), ("I2S3", "I2S_BCLK"), ("UART3", "UART_TX"), ("UART4", "UART_TX")),
    "PC11": (("SPI3", "SPI_MISO"), ("UART3", "UART_RX"), ("UART4", "UART_RX")),
    "PC12": (("SPI3", "SPI_MOSI"), ("I2S3", "I2S_SD"), ("UART5", "UART_TX")),
    "PD5": (("UART2", "UART_TX"),),
    "PD6": (("UART2", "UART_RX"),),
}


def _parse_instance_role_tokens(tokens: set[str]) -> dict[str, set[str]]:
    """Extract `{instance_name: {role, ...}}` from datasheet instance tokens like `SPI2_SCK`, `I2C3_SDA`."""
    inst_roles: dict[str, set[str]] = defaultdict(set)
    for tok in tokens:
        t = tok.strip().upper()
        for pat, fam, role in _INST_TOKEN_PATTERNS:
            m = pat.match(t)
            if m:
                inst = f"UART{m.group(1)}" if fam == "UART" else m.group(1).upper()
                inst_roles[inst].add(role)
                break
    return dict(inst_roles)


def _profile_has_pdf_instance_tags(target_profile: McuDatasheetProfile) -> set[str]:
    """Return peripheral families (`SPI`, `I2C`, `I2S`, `UART`) for which the PDF already extracted instance tags."""
    fams: set[str] = set()
    for ps in target_profile.pins.values():
        for fn in ps.functions:
            fu = fn.strip().upper()
            for pat, fam, _ in _INST_TOKEN_PATTERNS:
                if pat.match(fu):
                    fams.add(fam)
                    break
    return fams


def _enrich_pin_capabilities_detailed(
    spec: PinCapabilitySpec,
    target_profile: McuDatasheetProfile,
    contract: McuHardwareContract,
    *,
    pdf_inst_families: set[str] | None = None,
) -> tuple[set[str], set[str], dict[str, set[str]], bool]:
    """Return `(exact_caps, peripheral_instances, inst_roles, is_flex_matrix)` for `spec`."""
    caps: set[str] = {c.upper() for c in spec.capabilities}
    ps = target_profile.pins.get(spec.pin_number)
    if ps is not None:
        caps.update(f.upper() for f in ps.functions)

    inst_roles: dict[str, set[str]] = defaultdict(set)
    for inst, roles in _parse_instance_role_tokens(caps).items():
        inst_roles[inst].update(roles)
        caps.update(roles)
        if inst.startswith("SPI"):
            caps.add("SPI")
        elif inst.startswith("I2C"):
            caps.add("I2C")
        elif inst.startswith("I2S"):
            caps.add("I2S")
        elif inst.startswith("UART"):
            caps.add("UART")

    pname_u = spec.pin_name.strip().upper()
    dbg = contract.boot_reset_debug.debug_interface

    if spec.pin_number == dbg.usb_dp_pin:
        caps.add("USB_DP")
    if spec.pin_number == dbg.usb_dm_pin:
        caps.add("USB_DM")
    if spec.pin_number == dbg.uart_tx_pin:
        caps.update({"UART_TX", "UART"})
    if spec.pin_number == dbg.uart_rx_pin:
        caps.update({"UART_RX", "UART"})

    m_port = re.search(r"\b(P[A-K])(\d{1,2})\b", pname_u)
    m_gpio = re.search(r"\b(?:GPIO|IO)(\d{1,2})\b", pname_u)
    is_flex_matrix = bool(m_gpio and not m_port and spec.usable_as_general_io)

    if not m_port:
        if "I2C" in caps:
            caps.update({"I2C_SCL", "I2C_SDA"})
        if "SPI" in caps:
            caps.update({"SPI_SCK", "SPI_MOSI", "SPI_MISO", "SPI_CS"})
        if "I2S" in caps:
            caps.update({"I2S_BCLK", "I2S_WS", "I2S_SD"})
        if "UART" in caps:
            caps.update({"UART_TX", "UART_RX"})
    if "TIM" in caps or "PWM" in caps:
        caps.update({"TIM", "PWM"})

    if spec.usable_as_general_io:
        caps.update({"GPIO", "CAMERA_BUS", "SPI_CS"})

    pdf_fams = pdf_inst_families if pdf_inst_families is not None else _profile_has_pdf_instance_tags(target_profile)

    if m_port:
        bank, idx = m_port.group(1), int(m_port.group(2))
        port_tok = f"{bank}{idx}"
        if (bank == "PA" and 0 <= idx <= 7) or (bank == "PB" and idx in (0, 1)) or (bank == "PC" and 0 <= idx <= 5):
            caps.add("ADC")
        if port_tok in ("PA4", "PA5"):
            caps.add("DAC")

        # Apply standard Cortex-M / STM32 port-bank AF fallback ONLY for families not already
        # extracted with explicit instance tags from the manufacturer PDF!
        for inst, role in _PORT_BANK_INST_ROLES.get(port_tok, ()):
            fam = "UART" if inst.startswith("UART") else inst[:3]
            if fam in pdf_fams:
                continue
            inst_roles[inst].add(role)
            caps.add(role)
            caps.add(fam)

        if (
            (bank == "PA" and idx in (0, 1, 2, 3, 6, 7, 8, 9, 10))
            or (bank == "PB" and idx in (0, 1, 4, 5, 6, 7, 8, 9))
            or (bank == "PC" and idx in (6, 7, 8, 9))
        ):
            caps.update({"PWM", "TIM"})
        if port_tok == "PA12":
            caps.add("USB_DP")
        if port_tok == "PA11":
            caps.add("USB_DM")

    if is_flex_matrix and m_gpio:
        gnum = int(m_gpio.group(1))
        caps.update(
            {
                "I2C_SCL", "I2C_SDA", "I2C",
                "SPI_SCK", "SPI_MOSI", "SPI_MISO", "SPI_CS", "SPI",
                "I2S_BCLK", "I2S_WS", "I2S_SD", "I2S",
                "PWM", "TIM", "UART_TX", "UART_RX", "UART", "CAMERA_BUS", "GPIO",
            }
        )
        if gnum <= 10:
            caps.add("ADC")

    instances = set(inst_roles.keys())
    return caps, instances, {k: set(v) for k, v in inst_roles.items()}, is_flex_matrix


def _enrich_pin_capabilities(
    spec: PinCapabilitySpec,
    target_profile: McuDatasheetProfile,
    contract: McuHardwareContract,
) -> tuple[set[str], set[str]]:
    """Return `(exact_caps, peripheral_instances)` for `spec` (backwards-compatible wrapper)."""
    caps, instances, _, _ = _enrich_pin_capabilities_detailed(spec, target_profile, contract)
    return caps, instances


# ---------------------------------------------------------------------------
# 3. Pure-Python Hungarian Solver & Angular Geometry Helpers
# ---------------------------------------------------------------------------
def _solve_min_cost_bipartite(cost_matrix: list[list[float]]) -> list[int]:
    """Pure-Python O(N*M^2) Hungarian (Kuhn-Munkres) algorithm for rectangular `n_rows <= n_cols` matrices."""
    n = len(cost_matrix)
    if n == 0:
        return []
    m = len(cost_matrix[0])
    if m < n:
        raise ValueError(f"Hungarian solver requires n_cols ({m}) >= n_rows ({n})")

    inf = 1e18
    u = [0.0] * (n + 1)
    v = [0.0] * (m + 1)
    p = [0] * (m + 1)
    way = [0] * (m + 1)

    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [inf] * (m + 1)
        used = [False] * (m + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = inf
            j1 = 0
            row_i0 = cost_matrix[i0 - 1]
            for j in range(1, m + 1):
                if not used[j]:
                    cur = row_i0[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    ans = [-1] * n
    for j in range(1, m + 1):
        if p[j] != 0:
            ans[p[j] - 1] = j - 1
    return ans


def _angle_diff_deg(a: float, b: float) -> float:
    d = (a - b + 180.0) % 360.0 - 180.0
    return abs(d)


def _transformed_pin_angle_and_side(
    spec: PinCapabilitySpec,
    *,
    mcu_angle_deg: float = 0.0,
    mirror_x: bool = False,
) -> tuple[float, str]:
    rx, ry = spec.rel_x, spec.rel_y
    if mirror_x:
        # EasyEDA Pro Layer-2 (Bottom) mirrors local Y before rotating by comp.angle (matching parser.py)
        ry = -ry
    rad = math.radians(mcu_angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    tx = rx * ca - ry * sa
    ty = rx * sa + ry * ca
    ang = math.degrees(math.atan2(ty, tx))
    if abs(tx) >= abs(ty):
        side = "RIGHT" if tx >= 0 else "LEFT"
    else:
        side = "TOP" if ty >= 0 else "BOTTOM"
    return ang, side


# ---------------------------------------------------------------------------
# 4. Same-Peripheral-Instance Bus-Group Pre-Allocator
# ---------------------------------------------------------------------------
def _select_bus_group_instances(
    rem_ports: list[BoundaryPort],
    rem_pins: list[PinCapabilitySpec],
    pin_inst_roles: dict[str, dict[str, set[str]]],
    pin_ang_side: dict[str, tuple[float, str]],
    cav_cx: float,
    cav_cy: float,
    *,
    forbidden_instances: set[str] | None = None,
) -> dict[str, str]:
    """Select one coherent hardware peripheral instance per bus_group (`SPI1`/`SPI2`/`I2C2`/`I2S2` etc.)
    covering 100% of that group's required core sub-roles with optimal spatial alignment and minimal
    cross-group pin overlap (including STM32 shared SPI2/I2S2 or SPI3/I2S3 pin banks)."""
    by_grp: dict[str, list[BoundaryPort]] = defaultdict(list)
    for bp in rem_ports:
        if bp.bus_group and bp.required_capability in _ROLE_TO_FAMILY:
            by_grp[bp.bus_group].append(bp)
    if not by_grp:
        return {}

    # Build instance -> {role -> [pin_numbers]} over available `rem_pins`
    inst_role_pins: dict[str, dict[str, list[str]]] = defaultdict(lambda: defaultdict(list))
    for sp in rem_pins:
        for inst, roles in pin_inst_roles.get(sp.pin_number, {}).items():
            for r in roles:
                inst_role_pins[inst][r].append(sp.pin_number)

    def _inst_family(inst: str) -> str:
        if inst.startswith("UART"):
            return "UART"
        return inst[:3]

    # Build feasible candidate instances + best distinct pin cover & spatial score for each bus_group
    grp_cands: dict[str, list[tuple[float, str, set[str]]]] = {}
    for grp, bps in sorted(by_grp.items()):
        fam_counts: dict[str, int] = defaultdict(int)
        for b in bps:
            fam_counts[_ROLE_TO_FAMILY[b.required_capability]] += 1
        dom_fam = max(fam_counts.items(), key=lambda kv: kv[1])[0]
        core_bps = [b for b in bps if _ROLE_TO_FAMILY.get(b.required_capability) == dom_fam]
        if not core_bps:
            continue

        cands_here: list[tuple[float, str, set[str]]] = []
        for inst, rmap in sorted(inst_role_pins.items()):
            if _inst_family(inst) != dom_fam:
                continue
            # Verify every required port in `core_bps` has >=1 available pin on `inst`
            if any(not rmap.get(b.required_capability) for b in core_bps):
                continue
            # Solve tiny min-cost distinct pin cover for `core_bps` within `inst`
            cand_pnums = sorted({pn for b in core_bps for pn in rmap.get(b.required_capability, [])})
            if len(cand_pnums) < len(core_bps):
                continue
            cmat: list[list[float]] = []
            for b in core_bps:
                p_ang = math.degrees(math.atan2(b.connected_pad_xy_mil[1] - cav_cy, b.connected_pad_xy_mil[0] - cav_cx))
                allowed = set(rmap.get(b.required_capability, []))
                row = []
                for pn in cand_pnums:
                    if pn in allowed:
                        row.append((_angle_diff_deg(pin_ang_side[pn][0], p_ang) / 180.0) * 38.0)
                    else:
                        row.append(1e6)
                cmat.append(row)
            assign = _solve_min_cost_bipartite(cmat)
            tot = sum(cmat[ri][ci] for ri, ci in enumerate(assign))
            if tot >= 5e5:
                continue
            chosen_pins = {cand_pnums[ci] for ci in assign}
            # Keep DMA soft-avoidance penalty (150.0) above angular+cross-instance cost (133) but strictly below GPIO_SOFT_* (240+)!
            dma_pen = 150.0 if (forbidden_instances and inst in forbidden_instances) else 0.0
            cands_here.append((tot / max(len(core_bps), 1) + dma_pen, inst, chosen_pins))

        cands_here.sort(key=lambda t: (t[0], t[1]))
        if cands_here:
            grp_cands[grp] = cands_here

    if not grp_cands:
        return {}

    # Order most-constrained groups first (fewest candidate instances, then largest port count)
    ordered_grps = sorted(
        grp_cands.keys(),
        key=lambda g: (len(grp_cands[g]), -len(by_grp[g]), g),
    )

    best_score = float("inf")
    best_choice: dict[str, str] = {}

    def _search(idx: int, cur_map: dict[str, str], used_insts: set[str], used_pins: set[str], cur_cost: float) -> None:
        nonlocal best_score, best_choice
        if cur_cost >= best_score:
            return
        if idx == len(ordered_grps):
            best_score = cur_cost
            best_choice = dict(cur_map)
            return
        g = ordered_grps[idx]
        for ang_cost, inst, pset in grp_cands[g]:
            # Penalize reusing the exact same peripheral instance or overlapping shared pins (e.g. SPI2 vs I2S2)
            overlap_inst = 500.0 if inst in used_insts else 0.0
            overlap_pins = 250.0 * len(pset & used_pins)
            cur_map[g] = inst
            _search(
                idx + 1,
                cur_map,
                used_insts | {inst},
                used_pins | pset,
                cur_cost + ang_cost + overlap_inst + overlap_pins,
            )
            cur_map.pop(g, None)

    if len(ordered_grps) <= 8:
        _search(0, {}, set(), set(), 0.0)
    else:
        used_insts_g: set[str] = set()
        used_pins_g: set[str] = set()
        for g in ordered_grps:
            ranked = sorted(
                grp_cands[g],
                key=lambda t: (t[1] in used_insts_g, len(t[2] & used_pins_g), t[0], t[1]),
            )
            _, inst, pset = ranked[0]
            best_choice[g] = inst
            used_insts_g.add(inst)
            used_pins_g.update(pset)

    return best_choice


# ---------------------------------------------------------------------------
# 5. Optimal Capability & Peripheral-Instance Pinmux Solver
# ---------------------------------------------------------------------------
def match_island_ports_to_mcu_contract(
    partition: BoardIslandPartition,
    target_profile: McuDatasheetProfile,
    contract: McuHardwareContract | None = None,
    *,
    target_layer: int | None = None,
    mcu_angle_deg: float = 0.0,
    firmware_constraints_path: str | Path | None = None,
    firmware_constraints: dict[str, Any] | None = None,
) -> PinmuxSolveResult:
    """Solve optimal capability-respecting, instance-coherent, minimum-crossing pin assignment."""
    hw = contract or extract_mcu_hardware_contract(target_profile)
    eff_layer = target_layer if target_layer is not None else partition.old_mcu_layer_id
    mirror_x = (eff_layer == 2)

    fw_cons = firmware_constraints
    if fw_cons is None and firmware_constraints_path is not None:
        from .fw_pinmux_sync import build_hardware_remap_constraints_from_firmware

        fw_cons = build_hardware_remap_constraints_from_firmware(firmware_constraints_path)
    fw_locked_pins: set[str] = set()
    fw_sig_to_pin: dict[str, str] = {}
    fw_dma_blocked_insts: set[str] = set()
    fw_fam = ""
    if isinstance(fw_cons, dict):
        from .fw_pinmux_sync import canonicalize_pin_name

        fw_fam = str(fw_cons.get("mcu_family") or "")
        for raw_p in fw_cons.get("locked_pins") or []:
            sp = str(raw_p).strip()
            if sp:
                fw_locked_pins.add(canonicalize_pin_name(sp, fw_fam).upper())
                fw_locked_pins.add(sp.upper())
        for raw_k, raw_v in (fw_cons.get("signal_to_pin") or {}).items():
            sk, sv = str(raw_k).strip(), str(raw_v).strip()
            if sk and sv:
                fw_sig_to_pin[sk.upper()] = canonicalize_pin_name(sv, fw_fam).upper()
        for dma_req in fw_cons.get("forbidden_dma_requests") or []:
            ru = str(dma_req).strip().upper()
            if m_inst := re.match(r"^(SPI\d+|I2C\d+|I2S\d+|US?ART\d+)", ru):
                tok = m_inst.group(1)
                fw_dma_blocked_insts.add(f"UART{tok[5:]}" if tok.startswith("USART") else tok)

    cav_cx = 0.5 * (partition.surgery_cavity_mil[0] + partition.surgery_cavity_mil[2])
    cav_cy = 0.5 * (partition.surgery_cavity_mil[1] + partition.surgery_cavity_mil[3])

    dbg = hw.boot_reset_debug.debug_interface
    usb_pins_set = {p for p in (dbg.usb_dp_pin, dbg.usb_dm_pin) if p}
    usable_specs: list[PinCapabilitySpec] = []
    for pnum, spec in sorted(
        hw.io_mux_matrix.items(),
        key=lambda kv: (int(kv[0]) if kv[0].isdigit() else 9999, kv[0]),
    ):
        if spec.usable_as_general_io or pnum in usb_pins_set:
            usable_specs.append(spec)

    pdf_fams = _profile_has_pdf_instance_tags(target_profile)
    pin_caps: dict[str, set[str]] = {}
    pin_insts: dict[str, set[str]] = {}
    pin_inst_roles: dict[str, dict[str, set[str]]] = {}
    pin_is_flex: dict[str, bool] = {}
    pin_ang_side: dict[str, tuple[float, str]] = {}
    for spec in usable_specs:
        cset, iset, irmap, is_flx = _enrich_pin_capabilities_detailed(
            spec, target_profile, hw, pdf_inst_families=pdf_fams
        )
        pin_caps[spec.pin_number] = cset
        pin_insts[spec.pin_number] = iset
        pin_inst_roles[spec.pin_number] = irmap
        pin_is_flex[spec.pin_number] = is_flx
        pin_ang_side[spec.pin_number] = _transformed_pin_angle_and_side(
            spec, mcu_angle_deg=mcu_angle_deg, mirror_x=mirror_x
        )

    assignments: list[PinAssignment] = []
    used_pin_nums: set[str] = set()
    assigned_nets: set[str] = set()
    unmatched_ports: list[dict[str, Any]] = []
    resource_conflicts: list[str] = []
    five_volt_warnings: list[str] = []

    # --- Phase 1: Hard-lock USB_DP / USB_DM to native USB hardware pins ---
    usb_pin_by_cap = {"USB_DP": dbg.usb_dp_pin, "USB_DM": dbg.usb_dm_pin}
    for bp in partition.boundary_ports:
        if bp.required_capability not in usb_pin_by_cap:
            continue
        req_u = bp.required_capability
        u_pin = usb_pin_by_cap[req_u]
        if u_pin and u_pin in hw.io_mux_matrix and u_pin not in used_pin_nums:
            sp = hw.io_mux_matrix[u_pin]
            _, side = pin_ang_side.get(sp.pin_number, (0.0, sp.physical_side))
            assignments.append(
                PinAssignment(
                    net_name=bp.net_name,
                    target_pin_number=sp.pin_number,
                    target_pin_name=sp.pin_name,
                    required_capability=req_u,
                    matched_capability=req_u,
                    bus_group=bp.bus_group,
                    island_id=bp.island_id,
                    target_side=side,
                    cost=0.0,
                    peripheral_instance="USB",
                )
            )
            used_pin_nums.add(sp.pin_number)
        else:
            resource_conflicts.append(
                f"目标芯片 {hw.part_number} 未找到可用原生 {req_u} 引脚来承载网络 '{bp.net_name}'。"
            )
            unmatched_ports.append({**bp.to_dict(), "reason": f"TARGET_MCU_NO_NATIVE_{req_u}"})
        assigned_nets.add(bp.net_name)

    # --- Phase 1b: Honor firmware-locked pins & shield unrelated locked pins from reassignment ---
    fw_reserved_pnums: set[str] = set()
    locked_group_instance: dict[str, str] = {}
    if fw_locked_pins:
        from .fw_pinmux_sync import canonicalize_pin_name

        canon_to_spec: dict[str, PinCapabilitySpec] = {}
        for sp in usable_specs:
            # Index ALL `/`-separated pin tokens (e.g. `MTDO/IO40` -> `MTDO` and `GPIO40`)
            for tok in [sp.pin_name] + [t.strip() for t in re.split(r"[/|,\s]+", sp.pin_name) if t.strip()]:
                cp = canonicalize_pin_name(tok, fw_fam).upper()
                if cp:
                    canon_to_spec.setdefault(cp, sp)
                canon_to_spec.setdefault(tok.upper(), sp)
        for bp in partition.boundary_ports:
            if bp.net_name in assigned_nets:
                continue
            cand_pin = fw_sig_to_pin.get(bp.net_name.strip().upper(), "")
            if cand_pin and cand_pin in fw_locked_pins and cand_pin in canon_to_spec:
                sp = canon_to_spec[cand_pin]
                if sp.pin_number not in used_pin_nums:
                    _, side = pin_ang_side.get(sp.pin_number, (0.0, sp.physical_side))
                    irmap_sp = pin_inst_roles.get(sp.pin_number, {})
                    hw_inst = next(
                        (inst for inst, roles_set in sorted(irmap_sp.items()) if bp.required_capability in roles_set),
                        "FLEX_MATRIX" if pin_is_flex.get(sp.pin_number) else "FW_LOCKED",
                    )
                    if bp.bus_group and hw_inst not in ("", "FW_LOCKED", "FLEX_MATRIX"):
                        locked_group_instance.setdefault(bp.bus_group, hw_inst)
                    assignments.append(
                        PinAssignment(
                            net_name=bp.net_name,
                            target_pin_number=sp.pin_number,
                            target_pin_name=sp.pin_name,
                            required_capability=bp.required_capability,
                            matched_capability=bp.required_capability,
                            bus_group=bp.bus_group,
                            island_id=bp.island_id,
                            target_side=side,
                            cost=0.0,
                            peripheral_instance=hw_inst,
                        )
                    )
                    used_pin_nums.add(sp.pin_number)
                    assigned_nets.add(bp.net_name)
        for cp, sp in canon_to_spec.items():
            if cp in fw_locked_pins and sp.pin_number not in used_pin_nums:
                fw_reserved_pnums.add(sp.pin_number)

    # --- Phase 2: Min-Cost Hungarian Bipartite Assignment with Strict Sub-Roles & Same-Instance Binding ---
    rem_ports = [bp for bp in partition.boundary_ports if bp.net_name not in assigned_nets]
    rem_ports.sort(
        key=lambda bp: (
            bp.priority,
            bp.bus_group,
            bp.bus_bit_index if bp.bus_bit_index is not None else 999,
            bp.net_name,
        )
    )
    rem_pins = [sp for sp in usable_specs if sp.pin_number not in used_pin_nums and sp.pin_number not in fw_reserved_pnums]

    overflow_ports: list[BoundaryPort] = []
    if len(rem_ports) > len(rem_pins):
        overflow_ports = rem_ports[len(rem_pins) :]
        rem_ports = rem_ports[: len(rem_pins)]
        resource_conflicts.append(
            f"引脚容量不足：源板需连接 {len(partition.boundary_ports)} 个外设边界信号，目标芯片 {hw.part_number} 仅有 "
            f"{len(usable_specs)} 个可用 IO 引脚，已优先满足高优先级外设，溢出 {len(overflow_ports)} 个低优先级信号。"
        )
        for op in overflow_ports:
            unmatched_ports.append({**op.to_dict(), "reason": "INSUFFICIENT_MCU_IO_PINS"})

    has_any_dac = any("DAC" in pin_caps[sp.pin_number] for sp in rem_pins)
    has_any_adc = any("ADC" in pin_caps[sp.pin_number] for sp in rem_pins)

    group_angles: dict[str, float] = {}
    by_grp: dict[str, list[BoundaryPort]] = defaultdict(list)
    for bp in rem_ports:
        if bp.bus_group:
            by_grp[bp.bus_group].append(bp)
    for grp, bps in by_grp.items():
        gx = sum(b.connected_pad_xy_mil[0] for b in bps) / len(bps)
        gy = sum(b.connected_pad_xy_mil[1] for b in bps) / len(bps)
        group_angles[grp] = math.degrees(math.atan2(gy - cav_cy, gx - cav_cx))

    # Pre-bind each multi-signal serial bus_group (`SPI_*`, `I2C_*`, `I2S_*`, `UART_*`) to ONE coherent HW instance!
    preferred_group_instance = _select_bus_group_instances(
        rem_ports, rem_pins, pin_inst_roles, pin_ang_side, cav_cx, cav_cy,
        forbidden_instances=fw_dma_blocked_insts or None,
    )
    # Honor hardware peripheral instances anchored by Phase-1b firmware-locked bus pins (prevents cross-instance splits!)
    preferred_group_instance.update(locked_group_instance)

    def _matched_instance_for(bp: BoundaryPort, sp: PinCapabilitySpec) -> str:
        req = bp.required_capability
        if pin_is_flex.get(sp.pin_number):
            return "FLEX_MATRIX"
        irmap = pin_inst_roles.get(sp.pin_number, {})
        pref = preferred_group_instance.get(bp.bus_group, "")
        if pref and req in irmap.get(pref, set()):
            return pref
        for inst, roles in sorted(irmap.items()):
            if req in roles:
                return inst
        return ""

    def _pair_cost(bp: BoundaryPort, sp: PinCapabilitySpec) -> tuple[float, str, str]:
        caps = pin_caps[sp.pin_number]
        irmap = pin_inst_roles[sp.pin_number]
        is_flex = pin_is_flex[sp.pin_number]
        req = bp.required_capability
        px, py = bp.connected_pad_xy_mil
        port_ang = math.degrees(math.atan2(py - cav_cy, px - cav_cx))
        pin_ang, _ = pin_ang_side[sp.pin_number]
        ang_cost = (_angle_diff_deg(pin_ang, port_ang) / 180.0) * 38.0
        if bp.bus_group and bp.bus_group in group_angles:
            ang_cost = 0.65 * ang_cost + 0.35 * ((_angle_diff_deg(pin_ang, group_angles[bp.bus_group]) / 180.0) * 38.0)

        matched_cap = "GPIO"
        matched_inst = ""
        cap_cost = 0.0

        def _check_instance_coherence() -> tuple[float, str]:
            pref = preferred_group_instance.get(bp.bus_group, "")
            if is_flex:
                return (0.0, pref or "FLEX_MATRIX")
            if pref:
                if req in irmap.get(pref, set()):
                    return (0.0, pref)
                other = _matched_instance_for(bp, sp)
                # Strict cross-instance split penalty (+95.0 > max ang_cost 38.0)
                return (95.0, other)
            return (0.0, _matched_instance_for(bp, sp))

        if req == "ADC":
            if "ADC" in caps:
                matched_cap = "ADC"
            elif not has_any_adc:
                cap_cost = 5000.0
                matched_cap = "GPIO_NO_ADC"
            else:
                cap_cost = 20000.0
                matched_cap = "INCOMPATIBLE"
        elif req == "DAC":
            if "DAC" in caps:
                matched_cap = "DAC"
            elif "PWM" in caps:
                cap_cost = 18.0 if not has_any_dac else 250.0
                matched_cap = "PWM_FILTERED_DAC"
            else:
                cap_cost = 15000.0
                matched_cap = "INCOMPATIBLE"
        elif req in ("I2C_SCL", "I2C_SDA"):
            # Strict exact sub-role match only (no generic `I2C` loophole!)
            if req in caps:
                matched_cap = req
                cap_cost, matched_inst = _check_instance_coherence()
            else:
                cap_cost = 350.0
                matched_cap = "GPIO_SOFT_I2C"
        elif req in ("I2S_BCLK", "I2S_WS", "I2S_SD"):
            # Strict exact sub-role match only (no generic `I2S`/`SPI` loophole!)
            if req in caps:
                matched_cap = req
                cap_cost, matched_inst = _check_instance_coherence()
            else:
                cap_cost = 260.0
                matched_cap = "GPIO_SOFT_I2S"
        elif req in ("SPI_SCK", "SPI_MOSI", "SPI_MISO"):
            # Strict exact sub-role match only (`PB9` SPI2_NSS NEVER allowed to impersonate `SPI_SCK`!)
            if req in caps:
                matched_cap = req
                cap_cost, matched_inst = _check_instance_coherence()
            else:
                cap_cost = 260.0
                matched_cap = "GPIO_SOFT_SPI"
        elif req == "SPI_CS":
            if "SPI_CS" in caps:
                matched_cap = "SPI_CS"
                matched_inst = _matched_instance_for(bp, sp)
            else:
                cap_cost = 2.0
                matched_cap = "GPIO"
        elif req in ("UART_TX", "UART_RX"):
            # Strict exact sub-role match only!
            if req in caps:
                matched_cap = req
                cap_cost, matched_inst = _check_instance_coherence()
            else:
                cap_cost = 240.0
                matched_cap = "GPIO_SOFT_UART"
        elif req in ("PWM", "TIM"):
            if req in caps:
                matched_cap = req
            elif "PWM" in caps or "TIM" in caps:
                cap_cost = 4.0
                matched_cap = "PWM_TIM"
            else:
                cap_cost = 160.0
                matched_cap = "GPIO_SOFT_PWM"
        elif req == "CAMERA_BUS":
            matched_cap = "CAMERA_BUS"
            cap_cost = 0.0
        else:
            matched_cap = "GPIO"
            if "DAC" in caps:
                cap_cost += 14.0
            if "I2C_SCL" in caps or "I2C_SDA" in caps:
                cap_cost += 6.0
            if "SPI_SCK" in caps or "SPI_MOSI" in caps or "SPI_MISO" in caps:
                cap_cost += 5.0
            if "ADC" in caps:
                cap_cost += 4.0
            if sp.pin_number in usb_pins_set:
                cap_cost += 25.0

        if bp.voltage_domain_v >= 4.5 and not sp.five_volt_tolerant:
            cap_cost += 12.0
        if fw_dma_blocked_insts and matched_inst in fw_dma_blocked_insts:
            cap_cost += 150.0

        return (ang_cost + cap_cost, matched_cap, matched_inst)

    if rem_ports and rem_pins:
        cost_matrix: list[list[float]] = []
        matched_cap_grid: list[list[str]] = []
        matched_inst_grid: list[list[str]] = []
        for bp in rem_ports:
            row_c: list[float] = []
            row_m: list[str] = []
            row_i: list[str] = []
            for sp in rem_pins:
                c_val, m_cap, m_inst = _pair_cost(bp, sp)
                row_c.append(c_val)
                row_m.append(m_cap)
                row_i.append(m_inst)
            cost_matrix.append(row_c)
            matched_cap_grid.append(row_m)
            matched_inst_grid.append(row_i)

        row_to_col = _solve_min_cost_bipartite(cost_matrix)
        solved_pairs: list[tuple[BoundaryPort, PinCapabilitySpec, float, str, str]] = []
        for r_idx, c_idx in enumerate(row_to_col):
            bp = rem_ports[r_idx]
            sp = rem_pins[c_idx]
            solved_pairs.append(
                (bp, sp, cost_matrix[r_idx][c_idx], matched_cap_grid[r_idx][c_idx], matched_inst_grid[r_idx][c_idx])
            )

        # --- Phase 3: Bus-Bit Monotonicity Untangle Pass (0 Crossings on CAM_D0..D7 etc.) ---
        grp_indices: dict[str, list[int]] = defaultdict(list)
        for idx_s, (bp, _, _, _, _) in enumerate(solved_pairs):
            if bp.bus_group in ("CAM_DATA", "CAM_CTRL") and bp.required_capability == "CAMERA_BUS":
                grp_indices[bp.bus_group].append(idx_s)
        for grp, idxs in grp_indices.items():
            if len(idxs) < 2:
                continue
            ports_sub = [solved_pairs[i][0] for i in idxs]
            pins_sub = [solved_pairs[i][1] for i in idxs]
            mean_ang = group_angles.get(grp, 0.0)

            def _rel_ang(a: float) -> float:
                return (a - mean_ang + 180.0) % 360.0 - 180.0

            ports_sorted = sorted(
                ports_sub,
                key=lambda b: _rel_ang(math.degrees(math.atan2(b.connected_pad_xy_mil[1] - cav_cy, b.connected_pad_xy_mil[0] - cav_cx))),
            )
            pins_sorted = sorted(pins_sub, key=lambda s: _rel_ang(pin_ang_side[s.pin_number][0]))
            for k, orig_i in enumerate(idxs):
                nbp, nsp = ports_sorted[k], pins_sorted[k]
                nc, nm, ni = _pair_cost(nbp, nsp)
                solved_pairs[orig_i] = (nbp, nsp, nc, nm, ni)

        for bp, sp, c_val, m_cap, m_inst in solved_pairs:
            _, side = pin_ang_side[sp.pin_number]
            fv_warn = ""
            if bp.voltage_domain_v >= 4.5 and not sp.five_volt_tolerant:
                fv_warn = (
                    f"网络 '{bp.net_name}' 来自约 {bp.voltage_domain_v:g}V 供电域 ({','.join(bp.connected_designators)})，"
                    f"目标引脚 Pin {sp.pin_number} ({sp.pin_name}) 未标记 5V 耐压 (FT)，建议核实电平兼容性或增加限流/电平转换。"
                )
                five_volt_warnings.append(fv_warn)
            if m_cap == "INCOMPATIBLE" or c_val >= 10000.0:
                resource_conflicts.append(
                    f"硬件外设能力冲突：网络 '{bp.net_name}' 需求 {bp.required_capability}，但目标芯片 {hw.part_number} "
                    f"无可用硬件支持引脚（暂映射到 Pin {sp.pin_number} {sp.pin_name}）。"
                )
            elif m_cap == "PWM_FILTERED_DAC":
                resource_conflicts.append(
                    f"DAC 降级提示：{hw.part_number} 无空闲硬件 DAC 引脚，'{bp.net_name}' 已映射至 PWM 引脚 Pin {sp.pin_number} ({sp.pin_name})，可配合 RC 滤波实现模拟输出。"
                )
            assignments.append(
                PinAssignment(
                    net_name=bp.net_name,
                    target_pin_number=sp.pin_number,
                    target_pin_name=sp.pin_name,
                    required_capability=bp.required_capability,
                    matched_capability=m_cap,
                    bus_group=bp.bus_group,
                    island_id=bp.island_id,
                    target_side=side,
                    cost=round(c_val, 3),
                    five_volt_warning=fv_warn,
                    peripheral_instance=m_inst,
                )
            )
            used_pin_nums.add(sp.pin_number)

    assignments.sort(key=lambda a: (int(a.target_pin_number) if a.target_pin_number.isdigit() else 9999, a.target_pin_number))
    pin_to_net = {a.target_pin_number: a.net_name for a in assignments}
    net_to_pin = {a.net_name: a.target_pin_number for a in assignments}

    # Summarize bus coherence per bus_group (verifying BOTH exact sub-role match AND same HW instance!)
    bus_summary: dict[str, Any] = {}
    by_bg: dict[str, list[PinAssignment]] = defaultdict(list)
    for a in assignments:
        if a.bus_group:
            by_bg[a.bus_group].append(a)
    for bg, items in sorted(by_bg.items()):
        core_items = [it for it in items if it.required_capability in _ROLE_TO_FAMILY]
        core_insts = sorted({it.peripheral_instance for it in core_items if it.peripheral_instance})
        all_roles_hw = all(
            not it.matched_capability.startswith(("INCOMPATIBLE", "GPIO_SOFT_", "GPIO_NO_"))
            for it in items
        )
        same_inst = (len(core_insts) <= 1) if core_items else True
        bus_summary[bg] = {
            "count": len(items),
            "sides": sorted({it.target_side for it in items}),
            "pins": [f"{it.net_name}->P{it.target_pin_number}({it.target_pin_name})" for it in items],
            "peripheral_instances": core_insts,
            "same_instance": same_inst,
            "all_hw_matched": bool(all_roles_hw and same_inst),
        }

    return PinmuxSolveResult(
        assignments=assignments,
        pin_to_net=pin_to_net,
        net_to_pin=net_to_pin,
        unmatched_ports=unmatched_ports,
        resource_conflicts=resource_conflicts,
        five_volt_warnings=five_volt_warnings,
        bus_coherence_summary=bus_summary,
        total_cost=round(sum(a.cost for a in assignments), 3),
    )


# ---------------------------------------------------------------------------
# 6. Incremental Minimum-System Spec Synthesis & Header Generation
# ---------------------------------------------------------------------------
def _estimate_package_size_mil(pkg: str, pin_count: int) -> tuple[float, float]:
    u = (pkg or "").upper()
    m_mm = re.search(r"(\d+(?:\.\d+)?)\s*[xX×]\s*(\d+(?:\.\d+)?)\s*MM", u)
    if m_mm:
        return (round(float(m_mm.group(1)) / 0.0254 + 40.0, 1), round(float(m_mm.group(2)) / 0.0254 + 40.0, 1))
    if "WROOM" in u or "WROVER" in u:
        return (750.0, 1020.0)
    if "LQFP" in u or "QFP" in u:
        if pin_count >= 100:
            return (660.0, 660.0)
        if pin_count >= 64:
            return (500.0, 500.0)
        return (390.0, 390.0)
    if "QFN" in u or "UFQFPN" in u:
        if pin_count >= 64:
            return (360.0, 360.0)
        if pin_count >= 48:
            return (300.0, 300.0)
        return (240.0, 240.0)
    if "TSSOP" in u or "SOIC" in u or "SOP" in u:
        return (260.0, max(200.0, pin_count * 16.0))
    return (420.0, 420.0)


def _needs_digital_ldo_synthesis(
    doc: PcbDocument,
    partition: BoardIslandPartition,
    contract: McuHardwareContract,
) -> tuple[bool, str, str]:
    """Check if existing board lacks adequate digital 3.3V regulation for `contract`."""
    v33_existing = partition.board_rails.get("LOGIC_3V3", "")
    v5_existing = partition.board_rails.get("PWR_5V", "")
    old_mcu = doc.components.get(partition.old_mcu_id)
    old_mcu_nets = {p.net_name for p in doc.pads.values() if old_mcu and pad_belongs_to_comp_id(p.id, old_mcu.id) and p.net_name}
    needs_3v3 = (contract.power_domains.nominal_vdd_v <= 3.65)
    if not needs_3v3:
        return (False, partition.board_rails.get("MCU_VDD", "5V"), "目标主控非 3.3V 供电域")

    regs = [doc.components[cid] for cid in partition.frozen_component_ids if _is_regulator_component(doc.components[cid])]
    low_current_analog_ldos = ("LP5907", "LP2985", "XC6206", "RT9193", "SGM2019", "MCP1700")
    high_current_regs = [r for r in regs if not any(k in _comp_blob_upper(r) for k in low_current_analog_ldos)]

    old_took_only_5v = bool(v5_existing) and not any("3V3" in n.upper() or "3.3V" in n.upper() for n in old_mcu_nets)
    if old_took_only_5v and not high_current_regs:
        return (
            True,
            "VDD_MCU_3V3",
            f"原主控载体 {partition.old_mcu_designator} 由 {v5_existing} 直接供电，且板载现有 3.3V 仅由小电流低噪模拟 LDO "
            f"({', '.join(_comp_display_name(r) for r in regs) or '无'}) 提供，新增独立数字 AMS1117-3.3 (C6186) 避免污染模拟电源与过载。",
        )

    if not v33_existing and v5_existing:
        return (True, "3V3", f"源板缺少 3.3V 电源轨，由 {v5_existing} 合成 AMS1117-3.3 (C6186) 供给目标主控。")

    if regs and not high_current_regs and contract.power_domains.peak_current_ma >= 150.0 and v5_existing:
        return (
            True,
            "VDD_MCU_3V3",
            f"目标主控峰值电流 {contract.power_domains.peak_current_ma:.0f}mA，现有 LDO 裕量不足，增设独立数字 AMS1117-3.3。",
        )

    return (False, v33_existing or partition.board_rails.get("MCU_VDD", "3V3"), "复用现有 Frozen 3.3V 供电轨")


def _synthesize_incremental_min_system_specs(
    doc: PcbDocument,
    partition: BoardIslandPartition,
    contract: McuHardwareContract,
    pinmux: PinmuxSolveResult,
    *,
    add_swd_header: bool,
    add_digital_ldo: bool,
    mcu_vdd_net: str,
    gnd_net: str,
    pwr_5v_net: str,
) -> tuple[list[dict[str, Any]], list[dict[str, str]]]:
    """Synthesize ONLY the new MCU + 5-domain minimum system schematic specs wired to Frozen board nets."""
    used_des = {d.upper() for d in partition.frozen_designators}

    def _alloc(preferred: str, prefix: str) -> str:
        cand = (preferred or "").strip()
        if cand and cand.upper() not in used_des:
            used_des.add(cand.upper())
            return cand
        idx = 1
        while f"{prefix}{idx}".upper() in used_des:
            idx += 1
        out = f"{prefix}{idx}"
        used_des.add(out.upper())
        return out

    pref_mcu_des = partition.old_mcu_designator if partition.old_mcu_designator.upper().startswith(("U", "IC", "MCU")) else "U1"
    new_mcu_des = _alloc(pref_mcu_des, "U")

    mcu_nets: dict[str, str] = {}
    for gp in contract.power_domains.all_ground_pins():
        mcu_nets[gp] = gnd_net
    for vp in contract.power_domains.all_supply_pins():
        mcu_nets[vp] = mcu_vdd_net
    for pnum, net in pinmux.pin_to_net.items():
        mcu_nets[pnum] = net

    specs: list[dict[str, Any]] = []
    bom_added: list[dict[str, str]] = [
        {
            "designator": new_mcu_des,
            "part": contract.part_number,
            "package": contract.package,
            "lcsc_id": contract.lcsc_id,
            "role": "mcu",
            "reason": f"替换原主控 {partition.old_mcu_designator} ({partition.old_mcu_part})",
        }
    ]

    # Domain 1: HF & Bulk Decoupling Bank
    anchors = contract.power_domains.decoupling_anchor_pins or contract.power_domains.all_supply_pins()[:1] or ["1"]
    c_bulk = _alloc("", "C")
    specs.append(
        {
            "des": c_bulk,
            "cid": contract.power_domains.bulk_decoupling_lcsc_id,
            "role": "mcu_cap",
            "block": "POWER_DECOUPLING",
            "anchor_mcu_pin": anchors[0],
            "value": contract.power_domains.bulk_decoupling_value,
            "nets": {"1": mcu_vdd_net, "2": gnd_net},
        }
    )
    bom_added.append({"designator": c_bulk, "part": contract.power_domains.bulk_decoupling_value, "package": "0805", "lcsc_id": contract.power_domains.bulk_decoupling_lcsc_id, "role": "mcu_bulk_cap", "reason": "MCU 主储能退耦电容"})
    for anc in anchors:
        c_hf = _alloc("", "C")
        specs.append(
            {
                "des": c_hf,
                "cid": contract.power_domains.hf_decoupling_lcsc_id,
                "role": "mcu_cap",
                "block": "POWER_DECOUPLING",
                "anchor_mcu_pin": anc,
                "value": contract.power_domains.hf_decoupling_value,
                "nets": {"1": mcu_vdd_net, "2": gnd_net},
            }
        )
        bom_added.append({"designator": c_hf, "part": contract.power_domains.hf_decoupling_value, "package": "0603", "lcsc_id": contract.power_domains.hf_decoupling_lcsc_id, "role": "mcu_hf_cap", "reason": f"紧贴 {new_mcu_des} Pin {anc} 退耦"})

    # Domain 2: Special External Passives (VCAP, VDDCORE, RBIAS, RREF)
    for sp_req in contract.special_external_passives:
        pref = "C" if sp_req.passive_kind == "C" else ("R" if sp_req.passive_kind == "R" else "L")
        p_des = _alloc("", pref)
        net_tok = re.sub(r"[^A-Za-z0-9_]", "_", sp_req.pin_name.split("/")[0]).strip("_").upper() or f"SPEC_{sp_req.pin_number}"
        if net_tok in mcu_nets.values():
            net_tok = f"{net_tok}_{sp_req.pin_number}"
        mcu_nets[sp_req.pin_number] = net_tok
        t_rail = mcu_vdd_net if sp_req.target_net.upper() == "VDD" else gnd_net
        specs.append(
            {
                "des": p_des,
                "cid": sp_req.lcsc_part_id,
                "role": "mcu_special_passive",
                "block": "POWER_DECOUPLING",
                "anchor_mcu_pin": sp_req.pin_number,
                "value": sp_req.value_str,
                "nets": {"1": net_tok, "2": t_rail},
            }
        )
        bom_added.append({"designator": p_des, "part": sp_req.value_str, "package": sp_req.package, "lcsc_id": sp_req.lcsc_part_id, "role": "mcu_special_passive", "reason": sp_req.reason})

    # Domain 3: High-Speed External Crystal & Matched Load Caps
    clk = contract.clock_and_storage
    if clk.requires_external_hse_crystal and clk.osc_high_in_pin and clk.osc_high_out_pin:
        x_des = _alloc("Y1", "Y")
        cx1 = _alloc("", "C")
        cx2 = _alloc("", "C")
        mcu_nets[clk.osc_high_in_pin] = "MCU_HSE_IN"
        mcu_nets[clk.osc_high_out_pin] = "MCU_HSE_OUT"
        specs.extend(
            [
                {"des": x_des, "cid": clk.crystal_lcsc_id, "role": "mcu_crystal", "block": "CLOCK_HSE", "anchor_mcu_pin": clk.osc_high_in_pin, "anchor_mcu_pin_b": clk.osc_high_out_pin, "value": f"{clk.crystal_freq_mhz:g}MHz", "nets": {"1": "MCU_HSE_IN", "2": gnd_net, "3": "MCU_HSE_OUT", "4": gnd_net}},
                {"des": cx1, "cid": clk.load_cap_lcsc_id, "role": "mcu_crystal_cap", "block": "CLOCK_HSE", "anchor_mcu_pin": clk.osc_high_in_pin, "value": clk.load_cap_value_str, "nets": {"1": "MCU_HSE_IN", "2": gnd_net}},
                {"des": cx2, "cid": clk.load_cap_lcsc_id, "role": "mcu_crystal_cap", "block": "CLOCK_HSE", "anchor_mcu_pin": clk.osc_high_out_pin, "value": clk.load_cap_value_str, "nets": {"1": "MCU_HSE_OUT", "2": gnd_net}},
            ]
        )
        bom_added.extend(
            [
                {"designator": x_des, "part": f"{clk.crystal_freq_mhz:g}MHz", "package": clk.crystal_package, "lcsc_id": clk.crystal_lcsc_id, "role": "mcu_crystal", "reason": "主控外部高速晶振"},
                {"designator": cx1, "part": clk.load_cap_value_str, "package": "0603", "lcsc_id": clk.load_cap_lcsc_id, "role": "mcu_crystal_cap", "reason": "HSE 负载电容"},
                {"designator": cx2, "part": clk.load_cap_value_str, "package": "0603", "lcsc_id": clk.load_cap_lcsc_id, "role": "mcu_crystal_cap", "reason": "HSE 负载电容"},
            ]
        )

    # Domain 4: Reset RC & Boot Pulls
    brd = contract.boot_reset_debug
    if brd.reset_pin is not None:
        rp = brd.reset_pin
        rst_net = f"MCU_{rp.net_name}"
        mcu_nets[rp.pin_number] = rst_net
        r_rst = _alloc("", "R")
        c_rst = _alloc("", "C")
        pull_rail = mcu_vdd_net if rp.active_low else gnd_net
        cap_rail = gnd_net if rp.active_low else mcu_vdd_net
        specs.extend(
            [
                {"des": r_rst, "cid": rp.pull_resistor_lcsc_id, "role": "rst_pull", "block": "RESET_BOOT", "anchor_mcu_pin": rp.pin_number, "value": rp.pull_resistor_value, "nets": {"1": pull_rail, "2": rst_net}},
                {"des": c_rst, "cid": rp.rc_cap_lcsc_id, "role": "rst_cap", "block": "RESET_BOOT", "anchor_mcu_pin": rp.pin_number, "value": rp.rc_cap_value, "nets": {"1": rst_net, "2": cap_rail}},
            ]
        )
        bom_added.extend(
            [
                {"designator": r_rst, "part": rp.pull_resistor_value, "package": "0603", "lcsc_id": rp.pull_resistor_lcsc_id, "role": "rst_pull", "reason": "复位上拉电阻"},
                {"designator": c_rst, "part": rp.rc_cap_value, "package": "0603", "lcsc_id": rp.rc_cap_lcsc_id, "role": "rst_cap", "reason": "复位 RC 延时电容"},
            ]
        )

    for bp in brd.boot_pins:
        bt_net = f"MCU_{bp.net_name}"
        mcu_nets[bp.pin_number] = bt_net
        r_bt = _alloc("", "R")
        pull_rail = mcu_vdd_net if bp.default_pull == "UP" else gnd_net
        specs.append(
            {"des": r_bt, "cid": bp.pull_resistor_lcsc_id, "role": "boot", "block": "RESET_BOOT", "anchor_mcu_pin": bp.pin_number, "value": bp.pull_resistor_value, "nets": {"1": pull_rail, "2": bt_net}}
        )
        bom_added.append({"designator": r_bt, "part": bp.pull_resistor_value, "package": "0603", "lcsc_id": bp.pull_resistor_lcsc_id, "role": "boot_pull", "reason": f"{bp.pin_name} 默认启动上下拉"})

    # Optional SWD / Debug 4P Header
    dbg = brd.debug_interface
    if add_swd_header and ((dbg.swd_dio_pin and dbg.swd_clk_pin) or dbg.single_wire_debug_pin):
        hdr_dbg = _alloc("H_SWD", "H")
        if dbg.swd_dio_pin and dbg.swd_clk_pin:
            mcu_nets[dbg.swd_dio_pin] = "MCU_SWDIO"
            mcu_nets[dbg.swd_clk_pin] = "MCU_SWCLK"
            dbg_nets = {"1": gnd_net, "2": "MCU_SWDIO", "3": "MCU_SWCLK", "4": mcu_vdd_net}
        else:
            mcu_nets[str(dbg.single_wire_debug_pin)] = "MCU_DBG_SDI"
            dbg_nets = {"1": gnd_net, "2": "MCU_DBG_SDI", "3": mcu_vdd_net, "4": gnd_net}
        specs.append({"des": hdr_dbg, "cid": VERIFIED_JLCPCB_PARTS["HDR_4P"]["cid"], "role": "hdr_dbg", "block": "DEBUG_SWD", "value": "SWD 1x4P", "nets": dbg_nets})
        bom_added.append({"designator": hdr_dbg, "part": "HDR-1x4P 2.54mm", "package": "HDR-1x4", "lcsc_id": VERIFIED_JLCPCB_PARTS["HDR_4P"]["cid"], "role": "hdr_dbg", "reason": "新增 SWD/调试烧录排针"})

    # Optional Dedicated Digital 3.3V LDO (anchor_parent_des binds pwr_in/pwr_out strictly to U_LDO!)
    if add_digital_ldo and pwr_5v_net:
        u_ldo = _alloc("", "U")
        c_in = _alloc("", "C")
        c_out = _alloc("", "C")
        specs.extend(
            [
                {"des": u_ldo, "cid": VERIFIED_JLCPCB_PARTS["LDO_3V3_1A"]["cid"], "role": "ldo", "block": "MCU_LDO", "value": "AMS1117-3.3", "nets": {"1": gnd_net, "2": mcu_vdd_net, "3": pwr_5v_net, "4": mcu_vdd_net}},
                {"des": c_in, "cid": "C15850", "role": "pwr_in", "block": "MCU_LDO", "parent_ldo_des": u_ldo, "value": "10uF", "nets": {"1": pwr_5v_net, "2": gnd_net}},
                {"des": c_out, "cid": "C45783", "role": "pwr_out", "block": "MCU_LDO", "parent_ldo_des": u_ldo, "value": "22uF", "nets": {"1": mcu_vdd_net, "2": gnd_net}},
            ]
        )
        bom_added.extend(
            [
                {"designator": u_ldo, "part": "AMS1117-3.3", "package": "SOT-223", "lcsc_id": VERIFIED_JLCPCB_PARTS["LDO_3V3_1A"]["cid"], "role": "digital_ldo", "reason": f"独立数字 3.3V LDO ({pwr_5v_net} -> {mcu_vdd_net})"},
                {"designator": c_in, "part": "10uF", "package": "0805", "lcsc_id": "C15850", "role": "pwr_in", "reason": f"紧贴 {u_ldo} 输入电容"},
                {"designator": c_out, "part": "22uF", "package": "0805", "lcsc_id": "C45783", "role": "pwr_out", "reason": f"紧贴 {u_ldo} 输出储能电容"},
            ]
        )

    all_mcu_pins = sorted(contract.io_mux_matrix.keys(), key=lambda p: (int(p) if p.isdigit() else 9999, p))
    mcu_nc = [p for p in all_mcu_pins if p not in mcu_nets]
    mcu_spec = {
        "des": new_mcu_des,
        "cid": contract.lcsc_id,
        "role": "mcu",
        "block": "MCU_CORE",
        "mpn": contract.part_number,
        "pkg": contract.package,
        "nets": mcu_nets,
        "nc": mcu_nc,
    }
    return [mcu_spec, *specs], bom_added


def _generate_island_board_pins_h(
    target_mcu: str,
    target_pkg: str,
    pinmux: PinmuxSolveResult,
    partition: BoardIslandPartition,
) -> str:
    lines = [
        f"/* Auto-generated by RF-Pilot Frozen-Island Incremental MCU Surgery for {target_mcu} */",
        "#pragma once",
        "",
        f'#define BOARD_MCU_PART "{target_mcu}"',
        f'#define BOARD_MCU_PACKAGE "{target_pkg}"',
        f'#define BOARD_REPLACED_MCU "{partition.old_mcu_part}"',
        "",
    ]
    for a in pinmux.assignments:
        macro = re.sub(r"[^A-Za-z0-9]+", "_", a.net_name).strip("_").upper()
        inst_note = f" [{a.peripheral_instance}]" if a.peripheral_instance else ""
        lines.append(
            f"#define PIN_{macro:20s} {a.target_pin_number:>3s}  "
            f"/* {a.target_pin_name} ({a.matched_capability}{inst_note}) -> {a.island_id} */"
        )
    return "\n".join(lines) + "\n"


def _pad_has_explicit_copper_tie(
    doc: PcbDocument, pad: Any, pad_to_geom_fn: Any, *, check_poured: bool = False
) -> bool:
    """Return True iff `pad` is TH (L12) or physically touches a same-net VIA or non-reservation same-layer LINE."""
    if pad.layer_id == 12 or not (pad.net_name or "").strip():
        return True
    is_gnd = is_ground_net_name(pad.net_name)
    same_net = (lambda n: is_ground_net_name(n)) if is_gnd else (lambda n: (n or "").strip().upper() == (pad.net_name or "").strip().upper())
    pgeom = pad_to_geom_fn(pad).buffer(1.5)
    for vv in doc.vias.values():
        if same_net(vv.net_name) and Point(vv.center_x, vv.center_y).buffer(max(vv.via_diameter * 0.5, 8.0)).intersects(pgeom):
            return True
    for lid, ln in doc.lines.items():
        if str(lid).startswith("__RESERVE_ESCAPE_") or ln.layer_id != pad.layer_id or not same_net(ln.net_name):
            continue
        if LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).buffer(max(ln.width * 0.5, 2.0)).intersects(pgeom):
            return True
    if check_poured:
        for pd in doc.poured.values():
            pr = doc.pours.get(pd.target_pour_id)
            if pr is not None and pr.layer_id == pad.layer_id and same_net(pr.net_name):
                for fl in pd.fills or []:
                    pg = parse_complex_polygon(fl.get("path") if isinstance(fl, dict) else fl)
                    if pg is not None and not pg.is_empty and pg.intersects(pgeom):
                        return True
    return False


def _apply_schematic_net_aliases(
    net_alias_map: dict[str, str],
    *,
    sch_specs: list[dict[str, Any]] | None = None,
    pinmux: PinmuxSolveResult | None = None,
    before_doc: PcbDocument | None = None,
    doc: PcbDocument | None = None,
    patcher: Any = None,
) -> int:
    """Unify multi-label schematic bridge aliases (e.g. `IO38 -> SERVO_PWM`) across SCH specs, pinmux, and PCB."""
    if not net_alias_map:
        return 0
    changed = 0
    for sp in sch_specs or []:
        nets_d = sp.get("nets")
        if isinstance(nets_d, dict):
            for pk, pv in list(nets_d.items()):
                if pv in net_alias_map:
                    nets_d[pk] = net_alias_map[pv]; changed += 1
    if pinmux is not None:
        for a in pinmux.assignments:
            if a.net_name in net_alias_map:
                a.net_name = net_alias_map[a.net_name]; changed += 1
    if before_doc is not None:
        for obj in (*before_doc.pads.values(), *before_doc.lines.values(), *before_doc.arcs.values(), *before_doc.vias.values()):
            if obj.net_name in net_alias_map:
                obj.net_name = net_alias_map[obj.net_name]
    if doc is not None and patcher is not None:
        comps_sorted = sorted(doc.components.values(), key=lambda c: len(c.id), reverse=True)
        for p in doc.pads.values():
            if p.net_name in net_alias_map:
                nn = net_alias_map[p.net_name]
                ow = next((c.id for c in comps_sorted if pad_belongs_to_comp_id(p.id, c.id)), "")
                if ow:
                    patcher.update_pad_net(ow, str(p.num).strip(), new_net=nn); changed += 1
                else:
                    p.net_name = nn
        for ln in doc.lines.values():
            if ln.net_name in net_alias_map:
                nn = net_alias_map[ln.net_name]
                patcher._ensure_net_record(nn); patcher.update_line(ln, netName=nn); ln.net_name = nn; changed += 1
        for ar in doc.arcs.values():
            if ar.net_name in net_alias_map:
                nn = net_alias_map[ar.net_name]
                patcher._ensure_net_record(nn); patcher.update_arc(ar, netName=nn); ar.net_name = nn; changed += 1
        for vv in doc.vias.values():
            if vv.net_name in net_alias_map:
                nn = net_alias_map[vv.net_name]
                patcher._ensure_net_record(nn)
                vp = dict(vv.raw, netName=nn)
                patcher._pending_lines.append(patcher._format_record("VIA", vv.id, patcher._alloc_ticket(), vp))
                vv.net_name = nn; vv.raw = vp; changed += 1
    return changed


def _extract_poly_stroke_geoms(path_obj: Any, buf_mil: float = 7.0) -> list[Any]:
    """Extract buffered stroke geometries from V3 `POLY` silkscreen logos without filling board-wide border frames."""
    if not isinstance(path_obj, list) or not path_obj:
        return []
    if isinstance(path_obj[0], list):
        return [g for sub in path_obj for g in _extract_poly_stroke_geoms(sub, buf_mil=buf_mil)]
    if len(path_obj) >= 5 and path_obj[0] == "R":
        try:
            rx, ry, rw, rh = float(path_obj[1]), float(path_obj[2]), float(path_obj[3]), float(path_obj[4])
            pts_r = [(rx, ry), (rx + rw, ry), (rx + rw, ry - rh), (rx, ry - rh), (rx, ry)]
            return [LineString(pts_r).buffer(buf_mil)] if (rw <= 320.0 and rh <= 320.0) else [LineString([pts_r[k], pts_r[k + 1]]).buffer(buf_mil) for k in range(4)]
        except (TypeError, ValueError):
            return []
    nums = [float(x) for x in path_obj if isinstance(x, (int, float))]
    pts = [(nums[i], nums[i + 1]) for i in range(0, len(nums) - 1, 2)]
    if len(pts) >= 2:
        ls = LineString(pts)
        if ls.length > 0.5:
            b = ls.bounds
            if (b[2] - b[0]) <= 260.0 and (b[3] - b[1]) <= 260.0:
                return [shapely_box(*b).buffer(buf_mil)]
            return [ls.buffer(buf_mil)]
    return []


def _tie_deferred_fine_pitch_vdd_pads(
    doc: PcbDocument,
    patcher: Any,
    router_25: Any,
    deferred_vdd_pad_ids: list[str],
    mcu_vdd_net: str,
    new_mcu_comp: Any,
    inner_pwr_layer: int | None,
    pad_to_geom_fn: Any,
    commit_fn: Any,
    *,
    newly_committed: dict[str, dict[str, Any]] | None = None,
    rip_up_fn: Any = None,
    reroute_fn: Any = None,
    routed_nets: list[str] | None = None,
    diff_locked_nets: set[str] | None = None,
    force_explicit_ids: set[str] | None = None,
    locked_line_ids: set[str] | None = None,
) -> list[str]:
    """Tie fine-pitch IC & passive SMD supply/GND pads via inward courtyard / outward tip launch + plane via drop."""
    is_gnd = is_ground_net_name(mcu_vdd_net)
    same_net = (lambda n: is_ground_net_name(n)) if is_gnd else (lambda n: (n or "").strip().upper() == mcu_vdd_net.strip().upper())
    deferred_set = set(deferred_vdd_pad_ids) | set(force_explicit_ids or set())
    force_set = set(force_explicit_ids or set())
    connected_anchors: list[tuple[float, float, int]] = [
        (v.center_x, v.center_y, 12) for v in doc.vias.values() if same_net(v.net_name)
    ] + [
        (p.center_x, p.center_y, p.layer_id)
        for p in doc.pads.values()
        if p.id not in deferred_set and same_net(p.net_name) and _pad_has_explicit_copper_tie(doc, p, pad_to_geom_fn)
    ]
    plane_poly: Any = None
    if inner_pwr_layer is not None:
        p_geoms = [parse_complex_polygon(pr.path) for pr in doc.pours.values() if pr.layer_id == inner_pwr_layer and same_net(pr.net_name)]
        p_geoms = [g for g in p_geoms if g is not None and not g.is_empty]
        if p_geoms:
            plane_poly = unary_union(p_geoms)
            for rg in doc.regions.values():
                if rg.layer_id in (inner_pwr_layer, 0, 12) and (rg.prohibits_copper_or_plane or str(rg.region_type).upper() == "PROHIBIT"):
                    kg = parse_complex_polygon(rg.path)
                    if kg is not None and not kg.is_empty:
                        plane_poly = plane_poly.difference(kg)

    comps_sorted = sorted(doc.components.values(), key=lambda c: len(c.id), reverse=True)

    def _attempt_tie(upad: Any) -> dict[str, Any] | None:
        router_25._spatial_rev = (-1, -1, -1, -1)
        _, via_blk, _, foreign_unions = router_25._build_layer_obstacles(mcu_vdd_net, 5.6, high_speed=False)
        f_u = foreign_unions.get(upad.layer_id)
        is_mcu_pad = bool(new_mcu_comp is not None and pad_belongs_to_comp_id(upad.id, new_mcu_comp.id))
        pb_u = pad_to_geom_fn(upad).bounds
        pw_u, ph_u = pb_u[2] - pb_u[0], pb_u[3] - pb_u[1]
        raw_tips: list[tuple[float, float, float]] = []
        if is_mcu_pad:
            if (ph_u > pw_u + 1.5) or (abs(ph_u - pw_u) <= 1.5 and abs(upad.center_y - new_mcu_comp.y) >= abs(upad.center_x - new_mcu_comp.x)):
                nx_o, ny_o, h_ax = 0.0, (1.0 if upad.center_y >= new_mcu_comp.y else -1.0), 0.5 * ph_u
            else:
                nx_o, ny_o, h_ax = (1.0 if upad.center_x >= new_mcu_comp.x else -1.0), 0.0, 0.5 * pw_u
            ang_in, ang_out = math.degrees(math.atan2(-ny_o, -nx_o)), math.degrees(math.atan2(ny_o, nx_o))
            raw_tips = [
                (upad.center_x - nx_o * (h_ax + 8.0), upad.center_y - ny_o * (h_ax + 8.0), ang_in),
                (upad.center_x + nx_o * (h_ax + 8.0), upad.center_y + ny_o * (h_ax + 8.0), ang_out),
                (upad.center_x, upad.center_y, ang_in),
            ]
        else:
            ow_c = next((c for c in comps_sorted if pad_belongs_to_comp_id(upad.id, c.id)), None)
            dx_c = (upad.center_x - ow_c.x) if ow_c is not None else 1.0
            dy_c = (upad.center_y - ow_c.y) if ow_c is not None else 0.0
            ang_aw = math.degrees(math.atan2(dy_c, dx_c)) if math.hypot(dx_c, dy_c) > 0.5 else 0.0
            raw_tips = [(upad.center_x, upad.center_y, ang_aw)]
            for cx_d, cy_d, ca_d in ((1.0, 0.0, 0.0), (-1.0, 0.0, 180.0), (0.0, 1.0, 90.0), (0.0, -1.0, -90.0)):
                raw_tips.append((upad.center_x + cx_d * (0.5 * pw_u + 7.5), upad.center_y + cy_d * (0.5 * ph_u + 7.5), ca_d))

        def _clear_of_foreign(geom_chk: Any, clr_mil: float) -> bool:
            if f_u is None:
                return True
            buf_g = geom_chk.buffer(clr_mil)
            if hasattr(f_u, "query"):
                return len(f_u.query(buf_g, predicate="intersects")) == 0
            return bool(getattr(f_u, "is_empty", False) or not buf_g.intersects(f_u))

        valid_tips = [
            (tx, ty, tang) for tx, ty, tang in raw_tips
            if math.hypot(tx - upad.center_x, ty - upad.center_y) <= 0.5
            or _clear_of_foreign(LineString([(upad.center_x, upad.center_y), (tx, ty)]), 5.6 * 0.5 + 6.02)
        ]

        def _with_stem(rr_d: dict[str, Any], tx: float, ty: float) -> dict[str, Any]:
            if math.hypot(tx - upad.center_x, ty - upad.center_y) > 0.5:
                rr_d["segments"] = [{"net": mcu_vdd_net, "layer": upad.layer_id, "start_x": round(upad.center_x, 3), "start_y": round(upad.center_y, 3), "end_x": round(tx, 3), "end_y": round(ty, 3), "width_mil": 5.6}] + list(rr_d.get("segments") or [])
            return rr_d

        for tip_x, tip_y, out_ang in valid_tips:
            # 1) Try direct local 22-mil plane via drop (especially clean inside LQFP central courtyard!)
            if inner_pwr_layer is not None:
                for d_rad in (24.0, 34.0, 46.0, 60.0, 78.0, 100.0, 128.0):
                    for d_ang in (0.0, 22.0, -22.0, 45.0, -45.0, 75.0, -75.0, 110.0, -110.0, 150.0, -150.0):
                        vx_l = round(tip_x + d_rad * math.cos(math.radians(out_ang + d_ang)), 2)
                        vy_l = round(tip_y + d_rad * math.sin(math.radians(out_ang + d_ang)), 2)
                        ix_l, iy_l = router_25._xy_to_grid(vx_l, vy_l)
                        if not (0 <= ix_l < router_25.nx and 0 <= iy_l < router_25.ny) or via_blk[iy_l, ix_l]:
                            continue
                        pt_v = Point(vx_l, vy_l)
                        if plane_poly is not None and not plane_poly.is_empty and not plane_poly.buffer(-8.0).contains(pt_v):
                            continue
                        if any(
                            math.hypot(vx_l - ev.center_x, vy_l - ev.center_y) < (22.5 if same_net(ev.net_name) else (11.0 + ev.via_diameter * 0.5 + 6.2))
                            for ev in doc.vias.values()
                        ):
                            continue
                        if any(
                            pad_to_geom_fn(op).distance(pt_v) < (4.5 if (same_net(op.net_name) and op.layer_id in (1, 2)) else (0.0 if same_net(op.net_name) else 17.2))
                            for op in doc.pads.values()
                        ):
                            continue
                        if any(
                            LineString([(ln.start_x, ln.start_y), (ln.end_x, ln.end_y)]).distance(pt_v) < (11.0 + ln.width * 0.5 + 6.1)
                            for lid_ln, ln in doc.lines.items() if not str(lid_ln).startswith("__RESERVE_ESCAPE_") and not same_net(ln.net_name)
                        ):
                            continue
                        router_25._spatial_rev = (-1, -1, -1, -1)
                        tie_lv = router_25.route_two_points(mcu_vdd_net, (tip_x, tip_y), upad.layer_id, (vx_l, vy_l), upad.layer_id, trace_width_mil=5.6, allow_vias=False)
                        if tie_lv.get("routed"):
                            _with_stem(tie_lv, tip_x, tip_y)
                            tie_lv["vias"] = list(tie_lv.get("vias") or []) + [{"net": mcu_vdd_net, "x": vx_l, "y": vy_l, "hole_mil": 12.0, "diameter_mil": 22.0}]
                            lids_c, vids_c = commit_fn(doc, patcher, tie_lv)
                            tie_lv["line_ids"], tie_lv["via_ids"] = lids_c, vids_c
                            connected_anchors.append((vx_l, vy_l, 12))
                            return tie_lv
            # 2) Try routing to nearest plane-connected same-net anchor
            cand_vas = sorted(connected_anchors, key=lambda a: math.hypot(a[0] - tip_x, a[1] - tip_y) + (0.0 if a[2] in (12, upad.layer_id) else 35.0))[:6]
            for va_x, va_y, va_l in cand_vas:
                if math.hypot(va_x - upad.center_x, va_y - upad.center_y) < 1.0 and va_l == upad.layer_id:
                    continue
                router_25._spatial_rev = (-1, -1, -1, -1)
                tie_r = router_25.route_two_points(mcu_vdd_net, (tip_x, tip_y), upad.layer_id, (va_x, va_y), va_l, trace_width_mil=5.6, allow_vias=True)
                if tie_r.get("routed"):
                    _with_stem(tie_r, tip_x, tip_y)
                    lids_c, vids_c = commit_fn(doc, patcher, tie_r)
                    tie_r["line_ids"], tie_r["via_ids"] = lids_c, vids_c
                    connected_anchors.append((upad.center_x, upad.center_y, upad.layer_id))
                    return tie_r
        return None

    unconn_after: list[str] = []
    for upid in deferred_vdd_pad_ids:
        upad = doc.pads.get(upid)
        if upad is None or upad.layer_id == 12 or (upid not in force_set and _pad_has_explicit_copper_tie(doc, upad, pad_to_geom_fn)):
            if upad is not None and upad.layer_id == 12:
                connected_anchors.append((upad.center_x, upad.center_y, 12))
            elif upad is not None and upid not in force_set:
                connected_anchors.append((upad.center_x, upad.center_y, upad.layer_id))
            continue
        tied_route = _attempt_tie(upad)
        if tied_route is None and reroute_fn is not None and rip_up_fn is not None:
            pt_u = Point(upad.center_x, upad.center_y)
            locked_s, prot_lids = (diff_locked_nets or set()), (locked_line_ids or set())
            prot_nets = {ln.net_name for lid, ln in doc.lines.items() if lid in prot_lids and ln.net_name}
            net_d: dict[str, float] = {}
            for lid_b, ln_b in doc.lines.items():
                nb = (ln_b.net_name or "").strip()
                if not nb or str(lid_b).startswith("__RESERVE_ESCAPE_") or nb in locked_s or nb in prot_nets or same_net(nb) or is_ground_net_name(nb): continue
                d_l = LineString([(ln_b.start_x, ln_b.start_y), (ln_b.end_x, ln_b.end_y)]).distance(pt_u)
                if d_l <= 58.0 and d_l < net_d.get(nb, 999.0): net_d[nb] = d_l
            for vv_b in doc.vias.values():
                nb = (vv_b.net_name or "").strip()
                if not nb or nb in locked_s or nb in prot_nets or same_net(nb) or is_ground_net_name(nb): continue
                d_v = Point(vv_b.center_x, vv_b.center_y).distance(pt_u)
                if d_v <= 58.0 and d_v < net_d.get(nb, 999.0): net_d[nb] = d_v
            cand_blks = [bn for bn, _ in sorted(net_d.items(), key=lambda kv: (sum(1 for l in doc.lines.values() if l.net_name == kv[0]) > 4, kv[1]))[:4]]
            blk_subsets = [[b] for b in cand_blks] + ([cand_blks[:2]] if len(cand_blks) >= 2 else []) + ([cand_blks[:3]] if len(cand_blks) >= 3 else [])
            for blks in blk_subsets:
                snap_b = {
                    bn: {
                        "segments": [{"net": bn, "layer": int(ln.layer_id), "start_x": float(ln.start_x), "start_y": float(ln.start_y), "end_x": float(ln.end_x), "end_y": float(ln.end_y), "width_mil": float(ln.width)} for ln in doc.lines.values() if ln.net_name == bn],
                        "vias": [{"net": bn, "x": float(vv.center_x), "y": float(vv.center_y), "hole_mil": float(vv.hole_diameter), "diameter_mil": float(vv.via_diameter)} for vv in doc.vias.values() if vv.net_name == bn],
                        "line_ids": [lid for lid, ln in doc.lines.items() if ln.net_name == bn],
                        "via_ids": [vid for vid, vv in doc.vias.items() if vv.net_name == bn],
                    } for bn in blks
                }
                for bn, sbr in snap_b.items():
                    rip_up_fn(doc, patcher, sbr)
                    if newly_committed is not None: newly_committed.pop(bn, None)
                    if routed_nets is not None and bn in routed_nets: routed_nets.remove(bn)
                tied_route = _attempt_tie(upad)
                trial_b: dict[str, dict[str, Any]] = {}
                all_b_ok = tied_route is not None
                if all_b_ok:
                    for bn in blks:
                        rrb = reroute_fn(bn)
                        if rrb.get("routed"): trial_b[bn] = rrb
                        else: rip_up_fn(doc, patcher, rrb); all_b_ok = False; break
                if all_b_ok:
                    for bn, rrb in trial_b.items():
                        if newly_committed is not None: newly_committed[bn] = rrb
                        if routed_nets is not None and bn not in routed_nets: routed_nets.append(bn)
                    break
                for rrb in trial_b.values(): rip_up_fn(doc, patcher, rrb)
                if tied_route is not None: rip_up_fn(doc, patcher, tied_route); tied_route = None
                for bn, sbr in snap_b.items():
                    lids_r, vids_r = commit_fn(doc, patcher, sbr)
                    sbr["line_ids"], sbr["via_ids"] = lids_r, vids_r
                    if newly_committed is not None: newly_committed[bn] = sbr
                    if routed_nets is not None and bn not in routed_nets: routed_nets.append(bn)
        if tied_route is None:
            unconn_after.append(upid)
    return unconn_after
