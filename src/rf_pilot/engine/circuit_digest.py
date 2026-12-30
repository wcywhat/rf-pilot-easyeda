"""Structured Whole-Board Circuit Topology Digest (`extract_circuit_digest`).

Distills tens of thousands of raw PCB coordinate records into a compact, zero-noise,
human- and LLM-readable circuit netlist digest:
- Power tree (sources, switches/bridges, LDO/DC-DC specs & dropout, loads, capacitor arrays)
- Active ICs & modules (official LCSC voltage/current ratings + pin-by-pin wiring & attached passives)
- RF signal chains (with cascaded ABCD 50Ω matching analysis) & differential pairs
- Key interfaces & clocks (USB/Type-C CC resistors, I2C pull-ups, UART, crystals, LEDs)
- Compact R / L / C passive BOM with parsed SI values
"""

from __future__ import annotations

from collections import Counter
from typing import Any

from rf_pilot.eprj3.parser import PcbDocument
from rf_pilot.physics.stackups import resolve_stackup_with_source
from .grounding_si import classify_grounding_topology
from .pi_emc import _is_gnd_net, _is_power_net
from .rf_chain import _build_comp_net_maps, _extract_device_name, discover_rf_chains
from .review_packet import build_design_review_packet
from .sch_pcb_parity import audit_sch_pcb_parity, resolve_parity_sch_docs
from .sch_semantic_graph import build_cross_page_schematic_graph
from .rlc_audit import (
    _infer_nominal_rail_voltage,
    audit_rf_net_rlc,
    classify_component_role,
    format_capacitance,
    format_inductance,
    format_resistance,
    is_component_dnp,
    parse_capacitance_farad,
    parse_capacitor_voltage_rating,
    parse_inductance_henry,
    parse_resistance_ohm,
)


_SPEC_KEYS = (
    "LCSC Part Name",
    "Supplier Part",
    "Manufacturer Part",
    "Voltage - Supply",
    "Voltage-Supply(Max)",
    "Voltage Rating",
    "Output Voltage",
    "Output Current",
    "Voltage Dropout",
    "Power(Watts)",
    "Tolerance",
    "Temperature Coefficient",
)


def extract_circuit_digest(
    doc: PcbDocument,
    *,
    include_review_packet: bool = True,
) -> dict[str, Any]:
    """Generate a compact, token-efficient whole-board circuit connectivity & R/L/C parameter digest."""
    comp_pins, net_to_comps = _build_comp_net_maps(doc)
    roles = {cid: classify_component_role(doc, cid, comp_pins) for cid in doc.components}
    role_counts = Counter(roles.values())

    # Format passive value summary for every passive component
    passive_label: dict[str, str] = {}
    passives_table: list[dict[str, Any]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        role = roles[cid]
        if role not in ("resistor", "capacitor", "inductor", "ferrite_bead"):
            continue
        des = comp.designator or cid
        pmap = comp_pins.get(cid, {})
        nets = [n for n in pmap.values() if n]
        dnp = is_component_dnp(comp)
        val_fmt = "DNP/NC" if dnp else str(comp.attrs.get("Value") or "").strip()
        val_si: float | None = None
        if not dnp and role == "resistor":
            rv = parse_resistance_ohm(comp)
            if rv is not None:
                val_si = rv
                val_fmt = format_resistance(rv)
        elif not dnp and role == "capacitor":
            cv = parse_capacitance_farad(comp)
            if cv is not None:
                val_si = cv
                val_fmt = format_capacitance(cv)
        elif not dnp and role == "inductor":
            lv = parse_inductance_henry(comp)
            if lv is not None:
                val_si = lv
                val_fmt = format_inductance(lv)

        if not val_fmt or val_fmt.startswith("={"):
            val_fmt = str(comp.attrs.get("LCSC Part Name") or _extract_device_name(comp) or "?")
        passive_label[cid] = f"{des}({val_fmt})"
        rating = (
            comp.attrs.get("Voltage Rating")
            or comp.attrs.get("Power(Watts)")
            or comp.attrs.get("Tolerance")
            or ""
        )
        if not rating and role == "capacitor" and not dnp:
            v_rat = parse_capacitor_voltage_rating(comp)
            if v_rat is not None:
                rating = f"{v_rat:g}V"
        passives_table.append(
            {
                "designator": des,
                "role": role,
                "dnp": dnp,
                "value": val_fmt,
                "value_si": val_si,
                "rating": str(rating),
                "nets": nets,
            }
        )

    def _attached_passives_on_net(net_name: str, exclude_cid: str) -> list[str]:
        if not net_name or _is_gnd_net(net_name) or _is_power_net(net_name):
            return []
        desc_list: list[str] = []
        for ocid in sorted(net_to_comps.get(net_name, set())):
            if ocid == exclude_cid or ocid not in passive_label:
                continue
            onets = [n for n in comp_pins.get(ocid, {}).values() if n and n != net_name]
            other = onets[0] if onets else ""
            desc_list.append(f"{passive_label[ocid]}->{other}" if other else passive_label[ocid])
        return desc_list[:6]

    # 1. Power Tree Summary (backed by true driver/load classification when review_packet is built)
    all_nets = sorted({n for pmap in comp_pins.values() for n in pmap.values() if n})
    review_packet = build_design_review_packet(doc) if include_review_packet else None
    loops_by_rail = {
        lp["rail"]: lp
        for lp in ((review_packet or {}).get("power_and_analog_loops") or [])
    }
    power_tree: list[dict[str, Any]] = []
    for net_name in all_nets:
        if not _is_power_net(net_name):
            continue
        cids = sorted(net_to_comps.get(net_name, set()))
        sources_regs: list[str] = []
        ic_loads: list[str] = []
        caps: list[str] = []
        bridges_and_others: list[str] = []
        ext_headers: list[str] = []
        loop_info = loops_by_rail.get(net_name)
        for cid in cids:
            comp = doc.components.get(cid)
            if comp is None:
                continue
            des = comp.designator or cid
            dev = _extract_device_name(comp)
            r = roles[cid]
            if r == "capacitor":
                caps.append(passive_label.get(cid, des))
            elif r in ("switch", "inductor", "ferrite_bead", "resistor", "diode", "tvs_esd"):
                bridges_and_others.append(passive_label.get(cid, f"{des}({r}:{dev})"))
            elif loop_info is None:
                if r in ("ldo", "dcdc"):
                    v_sup = comp.attrs.get("Voltage - Supply") or ""
                    v_out = comp.attrs.get("Output Voltage") or ""
                    v_drp = comp.attrs.get("Voltage Dropout") or ""
                    spec_bits = ", ".join(
                        s
                        for s in (
                            f"Vin_max={v_sup}" if v_sup else "",
                            f"Vout={v_out}" if v_out else "",
                            f"Vdrop={v_drp}" if v_drp else "",
                        )
                        if s
                    )
                    sources_regs.append(f"{des}({dev}{': ' + spec_bits if spec_bits else ''})")
                elif r == "connector":
                    sources_regs.append(f"{des}({dev})")
                elif r == "ic":
                    ic_loads.append(f"{des}({dev})")

        if loop_info is not None:
            sources_regs = [d["label"] for d in loop_info.get("drivers") or []]
            ic_loads = [l["label"] for l in loop_info.get("ic_loads") or []]
            ext_headers = list(loop_info.get("external_headers") or [])

        entry_pt: dict[str, Any] = {
            "rail": net_name,
            "nominal_v": _infer_nominal_rail_voltage(net_name),
            "sources_and_regulators": sources_regs,
            "ic_loads": ic_loads,
            "decoupling_and_bulk_caps": caps[:16],
            "switches_inductors_and_passives": bridges_and_others[:12],
        }
        if ext_headers:
            entry_pt["external_headers"] = ext_headers
        power_tree.append(entry_pt)

    # 2. Active ICs, LDOs, DC-DCs & Wireless Modules
    active_components: list[dict[str, Any]] = []
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        role = roles[cid]
        if role not in ("ic", "ldo", "dcdc"):
            continue
        des = comp.designator or cid
        dev = _extract_device_name(comp)
        specs = {
            k: str(comp.attrs[k])
            for k in _SPEC_KEYS
            if k in comp.attrs and comp.attrs[k] not in (None, "") and not str(comp.attrs[k]).startswith("={")
        }
        pmeta = doc.component_pin_meta.get(cid, {})
        pmap = comp_pins.get(cid, {})
        all_pnums = sorted(set(pmeta.keys()) | set(pmap.keys()), key=lambda s: (len(s), s))
        pin_entries: list[dict[str, Any]] = []
        for pn in all_pnums:
            net_v = pmap.get(pn) or pmeta.get(pn, {}).get("net", "")
            pname = pmeta.get(pn, {}).get("name", "")
            entry: dict[str, Any] = {"pin": pn, "name": pname, "net": net_v}
            att = _attached_passives_on_net(net_v, exclude_cid=cid)
            if att:
                entry["attached_passives"] = att
            pin_entries.append(entry)
        active_components.append(
            {
                "designator": des,
                "role": role,
                "part_name": dev,
                "specs": specs,
                "pins": pin_entries,
            }
        )

    # 3. RF Signal Chains (with ABCD Matching Summary)
    rf_chains_raw = discover_rf_chains(doc, max_hops=6)
    rf_chains_enriched: list[dict[str, Any]] = []
    for ch in rf_chains_raw.get("chains") or []:
        ch_copy = dict(ch)
        if ch.get("chain_category") == "rf_high_freq":
            ch_nets = {
                str(it.get("net_name") or "") if isinstance(it, dict) else str(it or "")
                for it in (ch.get("nets") or [])
            }
            _, abcd_info = audit_rf_net_rlc(doc, ch_nets, freq_ghz=2.45)
            if abcd_info:
                ch_copy["abcd_50r_matching"] = abcd_info
        rf_chains_enriched.append(ch_copy)

    # 4. Interfaces, Crystals & LEDs Summary
    interfaces: dict[str, Any] = {"connectors": [], "crystals": [], "leds": []}
    for cid, comp in sorted(doc.components.items(), key=lambda kv: kv[1].designator or kv[0]):
        role = roles[cid]
        des = comp.designator or cid
        dev = _extract_device_name(comp)
        pmap = comp_pins.get(cid, {})
        pmeta = doc.component_pin_meta.get(cid, {})
        if role == "connector":
            pins_compact = []
            for pn, nv in sorted(pmap.items()):
                if not nv:
                    continue
                pname = pmeta.get(pn, {}).get("name", "")
                att = _attached_passives_on_net(nv, exclude_cid=cid)
                pins_compact.append(
                    {"pin": pn, "name": pname, "net": nv, **({"attached_passives": att} if att else {})}
                )
            interfaces["connectors"].append({"designator": des, "part_name": dev, "connected_pins": pins_compact[:24]})
        elif role == "crystal":
            xtal_nets = sorted({n for n in pmap.values() if n and not _is_gnd_net(n)})
            interfaces["crystals"].append(
                {
                    "designator": des,
                    "part_name": dev,
                    "nets": xtal_nets,
                    "load_passives": [p for xn in xtal_nets for p in _attached_passives_on_net(xn, exclude_cid=cid)],
                }
            )
        elif role == "led":
            lnets = [n for n in pmap.values() if n]
            interfaces["leds"].append(
                {
                    "designator": des,
                    "part_name": dev,
                    "nets": lnets,
                    "series_passives": [p for ln in lnets for p in _attached_passives_on_net(ln, exclude_cid=cid)],
                }
            )

    stackup_res = resolve_stackup_with_source(doc, preset_name=None)
    project_name = (
        doc.source_path.parent.parent.name if doc.source_path.parent.name == "pcb" else doc.source_path.stem
    )
    _, shared_sch_docs, _ = resolve_parity_sch_docs(doc)
    parity_res = audit_sch_pcb_parity(doc, sch_docs=shared_sch_docs)
    if parity_res.get("available"):
        sch_graph = build_cross_page_schematic_graph(doc, sch_docs=shared_sch_docs)
        schematic_summary: dict[str, Any] = {
            "available": True,
            "source_mode": sch_graph.source_mode,
            "sch_file_count": sch_graph.sch_file_count,
            "page_count": sch_graph.page_count,
            "device_count": len(sch_graph.devices),
            "net_count": len(sch_graph.nets),
            "cross_page_nets_bridged": list(sch_graph.cross_page_nets_bridged),
        }
    else:
        schematic_summary = {"available": False, "status": parity_res.get("status", "no_schematic")}

    result: dict[str, Any] = {
        "board_overview": {
            "project_name": project_name,
            "copper_layers": doc.copper_layer_ids(),
            "total_components": len(doc.components),
            "total_expanded_pads": len(doc.pads),
            "total_nets": len(all_nets),
            "component_roles": dict(role_counts),
            "stackup": {
                "name": stackup_res.stackup.name,
                "source": stackup_res.source,
                "er": stackup_res.stackup.er,
                "prepreg_h_mm": stackup_res.stackup.prepreg_h_mm,
            },
        },
        "grounding_architecture": classify_grounding_topology(doc),
        "schematic_summary": schematic_summary,
        "sch_pcb_parity": {
            "available": parity_res["available"],
            "status": parity_res["status"],
            "sch_file_count": parity_res["sch_file_count"],
            "page_count": parity_res["page_count"],
            "checked_component_count": parity_res["checked_component_count"],
            "checked_pin_count": parity_res["checked_pin_count"],
            "mismatch_count": parity_res["mismatch_count"],
            "mismatches": parity_res["mismatches"],
            "ic_and_connector_summary": parity_res["ic_and_connector_summary"],
        },
        "power_tree": power_tree,
        "active_components": active_components,
        "rf_chains": rf_chains_enriched,
        "interfaces_clocks_and_leds": interfaces,
        "passives_bom": passives_table,
    }
    if review_packet is not None:
        result["review_packet"] = review_packet
    return result
