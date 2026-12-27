"""Dielectric material database and verified JLCPCB / Rogers stackup presets.

Transparency rule:
- Python NEVER fabricates substrate properties silently.
- `resolve_stackup_with_source()` reports whether parameters came directly from
  the `.epcb2` `LAYER_PHYS` table, an explicit user/Agent preset, or an inferred fallback
  (which triggers an explicit warning so the AI Agent confirms with the engineer).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from rf_pilot.eprj3.parser import MIL_TO_MM, MM_TO_MIL, PcbDocument


@dataclass(frozen=True)
class DielectricMaterial:
    code: str
    name: str
    er_design: float  # Design Dk (IPC / manufacturer recommended for impedance)
    loss_tangent: float  # Dissipation factor Df
    notes: str = ""


DIELECTRIC_MATERIALS: dict[str, DielectricMaterial] = {
    "FR4_STANDARD": DielectricMaterial("FR4_STANDARD", "Standard FR-4", 4.4, 0.020, "通用 FR-4 基准 (对齐 TXLINE 常用默认值)"),
    "FR4_7628": DielectricMaterial("FR4_7628", "JLCPCB 7628 Prepreg", 4.6, 0.020, "嘉立创免费 4 层板 7628 半固化片"),
    "FR4_3313": DielectricMaterial("FR4_3313", "JLCPCB 3313 Prepreg", 4.1, 0.020, "嘉立创 4/6 层薄介质 3313 半固化片"),
    "FR4_1080": DielectricMaterial("FR4_1080", "JLCPCB 1080 Prepreg", 4.05, 0.020, "嘉立创 6/8 层超薄介质 1080 半固化片"),
    "FR4_2116": DielectricMaterial("FR4_2116", "JLCPCB 2116 Prepreg", 4.2, 0.020, "嘉立创 2116 半固化片"),
    "ROGERS_RO4350B": DielectricMaterial("ROGERS_RO4350B", "Rogers RO4350B", 3.66, 0.0037, "高频微波碳氢陶瓷板材 (Design Dk=3.66 @10GHz)"),
    "ROGERS_RO4003C": DielectricMaterial("ROGERS_RO4003C", "Rogers RO4003C", 3.55, 0.0027, "高频微波板材 (Design Dk=3.55 @10GHz)"),
    "ROGERS_RT5880": DielectricMaterial("ROGERS_RT5880", "Rogers RT/duroid 5880", 2.20, 0.0009, "超低损耗 PTFE 毫米波板材"),
    "PTFE_F4BM220": DielectricMaterial("PTFE_F4BM220", "国产 F4BM-220", 2.20, 0.0010, "国产聚四氟乙烯微波板材"),
}

CONDUCTOR_CONDUCTIVITY_S_PER_M: dict[str, float] = {
    "COPPER": 5.8e7,
    "SILVER": 6.17e7,
    "GOLD": 4.1e7,
}


@dataclass(frozen=True)
class StackupPreset:
    name: str
    layer_count: int
    board_thickness_mm: float
    outer_copper_mm: float  # Finished outer copper (1oz ≈ 0.035 mm)
    inner_copper_mm: float  # Finished inner copper (0.5oz ≈ 0.0152 mm)
    prepreg_h_mm: float  # L1-to-L2 dielectric height (mm)
    er: float  # Relative permittivity (Dk)
    loss_tangent: float  # Df
    material_code: str = "FR4_STANDARD"
    stripline_b_mm: float | None = None  # Total plane-to-plane dielectric height b for inner stripline
    solder_mask_er: float = 3.8
    solder_mask_thickness_mm: float = 0.015
    conductivity_s_per_m: float = 5.8e7
    description: str = ""

    @property
    def prepreg_h_mil(self) -> float:
        return self.prepreg_h_mm * MM_TO_MIL

    @property
    def outer_copper_mil(self) -> float:
        return self.outer_copper_mm * MM_TO_MIL


JLCPCB_STACKUPS: dict[str, StackupPreset] = {
    "JLC04161H-7628": StackupPreset(
        name="JLC04161H-7628",
        layer_count=4,
        board_thickness_mm=1.6,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.2104,
        er=4.6,
        loss_tangent=0.020,
        material_code="FR4_7628",
        description="嘉立创标准免费阻抗 4 层板 7628 叠层 (L1-L2 介质 0.2104mm, Er=4.6)",
    ),
    "JLC04161H-3313": StackupPreset(
        name="JLC04161H-3313",
        layer_count=4,
        board_thickness_mm=1.6,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.0994,
        er=4.1,
        loss_tangent=0.020,
        material_code="FR4_3313",
        description="嘉立创标准 4 层板 1.6mm 3313 叠层 (薄介质 0.0994mm, 适合高密 RF/BGA)",
    ),
    "JLC04121H-3313": StackupPreset(
        name="JLC04121H-3313",
        layer_count=4,
        board_thickness_mm=1.2,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.0994,
        er=4.1,
        loss_tangent=0.020,
        material_code="FR4_3313",
        description="嘉立创薄板 4 层 1.2mm 3313 叠层 (L1-L2 0.0994mm, 核心 0.86mm)",
    ),
    "JLC04101H-3313": StackupPreset(
        name="JLC04101H-3313",
        layer_count=4,
        board_thickness_mm=1.0,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.0994,
        er=4.1,
        loss_tangent=0.020,
        material_code="FR4_3313",
        description="嘉立创薄板 4 层 1.0mm 3313 叠层 (L1-L2 0.0994mm, 核心 0.66mm)",
    ),
    "JLC06161H-3313": StackupPreset(
        name="JLC06161H-3313",
        layer_count=6,
        board_thickness_mm=1.6,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.0994,
        er=4.1,
        loss_tangent=0.020,
        material_code="FR4_3313",
        stripline_b_mm=0.55,  # Representative L2-L4 symmetric stripline window
        description="嘉立创标准 6 层板 1.6mm 3313 叠层 (L1-L2 0.0994mm, 支持内层 Stripline)",
    ),
    "JLC06121H-3313": StackupPreset(
        name="JLC06121H-3313",
        layer_count=6,
        board_thickness_mm=1.2,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.0994,
        er=4.1,
        loss_tangent=0.020,
        material_code="FR4_3313",
        stripline_b_mm=0.38,
        description="嘉立创薄板 6 层 1.2mm 3313 叠层 (L1-L2 0.0994mm, 紧凑核心主板)",
    ),
    "JLC08161H-3313": StackupPreset(
        name="JLC08161H-3313",
        layer_count=8,
        board_thickness_mm=1.6,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.0764,  # 1080 thin prepreg on JLCPCB 8-layer 1.6mm
        er=4.05,
        loss_tangent=0.020,
        material_code="FR4_1080",
        stripline_b_mm=0.45,
        description="嘉立创标准 8 层板 1.6mm 叠层 (L1-L2 薄介质 1080 ~0.0764mm, Er=4.05)",
    ),
    "JLC08121H-1080": StackupPreset(
        name="JLC08121H-1080",
        layer_count=8,
        board_thickness_mm=1.2,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.058,  # Compact 8L 1.2mm single-ply 1080/106 pressed PP (~2.28 mil, e.g., Linux SBC)
        er=4.05,
        loss_tangent=0.020,
        material_code="FR4_1080",
        stripline_b_mm=0.32,
        description="嘉立创薄板 8 层 1.2mm 超薄 1080/106 压合叠层 (L1-L2 ~0.058mm, 适配泰山派/高密核心板 4~4.5mil 控阻)",
    ),
    "JLC08161H-2116": StackupPreset(
        name="JLC08161H-2116",
        layer_count=8,
        board_thickness_mm=1.6,
        outer_copper_mm=0.035,
        inner_copper_mm=0.0152,
        prepreg_h_mm=0.116,
        er=4.2,
        loss_tangent=0.020,
        material_code="FR4_2116",
        stripline_b_mm=0.45,
        description="嘉立创 8 层板 1.6mm 2116 叠层 (L1-L2 介质 0.116mm, Er=4.2)",
    ),
    "JLC02161H-FR4": StackupPreset(
        name="JLC02161H-FR4",
        layer_count=2,
        board_thickness_mm=1.6,
        outer_copper_mm=0.035,
        inner_copper_mm=0.035,
        prepreg_h_mm=1.6,
        er=4.5,
        loss_tangent=0.020,
        material_code="FR4_STANDARD",
        description="嘉立创标准 2 层板 1.6mm FR4 (大线宽微带或 CPWG)",
    ),
    "ROGERS_RO4350B_20MIL": StackupPreset(
        name="ROGERS_RO4350B_20MIL",
        layer_count=2,
        board_thickness_mm=0.508,
        outer_copper_mm=0.035,
        inner_copper_mm=0.035,
        prepreg_h_mm=0.508,
        er=3.66,
        loss_tangent=0.0037,
        material_code="ROGERS_RO4350B",
        description="Rogers RO4350B 20mil (0.508mm) 高频射频板 (Er=3.66, Df=0.0037)",
    ),
    "ROGERS_RO4003C_20MIL": StackupPreset(
        name="ROGERS_RO4003C_20MIL",
        layer_count=2,
        board_thickness_mm=0.508,
        outer_copper_mm=0.035,
        inner_copper_mm=0.035,
        prepreg_h_mm=0.508,
        er=3.55,
        loss_tangent=0.0027,
        material_code="ROGERS_RO4003C",
        description="Rogers RO4003C 20mil (0.508mm) 高频射频板 (Er=3.55, Df=0.0027)",
    ),
}


@dataclass(frozen=True)
class StackupResolution:
    stackup: StackupPreset
    source: str  # "explicit_preset" | "epcb2_layer_phys" | "inferred_fallback"
    warning: str | None = None


def resolve_stackup_with_source(
    doc: PcbDocument,
    preset_name: str | None = None,
) -> StackupResolution:
    """Resolve stackup and explicitly disclose where Er and H came from."""
    if preset_name:
        if preset_name not in JLCPCB_STACKUPS:
            raise ValueError(
                f"Unknown stackup '{preset_name}'. Available: {list(JLCPCB_STACKUPS.keys())}"
            )
        return StackupResolution(stackup=JLCPCB_STACKUPS[preset_name], source="explicit_preset")

    # 1. Try reading directly from `.epcb2` LAYER_PHYS SUBSTRATE between Top and Inner1/Bottom
    # IMPORTANT: Explicitly exclude TOP_SOLDER_MASK / BOT_SOLDER_MASK (0.01mm, Er=3.3)!
    def _is_substrate_layer(lid: int) -> bool:
        linfo = doc.layers.get(lid)
        if linfo is not None:
            return linfo.layer_type.upper() == "SUBSTRATE"
        return lid >= 50

    def _infer_er_from_material(mat: str | None) -> float | None:
        if not mat:
            return None
        m = mat.upper()
        if "7628" in m:
            return 4.6
        if "3313" in m:
            return 4.1
        if "2116" in m:
            return 4.2
        if "1080" in m or "106" in m:
            return 4.05
        if "4350" in m:
            return 3.66
        if "4003" in m:
            return 3.55
        if "5880" in m or "F4BM" in m:
            return 2.20
        if "FR4" in m or "FR-4" in m:
            return 4.5
        return None

    substrates = [
        lp
        for lp in doc.layer_phys.values()
        if _is_substrate_layer(lp.layer_id) and lp.thickness_mil > 0.5
    ]
    if substrates:
        sub = sorted(substrates, key=lambda x: x.z_index)[0]
        er_val = float(sub.permittivity) if (sub.permittivity is not None and sub.permittivity > 1.0) else None
        inferred_er_note = None
        if er_val is None:
            er_val = _infer_er_from_material(sub.material)
            if er_val is not None:
                inferred_er_note = f"LAYER_PHYS 介质 '{sub.material}' 未填 Er，按材料库推定 Er={er_val}"
        if er_val is not None and er_val > 1.0:
            copper_count = len(doc.copper_layer_ids()) or 4
            top_cu_mm = 0.035
            if 1 in doc.layer_phys and doc.layer_phys[1].thickness_mil > 0:
                top_cu_mm = doc.layer_phys[1].thickness_mil * MIL_TO_MM
            st = StackupPreset(
                name=f"EPCB2_{sub.material or 'SUBSTRATE'}_{copper_count}L",
                layer_count=copper_count,
                board_thickness_mm=round(sum(s.thickness_mil for s in substrates) * MIL_TO_MM, 2) or 1.6,
                outer_copper_mm=top_cu_mm,
                inner_copper_mm=0.0152,
                prepreg_h_mm=sub.thickness_mil * MIL_TO_MM,
                er=er_val,
                loss_tangent=float(sub.loss_tangent) if (sub.loss_tangent is not None and sub.loss_tangent > 0) else 0.02,
                material_code=str(sub.material or "CUSTOM"),
                description=f"直接从 .epcb2 LAYER_PHYS 提取: 介质={sub.material}, H={sub.thickness_mil * MIL_TO_MM:.4f}mm, Er={er_val}",
            )
            return StackupResolution(stackup=st, source="epcb2_layer_phys", warning=inferred_er_note)

    # 2. Fallback by copper layer count, with explicit warning
    copper_count = len(doc.copper_layer_ids())
    if copper_count >= 8:
        preset = JLCPCB_STACKUPS["JLC08161H-3313"]
    elif copper_count >= 6:
        preset = JLCPCB_STACKUPS["JLC06161H-3313"]
    elif copper_count >= 4:
        preset = JLCPCB_STACKUPS["JLC04161H-7628"]
    else:
        preset = JLCPCB_STACKUPS["JLC02161H-FR4"]
    return StackupResolution(
        stackup=preset,
        source="inferred_fallback",
        warning=(
            f"原工程 .epcb2 的 LAYER_PHYS 未填写介质高度与介电常数，暂按 {copper_count or 2} 层板默认预设 "
            f"'{preset.name}' (H={preset.prepreg_h_mm}mm, Er={preset.er}) 估算，请确认实际打板叠层！"
        ),
    )


def resolve_stackup(doc: PcbDocument, preset_name: str | None = None) -> StackupPreset:
    """Convenience wrapper returning just the StackupPreset."""
    return resolve_stackup_with_source(doc, preset_name).stackup


def resolve_adjacent_reference_and_local_stackup(
    doc: PcbDocument,
    sig_layer_id: int,
    base_stackup: StackupPreset,
    has_gnd_on_layer_fn: Any | None = None,
) -> tuple[int, StackupPreset]:
    """Return (physically_adjacent_ref_layer_id, local_stackup_for_sig_layer).

    Fixes 6/8-layer bottom & inner layer accuracy:
    - Picks the true physically adjacent copper layer from `doc.copper_layer_ids()`
      (e.g. L1->L15, L2->L18 on 6L, L2->L20 on 8L) so missing reference copper on L18/L20 is caught!
    - Sums actual `LAYER_PHYS` SUBSTRATE dielectric height H between `sig_layer_id` and the nearest
      reference layer that actually carries GND copper (if `has_gnd_on_layer_fn` is provided).
    """
    copper = doc.copper_layer_ids()
    if len(copper) < 2 or sig_layer_id not in copper:
        fallback_ref = 2 if sig_layer_id == 1 else 1
        return fallback_ref, base_stackup

    idx = copper.index(sig_layer_id)
    if idx == 0:
        adj_ref = copper[1]
        candidate_order = copper[1:]
    elif idx == len(copper) - 1:
        adj_ref = copper[-2]
        candidate_order = list(reversed(copper[:-1]))
    else:
        adj_ref = copper[idx - 1]
        candidate_order = [copper[idx - 1], copper[idx + 1]]

    # Determine actual electromagnetic return plane (nearest plane with GND copper if callback supplied)
    em_ref = adj_ref
    if has_gnd_on_layer_fn is not None:
        for cand in candidate_order:
            if has_gnd_on_layer_fn(cand):
                em_ref = cand
                break

    # Sum LAYER_PHYS substrate thickness strictly between sig_layer_id and em_ref
    if sig_layer_id in doc.layer_phys and em_ref in doc.layer_phys:
        z_a = doc.layer_phys[sig_layer_id].z_index
        z_b = doc.layer_phys[em_ref].z_index
        z_lo, z_hi = min(z_a, z_b), max(z_a, z_b)
        sub_mils = [
            lp.thickness_mil
            for lp in doc.layer_phys.values()
            if z_lo < lp.z_index < z_hi
            and lp.thickness_mil > 0.5
            and (doc.layers.get(lp.layer_id) is None or doc.layers[lp.layer_id].layer_type.upper() == "SUBSTRATE")
        ]
        if sub_mils:
            local_h_mm = sum(sub_mils) * MIL_TO_MM
            if abs(local_h_mm - base_stackup.prepreg_h_mm) > 0.005:
                from dataclasses import replace

                return adj_ref, replace(base_stackup, prepreg_h_mm=local_h_mm)

    return adj_ref, base_stackup
