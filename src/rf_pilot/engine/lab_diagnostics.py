"""Bench Measurement & Lab Symptom Root-Cause Diagnostics (`diagnose_lab_symptom`).

Bridges physical lab measurements back to EasyEDA PCB/schematic designators, nets, and
`plan_board_reshape`-compatible ECO proposals for BOTH multimodal and pure-text LLM hosts:
1. Pure-Python Touchstone v1.0/v1.1 `.s1p`/`.s2p` parser & RF mismatch / detuning analyzer (`parse_touchstone`).
2. Robust oscilloscope CSV waveform parser (`parse_scope_csv`) detecting clipping, crossover
   deadband plateaus, ripple, overshoot, and post-edge damped ringing.
3. Zero-API Pillow + NumPy waveform image heuristic analyzer (`analyze_waveform_image`) with
   strict anti-hallucination scale honesty (`needs_scale_confirmation` when scales are uncalibrated).
4. Board-linked root-cause attribution (`diagnose_lab_symptom`) correlating VNA/scope/image/text
   evidence against `extract_circuit_digest` (and optional `pitfall_memory`).
"""

from __future__ import annotations

import cmath
import csv
import json
import logging
import math
import re
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from rf_pilot.eprj3.parser import PcbDocument, find_epcb2_files, parse_epcb2
from .circuit_digest import extract_circuit_digest

logger = logging.getLogger(__name__)

_FREQ_MULT = {"HZ": 1.0, "KHZ": 1e3, "MHZ": 1e6, "GHZ": 1e9}
_TIME_UNIT_MULT = {
    "s": 1.0, "sec": 1.0, "second": 1.0, "seconds": 1.0,
    "ms": 1e-3, "us": 1e-6, "μs": 1e-6, "ns": 1e-9, "ps": 1e-12,
}
_VOLT_UNIT_MULT = {"v": 1.0, "volt": 1.0, "volts": 1.0, "mv": 1e-3, "uv": 1e-6, "μv": 1e-6}
_CLASS_B_OPAMP_KEYS = ("LM321", "LM358", "LM324", "LM2904", "LM2902", "HA17358")
_OPAMP_KEYS = (
    "LM321", "LM358", "LM324", "LM2904", "TL972", "TL072", "TL082", "NE5532",
    "OPA", "TLV9", "TLV2", "MCP60", "AD80", "AD86", "INA", "运算放大器", "OPAMP",
)
_RF_MODULE_KEYS = ("ESP32", "ESP8266", "SX12", "NRF52", "NRF53", "CC1101", "CC25", "SI44", "AP62", "RTL87", "WIFI", "LORA", "BLE", "ANT")
_LDO_THERMAL_KEYS = ("LM317", "AMS1117", "LM1117", "LD1117", "7805", "78L05", "LM78", "ME6211", "XC6206", "RT9013")


# ---------------------------------------------------------------------------
# 1. Pure-Python Touchstone (.s1p / .s2p) Parser & RF Metrics
# ---------------------------------------------------------------------------

def _pair_to_complex(a: float, b: float, fmt: str) -> complex:
    f = fmt.upper()
    if f == "RI":
        return complex(a, b)
    if f == "MA":
        rad = math.radians(b)
        return complex(a * math.cos(rad), a * math.sin(rad))
    if f == "DB":
        mag, rad = 10.0 ** (a / 20.0), math.radians(b)
        return complex(mag * math.cos(rad), mag * math.sin(rad))
    raise ValueError(f"Unsupported Touchstone format: {fmt}")


def _s_to_db(s_val: complex) -> float:
    return 20.0 * math.log10(max(abs(s_val), 1e-12))


def _s11_to_vswr(s11: complex) -> float:
    mag = abs(s11)
    return 999.0 if mag >= 1.0 - 1e-6 else (1.0 + mag) / (1.0 - mag)


def _s11_to_zin(s11: complex, z0: float) -> dict[str, float]:
    denom = 1.0 - s11
    if abs(denom) < 1e-9:
        return {"r_ohm": 1e6, "x_ohm": 0.0, "mag_ohm": 1e6, "phase_deg": 0.0}
    z = z0 * (1.0 + s11) / denom
    return {
        "r_ohm": round(float(z.real), 3),
        "x_ohm": round(float(z.imag), 3),
        "mag_ohm": round(float(abs(z)), 3),
        "phase_deg": round(float(math.degrees(cmath.phase(z))), 2),
    }


def _interp_complex(freqs: np.ndarray, vals: list[complex], target: float) -> tuple[complex, bool]:
    if len(freqs) == 0:
        return 0j, False
    if target < float(freqs[0]):
        return vals[0], False
    if target > float(freqs[-1]):
        return vals[-1], False
    idx = int(np.searchsorted(freqs, target))
    if idx == 0:
        return vals[0], True
    if idx >= len(freqs):
        return vals[-1], True
    f0, f1 = float(freqs[idx - 1]), float(freqs[idx])
    alpha = (target - f0) / (f1 - f0) if abs(f1 - f0) > 1e-15 else 1.0
    return vals[idx - 1] * (1.0 - alpha) + vals[idx] * alpha, True


def _compute_return_loss_bw_mhz(
    freq_ghz: np.ndarray, s11_db: np.ndarray, res_idx: int, threshold_db: float = -10.0,
) -> tuple[float, list[float] | None]:
    if len(freq_ghz) < 2 or float(s11_db[res_idx]) > threshold_db:
        return 0.0, None
    f_low, f_high = float(freq_ghz[0]), float(freq_ghz[-1])
    for i in range(res_idx, 0, -1):
        if float(s11_db[i - 1]) > threshold_db:
            y0, y1 = float(s11_db[i - 1]), float(s11_db[i])
            frac = (threshold_db - y0) / (y1 - y0) if abs(y1 - y0) > 1e-12 else 0.5
            f_low = float(freq_ghz[i - 1]) + frac * float(freq_ghz[i] - freq_ghz[i - 1])
            break
    for i in range(res_idx, len(freq_ghz) - 1):
        if float(s11_db[i + 1]) > threshold_db:
            y0, y1 = float(s11_db[i]), float(s11_db[i + 1])
            frac = (threshold_db - y0) / (y1 - y0) if abs(y1 - y0) > 1e-12 else 0.5
            f_high = float(freq_ghz[i]) + frac * float(freq_ghz[i + 1] - freq_ghz[i])
            break
    return round(max(0.0, (f_high - f_low) * 1000.0), 3), [round(f_low, 5), round(f_high, 5)]


def parse_touchstone_text(
    text: str,
    *,
    n_ports: int | None = None,
    target_freq_ghz: float | None = None,
    source_name: str = "<inline>",
) -> dict[str, Any]:
    """Parse Touchstone v1.0/v1.1 `.s1p` or `.s2p` text into exact S-parameters & RF metrics."""
    freq_unit, param, fmt, z0 = "GHZ", "S", "MA", 50.0
    warnings: list[str] = []
    comments: list[str] = []
    numeric_tokens: list[float] = []
    first_data_cols: int | None = None
    in_v2_header = False

    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line.startswith("!"):
            comments.append(line[1:].strip())
            continue
        if "!" in line:
            line, cmt = line.split("!", 1)
            if cmt.strip():
                comments.append(cmt.strip())
            line = line.strip()
            if not line:
                continue
        if line.startswith("["):
            low = line.lower()
            if low.startswith("[number of ports]"):
                parts = line.split("]", 1)[1].strip().split()
                if parts and parts[0].isdigit():
                    n_ports = int(parts[0])
            elif low.startswith("[network data]"):
                in_v2_header = False
            elif low.startswith("[end]"):
                break
            else:
                in_v2_header = True
            continue
        if line.startswith("#"):
            in_v2_header = False
            opts = line[1:].upper().split()
            i = 0
            while i < len(opts):
                tok = opts[i]
                if tok in _FREQ_MULT:
                    freq_unit = tok
                elif tok in ("S", "Y", "Z", "H", "G"):
                    param = tok
                elif tok in ("RI", "MA", "DB"):
                    fmt = tok
                elif tok == "R" and i + 1 < len(opts):
                    z_try = _try_float(opts[i + 1])
                    if z_try is not None and z_try > 0:
                        z0 = z_try
                    else:
                        warnings.append(f"Invalid R impedance token '{opts[i + 1]}', using {z0} ohm.")
                    i += 1
                i += 1
            continue
        if in_v2_header:
            continue
        row_vals = [v for tok in line.split() if (v := _try_float(tok)) is not None]
        if row_vals:
            first_data_cols = len(row_vals) if first_data_cols is None else first_data_cols
            numeric_tokens.extend(row_vals)

    if param != "S":
        warnings.append(f"Parameter type '{param}' is non-S; metrics assume S-parameter normalization.")
    if n_ports is None:
        if first_data_cols == 3:
            n_ports = 1
        elif first_data_cols == 9 or (len(numeric_tokens) >= 9 and len(numeric_tokens) % 9 == 0):
            n_ports = 2
        else:
            n_ports = 1
    if n_ports not in (1, 2):
        raise ValueError(f"Only 1-port (.s1p) and 2-port (.s2p) Touchstone files are supported (got {n_ports}).")

    vals_per_rec = 1 + 2 * (n_ports * n_ports)
    n_recs = len(numeric_tokens) // vals_per_rec
    if n_recs == 0:
        raise ValueError(f"No valid Touchstone data records parsed from {source_name}.")
    if len(numeric_tokens) % vals_per_rec != 0:
        warnings.append(f"Trailing {len(numeric_tokens) % vals_per_rec} numeric token(s) ignored.")

    f_mult = _FREQ_MULT[freq_unit]
    freqs_hz: list[float] = []
    s11_list: list[complex] = []
    s21_list: list[complex] = []
    s12_list: list[complex] = []
    s22_list: list[complex] = []
    for r in range(n_recs):
        rec = numeric_tokens[r * vals_per_rec : (r + 1) * vals_per_rec]
        freqs_hz.append(rec[0] * f_mult)
        s11_list.append(_pair_to_complex(rec[1], rec[2], fmt))
        if n_ports == 2:
            s21_list.append(_pair_to_complex(rec[3], rec[4], fmt))
            s12_list.append(_pair_to_complex(rec[5], rec[6], fmt))
            s22_list.append(_pair_to_complex(rec[7], rec[8], fmt))

    order = np.argsort(np.asarray(freqs_hz, dtype=np.float64))
    freq_hz_arr = np.asarray(freqs_hz, dtype=np.float64)[order]
    s11_list = [s11_list[int(i)] for i in order]
    if n_ports == 2:
        s21_list = [s21_list[int(i)] for i in order]
        s12_list = [s12_list[int(i)] for i in order]
        s22_list = [s22_list[int(i)] for i in order]

    freq_mhz_arr = freq_hz_arr / 1e6
    freq_ghz_arr = freq_hz_arr / 1e9
    s11_db_arr = np.asarray([_s_to_db(s) for s in s11_list], dtype=np.float64)
    vswr_arr = np.asarray([_s11_to_vswr(s) for s in s11_list], dtype=np.float64)

    res_idx = int(np.argmin(s11_db_arr))
    f_res_ghz = float(freq_ghz_arr[res_idx])
    bw_10db_mhz, band_10db_ghz = _compute_return_loss_bw_mhz(freq_ghz_arr, s11_db_arr, res_idx, -10.0)

    out: dict[str, Any] = {
        "ok": True, "source": source_name, "n_ports": n_ports,
        "option": {"freq_unit": freq_unit, "parameter": param, "format": fmt, "z0_ohm": z0},
        "point_count": int(n_recs),
        "freq_range_ghz": [round(float(freq_ghz_arr[0]), 6), round(float(freq_ghz_arr[-1]), 6)],
        "freq_hz": [round(float(v), 2) for v in freq_hz_arr],
        "freq_mhz": [round(float(v), 4) for v in freq_mhz_arr],
        "freq_ghz": [round(float(v), 6) for v in freq_ghz_arr],
        "s11_db": [round(float(v), 3) for v in s11_db_arr],
        "vswr": [round(float(v), 3) for v in vswr_arr],
        "f_res_ghz": round(f_res_ghz, 6), "min_s11_db": round(float(s11_db_arr[res_idx]), 3),
        "vswr_at_res": round(float(vswr_arr[res_idx]), 3), "z_in_at_res_ohm": _s11_to_zin(s11_list[res_idx], z0),
        "bw_10db_mhz": bw_10db_mhz, "band_10db_ghz": band_10db_ghz,
        "comments": comments[:10], "warnings": warnings,
    }
    if n_ports == 2:
        s21_db_arr = np.asarray([_s_to_db(s) for s in s21_list], dtype=np.float64)
        out.update({
            "s21_db": [round(float(v), 3) for v in s21_db_arr],
            "s12_db": [round(float(_s_to_db(s)), 3) for s in s12_list],
            "s22_db": [round(float(_s_to_db(s)), 3) for s in s22_list],
            "max_s21_db": round(float(np.max(s21_db_arr)), 3),
            "s21_at_res_db": round(float(s21_db_arr[res_idx]), 3),
        })

    if target_freq_ghz is not None:
        s11_tgt, in_range = _interp_complex(freq_ghz_arr, s11_list, float(target_freq_ghz))
        s11_tgt_db, z_tgt = _s_to_db(s11_tgt), _s11_to_zin(s11_tgt, z0)
        shift_mhz = (f_res_ghz - float(target_freq_ghz)) * 1000.0
        if s11_tgt_db <= -10.0 and abs(shift_mhz) <= 25.0:
            imp_diag = "well_matched"
        elif z_tgt["x_ohm"] > 5.0:
            imp_diag = "inductive_detuning"
        elif z_tgt["x_ohm"] < -5.0:
            imp_diag = "capacitive_detuning"
        else:
            imp_diag = "resistive_mismatch" if abs(z_tgt["r_ohm"] - z0) > 10.0 else "mild_mismatch"
        out.update({
            "target_freq_ghz": round(float(target_freq_ghz), 6), "target_in_sweep_range": in_range,
            "freq_shift_mhz": round(shift_mhz, 3),
            "detuning_direction": "shifted_high" if shift_mhz > 25.0 else ("shifted_low" if shift_mhz < -25.0 else "on_target"),
            "s11_at_target_db": round(s11_tgt_db, 3), "vswr_at_target": round(_s11_to_vswr(s11_tgt), 3),
            "z_in_at_target_ohm": z_tgt, "impedance_diagnosis": imp_diag,
        })
        if n_ports == 2:
            s21_tgt, _ = _interp_complex(freq_ghz_arr, s21_list, float(target_freq_ghz))
            out["s21_at_target_db"] = round(_s_to_db(s21_tgt), 3)
    return out


def parse_touchstone(path: str | Path, *, target_freq_ghz: float | None = None) -> dict[str, Any]:
    """Read and analyze a Touchstone `.s1p` or `.s2p` file."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"Touchstone file not found: {p}")
    ext = p.suffix.lower()
    n_ports = 1 if ext == ".s1p" else (2 if ext == ".s2p" else None)
    return parse_touchstone_text(
        p.read_text(encoding="utf-8", errors="replace"),
        n_ports=n_ports, target_freq_ghz=target_freq_ghz, source_name=str(p),
    )


# ---------------------------------------------------------------------------
# 2. Oscilloscope CSV Waveform Parser & Morphology Engine
# ---------------------------------------------------------------------------

def _detect_unit_mult(text: str, table: dict[str, float]) -> float:
    s = text.strip().lower()
    m = re.search(r"[\(\[\s/](ps|ns|us|μs|ms|sec|seconds|second|s|uv|μv|mv|volts|volt|v)[\)\]\s]*$", s)
    if m and m.group(1) in table:
        return table[m.group(1)]
    return table.get(s, 1.0)


def _try_float(s: str) -> float | None:
    try:
        v = float(s.strip())
        return v if math.isfinite(v) else None
    except ValueError:
        return None


def _analyze_1d_waveform_morphology(y: np.ndarray, *, dt_s: float | None = None) -> dict[str, Any]:
    """Deterministic waveform morphology analyzer shared by scope CSVs and normalized image curves."""
    n = int(len(y))
    y_min, y_max = float(np.min(y)), float(np.max(y))
    y_pp = y_max - y_min
    y_mean = float(np.mean(y))
    y_rms = float(np.sqrt(np.mean(y * y)))
    y_ac_rms = float(np.std(y))
    if n < 8 or y_pp < 1e-12:
        return {
            "clipping_top_ratio": 0.0, "clipping_bottom_ratio": 0.0,
            "clipping_top_detected": False, "clipping_bottom_detected": False, "clipping_detected": False,
            "crossover_deadband_ratio": 0.0, "crossover_deadband_detected": False,
            "overshoot_pct": 0.0, "ringing_detected": False, "estimated_freq_hz": None,
            "v_mean": y_mean, "v_rms": y_rms, "v_ac_rms": y_ac_rms,
        }

    # Clipping: pure sine spends 4.50% within 0.5% of peak; square wave has < 14% samples in [15%, 85%] mid-band
    eps = 0.005 * y_pp
    top_ratio = float(np.mean(y >= y_max - eps))
    bot_ratio = float(np.mean(y <= y_min + eps))
    is_square_like = float(np.mean((y > y_min + 0.15 * y_pp) & (y < y_max - 0.15 * y_pp))) < 0.14
    clip_top = (not is_square_like) and (top_ratio > 0.075)
    clip_bot = (not is_square_like) and (bot_ratio > 0.075)

    # Frequency estimation via hysteretic midpoint crossings + FFT fallback
    est_freq_hz: float | None = None
    y_mid = 0.5 * (y_min + y_max)
    if dt_s is not None and dt_s > 0:
        hyst = 0.12 * y_pp
        state = 1 if y[0] > y_mid + hyst else (-1 if y[0] < y_mid - hyst else 0)
        rising: list[float] = []
        for idx in range(1, n):
            if state <= 0 and y[idx] > y_mid + hyst:
                rising.append(idx * dt_s)
                state = 1
            elif state >= 0 and y[idx] < y_mid - hyst:
                state = -1
        if len(rising) >= 2:
            med_p = float(np.median(np.diff(np.asarray(rising, dtype=np.float64))))
            if med_p > 0:
                est_freq_hz = 1.0 / med_p
        elif n >= 16:
            spec = np.abs(np.fft.rfft(y - y_mean))
            if len(spec) > 2:
                pk = int(np.argmax(spec[1:]) + 1)
                if spec[pk] > 3.0 * float(np.median(spec[1:])):
                    est_freq_hz = float(pk) / (n * dt_s)

    # Crossover deadband: flat horizontal dwell plateau right at zero/midpoint crossing
    dy = np.abs(np.diff(y))
    slope_p90 = float(np.percentile(dy, 90)) if len(dy) else 0.0
    slope_med = float(np.median(dy)) if len(dy) else 0.0
    slope_ref = max(slope_p90, slope_med, y_pp / max(n, 1) * 0.5)
    best_deadband_ratio, deadband_detected = 0.0, False
    if not is_square_like and slope_ref > 1e-12:
        for center in (y_mid, y_mean):
            mid_mask = np.abs(y[:-1] - center) <= 0.055 * y_pp
            mid_count = int(np.sum(mid_mask))
            if mid_count < 4:
                continue
            flat_mid = mid_mask & (dy <= 0.12 * slope_ref)
            max_run, cur_run = 0, 0
            for flag in flat_mid:
                cur_run = (cur_run + 1) if flag else 0
                if cur_run > max_run:
                    max_run = cur_run
            flat_frac_mid = float(np.sum(flat_mid)) / float(mid_count)
            flat_frac_tot = float(np.sum(flat_mid)) / float(n)
            mid_slope_ratio = float(np.median(dy[mid_mask])) / max(slope_p90, 1e-12)
            if max_run >= 3 and flat_frac_mid >= 0.25 and flat_frac_tot >= 0.025 and mid_slope_ratio < 0.45:
                deadband_detected = True
                best_deadband_ratio = max(best_deadband_ratio, flat_frac_tot)

    # Overshoot & post-edge damped ringing
    overshoot_pct, ringing_detected = 0.0, False
    steep_indices = np.where(dy >= max(4.0 * slope_med, 0.05 * y_pp))[0]
    if len(steep_indices) > 0:
        edge_starts: list[int] = [int(steep_indices[0])]
        for idx_v in steep_indices[1:]:
            if int(idx_v) - edge_starts[-1] > max(6, n // 40):
                edge_starts.append(int(idx_v))
        upper_half, lower_half = y[y > y_mid], y[y <= y_mid]
        if len(upper_half) >= 5 and len(lower_half) >= 5:
            v_hi, v_lo = float(np.median(upper_half)), float(np.median(lower_half))
            step_h = v_hi - v_lo
            if step_h > 0.25 * y_pp:
                cand_ov = max(0.0, (y_max - v_hi) / step_h * 100.0, (v_lo - y_min) / step_h * 100.0)
                if cand_ov >= 3.0 and slope_p90 < 0.5 * float(np.max(dy)):
                    overshoot_pct = cand_ov
                win_len = max(12, min(n // 2, n // max(len(edge_starts), 1)))
                for es in edge_starts[:4]:
                    seg = y[es : min(n, es + win_len)]
                    if len(seg) < 10:
                        continue
                    sdiff = np.diff(seg)
                    ext = [
                        float(seg[k])
                        for k in range(1, len(sdiff))
                        if (sdiff[k - 1] > 0 and sdiff[k] <= 0) or (sdiff[k - 1] < 0 and sdiff[k] >= 0)
                    ]
                    if len(ext) >= 3:
                        swings = [abs(ext[j + 1] - ext[j]) for j in range(len(ext) - 1)]
                        if swings[0] >= 0.05 * step_h and (swings[0] >= swings[-1] * 0.9 or len(swings) >= 3):
                            ringing_detected = True
                            break

    return {
        "clipping_top_ratio": round(top_ratio, 4),
        "clipping_bottom_ratio": round(bot_ratio, 4),
        "clipping_top_detected": bool(clip_top),
        "clipping_bottom_detected": bool(clip_bot),
        "clipping_detected": bool(clip_top or clip_bot),
        "crossover_deadband_ratio": round(best_deadband_ratio, 4),
        "crossover_deadband_detected": bool(deadband_detected),
        "overshoot_pct": round(float(overshoot_pct), 2),
        "ringing_detected": bool(ringing_detected),
        "estimated_freq_hz": round(float(est_freq_hz), 3) if est_freq_hz is not None else None,
        "v_mean": y_mean, "v_rms": y_rms, "v_ac_rms": y_ac_rms,
    }


def parse_scope_csv(path: str | Path, *, channel_index: int = 0) -> dict[str, Any]:
    """Parse Rigol / Keysight / Tektronix / Siglent / generic oscilloscope CSV waveforms."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"Scope CSV file not found: {p}")
    lines = [ln for ln in p.read_text(encoding="utf-8-sig", errors="replace").splitlines() if ln.strip()]
    if not lines:
        raise ValueError(f"Scope CSV is empty: {p}")

    sample_chunk = "\n".join(lines[-min(len(lines), 10) :])
    delim = ";" if sample_chunk.count(";") > sample_chunk.count(",") else ("\t" if sample_chunk.count("\t") > sample_chunk.count(",") else ",")
    rows = list(csv.reader(lines, delimiter=delim))

    time_mult, volt_mult = 1.0, 1.0
    rigol_start: float | None = None
    rigol_incr: float | None = None
    header_rows: list[list[str]] = []
    data_start_idx = 0
    for idx, row in enumerate(rows):
        parsed = [_try_float(c) for c in row]
        if sum(1 for v in parsed if v is not None) >= 2 and len(row) >= 2 and parsed[0] is not None and parsed[1] is not None:
            data_start_idx = idx
            break
        if len(row) >= 4 and row[0].strip().lower() in ("second", "s", "ms", "us", "ns"):
            time_mult = _detect_unit_mult(row[0], _TIME_UNIT_MULT)
            volt_mult = _detect_unit_mult(row[1], _VOLT_UNIT_MULT)
            rigol_start, rigol_incr = _try_float(row[2]), _try_float(row[3])
        header_rows.append(row)

    for hrow in header_rows:
        if len(hrow) >= 2:
            tm = _detect_unit_mult(hrow[0], _TIME_UNIT_MULT)
            if tm != 1.0:
                time_mult = tm
            vm = _detect_unit_mult(hrow[min(1 + channel_index, len(hrow) - 1)], _VOLT_UNIT_MULT)
            if vm != 1.0:
                volt_mult = vm
            if "sample interval" in hrow[0].lower():
                si = _try_float(hrow[1])
                if si is not None and si > 0:
                    rigol_incr = si

    parsed_rows = [[_try_float(c) for c in row] for row in rows[data_start_idx:]]
    first_valid = next((r for r in parsed_rows if len(r) >= 2 and r[0] is not None and r[1] is not None), None)
    if first_valid is None:
        raise ValueError(f"Insufficient numeric waveform samples (0) in {p}")
    n_cols = len(first_valid)
    while n_cols > 2 and first_valid[n_cols - 1] is None:
        n_cols -= 1
    v_col = min(1 + max(0, channel_index), n_cols - 1)
    valid_pairs = [(r[0], r[v_col]) for r in parsed_rows if len(r) > v_col and r[0] is not None and r[v_col] is not None]
    if len(valid_pairs) < 4:
        raise ValueError(f"Insufficient numeric waveform samples ({len(valid_pairs)}) in {p}")

    arr = np.asarray(valid_pairs, dtype=np.float64)
    col_t = arr[:, 0]
    col_v = arr[:, 1] * volt_mult
    if rigol_incr is not None and rigol_incr > 0 and np.allclose(np.diff(col_t[: min(10, len(col_t))]), 1.0):
        t_s = ((rigol_start or 0.0) + col_t * rigol_incr) * time_mult
    else:
        t_s = col_t * time_mult

    pos_dt = np.diff(t_s)
    pos_dt = pos_dt[pos_dt > 0]
    dt_med = float(np.median(pos_dt)) if len(pos_dt) else 0.0
    morph = _analyze_1d_waveform_morphology(col_v, dt_s=dt_med if dt_med > 0 else None)
    v_min, v_max = float(np.min(col_v)), float(np.max(col_v))
    v_pp, v_dc = v_max - v_min, float(morph["v_mean"])

    return {
        "ok": True, "source": str(p), "sample_count": int(len(col_v)), "channel_index": int(channel_index),
        "duration_s": round(float(t_s[-1] - t_s[0]), 9),
        "sample_rate_hz": round((1.0 / dt_med) if dt_med > 0 else 0.0, 2),
        "v_min": round(v_min, 6), "v_max": round(v_max, 6), "v_pp": round(v_pp, 6),
        "v_dc_mean": round(v_dc, 6), "v_rms": round(float(morph["v_rms"]), 6),
        "v_ac_rms": round(float(morph["v_ac_rms"]), 6), "estimated_freq_hz": morph["estimated_freq_hz"],
        "ripple_vpp": round(v_pp, 6),
        "ripple_pct_of_dc": round(v_pp / abs(v_dc) * 100.0, 2) if abs(v_dc) > 0.05 else None,
        "clipping_top_ratio": morph["clipping_top_ratio"],
        "clipping_bottom_ratio": morph["clipping_bottom_ratio"],
        "clipping_top_detected": morph["clipping_top_detected"],
        "clipping_bottom_detected": morph["clipping_bottom_detected"],
        "clipping_detected": morph["clipping_detected"],
        "crossover_deadband_ratio": morph["crossover_deadband_ratio"],
        "crossover_deadband_detected": morph["crossover_deadband_detected"],
        "overshoot_pct": morph["overshoot_pct"],
        "ringing_detected": morph["ringing_detected"],
    }


# ---------------------------------------------------------------------------
# 3. Pure-Text LLM Waveform Image Heuristic Analyzer (Pillow + NumPy Only)
# ---------------------------------------------------------------------------

def _locate_plot_box(lum: np.ndarray, bg_is_dark: bool) -> tuple[int, int, int, int]:
    h, w = lum.shape
    bg_mask = (lum < 0.25) if bg_is_dark else (lum > 0.85)
    valid_rows = np.where(np.mean(bg_mask, axis=1) >= 0.45)[0]
    valid_cols = np.where(np.mean(bg_mask, axis=0) >= 0.45)[0]
    if len(valid_rows) < h * 0.25 or len(valid_cols) < w * 0.25:
        return int(w * 0.05), int(h * 0.08), int(w * 0.95), int(h * 0.92)
    x0, y0 = min(int(valid_cols[0]) + 2, w - 4), min(int(valid_rows[0]) + 2, h - 4)
    x1, y1 = max(int(valid_cols[-1]) - 1, x0 + 4), max(int(valid_rows[-1]) - 1, y0 + 4)
    return x0, y0, x1, y1


def _classify_trace_color(rgb_pixels: np.ndarray) -> str:
    if len(rgb_pixels) == 0:
        return "unknown"
    r, g, b = np.median(rgb_pixels, axis=0)
    if r > 0.65 and g > 0.60 and b < 0.35:
        return "yellow"
    if g > 0.55 and b > 0.55 and r < 0.35:
        return "cyan"
    if r > 0.55 and b > 0.55 and g < 0.35:
        return "magenta"
    if r > 0.60 and g < 0.35 and b < 0.35:
        return "red"
    if g > 0.55 and r < 0.40 and b < 0.40:
        return "green"
    if b > 0.55 and r < 0.40 and g < 0.45:
        return "blue"
    return "monochrome"


def _detect_vna_dip_from_curve(y_norm: np.ndarray) -> dict[str, Any]:
    n = len(y_norm)
    if n < 16:
        return {"vna_s11_dip_detected": False, "dip_x_fraction": None, "dip_depth_norm": 0.0}
    baseline = float(np.percentile(y_norm, 85))
    min_idx = int(np.argmin(y_norm))
    y_min = float(y_norm[min_idx])
    depth = baseline - y_min
    deep_frac = float(np.mean(y_norm < (baseline - 0.45 * max(depth, 1e-6))))
    near_base_frac = float(np.mean(y_norm >= (baseline - 0.25 * max(depth, 1e-6))))
    left_max = float(np.max(y_norm[: max(1, min_idx)])) if min_idx > 2 else y_min
    right_max = float(np.max(y_norm[min(n - 1, min_idx + 1) :])) if min_idx < n - 3 else y_min
    is_dip = depth >= 0.22 and deep_frac <= 0.45 and near_base_frac >= 0.42 and (left_max - y_min >= 0.20) and (right_max - y_min >= 0.20)
    return {
        "vna_s11_dip_detected": bool(is_dip),
        "dip_x_fraction": round(float(min_idx) / float(max(n - 1, 1)), 4) if is_dip else None,
        "dip_depth_norm": round(float(depth), 4),
    }


def analyze_waveform_image(
    waveform_image_path: str | Path,
    *,
    volts_per_div: float | None = None,
    time_per_div_s: float | None = None,
    freq_start_ghz: float | None = None,
    freq_stop_ghz: float | None = None,
    db_per_div: float | None = None,
    num_h_divs: int = 10,
    num_v_divs: int = 8,
    observed_metrics: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Extract normalized waveform/VNA morphology from PNG/JPG using Pillow + NumPy only.

    Honesty rule: NEVER fabricates absolute mV or GHz figures when calibration scales are omitted.
    """
    p = Path(waveform_image_path)
    if not p.is_file():
        raise FileNotFoundError(f"Waveform image not found: {p}")

    with Image.open(p) as im_raw:
        im = im_raw.convert("RGB")
        orig_w, orig_h = im.size
        if orig_w > 1200:
            im = im.resize((1200, max(120, int(round(orig_h * 1200.0 / orig_w)))), Image.Resampling.BILINEAR)
        rgb = np.asarray(im, dtype=np.float32) / 255.0

    lum = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    bg_is_dark = bool(float(np.median(lum)) < 0.45)
    x0, y0, x1, y1 = _locate_plot_box(lum, bg_is_dark)
    roi_rgb, roi_lum = rgb[y0:y1, x0:x1, :], lum[y0:y1, x0:x1]
    rh, rw = roi_lum.shape

    cmax, cmin = np.max(roi_rgb, axis=2), np.min(roi_rgb, axis=2)
    chroma = cmax - cmin
    sat = chroma / np.maximum(cmax, 1e-6)
    trace_mask = (
        (chroma > 0.22) & (sat > 0.30) & (roi_lum > 0.18)
        if bg_is_dark
        else (chroma > 0.20) & (sat > 0.28) & (roi_lum < 0.88)
    )
    trace_mask[np.mean(trace_mask, axis=1) > 0.70, :] = False
    trace_mask[:, np.mean(trace_mask, axis=0) > 0.70] = False

    if float(np.mean(np.any(trace_mask, axis=0))) < 0.15:
        mono = np.abs(roi_lum - float(np.median(roi_lum))) > 0.42
        mono[np.mean(mono, axis=1) > 0.65, :] = False
        mono[:, np.mean(mono, axis=0) > 0.65] = False
        trace_mask = mono

    y_norm = np.full(rw, np.nan, dtype=np.float64)
    for col in range(rw):
        ys = np.where(trace_mask[:, col])[0]
        if len(ys) > 0:
            y_norm[col] = 1.0 - (float(np.median(ys)) / float(max(rh - 1, 1)))

    valid_cols = np.where(~np.isnan(y_norm))[0]
    coverage = float(len(valid_cols)) / float(max(rw, 1))
    trace_color = _classify_trace_color(roi_rgb[trace_mask])
    if len(valid_cols) < 12:
        return {
            "ok": False, "source": str(p), "extraction_mode": "pillow_pixel_heuristic",
            "needs_scale_confirmation": True, "background": "dark" if bg_is_dark else "light",
            "plot_box_px": [x0, y0, x1, y1], "trace_coverage_ratio": round(coverage, 4),
            "error": "Could not isolate a clear waveform trace from image.",
        }

    span_x = np.arange(int(valid_cols[0]), int(valid_cols[-1]) + 1)
    curve = np.interp(span_x, valid_cols, y_norm[valid_cols])
    if len(curve) >= 5:
        padded = np.pad(curve, 1, mode="edge")
        curve = np.median(np.vstack([padded[:-2], padded[1:-1], padded[2:]]), axis=0)

    has_scope_scale = (volts_per_div is not None and volts_per_div > 0) or (time_per_div_s is not None and time_per_div_s > 0)
    has_vna_scale = freq_start_ghz is not None and freq_stop_ghz is not None and freq_stop_ghz > freq_start_ghz
    dt_s = (float(num_h_divs) * float(time_per_div_s)) / float(max(len(curve), 1)) if (time_per_div_s and time_per_div_s > 0) else None

    morph = _analyze_1d_waveform_morphology(curve, dt_s=dt_s)
    vna_dip = _detect_vna_dip_from_curve(curve)
    y_min_n, y_max_n = float(np.min(curve)), float(np.max(curve))
    y_span_n = y_max_n - y_min_n
    # Trace-span fraction cancels asymmetric axis-label margins on light VNA plots
    dip_x_full: float | None = vna_dip["dip_x_fraction"]

    if observed_metrics:
        extraction_mode, needs_scale = "multimodal_host_metrics", False
    elif has_scope_scale or has_vna_scale:
        extraction_mode, needs_scale = "calibrated_heuristic", False
    else:
        extraction_mode, needs_scale = "pillow_pixel_heuristic", True

    result: dict[str, Any] = {
        "ok": True, "source": str(p), "image_size_px": [orig_w, orig_h], "plot_box_px": [x0, y0, x1, y1],
        "background": "dark" if bg_is_dark else "light", "trace_color": trace_color,
        "trace_coverage_ratio": round(coverage, 4), "extraction_mode": extraction_mode, "needs_scale_confirmation": needs_scale,
        "normalized_metrics": {
            "y_min_norm": round(y_min_n, 4), "y_max_norm": round(y_max_n, 4), "y_span_norm": round(y_span_n, 4),
            "clipping_top_detected": morph["clipping_top_detected"], "clipping_bottom_detected": morph["clipping_bottom_detected"],
            "clipping_detected": morph["clipping_detected"], "crossover_deadband_detected": morph["crossover_deadband_detected"],
            "overshoot_ringing_detected": bool(morph["ringing_detected"] or morph["overshoot_pct"] >= 10.0),
            "overshoot_pct": morph["overshoot_pct"], "vna_s11_dip_detected": vna_dip["vna_s11_dip_detected"],
            "dip_x_fraction": dip_x_full, "dip_depth_norm": vna_dip["dip_depth_norm"],
        },
    }
    if needs_scale:
        result["scale_confirmation_note"] = (
            "Absolute vertical/horizontal scales were not supplied. Only normalized morphology is reported "
            "(no fabricated mV or GHz estimates). Pass volts_per_div/time_per_div_s or freq_start_ghz/freq_stop_ghz."
        )
    else:
        cal: dict[str, Any] = {}
        if volts_per_div and volts_per_div > 0:
            cal["estimated_v_pp"] = round(y_span_n * float(num_v_divs) * float(volts_per_div), 4)
            cal["volts_per_div"] = float(volts_per_div)
        if time_per_div_s and time_per_div_s > 0:
            cal["time_per_div_s"] = float(time_per_div_s)
            if morph["estimated_freq_hz"] is not None:
                cal["estimated_freq_hz"] = morph["estimated_freq_hz"]
        if has_vna_scale and dip_x_full is not None:
            cal["estimated_dip_freq_ghz"] = round(float(freq_start_ghz) + dip_x_full * (float(freq_stop_ghz) - float(freq_start_ghz)), 5)
            cal["freq_start_ghz"], cal["freq_stop_ghz"] = float(freq_start_ghz), float(freq_stop_ghz)
        if db_per_div and db_per_div > 0 and vna_dip["vna_s11_dip_detected"]:
            cal["estimated_dip_depth_db"] = round(-vna_dip["dip_depth_norm"] * float(num_v_divs) * float(db_per_div), 2)
        if observed_metrics:
            cal["host_observed_metrics"] = dict(observed_metrics)
        result["calibrated_estimates"] = cal
    return result


# ---------------------------------------------------------------------------
# 4. End-to-End Board-Linked Root-Cause Attribution (`diagnose_lab_symptom`)
# ---------------------------------------------------------------------------

def _load_board_digest(project_path: str | Path) -> tuple[PcbDocument, dict[str, Any], Path]:
    p = Path(project_path).resolve()
    pcb_file = p if (p.is_file() and p.suffix.lower() in (".epcb2", ".epru", ".epro2")) else find_epcb2_files(p.parent if p.is_file() else p)[0]
    doc = parse_epcb2(pcb_file)
    return doc, extract_circuit_digest(doc), pcb_file


def _query_optional_pitfalls(query_terms: list[str], project_path: str | Path | None = None) -> list[dict[str, Any]]:
    search_fn: Any = None
    try:
        from . import pitfall_memory as _pm  # type: ignore[attr-defined]
        search_fn = getattr(_pm, "search_pitfalls_bm25", None) or getattr(_pm, "search_pitfalls", None)
    except ImportError:
        return []
    query = " ".join(t for t in query_terms if t).strip()
    if search_fn is None or not query:
        return []
    try:
        res = search_fn(query, project_path=project_path, top_k=5) if "bm25" in getattr(search_fn, "__name__", "") else search_fn(query)
        items = res if isinstance(res, list) else list((res or {}).get("matches") or (res or {}).get("results") or [])
        out: list[dict[str, Any]] = []
        for it in items[:5]:
            if isinstance(it, dict):
                out.append(it)
            elif hasattr(it, "to_dict"):
                out.append(it.to_dict())
        return out
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as exc:
        logger.warning("pitfall_memory query skipped due to %s", exc)
        return []


def _extract_board_entities(digest: dict[str, Any] | None) -> dict[str, Any]:
    empty = {
        "class_b_opamps": [], "all_opamps": [], "rf_modules": [], "rf_chains": [],
        "ldos_and_dcdcs": [], "virtual_gnd_nets": [], "power_rails": [],
        "high_gain_resistors": [], "ac_coupling_caps": [], "all_active_names": [],
    }
    if not digest:
        return empty
    class_b, opamps, rf_mods, regs, active_names = [], [], [], [], []
    for ac in digest.get("active_components") or []:
        part = str(ac.get("part_name") or "")
        role = str(ac.get("role") or "")
        specs = ac.get("specs") or {}
        blob = f"{part} {specs.get('LCSC Part Name', '')} {specs.get('Manufacturer Part', '')}".upper()
        active_names.append(part)
        if any(k in blob for k in _CLASS_B_OPAMP_KEYS):
            class_b.append(ac)
        if any(k in blob for k in _OPAMP_KEYS):
            opamps.append(ac)
        if any(k in blob for k in _RF_MODULE_KEYS):
            rf_mods.append(ac)
        if role in ("ldo", "dcdc") or any(k in blob for k in _LDO_THERMAL_KEYS):
            regs.append(ac)

    power_rails = list(digest.get("power_tree") or [])
    vgnd = []
    for pr in power_rails:
        rname, nom = str(pr.get("rail") or ""), pr.get("nominal_v")
        u = rname.upper()
        if any(k in u for k in ("VREF", "VMID", "VGND", "BIAS", "2.5V", "1.65V")) or (
            nom is not None and 1.2 <= float(nom) <= 2.6
            and any(k in str(x).upper() for x in (pr.get("ic_loads") or []) for k in ("OP", "TL9", "LM3"))
        ):
            vgnd.append(rname)

    high_r, ac_caps = [], []
    for p in digest.get("passives_bom") or []:
        vs = p.get("value_si")
        if p.get("role") == "resistor" and vs is not None and float(vs) >= 5000.0:
            high_r.append(p)
        elif p.get("role") == "capacitor" and vs is not None and 1e-7 <= float(vs) <= 2.2e-5:
            if not any(str(n).upper() in ("GND", "AGND", "DGND", "VSS") for n in (p.get("nets") or [])):
                ac_caps.append(p)
    return {
        "class_b_opamps": class_b, "all_opamps": opamps, "rf_modules": rf_mods,
        "rf_chains": list(digest.get("rf_chains") or []), "ldos_and_dcdcs": regs,
        "virtual_gnd_nets": sorted(set(vgnd)), "power_rails": power_rails,
        "high_gain_resistors": high_r, "ac_coupling_caps": ac_caps, "all_active_names": active_names,
    }


def _opamp_out_nets(opamps: list[dict[str, Any]], base_nets: list[str] | None = None) -> list[str]:
    nets = list(base_nets or [])
    for a in opamps:
        for pin in a.get("pins") or []:
            if "OUT" in str(pin.get("name") or "").upper() and pin.get("net"):
                nets.append(str(pin["net"]))
    return sorted(set(nets))


def _make_hypothesis(
    hyp_id: str, category: str, confidence: float, title: str, reasoning: str,
    evidence: list[str], designators: list[str], nets: list[str],
    actions: list[str], bench_steps: list[str],
) -> dict[str, Any]:
    return {
        "hypothesis_id": hyp_id, "category": category, "confidence": confidence, "title": title,
        "physical_reasoning": reasoning, "evidence": evidence, "suspect_designators": designators,
        "suspect_nets": nets, "recommended_actions": actions, "bench_verification_steps": bench_steps,
    }


def _make_eco_item(
    item_id: str, tier: str, domain: str, title: str, plain_summary: str,
    finding_codes: list[str], designators: list[str], nets: list[str],
    execution_mode: str, params: dict[str, Any], adjustable_fields: list[str], risk_note: str,
) -> dict[str, Any]:
    """Emit an ECO proposal dict directly compatible with `ReshapeItem` in `plan_board_reshape`."""
    return {
        "item_id": item_id, "tier": tier, "domain": domain, "title": title, "plain_summary": plain_summary,
        "finding_codes": finding_codes, "designators": designators, "nets": nets,
        "automatable": execution_mode != "manual_only", "selected_by_default": tier == "P0_CRITICAL",
        "execution_mode": execution_mode, "params": params, "adjustable_fields": adjustable_fields, "risk_note": risk_note,
    }


def _format_lab_report_md(result: dict[str, Any]) -> str:
    lines = [
        "# RF-Pilot Lab Diagnostics & Root-Cause Attribution Report", "",
        f"- **Extraction Mode**: `{result.get('extraction_mode', 'symptom_text_only')}`",
        f"- **Detected Symptoms**: `{', '.join(result.get('detected_symptoms') or []) or 'none'}`",
    ]
    if result.get("project_path"):
        lines.append(f"- **Linked EasyEDA Project**: `{result['project_path']}`")
    if result.get("needs_scale_confirmation"):
        lines.append("- **Scale Notice**: Image scales were uncalibrated; absolute mV/GHz values are withheld.")
    lines.extend(["", "## Ranked Root-Cause Hypotheses", ""])
    for hyp in result.get("hypotheses") or []:
        lines.append(f"### #{hyp['rank']} [{hyp['confidence']:.0%}] {hyp['title']} (`{hyp['hypothesis_id']}`)")
        lines.append(f"- **Suspect Designators**: `{', '.join(hyp.get('suspect_designators') or ['(board not linked)'])}`")
        lines.append(f"- **Suspect Nets**: `{', '.join(hyp.get('suspect_nets') or ['(none)'])}`")
        lines.append(f"- **Physical Reasoning**: {hyp['physical_reasoning']}")
        for act in hyp.get("recommended_actions") or []:
            lines.append(f"  - Action: {act}")
        lines.append("")
    if result.get("eco_proposals"):
        lines.extend(["## Proposed ECOs (`plan_board_reshape`-Compatible)", ""])
        for eco in result["eco_proposals"]:
            lines.append(f"- **`{eco['item_id']}`** (`{eco['tier']}` / `{eco['execution_mode']}`): {eco['title']} — {eco['plain_summary']}")
    return "\n".join(lines) + "\n"


def diagnose_lab_symptom(
    project_path: str | Path | None = None,
    *,
    symptom_text: str = "",
    touchstone_path: str | Path | None = None,
    scope_csv_path: str | Path | None = None,
    waveform_image_path: str | Path | None = None,
    target_freq_ghz: float | None = None,
    volts_per_div: float | None = None,
    time_per_div_s: float | None = None,
    freq_start_ghz: float | None = None,
    freq_stop_ghz: float | None = None,
    observed_metrics: dict[str, Any] | None = None,
    out_dir: str | Path | None = None,
) -> dict[str, Any]:
    """Correlate bench measurements (Touchstone VNA, scope CSV, waveform screenshot, text) to PCB root causes."""
    ts_data = parse_touchstone(touchstone_path, target_freq_ghz=target_freq_ghz) if touchstone_path is not None else None
    csv_data = parse_scope_csv(scope_csv_path) if scope_csv_path is not None else None
    img_data = (
        analyze_waveform_image(
            waveform_image_path, volts_per_div=volts_per_div, time_per_div_s=time_per_div_s,
            freq_start_ghz=freq_start_ghz, freq_stop_ghz=freq_stop_ghz, observed_metrics=observed_metrics,
        )
        if waveform_image_path is not None else None
    )

    digest: dict[str, Any] | None = None
    linked_pcb: str | None = None
    if project_path is not None:
        _, digest, pcb_file = _load_board_digest(project_path)
        linked_pcb = str(pcb_file)

    ent = _extract_board_entities(digest)
    obs = dict(observed_metrics or {})
    txt = (symptom_text or "").lower()
    img_norm = (img_data or {}).get("normalized_metrics") or {}
    img_cal = (img_data or {}).get("calibrated_estimates") or {}

    needs_scale = bool((img_data or {}).get("needs_scale_confirmation", False))
    if img_data is not None:
        extraction_mode = str(img_data.get("extraction_mode", "pillow_pixel_heuristic"))
    elif ts_data is not None or csv_data is not None:
        extraction_mode = "deterministic_instrument_data"
    elif obs:
        extraction_mode = "multimodal_host_metrics"
    else:
        extraction_mode = "symptom_text_only"

    # Multi-channel symptom detection
    rf_flag = bool(
        (ts_data and (float(ts_data["min_s11_db"]) > -10.0 or (ts_data.get("s11_at_target_db") is not None and float(ts_data["s11_at_target_db"]) > -10.0) or (ts_data.get("freq_shift_mhz") is not None and abs(float(ts_data["freq_shift_mhz"])) > 25.0)))
        or img_norm.get("vna_s11_dip_detected") or (obs.get("s11_db") is not None and float(obs["s11_db"]) > -10.0)
        or re.search(r"s11|vswr|detun|antenna|return\s*loss|mismatch|回波损耗|驻波|天线|失谐|发射距离短|信号弱|不谐振", txt)
    )
    crossover_flag = bool(
        (csv_data and csv_data.get("crossover_deadband_detected")) or img_norm.get("crossover_deadband_detected")
        or obs.get("crossover_deadband") or re.search(r"crossover|deadband|zero.?cross|交越失真|死区|零点台阶", txt)
    )
    clipping_flag = bool(
        (csv_data and csv_data.get("clipping_detected")) or img_norm.get("clipping_detected")
        or obs.get("clipping_detected") or re.search(r"clip|saturat|rail|flat.?top|削顶|削底|饱和|限幅|偏置偏移", txt)
    )
    ringing_flag = bool(
        (csv_data and (csv_data.get("ringing_detected") or float(csv_data.get("overshoot_pct") or 0.0) >= 15.0))
        or img_norm.get("overshoot_ringing_detected") or obs.get("ringing_detected")
        or re.search(r"ringing|overshoot|oscillat|instab|振铃|过冲|自激|振荡", txt)
    )
    ripple_flag = bool(
        (csv_data and csv_data.get("ripple_pct_of_dc") is not None and float(csv_data["ripple_vpp"]) >= 0.05 and float(csv_data["ripple_pct_of_dc"]) >= 2.0 and not clipping_flag)
        or (obs.get("ripple_mv") is not None and float(obs["ripple_mv"]) >= 50.0)
        or re.search(r"ripple|power\s*noise|brownout|reset\s*loop|纹波|电源噪声|反复重启|掉电", txt)
    )
    thermal_flag = bool(
        re.search(r"overheat|hot|burn|thermal|no\s*power|dropout|voltage\s*drop|发烫|过热|无输出|电压偏低|掉压|lm317|ams1117", txt)
        or (obs.get("temp_c") is not None and float(obs["temp_c"]) >= 85.0)
    )
    symptoms = [n for n, on in (("rf_detuning_or_mismatch", rf_flag), ("crossover_deadband", crossover_flag), ("rail_clipping_or_bias_shift", clipping_flag), ("overshoot_or_ringing", ringing_flag), ("power_ripple_or_noise", ripple_flag), ("no_power_or_overheat", thermal_flag)) if on]

    hypotheses: list[dict[str, Any]] = []
    eco_proposals: list[dict[str, Any]] = []

    if rf_flag:
        rf_des = [str(m.get("designator")) for m in ent["rf_modules"] if m.get("designator")]
        rf_nets, match_des = [], []
        for ch in ent["rf_chains"]:
            anc_d = (ch.get("anchor_component") or {}).get("designator")
            if anc_d and anc_d not in rf_des:
                rf_des.append(str(anc_d))
            match_des.extend(str(c["designator"]) for c in (ch.get("series_components") or []) + (ch.get("shunt_components") or []) if c.get("designator"))
            for n in ch.get("nets") or []:
                ns = str(n.get("net_name") if isinstance(n, dict) else n)
                if ns and ns not in rf_nets:
                    rf_nets.append(ns)
        suspect_des = sorted(set(rf_des + match_des[:6]))
        ev, advice = [], "Tune Pi/L matching network values using Smith-chart Z_in and verify antenna clearance."
        if ts_data:
            ev.append(f"f_res={ts_data['f_res_ghz']:.4f} GHz (min S11={ts_data['min_s11_db']:.2f} dB, -10dB BW={ts_data['bw_10db_mhz']:.1f} MHz)")
            if ts_data.get("target_freq_ghz") is not None:
                shift, zt = float(ts_data["freq_shift_mhz"]), ts_data["z_in_at_target_ohm"]
                ev.append(f"At {ts_data['target_freq_ghz']:.3f} GHz: S11={ts_data['s11_at_target_db']:.2f} dB, VSWR={ts_data['vswr_at_target']:.2f}, Z_in={zt['r_ohm']:+.1f}{zt['x_ohm']:+.1f}j ohm (shift={shift:+.1f} MHz, {ts_data['impedance_diagnosis']})")
                if ts_data.get("detuning_direction") == "shifted_high":
                    advice = f"Resonance is {shift:+.1f} MHz HIGH ({ts_data['impedance_diagnosis']}). Increase shunt C or series L in the RF matching network (or lengthen radiating stub) to pull f_res down."
                elif ts_data.get("detuning_direction") == "shifted_low":
                    advice = f"Resonance is {shift:+.1f} MHz LOW ({ts_data['impedance_diagnosis']}). Check antenna keepout copper/enclosure loading and reduce shunt C / series L."
        elif img_cal.get("estimated_dip_freq_ghz") is not None:
            ev.append(f"Calibrated image dip at ~{img_cal['estimated_dip_freq_ghz']} GHz")
        elif img_norm.get("vna_s11_dip_detected"):
            ev.append(f"Unscaled VNA dip at normalized x={img_norm.get('dip_x_fraction')}")
        hypotheses.append(_make_hypothesis(
            "RF_ANTENNA_MATCH_DETUNING", "rf_matching_and_antenna", 0.92 if ts_data else 0.78,
            "RF Antenna / Matching Network Detuning or Impedance Mismatch",
            f"Measured return loss / resonant shift indicates reactive mismatch on the 50 ohm feedline. {advice}",
            ev or ["Symptom text indicates RF return loss / antenna mismatch."], suspect_des, rf_nets[:6],
            [advice, "Verify all-layer copper keepout (PROHIBIT) under PCB/module antenna.", "Confirm 50 ohm trace width against stackup and re-sweep S11."],
            ["Perform SOLT calibration at SMA/U.FL launch and re-sweep S11 <= -10 dB across target band."],
        ))
        eco_proposals.append(_make_eco_item(
            "ECO_LAB_RF_MATCH_TUNE", "P0_CRITICAL", "rf_si_emc",
            "Retune RF matching network & enforce antenna keepout clearance", advice,
            ["LAB_RF_S11_MISMATCH"], suspect_des, rf_nets[:6], "rf_or_diff_fix" if suspect_des else "manual_only",
            {"target_freq_ghz": target_freq_ghz, "measured_f_res_ghz": ts_data["f_res_ghz"] if ts_data else img_cal.get("estimated_dip_freq_ghz")},
            ["matching_series_value", "matching_shunt_value"], "Verify final matching values with VNA in target enclosure.",
        ))

    if crossover_flag:
        cb_des = [str(a.get("designator")) for a in ent["class_b_opamps"]]
        op_des = cb_des or [str(a.get("designator")) for a in ent["all_opamps"]]
        op_nets = _opamp_out_nets(ent["class_b_opamps"] or ent["all_opamps"], ent["virtual_gnd_nets"])[:6]
        ev = [f"Scope CSV crossover deadband ratio={csv_data['crossover_deadband_ratio']}" if (csv_data and csv_data.get("crossover_deadband_detected")) else "Flat zero-crossing dwell shelf detected in waveform/symptom."]
        if cb_des:
            ev.append(f"Board contains Class-B op-amp(s): {', '.join(cb_des)}")
        hypotheses.append(_make_hypothesis(
            "OPAMP_CLASS_B_CROSSOVER_DEADBAND", "analog_opamp_stage", 0.94 if cb_des else 0.84,
            "Single-Supply Class-B Op-Amp Crossover Deadband Distortion",
            "A flat horizontal plateau at zero/mid-supply crossing is the textbook signature of an LM321/LM358/LM324 Class-B push-pull output stage lacking quiescent bias current, especially on a single-supply virtual-GND node.",
            ev, op_des, op_nets,
            ["Add a 2.2k-4.7k ohm pull-down resistor from op-amp output to GND to force Class-A output bias.", "Or upgrade LM321/LM358 to rail-to-rail Class-AB op-amp (TL972IDR, TLV9062, OPA2376).", "Verify virtual-GND reference decoupling (100 nF + 10 uF)."],
            ["Probe OUT vs virtual GND at 1 kHz sine (500 mVpp) and verify smooth zero crossing."],
        ))
        eco_proposals.append(_make_eco_item(
            "ECO_LAB_FIX_CROSSOVER_DEADBAND", "P0_CRITICAL", "analog_integrity",
            "Eliminate op-amp crossover deadband (Class-A preload or BOM swap)",
            f"Add 3.3k ohm pull-down preload on {', '.join(op_des) or 'op-amp'} output or swap to rail-to-rail Class-AB op-amp (TL972/TLV9062).",
            ["LAB_OPAMP_CROSSOVER_DEADBAND"], op_des, op_nets, "bom_3way_sync" if cb_des else "sch_primitive_patch",
            {"suggested_preload_ohm": 3300.0, "suggested_replacement": "TLV9062 / TL972IDR"},
            ["preload_resistor_ohm", "replacement_part"], "Verify output sink current headroom before choosing preload R.",
        ))

    if clipping_flag:
        op_des = [str(a.get("designator")) for a in ent["all_opamps"]]
        gain_r = [str(r.get("designator")) for r in ent["high_gain_resistors"][:4]]
        s_des = sorted(set(op_des + gain_r + [str(c.get("designator")) for c in ent["ac_coupling_caps"][:2]]))
        s_nets = _opamp_out_nets(ent["all_opamps"], ent["virtual_gnd_nets"])[:6]
        src_clip = csv_data or img_norm
        side = "positive rail (top clipping)" if (src_clip.get("clipping_top_detected") and not src_clip.get("clipping_bottom_detected")) else ("negative/GND rail (bottom clipping)" if (src_clip.get("clipping_bottom_detected") and not src_clip.get("clipping_top_detected")) else "both rails")
        ev = [f"Scope CSV v_min={csv_data['v_min']:.3f}V, v_max={csv_data['v_max']:.3f}V, v_dc={csv_data['v_dc_mean']:.3f}V, top={csv_data['clipping_top_ratio']:.1%}, bot={csv_data['clipping_bottom_ratio']:.1%}"] if csv_data else [f"Waveform saturation on {side}."]
        hypotheses.append(_make_hypothesis(
            "ANALOG_RAIL_CLIPPING_OR_BIAS_SHIFT", "analog_headroom_and_bias", 0.90 if (csv_data or op_des) else 0.76,
            f"Amplifier Saturation / Rail Clipping ({side}) or DC Bias Shift",
            "Flat-topped/bottomed saturation occurs when gain * input amplitude exceeds output swing headroom, when virtual-GND bias drifts from Vcc/2, or when an LDO drops out.",
            ev, s_des, s_nets,
            ["Measure DC bias at op-amp IN+ and OUT pins (expect Vcc/2 on single-supply AC-coupled stages).", "Reduce feedback gain resistor (or verify trimmer setting) and simulate gain via `simulate_circuit_bode`."],
            ["Attenuate input by 6 dB; if clipping disappears, excess stage gain is confirmed."],
        ))
        eco_proposals.append(_make_eco_item(
            "ECO_LAB_ADJUST_GAIN_OR_BIAS", "P1_RECOMMENDED", "analog_integrity",
            "Adjust op-amp gain / virtual-GND bias to restore output headroom",
            f"Tune feedback/bias resistors ({', '.join(gain_r) or 'feedback divider'}) on {', '.join(op_des) or 'amplifier'} to prevent {side}.",
            ["LAB_ANALOG_RAIL_CLIPPING"], s_des, s_nets, "bom_3way_sync" if gain_r else "manual_only",
            {"clip_side": side}, ["feedback_resistor_ohm", "virtual_gnd_voltage"], "Verify target gain with `simulate_circuit_bode(value_overrides=...)` first.",
        ))

    if ringing_flag:
        s_des = sorted(set(str(a.get("designator")) for a in ent["all_opamps"] + ent["rf_modules"]))[:6]
        s_nets = _opamp_out_nets(ent["all_opamps"])[:6]
        ev = [f"Scope CSV overshoot={csv_data['overshoot_pct']:.1f}%, ringing={csv_data['ringing_detected']}" if csv_data else f"Image/symptom overshoot={img_norm.get('overshoot_pct', 'reported')}%."]
        hypotheses.append(_make_hypothesis(
            "UNDERDAMPED_RINGING_OR_INSTABILITY", "si_and_loop_stability", 0.86 if csv_data else 0.75,
            "Underdamped Trace Reflection, Capacitive-Load Ringing, or Low Phase Margin",
            "Steep-edge overshoot with damped oscillation points to an unterminated line, long scope ground-lead inductance, or an op-amp driving capacitive load without isolation/compensation.",
            ev, s_des, s_nets,
            ["Re-probe with a short ground spring (< 10 mm).", "Add 22-47 ohm series damping/isolation resistor or 10-47 pF feedback lead compensation cap."],
            ["Confirm step overshoot < 10% with short ground spring."],
        ))
        eco_proposals.append(_make_eco_item(
            "ECO_LAB_ADD_SERIES_DAMPING", "P1_RECOMMENDED", "rf_si_emc",
            "Add series damping / capacitive-load isolation resistor",
            "Insert 22-47 ohm series damping resistor at driver output and verify return-path continuity.",
            ["LAB_OVERSHOOT_RINGING"], s_des, s_nets, "sch_primitive_patch" if s_des else "manual_only",
            {"damping_resistor_ohm": 33.0}, ["damping_resistor_ohm", "feedback_comp_pf"], "Check rise-time budget on high-speed digital lines.",
        ))

    if ripple_flag:
        reg_des = [str(a.get("designator")) for a in ent["ldos_and_dcdcs"]][:6]
        rails = [str(pr.get("rail")) for pr in ent["power_rails"]]
        low_cap = [str(pr.get("rail")) for pr in ent["power_rails"] if len(pr.get("decoupling_and_bulk_caps") or []) < 2]
        ev = [f"Scope CSV DC={csv_data['v_dc_mean']:.3f}V, ripple={csv_data['ripple_vpp']*1e3:.1f} mVpp ({csv_data.get('ripple_pct_of_dc')}%)" if csv_data else f"Reported power ripple ({obs.get('ripple_mv', 'high')} mVpp)."]
        hypotheses.append(_make_hypothesis(
            "PDN_EXCESSIVE_POWER_RIPPLE", "power_pdn", 0.87,
            "Excessive Power-Rail Ripple / Insufficient PDN Decoupling",
            "High AC ripple on a DC rail stems from insufficient local bulk/ceramic decoupling, high ESR/ESL, or high-di/dt bursts starving an LDO/buck output.",
            ev, reg_des, (low_cap or rails)[:6],
            ["Add 10-22 uF X5R/X7R bulk + 100 nF decoupling directly at regulator and IC VCC pins.", "Verify LDO output cap ESR stability window (e.g. AMS1117)."],
            ["Measure ripple with 20 MHz BW limit and tip-and-barrel probing across output cap."],
        ))
        eco_proposals.append(_make_eco_item(
            "ECO_LAB_PDN_DECOUPLING", "P0_CRITICAL", "power_pdn",
            "Reinforce PDN bulk & high-frequency decoupling capacitors",
            f"Add 10uF + 100nF ceramic decoupling on power rail(s) {', '.join((low_cap or rails)[:4]) or 'VCC'}.",
            ["LAB_POWER_RIPPLE"], reg_des, (low_cap or rails)[:6], "sch_primitive_patch" if rails else "manual_only",
            {"bulk_cap": "10uF", "hf_cap": "100nF"}, ["bulk_cap_uf", "hf_cap_nf"], "Ensure capacitor voltage rating >= 2x rail voltage.",
        ))

    if thermal_flag:
        reg_des = [str(a.get("designator")) for a in ent["ldos_and_dcdcs"]][:6]
        rails = [str(pr.get("rail")) for pr in ent["power_rails"]][:6]
        hypotheses.append(_make_hypothesis(
            "LINEAR_REG_THERMAL_OR_DROPOUT", "power_thermal", 0.88 if reg_des else 0.72,
            "Linear Regulator Thermal Overload, Dropout Violation, or Rail Short",
            "Linear regulators (LM317/AMS1117) dissipate P = (Vin - Vout) * I_load and enter thermal shutdown or dropout when headroom is outside spec or downstream shorts overload the rail.",
            [f"Thermal/power failure reported; linked regulators: {reg_des or 'none'}."], reg_des, rails,
            ["Measure Vin, Vout, and current on a current-limited PSU.", "If P_diss > 0.5 W without heatsink, migrate to a synchronous buck converter.", "Verify LM317 ADJ divider and inspect for shorts/reversed caps."],
            ["Check power-off rail-to-GND resistance (> 100 ohm) and measure IR temperature under load."],
        ))
        eco_proposals.append(_make_eco_item(
            "ECO_LAB_POWER_TOPOLOGY_OR_THERMAL", "P0_CRITICAL", "power_pdn",
            "Mitigate linear regulator thermal overload / dropout",
            f"Review {', '.join(reg_des) or 'LDO'} thermal budget or swap to buck via `plan_power_topology_swap`.",
            ["LAB_POWER_THERMAL_OR_DROPOUT"], reg_des, rails, "manual_only", {"regulators": reg_des},
            ["target_regulator_topology"], "Always bring up suspect rails with a current-limited bench supply.",
        ))

    if not hypotheses:
        hypotheses.append(_make_hypothesis(
            "GENERAL_BENCH_TRIAGE", "general_triage", 0.45,
            "No Definitive Fault Signature Isolated — Structured Triage Needed",
            "Provided data did not breach automatic S11, clipping, crossover, ringing, or ripple thresholds. Provide Touchstone `.s1p`/`.s2p`, scope CSV, calibrated scales, or symptom description.",
            [symptom_text.strip() or "No explicit symptom keywords or threshold violations detected."],
            [str(a.get("designator")) for a in (digest or {}).get("active_components", [])[:4]],
            [str(pr.get("rail")) for pr in ent["power_rails"][:4]],
            ["Verify DC supply rails and quiescent current first.", "Capture raw CSV or Touchstone file for deterministic diagnostics."],
            ["Record Vin, Vout, and test-point waveforms with known V/div and s/div scales."],
        ))

    hypotheses.sort(key=lambda h: float(h.get("confidence", 0.0)), reverse=True)
    for idx, hyp in enumerate(hypotheses, start=1):
        hyp["rank"] = idx

    pitfall_hits = _query_optional_pitfalls(
        symptoms + ent["all_active_names"][:4] + ([symptom_text[:80]] if symptom_text else []),
        project_path=project_path,
    )
    result: dict[str, Any] = {
        "ok": True, "extraction_mode": extraction_mode, "needs_scale_confirmation": needs_scale,
        "project_path": linked_pcb, "detected_symptoms": symptoms,
        "measurements": {"touchstone": ts_data, "scope_csv": csv_data, "waveform_image": img_data, "observed_metrics": obs or None},
        "board_context": {
            "linked": digest is not None,
            "active_count": len((digest or {}).get("active_components") or []),
            "power_rails": [pr.get("rail") for pr in ent["power_rails"]],
            "rf_chain_count": len(ent["rf_chains"]),
        },
        "hypotheses": hypotheses, "eco_proposals": eco_proposals, "related_pitfalls": pitfall_hits, "artifacts": {},
    }
    if out_dir is not None:
        out_p = Path(out_dir)
        out_p.mkdir(parents=True, exist_ok=True)
        json_p, md_p = out_p / "lab_diagnosis.json", out_p / "lab_diagnosis_report.md"
        json_p.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        md_p.write_text(_format_lab_report_md(result), encoding="utf-8")
        result["artifacts"] = {"json_path": str(json_p), "report_md_path": str(md_p)}
    return result
