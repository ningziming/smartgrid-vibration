#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Unified 16-dimensional feature extraction for SmartGrid Vibration ML pipeline.

Supports both:
1. Formal protocol telemetry streams (W20 waveform + F34 MCU feature + H20 MCU health)
2. Legacy 8-byte / 4-column CSV streams (time_s, ax_g, ay_g, az_g)

Note on data boundaries (per AGENTS.md):
- Feature extraction does not modify raw CSV or binary files.
- Features are computed causally on sliding windows for real-time online inference.
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

FEATURE_NAMES: Tuple[str, ...] = (
    "rms_x_g",
    "rms_y_g",
    "rms_z_g",
    "total_rms_g",
    "peak_x_g",
    "peak_y_g",
    "peak_z_g",
    "max_peak_g",
    "crest_factor_max",
    "wave_kurtosis_yz",
    "main_freq_hz",
    "freq_valid_ratio",
    "yz_energy_balance",
    "yz_planar_coupling",
    "attitude_tilt_deg",
    "rms_trend_slope_gps",
)

REGIME_NAMES: Tuple[str, ...] = (
    "Stationary",
    "MicroVibration",
    "Galloping",
    "TransientImpact",
    "AttitudeTilt",
)

REGIME_LABELS_ZH: Dict[str, str] = {
    "Stationary": "静止本底",
    "MicroVibration": "微风微振",
    "Galloping": "大幅舞动",
    "TransientImpact": "瞬态冲击",
    "AttitudeTilt": "姿态异常",
}

ALERT_LEVELS: Tuple[str, ...] = (
    "Normal",
    "Attention",
    "Warning",
    "Critical",
)

ALERT_LABELS_ZH: Dict[str, str] = {
    "Normal": "正常",
    "Attention": "关注",
    "Warning": "预警",
    "Critical": "告警",
}


@dataclass
class WaveSampleInput:
    time_s: float
    ax_g: float
    ay_g: float
    az_g: float
    dynamic_x_g: float = 0.0
    dynamic_y_g: float = 0.0
    dynamic_z_g: float = 0.0
    has_dynamic: bool = False
    formal: bool = True
    valid: bool = True


@dataclass
class FeatureFrameInput:
    time_s: float
    peak_x_g: float = 0.0
    peak_y_g: float = 0.0
    peak_z_g: float = 0.0
    rms_x_g: float = 0.0
    rms_y_g: float = 0.0
    rms_z_g: float = 0.0
    freq_x_hz: float = 0.0
    freq_y_hz: float = 0.0
    freq_z_hz: float = 0.0
    main_freq_hz: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    dominant_axis: int = 255
    flags: int = 0
    valid: bool = True

    @property
    def calibrated(self) -> bool:
        return (self.flags & 1) != 0

    @property
    def attitude_valid(self) -> bool:
        return (self.flags & 2) != 0

    @property
    def motion_active(self) -> bool:
        return (self.flags & 4) != 0

    @property
    def main_freq_valid(self) -> bool:
        return (self.flags & 8) != 0

    @property
    def freq_x_valid(self) -> bool:
        return (self.flags & 16) != 0

    @property
    def freq_y_valid(self) -> bool:
        return (self.flags & 32) != 0

    @property
    def freq_z_valid(self) -> bool:
        return (self.flags & 64) != 0

    @property
    def calibration_failed(self) -> bool:
        return (self.flags & 128) != 0


@dataclass
class HealthFrameInput:
    time_s: float
    sensor_state: int = 1
    sensor_error: int = 0
    read_errors: int = 0
    sampling_gaps: int = 0
    fft_sequence: int = 0
    fft_age_ms: int = 0
    quality: int = 7
    saturation: int = 0


@dataclass
class ExtractedFeatureSnapshot:
    time_s: float
    features: List[float]
    calibrated: bool
    attitude_valid: bool
    sensor_ok: bool
    saturation: int
    formal: bool
    baseline_roll_deg: float
    baseline_pitch_deg: float

    def to_dict(self) -> Dict[str, float]:
        result = {name: val for name, val in zip(FEATURE_NAMES, self.features)}
        result["time_s"] = self.time_s
        return result


class StreamingFeatureExtractor:
    """
    Causal sliding-window feature extractor matching the C# upper-computer engine.
    Maintains:
    - Recent 20 waveform samples (~2.0s at 10Hz) for waveform kurtosis & fallback Peak/RMS
    - Recent 6 RMS points (~5-6s) for linear trend slope estimation
    - Adaptive initial stationary attitude reference (Roll0, Pitch0)
    """

    WAVE_WINDOW = 20
    TREND_WINDOW = 6

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._waves: List[WaveSampleInput] = []
        self._rms_history: List[Tuple[float, float]] = []
        self._last_feature: Optional[FeatureFrameInput] = None
        self._last_health: Optional[HealthFrameInput] = None
        self._ref_roll: Optional[float] = None
        self._ref_pitch: Optional[float] = None
        self._ref_count: int = 0

    def update_health(self, health: HealthFrameInput) -> None:
        self._last_health = health

    def update_feature(self, feat: FeatureFrameInput) -> Optional[ExtractedFeatureSnapshot]:
        self._last_feature = feat
        if feat.valid and feat.calibrated and feat.attitude_valid and not feat.calibration_failed:
            total_rms = math.sqrt(
                feat.rms_x_g * feat.rms_x_g
                + feat.rms_y_g * feat.rms_y_g
                + feat.rms_z_g * feat.rms_z_g
            )
            # Lock or gently update reference attitude during initial low-vibration stationary frames
            if self._ref_roll is None or (self._ref_count < 15 and total_rms < 0.008):
                if self._ref_roll is None:
                    self._ref_roll = feat.roll_deg
                    self._ref_pitch = feat.pitch_deg
                    self._ref_count = 1
                else:
                    alpha = 1.0 / (self._ref_count + 1)
                    self._ref_roll = (1.0 - alpha) * self._ref_roll + alpha * feat.roll_deg
                    assert self._ref_pitch is not None
                    self._ref_pitch = (1.0 - alpha) * self._ref_pitch + alpha * feat.pitch_deg
                    self._ref_count += 1
        return self._build_snapshot(feat.time_s, formal=True)

    def update_wave(self, wave: WaveSampleInput) -> Optional[ExtractedFeatureSnapshot]:
        if not wave.valid:
            return None
        self._waves.append(wave)
        if len(self._waves) > self.WAVE_WINDOW:
            self._waves.pop(0)
        # In legacy mode (or before first feature frame if non-formal), emit snapshot every 5 samples
        if not wave.formal and len(self._waves) >= 10:
            return self._build_snapshot(wave.time_s, formal=False)
        return None

    def _compute_wave_kurtosis_yz(self) -> float:
        if len(self._waves) < 6:
            return 1.5
        vals: List[float] = []
        if self._waves[-1].has_dynamic:
            for w in self._waves:
                vals.append(math.hypot(w.dynamic_y_g, w.dynamic_z_g))
        else:
            mean_y = sum(w.ay_g for w in self._waves) / len(self._waves)
            mean_z = sum(w.az_g for w in self._waves) / len(self._waves)
            for w in self._waves:
                vals.append(math.hypot(w.ay_g - mean_y, w.az_g - mean_z))
        mean_v = sum(vals) / len(vals)
        centered = [v - mean_v for v in vals]
        m2 = sum(c * c for c in centered) / len(centered)
        if m2 < 1e-10:
            return 1.5
        m4 = sum(c * c * c * c for c in centered) / len(centered)
        kurt = m4 / (m2 * m2)
        return max(1.0, min(15.0, kurt))

    def _compute_rms_trend_slope(self, time_s: float, total_rms: float) -> float:
        if self._rms_history and time_s < self._rms_history[-1][0]:
            self._rms_history.clear()
        if not self._rms_history or (time_s - self._rms_history[-1][0]) >= 0.4:
            self._rms_history.append((time_s, total_rms))
            while len(self._rms_history) > self.TREND_WINDOW:
                self._rms_history.pop(0)
        n = len(self._rms_history)
        if n < 2:
            return 0.0
        t0 = self._rms_history[0][0]
        ts = [p[0] - t0 for p in self._rms_history]
        ys = [p[1] for p in self._rms_history]
        span = ts[-1] - ts[0]
        if span < 0.2:
            return 0.0
        mean_t = sum(ts) / n
        mean_y = sum(ys) / n
        num = sum((t - mean_t) * (y - mean_y) for t, y in zip(ts, ys))
        den = sum((t - mean_t) ** 2 for t in ts)
        if den < 1e-9:
            return 0.0
        slope = num / den
        return max(-0.5, min(0.5, slope))

    def _build_snapshot(self, time_s: float, formal: bool) -> Optional[ExtractedFeatureSnapshot]:
        sensor_ok = True
        saturation = 0
        if self._last_health is not None:
            sensor_ok = (
                self._last_health.sensor_state == 1
                and self._last_health.sensor_error == 0
                and (time_s - self._last_health.time_s) <= 3.0
            )
            saturation = self._last_health.saturation

        if formal:
            f = self._last_feature
            if f is None:
                return None
            rms_x = max(0.0, f.rms_x_g)
            rms_y = max(0.0, f.rms_y_g)
            rms_z = max(0.0, f.rms_z_g)
            peak_x = max(0.0, f.peak_x_g)
            peak_y = max(0.0, f.peak_y_g)
            peak_z = max(0.0, f.peak_z_g)
            main_freq = f.main_freq_hz if f.main_freq_valid else 0.0
            valid_flags = (
                (1 if f.main_freq_valid else 0)
                + (1 if f.freq_x_valid else 0)
                + (1 if f.freq_y_valid else 0)
                + (1 if f.freq_z_valid else 0)
            )
            freq_valid_ratio = valid_flags / 4.0
            ref_r = self._ref_roll if self._ref_roll is not None else 0.0
            ref_p = self._ref_pitch if self._ref_pitch is not None else 0.0
            d_roll = f.roll_deg - ref_r
            d_pitch = f.pitch_deg - ref_p
            attitude_tilt = math.hypot(d_roll, d_pitch)
            calibrated = f.calibrated and not f.calibration_failed
            attitude_valid = f.attitude_valid
        else:
            if not self._waves:
                return None
            n = len(self._waves)
            mx = sum(w.ax_g for w in self._waves) / n
            my = sum(w.ay_g for w in self._waves) / n
            mz = sum(w.az_g for w in self._waves) / n
            dx = [abs(w.ax_g - mx) for w in self._waves]
            dy = [abs(w.ay_g - my) for w in self._waves]
            dz = [abs(w.az_g - mz) for w in self._waves]
            peak_x = max(dx)
            peak_y = max(dy)
            peak_z = max(dz)
            rms_x = math.sqrt(sum(v * v for v in dx) / n)
            rms_y = math.sqrt(sum(v * v for v in dy) / n)
            rms_z = math.sqrt(sum(v * v for v in dz) / n)
            main_freq = 0.0
            freq_valid_ratio = 0.0
            attitude_tilt = 0.0
            calibrated = True
            attitude_valid = True
            ref_r = 0.0
            ref_p = 0.0

        total_rms = math.sqrt(rms_x * rms_x + rms_y * rms_y + rms_z * rms_z)
        max_peak = max(peak_x, peak_y, peak_z)

        cx = peak_x / max(rms_x, 0.0005)
        cy = peak_y / max(rms_y, 0.0005)
        cz = peak_z / max(rms_z, 0.0005)
        crest_factor_max = min(20.0, max(cx, cy, cz))

        wave_kurtosis_yz = self._compute_wave_kurtosis_yz()
        yz_energy_balance = rms_y / (rms_y + rms_z + 0.0005)
        yz_planar_coupling = (2.0 * rms_y * rms_z) / (rms_y * rms_y + rms_z * rms_z + 1e-6)
        rms_trend_slope = self._compute_rms_trend_slope(time_s, total_rms)

        vec = [
            rms_x,
            rms_y,
            rms_z,
            total_rms,
            peak_x,
            peak_y,
            peak_z,
            max_peak,
            crest_factor_max,
            wave_kurtosis_yz,
            main_freq,
            freq_valid_ratio,
            yz_energy_balance,
            yz_planar_coupling,
            attitude_tilt,
            rms_trend_slope,
        ]
        return ExtractedFeatureSnapshot(
            time_s=time_s,
            features=vec,
            calibrated=calibrated,
            attitude_valid=attitude_valid,
            sensor_ok=sensor_ok,
            saturation=saturation,
            formal=formal,
            baseline_roll_deg=ref_r,
            baseline_pitch_deg=ref_p,
        )


def extract_snapshots_from_telemetry_csv(csv_path: str) -> List[ExtractedFeatureSnapshot]:
    """
    Reads an experiment `telemetry.csv` (or legacy 4-column CSV) without mutating it,
    and returns the sequence of extracted feature snapshots.
    """
    extractor = StreamingFeatureExtractor()
    snapshots: List[ExtractedFeatureSnapshot] = []
    with open(csv_path, "r", encoding="utf-8-sig") as fp:
        reader = csv.DictReader(fp)
        if reader.fieldnames is None:
            return snapshots
        is_experiment_csv = "kind" in reader.fieldnames
        for row in reader:
            if not is_experiment_csv:
                w = WaveSampleInput(
                    time_s=float(row["time_s"]),
                    ax_g=float(row["ax_g"]),
                    ay_g=float(row["ay_g"]),
                    az_g=float(row["az_g"]),
                    formal=False,
                    valid=True,
                )
                snap = extractor.update_wave(w)
                if snap is not None:
                    snapshots.append(snap)
                continue

            kind = row.get("kind", "")
            t = float(row["time_s"]) if row.get("time_s") else 0.0
            if kind == "wave":
                w = WaveSampleInput(
                    time_s=float(row["sample_time_s"]) if row.get("sample_time_s") else t,
                    ax_g=float(row["ax_g"]) if row.get("ax_g") else 0.0,
                    ay_g=float(row["ay_g"]) if row.get("ay_g") else 0.0,
                    az_g=float(row["az_g"]) if row.get("az_g") else 0.0,
                    dynamic_x_g=float(row["dynamic_x_g"]) if row.get("dynamic_x_g") else 0.0,
                    dynamic_y_g=float(row["dynamic_y_g"]) if row.get("dynamic_y_g") else 0.0,
                    dynamic_z_g=float(row["dynamic_z_g"]) if row.get("dynamic_z_g") else 0.0,
                    has_dynamic=row.get("has_dynamic") == "1",
                    formal=row.get("formal") == "1",
                    valid=row.get("valid") == "1",
                )
                snap = extractor.update_wave(w)
                if snap is not None:
                    snapshots.append(snap)
            elif kind == "health":
                h = HealthFrameInput(
                    time_s=t,
                    sensor_state=int(float(row["sensor_state"])) if row.get("sensor_state") else 1,
                    sensor_error=int(float(row["sensor_error"])) if row.get("sensor_error") else 0,
                    read_errors=int(float(row["read_errors"])) if row.get("read_errors") else 0,
                    sampling_gaps=int(float(row["sampling_gaps"])) if row.get("sampling_gaps") else 0,
                    fft_sequence=int(float(row["fft_sequence"])) if row.get("fft_sequence") else 0,
                    fft_age_ms=int(float(row["fft_age_ms"])) if row.get("fft_age_ms") else 0,
                    quality=int(float(row["quality"])) if row.get("quality") else 7,
                    saturation=int(float(row["saturation"])) if row.get("saturation") else 0,
                )
                extractor.update_health(h)
            elif kind == "feature":
                f = FeatureFrameInput(
                    time_s=t,
                    peak_x_g=float(row["peak_x_g"]) if row.get("peak_x_g") else 0.0,
                    peak_y_g=float(row["peak_y_g"]) if row.get("peak_y_g") else 0.0,
                    peak_z_g=float(row["peak_z_g"]) if row.get("peak_z_g") else 0.0,
                    rms_x_g=float(row["rms_x_g"]) if row.get("rms_x_g") else 0.0,
                    rms_y_g=float(row["rms_y_g"]) if row.get("rms_y_g") else 0.0,
                    rms_z_g=float(row["rms_z_g"]) if row.get("rms_z_g") else 0.0,
                    freq_x_hz=float(row["freq_x_hz"]) if row.get("freq_x_hz") else 0.0,
                    freq_y_hz=float(row["freq_y_hz"]) if row.get("freq_y_hz") else 0.0,
                    freq_z_hz=float(row["freq_z_hz"]) if row.get("freq_z_hz") else 0.0,
                    main_freq_hz=float(row["main_freq_hz"]) if row.get("main_freq_hz") else 0.0,
                    roll_deg=float(row["roll_deg"]) if row.get("roll_deg") else 0.0,
                    pitch_deg=float(row["pitch_deg"]) if row.get("pitch_deg") else 0.0,
                    dominant_axis=int(float(row["dominant_axis"])) if row.get("dominant_axis") else 255,
                    flags=int(float(row["flags"])) if row.get("flags") else 0,
                    valid=row.get("valid") == "1",
                )
                snap = extractor.update_feature(f)
                if snap is not None:
                    snapshots.append(snap)
    return snapshots
