#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Machine Learning Models & Real-Time Early Warning Engine for SmartGrid Vibration.

Components:
1. MahalanobisAnomalyDetector: Unsupervised baseline anomaly scoring fitted on real stationary recordings.
2. MlpRegimeClassifier: 2-layer neural network (16 -> 24 ReLU -> 5 Softmax) trained with Adam + L2 decay.
3. MarkovRegimeTracker: Recursive Bayesian HMM filter for temporal regime probability smoothing.
4. HoltLinearForecaster: Double exponential state-space forecaster for 5-second ahead RMS & risk prediction.
5. SmartGridMlPipeline: End-to-end streaming state estimation and 4-stage early warning engine.
"""

from __future__ import annotations

import json
import math
import random
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

from feature_engineering import (
    ALERT_LABELS_ZH,
    ALERT_LEVELS,
    ExtractedFeatureSnapshot,
    FEATURE_NAMES,
    REGIME_LABELS_ZH,
    REGIME_NAMES,
    StreamingFeatureExtractor,
)


@dataclass
class MlPredictionResult:
    time_s: float
    regime_index: int
    regime_name: str
    regime_label_zh: str
    confidence: float
    probabilities: List[float]
    anomaly_score: float
    mahalanobis_distance: float
    current_total_rms_g: float
    forecast_rms_5s_g: float
    rms_trend_slope_gps: float
    alert_level_index: int
    alert_level: str
    alert_label_zh: str
    warning_message: str
    is_predictive_early_warning: bool
    gated_by_hardware: bool

    def to_dict(self) -> Dict[str, Any]:
        return {
            "time_s": round(self.time_s, 4),
            "regime_index": self.regime_index,
            "regime_name": self.regime_name,
            "regime_label_zh": self.regime_label_zh,
            "confidence": round(self.confidence, 4),
            "probabilities": [round(p, 4) for p in self.probabilities],
            "anomaly_score": round(self.anomaly_score, 4),
            "mahalanobis_distance": round(self.mahalanobis_distance, 4),
            "current_total_rms_g": round(self.current_total_rms_g, 6),
            "forecast_rms_5s_g": round(self.forecast_rms_5s_g, 6),
            "rms_trend_slope_gps": round(self.rms_trend_slope_gps, 6),
            "alert_level_index": self.alert_level_index,
            "alert_level": self.alert_level,
            "alert_label_zh": self.alert_label_zh,
            "warning_message": self.warning_message,
            "is_predictive_early_warning": self.is_predictive_early_warning,
            "gated_by_hardware": self.gated_by_hardware,
        }


class MahalanobisAnomalyDetector:
    """
    Diagonal Mahalanobis baseline anomaly detector over core physical stability channels:
    indices [0: rms_x, 1: rms_y, 2: rms_z, 3: total_rms, 7: max_peak, 14: attitude_tilt_deg]
    """

    ACTIVE_INDICES: Tuple[int, ...] = (0, 1, 2, 3, 7, 14)
    MIN_SCALES: Tuple[float, ...] = (0.0006, 0.0006, 0.0008, 0.0010, 0.0020, 0.50)

    def __init__(
        self,
        mean: Optional[List[float]] = None,
        scale: Optional[List[float]] = None,
        deadzone_d: float = 2.2,
        sigma_d: float = 8.5,
    ) -> None:
        self.mean = mean or [0.0014, 0.0014, 0.0019, 0.0028, 0.0052, 0.25]
        self.scale = scale or [0.0006, 0.0006, 0.0008, 0.0010, 0.0020, 0.50]
        self.deadzone_d = deadzone_d
        self.sigma_d = sigma_d

    def fit(self, stationary_vectors: Sequence[Sequence[float]]) -> None:
        if not stationary_vectors:
            return
        n = len(stationary_vectors)
        new_mean: List[float] = []
        new_scale: List[float] = []
        for k, idx in enumerate(self.ACTIVE_INDICES):
            vals = sorted(float(v[idx]) for v in stationary_vectors)
            # Trimmed mean & robust spread (inner 90%) to resist occasional startup transients
            lo = int(0.05 * n)
            hi = max(lo + 1, int(0.95 * n))
            trimmed = vals[lo:hi]
            m = sum(trimmed) / len(trimmed)
            var = sum((x - m) ** 2 for x in trimmed) / max(1, len(trimmed) - 1)
            s = max(self.MIN_SCALES[k], math.sqrt(var) * 2.5)
            new_mean.append(m)
            new_scale.append(s)
        self.mean = new_mean
        self.scale = new_scale

    def score(self, features: Sequence[float]) -> Tuple[float, float]:
        """Returns (mahalanobis_distance, anomaly_score in [0, 1])."""
        sq_sum = 0.0
        for k, idx in enumerate(self.ACTIVE_INDICES):
            diff = max(0.0, float(features[idx]) - self.mean[k])
            z = diff / max(1e-6, self.scale[k])
            sq_sum += z * z
        dist = math.sqrt(sq_sum / len(self.ACTIVE_INDICES))
        excess = max(0.0, dist - self.deadzone_d)
        anom = 1.0 - math.exp(-(excess * excess) / (2.0 * self.sigma_d * self.sigma_d))
        return dist, max(0.0, min(1.0, anom))

    def to_dict(self) -> Dict[str, Any]:
        return {
            "active_indices": list(self.ACTIVE_INDICES),
            "mean": [round(x, 6) for x in self.mean],
            "scale": [round(x, 6) for x in self.scale],
            "deadzone_d": self.deadzone_d,
            "sigma_d": self.sigma_d,
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "MahalanobisAnomalyDetector":
        return cls(
            mean=list(data["mean"]),
            scale=list(data["scale"]),
            deadzone_d=float(data.get("deadzone_d", 2.2)),
            sigma_d=float(data.get("sigma_d", 8.5)),
        )


class MlpRegimeClassifier:
    """
    2-Layer Neural Network (MLP: 16 -> 24 ReLU -> 5 Softmax) with Z-score standardization
    and mini-batch Adam optimizer + L2 weight decay.
    """

    def __init__(
        self,
        input_dim: int = 16,
        hidden_dim: int = 24,
        num_classes: int = 5,
        seed: int = 42,
    ) -> None:
        self.input_dim = input_dim
        self.hidden_dim = hidden_dim
        self.num_classes = num_classes
        rng = random.Random(seed)

        self.feature_mean: List[float] = [0.0] * input_dim
        self.feature_std: List[float] = [1.0] * input_dim

        scale1 = math.sqrt(2.0 / input_dim)
        self.w1: List[List[float]] = [
            [rng.gauss(0.0, scale1) for _ in range(input_dim)]
            for _ in range(hidden_dim)
        ]
        self.b1: List[float] = [0.0] * hidden_dim

        scale2 = math.sqrt(2.0 / hidden_dim)
        self.w2: List[List[float]] = [
            [rng.gauss(0.0, scale2) for _ in range(hidden_dim)]
            for _ in range(num_classes)
        ]
        self.b2: List[float] = [0.0] * num_classes

    def fit_normalizer(self, X: Sequence[Sequence[float]]) -> None:
        n = len(X)
        if n == 0:
            return
        for j in range(self.input_dim):
            mean_j = sum(row[j] for row in X) / n
            var_j = sum((row[j] - mean_j) ** 2 for row in X) / max(1, n - 1)
            std_j = max(1e-4, math.sqrt(var_j))
            self.feature_mean[j] = mean_j
            self.feature_std[j] = std_j

    def normalize(self, x: Sequence[float]) -> List[float]:
        return [
            max(-8.0, min(8.0, (float(x[j]) - self.feature_mean[j]) / self.feature_std[j]))
            for j in range(self.input_dim)
        ]

    @staticmethod
    def _softmax(logits: Sequence[float]) -> List[float]:
        m = max(logits)
        exps = [math.exp(max(-40.0, min(40.0, z - m))) for z in logits]
        s = sum(exps)
        return [e / s for e in exps]

    def forward(self, x: Sequence[float]) -> Tuple[List[float], List[float], List[float]]:
        x_norm = self.normalize(x)
        h: List[float] = [0.0] * self.hidden_dim
        for i in range(self.hidden_dim):
            z = self.b1[i]
            row = self.w1[i]
            for j in range(self.input_dim):
                z += row[j] * x_norm[j]
            h[i] = z if z > 0.0 else 0.0

        logits: List[float] = [0.0] * self.num_classes
        for k in range(self.num_classes):
            z = self.b2[k]
            row = self.w2[k]
            for i in range(self.hidden_dim):
                z += row[i] * h[i]
            logits[k] = z

        probs = self._softmax(logits)
        return x_norm, h, probs

    def predict_proba(self, x: Sequence[float]) -> List[float]:
        _, _, probs = self.forward(x)
        return probs

    def predict(self, x: Sequence[float]) -> int:
        probs = self.predict_proba(x)
        best_idx = 0
        best_val = probs[0]
        for k in range(1, len(probs)):
            if probs[k] > best_val:
                best_val = probs[k]
                best_idx = k
        return best_idx

    def fit(
        self,
        X: Sequence[Sequence[float]],
        y: Sequence[int],
        epochs: int = 90,
        lr: float = 0.012,
        weight_decay: float = 1e-4,
        batch_size: int = 32,
        seed: int = 42,
    ) -> List[float]:
        self.fit_normalizer(X)
        n = len(X)
        indices = list(range(n))
        rng = random.Random(seed)

        # Adam state
        m_w1 = [[0.0] * self.input_dim for _ in range(self.hidden_dim)]
        v_w1 = [[0.0] * self.input_dim for _ in range(self.hidden_dim)]
        m_b1 = [0.0] * self.hidden_dim
        v_b1 = [0.0] * self.hidden_dim

        m_w2 = [[0.0] * self.hidden_dim for _ in range(self.num_classes)]
        v_w2 = [[0.0] * self.hidden_dim for _ in range(self.num_classes)]
        m_b2 = [0.0] * self.num_classes
        v_b2 = [0.0] * self.num_classes

        beta1 = 0.9
        beta2 = 0.999
        eps = 1e-8
        step = 0
        loss_history: List[float] = []

        for _epoch in range(epochs):
            rng.shuffle(indices)
            epoch_loss = 0.0
            for start in range(0, n, batch_size):
                batch_idx = indices[start : start + batch_size]
                bsz = len(batch_idx)
                step += 1

                gw1 = [[0.0] * self.input_dim for _ in range(self.hidden_dim)]
                gb1 = [0.0] * self.hidden_dim
                gw2 = [[0.0] * self.hidden_dim for _ in range(self.num_classes)]
                gb2 = [0.0] * self.num_classes

                for idx in batch_idx:
                    x_norm, h, probs = self.forward(X[idx])
                    target = y[idx]
                    epoch_loss += -math.log(max(1e-12, probs[target]))

                    dlogits = [probs[k] - (1.0 if k == target else 0.0) for k in range(self.num_classes)]
                    for k in range(self.num_classes):
                        dl = dlogits[k]
                        gb2[k] += dl
                        for i in range(self.hidden_dim):
                            gw2[k][i] += dl * h[i]

                    for i in range(self.hidden_dim):
                        if h[i] <= 0.0:
                            continue
                        dh = 0.0
                        for k in range(self.num_classes):
                            dh += dlogits[k] * self.w2[k][i]
                        gb1[i] += dh
                        for j in range(self.input_dim):
                            gw1[i][j] += dh * x_norm[j]

                bc1 = 1.0 - (beta1 ** step)
                bc2 = 1.0 - (beta2 ** step)
                eff_lr = lr * math.sqrt(bc2) / bc1

                for k in range(self.num_classes):
                    g_b = gb2[k] / bsz
                    m_b2[k] = beta1 * m_b2[k] + (1.0 - beta1) * g_b
                    v_b2[k] = beta2 * v_b2[k] + (1.0 - beta2) * (g_b * g_b)
                    self.b2[k] -= eff_lr * m_b2[k] / (math.sqrt(v_b2[k]) + eps)
                    for i in range(self.hidden_dim):
                        g_w = (gw2[k][i] / bsz) + weight_decay * self.w2[k][i]
                        m_w2[k][i] = beta1 * m_w2[k][i] + (1.0 - beta1) * g_w
                        v_w2[k][i] = beta2 * v_w2[k][i] + (1.0 - beta2) * (g_w * g_w)
                        self.w2[k][i] -= eff_lr * m_w2[k][i] / (math.sqrt(v_w2[k][i]) + eps)

                for i in range(self.hidden_dim):
                    g_b = gb1[i] / bsz
                    m_b1[i] = beta1 * m_b1[i] + (1.0 - beta1) * g_b
                    v_b1[i] = beta2 * v_b1[i] + (1.0 - beta2) * (g_b * g_b)
                    self.b1[i] -= eff_lr * m_b1[i] / (math.sqrt(v_b1[i]) + eps)
                    for j in range(self.input_dim):
                        g_w = (gw1[i][j] / bsz) + weight_decay * self.w1[i][j]
                        m_w1[i][j] = beta1 * m_w1[i][j] + (1.0 - beta1) * g_w
                        v_w1[i][j] = beta2 * v_w1[i][j] + (1.0 - beta2) * (g_w * g_w)
                        self.w1[i][j] -= eff_lr * m_w1[i][j] / (math.sqrt(v_w1[i][j]) + eps)

            loss_history.append(epoch_loss / max(1, n))
        return loss_history

    def to_dict(self) -> Dict[str, Any]:
        return {
            "input_dim": self.input_dim,
            "hidden_dim": self.hidden_dim,
            "num_classes": self.num_classes,
            "feature_mean": [round(x, 6) for x in self.feature_mean],
            "feature_std": [round(x, 6) for x in self.feature_std],
            "w1": [[round(v, 6) for v in row] for row in self.w1],
            "b1": [round(x, 6) for x in self.b1],
            "w2": [[round(v, 6) for v in row] for row in self.w2],
            "b2": [round(x, 6) for x in self.b2],
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "MlpRegimeClassifier":
        obj = cls(
            input_dim=int(data["input_dim"]),
            hidden_dim=int(data["hidden_dim"]),
            num_classes=int(data["num_classes"]),
        )
        obj.feature_mean = [float(x) for x in data["feature_mean"]]
        obj.feature_std = [float(x) for x in data["feature_std"]]
        obj.w1 = [[float(v) for v in row] for row in data["w1"]]
        obj.b1 = [float(x) for x in data["b1"]]
        obj.w2 = [[float(v) for v in row] for row in data["w2"]]
        obj.b2 = [float(x) for x in data["b2"]]
        return obj


class MarkovRegimeTracker:
    """
    Bayesian Hidden Markov Model (HMM) posterior filter for smooth regime tracking
    while retaining fast response to transient impacts.
    """

    DEFAULT_TRANSITION: List[List[float]] = [
        # To: Stat, Micro, Gallop, Impact, Tilt
        [0.82, 0.10, 0.02, 0.04, 0.02],  # From Stationary
        [0.10, 0.76, 0.08, 0.04, 0.02],  # From MicroVibration
        [0.03, 0.11, 0.80, 0.04, 0.02],  # From Galloping
        [0.18, 0.22, 0.15, 0.40, 0.05],  # From TransientImpact (decays quickly after shock)
        [0.08, 0.07, 0.05, 0.05, 0.75],  # From AttitudeTilt
    ]

    def __init__(self, transition: Optional[List[List[float]]] = None) -> None:
        self.transition = transition or [list(r) for r in self.DEFAULT_TRANSITION]
        self.posterior: List[float] = [1.0, 0.0, 0.0, 0.0, 0.0]
        self._initialized = False

    def reset(self) -> None:
        self.posterior = [1.0, 0.0, 0.0, 0.0, 0.0]
        self._initialized = False

    def update(self, likelihood: Sequence[float]) -> List[float]:
        k_count = len(likelihood)
        if not self._initialized:
            self.posterior = list(likelihood)
            self._initialized = True
            return list(self.posterior)

        prior = [0.0] * k_count
        for j in range(k_count):
            s = 0.0
            for i in range(k_count):
                s += self.posterior[i] * self.transition[i][j]
            prior[j] = s

        # Blend prior with emission likelihood (exponentiated for crisp responsivity)
        unnorm = [max(1e-6, likelihood[j]) * (0.35 + 0.65 * prior[j]) for j in range(k_count)]
        total = sum(unnorm)
        self.posterior = [u / total for u in unnorm]
        return list(self.posterior)


class HoltLinearForecaster:
    """
    Two-parameter Holt linear exponential smoothing with variable dt support.
    Forecasts TotalRMS (and anomaly risk) H = 5.0 seconds into the future.
    """

    def __init__(self, alpha: float = 0.45, beta: float = 0.25, horizon_s: float = 5.0) -> None:
        self.alpha = alpha
        self.beta = beta
        self.horizon_s = horizon_s
        self.reset()

    def reset(self) -> None:
        self.level: float = 0.0
        self.trend: float = 0.0
        self.last_time_s: Optional[float] = None

    def update(self, time_s: float, value: float) -> Tuple[float, float]:
        """Returns (forecast_at_horizon, trend_per_second)."""
        if self.last_time_s is None or time_s <= self.last_time_s or (time_s - self.last_time_s) > 10.0:
            self.level = value
            self.trend = 0.0
            self.last_time_s = time_s
            return max(0.0, value), 0.0

        dt = max(0.05, time_s - self.last_time_s)
        self.last_time_s = time_s

        prev_level = self.level
        expected = prev_level + self.trend * dt
        self.level = self.alpha * value + (1.0 - self.alpha) * expected
        instant_slope = (self.level - prev_level) / dt
        self.trend = self.beta * instant_slope + (1.0 - self.beta) * self.trend
        self.trend = max(-0.25, min(0.25, self.trend))

        forecast = max(0.0, min(1.5, self.level + self.trend * self.horizon_s))
        return forecast, self.trend


class SmartGridMlPipeline:
    """
    Complete streaming ML state estimation, anomaly detection, 5s forecasting,
    and 4-level early warning engine.
    """

    def __init__(
        self,
        anomaly_detector: Optional[MahalanobisAnomalyDetector] = None,
        classifier: Optional[MlpRegimeClassifier] = None,
    ) -> None:
        self.extractor = StreamingFeatureExtractor()
        self.anomaly_detector = anomaly_detector or MahalanobisAnomalyDetector()
        self.classifier = classifier or MlpRegimeClassifier()
        self.tracker = MarkovRegimeTracker()
        self.forecaster = HoltLinearForecaster(alpha=0.45, beta=0.25, horizon_s=5.0)
        self.rise_seconds = 0.0
        self.previous_rms_sample = None

    def reset(self) -> None:
        self.extractor.reset()
        self.tracker.reset()
        self.forecaster.reset()
        self.rise_seconds = 0.0
        self.previous_rms_sample = None

    def predict_from_snapshot(self, snap: ExtractedFeatureSnapshot) -> MlPredictionResult:
        vec = snap.features
        total_rms = vec[3]
        max_peak = vec[7]
        crest = vec[8]
        tilt_deg = vec[14]

        # Hardware / calibration gate check first (respecting AGENTS.md safety rules)
        if not snap.sensor_ok or not snap.calibrated or not snap.attitude_valid:
            self.rise_seconds = 0.0
            self.previous_rms_sample = None
            reason = (
                "传感器/健康状态未就绪"
                if not snap.sensor_ok
                else ("标定未完成" if not snap.calibrated else "姿态无效")
            )
            return MlPredictionResult(
                time_s=snap.time_s,
                regime_index=0,
                regime_name="Stationary",
                regime_label_zh="等待就绪",
                confidence=0.0,
                probabilities=[1.0, 0.0, 0.0, 0.0, 0.0],
                anomaly_score=0.0,
                mahalanobis_distance=0.0,
                current_total_rms_g=total_rms,
                forecast_rms_5s_g=total_rms,
                rms_trend_slope_gps=0.0,
                alert_level_index=0,
                alert_level="Normal",
                alert_label_zh="待命",
                warning_message=f"数据门控：{reason}",
                is_predictive_early_warning=False,
                gated_by_hardware=True,
            )

        dist, anom_score = self.anomaly_detector.score(vec)
        raw_probs = self.classifier.predict_proba(vec)
        smooth_probs = self.tracker.update(raw_probs)

        regime_idx = 0
        best_p = smooth_probs[0]
        for k in range(1, len(smooth_probs)):
            if smooth_probs[k] > best_p:
                best_p = smooth_probs[k]
                regime_idx = k

        # Physics-informed safety overrides for extreme deterministic signatures
        # so the hybrid ML + domain guardrail never misses extreme shocks or tilts
        if crest >= 3.8 and max_peak >= 0.08:
            regime_idx = 3  # TransientImpact
            best_p = max(best_p, 0.88)
        elif tilt_deg >= 8.0 and total_rms < 0.06:
            regime_idx = 4  # AttitudeTilt
            best_p = max(best_p, 0.85)
        elif total_rms < 0.0065 and max_peak < 0.024 and tilt_deg < 3.5:
            regime_idx = 0  # Stationary
            best_p = max(best_p, 0.92)

        regime_name = REGIME_NAMES[regime_idx]
        regime_zh = REGIME_LABELS_ZH[regime_name]

        forecast_rms, holt_slope = self.forecaster.update(snap.time_s, total_rms)
        effective_slope = 0.5 * vec[15] + 0.5 * holt_slope

        previous = self.previous_rms_sample
        self.previous_rms_sample = (snap.time_s, total_rms)
        dt = snap.time_s - previous[0] if previous else 0.0
        if previous and 0 < dt <= 1.6 and total_rms - previous[1] >= 0.0022 * dt and not snap.saturation:
            self.rise_seconds += dt
        else:
            self.rise_seconds = 0.0
        if snap.saturation:
            self.previous_rms_sample = None

        # 4-Level Early Warning Decision Logic
        alert_idx = 0
        predictive_flag = False
        msg = f"正常：{regime_zh} ({int(round(best_p * 100))}%)"

        if snap.saturation != 0:
            alert_idx = 3
            msg = "告警：传感器接近量程饱和"
        elif regime_idx == 3 and (max_peak >= 0.15 or total_rms >= 0.05):
            alert_idx = 3
            msg = f"告警：强瞬态冲击 (Peak={max_peak:.3f}g)"
        elif regime_idx == 3:
            alert_idx = 2
            msg = f"预警：瞬态冲击 (Peak/RMS={crest:.1f})"
        elif regime_idx == 4 and tilt_deg >= 12.0:
            alert_idx = 3
            msg = f"告警：姿态大幅偏移 ({tilt_deg:.1f}°)"
        elif regime_idx == 4:
            alert_idx = 2
            msg = f"预警：姿态倾斜异常 ({tilt_deg:.1f}°)"
        elif regime_idx == 2 and (total_rms >= 0.08 or anom_score >= 0.85):
            alert_idx = 3
            msg = f"告警：剧烈舞动 (RMS={total_rms:.3f}g)"
        elif regime_idx == 2 or total_rms >= 0.045:
            alert_idx = 2
            msg = f"预警：大幅舞动 (RMS={total_rms:.3f}g)"
        elif (
            total_rms < 0.045
            and self.rise_seconds >= 2.0
            and forecast_rms >= 0.030
            and effective_slope >= 0.0022
            and anom_score >= 0.20
        ):
            # Predictive early warning: current vibration is still moderate/micro,
            # but 5-second trajectory predicts crossing into warning zone!
            alert_idx = 2 if forecast_rms >= 0.046 else 1
            predictive_flag = True
            prefix = "预警" if alert_idx == 2 else "关注"
            msg = f"{prefix}：能量上升·5s预估 {forecast_rms:.3f}g"
        elif (regime_idx == 1 and total_rms >= 0.0085) or anom_score >= 0.22:
            alert_idx = 1
            msg = f"关注：微风微振 (RMS={total_rms:.3f}g)"

        alert_name = ALERT_LEVELS[alert_idx]
        alert_zh = ALERT_LABELS_ZH[alert_name]

        return MlPredictionResult(
            time_s=snap.time_s,
            regime_index=regime_idx,
            regime_name=regime_name,
            regime_label_zh=regime_zh,
            confidence=best_p,
            probabilities=smooth_probs,
            anomaly_score=anom_score,
            mahalanobis_distance=dist,
            current_total_rms_g=total_rms,
            forecast_rms_5s_g=forecast_rms,
            rms_trend_slope_gps=effective_slope,
            alert_level_index=alert_idx,
            alert_level=alert_name,
            alert_label_zh=alert_zh,
            warning_message=msg,
            is_predictive_early_warning=predictive_flag,
            gated_by_hardware=False,
        )

    def save_json(self, path: str, metadata: Optional[Dict[str, Any]] = None) -> None:
        payload = {
            "schema_version": 1,
            "model_name": "SmartGridVibration-HybridMLP-Mahalanobis-HMM-Holt-v1",
            "feature_names": list(FEATURE_NAMES),
            "regime_names": list(REGIME_NAMES),
            "regime_labels_zh": REGIME_LABELS_ZH,
            "alert_levels": list(ALERT_LEVELS),
            "anomaly_detector": self.anomaly_detector.to_dict(),
            "mlp_classifier": self.classifier.to_dict(),
            "markov_transition": self.tracker.transition,
            "forecaster": {
                "alpha": self.forecaster.alpha,
                "beta": self.forecaster.beta,
                "horizon_s": self.forecaster.horizon_s,
            },
            "metadata": metadata or {},
        }
        with open(path, "w", encoding="utf-8") as fp:
            json.dump(payload, fp, ensure_ascii=False, indent=2)

    @classmethod
    def load_json(cls, path: str) -> "SmartGridMlPipeline":
        with open(path, "r", encoding="utf-8") as fp:
            data = json.load(fp)
        anom = MahalanobisAnomalyDetector.from_dict(data["anomaly_detector"])
        clf = MlpRegimeClassifier.from_dict(data["mlp_classifier"])
        pipe = cls(anomaly_detector=anom, classifier=clf)
        if "markov_transition" in data:
            pipe.tracker = MarkovRegimeTracker(transition=data["markov_transition"])
        if "forecaster" in data:
            fc = data["forecaster"]
            pipe.forecaster = HoltLinearForecaster(
                alpha=float(fc.get("alpha", 0.45)),
                beta=float(fc.get("beta", 0.25)),
                horizon_s=float(fc.get("horizon_s", 5.0)),
            )
        return pipe
