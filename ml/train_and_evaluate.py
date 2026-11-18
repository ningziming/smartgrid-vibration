#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Training, Leave-One-Recording-Out Validation, and Real-Recording Evaluation for SmartGrid Vibration ML.

Data provenance boundary (per AGENTS.md):
- Historical recordings in `labview上位机/动画版/engine/实验记录` are read-only and never modified.
- Stationary baseline statistics are learned from real imported stationary windows (`flags=3`).
- Supervised regime training combines real recorded windows with clearly tagged physics-informed
  regime samples (`source="physics_informed_simulation"`) to cover all 5 operating regimes.
"""

from __future__ import annotations

import glob
import json
import math
import os
import random
from typing import Any, Dict, List, Sequence, Tuple

from feature_engineering import (
    ExtractedFeatureSnapshot,
    FEATURE_NAMES,
    REGIME_LABELS_ZH,
    REGIME_NAMES,
    extract_snapshots_from_telemetry_csv,
)
from models import (
    MahalanobisAnomalyDetector,
    MlpRegimeClassifier,
    SmartGridMlPipeline,
)


def label_real_snapshot(snap: ExtractedFeatureSnapshot) -> int:
    """
    Assigns a reference regime class to an imported historical feature snapshot
    based on physical multi-variable criteria (RMS, Crest Factor, Attitude Tilt).
    """
    v = snap.features
    total_rms = v[3]
    max_peak = v[7]
    crest = v[8]
    tilt = v[14]

    if total_rms < 0.0055 and max_peak < 0.015 and tilt < 3.5:
        return 0  # Stationary
    if crest >= 3.8 and max_peak >= 0.08:
        return 3  # TransientImpact
    if tilt >= 8.0 and total_rms < 0.065:
        return 4  # AttitudeTilt
    if total_rms >= 0.045:
        return 2  # Galloping
    return 1  # MicroVibration


def generate_physics_informed_samples(seed: int = 20260921) -> Tuple[List[List[float]], List[int]]:
    """
    Generates physics-informed feature vectors covering the 5 operating regimes
    to complement real hardware recordings. Explicitly marked as synthetic in metadata.
    """
    rng = random.Random(seed)
    X: List[List[float]] = []
    y: List[int] = []

    # Class 0: Stationary (background sensor noise ~ 0.001-0.003g)
    for _ in range(180):
        rx = rng.uniform(0.0008, 0.0024)
        ry = rng.uniform(0.0008, 0.0024)
        rz = rng.uniform(0.0012, 0.0030)
        trms = math.sqrt(rx * rx + ry * ry + rz * rz)
        cf = rng.uniform(1.8, 3.1)
        px, py, pz = rx * rng.uniform(1.7, cf), ry * rng.uniform(1.7, cf), rz * rng.uniform(1.7, cf)
        mp = max(px, py, pz)
        kurt = rng.uniform(1.5, 2.8)
        freq = 0.0
        f_ratio = 0.0
        bal = ry / (ry + rz + 0.0005)
        coup = (2.0 * ry * rz) / (ry * ry + rz * rz + 1e-6)
        tilt = rng.uniform(0.0, 1.8)
        slope = rng.gauss(0.0, 0.0004)
        X.append([rx, ry, rz, trms, px, py, pz, mp, cf, kurt, freq, f_ratio, bal, coup, tilt, slope])
        y.append(0)

    # Class 1: MicroVibration (steady 0.5-4.0 Hz breeze-induced vibration, RMS 0.006-0.042g)
    for _ in range(220):
        dominant_y = rng.random() < 0.55
        amp_rms = rng.uniform(0.0055, 0.038)
        cross_rms = amp_rms * rng.uniform(0.08, 0.45)
        rx = amp_rms * rng.uniform(0.05, 0.25)
        ry = amp_rms if dominant_y else cross_rms
        rz = cross_rms if dominant_y else amp_rms
        trms = math.sqrt(rx * rx + ry * ry + rz * rz)
        cf = rng.uniform(1.35, 2.45)  # sinusoidal crest factor ~ sqrt(2) = 1.414
        px, py, pz = rx * cf, ry * cf, rz * cf
        mp = max(px, py, pz)
        kurt = rng.uniform(1.3, 2.3)
        freq = rng.uniform(0.6, 4.0)
        f_ratio = rng.choice([0.5, 0.75, 1.0])
        bal = ry / (ry + rz + 0.0005)
        coup = (2.0 * ry * rz) / (ry * ry + rz * rz + 1e-6)
        tilt = rng.uniform(0.1, 3.2)
        slope = rng.gauss(0.0, 0.003)
        X.append([rx, ry, rz, trms, px, py, pz, mp, cf, kurt, freq, f_ratio, bal, coup, tilt, slope])
        y.append(1)

    # Class 2: Galloping (high-amplitude oscillation, RMS 0.045-0.30g, single or coupled Y/Z)
    for _ in range(220):
        amp_rms = rng.uniform(0.046, 0.26)
        coupling_factor = rng.uniform(0.25, 0.95)
        ry = amp_rms * rng.uniform(0.6, 1.0)
        rz = amp_rms * coupling_factor
        rx = amp_rms * rng.uniform(0.15, 0.55)
        trms = math.sqrt(rx * rx + ry * ry + rz * rz)
        cf = rng.uniform(1.4, 3.2)
        px, py, pz = rx * cf, ry * cf, rz * cf
        mp = max(px, py, pz)
        kurt = rng.uniform(1.4, 2.9)
        freq = rng.uniform(0.5, 9.5)
        f_ratio = rng.choice([0.5, 0.75, 1.0])
        bal = ry / (ry + rz + 0.0005)
        coup = (2.0 * ry * rz) / (ry * ry + rz * rz + 1e-6)
        tilt = rng.uniform(0.5, 6.5)
        slope = rng.uniform(-0.02, 0.05)
        X.append([rx, ry, rz, trms, px, py, pz, mp, cf, kurt, freq, f_ratio, bal, coup, tilt, slope])
        y.append(2)

    # Class 3: TransientImpact (mechanical shock / foreign object strike, high crest factor >= 3.8)
    for _ in range(200):
        trms_base = rng.uniform(0.015, 0.18)
        rx = trms_base * rng.uniform(0.3, 0.9)
        ry = trms_base * rng.uniform(0.4, 1.0)
        rz = trms_base * rng.uniform(0.4, 1.0)
        trms = math.sqrt(rx * rx + ry * ry + rz * rz)
        cf = rng.uniform(3.9, 9.5)
        px = rx * rng.uniform(2.5, cf)
        py = ry * cf
        pz = rz * rng.uniform(2.5, cf)
        mp = max(px, py, pz, 0.09)
        kurt = rng.uniform(3.8, 12.0)
        freq = 0.0 if rng.random() < 0.65 else rng.uniform(4.0, 25.0)
        f_ratio = 0.0 if freq == 0.0 else 0.25
        bal = ry / (ry + rz + 0.0005)
        coup = (2.0 * ry * rz) / (ry * ry + rz * rz + 1e-6)
        tilt = rng.uniform(0.5, 9.0)
        slope = rng.uniform(0.01, 0.15)
        X.append([rx, ry, rz, trms, px, py, pz, mp, cf, kurt, freq, f_ratio, bal, coup, tilt, slope])
        y.append(3)

    # Class 4: AttitudeTilt (fixture loosening / static sag or tilt shift >= 8 deg with low/moderate RMS)
    for _ in range(180):
        rx = rng.uniform(0.0015, 0.032)
        ry = rng.uniform(0.0015, 0.032)
        rz = rng.uniform(0.0020, 0.038)
        trms = math.sqrt(rx * rx + ry * ry + rz * rz)
        cf = rng.uniform(1.6, 3.1)
        px, py, pz = rx * cf, ry * cf, rz * cf
        mp = max(px, py, pz)
        kurt = rng.uniform(1.5, 3.0)
        freq = 0.0 if rng.random() < 0.7 else rng.uniform(0.8, 5.0)
        f_ratio = 0.0 if freq == 0.0 else 0.25
        bal = ry / (ry + rz + 0.0005)
        coup = (2.0 * ry * rz) / (ry * ry + rz * rz + 1e-6)
        tilt = rng.uniform(8.2, 35.0)
        slope = rng.gauss(0.0, 0.005)
        X.append([rx, ry, rz, trms, px, py, pz, mp, cf, kurt, freq, f_ratio, bal, coup, tilt, slope])
        y.append(4)

    return X, y


def classification_metrics(confusion: List[List[int]]) -> Dict[str, Any]:
    num_classes = len(REGIME_NAMES)
    total = sum(sum(r) for r in confusion)
    correct = sum(confusion[c][c] for c in range(num_classes))
    accuracy = correct / max(1, total)

    per_class: Dict[str, Dict[str, float]] = {}
    f1s: List[float] = []
    for c, name in enumerate(REGIME_NAMES):
        tp = confusion[c][c]
        fp = sum(confusion[r][c] for r in range(num_classes) if r != c)
        fn = sum(confusion[c][r] for r in range(num_classes) if r != c)
        prec = tp / max(1, tp + fp)
        rec = tp / max(1, tp + fn)
        f1 = (2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
        f1s.append(f1)
        per_class[name] = {
            "precision": round(prec, 4),
            "recall": round(rec, 4),
            "f1": round(f1, 4),
            "support": sum(confusion[c]),
        }

    return {
        "accuracy": round(accuracy, 4),
        "macro_f1": round(sum(f1s) / len(f1s), 4),
        "per_class": per_class,
        "confusion_matrix": confusion,
    }


def evaluate_early_warning_lead_time(pipeline: SmartGridMlPipeline) -> Dict[str, Any]:
    """
    Evaluates predictive early warning lead time on a progressive galloping growth sequence
    (where TotalRMS ramps from 0.002g to 0.065g at +0.0045 g/s).
    Compares:
    - Static legacy threshold (TotalRMS >= 0.050g for Abnormal / >= 0.020g for Warning)
    - ML Predictive Warning (Holt 5s forecast + Mahalanobis anomaly detector)
    """
    pipeline.reset()
    first_ml_attention_t: float = -1.0
    first_ml_warning_t: float = -1.0
    first_static_warning_t: float = -1.0
    first_static_critical_t: float = -1.0

    first_predictive_t = None
    for step in range(30):
        t = float(step)
        if step < 5:
            rms_y = 0.0015
            rms_z = 0.0018
        else:
            rms_y = 0.0015 + (step - 4) * 0.0038
            rms_z = 0.0018 + (step - 4) * 0.0022
        rms_x = 0.25 * rms_y
        trms = math.sqrt(rms_x * rms_x + rms_y * rms_y + rms_z * rms_z)
        cf = 1.45
        px, py, pz = rms_x * cf, rms_y * cf, rms_z * cf
        mp = max(px, py, pz)
        slope = 0.0 if step < 5 else 0.0044
        vec = [
            rms_x,
            rms_y,
            rms_z,
            trms,
            px,
            py,
            pz,
            mp,
            cf,
            1.6,
            1.5 if step >= 6 else 0.0,
            0.75 if step >= 6 else 0.0,
            rms_y / (rms_y + rms_z + 0.0005),
            (2.0 * rms_y * rms_z) / (rms_y * rms_y + rms_z * rms_z + 1e-6),
            0.3,
            slope,
        ]
        snap = ExtractedFeatureSnapshot(
            time_s=t,
            features=vec,
            calibrated=True,
            attitude_valid=True,
            sensor_ok=True,
            saturation=0,
            formal=True,
            baseline_roll_deg=0.0,
            baseline_pitch_deg=0.0,
        )
        res = pipeline.predict_from_snapshot(snap)
        if res.is_predictive_early_warning and first_predictive_t is None:
            first_predictive_t = t
        if first_ml_attention_t < 0 and res.alert_level_index >= 1:
            first_ml_attention_t = t
        if first_ml_warning_t < 0 and res.alert_level_index >= 2:
            first_ml_warning_t = t
        if first_static_warning_t < 0 and trms >= 0.020:
            first_static_warning_t = t
        if first_static_critical_t < 0 and trms >= 0.050:
            first_static_critical_t = t

    return {
        "first_predictive_s": first_predictive_t,
        "first_ml_attention_s": first_ml_attention_t,
        "first_static_warning_s": first_static_warning_t,
        "first_ml_warning_s": first_ml_warning_t,
        "first_static_critical_s": first_static_critical_t,
        "warning_lead_time_vs_critical_s": round(first_static_critical_t - first_ml_warning_t, 2),
        "attention_lead_time_vs_warning_s": round(first_static_warning_t - first_ml_attention_t, 2),
    }


def main() -> None:
    ml_dir = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.dirname(ml_dir)
    recordings_pattern = os.path.join(
        repo_root, "labview上位机", "动画版", "engine", "实验记录", "*", "telemetry.csv"
    )
    csv_files = sorted(glob.glob(recordings_pattern))

    sessions = {}
    for path in csv_files:
        name = os.path.basename(os.path.dirname(path))
        sessions[name] = [s for s in extract_snapshots_from_telemetry_csv(path)
                          if s.calibrated and s.attitude_valid and s.sensor_ok]
    target = "20260921_172517_387_S0_静止_608367"
    if not sessions.get(target):
        raise ValueError("Designated replay recording has no valid windows")

    sim_x, sim_y = generate_physics_informed_samples()
    confusion = [[0] * len(REGIME_NAMES) for _ in REGIME_NAMES]
    fold_rows = []
    for held, test in sessions.items():
        if not test:
            continue
        train = [s for name, snapshots in sessions.items() if name != held for s in snapshots]
        baseline = [s.features for s in train if s.features[3] < 0.0045 and s.features[14] < 2.5]
        if not baseline:
            raise ValueError("Missing training baseline for " + held)
        detector = MahalanobisAnomalyDetector()
        detector.fit(baseline)
        classifier = MlpRegimeClassifier(seed=42)
        classifier.fit([s.features for s in train] + sim_x,
                       [label_real_snapshot(s) for s in train] + sim_y,
                       epochs=85, lr=0.012, weight_decay=1e-4, batch_size=32, seed=42)
        correct = 0
        for snap in test:
            expected = label_real_snapshot(snap)
            predicted = classifier.predict(snap.features)
            confusion[expected][predicted] += 1
            correct += int(predicted == expected)
        fold_rows.append((held, len(train), len(test), correct))
        if held == target:
            pipeline = SmartGridMlPipeline(detector, classifier)
            training_names = [n for n, windows in sessions.items() if n != held and windows]
            baseline_count = len(baseline)
    metrics = classification_metrics(confusion)
    quiet = false_alarms = active = detections = 0
    for snap in sessions[target]:
        pred = pipeline.predict_from_snapshot(snap)
        if 35 <= snap.time_s <= 285:
            quiet += 1
            false_alarms += int(pred.alert_level_index > 0)
        elif snap.features[3] >= 0.03:
            active += 1
            detections += int(pred.alert_level_index >= 2)
    lead = evaluate_early_warning_lead_time(pipeline)
    metadata = dict(validation="leave_one_recording_out", held_out_recording=target,
                    training_recordings=training_names, stationary_training_windows=baseline_count,
                    synthetic_training_windows=len(sim_x), metrics=metrics, ramp=lead)
    model_path = os.path.join(ml_dir, "models", "smartgrid_ml_model.json")
    pipeline.save_json(model_path, metadata)
    rows = ["# 振动状态识别与预警回测", "",
            "历史记录来自室内静止与台架激励。五类标签由 RMS、峰值、波峰因数和倾角规则生成。MLP 学习这些规则的概率边界，现场工况识别能力仍需独立标注验证。", "",
            "## 按整条记录留一验证", "",
            f"扫描 {len(sessions)} 份记录，{len(fold_rows)} 份提供有效窗口。每折从其他记录拟合归一化、分类器和静止基线，{len(sim_x)} 个合成样本仅用于训练。测试集仅含留出记录的有效实测窗口。",
            "", "| 留出记录 | 实测训练窗口 | 测试窗口 | 与规则标签一致 |", "|---|---:|---:|---:|"]
    rows.extend(f"| {n} | {tr} | {te} | {ok} |" for n, tr, te, ok in fold_rows)
    rows.extend(["", f"逐窗口汇总的一致率为 {metrics['accuracy']:.2%}，宏平均 F1 为 {metrics['macro_f1']:.2%}。",
                 "", "| 规则类别 | 窗口数 | F1 |", "|---|---:|---:|"])
    for name, result in metrics["per_class"].items():
        rows.append(f"| {REGIME_LABELS_ZH[name]} | {result['support']} | {result['f1']:.2%} |")
    rows.extend(["", "## 长记录留出回放", "",
                 f"导出模型固定使用留出 `{target}` 的一折，静止基线使用其余记录的 {baseline_count} 个窗口。",
                 f"35–285 秒标记静止区间中，{false_alarms}/{quiet} 个有效窗口触发关注或更高等级。区间外 RMS ≥ 0.03 g 的窗口中，{detections}/{active} 个触发预警或告警。",
                 "", "## 人工渐增序列", "",
                 f"在构造的 RMS 斜坡上，首次关注相对 0.020 g 阈值提前 {lead['attention_lead_time_vs_warning_s']:.1f} 秒，首次预警相对 0.050 g 阈值提前 {lead['warning_lead_time_vs_critical_s']:.1f} 秒。两项统计均包含即时规则。"])
    first = lead["first_predictive_s"]
    rows.append("单独记录趋势分支首次触发时间为 %.1f 秒。" % first if first is not None else "该序列中趋势分支未单独触发。")
    rows.append("5 秒是 Holt 的外推时距。实际预警提前量、单位时间误报率及新版固件测量效果需要新增独立实验。")
    with open(os.path.join(ml_dir, "reports", "evaluation_report.md"), "w", encoding="utf-8") as fp:
        fp.write("\n".join(rows) + "\n")
    print(json.dumps(dict(accuracy=metrics["accuracy"], macro_f1=metrics["macro_f1"],
                          quiet=[false_alarms, quiet], active=[detections, active], ramp=lead)))


if __name__ == "__main__":
    main()
