#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Unit & Integration Tests for SmartGrid Vibration Machine Learning Pipeline.
"""

from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path
import math
import os
import sys
import tempfile
import unittest

ML_DIR = os.path.dirname(os.path.abspath(__file__))
if ML_DIR not in sys.path:
    sys.path.insert(0, ML_DIR)

from feature_engineering import (
    ExtractedFeatureSnapshot,
    FEATURE_NAMES,
    FeatureFrameInput,
    HealthFrameInput,
    REGIME_NAMES,
    StreamingFeatureExtractor,
    WaveSampleInput,
    extract_snapshots_from_telemetry_csv,
)
from models import (
    HoltLinearForecaster,
    MahalanobisAnomalyDetector,
    MarkovRegimeTracker,
    MlpRegimeClassifier,
    SmartGridMlPipeline,
)
from predict_recording import analyze_recording
from train_and_evaluate import evaluate_early_warning_lead_time, generate_physics_informed_samples


class SmartGridMlTests(unittest.TestCase):
    def setUp(self) -> None:
        self.repo_root = os.path.dirname(ML_DIR)
        self.model_path = os.path.join(ML_DIR, "models", "smartgrid_ml_model.json")

    def test_feature_extractor_dimensions_and_finite_values(self) -> None:
        extractor = StreamingFeatureExtractor()
        extractor.update_health(HealthFrameInput(time_s=0.0, sensor_state=1, sensor_error=0, quality=7))
        for i in range(15):
            t = i * 0.1
            extractor.update_wave(
                WaveSampleInput(
                    time_s=t,
                    ax_g=0.01,
                    ay_g=0.02 * math.sin(t),
                    az_g=1.0 + 0.01 * math.cos(t),
                    dynamic_x_g=0.002,
                    dynamic_y_g=0.02 * math.sin(t),
                    dynamic_z_g=0.01 * math.cos(t),
                    has_dynamic=True,
                    formal=True,
                    valid=True,
                )
            )
        snap = extractor.update_feature(
            FeatureFrameInput(
                time_s=1.5,
                peak_x_g=0.008,
                peak_y_g=0.028,
                peak_z_g=0.014,
                rms_x_g=0.004,
                rms_y_g=0.018,
                rms_z_g=0.009,
                freq_y_hz=1.5,
                main_freq_hz=1.5,
                roll_deg=0.4,
                pitch_deg=-0.3,
                dominant_axis=1,
                flags=1 | 2 | 4 | 8 | 32,
                valid=True,
            )
        )
        self.assertIsNotNone(snap)
        assert snap is not None
        self.assertEqual(len(snap.features), len(FEATURE_NAMES))
        self.assertEqual(len(snap.features), 16)
        for v in snap.features:
            self.assertTrue(math.isfinite(v))

    def test_mahalanobis_anomaly_detector_bounds(self) -> None:
        det = MahalanobisAnomalyDetector()
        still_vec = [0.0014, 0.0014, 0.0019, 0.0027, 0.0038, 0.0038, 0.0052, 0.0052, 2.5, 1.8, 0.0, 0.0, 0.42, 0.96, 0.2, 0.0]
        gallop_vec = [0.035, 0.110, 0.095, 0.149, 0.080, 0.240, 0.210, 0.240, 2.2, 1.9, 1.8, 0.75, 0.53, 0.99, 1.5, 0.02]
        _, s_still = det.score(still_vec)
        _, s_gallop = det.score(gallop_vec)
        self.assertLess(s_still, 0.05)
        self.assertGreater(s_gallop, 0.80)
        self.assertLessEqual(s_gallop, 1.0)

    def test_mlp_training_convergence_and_json_roundtrip(self) -> None:
        X, y = generate_physics_informed_samples(seed=101)
        clf = MlpRegimeClassifier(seed=101)
        losses = clf.fit(X, y, epochs=35, lr=0.015, batch_size=32, seed=101)
        self.assertLess(losses[-1], losses[0] * 0.25)

        probs = clf.predict_proba(X[0])
        self.assertEqual(len(probs), len(REGIME_NAMES))
        self.assertAlmostEqual(sum(probs), 1.0, places=6)

        serialized = clf.to_dict()
        restored = MlpRegimeClassifier.from_dict(serialized)
        probs2 = restored.predict_proba(X[0])
        for p1, p2 in zip(probs, probs2):
            self.assertAlmostEqual(p1, p2, places=5)

    def test_markov_tracker_suppresses_single_frame_glitch(self) -> None:
        tracker = MarkovRegimeTracker()
        for _ in range(5):
            post = tracker.update([0.92, 0.05, 0.01, 0.01, 0.01])
        # Single ambiguous frame slightly favoring MicroVibration
        post = tracker.update([0.42, 0.48, 0.04, 0.03, 0.03])
        self.assertEqual(post.index(max(post)), 0)

    def test_holt_forecaster_linear_ramp(self) -> None:
        fc = HoltLinearForecaster(alpha=0.5, beta=0.4, horizon_s=5.0)
        for t in range(10):
            val = 0.005 + 0.004 * t
            pred, slope = fc.update(float(t), val)
        self.assertGreater(slope, 0.0025)
        self.assertGreater(pred, val + 0.010)

    def test_hardware_fault_or_uncalibrated_gates_prediction(self) -> None:
        pipe = SmartGridMlPipeline.load_json(self.model_path)
        snap = ExtractedFeatureSnapshot(
            time_s=10.0,
            features=[0.05] * 16,
            calibrated=False,
            attitude_valid=True,
            sensor_ok=False,
            saturation=0,
            formal=True,
            baseline_roll_deg=0.0,
            baseline_pitch_deg=0.0,
        )
        res = pipe.predict_from_snapshot(snap)
        self.assertTrue(res.gated_by_hardware)
        self.assertEqual(res.confidence, 0.0)
        self.assertIn("数据门控", res.warning_message)

    def test_held_out_recording_replay(self) -> None:
        pipe = SmartGridMlPipeline.load_json(self.model_path)
        csv_path = os.path.join(
            self.repo_root,
            "labview上位机",
            "动画版",
            "engine",
            "实验记录",
            "20260921_172517_387_S0_静止_608367",
            "telemetry.csv",
        )
        with open(csv_path, "rb") as fp:
            before_sha = hashlib.sha256(fp.read()).hexdigest()

        snaps = extract_snapshots_from_telemetry_csv(csv_path)
        pipe.reset()
        quiet_false_alarms = 0
        active_warnings = 0
        for s in snaps:
            pred = pipe.predict_from_snapshot(s)
            if 35.0 <= s.time_s <= 285.0:
                if pred.alert_level_index > 0:
                    quiet_false_alarms += 1
            elif s.features[3] >= 0.03:
                if pred.alert_level_index >= 2:
                    active_warnings += 1

        metadata = json.loads(Path(self.model_path).read_text(encoding="utf-8"))["metadata"]
        self.assertEqual(metadata["held_out_recording"], Path(csv_path).parent.name)
        self.assertNotIn(metadata["held_out_recording"], metadata["training_recordings"])
        self.assertEqual((quiet_false_alarms, active_warnings), (1, 34))

        with open(csv_path, "rb") as fp:
            after_sha = hashlib.sha256(fp.read()).hexdigest()
        self.assertEqual(before_sha, after_sha, "Raw telemetry.csv must never be modified.")

    def test_predictive_early_warning_lead_time(self) -> None:
        pipe = SmartGridMlPipeline.load_json(self.model_path)
        lead = evaluate_early_warning_lead_time(pipe)
        self.assertGreaterEqual(lead["attention_lead_time_vs_warning_s"], 1.0)
        self.assertGreaterEqual(lead["warning_lead_time_vs_critical_s"], 2.0)

    def test_cli_predict_recording_writes_separate_output(self) -> None:
        csv_path = os.path.join(
            self.repo_root,
            "labview上位机",
            "动画版",
            "engine",
            "实验记录",
            "20260921_172320_612_S0_静止_c1d7a2",
            "telemetry.csv",
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            summary = analyze_recording(csv_path, tmpdir, self.model_path)
            self.assertEqual(summary["total_snapshots"], 23)
            self.assertTrue(os.path.isfile(os.path.join(tmpdir, "ml_predictions.csv")))
            self.assertTrue(os.path.isfile(os.path.join(tmpdir, "ml_summary.json")))

    def test_rise_confirmation_uses_contiguous_elapsed_time(self):
        pipe = SmartGridMlPipeline.load_json(self.model_path)
        for t, rms, good, saturated, duration in [(0, .012, True, 0, 0), (1, .02, True, 0, 1),
                (2, .028, True, 0, 2), (3, .02, True, 0, 0), (6, .03, True, 0, 0),
                (7, .035, False, 0, 0), (8, .04, True, 0, 0), (9, .06, True, 1, 0)]:
            vec = [0.] * 16
            vec[3], vec[15] = rms, .01
            snap = ExtractedFeatureSnapshot(t, vec, good, good, good, saturated, True, 0., 0.)
            pred = pipe.predict_from_snapshot(snap)
            self.assertEqual(pipe.rise_seconds, duration)
            if duration < 2:
                self.assertFalse(pred.is_predictive_early_warning)
            if saturated:
                self.assertEqual(pred.alert_level_index, 3)

    @unittest.skipUnless(os.name == "nt", "Runs with the Windows CI C# build")
    def test_csharp_json_override_and_embedded_fallback(self):
        exe = Path(self.repo_root) / "labview上位机/动画版/engine/SmartGridAnimationSelfTest.exe"
        original = json.loads(Path(self.model_path).read_text(encoding="utf-8"))
        vectors, _ = generate_physics_informed_samples(19)
        vectors = vectors[::59]
        inputs = "".join(",".join(map(str, [t] + v)) + "\n" for t, v in enumerate(vectors))
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "test_model.json"
            for mode in ("missing", "corrupt", "override"):
                if mode == "corrupt":
                    path.write_text("{", encoding="utf-8")
                elif mode == "override":
                    original["mlp_classifier"]["b2"][1] += 10
                    path.write_text(json.dumps(original), encoding="utf-8")
                pipe = SmartGridMlPipeline.load_json(str(path) if mode == "override" else self.model_path)
                result = subprocess.run([str(exe), "--test-ml-vectors", str(path)], input=inputs,
                                        text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                        errors="replace", check=True)
                lines = result.stdout.splitlines()
                self.assertEqual(len(lines), len(vectors))
                for t, (vec, line) in enumerate(zip(vectors, lines)):
                    snap = ExtractedFeatureSnapshot(t, vec, True, True, True, 0, True, 0., 0.)
                    pred = pipe.predict_from_snapshot(snap)
                    expected = [pred.regime_index, pred.alert_level_index, int(pred.is_predictive_early_warning),
                                pred.anomaly_score, pred.forecast_rms_5s_g] + pred.probabilities
                    actual = [float(x) for x in line.split(",")]
                    self.assertEqual(len(actual), len(expected))
                    for a, e in zip(actual, expected):
                        self.assertAlmostEqual(a, e, places=6)


if __name__ == "__main__":
    unittest.main()
