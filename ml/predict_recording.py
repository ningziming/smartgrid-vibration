#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
CLI tool for streaming ML state estimation & early warning on recorded telemetry CSVs.

Per AGENTS.md:
- Never modifies existing raw experiment CSVs (`telemetry.csv`, `animation.csv`, `serial.bin`).
- Writes all analysis and prediction outputs to a separate specified `--out` directory.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
from collections import Counter
from typing import Dict, List, Optional

from feature_engineering import extract_snapshots_from_telemetry_csv
from models import MlPredictionResult, SmartGridMlPipeline


def analyze_recording(
    input_csv: str,
    output_dir: str,
    model_path: Optional[str] = None,
) -> Dict[str, object]:
    ml_dir = os.path.dirname(os.path.abspath(__file__))
    if model_path is None:
        model_path = os.path.join(ml_dir, "models", "smartgrid_ml_model.json")

    pipeline = SmartGridMlPipeline.load_json(model_path)
    snapshots = extract_snapshots_from_telemetry_csv(input_csv)
    pipeline.reset()

    predictions: List[MlPredictionResult] = []
    for snap in snapshots:
        predictions.append(pipeline.predict_from_snapshot(snap))

    os.makedirs(output_dir, exist_ok=True)
    pred_csv_path = os.path.join(output_dir, "ml_predictions.csv")
    with open(pred_csv_path, "w", encoding="utf-8-sig", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow([
            "time_s",
            "regime_name",
            "regime_label_zh",
            "confidence",
            "anomaly_score",
            "mahalanobis_distance",
            "current_total_rms_g",
            "forecast_rms_5s_g",
            "rms_trend_slope_gps",
            "alert_level",
            "alert_label_zh",
            "is_predictive_early_warning",
            "warning_message",
        ])
        for p in predictions:
            writer.writerow([
                f"{p.time_s:.4f}",
                p.regime_name,
                p.regime_label_zh,
                f"{p.confidence:.4f}",
                f"{p.anomaly_score:.4f}",
                f"{p.mahalanobis_distance:.4f}",
                f"{p.current_total_rms_g:.6f}",
                f"{p.forecast_rms_5s_g:.6f}",
                f"{p.rms_trend_slope_gps:.6f}",
                p.alert_level,
                p.alert_label_zh,
                "1" if p.is_predictive_early_warning else "0",
                p.warning_message,
            ])

    regime_counts = Counter(p.regime_name for p in predictions)
    alert_counts = Counter(p.alert_level for p in predictions)
    max_anom = max((p.anomaly_score for p in predictions), default=0.0)
    max_rms = max((p.current_total_rms_g for p in predictions), default=0.0)
    max_forecast = max((p.forecast_rms_5s_g for p in predictions), default=0.0)

    summary = {
        "source_csv": os.path.abspath(input_csv),
        "model_path": os.path.abspath(model_path),
        "total_snapshots": len(predictions),
        "regime_distribution": dict(regime_counts),
        "alert_distribution": dict(alert_counts),
        "max_anomaly_score": round(max_anom, 4),
        "max_total_rms_g": round(max_rms, 6),
        "max_forecast_rms_5s_g": round(max_forecast, 6),
        "predictive_early_warning_frames": sum(1 for p in predictions if p.is_predictive_early_warning),
    }

    summary_json_path = os.path.join(output_dir, "ml_summary.json")
    with open(summary_json_path, "w", encoding="utf-8") as fp:
        json.dump(summary, fp, ensure_ascii=False, indent=2)

    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Run SmartGrid ML inference on a telemetry CSV recording.")
    parser.add_argument("input", help="Path to input telemetry.csv")
    parser.add_argument("--out", required=True, help="Output directory for ML predictions and summary")
    parser.add_argument("--model", default=None, help="Optional path to smartgrid_ml_model.json")
    args = parser.parse_args()

    summary = analyze_recording(args.input, args.out, args.model)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
