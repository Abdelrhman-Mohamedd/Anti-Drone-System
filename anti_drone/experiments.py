"""Reproducible fixed-seed Monte Carlo experiment runner and exporter."""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any, Dict, List, Tuple

from .charts import (
    render_confusion_matrix_svg,
    render_ek_timeseries_svg,
    render_outcome_metrics_svg,
    render_trajectory_svg,
)
from .config import AttackConfig, ScenarioConfig
from .models import TrialSummary
from .safety import aggregate_trials
from .simulation import SimulationEngine


DEFAULT_SCENARIO_SPECS: List[Tuple[str, AttackConfig]] = [
    ("baseline", AttackConfig(attack_type="none")),
    ("benign_noisy", AttackConfig(attack_type="benign_noisy")),
    ("gnss_spoofing", AttackConfig(attack_type="gnss_spoofing", start_time_s=6.0, duration_s=115.0, spoof_bias_xyz=(45.0, -35.0, 0.0), spoof_mode="ramp", spoof_ramp_s=6.0)),
    ("comms_dos", AttackConfig(attack_type="comms_dos", start_time_s=6.0, duration_s=30.0, dos_drop_rate=0.9, dos_latency_s=1.5, dos_blackout=True)),
    ("replay", AttackConfig(attack_type="replay", start_time_s=6.0, duration_s=115.0, replay_window_s=10.0)),
    ("unauthorized_cmd", AttackConfig(attack_type="unauthorized_cmd", start_time_s=8.0, duration_s=45.0, unauth_command="RTH", target_requires_auth=False)),
]


def run_monte_carlo_suite(
    trials_per_condition: int = 30,
    base_seed: int = 1000,
    output_dir: Path | None = None,
) -> Dict[str, Any]:
    """Run fixed-seed trials across baseline, benign control, and attack scenarios."""
    trials: List[TrialSummary] = []
    representative_traces: Dict[str, List[Dict[str, Any]]] = {}

    for label, atk_cfg in DEFAULT_SCENARIO_SPECS:
        for i in range(trials_per_condition):
            seed = base_seed + i
            cfg = ScenarioConfig(
                seed=seed,
                authorized_uav=(label == "benign_noisy"),
                attack=atk_cfg,
            )
            engine = SimulationEngine(cfg, auto_decision=True)
            engine.scenario_label = label
            summary = engine.run_to_completion()
            trials.append(summary)
            if i == 0:
                representative_traces[label] = [t.to_dict() for t in engine.bus.telemetry_history]

    agg = aggregate_trials(trials)
    payload: Dict[str, Any] = {
        "simulated": True,
        "trials_per_condition": trials_per_condition,
        "base_seed": base_seed,
        "summary": agg,
        "trials": [t.to_dict() for t in trials],
    }

    if output_dir is not None:
        output_dir.mkdir(parents=True, exist_ok=True)
        charts_dir = output_dir / "charts"
        charts_dir.mkdir(parents=True, exist_ok=True)

        (output_dir / "summary.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")

        csv_path = output_dir / "trials.csv"
        fieldnames = [
            "scenario_label",
            "attack_type",
            "seed",
            "outcome",
            "success",
            "safety_breach",
            "protected_zone_intruded",
            "duration_s",
            "completion_time_s",
            "max_ek_m",
            "mean_ek_m",
            "max_path_deviation_m",
            "rmse_path_deviation_m",
            "pre_intervention_delay_s",
            "post_intervention_delay_s",
            "ground_truth_attack",
            "anomaly_detected",
            "simulated",
        ]
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            for tr in trials:
                row = {k: getattr(tr, k) for k in fieldnames}
                writer.writerow(row)

        site = ScenarioConfig().site
        render_trajectory_svg(site, representative_traces, charts_dir / "trajectory_comparison.svg")
        render_ek_timeseries_svg(representative_traces, charts_dir / "ek_timeseries.svg")
        render_outcome_metrics_svg(agg, charts_dir / "outcome_metrics.svg")
        render_confusion_matrix_svg(agg, charts_dir / "confusion_matrix.svg")

    return payload
