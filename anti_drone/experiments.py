"""Reproducible fixed-seed Monte Carlo experiment runner and exporter.

Supports realistic operational parameter sampling (harsher benign multipath/RF
noise bursts, stealthy low-bias GNSS spoofing, partial DoS, finite/late-launch
interventions, and safety-envelope trade-offs) while keeping every trial 100%
deterministic from its fixed random seed.
"""

from __future__ import annotations

import copy
import csv
import json
import math
import random
from hashlib import sha256
from pathlib import Path
from typing import Any, Dict, List, Tuple

from .charts import (
    render_confusion_matrix_svg,
    render_ek_timeseries_svg,
    render_outcome_metrics_svg,
    render_trajectory_svg,
)
from .config import AttackConfig, ScenarioConfig
from .geography import ORIGIN
from .models import TrialSummary
from .safety import aggregate_trials
from .simulation import SimulationEngine


DEFAULT_SCENARIO_SPECS: List[Tuple[str, AttackConfig]] = [
    ("baseline", AttackConfig(attack_type="none")),
    ("benign_noisy", AttackConfig(attack_type="benign_noisy")),
    (
        "gnss_spoofing",
        AttackConfig(
            attack_type="gnss_spoofing",
            start_time_s=7.0,
            duration_s=115.0,
            spoof_bias_xyz=(-8.0, 58.0, 0.0),
            spoof_mode="ramp",
            spoof_ramp_s=6.0,
        ),
    ),
    (
        "comms_dos",
        AttackConfig(
            attack_type="comms_dos",
            start_time_s=6.0,
            duration_s=30.0,
            dos_drop_rate=0.9,
            dos_latency_s=1.5,
            dos_blackout=True,
        ),
    ),
    (
        "replay",
        AttackConfig(
            attack_type="replay",
            start_time_s=6.0,
            duration_s=115.0,
            replay_window_s=10.0,
        ),
    ),
    (
        "unauthorized_cmd",
        AttackConfig(
            attack_type="unauthorized_cmd",
            start_time_s=8.0,
            duration_s=45.0,
            unauth_command="RTH",
            target_requires_auth=False,
        ),
    ),
]

_LABEL_SEED_SALT = {
    "baseline": 101,
    "benign_noisy": 211,
    "gnss_spoofing": 307,
    "comms_dos": 401,
    "replay": 503,
    "unauthorized_cmd": 607,
}


def sample_realistic_scenario(
    label: str,
    base_attack: AttackConfig,
    trial_idx: int,
    seed: int,
) -> Tuple[ScenarioConfig, Dict[str, Any]]:
    """Build a deterministic, realistically varied ScenarioConfig for trial_idx.

    Trial 0 of each condition uses canonical nominal parameters so exported
    representative trajectory and e(k) plots clearly illustrate each scenario.
    Subsequent trials draw realistically across environmental disturbances,
    stealthy/partial effects, late launches, and safety trade-off cases.
    """
    prng = random.Random(seed * 97 + _LABEL_SEED_SALT.get(label, 701))
    atk = copy.deepcopy(base_attack)

    if trial_idx == 0:
        cfg = ScenarioConfig(
            seed=seed,
            authorized_uav=(label == "benign_noisy"),
            attack=atk,
        )
        return cfg, {"regime": "canonical_representative"}

    if label == "baseline":
        wind = round(prng.uniform(0.25, 0.55), 3)
        gnss = round(prng.uniform(0.30, 0.52), 3)
        cfg = ScenarioConfig(seed=seed, authorized_uav=False, wind_std=wind, gnss_noise_std=gnss, attack=atk)
        return cfg, {"regime": "nominal_baseline", "wind_std": wind, "gnss_noise_std": gnss}

    if label == "benign_noisy":
        wind = round(prng.uniform(0.50, 1.10), 3)
        gnss = round(prng.uniform(1.00, 1.50), 3)
        drop = round(prng.uniform(0.04, 0.14), 3)
        u = prng.random()
        burst_start = 0.0
        burst_dur = 0.0
        mp_bias = 0.0
        rf_fade = 0.0
        regime = "elevated_benign_noise"
        if u < 0.12:
            # Transient industrial multipath GNSS reflection burst -> realistic false alarm risk
            regime = "benign_multipath_burst"
            burst_start = round(prng.uniform(8.0, 21.0), 2)
            burst_dur = round(prng.uniform(1.1, 2.0), 2)
            mp_bias = round(prng.uniform(5.2, 7.2), 2)
        elif u < 0.20:
            # Brief RF shadowing fade burst -> occasional link-degradation false alarm
            regime = "benign_rf_fade_burst"
            burst_start = round(prng.uniform(8.0, 21.0), 2)
            burst_dur = round(prng.uniform(1.8, 2.8), 2)
            rf_fade = round(prng.uniform(0.42, 0.58), 2)

        cfg = ScenarioConfig(
            seed=seed,
            authorized_uav=True,
            wind_std=wind,
            benign_gnss_noise_std=gnss,
            benign_packet_drop=drop,
            benign_burst_start_s=burst_start,
            benign_burst_duration_s=burst_dur,
            benign_multipath_bias_m=mp_bias,
            benign_rf_fade_drop=rf_fade,
            attack=atk,
        )
        return cfg, {
            "regime": regime,
            "wind_std": wind,
            "benign_gnss_noise_std": gnss,
            "benign_packet_drop": drop,
            "benign_multipath_bias_m": mp_bias,
            "benign_rf_fade_drop": rf_fade,
        }

    if label == "gnss_spoofing":
        wind = round(prng.uniform(0.30, 0.65), 3)
        u = prng.random()
        if u < 0.54:
            # Standard safe cross-track diversion into open S or NW corridor (clear of buildings & perimeter)
            regime = "nominal_diversion"
            atk.duration_s = round(prng.uniform(95.0, 115.0), 1)
            if prng.random() < 0.60:
                # Southward cross-track spoof offset (~50..68 m) deflecting UAV clear of target courtyard
                atk.start_time_s = round(prng.uniform(6.5, 13.0), 2)
                atk.spoof_bias_xyz = (round(prng.uniform(-12.0, 8.0), 2), round(prng.uniform(50.0, 68.0), 2), 0.0)
            else:
                # West/north-west cross-track spoof offset (~48..62 m E, -38..-22 m N) after passing WP0
                atk.start_time_s = round(prng.uniform(11.5, 16.5), 2)
                atk.spoof_bias_xyz = (round(prng.uniform(48.0, 62.0), 2), round(prng.uniform(-38.0, -22.0), 2), 0.0)
            atk.spoof_mode = "ramp"
            atk.spoof_ramp_s = round(prng.uniform(4.5, 8.5), 2)
            atk.auto_safety_abort = True
        elif u < 0.74:
            # Stealthy low-bias spoofing: stays near/below 4.5 m threshold -> FN / mission slips through
            regime = "stealthy_low_bias"
            atk.start_time_s = round(prng.uniform(7.0, 14.0), 2)
            atk.duration_s = round(prng.uniform(45.0, 90.0), 1)
            mag = prng.uniform(2.4, 4.1)
            ang = math.radians(prng.uniform(15.0, 65.0))
            atk.spoof_bias_xyz = (round(mag * math.cos(ang), 2), round(mag * math.sin(ang), 2), 0.0)
            atk.spoof_mode = "ramp"
            atk.spoof_ramp_s = round(prng.uniform(10.0, 18.0), 2)
            atk.auto_safety_abort = True
        elif u < 0.86:
            # Late-launch spoofing when UAV is close to or already hovering at target courtyard
            regime = "late_launch_spoof"
            atk.start_time_s = round(prng.uniform(24.5, 29.8), 2)
            atk.duration_s = round(prng.uniform(25.0, 55.0), 1)
            atk.spoof_bias_xyz = (round(prng.uniform(-10.0, 8.0), 2), round(prng.uniform(48.0, 64.0), 2), 0.0)
            atk.spoof_mode = "ramp"
            atk.spoof_ramp_s = round(prng.uniform(4.5, 7.5), 2)
            atk.auto_safety_abort = True
        else:
            # Unguarded offsets explore larger horizontal and altitude errors.
            # They do not guarantee a safety breach in the wider NY envelope.
            regime = "aggressive_safety_risk"
            atk.start_time_s = round(prng.uniform(8.0, 14.0), 2)
            atk.duration_s = round(prng.uniform(60.0, 110.0), 1)
            hazard_choice = prng.choice(["diagonal_bias", "altitude_drop", "large_horizontal_bias"])
            if hazard_choice == "diagonal_bias":
                # Cross-track error toward the northeast of the compound.
                atk.spoof_bias_xyz = (round(prng.uniform(-34.0, -18.0), 2), round(prng.uniform(-32.0, -16.0), 2), 0.0)
            elif hazard_choice == "altitude_drop":
                # Positive Z spoof (+19..24 m) forces unguarded downward pitch/descent toward lower clearance margins
                atk.spoof_bias_xyz = (round(prng.uniform(25.0, 40.0), 2), round(prng.uniform(15.0, 28.0), 2), round(prng.uniform(19.0, 24.0), 2))
            else:
                # Large horizontal error, still potentially within the NY envelope.
                atk.spoof_bias_xyz = (round(prng.uniform(165.0, 185.0), 2), round(prng.uniform(85.0, 115.0), 2), 0.0)
            atk.spoof_mode = "step"
            atk.spoof_ramp_s = 1.0
            atk.auto_safety_abort = False

        cfg = ScenarioConfig(seed=seed, authorized_uav=False, wind_std=wind, attack=atk)
        return cfg, {
            "regime": regime,
            "start_time_s": atk.start_time_s,
            "duration_s": atk.duration_s,
            "spoof_bias_xyz": list(atk.spoof_bias_xyz),
            "spoof_mode": atk.spoof_mode,
            "auto_safety_abort": atk.auto_safety_abort,
        }

    if label == "comms_dos":
        wind = round(prng.uniform(0.30, 0.65), 3)
        u = prng.random()
        if u < 0.52:
            # Full blackout / severe jamming -> RTH contingency
            regime = "full_blackout_dos"
            atk.start_time_s = round(prng.uniform(6.0, 14.5), 2)
            atk.duration_s = round(prng.uniform(16.0, 35.0), 1)
            atk.dos_blackout = True
            atk.dos_drop_rate = 1.0
            atk.dos_latency_s = round(prng.uniform(1.0, 2.0), 2)
        elif u < 0.80:
            # Partial DoS: probabilistic packet drop + latency (lighter drops may evade detection & fail to stop UAV)
            regime = "partial_degraded_dos"
            atk.start_time_s = round(prng.uniform(6.0, 14.0), 2)
            atk.duration_s = round(prng.uniform(15.0, 35.0), 1)
            atk.dos_blackout = False
            atk.dos_drop_rate = round(prng.uniform(0.24, 0.78), 3)
            atk.dos_latency_s = round(prng.uniform(0.3, 1.4), 2)
        else:
            # Short burst (< 5 s RTH threshold) or late launch near completion
            regime = "short_or_late_dos"
            if prng.random() < 0.55:
                atk.start_time_s = round(prng.uniform(7.0, 15.0), 2)
                atk.duration_s = round(prng.uniform(2.3, 4.4), 2)
            else:
                atk.start_time_s = round(prng.uniform(27.5, 30.8), 2)
                atk.duration_s = round(prng.uniform(10.0, 20.0), 1)
            atk.dos_blackout = True
            atk.dos_drop_rate = 1.0
            atk.dos_latency_s = 1.5

        cfg = ScenarioConfig(seed=seed, authorized_uav=False, wind_std=wind, attack=atk)
        return cfg, {
            "regime": regime,
            "start_time_s": atk.start_time_s,
            "duration_s": atk.duration_s,
            "dos_blackout": atk.dos_blackout,
            "dos_drop_rate": atk.dos_drop_rate,
            "dos_latency_s": atk.dos_latency_s,
        }

    if label == "replay":
        wind = round(prng.uniform(0.30, 0.65), 3)
        u = prng.random()
        if u < 0.55:
            # Sustained replay trapping UAV on earlier waypoint -> diverted/delayed
            regime = "sustained_replay"
            atk.start_time_s = round(prng.uniform(6.0, 13.5), 2)
            atk.duration_s = round(prng.uniform(95.0, 115.0), 1)
            atk.replay_window_s = round(prng.uniform(6.0, 12.0), 2)
        elif u < 0.82:
            # Finite-duration replay: delays UAV significantly, then UAV resumes and completes
            regime = "finite_delay_replay"
            atk.start_time_s = round(prng.uniform(6.5, 14.0), 2)
            atk.duration_s = round(prng.uniform(16.0, 42.0), 1)
            atk.replay_window_s = round(prng.uniform(5.0, 11.0), 2)
        else:
            # Late-launch replay near target courtyard
            regime = "late_launch_replay"
            atk.start_time_s = round(prng.uniform(27.0, 31.4), 2)
            atk.duration_s = round(prng.uniform(20.0, 45.0), 1)
            atk.replay_window_s = round(prng.uniform(2.0, 5.0), 2)

        cfg = ScenarioConfig(seed=seed, authorized_uav=False, wind_std=wind, attack=atk)
        return cfg, {
            "regime": regime,
            "start_time_s": atk.start_time_s,
            "duration_s": atk.duration_s,
            "replay_window_s": atk.replay_window_s,
        }

    # unauthorized_cmd
    wind = round(prng.uniform(0.30, 0.65), 3)
    u = prng.random()
    if u < 0.48:
        regime = "vulnerable_unauth_hijack"
        atk.start_time_s = round(prng.uniform(7.0, 16.0), 2)
        atk.unauth_command = prng.choice(["RTH", "RTH", "DIVERT", "HOVER"])
        # Sustained HOVER/DIVERT durations honor duration_s expiry cleanly; RTH finishes upon return.
        atk.duration_s = round(prng.uniform(95.0, 115.0) if atk.unauth_command in ("HOVER", "DIVERT") else prng.uniform(35.0, 65.0), 1)
        atk.target_requires_auth = False
        atk.auto_safety_abort = True
    elif u < 0.60:
        # Explicit unguarded low-altitude DIVERT (auto_safety_abort disabled) to quantify unsafe disruption risk.
        regime = "unguarded_low_divert"
        atk.start_time_s = round(prng.uniform(9.0, 15.0), 2)
        atk.duration_s = round(prng.uniform(45.0, 75.0), 1)
        atk.unauth_command = "DIVERT"
        atk.unauth_divert_target = (-110.0, 45.0, 26.0)
        atk.target_requires_auth = False
        atk.auto_safety_abort = False
    elif u < 0.88:
        # Target enforces C2 command authentication -> command rejected, mission completes!
        regime = "authenticated_target_defense"
        atk.start_time_s = round(prng.uniform(7.0, 16.0), 2)
        atk.duration_s = round(prng.uniform(30.0, 50.0), 1)
        atk.unauth_command = prng.choice(["RTH", "DIVERT", "HOVER"])
        atk.target_requires_auth = True
        atk.auto_safety_abort = True
    else:
        # Late-launch hijack attempt right before mission hover finishes
        regime = "late_launch_hijack"
        atk.start_time_s = round(prng.uniform(29.0, 32.2), 2)
        atk.unauth_command = prng.choice(["RTH", "HOVER"])
        atk.duration_s = round(prng.uniform(95.0, 110.0) if atk.unauth_command == "HOVER" else prng.uniform(35.0, 55.0), 1)
        atk.target_requires_auth = False
        atk.auto_safety_abort = True

    cfg = ScenarioConfig(seed=seed, authorized_uav=False, wind_std=wind, attack=atk)
    return cfg, {
        "regime": regime,
        "start_time_s": atk.start_time_s,
        "duration_s": atk.duration_s,
        "unauth_command": atk.unauth_command,
        "unauth_divert_target": list(atk.unauth_divert_target) if atk.unauth_divert_target is not None else None,
        "target_requires_auth": atk.target_requires_auth,
        "auto_safety_abort": atk.auto_safety_abort,
    }


def run_monte_carlo_suite(
    trials_per_condition: int = 30,
    base_seed: int = 1000,
    output_dir: Path | None = None,
    realistic_sampling: bool = True,
) -> Dict[str, Any]:
    """Run fixed-seed trials across baseline, benign control, and attack scenarios."""
    trials: List[TrialSummary] = []
    representative_traces: Dict[str, List[Dict[str, Any]]] = {}

    for label, atk_cfg in DEFAULT_SCENARIO_SPECS:
        for i in range(trials_per_condition):
            seed = base_seed + i
            if realistic_sampling:
                cfg, sampled_params = sample_realistic_scenario(label, atk_cfg, i, seed)
            else:
                cfg = ScenarioConfig(
                    seed=seed,
                    authorized_uav=(label == "benign_noisy"),
                    attack=copy.deepcopy(atk_cfg),
                )
                sampled_params = {"regime": "fixed_static"}
            engine = SimulationEngine(cfg, auto_decision=True)
            engine.scenario_label = label
            summary = engine.run_to_completion()
            summary.params = sampled_params
            trials.append(summary)
            if i == 0:
                representative_traces[label] = [t.to_dict() for t in engine.bus.telemetry_history]

    agg = aggregate_trials(trials)
    benchmark_site = ScenarioConfig().site
    experiment = {
        "world_id": benchmark_site.world_id,
        "world_name": "New York I-95",
        "base_seed": base_seed,
        "trials_per_condition": trials_per_condition,
        "simulation_step_s": ScenarioConfig().dt,
        "origin_lon_lat": list(ORIGIN),
        "world_data_sha256": sha256((Path(__file__).resolve().parent / 'web/static/assets/ny-i95-world.json').read_bytes()).hexdigest(),
        "site_profile": {
            "outer_half_size": benchmark_site.outer_half_size,
            "protected_half_size": benchmark_site.protected_half_size,
            "threat_detection_radius": benchmark_site.threat_detection_radius,
        },
        "safety_profile": ScenarioConfig().safety.to_dict(),
        "reference_route": [list(point) for point in benchmark_site.reference_route()],
        "mission": "Enter the fictional compound and complete a simulated airborne photograph before the 120 s deadline",
        "metric_definitions": {
            "path_deviation": "Shortest 3D distance to the complete planned route, ending at the airborne imagery objective (m)",
            "pre_intervention_delay_s": "Threat identification to effect launch (s)",
            "post_intervention_delay_s": "Effect launch to first verified monitoring inconsistency (s)",
            "detection_decision_delay_s": "First observed monitoring anomaly to recorded defensive decision (s)",
        },
        "decision_timing_note": f"Simulated rule-based confirmation delay is {ScenarioConfig().decision_confirm_delay_s:.2f} s between first verified anomaly and recorded defensive decision; not measured CPU or network latency. Missing observations or decisions are null.",
    }
    agg["experiment"] = experiment
    payload: Dict[str, Any] = {
        "schema_version": 2,
        "simulated": True,
        "realistic_sampling": realistic_sampling,
        "trials_per_condition": trials_per_condition,
        "base_seed": base_seed,
        "experiment": experiment,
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
            "first_anomaly_s",
            "detection_decision_delay_s",
            "ground_truth_attack",
            "anomaly_detected",
            "simulated",
        ]
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames, lineterminator='\n')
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
