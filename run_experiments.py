"""CLI runner for reproducible CCY4301 Monte Carlo experiments and SVG charts."""

from __future__ import annotations

import argparse
from pathlib import Path

from anti_drone.experiments import run_monte_carlo_suite


def main() -> None:
    parser = argparse.ArgumentParser(description="Run CCY4301 offline anti-drone simulation experiments.")
    parser.add_argument("--trials", type=int, default=30, help="Fixed-seed trials per scenario condition (default: 30)")
    parser.add_argument("--seed", type=int, default=1000, help="Base random seed (default: 1000)")
    parser.add_argument("--out", type=Path, default=Path("results"), help="Output directory (default: results)")
    args = parser.parse_args()

    result = run_monte_carlo_suite(
        trials_per_condition=args.trials,
        base_seed=args.seed,
        output_dir=args.out,
    )
    summary = result["summary"]
    print("\n=== CCY4301 ANTI-DRONE SIMULATION RESULTS [SIMULATED ONLY] ===")
    print(f"Total simulated trials: {summary['total_trials']} ({args.trials} per condition)")
    print("Benchmark world: New York I-95 (same geographic and safety profile as interactive flight)")
    print("-" * 92)
    print(
        f"{'Scenario':<18} {'Comp%':>7} {'SafeDisr%':>10} {'SafetyBr%':>10} "
        f"{'Max e(k)':>9} {'MaxDev':>8} {'PreDel':>8} {'PostDel':>8}"
    )
    print("-" * 92)
    for label, st in summary["scenarios"].items():
        pre = f"{st['mean_pre_delay_s']:.2f}s" if st["mean_pre_delay_s"] is not None else "  n/a"
        post = f"{st['mean_post_delay_s']:.2f}s" if st["mean_post_delay_s"] is not None else "  n/a"
        print(
            f"{label:<18} {st['mission_completion_rate']*100:>6.1f}% "
            f"{st['safe_disruption_rate']*100:>9.1f}% {st['safety_breach_rate']*100:>9.1f}% "
            f"{st['mean_max_ek_m']:>8.2f}m {st['mean_max_path_deviation_m']:>7.2f}m {pre:>8} {post:>8}"
        )
    cm = summary["confusion_matrix"]
    print("-" * 92)
    print(
        f"Confusion Matrix [SIMULATED]: TP={cm['tp']} FP={cm['fp']} TN={cm['tn']} FN={cm['fn']} | "
        f"Acc={cm['accuracy']*100:.1f}% Prec={cm['precision']*100:.1f}% "
        f"Rec={cm['recall']*100:.1f}% F1={cm['f1_score']*100:.1f}% FPR={cm['false_positive_rate']*100:.1f}%"
    )
    print("Decision delay = first observed anomaly to recorded decision (simulation time):")
    for label, stats in summary["scenarios"].items():
        delay = stats["mean_detection_decision_delay_s"]
        value = f"{delay:.3f} s" if delay is not None else "n/a (no eligible observation/decision pair)"
        print(f"  {label}: {value}; samples={stats['decision_delay_samples']}")
    print(result["experiment"]["decision_timing_note"])
    print(f"Exported JSON, CSV, and 4 SVG charts to: {args.out.resolve()}")


if __name__ == "__main__":
    main()
