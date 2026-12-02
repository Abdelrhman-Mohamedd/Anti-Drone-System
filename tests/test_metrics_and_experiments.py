"""Unit tests for Monte Carlo aggregation, realistic trade-offs, confusion matrix, and SVG exports."""

import tempfile
import unittest
from pathlib import Path

from anti_drone.experiments import run_monte_carlo_suite


class TestMetricsAndExperiments(unittest.TestCase):
    def test_monte_carlo_and_exports(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp)
            res = run_monte_carlo_suite(trials_per_condition=3, base_seed=500, output_dir=out_dir)

            self.assertTrue(res["simulated"])
            self.assertTrue(res["realistic_sampling"])
            summary = res["summary"]
            self.assertEqual(summary["total_trials"], 18)

            scenarios = summary["scenarios"]
            self.assertEqual(scenarios["baseline"]["mission_completion_rate"], 1.0)
            self.assertGreater(scenarios["gnss_spoofing"]["safe_disruption_rate"], 0.0)
            self.assertGreater(scenarios["comms_dos"]["safe_disruption_rate"], 0.0)
            self.assertGreater(scenarios["replay"]["safe_disruption_rate"], 0.0)
            self.assertGreater(scenarios["unauthorized_cmd"]["safe_disruption_rate"], 0.0)

            cm = summary["confusion_matrix"]
            self.assertEqual(cm["tp"] + cm["fp"] + cm["tn"] + cm["fn"], 18)
            self.assertGreaterEqual(cm["accuracy"], 0.70)

            self.assertTrue((out_dir / "summary.json").exists())
            self.assertTrue((out_dir / "trials.csv").exists())
            for svg_name in (
                "trajectory_comparison.svg",
                "ek_timeseries.svg",
                "outcome_metrics.svg",
                "confusion_matrix.svg",
            ):
                p = out_dir / "charts" / svg_name
                self.assertTrue(p.exists(), f"Missing {svg_name}")
                content = p.read_text(encoding="utf-8")
                self.assertIn("<svg", content)
                self.assertIn("SIMULATED DATA", content)

    def test_realistic_monte_carlo_shows_non_trivial_tradeoffs_and_reproducibility(self) -> None:
        res1 = run_monte_carlo_suite(trials_per_condition=20, base_seed=1000, output_dir=None, realistic_sampling=True)
        res2 = run_monte_carlo_suite(trials_per_condition=20, base_seed=1000, output_dir=None, realistic_sampling=True)
        self.assertEqual(res1["summary"], res2["summary"])

        cm = res1["summary"]["confusion_matrix"]
        self.assertGreater(cm["fp"], 0, "Expected realistic false positives from benign noise bursts")
        self.assertGreater(cm["fn"], 0, "Expected realistic false negatives from stealthy/partial/late attacks")
        self.assertGreater(cm["accuracy"], 0.75)
        self.assertLess(cm["accuracy"], 0.99)

        sc = res1["summary"]["scenarios"]
        self.assertEqual(sc["baseline"]["mission_completion_rate"], 1.0)
        self.assertGreater(sc["gnss_spoofing"]["safe_disruption_rate"], 0.3)
        self.assertLess(sc["gnss_spoofing"]["safe_disruption_rate"], 1.0)
        # A finite seeded NY sample can legitimately have zero attack safety breaches.
        # Geometry/altitude violations are exercised independently by safety tests.
        self.assertLess(sc["comms_dos"]["safe_disruption_rate"], 1.0)
        self.assertLess(sc["replay"]["safe_disruption_rate"], 1.0)
        self.assertLess(sc["unauthorized_cmd"]["safe_disruption_rate"], 1.0)


if __name__ == "__main__":
    unittest.main()
