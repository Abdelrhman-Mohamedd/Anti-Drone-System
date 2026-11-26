"""Unit tests for Monte Carlo aggregation, confusion matrix, and SVG exports."""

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
            summary = res["summary"]
            self.assertEqual(summary["total_trials"], 18)

            scenarios = summary["scenarios"]
            self.assertEqual(scenarios["baseline"]["mission_completion_rate"], 1.0)
            self.assertEqual(scenarios["gnss_spoofing"]["total_disruption_rate"], 1.0)
            self.assertGreater(scenarios["gnss_spoofing"]["safe_disruption_rate"], 0.0)
            self.assertEqual(scenarios["comms_dos"]["safe_disruption_rate"], 1.0)
            self.assertEqual(scenarios["replay"]["safe_disruption_rate"], 1.0)

            cm = summary["confusion_matrix"]
            self.assertEqual(cm["tp"] + cm["fp"] + cm["tn"] + cm["fn"], 18)
            self.assertGreaterEqual(cm["accuracy"], 0.85)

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


if __name__ == "__main__":
    unittest.main()
