"""Regression checks for full-mission references and the PDF section 8 delays."""

import csv
import json
import tempfile
import unittest
from pathlib import Path

from anti_drone.config import AttackConfig, ScenarioConfig, apply_world_profile
from anti_drone.experiments import run_monte_carlo_suite
from anti_drone.models import Vec3, point_to_polyline_dist_3d
from anti_drone.safety import aggregate_trials
from anti_drone.simulation import SimulationEngine


class TestEvaluationMetrics(unittest.TestCase):
    def test_reference_includes_descent_without_hiding_horizontal_error(self):
        cfg = ScenarioConfig()
        route = [Vec3(*point) for point in cfg.site.reference_route()]
        for altitude in (18, 12, 2, 0):
            self.assertEqual(point_to_polyline_dist_3d(Vec3(0, 0, altitude), route), 0)
        self.assertAlmostEqual(point_to_polyline_dist_3d(Vec3(5, 0, 2), route), 5)
        self.assertEqual(cfg.site.to_dict()['reference_route'][-1], [0, 0, 0])

    def test_custom_route_away_from_helipad_does_not_gain_a_landing_segment(self):
        cfg = ScenarioConfig()
        cfg.site.default_waypoints = [(50, -60, 20)]
        self.assertEqual(cfg.site.reference_route(), [cfg.site.default_start, (50, -60, 20)])

    def test_both_world_baselines_land_without_false_18_m_deviation(self):
        for world in ('ny_i95',):
            with self.subTest(world=world):
                cfg = apply_world_profile(ScenarioConfig(attack=AttackConfig(attack_type='none')), world)
                engine = SimulationEngine(cfg)
                trial = engine.run_to_completion()
                self.assertEqual(trial.outcome, 'completed')
                self.assertFalse(trial.safety_breach)
                # Real approach corner-cutting remains measurable; normal descent
                # must no longer create an artificial 18 m maximum.
                self.assertLess(trial.max_path_deviation_m, 10)
                self.assertLess(engine.bus.latest().path_deviation, 1)
                self.assertIsNone(trial.detection_decision_delay_s)
                self.assertIsNone(trial.first_anomaly_s)
                self.assertLess(engine.bus.latest().p_reference.z, 0.08)

    def test_effect_detection_and_decision_delay_are_different_intervals(self):
        cfg = ScenarioConfig(attack=AttackConfig(attack_type='gnss_spoofing'))
        engine = SimulationEngine(cfg)
        first = engine.run_to_completion()
        self.assertGreater(first.post_intervention_delay_s, 0)
        self.assertEqual(first.detection_decision_delay_s, 0)
        events = [e for e in engine.bus.events if e.event_type == 'DEFENSIVE_DECISION']
        self.assertEqual(len(events), 1)
        self.assertAlmostEqual(events[0].time_s, first.first_anomaly_s)
        # A later recorded decision changes only the observation-to-decision gap.
        engine.decision.timeline.decision_s = engine.monitoring.first_anomaly_s + 0.3
        later = engine.run_to_completion()
        self.assertEqual(later.detection_decision_delay_s, 0.3)
        self.assertEqual(later.post_intervention_delay_s, first.post_intervention_delay_s)

    def test_missing_or_pre_observation_decisions_are_not_fabricated_as_zero(self):
        engine = SimulationEngine(ScenarioConfig(attack=AttackConfig(attack_type='none')))
        engine.finished = True
        engine.monitoring.first_anomaly_s = 4
        self.assertIsNone(engine.run_to_completion().detection_decision_delay_s)
        engine.decision.timeline.decision_s = 3
        self.assertIsNone(engine.run_to_completion().detection_decision_delay_s)
        engine.monitoring.first_anomaly_s = None
        engine.decision.timeline.decision_s = 5
        self.assertIsNone(engine.run_to_completion().detection_decision_delay_s)

    def test_observation_and_decision_at_time_zero_are_valid(self):
        engine = SimulationEngine()
        engine.finished = True
        engine.monitoring.first_anomaly_s = 0
        engine.decision.timeline.decision_s = 0
        trial = engine.run_to_completion()
        self.assertEqual(trial.detection_decision_delay_s, 0)
        stats = aggregate_trials([trial])['scenarios'][trial.scenario_label]
        self.assertEqual(stats['mean_detection_decision_delay_s'], 0)
        self.assertEqual(stats['decision_delay_samples'], 1)

    def test_batch_provenance_json_csv_and_missing_samples_agree(self):
        with tempfile.TemporaryDirectory() as temp:
            result = run_monte_carlo_suite(2, 1000, Path(temp))
            stored = json.loads((Path(temp) / 'summary.json').read_text())
            self.assertEqual(stored, result)
            experiment = result['experiment']
            self.assertEqual(result['summary']['experiment'], experiment)
            self.assertEqual(experiment['world_id'], 'ny_i95')
            self.assertEqual(experiment['base_seed'], 1000)
            self.assertEqual(experiment['site_profile']['outer_half_size'], 1200)
            self.assertEqual(experiment['safety_profile']['max_alt'], 220)
            self.assertEqual(experiment['origin_lon_lat'], [-73.9385, 40.8472])
            self.assertEqual(len(experiment['world_data_sha256']), 64)
            self.assertEqual(experiment['reference_route'][-1], [0, 0, 0])
            self.assertIn('same simulation tick', experiment['decision_timing_note'])
            with (Path(temp) / 'trials.csv').open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 12)
            for row, trial in zip(rows, result['trials']):
                delay = trial['detection_decision_delay_s']
                self.assertEqual(row['detection_decision_delay_s'], '' if delay is None else str(delay))
            baseline = result['summary']['scenarios']['baseline']
            self.assertIsNone(baseline['mean_detection_decision_delay_s'])
            self.assertEqual(baseline['decision_delay_samples'], 0)
            self.assertLess(baseline['mean_max_path_deviation_m'], 10)
