"""Unit tests for closed-loop CPS modules, determinism, safety boundaries, and outcomes."""

import unittest

from anti_drone.config import AttackConfig, ScenarioConfig
from anti_drone.models import Vec3
from anti_drone.simulation import SimulationEngine


class TestSimulationCore(unittest.TestCase):
    def test_deterministic_reproducibility(self) -> None:
        cfg1 = ScenarioConfig(seed=77, attack=AttackConfig(attack_type="gnss_spoofing"))
        cfg2 = ScenarioConfig(seed=77, attack=AttackConfig(attack_type="gnss_spoofing"))
        s1 = SimulationEngine(cfg1).run_to_completion()
        s2 = SimulationEngine(cfg2).run_to_completion()
        self.assertEqual(s1.outcome, s2.outcome)
        self.assertEqual(s1.max_ek_m, s2.max_ek_m)
        self.assertEqual(s1.max_path_deviation_m, s2.max_path_deviation_m)
        self.assertEqual(s1.duration_s, s2.duration_s)

    def test_baseline_completes_safely(self) -> None:
        cfg = ScenarioConfig(seed=42, attack=AttackConfig(attack_type="none"))
        summary = SimulationEngine(cfg).run_to_completion()
        self.assertEqual(summary.outcome, "completed")
        self.assertFalse(summary.safety_breach)
        self.assertTrue(summary.protected_zone_intruded)
        self.assertFalse(summary.anomaly_detected)
        self.assertLess(summary.max_ek_m, 4.5)

    def test_benign_noisy_control_stays_nominal(self) -> None:
        cfg = ScenarioConfig(seed=42, authorized_uav=True, attack=AttackConfig(attack_type="benign_noisy"))
        summary = SimulationEngine(cfg).run_to_completion()
        self.assertEqual(summary.outcome, "completed")
        self.assertFalse(summary.safety_breach)
        self.assertFalse(summary.anomaly_detected)

    def test_gnss_spoofing_causes_closed_loop_diversion(self) -> None:
        cfg = ScenarioConfig(
            seed=42,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                start_time_s=6.0,
                duration_s=115.0,
                spoof_bias_xyz=(45.0, -35.0, 0.0),
            ),
        )
        summary = SimulationEngine(cfg).run_to_completion()
        self.assertEqual(summary.outcome, "diverted")
        self.assertTrue(summary.success)
        self.assertFalse(summary.safety_breach)
        self.assertGreater(summary.max_ek_m, 40.0)
        self.assertGreater(summary.max_path_deviation_m, 20.0)
        self.assertTrue(summary.anomaly_detected)

    def test_comms_dos_triggers_contingency_rth(self) -> None:
        cfg = ScenarioConfig(
            seed=42,
            attack=AttackConfig(attack_type="comms_dos", start_time_s=6.0, duration_s=30.0, dos_blackout=True),
        )
        summary = SimulationEngine(cfg).run_to_completion()
        self.assertEqual(summary.outcome, "interrupted")
        self.assertTrue(summary.success)
        self.assertFalse(summary.safety_breach)
        self.assertTrue(summary.anomaly_detected)

    def test_replay_attack_disrupts_mission_and_flags_stale_messages(self) -> None:
        cfg = ScenarioConfig(
            seed=42,
            attack=AttackConfig(attack_type="replay", start_time_s=6.0, duration_s=115.0, replay_window_s=10.0),
        )
        summary = SimulationEngine(cfg).run_to_completion()
        self.assertNotEqual(summary.outcome, "completed")
        self.assertTrue(summary.success)
        self.assertFalse(summary.safety_breach)
        self.assertTrue(summary.anomaly_detected)

    def test_unauthorized_command_auth_vs_no_auth(self) -> None:
        cfg_vuln = ScenarioConfig(
            seed=42,
            attack=AttackConfig(attack_type="unauthorized_cmd", start_time_s=8.0, duration_s=45.0, target_requires_auth=False),
        )
        res_vuln = SimulationEngine(cfg_vuln).run_to_completion()
        self.assertEqual(res_vuln.outcome, "interrupted")

        cfg_auth = ScenarioConfig(
            seed=42,
            attack=AttackConfig(attack_type="unauthorized_cmd", start_time_s=8.0, duration_s=45.0, target_requires_auth=True),
        )
        res_auth = SimulationEngine(cfg_auth).run_to_completion()
        self.assertEqual(res_auth.outcome, "completed")

    def test_safety_envelope_catches_low_altitude_and_outer_perimeter(self) -> None:
        cfg = ScenarioConfig(seed=10, attack=AttackConfig(attack_type="none"))
        eng = SimulationEngine(cfg)
        eng.controller.set_mode("MANUAL")
        eng.controller.set_manual_input(0.0, 0.0, -3.5)
        for _ in range(80):
            eng.step()
        self.assertTrue(eng.safety.safety_breach)
        self.assertIn("LOW_ALTITUDE", eng.safety.safety_reasons)

        # Verify building clearance check also works
        eng2 = SimulationEngine(cfg)
        eng2.controller.set_mode("MANUAL")
        eng2.backend.teleport(Vec3(25.0, 25.0, 10.0))  # Inside Reactor-A
        eng2.step()
        self.assertTrue(eng2.safety.safety_breach)


if __name__ == "__main__":
    unittest.main()
