"""Tests verifying that live cyberattacks physically affect the drone while a player flies in PILOT game mode."""

import unittest

from anti_drone.config import AttackConfig, ScenarioConfig
from anti_drone.models import vec_dist
from anti_drone.simulation import SimulationEngine


class TestPilotGameAttacks(unittest.TestCase):
    def test_pilot_gnss_spoofing_pulls_moving_player_off_course(self) -> None:
        # Clean pilot flight holding W (forward 8 m/s)
        cfg_clean = ScenarioConfig(dt=0.05, seed=42, attack=AttackConfig(attack_type="none"))
        eng_clean = SimulationEngine(cfg_clean, auto_decision=False)
        eng_clean.reset(cfg_clean, auto_decision=False, pilot_mode=True)
        eng_clean.controller.set_pilot_input(fwd=8.0, right=0.0, up=0.0, yaw_rate_dps=0.0)
        for _ in range(160):  # 8 seconds
            eng_clean.step()

        # Attacked pilot flight holding identical W, with GNSS spoofing launched mid-flight at t=2s
        cfg_spoof = ScenarioConfig(
            dt=0.05,
            seed=42,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                duration_s=40.0,
                spoof_bias_xyz=(45.0, -35.0, 0.0),
                spoof_mode="ramp",
                spoof_ramp_s=3.0,
            ),
        )
        eng_spoof = SimulationEngine(cfg_spoof, auto_decision=False)
        eng_spoof.reset(cfg_spoof, auto_decision=False, pilot_mode=True)
        eng_spoof.controller.set_pilot_input(fwd=8.0, right=0.0, up=0.0, yaw_rate_dps=0.0)
        for i in range(160):
            if i == 40:  # t = 2.0s mid-flight!
                eng_spoof.attack_sim.launch(eng_spoof.backend.get_ground_truth().time_s)
            eng_spoof.step()

        p_clean = eng_clean.backend.get_ground_truth().position
        p_spoof = eng_spoof.backend.get_ground_truth().position
        self.assertGreater(vec_dist(p_clean, p_spoof), 18.0)
        self.assertGreater(eng_spoof.monitoring.max_ek_m, 35.0)

    def test_pilot_comms_dos_locks_out_sticks_and_stop_restores_control(self) -> None:
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            attack=AttackConfig(attack_type="comms_dos", duration_s=30.0, dos_blackout=True),
        )
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)
        eng.controller.set_pilot_input(fwd=7.0, right=0.0, up=0.0)
        for _ in range(20):
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "PILOT")

        # Launch full blackout mid-flight while player still holds W
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(25):  # 2.5s -> triggers CONTINGENCY_HOVER
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_HOVER")

        for _ in range(30):  # >5.0s -> triggers CONTINGENCY_RTH
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_RTH")

        # Stop attack -> pilot control automatically restored!
        eng.attack_sim.stop(eng.backend.get_ground_truth().time_s)
        eng.controller.clear_attack_latches_for_pilot()
        for _ in range(5):
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "PILOT")

    def test_pilot_comms_dos_high_latency_and_partial_drop_degrade_link(self) -> None:
        # 1. Pure high latency (2.0 s, 0% drop) must degrade link_health and trigger monitoring anomaly
        cfg_lat = ScenarioConfig(
            dt=0.05,
            seed=42,
            attack=AttackConfig(
                attack_type="comms_dos",
                duration_s=20.0,
                dos_blackout=False,
                dos_drop_rate=0.0,
                dos_latency_s=2.0,
            ),
        )
        eng_lat = SimulationEngine(cfg_lat, auto_decision=False)
        eng_lat.reset(cfg_lat, auto_decision=False, pilot_mode=True)
        for _ in range(10):
            eng_lat.step()
        eng_lat.attack_sim.launch(eng_lat.backend.get_ground_truth().time_s)
        min_health = 1.0
        for _ in range(80):  # 4.0 s
            snap = eng_lat.step()
            min_health = min(min_health, snap.link_health)
        self.assertLess(min_health, 0.80)
        self.assertTrue(eng_lat.monitoring.anomaly_detected)
        alert_codes = {a.code for a in eng_lat.bus.alerts}
        self.assertIn("LINK_DEGRADATION", alert_codes)
        self.assertIn("STALE_MESSAGE", alert_codes)

        # 2. Heavy partial drop (75% + 0.6 s latency) produces realistic bursts and link degradation
        cfg_part = ScenarioConfig(
            dt=0.04,
            seed=42,
            attack=AttackConfig(
                attack_type="comms_dos",
                duration_s=25.0,
                dos_blackout=False,
                dos_drop_rate=0.75,
                dos_latency_s=0.6,
            ),
        )
        eng_part = SimulationEngine(cfg_part, auto_decision=False)
        eng_part.reset(cfg_part, auto_decision=False, pilot_mode=True)
        eng_part.controller.set_pilot_input(fwd=7.0, right=0.0, up=0.0)
        for _ in range(15):
            eng_part.step()
        eng_part.attack_sim.launch(eng_part.backend.get_ground_truth().time_s)
        saw_hover = False
        min_part_health = 1.0
        for _ in range(250):  # 10 s
            snap = eng_part.step()
            min_part_health = min(min_part_health, snap.link_health)
            if snap.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH"):
                saw_hover = True
        self.assertLess(min_part_health, 0.55)
        self.assertTrue(eng_part.monitoring.anomaly_detected)
        self.assertTrue(saw_hover, "Heavy 75% burst jamming should trigger at least one failsafe hover dropout")

    def test_pilot_replay_overrides_live_reverse_stick_with_recorded_forward_climb(self) -> None:
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            attack=AttackConfig(attack_type="replay", duration_s=20.0, replay_window_s=4.0),
        )
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)

        # Phase 1: Player climbs straight UP (+3.5 m/s) for 3 seconds
        eng.controller.set_pilot_input(fwd=0.0, right=0.0, up=3.5, yaw_rate_dps=0.0)
        for _ in range(30):
            eng.step()
        z_before_replay = eng.backend.get_ground_truth().position.z

        # Phase 2: Replay launches at t=3.0s while player tries to descend (-3.5 m/s)!
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        eng.controller.set_pilot_input(fwd=0.0, right=0.0, up=-3.5, yaw_rate_dps=0.0)
        for _ in range(25):
            eng.step()
        z_after_replay = eng.backend.get_ground_truth().position.z

        # Because replayed packets command +3.5 m/s UP, drone continues climbing despite player holding descend!
        self.assertGreater(z_after_replay, z_before_replay + 3.0)
        self.assertTrue(eng.monitoring.anomaly_detected)
        # Replay delivers old packets (0% packet loss) -> must flag STALE_MESSAGE, NOT false LINK_DEGRADATION!
        alert_codes = {a.code for a in eng.bus.alerts}
        self.assertIn("STALE_MESSAGE", alert_codes)
        self.assertNotIn("LINK_DEGRADATION", alert_codes)
        self.assertEqual(eng.bus.latest().packet_loss_rate, 0.0)

    def test_pilot_replay_after_hover_pause_replays_prior_motion(self) -> None:
        # Simulates real UX: player flies forward, then pauses hovering for 5 s to click Arm & Apply on Tab 2.
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            attack=AttackConfig(attack_type="replay", duration_s=15.0, replay_window_s=4.0),
        )
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)
        # Fly climbing + forward for 3 s
        eng.controller.set_pilot_input(fwd=6.0, right=0.0, up=2.5, yaw_rate_dps=0.0)
        for _ in range(30):
            eng.step()
        # Hover stationary for 5 s (longer than 4 s replay_window_s)
        eng.controller.set_pilot_input(fwd=0.0, right=0.0, up=0.0, yaw_rate_dps=0.0)
        for _ in range(50):
            eng.step()
        p_before = eng.backend.get_ground_truth().position
        # Launch replay -> must rewind past the idle hover gap and replay the earlier climb/forward clip!
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(25):
            eng.step()
        p_after = eng.backend.get_ground_truth().position
        self.assertGreater(vec_dist(p_before, p_after), 4.0)
        self.assertGreater(p_after.z, p_before.z + 2.0)

    def test_pilot_unauthorized_command_hijack_and_auth_defense(self) -> None:
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                duration_s=25.0,
                unauth_command="HOVER",
                target_requires_auth=False,
            ),
        )
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)
        eng.controller.set_pilot_input(fwd=8.0, right=0.0, up=0.0)
        for _ in range(15):
            eng.step()
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(15):
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_HOVER")


if __name__ == "__main__":
    unittest.main()
