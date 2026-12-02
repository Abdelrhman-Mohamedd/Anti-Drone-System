"""Unit tests for closed-loop CPS modules, determinism, safety boundaries, and outcomes."""

import unittest

from anti_drone.config import AttackConfig, BuildingBox, ScenarioConfig, apply_world_profile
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
        cfg.site.buildings = [BuildingBox('Test obstacle', 15, 38, 12, 36, 24)]
        eng2 = SimulationEngine(cfg)
        eng2.controller.set_mode("MANUAL")
        eng2.backend.teleport(Vec3(25.0, 25.0, 10.0))  # Inside the explicit test obstacle
        eng2.step()
        self.assertTrue(eng2.safety.safety_breach)

    def test_ny_i95_helipad_precision_alignment_and_ground_touchdown(self) -> None:
        cfg = apply_world_profile(ScenarioConfig(seed=42, attack=AttackConfig(attack_type="none")), "ny_i95")
        self.assertEqual(cfg.site.target_waypoint, (0.0, 0.0, 18.0))
        eng = SimulationEngine(cfg)
        summary = eng.run_to_completion()
        self.assertEqual(summary.outcome, "completed")
        self.assertFalse(summary.safety_breach)
        # Confirm it entered LANDING phase and descended smoothly past 18 m down to (0, 0, 0)
        modes = {snap.flight_mode for snap in eng.bus.telemetry_history}
        self.assertIn("LANDING", modes)
        final_pos = eng.backend.get_ground_truth().position
        self.assertLess(abs(final_pos.x), 0.35)
        self.assertLess(abs(final_pos.y), 0.35)
        self.assertLessEqual(final_pos.z, 0.08)

        # Also verify manual PILOT 'land()' near the helipad centers and lands cleanly on (0, 0, 0)
        eng_pilot = SimulationEngine(cfg, auto_decision=False)
        eng_pilot.reset(cfg, auto_decision=False, pilot_mode=True)
        eng_pilot.backend.teleport(Vec3(4.5, -3.5, 16.0))
        eng_pilot.controller.p_reported = Vec3(4.5, -3.5, 16.0)
        eng_pilot.controller.land(current_pos=Vec3(4.5, -3.5, 16.0))
        for _ in range(250):
            eng_pilot.step()
            if eng_pilot.controller.landed:
                break
        self.assertTrue(eng_pilot.controller.landed)
        self.assertFalse(eng_pilot.safety.safety_breach)
        p_land = eng_pilot.backend.get_ground_truth().position
        self.assertLess(abs(p_land.x), 0.45)
        self.assertLess(abs(p_land.y), 0.45)
        self.assertLessEqual(p_land.z, 0.08)

    def test_gnss_spoofing_disrupts_helipad_landing_even_with_moderate_bias(self) -> None:
        # Moderate 6.5 m GPS spoof applied right as the UAV arrives over (0, 0, 18) must pull it off the H
        # and prevent landing completion (landing controller must trust filtered GNSS, not omniscient truth).
        cfg = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="gnss_spoofing",
                    start_time_s=28.0,
                    duration_s=90.0,
                    spoof_bias_xyz=(5.5, -3.5, 0.0),
                    spoof_mode="ramp",
                    spoof_ramp_s=2.0,
                ),
            ),
            "ny_i95",
        )
        eng = SimulationEngine(cfg)
        summary = eng.run_to_completion()
        self.assertNotEqual(summary.outcome, "completed")
        self.assertTrue(summary.success)
        self.assertFalse(summary.safety_breach)
        self.assertGreater(summary.max_ek_m, 5.5)

        # In PILOT mode, GPS spoofing launched mid-auto-landing must cleanly cancel landing_active & pull UAV away
        cfg_pilot = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="gnss_spoofing",
                    start_time_s=0.0,
                    duration_s=30.0,
                    spoof_bias_xyz=(20.0, -15.0, 0.0),
                    spoof_mode="step",
                ),
            ),
            "ny_i95",
        )
        eng_p = SimulationEngine(cfg_pilot, auto_decision=False)
        eng_p.reset(cfg_pilot, auto_decision=False, pilot_mode=True)
        eng_p.backend.teleport(Vec3(0.5, -0.5, 12.0))
        eng_p.controller.p_reported = Vec3(0.5, -0.5, 12.0)
        eng_p.controller.land(current_pos=Vec3(0.5, -0.5, 12.0))
        for _ in range(15):
            eng_p.step()
        self.assertTrue(eng_p.controller.landing_active)
        eng_p.attack_sim.launch(eng_p.backend.get_ground_truth().time_s)
        for _ in range(30):
            eng_p.step()
        self.assertFalse(eng_p.controller.landing_active)
        self.assertFalse(eng_p.controller.pilot_auto_land)
        self.assertEqual(eng_p.controller.flight_mode, "PILOT")
        p_after = eng_p.backend.get_ground_truth().position
        self.assertGreater(abs(p_after.x) + abs(p_after.y), 3.0)

    def test_comms_dos_blackout_aborts_helipad_landing_into_hover_and_rth(self) -> None:
        cfg = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="comms_dos",
                    start_time_s=0.0,
                    duration_s=25.0,
                    dos_blackout=True,
                ),
            ),
            "ny_i95",
        )
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)
        eng.backend.teleport(Vec3(0.4, -0.3, 14.0))
        eng.controller.p_reported = Vec3(0.4, -0.3, 14.0)
        eng.controller.land(current_pos=Vec3(0.4, -0.3, 14.0))
        for _ in range(15):
            eng.step()
        self.assertTrue(eng.controller.landing_active)
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(30):  # 3.0 s -> CONTINGENCY_HOVER
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_HOVER")
        self.assertFalse(eng.controller.landing_active)
        self.assertFalse(eng.controller.pilot_auto_land)
        for _ in range(35):  # > 5.0 s -> CONTINGENCY_RTH
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_RTH")

    def test_replay_with_deep_window_aborts_active_helipad_landing(self) -> None:
        cfg = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="replay",
                    start_time_s=0.0,
                    duration_s=40.0,
                    replay_window_s=25.0,
                ),
            ),
            "ny_i95",
        )
        eng = SimulationEngine(cfg, auto_decision=False)
        # Let autonomous flight reach LANDING over (0, 0, 18) -> descending
        for _ in range(420):
            snap = eng.step()
            if snap.flight_mode == "LANDING" and snap.p_reference.z < 14.0:
                break
        self.assertTrue(eng.controller.landing_active)
        # Launch deep-history Replay -> replays earlier waypoint away from (0, 0, 18) and must abort landing!
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(40):
            eng.step()
        self.assertFalse(eng.controller.landing_active)
        self.assertEqual(eng.controller.flight_mode, "SCRIPTED")
        alert_codes = {a.code for a in eng.bus.alerts}
        self.assertIn("STALE_MESSAGE", alert_codes)
        self.assertNotIn("LINK_DEGRADATION", alert_codes)

    def test_unauthorized_divert_sets_unauth_mode_aborts_landing_and_auth_blocks(self) -> None:
        # 1. Auth disabled + DIVERT launched mid-helipad-landing: must abort landing, enter UNAUTH_DIVERT, 0% packet loss
        cfg_div = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="unauthorized_cmd",
                    start_time_s=0.0,
                    duration_s=35.0,
                    unauth_command="DIVERT",
                    target_requires_auth=False,
                ),
            ),
            "ny_i95",
        )
        eng = SimulationEngine(cfg_div, auto_decision=False)
        eng.reset(cfg_div, auto_decision=False, pilot_mode=True)
        eng.backend.teleport(Vec3(0.4, -0.4, 14.0))
        eng.controller.p_reported = Vec3(0.4, -0.4, 14.0)
        eng.controller.land(current_pos=Vec3(0.4, -0.4, 14.0))
        for _ in range(15):
            eng.step()
        self.assertTrue(eng.controller.landing_active)
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(40):
            eng.step()
        self.assertFalse(eng.controller.landing_active)
        self.assertEqual(eng.controller.flight_mode, "UNAUTH_DIVERT")
        self.assertEqual(eng.bus.latest().packet_loss_rate, 0.0)
        alert_codes = {a.code for a in eng.bus.alerts}
        self.assertIn("UNAUTH_COMMAND", alert_codes)
        self.assertNotIn("LINK_DEGRADATION", alert_codes)

        # 2. Auth enabled: forged DIVERT is rejected, landing continues cleanly to touchdown!
        cfg_auth = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="unauthorized_cmd",
                    start_time_s=0.0,
                    duration_s=35.0,
                    unauth_command="DIVERT",
                    target_requires_auth=True,
                ),
            ),
            "ny_i95",
        )
        eng_auth = SimulationEngine(cfg_auth, auto_decision=False)
        eng_auth.reset(cfg_auth, auto_decision=False, pilot_mode=True)
        eng_auth.backend.teleport(Vec3(0.4, -0.4, 14.0))
        eng_auth.controller.p_reported = Vec3(0.4, -0.4, 14.0)
        eng_auth.controller.land(current_pos=Vec3(0.4, -0.4, 14.0))
        eng_auth.attack_sim.launch(eng_auth.backend.get_ground_truth().time_s)
        for _ in range(220):
            eng_auth.step()
            if eng_auth.controller.landed:
                break
        self.assertTrue(eng_auth.controller.landed)
        ev_codes = [e.event_type for e in eng_auth.bus.events]
        self.assertIn("UNAUTH_CMD_REJECTED", ev_codes)
        self.assertEqual(ev_codes.count("UNAUTH_CMD_REJECTED"), 1)


if __name__ == "__main__":
    unittest.main()
