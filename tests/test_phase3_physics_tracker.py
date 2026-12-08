"""Phase 3 verification tests: aerodynamics/PI wind, 4S LiPo battery & failsafe,
high-speed crash physics, Defender C-UAS Radar/Remote-ID tracker, and decision latency.
"""

from __future__ import annotations

import math
import unittest

from anti_drone.config import AttackConfig, BuildingBox, ScenarioConfig, apply_world_profile
from anti_drone.models import Vec3, vec_dist
from anti_drone.physics import RigidBody6DoFUAVBackend
from anti_drone.simulation import SimulationEngine


class TestPhase3PhysicsAndTracker(unittest.TestCase):
    def test_quadratic_drag_and_pi_wind_integrator_reject_steady_wind(self) -> None:
        backend = RigidBody6DoFUAVBackend(wind_std=0.0)
        start = Vec3(0.0, 0.0, 80.0)
        backend.reset(start, seed=7)
        # Inject constant lateral wind gust without random turbulence
        backend._wind = Vec3(4.5, -2.5, 0.0)
        for _ in range(50):  # 5.0 s hover command in steady crosswind
            st = backend.step(Vec3(0.0, 0.0, 0.0), 0.0, 0.1)
            backend._wind = Vec3(4.5, -2.5, 0.0)

        # PI velocity integrator should cancel steady-state velocity drift and pitch/roll into the wind
        self.assertLess(math.hypot(st.velocity.x, st.velocity.y), 0.25)
        self.assertGreater(
            math.hypot(st.attitude.roll_deg, st.attitude.pitch_deg),
            0.4,
            "Quadrotor must lean into steady wind to reject quadratic aerodynamic drag",
        )
        hover_power = st.power_w

        # High-speed forward + climb command consumes significantly more electrical power than hover
        backend._wind = Vec3(0.0, 0.0, 0.0)
        for _ in range(10):
            st_fast = backend.step(Vec3(9.0, 0.0, 3.5), 0.0, 0.1)
            backend._wind = Vec3(0.0, 0.0, 0.0)
        self.assertGreater(st_fast.power_w, hover_power + 40.0)

    def test_lipo_battery_drain_voltage_sag_and_low_battery_rth_failsafe(self) -> None:
        # 1. Voltage sag under high thrust vs steady hover at identical SoC
        backend = RigidBody6DoFUAVBackend(wind_std=0.0)
        backend.reset(Vec3(0.0, 0.0, 80.0), seed=11, initial_battery_soc=0.80)
        st_hover = backend.step(Vec3(0.0, 0.0, 0.0), 0.0, 0.1)

        backend.reset(Vec3(0.0, 0.0, 80.0), seed=11, initial_battery_soc=0.80)
        for _ in range(5):
            st_climb = backend.step(Vec3(0.0, 0.0, 4.0), 0.0, 0.1)
        self.assertLess(st_climb.battery_voltage_v, st_hover.battery_voltage_v)
        self.assertLess(st_climb.battery_soc, 0.80)

        # 2. Low-battery RTH failsafe in full closed-loop mission
        cfg = apply_world_profile(
            ScenarioConfig(
                seed=42,
                initial_battery_soc=0.203,
                low_battery_rth_soc=0.20,
                battery_failsafe_enabled=True,
                attack=AttackConfig(attack_type="none"),
            ),
            "ny_i95",
        )
        eng = SimulationEngine(cfg)
        for _ in range(120):  # 12 s (drains ~0.9% SoC, crossing 20.0%)
            eng.step()
            if eng.controller.flight_mode == "CONTINGENCY_RTH":
                break

        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_RTH")
        event_types = {e.event_type for e in eng.bus.events}
        self.assertIn("LOW_BATTERY_RTH", event_types)

        live = eng.get_live_state()["latest"]
        self.assertIn("battery_pct", live)
        self.assertIn("battery_voltage_v", live)
        self.assertIn("power_w", live)
        self.assertIn("crashed", live)
        self.assertLessEqual(live["battery_pct"], 20.1)
        self.assertFalse(live["crashed"])

    def test_high_speed_building_impact_triggers_crash_while_gentle_bump_survives(self) -> None:
        # Default heading is 35 deg (cos 35 = 0.819 toward +X), so a wall at x=25 is hit nearly head-on.
        wall = BuildingBox(name="CrashTestWall", x_min=25.0, x_max=45.0, y_min=-40.0, y_max=60.0, height=110.0)

        # Gentle bump (3.0 m/s -> ~2.5 m/s normal < 6.0 m/s crash threshold): slides on wall, stays airborne
        cfg_gentle = ScenarioConfig(
            dt=0.05,
            seed=42,
            crash_impact_speed_mps=6.0,
            attack=AttackConfig(attack_type="none"),
        )
        cfg_gentle.site.buildings = [wall]
        cfg_gentle.site.default_start = (18.0, 0.0, 75.0)
        eng_gentle = SimulationEngine(cfg_gentle, auto_decision=False)
        eng_gentle.reset(cfg_gentle, auto_decision=False, pilot_mode=True)
        eng_gentle.controller.set_pilot_input(fwd=3.0, right=0.0, up=0.0, yaw_rate_dps=0.0)
        for _ in range(100):  # 5 s
            eng_gentle.step()
        truth_gentle = eng_gentle.backend.get_ground_truth()
        self.assertEqual(eng_gentle.backend.contact_surface, "Wall")
        self.assertFalse(truth_gentle.crashed)
        self.assertGreater(sum(truth_gentle.motor_rpms) / 4.0, 3000.0)

        # High-speed collision (9.5 m/s from 35 m away -> ~7.8 m/s normal >= 6.0 m/s): crashes & cuts motors
        cfg_hard = ScenarioConfig(
            dt=0.05,
            seed=42,
            crash_impact_speed_mps=6.0,
            attack=AttackConfig(attack_type="none"),
        )
        cfg_hard.site.buildings = [wall]
        cfg_hard.site.default_start = (-10.0, -20.0, 75.0)
        eng_hard = SimulationEngine(cfg_hard, auto_decision=False)
        eng_hard.reset(cfg_hard, auto_decision=False, pilot_mode=True)
        eng_hard.controller.set_pilot_input(fwd=9.5, right=0.0, up=0.0, yaw_rate_dps=0.0)
        for _ in range(180):  # 9 s (accelerates to >7 m/s normal speed and impacts wall at x=25)
            eng_hard.step()
            if eng_hard.backend.get_ground_truth().crashed:
                break

        truth_impact = eng_hard.backend.get_ground_truth()
        self.assertTrue(truth_impact.crashed, "High-speed wall collision >= 6 m/s must trigger CRASH_IMPACT")
        self.assertTrue(eng_hard.safety.safety_breach)
        self.assertIn("CRASH_IMPACT", eng_hard.safety.safety_reasons)
        # Step 0.5 s post-crash -> ESC cuts power, motors spin down to near-zero, and airframe falls
        for _ in range(10):
            eng_hard.step()
        truth_after = eng_hard.backend.get_ground_truth()
        self.assertTrue(all(rpm < 50.0 for rpm in truth_after.motor_rpms))
        self.assertLess(truth_after.position.z, truth_impact.position.z - 0.5)
        self.assertTrue(eng_hard.get_live_state()["latest"]["crashed"])

    def test_defender_cuas_tracker_noise_los_nlos_and_remote_id_gating(self) -> None:
        # 1. Clear LOS over NY I-95 baseline: tracker is LOCKED with realistic non-zero radar noise
        cfg = apply_world_profile(
            ScenarioConfig(seed=42, attack=AttackConfig(attack_type="none")),
            "ny_i95",
        )
        eng = SimulationEngine(cfg)
        radar_errors = []
        locked_steps = 0
        for _ in range(60):
            eng.step()
            obs = eng._last_tracker
            if obs.radar_quality == "LOCKED":
                locked_steps += 1
                err = vec_dist(obs.radar_position, eng.backend.get_ground_truth().position)
                radar_errors.append(err)
        self.assertGreater(locked_steps, 40)
        mean_err = sum(radar_errors) / max(1, len(radar_errors))
        self.assertGreater(mean_err, 0.05, "Site radar must have realistic measurement noise, not exact 0.0 m truth")
        self.assertLess(mean_err, 1.8)
        self.assertFalse(eng.monitoring.anomaly_detected, "Realistic radar noise must not false-alarm baseline")
        live_tracker = eng.get_live_state()["latest"]["tracker"]
        self.assertIn(live_tracker["radar_quality"], ("LOCKED", "DEGRADED", "COASTING"))
        self.assertTrue(live_tracker["remote_id_available"])

        # 2. Heavy urban NLOS (2+ tall towers blocking Defender mast -> UAV):
        # Radar coasts, Remote-ID drops out, and MonitoringModule does NOT raise a false NAV_INCONSISTENCY!
        cfg_nlos = ScenarioConfig(
            seed=42,
            defender_realistic_sensing=True,
            rf_physics_enabled=True,
            attack=AttackConfig(attack_type="none"),
        )
        cfg_nlos.site.buildings = [
            BuildingBox(name="ShieldTower1", x_min=-120.0, x_max=-90.0, y_min=-100.0, y_max=100.0, height=160.0),
            BuildingBox(name="ShieldTower2", x_min=-70.0, x_max=-40.0, y_min=-100.0, y_max=100.0, height=160.0),
            BuildingBox(name="ShieldTower3", x_min=-220.0, x_max=-190.0, y_min=-160.0, y_max=100.0, height=160.0),
        ]
        cfg_nlos.site.default_start = (-260.0, -10.0, 55.0)
        cfg_nlos.site.target_waypoint = (20.0, -10.0, 55.0)
        eng_nlos = SimulationEngine(cfg_nlos, auto_decision=False)
        eng_nlos.reset(cfg_nlos, auto_decision=False, pilot_mode=True)
        eng_nlos.controller.hold()
        for _ in range(25):
            eng_nlos.step()
        obs_nlos = eng_nlos._last_tracker
        self.assertEqual(obs_nlos.radar_quality, "COASTING")
        self.assertTrue(obs_nlos.radar_los_blocked)
        self.assertFalse(obs_nlos.remote_id_available)
        self.assertGreater(obs_nlos.remote_id_age_s, 1.5)
        nav_alerts = [a for a in eng_nlos.bus.alerts if a.code == "NAV_INCONSISTENCY"]
        self.assertEqual(len(nav_alerts), 0, "Radar coasting / Remote-ID loss must not fabricate NAV_INCONSISTENCY")

    def test_decision_confirmation_delay_is_nonzero_and_configurable(self) -> None:
        cfg_default = ScenarioConfig(
            seed=42,
            attack=AttackConfig(attack_type="gnss_spoofing"),
        )
        eng_default = SimulationEngine(cfg_default)
        res_default = eng_default.run_to_completion()
        assert res_default.detection_decision_delay_s is not None
        self.assertAlmostEqual(res_default.detection_decision_delay_s, 0.3, places=2)
        assert res_default.timeline.effect_observed_s is not None
        assert res_default.timeline.decision_s is not None
        self.assertAlmostEqual(
            res_default.timeline.decision_s - res_default.timeline.effect_observed_s,
            0.3,
            places=2,
        )

        cfg_slow = ScenarioConfig(
            seed=42,
            decision_confirm_delay_s=0.8,
            attack=AttackConfig(attack_type="gnss_spoofing"),
        )
        eng_slow = SimulationEngine(cfg_slow)
        res_slow = eng_slow.run_to_completion()
        assert res_slow.detection_decision_delay_s is not None
        self.assertAlmostEqual(res_slow.detection_decision_delay_s, 0.8, places=2)


if __name__ == "__main__":
    unittest.main()
