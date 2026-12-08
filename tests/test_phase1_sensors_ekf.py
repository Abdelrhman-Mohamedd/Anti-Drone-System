"""Comprehensive Phase 1 verification tests for realistic onboard sensors, EKF, and CPS isolation."""

from __future__ import annotations

import ast
import math
import unittest
from pathlib import Path

from anti_drone.config import AttackConfig, ScenarioConfig
from anti_drone.geography import nearby_collision_buildings
from anti_drone.models import Vec3, vec_dist
from anti_drone.simulation import SimulationEngine


class TestPhase1SensorsAndEKF(unittest.TestCase):
    def test_strict_cps_isolation_controller_and_estimator_never_reference_attacks(self) -> None:
        repo_root = Path(__file__).resolve().parent.parent
        for rel in ("anti_drone/controller.py", "anti_drone/estimator.py"):
            tree = ast.parse((repo_root / rel).read_text(encoding="utf-8"))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module and "attacks" in node.module:
                    self.fail(f"{rel} must not import attacks module")
                if isinstance(node, ast.Name) and node.id in (
                    "attack_sim",
                    "CyberattackEffectSimulator",
                    "is_gnss_spoofing",
                ):
                    self.fail(f"{rel} must not reference {node.id}")

    def test_gnss_receiver_updates_at_5hz_while_imu_baro_mag_run_every_tick(self) -> None:
        cfg = ScenarioConfig(dt=0.05, seed=42, gnss_rate_hz=5.0)
        eng = SimulationEngine(cfg, auto_decision=False)
        gnss_ticks = 0
        total_ticks = 40  # 2.0 s -> ~10 GNSS epochs at 5 Hz (plus t=0.05 initial epoch)
        for _ in range(total_ticks):
            truth = eng.backend.get_ground_truth()
            bundle = eng.sensors.sample(truth, Vec3(), eng.attack_sim, cfg.dt)
            self.assertIsNotNone(bundle.imu)
            self.assertIsNotNone(bundle.baro)
            self.assertIsNotNone(bundle.mag)
            if bundle.gnss is not None:
                gnss_ticks += 1
            eng.backend.step(Vec3(0.0, 0.0, 0.0), 35.0, cfg.dt)
        self.assertGreaterEqual(gnss_ticks, 9)
        self.assertLessEqual(gnss_ticks, 12)

    def test_baseline_and_benign_noisy_ekf_tracking_accuracy_without_false_glitches(self) -> None:
        for atk, max_pos_rmse in (("none", 0.30), ("benign_noisy", 0.45)):
            with self.subTest(attack_type=atk):
                cfg = ScenarioConfig(seed=42, authorized_uav=(atk == "benign_noisy"), attack=AttackConfig(attack_type=atk))
                eng = SimulationEngine(cfg)
                p_errs, v_errs = [], []
                while not eng.finished:
                    eng.step()
                    tr = eng.backend.get_ground_truth()
                    est = eng._last_est
                    p_errs.append(vec_dist(tr.position, est.position))
                    v_errs.append(vec_dist(tr.velocity, est.velocity))
                pos_rmse = math.sqrt(sum(e * e for e in p_errs) / len(p_errs))
                vel_rmse = math.sqrt(sum(e * e for e in v_errs) / len(v_errs))
                diag = eng._last_est.diagnostics
                self.assertEqual(eng.outcome, "completed")
                self.assertFalse(eng.safety.safety_breach)
                self.assertFalse(eng.monitoring.anomaly_detected)
                self.assertLess(pos_rmse, max_pos_rmse)
                self.assertLess(vel_rmse, 0.25)
                self.assertEqual(diag.gnss_rejected_count, 0)
                self.assertEqual(diag.gnss_reset_count, 0)

    def test_moving_pilot_deflected_organically_by_stealthy_gnss_ramp_without_controller_cheat(self) -> None:
        c0 = ScenarioConfig(dt=0.05, seed=42, attack=AttackConfig(attack_type="none"))
        e0 = SimulationEngine(c0, auto_decision=False)
        e0.reset(c0, auto_decision=False, pilot_mode=True)
        e0.controller.set_pilot_input(fwd=8.0, right=0.0, up=0.0)
        for _ in range(360):  # 18 s
            e0.step()

        c1 = ScenarioConfig(
            dt=0.05,
            seed=42,
            ekf_allow_gnss_reset=False,  # Even with hardened EKF, stealthy ramp slips inside gate!
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                duration_s=40.0,
                spoof_bias_xyz=(45.0, -35.0, 0.0),
                spoof_mode="ramp",
                spoof_ramp_s=15.0,
            ),
        )
        e1 = SimulationEngine(c1, auto_decision=False)
        e1.reset(c1, auto_decision=False, pilot_mode=True)
        e1.controller.set_pilot_input(fwd=8.0, right=0.0, up=0.0)
        for i in range(360):
            if i == 40:
                e1.attack_sim.launch(e1.backend.get_ground_truth().time_s)
            e1.step()

        deflection = vec_dist(e0.backend.get_ground_truth().position, e1.backend.get_ground_truth().position)
        diag = e1._last_est.diagnostics
        self.assertGreater(deflection, 45.0)
        self.assertGreater(e1.monitoring.max_ek_m, 50.0)
        self.assertEqual(diag.gnss_rejected_count, 0)
        self.assertEqual(diag.gnss_reset_count, 0)

    def test_step_spoofing_defeated_by_hardened_ekf_but_captured_after_px4_timeout_reset(self) -> None:
        # Hardened EKF (no timeout reset): rejects 57 m step jump 100%, true hover drift < 1 m
        c_hard = ScenarioConfig(
            dt=0.05,
            seed=42,
            ekf_allow_gnss_reset=False,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                duration_s=20.0,
                spoof_bias_xyz=(45.0, -35.0, 0.0),
                spoof_mode="step",
            ),
        )
        c_hard.site.default_start = (-30.0, -5.0, 22.0)
        e_hard = SimulationEngine(c_hard, auto_decision=False)
        e_hard.reset(c_hard, auto_decision=False, pilot_mode=True)
        for _ in range(20):
            e_hard.step()
        e_hard.attack_sim.launch(e_hard.backend.get_ground_truth().time_s)
        for _ in range(200):  # 10 s
            e_hard.step()
        drift_hard = vec_dist(e_hard.backend.get_ground_truth().position, Vec3(-30.0, -5.0, 22.0))
        self.assertLess(drift_hard, 1.5)
        self.assertGreater(e_hard._last_est.diagnostics.gnss_rejected_count, 40)
        self.assertEqual(e_hard._last_est.diagnostics.gnss_reset_count, 0)
        self.assertTrue(e_hard._last_est.diagnostics.gnss_glitch_active)
        self.assertIn("EKF_GNSS_GLITCH", [ev.event_type for ev in e_hard.bus.events])

        # Standard PX4-style timeout reset: rejects for 2 s, then resets and drifts ~57 m
        c_rst = ScenarioConfig(
            dt=0.05,
            seed=42,
            ekf_allow_gnss_reset=True,
            ekf_gnss_reset_timeout_s=2.0,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                duration_s=20.0,
                spoof_bias_xyz=(45.0, -35.0, 0.0),
                spoof_mode="step",
            ),
        )
        c_rst.site.default_start = (-30.0, -5.0, 22.0)
        e_rst = SimulationEngine(c_rst, auto_decision=False)
        e_rst.reset(c_rst, auto_decision=False, pilot_mode=True)
        for _ in range(20):
            e_rst.step()
        e_rst.attack_sim.launch(e_rst.backend.get_ground_truth().time_s)
        for _ in range(240):  # 12 s
            e_rst.step()
        drift_rst = vec_dist(e_rst.backend.get_ground_truth().position, Vec3(-30.0, -5.0, 22.0))
        self.assertGreater(drift_rst, 45.0)
        self.assertGreaterEqual(e_rst._last_est.diagnostics.gnss_reset_count, 1)
        self.assertIn("EKF_GNSS_POS_RESET", [ev.event_type for ev in e_rst.bus.events])

    def test_barometer_resists_gnss_altitude_spoofing_and_exposes_baro_gnss_conflict(self) -> None:
        cfg = ScenarioConfig(
            dt=0.05,
            seed=42,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                duration_s=20.0,
                spoof_bias_xyz=(0.0, 0.0, 22.0),
                spoof_mode="step",
            ),
        )
        cfg.site.default_start = (-30.0, -5.0, 40.0)
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)
        for _ in range(20):
            eng.step()
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        min_z = 999.0
        for _ in range(200):
            eng.step()
            min_z = min(min_z, eng.backend.get_ground_truth().position.z)
        diag = eng._last_est.diagnostics
        self.assertGreater(min_z, 38.5)
        self.assertGreater(diag.baro_gnss_diff_m, 18.0)
        self.assertGreater(diag.gnss_vert_rejected_count, 40)

    def test_urban_canyon_and_overpass_degrade_gnss_sky_geometry(self) -> None:
        cfg = ScenarioConfig(dt=0.05, seed=42)
        eng = SimulationEngine(cfg, auto_decision=False)
        all_b = nearby_collision_buildings(1250)
        span = next(b for b in all_b if float(b.get("base_z", 0.0)) > 20.0)
        xs = [p[0] for p in span["polygon"]]
        ys = [p[1] for p in span["polygon"]]
        under_span = Vec3(sum(xs) / len(xs), sum(ys) / len(ys), float(span["base_z"]) - 6.0)

        occ_open = eng.sensors.sky_occlusion_at(Vec3(-245.0, -625.0, 92.0))
        occ_under = eng.sensors.sky_occlusion_at(under_span)
        self.assertEqual(occ_open, 0.0)
        self.assertGreaterEqual(occ_under, 0.80)

        _, _, _, hdop_open, _, sats_open, _, _ = eng.attack_sim.sample_gnss_rf(
            Vec3(-245.0, -625.0, 92.0), Vec3(), 1.0, eng.sensors._rng, sky_occlusion=occ_open
        )
        _, _, _, hdop_under, _, sats_under, _, _ = eng.attack_sim.sample_gnss_rf(
            under_span, Vec3(), 1.0, eng.sensors._rng, sky_occlusion=occ_under
        )
        self.assertGreater(hdop_under, hdop_open * 3.0)
        self.assertLess(sats_under, sats_open)

    def test_natural_post_spoofing_recovery_without_manual_stop(self) -> None:
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            ekf_allow_gnss_reset=True,
            ekf_gnss_reset_timeout_s=2.0,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                start_time_s=4.0,
                duration_s=12.0,
                spoof_bias_xyz=(30.0, -20.0, 0.0),
                spoof_mode="ramp",
                spoof_ramp_s=8.0,
            ),
        )
        eng = SimulationEngine(cfg, auto_decision=True)
        peak_ek = 0.0
        final_ek = 999.0
        for _ in range(220):
            snap = eng.step()
            if 10.0 <= snap.time_s <= 16.0:
                peak_ek = max(peak_ek, snap.e_k)
            if snap.time_s >= 20.0:
                final_ek = snap.e_k
            if eng.finished:
                break
        self.assertGreater(peak_ek, 25.0)
        self.assertLess(final_ek, 2.0)
        assert eng._last_est is not None
        self.assertGreaterEqual(eng._last_est.diagnostics.gnss_reset_count, 1)

    def test_long_hover_attitude_stability_without_gyro_bias_deadlock(self) -> None:
        # Regression: uncompensated MEMS gyro bias previously pushed estimated roll/pitch
        # past the circular horiz_accel_est gate, locking out gravity correction permanently
        # and driving runaway hover spirals + repeated EKF_GNSS_POS_RESET events.
        cfg = ScenarioConfig(seed=42)
        cfg.attack.attack_type = "none"
        cfg.site.default_start = (-350.0, -680.0, 92.0)
        cfg.site.default_waypoints = [(-350.0, -680.0, 92.0)]
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.controller.set_mode("SCRIPTED")
        max_att_err_deg = 0.0
        max_dist_m = 0.0
        for _ in range(3000):  # 300.0 s continuous hover
            eng.step()
            truth = eng.backend.get_ground_truth()
            est = eng._last_est
            assert est is not None
            if truth.time_s >= 10.0:
                max_att_err_deg = max(
                    max_att_err_deg,
                    abs(est.attitude.roll_deg - truth.attitude.roll_deg),
                    abs(est.attitude.pitch_deg - truth.attitude.pitch_deg),
                )
                max_dist_m = max(
                    max_dist_m,
                    math.hypot(truth.position.x + 350.0, truth.position.y + 680.0),
                )
        assert eng._last_est is not None
        self.assertLess(max_att_err_deg, 4.0)
        self.assertLess(max_dist_m, 3.5)
        self.assertEqual(eng._last_est.diagnostics.gnss_reset_count, 0)
        self.assertEqual(eng._last_est.diagnostics.gnss_rejected_count, 0)


if __name__ == "__main__":
    unittest.main()
