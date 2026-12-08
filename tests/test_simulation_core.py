"""Unit tests for closed-loop CPS modules, determinism, safety boundaries, and outcomes."""

import unittest

from anti_drone.config import AttackConfig, BuildingBox, ScenarioConfig, apply_world_profile
from anti_drone.models import Vec3
from anti_drone.physics import RigidBody6DoFUAVBackend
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
        cfg.site.default_start = (-125., -90., 22.)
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
        assert isinstance(eng2.backend, RigidBody6DoFUAVBackend)
        eng2.backend.teleport(Vec3(25.0, 25.0, 10.0))  # Inside the explicit test obstacle
        eng2.step()
        self.assertTrue(eng2.safety.safety_breach)

    def test_descent_stops_above_refinery_access_road(self):
        from anti_drone.geography import terrain_height
        cfg = ScenarioConfig()
        x, y = -303., -629.
        floor = terrain_height(x, y)
        self.assertGreater(floor, 40)
        cfg.site.default_start = (x, y, floor + 3)
        eng = SimulationEngine(cfg)
        body = eng.backend
        assert isinstance(body, RigidBody6DoFUAVBackend)
        sample = body.get_ground_truth()
        for _ in range(100):
            sample = body.step(Vec3(0, 0, -2), 35, 0.04)
            self.assertGreaterEqual(sample.position.z + 1e-6,
                                    terrain_height(sample.position.x, sample.position.y) + body.body_radius_m)
        self.assertAlmostEqual(sample.position.z, floor + body.body_radius_m, places=2)

    def test_guided_and_pilot_photo_events(self):
        cfg = ScenarioConfig()
        guided = SimulationEngine(cfg)
        guided.run_to_completion()
        events = [e.event_type for e in guided.bus.events]
        self.assertLess(events.index("PROTECTED_ZONE_INTRUSION"), events.index("MISSION_ACTION_COMPLETE"))
        self.assertNotIn("LANDING", {s.flight_mode for s in guided.bus.telemetry_history})
        latest_guided = guided.bus.latest()
        assert latest_guided is not None
        self.assertGreater(latest_guided.p_reference.z, 15)
        pilot = SimulationEngine(cfg)
        cfg.site.default_start = cfg.site.target_waypoint
        pilot.reset(cfg, pilot_mode=True)
        for _ in range(65):
            pilot.step()
        self.assertEqual(sum(e.event_type == "MISSION_ACTION_COMPLETE" for e in pilot.bus.events), 1)
        self.assertEqual(pilot.controller.flight_mode, "PILOT")

    def test_photo_completion_uses_physical_position_after_navigation_recovers(self) -> None:
        cfg = apply_world_profile(
            ScenarioConfig(
                seed=42,
                attack=AttackConfig(
                    attack_type="gnss_spoofing",
                    start_time_s=15.0,
                    duration_s=90.0,
                    spoof_bias_xyz=(5.5, -3.5, 0.0),
                    spoof_mode="ramp",
                    spoof_ramp_s=4.0,
                ),
            ),
            "ny_i95",
        )
        eng = SimulationEngine(cfg)
        summary = eng.run_to_completion()
        self.assertEqual(summary.outcome, "completed")
        self.assertFalse(summary.success)
        samples = list(eng.bus.telemetry_history)[-50:]
        for sample in samples:
            p = sample.p_reference
            self.assertLessEqual(sum((v - t)**2 for v, t in zip((p.x, p.y, p.z), cfg.site.target_waypoint)), cfg.site.target_radius**2)
        self.assertFalse(summary.safety_breach)
        self.assertGreater(summary.max_ek_m, 5.5)

    def test_comms_dos_blackout_interrupts_photo_into_hover_and_rth(self) -> None:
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
        x, y, z = cfg.site.target_waypoint
        assert isinstance(eng.backend, RigidBody6DoFUAVBackend)
        eng.backend.teleport(Vec3(x + 0.4, y - 0.3, z))
        eng.controller.p_reported = Vec3(x + 0.4, y - 0.3, z - 4)
        eng.controller.hold()
        for _ in range(15):
            eng.step()
        self.assertGreater(eng.controller.hover_timer_s, 0)
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(30):  # 3.0 s -> CONTINGENCY_HOVER
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_HOVER")
        self.assertIsNone(eng.controller.completion_time_s)
        for _ in range(35):  # > 5.0 s -> CONTINGENCY_RTH
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_RTH")

    def test_replay_interrupts_active_exposure(self) -> None:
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
        for _ in range(420):
            snap = eng.step()
            if eng.controller.hover_timer_s >= 1.0:
                break
        self.assertGreater(eng.controller.hover_timer_s, 0)
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(40):
            eng.step()
        self.assertIsNone(eng.controller.completion_time_s)
        self.assertEqual(eng.controller.flight_mode, "SCRIPTED")
        alert_codes = {a.code for a in eng.bus.alerts}
        self.assertIn("STALE_MESSAGE", alert_codes)
        self.assertNotIn("LINK_DEGRADATION", alert_codes)

    def test_unauthorized_divert_interrupts_exposure_and_auth_blocks(self) -> None:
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
        x, y, z = cfg_div.site.target_waypoint
        assert isinstance(eng.backend, RigidBody6DoFUAVBackend)
        eng.backend.teleport(Vec3(x + 0.4, y - 0.4, z))
        eng.controller.p_reported = Vec3(x + 0.4, y - 0.4, z - 4)
        eng.controller.hold()
        for _ in range(15):
            eng.step()
        self.assertGreater(eng.controller.hover_timer_s, 0)
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(40):
            eng.step()
        self.assertIsNone(eng.controller.completion_time_s)
        self.assertEqual(eng.controller.flight_mode, "UNAUTH_DIVERT")
        latest_div = eng.bus.latest()
        assert latest_div is not None
        self.assertEqual(latest_div.packet_loss_rate, 0.0)
        alert_codes = {a.code for a in eng.bus.alerts}
        self.assertIn("UNAUTH_COMMAND", alert_codes)
        self.assertNotIn("LINK_DEGRADATION", alert_codes)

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
        x, y, z = cfg_auth.site.target_waypoint
        assert isinstance(eng_auth.backend, RigidBody6DoFUAVBackend)
        eng_auth.backend.teleport(Vec3(x + 0.4, y - 0.4, z))
        eng_auth.controller.p_reported = Vec3(x + 0.4, y - 0.4, z - 4)
        eng_auth.controller.hold()
        eng_auth.attack_sim.launch(eng_auth.backend.get_ground_truth().time_s)
        for _ in range(220):
            eng_auth.step()
            if eng_auth.controller.completion_time_s is not None:
                break
        self.assertIsNotNone(eng_auth.controller.completion_time_s)
        ev_codes = [e.event_type for e in eng_auth.bus.events]
        self.assertIn("UNAUTH_CMD_REJECTED", ev_codes)
        self.assertEqual(ev_codes.count("UNAUTH_CMD_REJECTED"), 1)

    def test_unauthorized_command_auth_event_expiry_divert_and_proactive_abort(self) -> None:
        # 1. UC-01: Auth ON rejected command logs UNAUTH_ATTEMPT_OBSERVED (not EFFECT_VERIFIED)
        #    and holds steady SUSPICIOUS status across inter-frame ticks without flickering to NOMINAL.
        cfg_rej = ScenarioConfig(
            seed=1000,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=6.0,
                duration_s=8.0,
                unauth_command="RTH",
                target_requires_auth=True,
            ),
        )
        eng_rej = SimulationEngine(cfg_rej, auto_decision=True)
        eng_rej.reset(pilot_mode=False)
        active_statuses = []
        for _ in range(160):
            st = eng_rej.step()
            if st.attack_active and st.time_s >= 6.2:
                active_statuses.append(st.security_status)
        ev_types = [e.event_type for e in eng_rej.bus.events]
        self.assertIn("UNAUTH_CMD_REJECTED", ev_types)
        self.assertIn("UNAUTH_ATTEMPT_OBSERVED", ev_types)
        self.assertNotIn("EFFECT_VERIFIED", ev_types)
        self.assertTrue(active_statuses)
        self.assertTrue(all(s == "SUSPICIOUS" for s in active_statuses), f"Unexpected flicker: {set(active_statuses)}")

        # 2. UC-02: Finite duration_s expiry clears HOVER/DIVERT override in scripted runs too.
        cfg_exp = ScenarioConfig(
            seed=1000,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=6.0,
                duration_s=8.0,
                unauth_command="HOVER",
                target_requires_auth=False,
            ),
        )
        eng_exp = SimulationEngine(cfg_exp, auto_decision=True)
        eng_exp.reset(pilot_mode=False)
        st_exp = eng_exp.step()
        for _ in range(179):
            st_exp = eng_exp.step()
        self.assertFalse(st_exp.attack_active)
        self.assertEqual(st_exp.flight_mode, "SCRIPTED")
        self.assertIsNone(eng_exp.controller._unauth_override_target)

        # 3. UC-03: Default scripted DIVERT uses the same safe refinery-corridor destination as live mode.
        cfg_div = ScenarioConfig(
            seed=1008,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=12.0,
                duration_s=100.0,
                unauth_command="DIVERT",
                target_requires_auth=False,
                auto_safety_abort=True,
            ),
        )
        res_div = SimulationEngine(cfg_div, auto_decision=True).run_to_completion()
        self.assertEqual(res_div.outcome, "diverted")
        self.assertFalse(res_div.safety_breach)
        self.assertTrue(res_div.success)

        # 4. UC-04: Explicit low-altitude divert with auto_safety_abort=True aborts proactively before breach,
        #    while auto_safety_abort=False breaches OBSTACLE_CLEARANCE(Industrial refinery).
        cfg_guarded = ScenarioConfig(
            seed=1008,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=14.09,
                duration_s=35.4,
                unauth_command="DIVERT",
                unauth_divert_target=(-110.0, 45.0, 26.0),
                target_requires_auth=False,
                auto_safety_abort=True,
            ),
        )
        eng_g = SimulationEngine(cfg_guarded, auto_decision=True)
        res_g = eng_g.run_to_completion()
        self.assertFalse(res_g.safety_breach)
        self.assertIn("SAFETY_AUTO_ABORT", [e.event_type for e in eng_g.bus.events])

        cfg_unguarded = ScenarioConfig(
            seed=1008,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=14.09,
                duration_s=35.4,
                unauth_command="DIVERT",
                unauth_divert_target=(-110.0, 45.0, 26.0),
                target_requires_auth=False,
                auto_safety_abort=False,
            ),
        )
        res_u = SimulationEngine(cfg_unguarded, auto_decision=True).run_to_completion()
        self.assertTrue(res_u.safety_breach)
        self.assertTrue(any("OBSTACLE_CLEARANCE" in r for r in res_u.safety_reasons))

    def test_benign_anomaly_reports_suspicious_and_waypoint_append_preserves_progress(self) -> None:
        from anti_drone.controller import UAVNavigationAndGuidance
        from anti_drone.event_bus import TelemetryEventBus
        from anti_drone.monitoring import MonitoringModule

        # 1. BUG-09: Anomaly without an active attack emits SUSPICIOUS (never EFFECT_VERIFIED).
        mon = MonitoringModule(ScenarioConfig(), TelemetryEventBus())
        last_res = None
        for i in range(12):
            t = i * 0.1
            last_res = mon.observe(
                time_s=t,
                p_reference=Vec3(0.0, 0.0, 60.0),
                p_reported=Vec3(12.0, 0.0, 60.0),
                rx_packet=None,
                packet_dropped=False,
                seq_anomaly=False,
                last_rx_time_s=t,
                safety_breach=False,
                dt=0.1,
                attack_active=False,
            )
        assert last_res is not None
        self.assertTrue(last_res["step_anomaly"])
        self.assertEqual(last_res["security_status"], "SUSPICIOUS")

        active_res = mon.observe(
            time_s=1.2,
            p_reference=Vec3(0.0, 0.0, 60.0),
            p_reported=Vec3(12.0, 0.0, 60.0),
            rx_packet=None,
            packet_dropped=False,
            seq_anomaly=False,
            last_rx_time_s=1.2,
            safety_breach=False,
            dt=0.1,
            attack_active=True,
        )
        self.assertEqual(active_res["security_status"], "EFFECT_VERIFIED")

        # 2. BUG-03 partial: Appending waypoints with preserve_progress=True keeps waypoint_index.
        cfg = ScenarioConfig()
        ctrl = UAVNavigationAndGuidance(cfg, TelemetryEventBus())
        base_wps = [(w.x, w.y, w.z) for w in ctrl.waypoints]
        ctrl.waypoint_index = min(2, len(base_wps) - 1)
        ctrl.hover_timer_s = 1.5
        ctrl.set_waypoints(base_wps + [(-260.0, -640.0, 95.0)], preserve_progress=True)
        self.assertEqual(ctrl.waypoint_index, min(2, len(base_wps) - 1))
        self.assertEqual(ctrl.hover_timer_s, 1.5)
        ctrl.set_waypoints([(-260.0, -640.0, 95.0)], preserve_progress=True)
        self.assertEqual(ctrl.waypoint_index, 0)
        self.assertEqual(ctrl.hover_timer_s, 0.0)


if __name__ == "__main__":
    unittest.main()
