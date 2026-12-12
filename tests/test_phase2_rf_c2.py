"""Comprehensive Phase 2 verification tests for RF link budget, autonomy, honest replay/meaconing, and RF capture."""

from __future__ import annotations

import unittest

from anti_drone.config import AttackConfig, BuildingBox, ScenarioConfig
from anti_drone.models import Vec3
from anti_drone.rf_channel import RFChannelModel, fspl_db
from anti_drone.simulation import SimulationEngine


class TestPhase2RfAndC2Realism(unittest.TestCase):
    def test_rf_path_loss_building_nlos_shadowing_and_js_ratio(self) -> None:
        cfg = ScenarioConfig(seed=42)
        cfg.site.buildings = [BuildingBox("RF Shield Wall", -100.0, -80.0, -50.0, 50.0, 120.0)]
        rf = RFChannelModel(cfg)
        rf.gcs_pos = Vec3(0.0, 0.0, 10.0)
        rf.defender_pos = Vec3(-200.0, 0.0, 20.0)

        # Free-space path loss increases by ~20 dB per 10x distance
        self.assertAlmostEqual(fspl_db(1000.0) - fspl_db(100.0), 20.0, places=2)

        # Close to defender in clear LOS -> high positive J/S and high jam efficiency
        near_def = rf.evaluate(1.0, Vec3(-170.0, 0.0, 30.0), defender_rf_active=True, jammer_boost_db=6.0)
        self.assertFalse(near_def.def_los_blocked)
        self.assertTrue(near_def.c2_los_blocked)
        self.assertGreater(near_def.js_ratio_db, 15.0)
        self.assertGreater(near_def.jam_efficiency, 0.95)

        # Close to hostile GCS and shielded behind the 120 m concrete wall from defender -> negative J/S!
        near_gcs_nlos = rf.evaluate(1.0, Vec3(10.0, 0.0, 30.0), defender_rf_active=True, jammer_boost_db=0.0)
        self.assertTrue(near_gcs_nlos.def_los_blocked)
        self.assertGreaterEqual(near_gcs_nlos.def_nlos_loss_db, 12.0)
        self.assertFalse(near_gcs_nlos.c2_los_blocked)
        self.assertLess(near_gcs_nlos.js_ratio_db, -10.0)
        self.assertLess(near_gcs_nlos.jam_efficiency, 0.10)

    def test_long_range_nlos_jamming_fails_against_close_gcs(self) -> None:
        # Place UAV right next to hostile GCS 900 m away from refinery defender
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            gcs_tx_dbm=23.0,
            defender_tx_dbm=30.0,
            attack=AttackConfig(attack_type="comms_dos", start_time_s=1.0, duration_s=20.0, dos_blackout=True),
        )
        cfg.site.default_start = (600.0, 600.0, 40.0)
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)
        eng.controller.set_pilot_input(fwd=1.0, right=0.0, up=0.0)
        for _ in range(10):
            eng.step()
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(80):  # 8 s
            eng.step()
        # Because defender is >1400 m away vs GCS ~50 m away, J/S is strongly negative -> pilot keeps link!
        self.assertLess(eng._last_rf.js_ratio_db, -10.0)
        self.assertEqual(eng.controller.flight_mode, "PILOT")

    def test_autonomous_drone_continues_mission_on_blackout_when_gcs_failsafe_disabled(self) -> None:
        # 1. Standard commercial drone (gcs_failsafe_enabled=True): blackout forces CONTINGENCY_RTH
        cfg_fs = ScenarioConfig(
            seed=42,
            gcs_failsafe_enabled=True,
            attack=AttackConfig(attack_type="comms_dos", start_time_s=6.0, duration_s=35.0, dos_blackout=True),
        )
        res_fs = SimulationEngine(cfg_fs).run_to_completion()
        self.assertEqual(res_fs.outcome, "interrupted")
        self.assertTrue(res_fs.success)

        # 2. Fire-and-forget autonomous drone (gcs_failsafe_enabled=False): ignores C2 blackout & completes!
        cfg_auto = ScenarioConfig(
            seed=42,
            gcs_failsafe_enabled=False,
            attack=AttackConfig(attack_type="comms_dos", start_time_s=6.0, duration_s=35.0, dos_blackout=True),
        )
        eng_auto = SimulationEngine(cfg_auto)
        res_auto = eng_auto.run_to_completion()
        self.assertEqual(res_auto.outcome, "completed")
        self.assertFalse(res_auto.success)
        self.assertIn("GCS_LINK_LOST_AUTONOMOUS_CONTINUE", [e.event_type for e in eng_auto.bus.events])

    def test_honest_c2_replay_has_no_rewind_cheat_and_replay_protection_blocks_stale_frames(self) -> None:
        # 1. Honest window: climb 3 s, hover 5 s (> 4 s window), then replay -> replays hover (no climb cheat!)
        cfg_honest = ScenarioConfig(
            dt=0.1,
            seed=42,
            attack=AttackConfig(
                attack_type="replay",
                replay_mode="c2",
                replay_window_s=4.0,
                duration_s=15.0,
                target_replay_protection=False,
            ),
        )
        e_h = SimulationEngine(cfg_honest, auto_decision=False)
        e_h.reset(cfg_honest, auto_decision=False, pilot_mode=True)
        e_h.controller.set_pilot_input(fwd=0.0, right=0.0, up=3.0)
        for _ in range(30):
            e_h.step()
        e_h.controller.set_pilot_input(fwd=0.0, right=0.0, up=0.0)
        for _ in range(50):  # 5 s idle hover exceeds 4 s replay window
            e_h.step()
        z_before = e_h.backend.get_ground_truth().position.z
        e_h.attack_sim.launch(e_h.backend.get_ground_truth().time_s)
        for _ in range(25):
            e_h.step()
        z_after = e_h.backend.get_ground_truth().position.z
        self.assertLess(abs(z_after - z_before), 1.5, "Honest replay must not rewind outside replay_window_s")

        # 2. Replay protection ON vs OFF during active climb -> descend transition
        for protected in (False, True):
            with self.subTest(target_replay_protection=protected):
                cfg = ScenarioConfig(
                    dt=0.1,
                    seed=42,
                    attack=AttackConfig(
                        attack_type="replay",
                        replay_mode="c2",
                        replay_window_s=4.0,
                        duration_s=15.0,
                        target_replay_protection=protected,
                    ),
                )
                eng = SimulationEngine(cfg, auto_decision=False)
                eng.reset(cfg, auto_decision=False, pilot_mode=True)
                eng.controller.set_pilot_input(fwd=0.0, right=0.0, up=3.5)
                for _ in range(30):
                    eng.step()
                z0 = eng.backend.get_ground_truth().position.z
                eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
                eng.controller.set_pilot_input(fwd=0.0, right=0.0, up=-3.5)
                for _ in range(25):
                    eng.step()
                z1 = eng.backend.get_ground_truth().position.z
                ev_types = [e.event_type for e in eng.bus.events]
                if protected:
                    self.assertLess(z1, z0 - 2.0, "Replay protection must drop stale climb and obey live descend")
                    self.assertIn("REPLAY_CMD_REJECTED", ev_types)
                    self.assertGreater(eng.controller.replay_rejected_count, 10)
                else:
                    self.assertGreater(z1, z0 + 2.0, "Unprotected receiver executes replayed climb frames")
                    self.assertIn("REPLAY_CMD_ACCEPTED", ev_types)

    def test_gnss_meaconing_disrupts_fully_autonomous_encrypted_uav_via_phase1_ekf(self) -> None:
        # Target is hardened against ALL C2 attacks: autonomous, auth ON, replay protection ON!
        # Launch meaconing during open approach (t=10s, unguarded) so the looping delayed GNSS
        # capture diverts the drone past the target corridor without touching C2.
        cfg = ScenarioConfig(
            seed=42,
            gcs_failsafe_enabled=False,
            ekf_allow_gnss_reset=True,
            ekf_gnss_reset_timeout_s=2.0,
            attack=AttackConfig(
                attack_type="replay",
                replay_mode="gnss_meaconing",
                start_time_s=10.0,
                duration_s=95.0,
                replay_window_s=9.0,
                target_requires_auth=True,
                target_replay_protection=True,
                auto_safety_abort=False,
            ),
        )
        eng = SimulationEngine(cfg, auto_decision=True)
        res = eng.run_to_completion()
        self.assertNotEqual(res.outcome, "completed")
        self.assertGreater(res.max_ek_m, 40.0)
        self.assertGreater(res.max_path_deviation_m, 20.0)
        alert_codes = {a.code for a in eng.bus.alerts}
        self.assertIn("NAV_INCONSISTENCY", alert_codes)
        self.assertIn("STALE_MESSAGE", alert_codes)
        # C2 link stayed clean (0% packet loss); attack operated strictly through GNSS RF!
        latest = eng.bus.latest()
        assert latest is not None
        self.assertEqual(latest.packet_loss_rate, 0.0)

    def test_unauth_cmd_rf_capture_limit_and_sticky_mode_latch(self) -> None:
        # 1. Far from defender & close to GCS -> forged command fails RF capture!
        cfg_far = ScenarioConfig(
            dt=0.1,
            seed=42,
            gcs_tx_dbm=23.0,
            defender_tx_dbm=26.0,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=1.0,
                duration_s=15.0,
                unauth_command="RTH",
                target_requires_auth=False,
                auto_safety_abort=False,
            ),
        )
        cfg_far.site.default_start = (600.0, 600.0, 40.0)
        e_far = SimulationEngine(cfg_far, auto_decision=False)
        e_far.reset(cfg_far, auto_decision=False, pilot_mode=True)
        e_far.controller.set_pilot_input(fwd=4.0, right=0.0, up=0.0)
        for _ in range(10):
            e_far.step()
        e_far.attack_sim.launch(e_far.backend.get_ground_truth().time_s)
        for _ in range(25):
            e_far.step()
        self.assertFalse(e_far.attack_sim.last_rf_capture_won)
        self.assertEqual(e_far.controller.flight_mode, "PILOT")

        # 2. Sticky mode latch (unauth_sticky_mode=True, gcs_supervisory_override=False):
        #    a brief 3 s RTH burst permanently latches CONTINGENCY_RTH after rogue emitter stops!
        cfg_sticky = ScenarioConfig(
            seed=42,
            gcs_supervisory_override=False,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=8.0,
                duration_s=3.0,
                unauth_command="RTH",
                target_requires_auth=False,
                unauth_sticky_mode=True,
            ),
        )
        e_sticky = SimulationEngine(cfg_sticky, auto_decision=True)
        res_sticky = e_sticky.run_to_completion()
        self.assertEqual(res_sticky.outcome, "interrupted")
        self.assertTrue(res_sticky.success)
        self.assertEqual(e_sticky.controller.flight_mode, "CONTINGENCY_RTH")

        # 3. With supervisory GCS override enabled, same 3 s burst clears once rogue emitter stops!
        cfg_sup = ScenarioConfig(
            seed=42,
            gcs_supervisory_override=True,
            attack=AttackConfig(
                attack_type="unauthorized_cmd",
                start_time_s=8.0,
                duration_s=3.0,
                unauth_command="RTH",
                target_requires_auth=False,
                unauth_sticky_mode=True,
            ),
        )
        e_sup = SimulationEngine(cfg_sup, auto_decision=True)
        res_sup = e_sup.run_to_completion()
        self.assertEqual(res_sup.outcome, "completed")


if __name__ == "__main__":
    unittest.main()
