"""Regression tests for manual-by-default startup, explicit start location, strict attack gating,
manual flight fidelity, and shared ENU/geographic coordinate consistency.
"""

from __future__ import annotations

import json
import math
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from anti_drone.config import AttackConfig, BuildingBox, ScenarioConfig, SiteGeometry
from anti_drone.geography import distance_to_footprint, load_world, to_geographic, to_local
from anti_drone.models import Vec3, vec_dist
from anti_drone.simulation import SimulationEngine
from anti_drone.web.server import SimulationControllerState, create_server


class TestManualStartupAndStartLocation(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.server, self.ctrl = create_server(
            host="127.0.0.1",
            port=0,
            results_dir=Path(self._tmp.name),
            start_live_pilot=True,
            lan_enabled=True,
        )
        self.port = self.server.server_address[1]
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.server.shutdown()
        self.server.server_close()
        self._tmp.cleanup()

    def _get(self, path: str, headers: dict | None = None) -> tuple[int, dict]:
        req = urllib.request.Request(f"http://127.0.0.1:{self.port}{path}", headers=headers or {})
        try:
            with self._opener.open(req, timeout=5) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as err:
            return err.code, json.loads(err.read().decode("utf-8"))

    def _post(self, path: str, payload: dict, headers: dict | None = None) -> tuple[int, dict]:
        req_headers = {"Content-Type": "application/json", **(headers or {})}
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers=req_headers,
            method="POST",
        )
        try:
            with self._opener.open(req, timeout=10) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as err:
            return err.code, json.loads(err.read().decode("utf-8"))

    def test_interactive_startup_is_paused_manual_and_ignores_sticks_until_started(self) -> None:
        status, st = self._get("/api/state")
        self.assertEqual(status, 200)
        self.assertTrue(st["pilot_session"])
        self.assertEqual(st["latest"]["flight_mode"], "PILOT")
        self.assertFalse(st["running"])
        self.assertFalse(st["session_started"])
        self.assertFalse(st["start_location_selected"])
        self.assertIsNone(st["start_location"])
        self.assertIsNone(st["armed_attack"])
        self.assertEqual(st["latest"]["time_s"], 0.0)

        # pilot_input before start_session must be ignored and never auto-start the session
        status, after_stick = self._post(
            "/api/control", {"action": "pilot_input", "fwd": 8.0, "right": 2.0, "up": 1.0, "yaw_rate": 20.0}
        )
        self.assertEqual(status, 200)
        self.assertFalse(after_stick["running"])
        self.assertFalse(after_stick["session_started"])
        self.assertEqual(after_stick["latest"]["time_s"], 0.0)

        # Starting manual flight or stepping without choosing a start location must fail cleanly
        status, err = self._post("/api/control", {"action": "start_session", "mode": "PILOT"})
        self.assertEqual(status, 400)
        self.assertIn("starting location", err["error"].lower())

        status, step_err = self._post("/api/control", {"action": "step"})
        self.assertEqual(status, 400)
        self.assertIn("starting location", step_err["error"].lower())

        # Choosing a start location puts simulator in ready standby (still paused until start_session)
        status, chosen = self._post(
            "/api/control", {"action": "set_start_location", "x": -30.0, "y": -5.0, "z": 22.0}
        )
        self.assertEqual(status, 200)
        self.assertTrue(chosen["start_location_selected"])
        self.assertFalse(chosen["session_started"])
        self.assertFalse(chosen["running"])
        self.assertAlmostEqual(chosen["start_location"]["x"], -30.0, places=3)
        self.assertAlmostEqual(chosen["start_location"]["y"], -5.0, places=3)
        self.assertAlmostEqual(chosen["start_location"]["z"], 22.0, places=3)
        self.assertTrue(chosen["start_location"]["within_safety_envelope"])

        # Explicit start_session launches manual flight at chosen coordinates
        status, started = self._post("/api/control", {"action": "start_session", "mode": "PILOT"})
        self.assertEqual(status, 200)
        self.assertTrue(started["session_started"])
        self.assertTrue(started["running"])
        self.assertTrue(started["pilot_session"])
        self.assertEqual(started["latest"]["flight_mode"], "PILOT")

        # clear_start returns cleanly to unselected paused standby
        status, cleared = self._post("/api/control", {"action": "clear_start"})
        self.assertEqual(status, 200)
        self.assertFalse(cleared["running"])
        self.assertFalse(cleared["session_started"])
        self.assertFalse(cleared["start_location_selected"])
        self.assertIsNone(cleared["start_location"])

        # SCRIPTED session without custom start restores documented benchmark start
        status, scripted = self._post("/api/control", {"action": "start_session", "mode": "SCRIPTED"})
        self.assertEqual(status, 200)
        self.assertTrue(scripted["session_started"])
        self.assertTrue(scripted["running"])
        self.assertFalse(scripted["pilot_session"])
        self.assertEqual(tuple(scripted["start_location"][k] for k in ("x", "y", "z")),
                         ScenarioConfig().site.default_start)

        # Switching from benign_noisy (authorized_uav=True) via clear_start / start_session resets authorized_uav
        # so Attack Lab arming is not locked out
        status, benign = self._post("/api/control", {"action": "set_scenario", "attack_type": "benign_noisy"})
        self.assertEqual(status, 200)
        self.assertTrue(benign["config"]["authorized_uav"])
        status, cleared2 = self._post("/api/control", {"action": "clear_start"})
        self.assertEqual(status, 200)
        self.assertFalse(cleared2["config"]["authorized_uav"])
        self.assertEqual(cleared2["config"]["attack"]["attack_type"], "none")
        # Also test direct start_session after benign_noisy without clear_start
        self._post("/api/control", {"action": "set_scenario", "attack_type": "benign_noisy"})
        status, started2 = self._post(
            "/api/control", {"action": "start_session", "mode": "PILOT", "start": [-30.0, -5.0, 22.0]}
        )
        self.assertEqual(status, 200)
        self.assertFalse(started2["config"]["authorized_uav"])
        self.assertEqual(started2["config"]["attack"]["attack_type"], "none")
        status, arm_after = self._post(
            "/api/attack", {"action": "authorize_arm", "attack_type": "gnss_spoofing"}
        )
        self.assertEqual(status, 200)
        self.assertTrue(arm_after["ok"])

    def test_start_location_accepts_enu_and_geo_and_rejects_buildings_and_oob(self) -> None:
        # 1. Geographic (lat, lon, z) roundtrip
        target_x, target_y, target_z = -30.0, -5.0, 24.0
        lon, lat = to_geographic(target_x, target_y)
        status, st = self._post(
            "/api/control", {"action": "set_start_location", "lat": lat, "lon": lon, "z": target_z}
        )
        self.assertEqual(status, 200)
        self.assertAlmostEqual(st["start_location"]["x"], target_x, places=3)
        self.assertAlmostEqual(st["start_location"]["y"], target_y, places=3)
        self.assertAlmostEqual(st["start_location"]["z"], target_z, places=3)
        self.assertAlmostEqual(st["start_location"]["lat"], lat, places=6)
        self.assertAlmostEqual(st["start_location"]["lon"], lon, places=6)
        self.assertAlmostEqual(st["latest"]["p_reference_geo"]["lat"], lat, places=6)
        self.assertAlmostEqual(st["latest"]["p_reference_geo"]["lon"], lon, places=6)
        self.assertAlmostEqual(st["latest"]["p_reported_geo"]["lat"], lat, places=6)
        self.assertAlmostEqual(st["latest"]["p_reported_geo"]["lon"], lon, places=6)

        # 2. Reject out-of-bounds world coordinates and invalid altitudes
        for bad in (
            {"action": "set_start_location", "x": 3000.0, "y": 0.0, "z": 20.0},
            {"action": "set_start_location", "x": 0.0, "y": 2300.0, "z": 20.0},
            {"action": "set_start_location", "x": -30.0, "y": -5.0, "z": 1.0},
            {"action": "set_start_location", "x": -30.0, "y": -5.0, "z": 230.0},
        ):
            code, _ = self._post("/api/control", bad)
            self.assertEqual(code, 400)

        # 3. Test an explicit configurable obstacle independently of scene geometry.
        self.ctrl.engine.cfg.site.buildings = [BuildingBox('Validation fixture', 15, 38, 12, 36, 24)]
        code, err = self._post("/api/control", {"action": "set_start_location", "x": 25.0, "y": 24.0, "z": 15.0})
        self.assertEqual(code, 400)
        self.assertIn("Validation fixture", err["error"])
        self.assertIn("26.5", err["error"])  # height + 2.5 m safe altitude

        # Above fixture roof + clearance is accepted.
        code, ok_above = self._post("/api/control", {"action": "set_start_location", "x": 25.0, "y": 24.0, "z": 27.0})
        self.assertEqual(code, 200)
        self.assertAlmostEqual(ok_above["start_location"]["z"], 27.0, places=3)
        self.ctrl.engine.cfg.site.buildings = []

        # 4. Reject start inside an actual bundled OSM collision building
        world = load_world()
        bounds = world["bounds"]
        osm_b = next(
            b
            for b in world["buildings"]
            if b.get("collision")
            and float(b["height"]) >= 8.0
            and bounds[0] + 30 <= b["polygon"][0][0] <= bounds[2] - 30
            and bounds[1] + 30 <= b["polygon"][0][1] <= bounds[3] - 30
        )
        vx, vy = osm_b["polygon"][0]
        expected_label = osm_b.get("name") or f"OSM-{osm_b['id']}"
        code, err = self._post(
            "/api/control", {"action": "set_start_location", "x": vx, "y": vy,
                             "z": max(2.5, (osm_b.get('base_z', 0) + float(osm_b['height'])) / 2)}
        )
        self.assertEqual(code, 400)
        self.assertIn(expected_label, err["error"])
        self.assertIn(f"{float(osm_b['height']) + 2.5:.1f}", err["error"])

    def test_strict_attack_gating_on_host_and_paired_lab(self) -> None:
        # Prepare a live flight inside the engagement envelope
        self._post("/api/control", {"action": "start_session", "mode": "PILOT", "start": [-30.0, -5.0, 22.0]})
        self._post("/api/control", {"action": "pause"})
        for _ in range(10):
            self._post("/api/control", {"action": "step"})
        _, pre_st = self._get("/api/state")
        pre_time = pre_st["latest"]["time_s"]
        pre_pos = pre_st["latest"]["p_reference"]
        self.assertGreater(pre_time, 0.2)

        # 1. Configuring never auto-launches
        code, cfg_res = self._post(
            "/api/attack",
            {
                "action": "configure",
                "attack_type": "gnss_spoofing",
                "spoof_bias_x": 20.0,
                "spoof_bias_y": -15.0,
                "spoof_mode": "ramp",
                "spoof_ramp_s": 4.5,
                "duration_s": 25.0,
            },
        )
        self.assertEqual(code, 200)
        self.assertTrue(cfg_res["ok"])
        self.assertFalse(cfg_res["state"]["latest"]["attack_active"])
        self.assertEqual(cfg_res["state"]["gate_state"], "IDLE")
        self.assertIsNone(cfg_res["state"]["armed_attack"])
        self.assertAlmostEqual(cfg_res["state"]["config"]["attack"]["spoof_ramp_s"], 4.5, places=3)

        # 2. Un-armed launch is rejected
        code, unarmed = self._post("/api/attack", {"action": "launch"})
        self.assertEqual(code, 200)
        self.assertFalse(unarmed["ok"])
        self.assertFalse(self.ctrl.engine.attack_sim.active)

        # 3. Arming "none" is rejected
        self._post("/api/attack", {"action": "configure", "attack_type": "none"})
        code, arm_none = self._post("/api/attack", {"action": "authorize_arm"})
        self.assertEqual(code, 200)
        self.assertFalse(arm_none["ok"])
        self.assertIsNone(arm_none["state"]["armed_attack"])

        # 4. Arming real effect records exact armed_attack snapshot
        params = {
            "attack_type": "gnss_spoofing",
            "spoof_bias_x": 20.0,
            "spoof_bias_y": -15.0,
            "spoof_mode": "ramp",
            "spoof_ramp_s": 4.5,
            "duration_s": 25.0,
        }
        code, arm_ok = self._post("/api/attack", {"action": "authorize_arm", **params})
        self.assertEqual(code, 200)
        self.assertTrue(arm_ok["ok"])
        self.assertEqual(arm_ok["state"]["gate_state"], "AUTHORIZED")
        self.assertIsNotNone(arm_ok["state"]["armed_attack"])
        self.assertEqual(arm_ok["state"]["armed_attack"]["spoof_ramp_s"], 4.5)
        self.assertEqual(arm_ok["state"]["armed_attack"]["duration_s"], 25.0)

        # 5. Changing any parameter via configure invalidates arming
        code, changed = self._post("/api/attack", {"action": "configure", "spoof_ramp_s": 8.0})
        self.assertEqual(code, 200)
        self.assertEqual(changed["state"]["gate_state"], "IDLE")
        self.assertIsNone(changed["state"]["armed_attack"])
        self.assertFalse(self.ctrl.engine.attack_sim.armed)

        # 6. Re-arm, then attempt launch with modified parameter -> rejected AND clears arming
        code, _ = self._post("/api/attack", {"action": "authorize_arm", **params})
        self.assertEqual(code, 200)
        code, tampered = self._post("/api/attack", {"action": "launch", **params, "duration_s": 40.0})
        self.assertEqual(code, 200)
        self.assertFalse(tampered["ok"])
        self.assertEqual(tampered["state"]["gate_state"], "IDLE")
        self.assertIsNone(tampered["state"]["armed_attack"])
        self.assertFalse(self.ctrl.engine.attack_sim.active)

        # 7. Re-arm and launch cleanly -> preserves time_s and position without reset
        code, _ = self._post("/api/attack", {"action": "authorize_arm", **params})
        self.assertEqual(code, 200)
        code, launched = self._post("/api/attack", {"action": "launch", **params})
        self.assertEqual(code, 200)
        self.assertTrue(launched["ok"])
        self.assertEqual(launched["state"]["gate_state"], "ACTIVE")
        self.assertGreaterEqual(launched["state"]["latest"]["time_s"], pre_time)
        self.assertLess(
            math.hypot(
                launched["state"]["latest"]["p_reference"]["x"] - pre_pos["x"],
                launched["state"]["latest"]["p_reference"]["y"] - pre_pos["y"],
            ),
            5.0,
        )

        # 8. Configuring or arming while active returns HTTP 400
        code, err_cfg = self._post("/api/attack", {"action": "configure", "duration_s": 10.0})
        self.assertEqual(code, 400)
        self.assertIn("Stop the active effect", err_cfg["error"])
        code, err_arm = self._post("/api/attack", {"action": "authorize_arm"})
        self.assertEqual(code, 400)

        # 9. Stop restores IDLE, clears arming, preserves flight time
        time_before_stop = launched["state"]["latest"]["time_s"]
        code, stopped = self._post("/api/attack", {"action": "stop"})
        self.assertEqual(code, 200)
        self.assertTrue(stopped["ok"])
        self.assertEqual(stopped["state"]["gate_state"], "IDLE")
        self.assertIsNone(stopped["state"]["armed_attack"])
        self.assertFalse(self.ctrl.engine.attack_sim.armed)
        self.assertFalse(self.ctrl.engine.attack_sim.active)
        self.assertGreaterEqual(stopped["state"]["latest"]["time_s"], time_before_stop)

        # 10. Paired /api/lab/attack also accepts spoof_ramp_s end-to-end
        _, pair_res = self._post("/api/lab/pair", {})
        token = pair_res["token"]
        lab_headers = {"X-Aeris-Lab-Token": token}
        lab_params = {
            "attack_type": "gnss_spoofing",
            "spoof_bias_x": 15.0,
            "spoof_bias_y": 15.0,
            "spoof_mode": "ramp",
            "spoof_ramp_s": 7.5,
            "duration_s": 20.0,
        }
        code, lab_arm = self._post("/api/lab/attack", {"action": "authorize_arm", **lab_params}, headers=lab_headers)
        self.assertEqual(code, 200)
        self.assertTrue(lab_arm["ok"])
        self.assertEqual(lab_arm["state"]["armed_attack"]["spoof_ramp_s"], 7.5)
        code, lab_launch = self._post("/api/lab/attack", {"action": "launch", **lab_params}, headers=lab_headers)
        self.assertEqual(code, 200)
        self.assertTrue(lab_launch["ok"])
        self._post("/api/lab/attack", {"action": "stop"}, headers=lab_headers)


class TestManualFlightPhysicsAndCoords(unittest.TestCase):
    def test_zero_unwanted_steering_and_live_coordinate_updates_in_manual_mode(self) -> None:
        custom_start = (-30.0, -5.0, 22.0)
        cfg = ScenarioConfig(dt=0.05, seed=17, attack=AttackConfig(attack_type="none"))
        cfg.site.default_start = custom_start
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)

        # 1. Zero stick input for 5 seconds: stays near custom start, never steers toward origin or waypoints,
        # and coordinates continuously update from physics (not frozen)
        positions = []
        for _ in range(100):
            snap = eng.step()
            positions.append(snap.p_reference)
        end_pos = positions[-1]
        self.assertLess(vec_dist(end_pos, Vec3(*custom_start)), 2.5)
        # Ensure physics coordinates are genuinely dynamic (wind micro-motion), not frozen
        unique_xy = {(round(p.x, 4), round(p.y, 4)) for p in positions}
        self.assertGreater(len(unique_xy), 20)

        # 2. Active stick input moves the drone smoothly and updates both p_reference and p_reference_geo
        eng.controller.set_pilot_input(fwd=6.0, right=0.0, up=0.0, yaw_rate_dps=0.0)
        for _ in range(60):  # 3 seconds
            eng.step()
        live = eng.get_live_state()["latest"]
        moved_pos = Vec3(live["p_reference"]["x"], live["p_reference"]["y"], live["p_reference"]["z"])
        self.assertGreater(vec_dist(moved_pos, Vec3(*custom_start)), 8.0)
        exp_lon, exp_lat = to_geographic(moved_pos.x, moved_pos.y)
        self.assertAlmostEqual(live["p_reference_geo"]["lat"], exp_lat, places=6)
        self.assertAlmostEqual(live["p_reference_geo"]["lon"], exp_lon, places=6)

        # 3. Release stick -> brakes smoothly without rubber-banding backward
        eng.controller.set_pilot_input(fwd=0.0, right=0.0, up=0.0, yaw_rate_dps=0.0)
        dist_at_release = vec_dist(moved_pos, Vec3(*custom_start))
        for _ in range(60):  # 3 seconds
            eng.step()
        settled = eng.backend.get_ground_truth().position
        self.assertGreaterEqual(vec_dist(settled, Vec3(*custom_start)), dist_at_release - 0.5)

    def test_gnss_spoofing_in_manual_mode_biases_reported_geo_and_never_teleports_truth(self) -> None:
        custom_start = (-30.0, -5.0, 22.0)
        cfg = ScenarioConfig(
            dt=0.05,
            seed=42,
            attack=AttackConfig(
                attack_type="gnss_spoofing",
                duration_s=30.0,
                spoof_bias_xyz=(45.0, -35.0, 0.0),
                spoof_mode="step",
                spoof_ramp_s=1.0,
            ),
        )
        cfg.site.default_start = custom_start
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)

        # Hover briefly, then launch step spoofing
        for _ in range(20):
            eng.step()
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)

        prev_true = eng.backend.get_ground_truth().position
        max_step_disp = 0.0
        for _ in range(120):  # 6 seconds (2 s EKF step-spoof gate + 4 s captured drift)
            snap = eng.step()
            step_disp = vec_dist(snap.p_reference, prev_true)
            max_step_disp = max(max_step_disp, step_disp)
            prev_true = snap.p_reference

        # Physical displacement per step is strictly bounded by max speed * dt (never teleported!)
        max_physical_step = math.hypot(9.5, 4.0) * cfg.dt + 0.15
        self.assertLessEqual(max_step_disp, max_physical_step)

        # Downstream physics pulled the real drone smoothly off its hover spot
        final_live = eng.get_live_state()["latest"]
        true_end = Vec3(
            final_live["p_reference"]["x"],
            final_live["p_reference"]["y"],
            final_live["p_reference"]["z"],
        )
        rep_end = Vec3(
            final_live["p_reported"]["x"],
            final_live["p_reported"]["y"],
            final_live["p_reported"]["z"],
        )
        self.assertGreater(vec_dist(true_end, Vec3(*custom_start)), 6.0)
        self.assertGreater(final_live["e_k"], 35.0)

        # Reported geographic coordinates match to_geographic(p_reported) and diverge from p_reference_geo
        rep_lon, rep_lat = to_geographic(rep_end.x, rep_end.y)
        self.assertAlmostEqual(final_live["p_reported_geo"]["lat"], rep_lat, places=6)
        self.assertAlmostEqual(final_live["p_reported_geo"]["lon"], rep_lon, places=6)
        self.assertNotAlmostEqual(
            final_live["p_reported_geo"]["lon"], final_live["p_reference_geo"]["lon"], places=4
        )

    def test_comms_dos_rth_returns_toward_custom_start_location_and_stop_restores_pilot(self) -> None:
        # Custom non-default start inside NY I-95 RF corridor (distinct from default_start (-370, -715, 96))
        custom_start = (-310.0, -660.0, 96.0)
        cfg = ScenarioConfig(
            dt=0.1,
            seed=42,
            attack=AttackConfig(attack_type="comms_dos", duration_s=40.0, dos_blackout=True),
        )
        cfg.site.default_start = custom_start
        eng = SimulationEngine(cfg, auto_decision=False)
        eng.reset(cfg, auto_decision=False, pilot_mode=True)

        # Fly away from custom_start for 5 seconds
        eng.controller.set_pilot_input(fwd=8.0, right=0.0, up=0.0)
        for _ in range(50):
            eng.step()
        away_pos = eng.backend.get_ground_truth().position
        dist_before_rth = vec_dist(away_pos, Vec3(*custom_start))
        self.assertGreater(dist_before_rth, 20.0)

        # Trigger blackout -> after 2s enters CONTINGENCY_HOVER, after 5s enters CONTINGENCY_RTH toward custom_start
        eng.attack_sim.launch(eng.backend.get_ground_truth().time_s)
        for _ in range(52):  # 5.2s -> enters CONTINGENCY_RTH
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "CONTINGENCY_RTH")
        dist_at_rth_start = vec_dist(eng.backend.get_ground_truth().position, Vec3(*custom_start))
        for _ in range(50):  # 5.0s of active RTH toward custom_start
            eng.step()
        returning_pos = eng.backend.get_ground_truth().position
        self.assertLess(vec_dist(returning_pos, Vec3(*custom_start)), dist_at_rth_start - 15.0)

        # Stopping blackout restores PILOT control cleanly
        eng.attack_sim.stop(eng.backend.get_ground_truth().time_s)
        eng.controller.clear_attack_latches_for_pilot(returning_pos)
        for _ in range(5):
            eng.step()
        self.assertEqual(eng.controller.flight_mode, "PILOT")

    def test_shared_coordinate_consistency_with_collision_geometry(self) -> None:
        # Verify ENU <-> geo roundtrip and collision footprint consistency on bundled buildings
        world = load_world()
        b = next(item for item in world["buildings"] if item.get("collision"))
        vx, vy = b["polygon"][0]
        lon, lat = to_geographic(vx, vy)
        rx, ry = to_local(lon, lat)
        self.assertAlmostEqual(rx, vx, places=6)
        self.assertAlmostEqual(ry, vy, places=6)
        self.assertAlmostEqual(distance_to_footprint(rx, ry, b["polygon"]), 0.0, places=9)

        # Verify headless default controller state stays backward-compatible
        ctrl = SimulationControllerState(start_live_pilot=False)
        try:
            st = ctrl.get_state()
            self.assertTrue(st["session_started"])
            self.assertTrue(st["start_location_selected"])
            default_start = SiteGeometry().default_start
            self.assertEqual(st["start_location"]["x"], default_start[0])
            self.assertEqual(st["start_location"]["y"], default_start[1])
            self.assertEqual(st["start_location"]["z"], default_start[2])
        finally:
            ctrl.shutdown()


if __name__ == "__main__":
    unittest.main()
