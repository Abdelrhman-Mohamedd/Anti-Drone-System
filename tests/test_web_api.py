"""Integration tests for the offline 3-tab GUI HTTP server and REST API."""

import json
import tempfile
import threading
import unittest
import urllib.request
import re
from pathlib import Path
from typing import Any

from anti_drone.web.server import create_server


class TestWebAPI(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.server, self.ctrl = create_server(host="127.0.0.1", port=0, results_dir=Path(self._tmp.name))
        self.port = self.server.server_address[1]
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.server.shutdown()
        self.server.server_close()
        self._tmp.cleanup()

    def _get(self, path: str) -> tuple[int, bytes]:
        with self._opener.open(f"http://127.0.0.1:{self.port}{path}", timeout=5) as resp:
            return resp.status, resp.read()

    def _post(self, path: str, payload: dict) -> tuple[int, dict]:
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with self._opener.open(req, timeout=15) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))

    def test_live_effect_state_between_samples_and_at_expiry(self):
        # Use the same locked controller methods as the HTTP handlers. Advance
        # the clock explicitly so a background tick cannot mask stale status.
        with self.ctrl.lock:
            for effect in ("gnss_spoofing", "comms_dos", "replay", "unauthorized_cmd"):
                with self.subTest(effect=effect):
                    self.ctrl.handle_control({"action":"set_scenario", "attack_type":"none"})
                    for _ in range(12):
                        self.ctrl.engine.step()
                    arm = {"action":"authorize_arm","attack_type":effect,"duration_s":0.5}
                    if effect == "unauthorized_cmd":
                        # Keep this lifecycle flight open. An accepted return
                        # at the starting point can legitimately finish it.
                        arm["target_requires_auth"] = True
                    self.assertTrue(self.ctrl.handle_attack(arm)["ok"])
                    live = self.ctrl.handle_attack({"action":"launch"})["state"]
                    self.assertTrue(live["latest"]["attack_active"])
                    self.assertEqual(live["latest"]["attack_type"], effect)
                    self.assertFalse(live["history"]["telemetry"][-1]["attack_active"])
                    self.assertIsNone(live["latest"]["command_response"])
                    self.ctrl.engine.step()
                    stop = self.ctrl.handle_attack({"action":"stop"})["state"]
                    self.assertFalse(stop["latest"]["attack_active"])
                    self.assertTrue(stop["history"]["telemetry"][-1]["attack_active"])
                    self.assertTrue(self.ctrl.handle_attack(arm)["ok"])
                    self.assertTrue(self.ctrl.handle_attack({"action":"launch"})["ok"])
                    for _ in range(9):
                        self.ctrl.engine.step()
                    expired = self.ctrl.get_state()
                    self.assertFalse(expired["latest"]["attack_active"])
                    self.assertEqual(expired["gate_state"], "EXPIRED")
                    self.assertFalse(expired["authorized"])
            self.ctrl.running = False

    def test_receiver_reports_both_command_decisions_and_finished_flight_stays_closed(self):
        with self.ctrl.lock:
            for required in (False, True):
                self.ctrl.handle_control({"action":"set_scenario","attack_type":"none"})
                self.ctrl.handle_attack({"action":"authorize_arm","attack_type":"unauthorized_cmd",
                                         "target_requires_auth":required})
                initial = self.ctrl.handle_attack({"action":"launch"})["state"]
                self.assertIsNone(initial["latest"]["command_response"])
                self.ctrl.engine.step()
                decision = self.ctrl.get_state()["latest"]["command_response"]
                self.assertEqual(decision["status"], "REJECTED" if required else "ACCEPTED")
                self.assertEqual(decision["command"], "RTH")
            self.ctrl.engine.run_to_completion()
            self.assertFalse(self.ctrl.get_state()["latest"]["attack_active"])
            for action in ("authorize_arm","launch"):
                self.assertFalse(self.ctrl.handle_attack({"action":action})["ok"])
            self.assertTrue(self.ctrl.engine.finished)
            self.ctrl.running = False
            reset = self.ctrl.handle_control({"action":"set_scenario","attack_type":"unauthorized_cmd"})
            self.assertFalse(reset["config"]["attack"]["target_requires_auth"])

    def test_photo_archive_requires_exposure_and_survives_reset(self):
        import struct
        import zlib
        def chunk(kind, payload):
            return (struct.pack(">I", len(payload)) + kind + payload +
                    struct.pack(">I", zlib.crc32(kind + payload)))
        png = (bytes.fromhex("89504e470d0a1a0a") +
               chunk(b"IHDR", struct.pack(">IIBBBBB", 1280,800,8,0,0,0,0)) +
               chunk(b"IDAT", zlib.compress(bytes(1281*800))) + chunk(b"IEND", b""))
        _, empty = self._get("/api/photos")
        self.assertEqual(json.loads(empty), [])
        with self.ctrl.lock:
            self.ctrl.engine.run_to_completion()
            capture = self.ctrl.get_state()["pending_photo"]
        name = capture["filename"]
        path = "/api/photos/" + name
        def post_image(url, body):
            req = urllib.request.Request(f"http://127.0.0.1:{self.port}"+url, data=body,
                                         headers={"Content-Type": "image/png"})
            with self._opener.open(req) as response:
                return json.load(response)
        for url,body in [(path.replace(capture["id"], "0"*32), png),(path, png[:-8])]:
            with self.assertRaises(urllib.error.HTTPError) as err:
                post_image(url,body)
            self.assertEqual(err.exception.code,400)
        self._post("/api/control", {"action":"reset"})
        self.assertTrue(post_image(path,png)["saved"])
        self.assertTrue(post_image(path,png)["saved"])
        self.assertEqual(self._get(path)[1], png)
        self.assertEqual(json.loads(self._get("/api/photos")[1]), [name])
        self.assertIsNone(self.ctrl.get_state()["pending_photo"])

    def test_clear_photos_on_start_clears_previous_session_gallery(self):
        photos_dir = self.ctrl.results_dir / "mission-photos"
        photos_dir.mkdir(parents=True, exist_ok=True)
        stale = photos_dir / f"mission-baseline-33.5s-{'a' * 32}.png"
        keep = photos_dir / "notes.txt"
        stale.write_bytes(b"stale")
        keep.write_text("keep", encoding="utf-8")
        srv, ctrl = create_server(
            host="127.0.0.1",
            port=0,
            results_dir=self.ctrl.results_dir,
            start_live_pilot=True,
            clear_photos_on_start=True,
        )
        try:
            self.assertFalse(stale.exists())
            self.assertTrue(keep.exists())
        finally:
            ctrl.shutdown()
            srv.server_close()

    def test_guided_live_fixes_no_autorepeat_dos_recovery_clean_start_and_gps_stop(self):
        from anti_drone.config import SiteGeometry

        # 1. Earlier low custom start near Vehicle maintenance depot must NOT hijack Guided Flight
        self._post("/api/control", {"action": "set_start_location", "x": -250.0, "y": -760.0, "z": 55.0})
        _, guided = self._post("/api/control", {"action": "start_session", "mode": "SCRIPTED"})
        self._post("/api/control", {"action": "pause"})
        self.assertEqual(
            tuple(guided["start_location"][k] for k in ("x", "y", "z")),
            SiteGeometry().default_start,
        )

        # 2. Replay arms & launches cleanly on Guided flight with zero depot clearance breach
        for _ in range(70):
            with self.ctrl.lock:
                self.ctrl.engine.step()
        _, r_arm = self._post("/api/attack", {"action": "authorize_arm", "attack_type": "replay", "duration_s": 30.0, "replay_window_s": 8.0})
        self.assertTrue(r_arm["ok"], r_arm.get("reason"))
        _, r_go = self._post("/api/attack", {"action": "launch", "attack_type": "replay", "duration_s": 30.0, "replay_window_s": 8.0})
        self.assertTrue(r_go["ok"], r_go.get("reason"))
        self._post("/api/attack", {"action": "stop"})

        # 3. GPS Spoofing Stop clears attack_active and e_k immediately (no lingering orange beam/ghost)
        _, g_arm = self._post("/api/attack", {"action": "authorize_arm", "attack_type": "gnss_spoofing", "spoof_bias_x": 40.0, "spoof_bias_y": -30.0, "spoof_mode": "step", "duration_s": 30.0})
        self.assertTrue(g_arm["ok"], g_arm.get("reason"))
        self._post("/api/attack", {"action": "launch", "attack_type": "gnss_spoofing", "spoof_bias_x": 40.0, "spoof_bias_y": -30.0, "spoof_mode": "step", "duration_s": 30.0})
        self._post("/api/control", {"action": "pause"})
        for _ in range(15):
            with self.ctrl.lock:
                self.ctrl.engine.step()
        # Onboard EKF chi-square innovation gate initially flags sudden 50 m step spoof as a GNSS glitch
        self.assertTrue(self.ctrl.get_state()["latest"]["ekf"]["gnss_glitch_active"])
        # After EKF timeout (>2.0 s), PX4-style GNSS position reset accepts the spoofed lock
        for _ in range(15):
            with self.ctrl.lock:
                self.ctrl.engine.step()
        self.assertGreater(self.ctrl.get_state()["latest"]["e_k"], 20.0)
        _, g_stop = self._post("/api/attack", {"action": "stop"})
        self.assertFalse(g_stop["state"]["latest"]["attack_active"])
        self.assertLess(g_stop["state"]["latest"]["e_k"], 0.5)

        # 4. Resetting Guided flight must NEVER silently auto-repeat the previous attack
        self._post("/api/control", {"action": "reset"})
        for _ in range(80):
            with self.ctrl.lock:
                self.ctrl.engine.step()
        after_reset = self.ctrl.get_state()["latest"]
        self.assertFalse(after_reset["attack_active"])
        self.assertEqual(after_reset["attack_type"], "none")

        # 5. Comms DoS in live Guided mode: Stop & Restore unlatches CONTINGENCY_RTH back to SCRIPTED
        self._post("/api/attack", {"action": "authorize_arm", "attack_type": "comms_dos", "dos_blackout": True, "duration_s": 25.0})
        self._post("/api/attack", {"action": "launch", "attack_type": "comms_dos", "dos_blackout": True, "duration_s": 25.0})
        self._post("/api/control", {"action": "pause"})
        for _ in range(60):
            with self.ctrl.lock:
                self.ctrl.engine.step()
        self.assertEqual(self.ctrl.get_state()["latest"]["flight_mode"], "CONTINGENCY_RTH")
        _, d_stop = self._post("/api/attack", {"action": "stop"})
        self.assertEqual(d_stop["state"]["latest"]["flight_mode"], "SCRIPTED")
        for _ in range(10):
            with self.ctrl.lock:
                self.ctrl.engine.step()
        self.assertEqual(self.ctrl.get_state()["latest"]["flight_mode"], "SCRIPTED")

    def test_refinery_clicks_clear_terrain_and_reset_uses_current_route(self):
        from anti_drone.config import SiteGeometry
        from anti_drone.geography import terrain_height
        from urllib.error import HTTPError

        site = SiteGeometry()
        x, y = site.target_waypoint[:2]
        floor = terrain_height(x, y)
        self.assertGreater(floor, 40)
        explicit = {"action": "set_start_location", "x": x, "y": y, "z": 20}
        with self.assertRaises(HTTPError) as error:
            self._post("/api/control", explicit)
        self.assertEqual(error.exception.code, 400)
        _, picked = self._post("/api/control", {**explicit, "surface_pick": True})
        loc = picked["start_location"]
        self.assertEqual((loc["x"], loc["y"]), (x, y))
        self.assertGreater(loc["z"], floor + 2)
        _, custom = self._post("/api/control", {"action": "set_waypoints", "waypoints": [[x,y,20]],
                                                "surface_pick_last": True})
        self.assertEqual(custom["waypoints"][-1]["z"], loc["z"])
        with self.assertRaises(HTTPError):
            self._post("/api/control", {"action": "set_waypoints", "waypoints": [[x,y,20]]})
        _, reset = self._post("/api/control", {"action": "reset_waypoints"})
        self.assertEqual([tuple(p[k] for k in ("x","y","z")) for p in reset["waypoints"]], site.default_waypoints)

    def test_static_and_api_endpoints(self) -> None:
        status, html_bytes = self._get("/")
        self.assertEqual(status, 200)
        self.assertIn(b"SIMULATION ONLY", html_bytes)

        status, st_bytes = self._get("/api/state")
        self.assertEqual(status, 200)
        st = json.loads(st_bytes.decode("utf-8"))
        self.assertTrue(st["simulated"])
        self.assertIn("latest", st)

        status, ctrl_res = self._post("/api/control", {"action": "set_scenario", "attack_type": "gnss_spoofing"})
        self.assertEqual(status, 200)
        self.assertEqual(ctrl_res["config"]["attack"]["attack_type"], "gnss_spoofing")

        status, arm_res = self._post("/api/attack", {"action": "authorize_arm"})
        self.assertEqual(status, 200)
        self.assertTrue(arm_res["ok"])

        status, step_res = self._post("/api/control", {"action": "step"})
        self.assertEqual(status, 200)
        self.assertGreater(step_res["latest"]["time_s"], 0.0)

        status, eval_res = self._post("/api/evaluate", {"trials_per_condition": 2})
        self.assertEqual(status, 200)
        self.assertEqual(eval_res["summary"]["total_trials"], 12)
        self.assertEqual(eval_res["experiment"]["world_id"], "ny_i95")
        _, evaluated_state = self._get("/api/state")
        self.assertEqual(json.loads(evaluated_state)["last_eval_summary"]["experiment"], eval_res["experiment"])
        self.assertEqual(eval_res["summary"]["scenarios"]["baseline"]["decision_delay_samples"], 0)
        self.assertAlmostEqual(
            eval_res["summary"]["scenarios"]["gnss_spoofing"]["mean_detection_decision_delay_s"],
            0.3,
            places=2,
        )

        status, svg_bytes = self._get("/api/charts/outcome_metrics.svg")
        self.assertEqual(status, 200)
        self.assertIn(b"<svg", svg_bytes)

        status, csv_bytes = self._get("/api/export/csv")
        self.assertEqual(status, 200)
        self.assertIn(b"time_s,ref_x", csv_bytes)

    def test_frontend_bindings_and_local_visual_assets(self) -> None:
        _, html_bytes = self._get("/")
        html = html_bytes.decode("utf-8")
        ids = re.findall(r'id="([^"]+)"', html)
        self.assertEqual(len(ids), len(set(ids)), "Duplicate UI IDs break event bindings")
        _, script_bytes = self._get("/app.js")
        bound_ids = set(re.findall(r'\$\("([^"]+)"\)', script_bytes.decode("utf-8")))
        self.assertFalse(bound_ids - set(ids), f"Missing UI elements: {bound_ids - set(ids)}")
        _, map_script = self._get('/map3d.js')
        map_ids = set(re.findall(r"getElementById\('([^']+)'\)", map_script.decode('utf-8')))
        self.assertFalse(map_ids - set(ids), f'Missing map controls: {map_ids - set(ids)}')
        for path in (
            "/map3d.js",
            "/assets/icons.svg",
            "/assets/drone_pbr.bin",
            "/assets/drone_diffuse.png",
            "/assets/drone_specgloss.png",
            "/assets/drone_normal.png",
            "/assets/drone_ao.png",
            "/assets/ny_i95_scene.bin",
            "/assets/ny-i95-world.json",
        ):
            status, data = self._get(path)
            self.assertEqual(status, 200)
            self.assertTrue(data)
        _, ny_bin = self._get("/assets/ny_i95_scene.bin")
        self.assertEqual(ny_bin[:8], b"NYI95P01")
        status, image = self._get("/assets/drone.png")
        self.assertEqual(status, 200)
        self.assertTrue(image.startswith(b"\x89PNG\r\n\x1a\n"))

        # Verify the only supported world uses its actual geographic safety profile.
        status, ny_st = self._post("/api/control", {"action": "set_world", "world_id": "ny_i95"})
        self.assertEqual(status, 200)
        self.assertEqual(ny_st["config"]["site"]["world_id"], "ny_i95")
        self.assertEqual(ny_st["config"]["safety"]["max_alt"], 220.0)
        self.assertEqual(ny_st["config"]["site"]["outer_half_size"], 1200.0)
        # Overpass Underpass spot (x=155 > old 150m limit) can start AND arm cleanly in NY I-95!
        status, hi_st = self._post("/api/control", {"action": "start_session", "mode": "PILOT", "start": [155.0, -10.0, 16.0]})
        self.assertEqual(status, 200)
        self.assertLess(hi_st["start_location"]["lon"], -73.9)
        status, arm_ny = self._post("/api/attack", {"action": "authorize_arm", "attack_type": "gnss_spoofing"})
        self.assertEqual(status, 200)
        self.assertTrue(arm_ny["ok"], arm_ny.get("reason"))

        with self.assertRaises(urllib.error.HTTPError) as error:
            self._post("/api/control", {"action": "set_world", "world_id": "unknown_world"})
        self.assertEqual(error.exception.code, 400)

    def test_live_pilot_mid_flight_tab2_attack_and_restore(self) -> None:
        # Switch to PILOT mode and feed live WASD input
        status, st = self._post("/api/control", {"action": "set_mode", "mode": "PILOT"})
        self.assertEqual(status, 200)
        self.assertTrue(st["pilot_session"])

        status, _ = self._post("/api/control", {"action": "pilot_input", "fwd": 8.0, "right": 0.0, "up": 0.0, "yaw_rate": 0.0})
        self.assertEqual(status, 200)
        for _ in range(15):
            self._post("/api/control", {"action": "step"})

        # Arm then launch GNSS spoofing LIVE with zero X bias (only Y bias) — should NOT reset drone!
        status, pre_state = self._get("/api/state")
        pre_time = json.loads(pre_state.decode("utf-8"))["latest"]["time_s"]
        self.assertGreater(pre_time, 0.3)

        attack_params = {
            "attack_type": "gnss_spoofing",
            "spoof_bias_x": 0.0,
            "spoof_bias_y": 40.0,
            "duration_s": 30.0,
        }
        status, unarmed_res = self._post("/api/attack", {"action": "launch", **attack_params})
        self.assertEqual(status, 200)
        self.assertFalse(unarmed_res["ok"])

        status, arm_res = self._post("/api/attack", {"action": "authorize_arm", **attack_params})
        self.assertEqual(status, 200)
        self.assertTrue(arm_res["ok"])

        status, launch_res = self._post("/api/attack", {"action": "launch", **attack_params})
        self.assertEqual(status, 200)
        self.assertTrue(launch_res["ok"])
        self.assertEqual(launch_res["state"]["config"]["attack"]["spoof_bias_xyz"][0], 0.0)
        self.assertEqual(launch_res["state"]["config"]["attack"]["spoof_bias_xyz"][1], 40.0)
        self.assertGreaterEqual(launch_res["state"]["latest"]["time_s"], pre_time)

        # Stop attack -> restores clean pilot mode
        status, stop_res = self._post("/api/attack", {"action": "stop"})
        self.assertEqual(status, 200)
        self.assertTrue(stop_res["ok"])
        self.assertEqual(stop_res["state"]["gate_state"], "IDLE")
        self.assertEqual(stop_res["state"]["latest"]["flight_mode"], "PILOT")

    def test_unauthorized_cmd_live_guided_divert_safe_and_rth_recovery(self) -> None:
        # 1. Start interactive Guided flight and trigger RTH immediately near launch:
        #    must NOT prematurely terminate the flight; Stop & Restore resumes SCRIPTED.
        status, st = self._post("/api/control", {"action": "start_session", "mode": "SCRIPTED"})
        self.assertEqual(status, 200)
        self._post("/api/control", {"action": "pause"})
        for _ in range(5):
            self._post("/api/control", {"action": "step"})

        rth_params = {
            "attack_type": "unauthorized_cmd",
            "unauth_command": "RTH",
            "target_requires_auth": False,
            "duration_s": 15.0,
            "auto_safety_abort": True,
        }
        status, arm_rth = self._post("/api/attack", {"action": "authorize_arm", **rth_params})
        self.assertEqual(status, 200)
        self.assertTrue(arm_rth["ok"])
        status, launch_rth = self._post("/api/attack", {"action": "launch", **rth_params})
        self.assertEqual(status, 200)
        self.assertTrue(launch_rth["ok"])
        self._post("/api/control", {"action": "pause"})
        for _ in range(15):
            status, st = self._post("/api/control", {"action": "step"})
        self.assertFalse(st["finished"], "Interactive Guided RTH near launch should not kill the flight")
        self.assertEqual(st["latest"]["flight_mode"], "CONTINGENCY_RTH")
        self.assertEqual(st["latest"]["command_response"]["status"], "ACCEPTED")
        self.assertIsNotNone(st["latest"]["unauth_target"])

        status, stop_rth = self._post("/api/attack", {"action": "stop"})
        self.assertEqual(status, 200)
        self.assertEqual(stop_rth["state"]["latest"]["flight_mode"], "SCRIPTED")
        self.assertIsNone(stop_rth["state"]["latest"]["command_response"])
        self.assertIsNone(stop_rth["state"]["latest"]["unauth_target"])

        # 2. Fly out along the refinery course, then apply 45 s DIVERT (Auth OFF):
        #    must stay clear of terrain/obstacles (no LOW_ALTITUDE breach) and recover after Stop.
        for _ in range(80):
            self._post("/api/control", {"action": "step"})
        divert_params = {
            "attack_type": "unauthorized_cmd",
            "unauth_command": "DIVERT",
            "target_requires_auth": False,
            "duration_s": 45.0,
            "auto_safety_abort": True,
        }
        status, arm_div = self._post("/api/attack", {"action": "authorize_arm", **divert_params})
        self.assertTrue(arm_div["ok"], arm_div.get("reason"))
        status, launch_div = self._post("/api/attack", {"action": "launch", **divert_params})
        self.assertTrue(launch_div["ok"], launch_div.get("reason"))
        self._post("/api/control", {"action": "pause"})
        for _ in range(250):  # 25 s of DIVERT (previously breached LOW_ALTITUDE at 18 s)
            status, st = self._post("/api/control", {"action": "step"})
        self.assertFalse(st["finished"])
        self.assertFalse(st["latest"]["safety_breach"], f"Unexpected breach: {st['latest']['safety_reasons']}")
        self.assertEqual(st["latest"]["flight_mode"], "UNAUTH_DIVERT")
        self.assertGreaterEqual(st["latest"]["unauth_target"]["z"], 90.0)

        status, stop_div = self._post("/api/attack", {"action": "stop"})
        self.assertTrue(stop_div["ok"])
        self.assertEqual(stop_div["state"]["latest"]["flight_mode"], "SCRIPTED")

        # 3. Custom WAYPOINT mode must stay WAYPOINT (not flip to SCRIPTED) after DoS expiry & Unauth Stop.
        status, st = self._post("/api/control", {"action": "start_session", "mode": "WAYPOINT"})
        self.assertEqual(status, 200)
        self.assertEqual(st["latest"]["flight_mode"], "WAYPOINT")
        self._post("/api/control", {"action": "pause"})
        for _ in range(15):
            self._post("/api/control", {"action": "step"})
        wp_dos = {
            "attack_type": "comms_dos",
            "dos_blackout": True,
            "dos_drop_rate": 1.0,
            "dos_latency_s": 0.0,
            "duration_s": 6.0,
        }
        self._post("/api/attack", {"action": "authorize_arm", **wp_dos})
        self._post("/api/attack", {"action": "launch", **wp_dos})
        self._post("/api/control", {"action": "pause"})
        for _ in range(75):  # 6 s blackout -> RTH, then 1.5 s clean -> auto-recover
            status, st = self._post("/api/control", {"action": "step"})
        self.assertEqual(st["latest"]["flight_mode"], "WAYPOINT")

        self._post("/api/attack", {"action": "authorize_arm", **rth_params})
        self._post("/api/attack", {"action": "launch", **rth_params})
        self._post("/api/control", {"action": "pause"})
        for _ in range(5):
            self._post("/api/control", {"action": "step"})
        status, stop_wp = self._post("/api/attack", {"action": "stop"})
        self.assertTrue(stop_wp["ok"])
        self.assertEqual(stop_wp["state"]["latest"]["flight_mode"], "WAYPOINT")

    def test_descend_action_accepted_and_waypoints_preserve_safety_breach(self) -> None:
        # 1. Flight Studio 'Descend' button sends action='descend' and must succeed (HTTP 200).
        status, _ = self._post("/api/control", {"action": "set_start_location", "x": -125.0, "y": -90.0, "z": 22.0})
        self.assertEqual(status, 200)
        status, _ = self._post("/api/control", {"action": "start_session", "mode": "PILOT"})
        self.assertEqual(status, 200)
        status, st = self._post("/api/control", {"action": "descend"})
        self.assertEqual(status, 200)
        self.assertTrue(st["running"])

        # 2. Updating or resetting waypoints mid-flight must NOT wipe recorded safety breaches.
        self._post("/api/control", {"action": "pause"})
        self.ctrl.engine.safety.safety_breach = True
        self.ctrl.engine.safety.safety_reasons = ["LOW_ALTITUDE"]
        status, _ = self._post("/api/control", {"action": "set_waypoints", "waypoints": [[-320.0, -680.0, 96.0]]})
        self.assertEqual(status, 200)
        self.assertTrue(self.ctrl.engine.safety.safety_breach)
        self.assertIn("LOW_ALTITUDE", self.ctrl.engine.safety.safety_reasons)
        status, _ = self._post("/api/control", {"action": "reset_waypoints"})
        self.assertEqual(status, 200)
        self.assertTrue(self.ctrl.engine.safety.safety_breach)

        # 3. UC-01/07/08: Auth ON rejected command shows SUSPICIOUS (not EFFECT_VERIFIED),
        #    and fresh UAVNavigationAndGuidance exposes last_command_response=None before reset().
        from anti_drone.controller import UAVNavigationAndGuidance
        from anti_drone.event_bus import TelemetryEventBus
        fresh_ctrl = UAVNavigationAndGuidance(self.ctrl.engine.cfg, TelemetryEventBus())
        self.assertIsNone(fresh_ctrl.last_command_response)

        self._post("/api/control", {"action": "start_session", "mode": "SCRIPTED"})
        self._post("/api/control", {"action": "pause"})
        for _ in range(10):
            self._post("/api/control", {"action": "step"})
        auth_on = {
            "attack_type": "unauthorized_cmd",
            "unauth_command": "RTH",
            "target_requires_auth": True,
            "duration_s": 10.0,
        }
        self._post("/api/attack", {"action": "authorize_arm", **auth_on})
        self._post("/api/attack", {"action": "launch", **auth_on})
        self._post("/api/control", {"action": "pause"})
        status, st = self._post("/api/control", {"action": "step"})
        self.assertEqual(status, 200)
        self.assertEqual(st["latest"]["command_response"]["status"], "REJECTED")
        self.assertEqual(st["latest"]["security_status"], "SUSPICIOUS")

    def test_benchmark_exports_safe_dom_waypoint_append_and_cli_port_validation(self) -> None:
        import subprocess
        import sys
        from urllib.error import HTTPError

        # 1. BUG-12: Benchmark export routes return 404 before evaluation and valid files after.
        for path in ("/api/export/trials.csv", "/api/export/summary.json"):
            with self.assertRaises(HTTPError) as err:
                self._get(path)
            self.assertEqual(err.exception.code, 404)

        status, eval_res = self._post("/api/evaluate", {"trials_per_condition": 2, "base_seed": 1000})
        self.assertEqual(status, 200)
        self.assertEqual(eval_res["summary"]["total_trials"], 12)

        status, trials_csv = self._get("/api/export/trials.csv")
        self.assertEqual(status, 200)
        self.assertIn(b"scenario_label", trials_csv)

        status, summary_bytes = self._get("/api/export/summary.json")
        self.assertEqual(status, 200)
        summary_doc = json.loads(summary_bytes.decode("utf-8"))
        self.assertEqual(summary_doc["summary"]["total_trials"], 12)
        self.assertEqual(summary_doc["trials_per_condition"], 2)

        # 2. BUG-06 / BUG-12 / BUG-17 / BUG-18: HTML attributes, export links, and zero innerHTML in app.js.
        _, html_bytes = self._get("/")
        html = html_bytes.decode("utf-8")
        self.assertIn('<canvas id="canvas3d" width="980" height="540" tabindex="0"></canvas>', html)
        self.assertIn('id="start-z" type="number" min="2" max="220"', html)
        self.assertIn('id="t3-trials" type="number" value="30" min="2" max="100"', html)
        self.assertIn('id="t3-seed" type="number" value="1000" min="0" max="2147483647"', html)
        self.assertIn('href="/api/export/trials.csv"', html)
        self.assertIn('href="/api/export/summary.json"', html)

        _, app_bytes = self._get("/app.js")
        self.assertNotIn(b".innerHTML", app_bytes)

        # 3. BUG-03 partial: Appending a waypoint over REST keeps waypoint_index intact.
        self._post("/api/control", {"action": "start_session", "mode": "WAYPOINT"})
        self._post("/api/control", {"action": "pause"})
        with self.ctrl.lock:
            self.ctrl.engine.controller.waypoint_index = 2
            cur_wps = [[w.x, w.y, w.z] for w in self.ctrl.engine.controller.waypoints]
        status, appended = self._post(
            "/api/control",
            {"action": "set_waypoints", "waypoints": cur_wps + [[-260.0, -640.0, 95.0]]},
        )
        self.assertEqual(status, 200)
        self.assertEqual(self.ctrl.engine.controller.waypoint_index, 2)
        self.assertEqual(len(appended["waypoints"]), len(cur_wps) + 1)
        status, _ = self._post("/api/control", {"action": "reset_waypoints"})
        self.assertEqual(status, 200)
        self.assertEqual(self.ctrl.engine.controller.waypoint_index, 0)

        # 4. BUG-19: Out-of-range --port fails with clean argparse exit code 2 (no raw OverflowError).
        repo_root = Path(__file__).resolve().parent.parent
        proc = subprocess.run(
            [sys.executable, str(repo_root / "run_gui.py"), "--port", "99999", "--no-browser"],
            capture_output=True,
            text=True,
            timeout=10,
        )
        self.assertEqual(proc.returncode, 2)
        self.assertIn("0 and 65535", proc.stderr)
        self.assertNotIn("OverflowError", proc.stderr)

    def test_2d_map_surface_pick_never_spawns_underground_on_ny_terrain_holes(self) -> None:
        # Regression: 2D map clicks on NY I-95 streets where coarse terrain_triangles
        # have a 0.0 m gap previously spawned at z=22 m (underground below the 43-45 m
        # city mesh), inverting the 3D preview camera beneath the floating streets.
        for x, y in ((-514.43, -472.13), (-370.0, -715.0)):
            status, st = self._post(
                "/api/control",
                {"action": "set_start_location", "x": x, "y": y, "z": 22.0, "surface_pick": True},
            )
            self.assertEqual(status, 200)
            loc = st["start_location"]
            self.assertIsNotNone(loc)
            self.assertGreaterEqual(
                float(loc["z"]),
                46.0,
                f"2D surface pick at ({x}, {y}) spawned too low (z={loc['z']}) for NY street plateau",
            )
            self.assertGreaterEqual(
                float(self.ctrl.engine.rf_channel.gcs_pos.z),
                40.0,
                "Operator GCS tripod should stay on the NY street plateau, not underground",
            )

        # Verify client-side mesh elevation lookup, ground camera clamping, and 2D north-up guard.
        _, vp_bytes = self._get("/viewport3d.js")
        _, app_bytes = self._get("/app.js")
        _, map_bytes = self._get("/map3d.js")
        self.assertIn(b"surfaceHeightAt(", vp_bytes)
        self.assertIn(b"_groundZ(", vp_bytes)
        self.assertIn(b"viewport.surfaceHeightAt(", app_bytes)
        self.assertIn(b"this.viewMode === '2d'", map_bytes)

    def test_guided_mode_continues_mission_after_all_attack_durations_expire(self) -> None:
        # Regression: in Guided mode (SCRIPTED / WAYPOINT), once a finite cyberattack
        # duration expires, the drone must resume its guided route and complete its mission
        # rather than staying latched in RTH/hover or stopping prematurely.
        attack_cases: list[tuple[str, str, dict[str, Any]]] = [
            ("SCRIPTED", "comms_dos_short_rth", {"attack_type": "comms_dos", "duration_s": 12.0, "dos_blackout": True}),
            ("SCRIPTED", "comms_dos_return_home", {"attack_type": "comms_dos", "duration_s": 40.0, "dos_blackout": True}),
            (
                "SCRIPTED",
                "gnss_spoof_ramp",
                {
                    "attack_type": "gnss_spoofing",
                    "duration_s": 15.0,
                    "spoof_mode": "ramp",
                    "spoof_ramp_s": 6.0,
                    "spoof_bias_x": 45.0,
                    "spoof_bias_y": 35.0,
                },
            ),
            ("SCRIPTED", "replay", {"attack_type": "replay", "duration_s": 15.0, "replay_window_s": 12.0}),
            (
                "SCRIPTED",
                "unauth_rth",
                {"attack_type": "unauthorized_cmd", "duration_s": 12.0, "unauth_command": "RTH", "target_requires_auth": False},
            ),
            (
                "SCRIPTED",
                "unauth_hover",
                {"attack_type": "unauthorized_cmd", "duration_s": 12.0, "unauth_command": "HOVER", "target_requires_auth": False},
            ),
            (
                "SCRIPTED",
                "unauth_divert",
                {"attack_type": "unauthorized_cmd", "duration_s": 12.0, "unauth_command": "DIVERT", "target_requires_auth": False},
            ),
            ("WAYPOINT", "waypoint_comms_dos", {"attack_type": "comms_dos", "duration_s": 12.0, "dos_blackout": True}),
        ]

        for mode, label, atk in attack_cases:
            with self.subTest(case=label):
                status, _ = self._post("/api/control", {"action": "start_session", "mode": mode})
                self.assertEqual(status, 200)
                self._post("/api/control", {"action": "pause"})
                with self.ctrl.lock:
                    snap = None
                    for _ in range(80):  # 8.0 s at dt=0.1 s
                        snap = self.ctrl.engine.step()
                    assert snap is not None
                status, _ = self._post("/api/attack", {"action": "configure", **atk})
                self.assertEqual(status, 200)
                status, arm_res = self._post("/api/attack", {"action": "authorize_arm", **atk})
                self.assertEqual(status, 200)
                self.assertTrue(arm_res["ok"], arm_res.get("reason"))
                status, launch_res = self._post("/api/attack", {"action": "launch"})
                self.assertEqual(status, 200)
                self.assertTrue(launch_res["ok"], launch_res.get("reason"))
                self._post("/api/control", {"action": "pause"})

                with self.ctrl.lock:
                    start_t = self.ctrl.engine.backend.get_ground_truth().time_s
                    end_t = start_t + float(atk["duration_s"])
                    post_resumed = False
                    while not self.ctrl.engine.finished and self.ctrl.engine.backend.get_ground_truth().time_s < 180.0:
                        step_snap = self.ctrl.engine.step()
                        if step_snap.time_s >= end_t + 3.0 and step_snap.flight_mode == mode and step_snap.speed > 1.0:
                            post_resumed = True
                    self.assertTrue(post_resumed, f"{label}: did not resume {mode} flight after attack ended")
                    self.assertTrue(self.ctrl.engine.finished, f"{label}: did not complete guided mission")
                    self.assertEqual(self.ctrl.engine.outcome, "completed", f"{label}: unexpected outcome {self.ctrl.engine.outcome}")

        # Switching from paused PILOT into SCRIPTED on a live session resumes running automatically,
        # and live interactive Guided mode (auto_decision=False) does not freeze at mission_deadline_s=120 s.
        status, _ = self._post(
            "/api/control",
            {"action": "set_start_location", "x": -514.43, "y": -472.13, "z": 22.0, "surface_pick": True},
        )
        self.assertEqual(status, 200)
        status, _ = self._post("/api/control", {"action": "start_session", "mode": "PILOT"})
        self.assertEqual(status, 200)
        self._post("/api/control", {"action": "pause"})
        status, switched = self._post("/api/control", {"action": "set_mode", "mode": "SCRIPTED"})
        self.assertEqual(status, 200)
        self.assertTrue(switched["running"])
        self._post("/api/control", {"action": "pause"})
        status, _ = self._post("/api/control", {"action": "set_waypoints", "waypoints": [[100.0, 100.0, 95.0]]})
        self.assertEqual(status, 200)
        with self.ctrl.lock:
            self.ctrl.engine.controller.set_mode("SCRIPTED")
            # Advance synthetic clock just past 120 s deadline in live interactive mode (auto_decision=False)
            self.ctrl.engine.backend.get_ground_truth().time_s = 121.0
            self.ctrl.engine.controller.last_c2_rx_time_s = 121.0
            self.ctrl.engine.step()
            self.assertFalse(
                self.ctrl.engine.finished,
                "Interactive live Guided flight should not auto-freeze at benchmark mission_deadline_s",
            )

    def test_live_guided_airborne_imagery_completes_after_benchmark_deadline(self) -> None:
        # Regression: in live interactive sessions (auto_decision=False), testing several
        # attacks can push mission time past 120 s before the drone reaches the refinery.
        # Airborne imagery exposure must still accumulate 0 -> 5 s and complete the mission.
        status, _ = self._post(
            "/api/control",
            {"action": "set_start_location", "x": -477.74, "y": -481.79, "z": 22.0, "surface_pick": True},
        )
        self.assertEqual(status, 200)
        status, _ = self._post("/api/control", {"action": "start_session", "mode": "PILOT"})
        self.assertEqual(status, 200)
        status, _ = self._post("/api/control", {"action": "set_mode", "mode": "SCRIPTED"})
        self.assertEqual(status, 200)
        self._post("/api/control", {"action": "pause"})

        with self.ctrl.lock:
            for _ in range(100):  # 10 s
                self.ctrl.engine.step()

        for cmd in ("DIVERT", "HOVER"):
            atk = {
                "attack_type": "unauthorized_cmd",
                "duration_s": 50.0,
                "unauth_command": cmd,
                "target_requires_auth": False,
            }
            self._post("/api/attack", {"action": "configure", **atk})
            _, arm = self._post("/api/attack", {"action": "authorize_arm", **atk})
            self.assertTrue(arm["ok"], arm.get("reason"))
            _, go = self._post("/api/attack", {"action": "launch"})
            self.assertTrue(go["ok"], go.get("reason"))
            self._post("/api/control", {"action": "pause"})
            with self.ctrl.lock:
                for _ in range(520):  # 52 s each -> pushes t > 114 s well away from refinery
                    self.ctrl.engine.step()

        with self.ctrl.lock:
            max_exposure = 0.0
            while not self.ctrl.engine.finished and self.ctrl.engine.backend.get_ground_truth().time_s < 240.0:
                self.ctrl.engine.step()
                max_exposure = max(max_exposure, self.ctrl.engine.controller.hover_timer_s)
            t_end = self.ctrl.engine.backend.get_ground_truth().time_s
            self.assertGreater(t_end, self.ctrl.engine.cfg.safety.mission_deadline_s)
            self.assertGreaterEqual(max_exposure, self.ctrl.engine.cfg.site.mission_hover_duration - 1e-6)
            self.assertTrue(self.ctrl.engine.finished)
            self.assertEqual(self.ctrl.engine.outcome, "completed")
            self.assertIsNotNone(self.ctrl.engine.photo_capture)


if __name__ == "__main__":
    unittest.main()
