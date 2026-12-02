"""Integration tests for the offline 3-tab GUI HTTP server and REST API."""

import json
import tempfile
import threading
import unittest
import urllib.request
import re
from pathlib import Path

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
        self.assertEqual(eval_res["summary"]["scenarios"]["gnss_spoofing"]["mean_detection_decision_delay_s"], 0)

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


if __name__ == "__main__":
    unittest.main()
