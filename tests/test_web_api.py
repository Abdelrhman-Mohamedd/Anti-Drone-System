"""Integration tests for the offline 3-tab GUI HTTP server and REST API."""

import json
import tempfile
import threading
import unittest
import urllib.request
from pathlib import Path

from anti_drone.web.server import create_server


class TestWebAPI(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.server, self.ctrl = create_server(host="127.0.0.1", port=0, results_dir=Path(self._tmp.name))
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.ctrl.shutdown()
        self.server.shutdown()
        self.server.server_close()
        self._tmp.cleanup()

    def _get(self, path: str) -> tuple[int, bytes]:
        with urllib.request.urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=5) as resp:
            return resp.status, resp.read()

    def _post(self, path: str, payload: dict) -> tuple[int, dict]:
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}",
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=15) as resp:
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

        status, svg_bytes = self._get("/api/charts/outcome_metrics.svg")
        self.assertEqual(status, 200)
        self.assertIn(b"<svg", svg_bytes)

        status, csv_bytes = self._get("/api/export/csv")
        self.assertEqual(status, 200)
        self.assertIn(b"time_s,ref_x", csv_bytes)

    def test_live_pilot_mid_flight_tab2_attack_and_restore(self) -> None:
        # Switch to PILOT mode and feed live WASD input
        status, st = self._post("/api/control", {"action": "set_mode", "mode": "PILOT"})
        self.assertEqual(status, 200)
        self.assertTrue(st["pilot_session"])

        status, _ = self._post("/api/control", {"action": "pilot_input", "fwd": 8.0, "right": 0.0, "up": 0.0, "yaw_rate": 0.0})
        self.assertEqual(status, 200)
        for _ in range(15):
            self._post("/api/control", {"action": "step"})

        # Launch GNSS spoofing LIVE from Tab 2 with zero X bias (only Y bias) — should NOT reset drone!
        status, pre_state = self._get("/api/state")
        pre_time = json.loads(pre_state.decode("utf-8"))["latest"]["time_s"]
        self.assertGreater(pre_time, 0.3)

        status, launch_res = self._post(
            "/api/attack",
            {
                "action": "launch",
                "attack_type": "gnss_spoofing",
                "spoof_bias_x": 0.0,
                "spoof_bias_y": 40.0,
                "duration_s": 30.0,
            },
        )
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
