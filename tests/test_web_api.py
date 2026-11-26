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


if __name__ == "__main__":
    unittest.main()
