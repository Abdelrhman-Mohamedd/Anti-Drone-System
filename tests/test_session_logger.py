"""Tests for the comprehensive per-session black-box flight & CPS logger."""

from __future__ import annotations

import json
import tempfile
import threading
import unittest
from pathlib import Path
from urllib.request import ProxyHandler, build_opener

from anti_drone.config import AttackConfig, ScenarioConfig
from anti_drone.logger import SimulationSessionLogger
from anti_drone.simulation import SimulationEngine
from anti_drone.web.server import create_server


class TestSessionLogger(unittest.TestCase):
    def test_blackbox_logger_captures_every_subsystem_event_alert_and_stop_reason(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            log_dir = Path(tmp) / "logs"
            logger = SimulationSessionLogger(log_dir)
            try:
                cfg = ScenarioConfig(
                    seed=42,
                    attack=AttackConfig(
                        attack_type="gnss_spoofing",
                        start_time_s=6.0,
                        duration_s=12.0,
                        spoof_bias_xyz=(45.0, -35.0, 0.0),
                        spoof_mode="ramp",
                        spoof_ramp_s=5.0,
                    ),
                )
                eng = SimulationEngine(cfg, auto_decision=True, session_logger=logger)
                summary = eng.run_to_completion()

                text_log = logger.read_text_log()
                jsonl_raw = logger.read_jsonl_log()
                self.assertTrue(text_log)
                self.assertTrue(jsonl_raw)

                records = [json.loads(line) for line in jsonl_raw.splitlines() if line.strip()]
                types = [r["record_type"] for r in records]
                self.assertEqual(types[0], "session_start")
                self.assertIn("tick", types)
                self.assertIn("event", types)
                self.assertIn("alert", types)
                self.assertEqual(types[-1], "session_end")

                tick_records = [r for r in records if r["record_type"] == "tick"]
                self.assertGreater(len(tick_records), 50)
                sample_tick = next(r for r in tick_records if r["sensors"]["gnss"] is not None)
                for section in (
                    "truth",
                    "sensors",
                    "ekf",
                    "rf",
                    "c2",
                    "controller",
                    "attack",
                    "tracker",
                    "monitoring",
                    "safety",
                    "decision",
                    "engine",
                ):
                    self.assertIn(section, sample_tick)
                self.assertIn("battery_soc", sample_tick["truth"])
                self.assertIn("pos_nis", sample_tick["ekf"]["diagnostics"])
                self.assertIn("c2_snr_db", sample_tick["rf"])
                self.assertIn("radar_quality", sample_tick["tracker"])
                self.assertIn("spoof_pos_bias", sample_tick["attack"])
                self.assertIn("spoof_vel_bias", sample_tick["attack"])

                # Human-readable log includes transitions, events, alerts, telemetry, and stop reason
                self.assertIn("ATTACK STARTED", text_log)
                self.assertIn("ATTACK ENDED", text_log)
                self.assertIn("TELEM", text_log)
                self.assertIn("EVENT", text_log)
                self.assertIn("ALERT", text_log)
                self.assertIn("SESSION_END", text_log)
                self.assertEqual(records[-1]["outcome"], summary.outcome)
                self.assertIsNotNone(records[-1]["stop_reason"])

                meta = logger.get_metadata()
                self.assertTrue(meta["enabled"])
                self.assertEqual(meta["ticks_logged"], len(tick_records))
                self.assertGreater(meta["events_logged"], 0)
                self.assertGreater(meta["alerts_logged"], 0)
            finally:
                logger.close()

    def test_web_server_exports_session_logs_redacts_secrets_and_closes_cleanly(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            server, ctrl = create_server(
                host="127.0.0.1",
                port=0,
                results_dir=Path(tmp),
                start_live_pilot=True,
                lan_enabled=True,
            )
            port = server.server_address[1]
            thread = threading.Thread(target=server.serve_forever, daemon=True)
            thread.start()
            try:
                # Start guided flight, arm & launch a short DoS attack, step, and verify exports
                ctrl.handle_control({"action": "start_session", "mode": "SCRIPTED"})
                ctrl.handle_control({"action": "pause"})
                ctrl.handle_attack(
                    {"action": "authorize_arm", "attack_type": "comms_dos", "dos_blackout": True, "duration_s": 5.0}
                )
                ctrl.handle_attack({"action": "launch", "attack_type": "comms_dos", "dos_blackout": True, "duration_s": 5.0})
                ctrl.logger.log_action("test", "auth_check", {"token": "super-secret-token-123"}, ok=True)
                for _ in range(15):
                    with ctrl.lock:
                        ctrl.engine.step()

                opener = build_opener(ProxyHandler({}))
                with opener.open(f"http://127.0.0.1:{port}/api/export/log", timeout=5) as resp:
                    self.assertEqual(resp.status, 200)
                    log_txt = resp.read().decode("utf-8")
                self.assertIn("control:start_session", log_txt)
                self.assertIn("attack:launch", log_txt)
                self.assertIn("<redacted>", log_txt)
                self.assertNotIn("super-secret-token-123", log_txt)

                with opener.open(f"http://127.0.0.1:{port}/api/export/blackbox.jsonl", timeout=5) as resp:
                    self.assertEqual(resp.status, 200)
                    lines = [json.loads(line) for line in resp.read().decode("utf-8").splitlines() if line.strip()]
                self.assertGreaterEqual(sum(1 for r in lines if r["record_type"] == "tick"), 15)
                self.assertTrue(any(r["record_type"] == "api_action" and r["action"] == "attack:launch" for r in lines))

                state = ctrl.get_state()
                self.assertIsNotNone(state["logging"])
                self.assertTrue(state["logging"]["enabled"])
                self.assertGreaterEqual(state["logging"]["ticks_logged"], 15)
            finally:
                server.shutdown()
                ctrl.shutdown()
                server.server_close()
                thread.join(timeout=2)


if __name__ == "__main__":
    unittest.main()
