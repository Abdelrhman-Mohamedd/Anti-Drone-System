"""Offline local HTTP server and background 25 Hz game/simulation loop for the 3-tab 3D GUI."""

from __future__ import annotations

import copy
import csv
import io
import json
import mimetypes
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse

from ..config import ScenarioConfig
from ..experiments import run_monte_carlo_suite
from ..simulation import SimulationEngine

STATIC_DIR = Path(__file__).resolve().parent / "static"


class SimulationControllerState:
    """Thread-safe holder for live interactive game flight and batch evaluations."""

    def __init__(self, results_dir: Path | None = None, start_live_pilot: bool = False) -> None:
        self.lock = threading.RLock()
        self.results_dir = results_dir or Path("results")
        cfg = ScenarioConfig(dt=0.04 if start_live_pilot else 0.1)
        self.engine = SimulationEngine(cfg, auto_decision=not start_live_pilot)
        if start_live_pilot:
            self.engine.reset(cfg, auto_decision=False, pilot_mode=True)
        self.running: bool = start_live_pilot
        self.sim_speed: float = 1.0
        self.last_eval: Optional[Dict[str, Any]] = None
        summary_file = self.results_dir / "summary.json"
        if summary_file.exists():
            try:
                loaded = json.loads(summary_file.read_text(encoding="utf-8"))
                if isinstance(loaded, dict) and "summary" in loaded:
                    self.last_eval = loaded
            except Exception:
                self.last_eval = None
        self.run_history: List[Dict[str, Any]] = []
        self._recorded_current_finish: bool = False
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def shutdown(self) -> None:
        self._stop_event.set()
        self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            with self.lock:
                dt_sleep = self.engine.cfg.dt
                if self.running and not self.engine.finished:
                    steps = max(1, int(round(self.sim_speed)))
                    for _ in range(steps):
                        if not self.engine.finished:
                            self.engine.step()
                    if self.engine.finished:
                        self.running = False
                        self._record_finished_run_locked()
            time.sleep(max(0.02, min(0.1, dt_sleep)))

    def _record_finished_run_locked(self) -> None:
        if self._recorded_current_finish or not self.engine.finished:
            return
        self._recorded_current_finish = True
        summary = self.engine.run_to_completion().to_dict()
        self.run_history.insert(0, summary)
        self.run_history = self.run_history[:40]

    def get_state(self) -> Dict[str, Any]:
        with self.lock:
            state = self.engine.get_live_state()
            state["running"] = self.running
            state["sim_speed"] = self.sim_speed
            state["pilot_session"] = self.engine.controller.pilot_session
            state["run_history"] = self.run_history[:15]
            state["last_eval_summary"] = self.last_eval["summary"] if self.last_eval else None
            return state

    def handle_control(self, body: Dict[str, Any]) -> Dict[str, Any]:
        action = str(body.get("action", ""))
        with self.lock:
            if action == "play":
                if self.engine.finished:
                    is_pilot = self.engine.controller.pilot_session
                    self.engine.reset(self.engine.cfg, auto_decision=not is_pilot, pilot_mode=is_pilot)
                    self._recorded_current_finish = False
                self.running = True
            elif action == "pause":
                self.running = False
            elif action == "step":
                self.running = False
                if not self.engine.finished:
                    self.engine.step()
                    if self.engine.finished:
                        self._record_finished_run_locked()
            elif action == "reset":
                is_pilot = bool(body.get("pilot_mode", self.engine.controller.pilot_session))
                self._recorded_current_finish = False
                self.engine.cfg.dt = 0.04 if is_pilot else 0.1
                self.engine.reset(self.engine.cfg, auto_decision=not is_pilot, pilot_mode=is_pilot)
                self.running = is_pilot
            elif action == "set_speed":
                self.sim_speed = max(0.5, min(5.0, float(body.get("sim_speed", 1.0))))
            elif action == "set_seed":
                is_pilot = self.engine.controller.pilot_session
                self._recorded_current_finish = False
                self.engine.cfg.seed = int(body.get("seed", 42))
                self.engine.reset(self.engine.cfg, auto_decision=not is_pilot, pilot_mode=is_pilot)
                self.running = is_pilot
            elif action == "set_scenario":
                # Resetting benchmark scenario preset (used on Tab 1 Scripted preset selector & tests)
                self.running = False
                self._recorded_current_finish = False
                atk_type = str(body.get("attack_type", "none"))
                cfg = copy.deepcopy(self.engine.cfg)
                cfg.attack.attack_type = atk_type
                cfg.authorized_uav = bool(body.get("authorized_uav", atk_type == "benign_noisy"))
                if atk_type == "comms_dos":
                    cfg.attack.duration_s = 30.0
                elif atk_type == "unauthorized_cmd":
                    cfg.attack.duration_s = 45.0
                elif atk_type in ("gnss_spoofing", "replay"):
                    cfg.attack.duration_s = 115.0
                keep_pilot = bool(body.get("keep_pilot", False))
                cfg.dt = 0.04 if keep_pilot else 0.1
                self.engine.reset(cfg, auto_decision=not keep_pilot, pilot_mode=keep_pilot)
                if keep_pilot:
                    self.running = True
            elif action == "set_mode":
                mode = str(body.get("mode", "PILOT"))
                cur_pos = self.engine.backend.get_ground_truth().position
                self.engine.controller.set_mode(mode, current_pos=cur_pos)
                if mode == "PILOT":
                    self.engine.cfg.dt = 0.04
                    self.engine.auto_decision = False
                    self.engine.decision.auto_mode = False
                    self.engine.finished = False
                    self.running = True
                elif mode in ("SCRIPTED", "WAYPOINT"):
                    self.engine.cfg.dt = 0.1
                    self.engine.auto_decision = True
                    self.engine.decision.auto_mode = True
            elif action == "pilot_input":
                fwd = float(body.get("fwd", 0.0))
                right = float(body.get("right", 0.0))
                up = float(body.get("up", 0.0))
                yaw_rate = float(body.get("yaw_rate", 0.0))
                self.engine.controller.set_pilot_input(fwd, right, up, yaw_rate)
                if not self.running and (abs(fwd) > 0.01 or abs(right) > 0.01 or abs(up) > 0.01 or abs(yaw_rate) > 0.1):
                    self.engine.finished = False
                    self.running = True
            elif action == "takeoff":
                self.engine.controller.takeoff()
                self.engine.finished = False
                self.running = True
            elif action == "land":
                self.engine.controller.land()
                self.running = True
            elif action == "hold":
                self.engine.controller.hold()
            elif action == "abort_mission":
                self.engine.controller.set_mode("ABORTED")
                self.engine._finalize(self.engine.backend.get_ground_truth().time_s)
                self._record_finished_run_locked()
                self.running = False
            elif action == "manual_input":
                vx = float(body.get("vx", 0.0))
                vy = float(body.get("vy", 0.0))
                vz = float(body.get("vz", 0.0))
                yaw_rate = float(body.get("yaw_rate", 0.0))
                self.engine.controller.set_mode("MANUAL")
                self.engine.controller.set_manual_input(vx, vy, vz, yaw_rate)
            elif action == "set_waypoints":
                wps = body.get("waypoints", [])
                parsed: List[Tuple[float, float, float]] = [
                    (float(w[0]), float(w[1]), float(w[2])) for w in wps if len(w) >= 3
                ]
                if parsed:
                    self.engine.cfg.site.default_waypoints = parsed
                    self.engine.controller.set_waypoints(parsed)
                    self.engine.safety.reset(self.engine.cfg)
            return self.get_state()

    def handle_attack(self, body: Dict[str, Any]) -> Dict[str, Any]:
        """Configure, arm, launch, or stop cyberattacks LIVE in mid-flight without resetting!"""
        action = str(body.get("action", "configure"))
        with self.lock:
            t_now = self.engine.backend.get_ground_truth().time_s
            truth_pos = self.engine.backend.get_ground_truth().position
            atk = self.engine.cfg.attack

            # Always apply any inline attack config fields so Launch uses current UI settings!
            if "attack_type" in body:
                atk.attack_type = str(body["attack_type"])
                self.engine.scenario_label = "baseline" if atk.attack_type == "none" else atk.attack_type
            if "start_time_s" in body:
                atk.start_time_s = float(body["start_time_s"])
            if "duration_s" in body:
                atk.duration_s = float(body["duration_s"])
            if "spoof_bias_x" in body or "spoof_bias_y" in body:
                bx = float(body.get("spoof_bias_x", atk.spoof_bias_xyz[0]))
                by = float(body.get("spoof_bias_y", atk.spoof_bias_xyz[1]))
                bz = float(body.get("spoof_bias_z", atk.spoof_bias_xyz[2]))
                atk.spoof_bias_xyz = (bx, by, bz)
            if "spoof_mode" in body:
                atk.spoof_mode = str(body["spoof_mode"])
            if "dos_drop_rate" in body:
                atk.dos_drop_rate = max(0.0, min(1.0, float(body["dos_drop_rate"])))
            if "dos_latency_s" in body:
                atk.dos_latency_s = max(0.0, float(body["dos_latency_s"]))
            if "dos_blackout" in body:
                atk.dos_blackout = bool(body["dos_blackout"])
            if "replay_window_s" in body:
                atk.replay_window_s = max(1.0, float(body["replay_window_s"]))
            if "unauth_command" in body:
                atk.unauth_command = str(body["unauth_command"])
            if "target_requires_auth" in body:
                atk.target_requires_auth = bool(body["target_requires_auth"])
            if "auto_safety_abort" in body:
                atk.auto_safety_abort = bool(body["auto_safety_abort"])
            if "auto_decision" in body:
                self.engine.auto_decision = bool(body["auto_decision"])
                self.engine.decision.auto_mode = self.engine.auto_decision
            self.engine.attack_sim.atk = atk

            if action == "configure":
                return {"ok": True, "state": self.get_state()}

            if action == "authorize_arm":
                if self.engine.cfg.authorized_uav:
                    ok, reason = False, "Target is marked as an authorized UAV; counter-effect blocked"
                else:
                    ok, reason = True, "Authorized: live target locked within simulation engagement zone"
                self.engine.decision.timeline.threat_identified_s = (
                    self.engine.decision.timeline.threat_identified_s or t_now
                )
                self.engine.decision.timeline.auth_checked_s = t_now
                self.engine.decision.authorized = ok
                self.engine.decision.gate_state = "AUTHORIZED" if ok else "BLOCKED"
                if ok:
                    self.engine.attack_sim.arm()
                    self.engine.bus.record_event(
                        t_now, "PRE_INTERVENTION", "CounterUAVDecisionModule", "AUTH_SAFETY_PASSED", reason
                    )
                else:
                    self.engine.bus.record_event(
                        t_now, "PRE_INTERVENTION", "CounterUAVDecisionModule", "AUTH_SAFETY_BLOCKED", reason
                    )
                return {"ok": ok, "reason": reason, "state": self.get_state()}

            if action == "launch":
                if self.engine.cfg.authorized_uav:
                    return {
                        "ok": False,
                        "reason": "Target is marked as an authorized UAV; counter-effect blocked",
                        "state": self.get_state(),
                    }
                if atk.attack_type in ("none", "benign_noisy"):
                    atk.attack_type = "gnss_spoofing"
                    self.engine.scenario_label = "gnss_spoofing"
                self.engine.decision.authorized = True
                self.engine.decision.timeline.threat_identified_s = (
                    self.engine.decision.timeline.threat_identified_s or t_now
                )
                self.engine.decision.timeline.auth_checked_s = (
                    self.engine.decision.timeline.auth_checked_s or t_now
                )
                self.engine.decision.timeline.attack_start_s = t_now
                self.engine.decision.timeline.effect_observed_s = None
                self.engine.decision.gate_state = "ACTIVE"
                self.engine.attack_sim.launch(t_now)
                if not self.running:
                    self.engine.finished = False
                    self.running = True
                self.engine.bus.record_event(
                    t_now,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "EFFECT_LAUNCHED_LIVE",
                    f"Live {atk.attack_type} injected at t={t_now:.1f}s against moving UAV ({truth_pos.x:.0f},{truth_pos.y:.0f},{truth_pos.z:.0f})",
                )
                return {"ok": True, "state": self.get_state()}

            if action == "stop":
                self.engine.attack_sim.stop(t_now)
                self.engine.controller.clear_attack_latches_for_pilot(truth_pos)
                self.engine.decision.gate_state = "IDLE"
                self.engine.bus.record_event(
                    t_now,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "EFFECT_STOPPED_LIVE",
                    "Stopped cyber effect; live pilot C2 & GNSS restored",
                )
                return {"ok": True, "state": self.get_state()}

            return {"ok": True, "state": self.get_state()}

    def handle_evaluate(self, body: Dict[str, Any]) -> Dict[str, Any]:
        trials = max(2, min(100, int(body.get("trials_per_condition", 20))))
        base_seed = int(body.get("base_seed", 1000))
        res = run_monte_carlo_suite(
            trials_per_condition=trials,
            base_seed=base_seed,
            output_dir=self.results_dir,
        )
        with self.lock:
            self.last_eval = res
        return res

    def export_csv(self) -> str:
        with self.lock:
            rows = [t.to_dict() for t in self.engine.bus.telemetry_history]
        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow([
            "time_s", "ref_x", "ref_y", "ref_z", "rep_x", "rep_y", "rep_z",
            "e_k", "path_deviation", "flight_mode", "nav_status", "link_status",
            "link_health", "security_status", "attack_active", "protected_zone_intrusion", "safety_breach"
        ])
        for r in rows:
            writer.writerow([
                r["time_s"],
                r["p_reference"]["x"], r["p_reference"]["y"], r["p_reference"]["z"],
                r["p_reported"]["x"], r["p_reported"]["y"], r["p_reported"]["z"],
                r["e_k"], r["path_deviation"], r["flight_mode"], r["nav_status"],
                r["link_status"], r["link_health"], r["security_status"],
                r["attack_active"], r["protected_zone_intrusion"], r["safety_breach"],
            ])
        return buf.getvalue()


def _make_handler(ctrl: SimulationControllerState):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, payload: Any, status: int = HTTPStatus.OK) -> None:
            data = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _read_json(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8")) if raw else {}

        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path
            if path == "/api/state":
                self._send_json(ctrl.get_state())
                return
            if path == "/api/export/json":
                self._send_json(ctrl.get_state())
                return
            if path == "/api/export/csv":
                csv_data = ctrl.export_csv().encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", 'attachment; filename="telemetry_log.csv"')
                self.send_header("Content-Length", str(len(csv_data)))
                self.end_headers()
                self.wfile.write(csv_data)
                return
            if path.startswith("/api/charts/"):
                fname = Path(path).name
                chart_file = (ctrl.results_dir / "charts" / fname).resolve()
                charts_root = (ctrl.results_dir / "charts").resolve()
                if charts_root in chart_file.parents and chart_file.exists():
                    raw = chart_file.read_bytes()
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Content-Type", "image/svg+xml")
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                else:
                    self._send_json({"error": "Chart not generated yet"}, HTTPStatus.NOT_FOUND)
                return

            rel = "index.html" if path in ("/", "") else path.lstrip("/")
            target = (STATIC_DIR / rel).resolve()
            if STATIC_DIR.resolve() not in target.parents and target != STATIC_DIR.resolve():
                self._send_json({"error": "Forbidden"}, HTTPStatus.FORBIDDEN)
                return
            if not target.exists() or not target.is_file():
                self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)
                return
            mime, _ = mimetypes.guess_type(str(target))
            raw = target.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", mime or "application/octet-stream")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_POST(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path
            try:
                body = self._read_json()
            except Exception as exc:
                self._send_json({"error": f"Invalid JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
                return

            if path == "/api/control":
                self._send_json(ctrl.handle_control(body))
            elif path == "/api/attack":
                self._send_json(ctrl.handle_attack(body))
            elif path == "/api/evaluate":
                self._send_json(ctrl.handle_evaluate(body))
            else:
                self._send_json({"error": "Unknown endpoint"}, HTTPStatus.NOT_FOUND)

    return Handler


def create_server(
    host: str = "127.0.0.1",
    port: int = 8765,
    results_dir: Path | None = None,
    start_live_pilot: bool = False,
) -> Tuple[ThreadingHTTPServer, SimulationControllerState]:
    ctrl = SimulationControllerState(results_dir=results_dir, start_live_pilot=start_live_pilot)
    server = ThreadingHTTPServer((host, port), _make_handler(ctrl))
    return server, ctrl


def run_server(host: str = "127.0.0.1", port: int = 8765) -> None:
    server, ctrl = create_server(host=host, port=port, start_live_pilot=True)
    print(f"CCY4301 Anti-Drone 3D Game & Console running at http://{host}:{port} [SIMULATION ONLY]")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctrl.shutdown()
        server.server_close()
