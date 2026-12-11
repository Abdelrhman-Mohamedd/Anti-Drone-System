"""Real-time live runner integrating PhoneTransport -> PhonePilot -> AERIS SimulationEngine.

Features:
- Real-time wall-clock pacing (dt = 0.04 s = 25 Hz default, matching AERIS interactive flight)
  plus fast deterministic mode (`realtime=False`) for tests & CI.
- Pure in-memory `phone_sensors` channel + Act 1 Replay hook; reuses AERIS's existing
  `unauthorized_cmd`, `MonitoringModule`, `CounterUAVDecisionModule`, and `SafetyAndEvaluationModule`.
- Sends `DISPLAY_FRAME` back to the phone at 10 Hz.
- Writes a complete JSONL run log (`simulated: true`) and optionally publishes live JSON
  state frames over a local WebSocket for the 3D viewer.
- Supports clean act reset (`reset_act()` or `BTN_RESET_ACT` from the phone).
"""

from __future__ import annotations

import json
import math
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from ..geography import to_geographic
from ..models import Vec3
from ..simulation import SimulationEngine
from .channel import PhoneSensorChannel, PhoneSensorReplayHook, PhoneSensorSample
from .demo_scenario import PhoneDemoSpec, build_phone_demo_spec
from .pilot import PhoneControlOutput, PhonePilot
from .protocol import (
    BTN_RESET_ACT,
    LINK_CONNECTED,
    LINK_DISCONNECTED,
    LINK_STALE,
    DisplayFrame,
    SensorFrame,
)
from .showcase import ShowcaseController, ShowcaseState
from .transports.base import PhoneTransport
from .transports.ws_rfc6455 import (
    OPCODE_CLOSE,
    OPCODE_PING,
    OPCODE_PONG,
    OPCODE_TEXT,
    encode_ws_frame,
    read_ws_frame,
    server_handshake,
)


class ViewerLivePublisher:
    """Optional loopback-only WebSocket broadcaster publishing JSON state records to the 3D viewer."""

    def __init__(self, host: str = "127.0.0.1", port: int = 8767) -> None:
        self.host = host
        self.port = port
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._srv: Optional[socket.socket] = None
        self._clients: List[socket.socket] = []
        self._thread: Optional[threading.Thread] = None
        self._bound_port = port

    @property
    def bound_port(self) -> int:
        return self._bound_port

    def start(self) -> None:
        self._stop_event.clear()
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(4)
        srv.settimeout(0.25)
        self._bound_port = srv.getsockname()[1]
        self._srv = srv
        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        with self._lock:
            for c in list(self._clients):
                try:
                    c.sendall(encode_ws_frame(b"", opcode=OPCODE_CLOSE))
                    c.close()
                except OSError:
                    pass
            self._clients.clear()
            if self._srv is not None:
                try:
                    self._srv.close()
                except OSError:
                    pass
                self._srv = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _accept_loop(self) -> None:
        while not self._stop_event.is_set():
            srv = self._srv
            if srv is None:
                break
            try:
                conn, _addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                conn.settimeout(1.0)
                server_handshake(conn)
                conn.settimeout(0.2)
                with self._lock:
                    self._clients.append(conn)
            except (OSError, ConnectionError, ValueError):
                try:
                    conn.close()
                except OSError:
                    pass

    def publish(self, record: Dict[str, Any]) -> None:
        data = encode_ws_frame(json.dumps(record, separators=(",", ":")).encode("utf-8"), opcode=OPCODE_TEXT)
        dead: List[socket.socket] = []
        with self._lock:
            for c in self._clients:
                try:
                    c.sendall(data)
                except OSError:
                    dead.append(c)
            for c in dead:
                self._clients.remove(c)
                try:
                    c.close()
                except OSError:
                    pass


@dataclass
class PhoneActResult:
    """Summary returned at the end of a phone-driven act."""

    act: str
    seed: int
    transport: str
    outcome: str
    safe_disruption: bool
    safety_breach: bool
    safety_reasons: List[str]
    duration_s: float
    events: List[Dict[str, Any]]
    alerts: List[Dict[str, Any]]
    log_path: Optional[Path]
    steps: int
    display_frames_sent: int
    wall_elapsed_s: float
    simulated: bool = True

    def event_types(self) -> List[str]:
        return [e["event_type"] for e in self.events]

    def alert_codes(self) -> List[str]:
        return [a["code"] for a in self.alerts]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "simulated": True,
            "act": self.act,
            "seed": self.seed,
            "transport": self.transport,
            "outcome": self.outcome,
            "safe_disruption": self.safe_disruption,
            "safety_breach": self.safety_breach,
            "safety_reasons": list(self.safety_reasons),
            "duration_s": round(self.duration_s, 3),
            "event_chain": self.event_types(),
            "alert_codes": sorted(set(self.alert_codes())),
            "steps": self.steps,
            "display_frames_sent": self.display_frames_sent,
            "wall_elapsed_s": round(self.wall_elapsed_s, 3),
            "log_path": str(self.log_path) if self.log_path is not None else None,
        }


class PhoneLiveRunner:
    """Orchestrates one live Phone-as-UAV showcase act end-to-end."""

    def __init__(
        self,
        *,
        transport: PhoneTransport,
        act: str = "replay",
        seed: int = 1000,
        dt: float = 0.04,
        realtime: bool = True,
        display_hz: float = 10.0,
        log_path: Optional[Path] = None,
        viewer_publisher: Optional[ViewerLivePublisher] = None,
        on_state: Optional[Callable[[Dict[str, Any]], None]] = None,
        spec: Optional[PhoneDemoSpec] = None,
    ) -> None:
        self.transport = transport
        self.spec = spec or build_phone_demo_spec(act, seed=seed, dt=dt)
        self.act = self.spec.act
        self.seed = self.spec.config.seed
        self.dt = self.spec.config.dt
        self.realtime = realtime
        self.display_period_s = 1.0 / max(1.0, float(display_hz))
        self.log_path = Path(log_path) if log_path is not None else None
        self.viewer_publisher = viewer_publisher
        self.on_state = on_state

        self.replay_hook = (
            PhoneSensorReplayHook(
                record_start_s=self.spec.replay_record_start_s,
                record_end_s=self.spec.replay_record_end_s,
                fallback_window_s=self.spec.config.attack.replay_window_s,
            )
            if self.act == "replay"
            else None
        )
        self.channel = PhoneSensorChannel(replay_hook=self.replay_hook)
        self.pilot = PhonePilot()
        self.showcase = ShowcaseController(
            act=self.act,
            target_pos=Vec3(*self.spec.config.site.target_waypoint),
            record_start_s=self.spec.replay_record_start_s,
            record_end_s=self.spec.replay_record_end_s,
        )
        self.engine = SimulationEngine(self.spec.config, auto_decision=True)
        self._display_seq = 0
        self._last_display_t = -1e9
        self._logged_event_count = 0
        self._logged_alert_count = 0
        self._stop_requested = False
        self._last_showcase: Optional[ShowcaseState] = None
        self._last_control: PhoneControlOutput = PhoneControlOutput()
        self._setup_engine()

    def _setup_engine(self) -> None:
        self.engine.reset(
            self.spec.config,
            auto_decision=True,
            scenario_label=f"phone_live_{self.act}",
            pilot_mode=True,
        )
        self.engine.controller.last_yaw_deg = self.spec.initial_yaw_deg
        self.channel.reset()
        self.pilot.reset()
        self._display_seq = 0
        self._last_display_t = -1e9
        self._logged_event_count = 0
        self._logged_alert_count = 0

    def request_stop(self) -> None:
        self._stop_requested = True

    def reset_act(self) -> None:
        """Reset simulation, replay buffer, and pilot calibration for a fresh stage take."""
        self._setup_engine()

    def _check_act_end(self, now_s: float) -> bool:
        """Determine when the showcase act has cleanly reached an end state."""
        ctrl = self.engine.controller
        pos = self.engine.backend.get_ground_truth().position
        if ctrl.completion_time_s is not None:
            return True
        if self.engine.safety.safety_breach:
            return True
        if now_s >= self.spec.max_duration_s:
            return True
        # Clean early completion once diversion/interruption has clearly occurred
        tl = self.engine.decision.timeline
        if tl.attack_start_s is not None and (now_s - tl.attack_start_s) >= 18.0:
            if self.act == "replay" and self.engine.safety.max_path_deviation_m >= self.spec.config.safety.divert_threshold_m:
                return True
            if self.act == "unauth_off" and self.engine.safety.max_path_deviation_m >= self.spec.config.safety.divert_threshold_m:
                return True
        # Also stop cleanly if RTH returned home after phone stream failsafe
        if ctrl.flight_mode == "CONTINGENCY_RTH":
            sx, sy, _ = self.spec.config.site.default_start
            if (pos.x - sx) ** 2 + (pos.y - sy) ** 2 <= 25.0 and now_s > 6.0:
                return True
        return False

    def _build_display_frame(
        self,
        now_s: float,
        snap: Any,
        showcase: ShowcaseState,
        accepted_vel: Vec3,
        equiv_tilt_pr: Tuple[float, float],
    ) -> DisplayFrame:
        self._display_seq += 1
        perceived = self.channel.last_perceived
        if perceived is not None:
            p_acc = perceived.accel_xyz
            p_gyro = perceived.gyro_xyz
            p_euler = perceived.euler_deg()
        else:
            p_acc = (0.0, 0.0, 9.81)
            p_gyro = (0.0, 0.0, 0.0)
            p_euler = (0.0, 0.0, 0.0)

        lon, lat = to_geographic(
            snap.p_reported.x,
            snap.p_reported.y,
            world_id=self.spec.config.site.world_id,
        )
        t_stats = self.transport.stats()
        if not t_stats.connected:
            link_code = LINK_DISCONNECTED
        elif self._last_control.stream_stale or self._last_control.link_lost:
            link_code = LINK_STALE
        else:
            link_code = LINK_CONNECTED

        delta_s = self.replay_hook.delta_s if (self.replay_hook is not None and self.replay_hook.active) else 0.0

        return DisplayFrame(
            seq=self._display_seq,
            sim_t_ms=max(0, int(round(now_s * 1000.0))),
            perceived_accel_xyz=p_acc,
            perceived_gyro_xyz=p_gyro,
            perceived_euler_deg=p_euler,
            perceived_cmd_vel_xyz=(accepted_vel.x, accepted_vel.y, accepted_vel.z),
            perceived_cmd_tilt_pr_deg=equiv_tilt_pr,
            sim_gnss_lat_lon_alt=(lat, lon, snap.p_reported.z),
            arrow_bearing_deg=showcase.arrow_bearing_deg,
            delta_s=delta_s,
            link_state=link_code,
            defense_state=showcase.defense_state_code,
            act_code=showcase.act_code,
            banner_flags=showcase.banner_flags,
            instruction_code=showcase.instruction_code,
            outcome_code=showcase.outcome_code,
            safety_code=showcase.safety_code,
        )

    def _emit_log_line(self, fh: Any, payload: Dict[str, Any]) -> None:
        if fh is not None:
            fh.write(json.dumps(payload, separators=(",", ":")) + "\n")

    def run(self, *, max_steps: Optional[int] = None) -> PhoneActResult:
        """Execute the full live act until outcome/deadline or stop request."""
        self._stop_requested = False
        self.transport.start()
        if self.viewer_publisher is not None:
            self.viewer_publisher.start()

        log_fh = None
        if self.log_path is not None:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            log_fh = self.log_path.open("w", encoding="utf-8")
            self._emit_log_line(
                log_fh,
                {
                    "record_type": "header",
                    "simulated": True,
                    "schema_note": "AERIS phone_live JSONL (demo scenario — not quantitative benchmark)",
                    "act": self.act,
                    "seed": self.seed,
                    "transport": self.transport.name,
                    "dt": self.dt,
                    "config": self.spec.config.to_dict(),
                },
            )

        wall_start = time.monotonic()
        next_deadline = wall_start
        steps = 0
        display_sent = 0
        step_cap = max_steps if max_steps is not None else int(self.spec.max_duration_s / self.dt) + 25

        try:
            while not self._stop_requested and not self.engine.finished and steps < step_cap:
                now_s = self.engine.backend.get_ground_truth().time_s

                # 1. Poll plain transport for latest RAW sensor frame (drain burst to freshest)
                latest_frame: Optional[SensorFrame] = None
                while True:
                    nxt = self.transport.poll_sensor(now_s)
                    if nxt is None:
                        break
                    latest_frame = nxt

                raw_buttons: Optional[int] = latest_frame.button_flags if latest_frame is not None else None
                if raw_buttons is not None and (raw_buttons & BTN_RESET_ACT):
                    self.reset_act()
                    continue

                # 2. Synchronize Act 1 in-memory `phone_sensors` replay hook with AERIS decision state
                if self.replay_hook is not None:
                    if self.engine.attack_sim.is_effect_window(now_s):
                        if not self.replay_hook.active:
                            self.replay_hook.activate(now_s)
                    elif self.replay_hook.active:
                        self.replay_hook.deactivate()

                # 3. Deliver RAW frame through `phone_sensors` channel -> PERCEIVED sample
                perceived_sample: Optional[PhoneSensorSample] = None
                seq_anom = False
                if latest_frame is not None:
                    raw_sample = PhoneSensorSample.from_frame(latest_frame, t_measured_s=now_s)
                    perceived_sample, seq_anom = self.channel.push(raw_sample, now_s=now_s)

                # 4. Run PhonePilot on PERCEIVED sample -> body-frame velocity/yaw setpoint
                ctrl_out = self.pilot.update(
                    sample=perceived_sample,
                    seq_anomaly=seq_anom,
                    now_s=now_s,
                    current_uav_yaw_deg=self.engine.controller.last_yaw_deg,
                    raw_button_flags=raw_buttons,
                )
                self._last_control = ctrl_out

                if ctrl_out.link_lost:
                    self.engine.controller.pilot_link_lost = True
                    self.engine.controller.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
                    self.engine.controller.pilot_yaw_rate_dps = 0.0
                else:
                    self.engine.controller.set_pilot_input(
                        ctrl_out.fwd_mps,
                        ctrl_out.right_mps,
                        ctrl_out.up_mps,
                        ctrl_out.yaw_rate_dps,
                        source_seq_anomaly=ctrl_out.source_seq_anomaly,
                        source_timestamp_s=ctrl_out.source_timestamp_s,
                    )

                # 5. Step unmodified AERIS closed-loop simulator (physics + safety + monitoring + decision)
                snap = self.engine.step()
                steps += 1
                step_t = snap.time_s

                # 6. Check end-of-act conditions and finalize cleanly if done
                if self._check_act_end(step_t):
                    self.engine._finalize(step_t)

                # 7. Compute accepted velocity & equivalent tilt for PERCEIVED command row
                accepted_vel = self.engine.controller.last_vel_cmd
                equiv_tilt = self.pilot.world_vel_to_equivalent_tilt(
                    accepted_vel,
                    self.engine.controller.last_yaw_deg,
                )
                cmd_resp = self.engine.controller.last_command_response or {}
                unauth_rejected = cmd_resp.get("status") == "REJECTED"
                unauth_accepted = cmd_resp.get("status") == "ACCEPTED"
                delta_s = (
                    self.replay_hook.delta_s
                    if (self.replay_hook is not None and self.replay_hook.active)
                    else 0.0
                )

                showcase_state = self.showcase.evaluate(
                    time_s=step_t,
                    uav_pos=snap.p_reference,
                    uav_heading_deg=self.engine.controller.last_yaw_deg,
                    armed=self.pilot.armed,
                    stream_stale=ctrl_out.stream_stale or ctrl_out.link_lost,
                    threat_detected=self.engine.decision.threat_detected,
                    gate_state=self.engine.decision.gate_state,
                    attack_active=snap.attack_active,
                    effect_confirmed=self.engine.decision.timeline.effect_observed_s is not None,
                    finished=self.engine.finished,
                    outcome=self.engine.outcome,
                    safety_breach=self.engine.safety.safety_breach,
                    delta_s=delta_s,
                    accepted_vel_xyz=(accepted_vel.x, accepted_vel.y, accepted_vel.z),
                    equiv_tilt_pr_deg=equiv_tilt,
                    unauth_rejected=unauth_rejected,
                    unauth_accepted=unauth_accepted,
                )
                self._last_showcase = showcase_state

                # 8. Send DISPLAY_FRAME back to phone at ~10 Hz (and always on final tick)
                if (step_t - self._last_display_t + 1e-9 >= self.display_period_s) or self.engine.finished:
                    self._last_display_t = step_t
                    disp = self._build_display_frame(step_t, snap, showcase_state, accepted_vel, equiv_tilt)
                    if self.transport.send_display(disp):
                        display_sent += 1

                # 9. Emit JSONL state + new events/alerts + live viewer push
                t_stats = self.transport.stats()
                state_record: Dict[str, Any] = {
                    "record_type": "state",
                    "simulated": True,
                    "telemetry": snap.to_dict(),
                    "raw_phone": self.channel.last_raw.to_dict() if self.channel.last_raw is not None else None,
                    "perceived_phone": (
                        self.channel.last_perceived.to_dict() if self.channel.last_perceived is not None else None
                    ),
                    "perceived_cmd": {
                        "vel_world_mps": accepted_vel.to_list(),
                        "equiv_tilt_pr_deg": [round(equiv_tilt[0], 2), round(equiv_tilt[1], 2)],
                        "unauth_accepted": unauth_accepted,
                        "unauth_rejected": unauth_rejected,
                    },
                    "showcase": showcase_state.to_dict(),
                    "transport": t_stats.to_dict(),
                }
                self._emit_log_line(log_fh, state_record)
                if self.viewer_publisher is not None:
                    self.viewer_publisher.publish(state_record)
                if self.on_state is not None:
                    self.on_state(state_record)

                new_events = self.engine.bus.events[self._logged_event_count:]
                for ev in new_events:
                    self._emit_log_line(log_fh, {"record_type": "event", "simulated": True, **ev.to_dict()})
                self._logged_event_count = len(self.engine.bus.events)

                new_alerts = self.engine.bus.alerts[self._logged_alert_count:]
                for al in new_alerts:
                    self._emit_log_line(log_fh, {"record_type": "alert", "simulated": True, **al.to_dict()})
                self._logged_alert_count = len(self.engine.bus.alerts)

                # 10. Real-time wall-clock pacing (1 sim second = 1 wall second)
                if self.realtime:
                    next_deadline += self.dt
                    sleep_for = next_deadline - time.monotonic()
                    if sleep_for > 0.0:
                        time.sleep(sleep_for)
                    elif sleep_for < -0.5:
                        next_deadline = time.monotonic()

            if not self.engine.finished:
                self.engine._finalize(self.engine.backend.get_ground_truth().time_s)
                for ev in self.engine.bus.events[self._logged_event_count:]:
                    self._emit_log_line(log_fh, {"record_type": "event", "simulated": True, **ev.to_dict()})

            wall_elapsed = time.monotonic() - wall_start
            events_list = [e.to_dict() for e in self.engine.bus.events]
            alerts_list = [a.to_dict() for a in self.engine.bus.alerts]
            result = PhoneActResult(
                act=self.act,
                seed=self.seed,
                transport=self.transport.name,
                outcome=self.engine.outcome or "delayed",
                safe_disruption=bool(self.engine.success),
                safety_breach=bool(self.engine.safety.safety_breach),
                safety_reasons=list(self.engine.safety.safety_reasons),
                duration_s=self.engine.backend.get_ground_truth().time_s,
                events=events_list,
                alerts=alerts_list,
                log_path=self.log_path,
                steps=steps,
                display_frames_sent=display_sent,
                wall_elapsed_s=wall_elapsed,
            )
            self._emit_log_line(log_fh, {"record_type": "summary", **result.to_dict()})
            return result
        finally:
            if log_fh is not None:
                log_fh.close()
            if self.viewer_publisher is not None:
                self.viewer_publisher.stop()
            self.transport.stop()
