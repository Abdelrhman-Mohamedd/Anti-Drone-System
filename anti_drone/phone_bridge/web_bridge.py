"""Live Phone-as-UAV bridge embedded directly into AERIS's 3D WebGL 2 Web Server.

Shares `SimulationControllerState.engine` under `ctrl.lock` so the existing 3D
New York I-95 viewport, 2D/3D street map, ghost marker, Live Monitor timeline,
event log, and safety checks all reflect the physical phone flight in real time.

Compliance rules #1-#7:
- Transports remain plain data pipes; attacks stay purely in-memory on laptop.
- Never imported by `attacks.py`, `decision.py`, `monitoring.py`, `safety.py`,
  `controller.py`, or `physics.py`.
"""

from __future__ import annotations

import math
import time
from typing import Any, Callable, Dict, Optional

from ..geography import to_geographic
from ..models import Vec3
from .allowlist import DeviceAllowlist
from .channel import PhoneSensorChannel, PhoneSensorReplayHook, PhoneSensorSample
from .demo_scenario import VALID_ACTS, PhoneDemoSpec, build_phone_demo_spec
from .pilot import PhoneControlOutput, PhonePilot
from .protocol import (
    BTN_RESET_ACT,
    LINK_CONNECTED,
    LINK_DISCONNECTED,
    LINK_STALE,
    DisplayFrame,
    SensorFrame,
)
from .showcase import ShowcaseController, ShowcaseState, act_to_code
from .transports import (
    AutoPhoneTransport,
    BlePhoneTransport,
    EmulatorPhoneTransport,
    PhoneTransport,
    WebSocketPhoneTransport,
)


def create_phone_transport(
    *,
    transport_name: str,
    act: str,
    allowlist: DeviceAllowlist,
    ws_port: int = 8766,
) -> PhoneTransport:
    """Factory for the selected plain phone transport."""
    act_code = act_to_code(act)
    if transport_name == "emulator":
        return EmulatorPhoneTransport(act=act)
    if transport_name == "ws":
        return WebSocketPhoneTransport(
            host="127.0.0.1",
            port=ws_port,
            allowlist=allowlist,
            act_code=act_code,
        )
    if transport_name == "ble":
        return BlePhoneTransport(allowlist=allowlist, act_code=act_code)
    if transport_name == "auto":
        return AutoPhoneTransport(
            allowlist=allowlist,
            act_code=act_code,
            ws_host="127.0.0.1",
            ws_port=ws_port,
        )
    raise ValueError(f"Unknown phone transport: {transport_name!r}")


class PhoneWebBridge:
    """Drives AERIS `SimulationControllerState` from a live BLE/USB/Emulator phone."""

    def __init__(
        self,
        *,
        transport_name: str,
        act: str = "replay",
        seed: int = 1000,
        allowlist: Optional[DeviceAllowlist] = None,
        ws_port: int = 8766,
        display_hz: float = 10.0,
        transport_factory: Optional[Callable[[str], PhoneTransport]] = None,
    ) -> None:
        if act not in VALID_ACTS:
            raise ValueError(f"Unknown act {act!r}; choose from {VALID_ACTS}")
        self.transport_name = transport_name
        self.act = act
        self.seed = int(seed)
        self.allowlist = allowlist or DeviceAllowlist()
        self.ws_port = int(ws_port)
        self.display_period_s = 1.0 / max(1.0, float(display_hz))
        self._transport_factory = transport_factory

        self.transport: PhoneTransport = self._make_transport(act)
        self.live_session = transport_name != "emulator"
        self.wait_for_arm = self.live_session
        self.spec: PhoneDemoSpec = build_phone_demo_spec(
            act, seed=self.seed, dt=0.04, live_session=self.live_session
        )
        self.replay_hook: Optional[PhoneSensorReplayHook] = None
        self.channel = PhoneSensorChannel(replay_hook=None)
        self.pilot = PhonePilot()
        self.showcase = ShowcaseController(
            act=act,
            target_pos=Vec3(*self.spec.config.site.target_waypoint),
            record_start_s=self.spec.replay_record_start_s,
            record_end_s=self.spec.replay_record_end_s,
        )

        self._started = False
        self._ever_armed = False
        self._recorded_bank_s = 0.0
        self._attack_armed_by_proximity = False
        self._standby_ref_az: Optional[float] = None
        self._display_seq = 0
        self._last_display_mono = 0.0
        self._last_showcase: Optional[ShowcaseState] = None
        self._last_control = PhoneControlOutput()
        self._last_accepted_vel = Vec3()
        self._last_equiv_tilt = (0.0, 0.0)
        self._intended_pos = Vec3(*self.spec.config.site.default_start)
        self._last_raw_rel_pr = (0.0, 0.0)
        self._last_perc_rel_pr = (0.0, 0.0)

    def _make_transport(self, act: str) -> PhoneTransport:
        if self._transport_factory is not None:
            return self._transport_factory(act)
        return create_phone_transport(
            transport_name=self.transport_name,
            act=act,
            allowlist=self.allowlist,
            ws_port=self.ws_port,
        )

    def start(self, ctrl: Any) -> None:
        if not self._started:
            self.transport.start()
            self._started = True
        with ctrl.lock:
            self._apply_act_locked(ctrl, self.act, restart_transport=False)

    def stop(self) -> None:
        if self._started:
            self.transport.stop()
            self._started = False

    def set_act(self, ctrl: Any, act: str) -> Dict[str, Any]:
        if act not in VALID_ACTS:
            raise ValueError(f"Unknown act {act!r}; choose from {VALID_ACTS}")
        with ctrl.lock:
            # Emulator transport carries act-specific pose script; real BLE/WS stays connected!
            restart_tr = self.transport_name == "emulator"
            self._apply_act_locked(ctrl, act, restart_transport=restart_tr)
            return ctrl.get_state()

    def reset_act(self, ctrl: Any) -> Dict[str, Any]:
        with ctrl.lock:
            restart_tr = self.transport_name == "emulator"
            self._apply_act_locked(ctrl, self.act, restart_transport=restart_tr)
            return ctrl.get_state()

    def _apply_act_locked(self, ctrl: Any, act: str, *, restart_transport: bool) -> None:
        self.act = act
        if restart_transport:
            if self._started:
                self.transport.stop()
            self.transport = self._make_transport(act)
            self.transport.start()
            self._started = True
        elif hasattr(self.transport, "act_code"):
            setattr(self.transport, "act_code", act_to_code(act))

        self.spec = build_phone_demo_spec(
            act, seed=self.seed, dt=0.04, live_session=self.live_session
        )
        self.spec.config.attack.start_time_s = 9999.0
        self.replay_hook = (
            PhoneSensorReplayHook(
                record_start_s=self.spec.replay_record_start_s,
                record_end_s=self.spec.replay_record_end_s,
                fallback_window_s=self.spec.config.attack.replay_window_s,
            )
            if act == "replay"
            else None
        )
        self.channel = PhoneSensorChannel(replay_hook=self.replay_hook)
        self.pilot.reset()
        self.showcase = ShowcaseController(
            act=act,
            target_pos=Vec3(*self.spec.config.site.target_waypoint),
            record_start_s=self.spec.replay_record_start_s,
            record_end_s=self.spec.replay_record_end_s,
        )

        self._ever_armed = False
        self._recorded_bank_s = 0.0
        self._attack_armed_by_proximity = False
        self._standby_ref_az = None
        self._last_display_mono = 0.0
        self._last_control = PhoneControlOutput()
        self._last_accepted_vel = Vec3()
        self._last_equiv_tilt = (0.0, 0.0)
        self._intended_pos = Vec3(*self.spec.config.site.default_start)
        self._last_raw_rel_pr = (0.0, 0.0)
        self._last_perc_rel_pr = (0.0, 0.0)

        ctrl.engine.reset(
            self.spec.config,
            auto_decision=True,
            scenario_label=f"phone_live_{act}",
            pilot_mode=True,
        )
        ctrl.engine.controller.last_yaw_deg = self.spec.initial_yaw_deg
        ctrl.session_started = True
        ctrl.start_location_selected = True
        sx, sy, sz = self.spec.config.site.default_start
        lon, lat = to_geographic(sx, sy, world_id=self.spec.config.site.world_id)
        ctrl.start_location = {
            "x": round(sx, 4),
            "y": round(sy, 4),
            "z": round(sz, 4),
            "lat": round(lat, 8),
            "lon": round(lon, 8),
            "within_safety_envelope": True,
            "within_engagement_envelope": True,
        }
        ctrl._recorded_current_finish = False
        ctrl._armed_attack_snapshot = None
        ctrl._pilot_input_at = None
        # Hold engine paused in standby until user taps ARM (or immediately for emulator)
        ctrl.running = not self.wait_for_arm

    def _live_phone_heading_deg(self, ctrl: Any) -> float:
        raw = self.channel.last_raw
        if raw is None:
            return ctrl.engine.controller.last_yaw_deg
        raw_az, _, _ = raw.euler_deg()
        if self.pilot.armed:
            delta = ((raw_az - self.pilot.neutral_phone_heading_deg + 180.0) % 360.0) - 180.0
            return (self.pilot.neutral_uav_yaw_deg + delta) % 360.0
        if self._standby_ref_az is None:
            self._standby_ref_az = raw_az
        delta = ((raw_az - self._standby_ref_az + 180.0) % 360.0) - 180.0
        return (self.spec.initial_yaw_deg + delta) % 360.0

    def pre_step_locked(self, ctrl: Any) -> bool:
        """Called at 25 Hz inside SimulationControllerState._loop under ctrl.lock.

        Returns True if the engine should advance one simulation step on this tick.
        """
        now_s = ctrl.engine.backend.get_ground_truth().time_s
        latest_frame: Optional[SensorFrame] = None
        merged_buttons = 0
        while True:
            nxt = self.transport.poll_sensor(now_s)
            if nxt is None:
                break
            latest_frame = nxt
            merged_buttons |= nxt.button_flags

        raw_buttons: Optional[int] = merged_buttons if latest_frame is not None else None
        if raw_buttons is not None and (raw_buttons & BTN_RESET_ACT):
            self._apply_act_locked(ctrl, self.act, restart_transport=self.transport_name == "emulator")
            return False

        if ctrl.engine.finished:
            self._maybe_send_display(ctrl, force=False)
            return False

        # Standby before first ARM (keeps clock at 0.0 s while keeping arrow + DISPLAY live)
        if self.wait_for_arm and not self._ever_armed:
            if latest_frame is not None:
                raw_sample = PhoneSensorSample.from_frame(latest_frame, t_measured_s=0.0)
                self.channel.last_raw = raw_sample
                self.channel.last_perceived = raw_sample
                ctrl_out = self.pilot.update(
                    sample=raw_sample,
                    seq_anomaly=False,
                    now_s=0.0,
                    current_uav_yaw_deg=self.spec.initial_yaw_deg,
                    raw_button_flags=raw_buttons,
                )
                self._last_control = ctrl_out
                if self.pilot.armed:
                    self._ever_armed = True
                    ctrl.running = True
            if not self._ever_armed:
                ctrl.running = False
                self._update_showcase_and_display(ctrl, now_s=0.0)
                return False

        # Active flight: sync Act 1 replay hook
        if self.replay_hook is not None:
            if ctrl.engine.attack_sim.is_effect_window(now_s):
                if not self.replay_hook.active:
                    self.replay_hook.activate(now_s)
            elif self.replay_hook.active:
                self.replay_hook.deactivate()

        raw_sample_now: Optional[PhoneSensorSample] = None
        perceived_sample: Optional[PhoneSensorSample] = None
        seq_anom = False
        if latest_frame is not None:
            raw_sample_now = PhoneSensorSample.from_frame(latest_frame, t_measured_s=now_s)
            if self.pilot.armed:
                _, raw_rp, raw_rr = self.pilot.relative_orientation_deg(raw_sample_now)
                self._last_raw_rel_pr = (raw_rp, raw_rr)
                if self.replay_hook is not None and not self.replay_hook.active and raw_rr <= -10.0:
                    self.replay_hook.record_tagged_sample(raw_sample_now)
                    self._recorded_bank_s += self.spec.config.dt
            perceived_sample, seq_anom = self.channel.push(raw_sample_now, now_s=now_s)
            if self.pilot.armed and perceived_sample is not None:
                _, p_rp, p_rr = self.pilot.relative_orientation_deg(perceived_sample)
                self._last_perc_rel_pr = (p_rp, p_rr)

        ctrl_out = self.pilot.update(
            sample=perceived_sample,
            seq_anomaly=seq_anom,
            now_s=now_s,
            current_uav_yaw_deg=ctrl.engine.controller.last_yaw_deg,
            raw_button_flags=raw_buttons,
        )
        if self.pilot.armed:
            self._ever_armed = True
        self._last_control = ctrl_out

        # Keep AERIS's built-in 0.6 s keyboard heartbeat from clearing phone sticks
        ctrl._pilot_input_at = None

        if ctrl_out.link_lost:
            ctrl.engine.controller.pilot_link_lost = True
            ctrl.engine.controller.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
            ctrl.engine.controller.pilot_yaw_rate_dps = 0.0
        else:
            ctrl.engine.controller.set_pilot_input(
                ctrl_out.fwd_mps,
                ctrl_out.right_mps,
                ctrl_out.up_mps,
                ctrl_out.yaw_rate_dps,
                source_seq_anomaly=ctrl_out.source_seq_anomaly,
                source_timestamp_s=ctrl_out.source_timestamp_s,
            )

        return ctrl.running

    def post_step_locked(self, ctrl: Any) -> None:
        """Called immediately after `ctrl.engine.step()` under `ctrl.lock`."""
        snap = ctrl.engine.bus.latest()
        if snap is None:
            return
        step_t = snap.time_s
        dt = ctrl.engine.cfg.dt
        target_vec = Vec3(*self.spec.config.site.target_waypoint)
        dist_m = math.hypot(target_vec.x - snap.p_reference.x, target_vec.y - snap.p_reference.y)

        # Update "phone hand intended position" shadow tracker so the Web UI can display
        # where the user's hand is trying to steer vs where the hijacked/replayed UAV actually went!
        if not snap.attack_active:
            self._intended_pos = snap.p_reference
        else:
            raw_fwd = self.pilot.tilt_to_speed(self._last_raw_rel_pr[0]) if self.pilot.armed else 0.0
            raw_right = self.pilot.tilt_to_speed(self._last_raw_rel_pr[1]) if self.pilot.armed else 0.0
            yaw_rad = math.radians(self._live_phone_heading_deg(ctrl))
            cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
            vx_w = raw_fwd * cy + raw_right * sy
            vy_w = raw_fwd * sy - raw_right * cy
            self._intended_pos = Vec3(
                self._intended_pos.x + vx_w * dt,
                self._intended_pos.y + vy_w * dt,
                snap.p_reference.z,
            )

        # Action-driven attack trigger on proximity (+ bank recorded for Act 1)
        if not self._attack_armed_by_proximity and ctrl.engine.decision.threat_detected:
            ready = self.act != "replay" or self._recorded_bank_s >= 2.0 or dist_m <= 165.0
            if ready:
                self._attack_armed_by_proximity = True
                ctrl.engine.cfg.attack.start_time_s = step_t + 1.0

        # End-of-act completion check
        tl = ctrl.engine.decision.timeline
        done = False
        if ctrl.engine.controller.completion_time_s is not None:
            done = True
        elif ctrl.engine.safety.safety_breach:
            done = True
        elif step_t >= self.spec.max_duration_s:
            done = True
        elif tl.attack_start_s is not None and (step_t - tl.attack_start_s) >= 18.0:
            if self.act in ("replay", "unauth_off") and ctrl.engine.safety.max_path_deviation_m >= self.spec.config.safety.divert_threshold_m:
                done = True
        if done and not ctrl.engine.finished:
            ctrl.engine._finalize(step_t)
            ctrl.running = False
            ctrl._record_finished_run_locked()

        self._update_showcase_and_display(ctrl, now_s=step_t, force_display=ctrl.engine.finished)

    def _update_showcase_and_display(self, ctrl: Any, *, now_s: float, force_display: bool = False) -> None:
        snap = ctrl.engine.bus.latest()
        if snap is None:
            return
        accepted_vel = ctrl.engine.controller.last_vel_cmd
        equiv_tilt = self.pilot.world_vel_to_equivalent_tilt(
            accepted_vel, ctrl.engine.controller.last_yaw_deg
        )
        self._last_accepted_vel = accepted_vel
        self._last_equiv_tilt = equiv_tilt
        cmd_resp = ctrl.engine.controller.last_command_response or {}
        unauth_rejected = cmd_resp.get("status") == "REJECTED"
        unauth_accepted = cmd_resp.get("status") == "ACCEPTED"
        replay_delta_s = (
            self.replay_hook.delta_s if (self.replay_hook is not None and self.replay_hook.active) else 0.0
        )

        self._last_showcase = self.showcase.evaluate(
            time_s=now_s,
            uav_pos=snap.p_reference,
            uav_heading_deg=self._live_phone_heading_deg(ctrl),
            armed=self.pilot.armed,
            stream_stale=self._last_control.stream_stale or self._last_control.link_lost,
            threat_detected=ctrl.engine.decision.threat_detected,
            gate_state=ctrl.engine.decision.gate_state,
            attack_active=snap.attack_active,
            effect_confirmed=ctrl.engine.decision.timeline.effect_observed_s is not None,
            finished=ctrl.engine.finished,
            outcome=ctrl.engine.outcome,
            safety_breach=ctrl.engine.safety.safety_breach,
            delta_s=replay_delta_s,
            accepted_vel_xyz=(accepted_vel.x, accepted_vel.y, accepted_vel.z),
            equiv_tilt_pr_deg=equiv_tilt,
            unauth_rejected=unauth_rejected,
            unauth_accepted=unauth_accepted,
            recorded_bank_s=self._recorded_bank_s,
            bank_target_s=self.spec.replay_bank_target_s,
        )
        self._maybe_send_display(ctrl, force=force_display)

    def _maybe_send_display(self, ctrl: Any, *, force: bool = False) -> None:
        now_mono = time.monotonic()
        if not force and (now_mono - self._last_display_mono < self.display_period_s):
            return
        snap = ctrl.engine.bus.latest()
        sh = self._last_showcase
        if snap is None or sh is None:
            return
        self._last_display_mono = now_mono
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

        lon, lat = to_geographic(snap.p_reported.x, snap.p_reported.y, world_id=self.spec.config.site.world_id)
        t_stats = self.transport.stats()
        link_code = (
            LINK_DISCONNECTED
            if not t_stats.connected
            else (LINK_STALE if (self._last_control.stream_stale or self._last_control.link_lost) else LINK_CONNECTED)
        )
        target_vec = Vec3(*self.spec.config.site.target_waypoint)
        dist_m = math.hypot(target_vec.x - snap.p_reference.x, target_vec.y - snap.p_reference.y)
        if snap.attack_active and self.act == "replay" and self.replay_hook is not None:
            wire_delta = self.replay_hook.delta_s
        elif sh.stage == "RECORD_MANEUVER":
            wire_delta = self._recorded_bank_s
        else:
            wire_delta = dist_m

        disp = DisplayFrame(
            seq=self._display_seq,
            sim_t_ms=max(0, int(round(snap.time_s * 1000.0))),
            perceived_accel_xyz=p_acc,
            perceived_gyro_xyz=p_gyro,
            perceived_euler_deg=p_euler,
            perceived_cmd_vel_xyz=(
                self._last_accepted_vel.x,
                self._last_accepted_vel.y,
                self._last_accepted_vel.z,
            ),
            perceived_cmd_tilt_pr_deg=self._last_equiv_tilt,
            sim_gnss_lat_lon_alt=(lat, lon, snap.p_reported.z),
            arrow_bearing_deg=sh.arrow_bearing_deg,
            delta_s=wire_delta,
            link_state=link_code,
            defense_state=sh.defense_state_code,
            act_code=sh.act_code,
            banner_flags=sh.banner_flags,
            instruction_code=sh.instruction_code,
            outcome_code=sh.outcome_code,
            safety_code=sh.safety_code,
        )
        self.transport.send_display(disp)

    def get_state(self, ctrl: Any) -> Dict[str, Any]:
        snap = ctrl.engine.bus.latest()
        target_vec = Vec3(*self.spec.config.site.target_waypoint)
        dist_m = (
            math.hypot(target_vec.x - snap.p_reference.x, target_vec.y - snap.p_reference.y)
            if snap is not None
            else 0.0
        )
        intended_div_m = (
            math.hypot(self._intended_pos.x - snap.p_reference.x, self._intended_pos.y - snap.p_reference.y)
            if snap is not None
            else 0.0
        )
        ilon, ilat = to_geographic(
            self._intended_pos.x, self._intended_pos.y, world_id=self.spec.config.site.world_id
        )
        cmd_resp = ctrl.engine.controller.last_command_response or {}
        replay_delta_s = (
            self.replay_hook.delta_s if (self.replay_hook is not None and self.replay_hook.active) else 0.0
        )
        return {
            "enabled": True,
            "simulated": True,
            "act": self.act,
            "armed": self.pilot.armed,
            "recorded_bank_s": round(self._recorded_bank_s, 2),
            "bank_target_s": self.spec.replay_bank_target_s,
            "dist_to_target_m": round(dist_m, 1),
            "replay_delta_s": round(replay_delta_s, 2),
            "transport": self.transport.stats().to_dict(),
            "raw_phone": self.channel.last_raw.to_dict() if self.channel.last_raw is not None else None,
            "perceived_phone": self.channel.last_perceived.to_dict() if self.channel.last_perceived is not None else None,
            "raw_rel_tilt_pr_deg": [round(self._last_raw_rel_pr[0], 2), round(self._last_raw_rel_pr[1], 2)],
            "perceived_rel_tilt_pr_deg": [round(self._last_perc_rel_pr[0], 2), round(self._last_perc_rel_pr[1], 2)],
            "perceived_cmd": {
                "vel_world_mps": self._last_accepted_vel.to_list(),
                "equiv_tilt_pr_deg": [round(self._last_equiv_tilt[0], 2), round(self._last_equiv_tilt[1], 2)],
                "unauth_accepted": cmd_resp.get("status") == "ACCEPTED",
                "unauth_rejected": cmd_resp.get("status") == "REJECTED",
            },
            "intended_pos": self._intended_pos.to_dict(),
            "intended_pos_geo": {"lat": round(ilat, 8), "lon": round(ilon, 8)},
            "intended_divergence_m": round(intended_div_m, 2),
            "showcase": self._last_showcase.to_dict() if self._last_showcase is not None else None,
        }
