"""Target UAV navigation estimator, C2 link receiver, and flight controller.

Supports both reproducible autonomous missions (SCRIPTED / WAYPOINT) and live
interactive game flight (PILOT) where player WASD/mouse/gamepad controls flow
through the exact same C2 + GNSS closed loop so live cyberattacks physically
affect the drone while the player is flying it.
"""

from __future__ import annotations

import math
import random
from typing import List, Optional, Tuple

from .attacks import CyberattackEffectSimulator
from .config import ScenarioConfig
from .event_bus import TelemetryEventBus
from .models import CommandPacket, UAVState, Vec3, clamp, vec_dist, vec_sub


class UAVNavigationAndGuidance:
    """Models the unauthorized UAV's onboard estimator, C2 receiver, and controller."""

    def __init__(self, config: ScenarioConfig, bus: TelemetryEventBus) -> None:
        self.cfg = config
        self.bus = bus
        self.flight_mode: str = "SCRIPTED"
        self._guided_mode: str = "SCRIPTED"
        self.pilot_session: bool = False  # True when player is flying interactively
        self.waypoints: List[Vec3] = [Vec3(*wp) for wp in config.site.default_waypoints]
        self.waypoint_index: int = 0
        self.hover_timer_s: float = 0.0
        self.completion_time_s: Optional[float] = None
        self.last_c2_rx_time_s: float = 0.0
        self.last_packet: Optional[CommandPacket] = None
        self.last_yaw_deg: float = 35.0
        self.p_reported: Vec3 = Vec3(*config.site.default_start)

        # Player game inputs (body-frame forward, right, up in m/s + yaw_rate in deg/s)
        self.pilot_body_vel: Vec3 = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps: float = 0.0
        self._pilot_hold_anchor: Vec3 = Vec3(*config.site.default_start)
        self._last_rx_pilot_vel: Vec3 = Vec3(0.0, 0.0, 0.0)
        self._last_rx_yaw_rate: float = 0.0

        # Legacy world-frame manual velocity (used by unit tests / takeoff / land buttons)
        self.manual_vel: Vec3 = Vec3(0.0, 0.0, 0.0)
        self.manual_yaw_rate: float = 0.0

        self._seq: int = 0
        self._prev_rx_seq: int = -1
        self._unauth_override_target: Optional[Vec3] = None
        self._unauth_override_mode: Optional[str] = None
        self._unauth_event_logged: Optional[str] = None
        self.last_command_response: Optional[dict] = None
        self._rth_latched: bool = False
        self._hover_logged: bool = False
        self._rth_logged: bool = False
        self._was_gnss_spoofing: bool = False
        self._pilot_source_seq_anomaly: bool = False
        self._pilot_source_timestamp_s: Optional[float] = None
        self.pilot_link_lost: bool = False
        self.last_vel_cmd: Vec3 = Vec3(0.0, 0.0, 0.0)

    def reset(self, config: Optional[ScenarioConfig] = None, keep_pilot_mode: bool = False) -> None:
        if config is not None:
            self.cfg = config
        start = Vec3(*self.cfg.site.default_start)
        self.flight_mode = "PILOT" if keep_pilot_mode else "SCRIPTED"
        self._guided_mode = "SCRIPTED"
        self.pilot_session = keep_pilot_mode
        self.waypoints = [Vec3(*wp) for wp in self.cfg.site.default_waypoints]
        self.waypoint_index = 0
        self.hover_timer_s = 0.0
        self.completion_time_s = None
        self.last_c2_rx_time_s = 0.0
        self.last_packet = None
        self.last_yaw_deg = 35.0
        self.p_reported = start
        self.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps = 0.0
        self._pilot_hold_anchor = start
        self._last_rx_pilot_vel = Vec3(0.0, 0.0, 0.0)
        self._last_rx_yaw_rate = 0.0
        self.manual_vel = Vec3(0.0, 0.0, 0.0)
        self.manual_yaw_rate = 0.0
        self._seq = 0
        self._prev_rx_seq = -1
        self._unauth_override_target = None
        self._unauth_override_mode = None
        self._unauth_event_logged = None
        self.last_command_response = None
        self._rth_latched = False
        self._hover_logged = False
        self._rth_logged = False
        self._was_gnss_spoofing = False
        self._pilot_source_seq_anomaly = False
        self._pilot_source_timestamp_s = None
        self.pilot_link_lost = False
        self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)

    def set_waypoints(self, waypoints: List[Tuple[float, float, float]]) -> None:
        if waypoints:
            self.waypoints = [Vec3(float(w[0]), float(w[1]), float(w[2])) for w in waypoints]
            self.waypoint_index = 0
            self.hover_timer_s = 0.0

    def set_mode(self, mode: str, current_pos: Optional[Vec3] = None) -> None:
        allowed = {"PILOT", "SCRIPTED", "WAYPOINT", "MANUAL", "ABORTED"}
        if mode in allowed:
            self.flight_mode = mode
            self.pilot_session = mode == "PILOT"
            if mode in ("SCRIPTED", "WAYPOINT"):
                self._guided_mode = mode
            if mode in ("PILOT", "SCRIPTED", "WAYPOINT"):
                self._rth_latched = False
                self._unauth_override_target = None
                self._unauth_override_mode = None
            if mode == "PILOT" and current_pos is not None:
                self._pilot_hold_anchor = current_pos

    def set_pilot_input(
        self,
        fwd: float,
        right: float,
        up: float,
        yaw_rate_dps: float = 0.0,
        *,
        source_seq_anomaly: bool = False,
        source_timestamp_s: Optional[float] = None,
    ) -> None:
        """Set live game controller / WASD + mouse / phone inputs in drone body frame."""
        self.pilot_body_vel = Vec3(
            clamp(fwd, -9.5, 9.5),
            clamp(right, -9.5, 9.5),
            clamp(up, -4.0, 4.0),
        )
        self.pilot_yaw_rate_dps = clamp(yaw_rate_dps, -120.0, 120.0)
        self._pilot_source_seq_anomaly = bool(source_seq_anomaly)
        self._pilot_source_timestamp_s = source_timestamp_s
        self.pilot_link_lost = False
        if not self.pilot_session and self.flight_mode not in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH"):
            self.flight_mode = "PILOT"
            self.pilot_session = True
            self._pilot_hold_anchor = self.p_reported

    def clear_attack_latches_for_pilot(
        self,
        current_pos: Optional[Vec3] = None,
        time_s: Optional[float] = None,
    ) -> None:
        """Restore clean flight control when an active attack is manually stopped."""
        self._rth_latched = False
        self._rth_logged = False
        self._hover_logged = False
        self._unauth_override_target = None
        self._unauth_override_mode = None
        self._unauth_event_logged = None
        self.last_command_response = None
        self._was_gnss_spoofing = False
        self._pilot_source_seq_anomaly = False
        self._pilot_source_timestamp_s = None
        self.pilot_link_lost = False
        if time_s is not None:
            self.last_c2_rx_time_s = time_s
        if current_pos is not None:
            self.p_reported = current_pos
        if self.pilot_session:
            self.flight_mode = "PILOT"
            self._pilot_hold_anchor = current_pos if current_pos is not None else self.p_reported
        elif self.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "UNAUTH_DIVERT"):
            self.flight_mode = self._guided_mode

    def set_manual_input(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0) -> None:
        """Raw world-frame manual input (preserved for direct safety/unit tests)."""
        self.manual_vel = Vec3(vx, vy, vz)
        self.manual_yaw_rate = yaw_rate

    def takeoff(self) -> None:
        self.pilot_session = True
        self.flight_mode = "PILOT"
        self.pilot_body_vel = Vec3(0.0, 0.0, 3.0)

    def descend(self) -> None:
        self.set_pilot_input(0.0, 0.0, -2.2)

    def hold(self) -> None:
        self.pilot_session = True
        self.flight_mode = "PILOT"
        self.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps = 0.0
        self._pilot_hold_anchor = self.p_reported

    def step_control(
        self,
        truth: UAVState,
        attack_sim: CyberattackEffectSimulator,
        rng: random.Random,
        dt: float,
        allow_guided_recovery: bool = False,
    ) -> Tuple[Vec3, float, Optional[CommandPacket], bool, bool]:
        """Compute control velocity and yaw through the closed-loop C2 + GNSS path."""
        t = truth.time_s
        raw_gnss = attack_sim.transform_gnss(truth.position, t, rng)
        pred = Vec3(
            self.p_reported.x + truth.velocity.x * dt,
            self.p_reported.y + truth.velocity.y * dt,
            max(0.0, self.p_reported.z + truth.velocity.z * dt),
        )
        alpha_est = 0.72
        self.p_reported = Vec3(
            pred.x + alpha_est * (raw_gnss.x - pred.x),
            pred.y + alpha_est * (raw_gnss.y - pred.y),
            max(0.0, pred.z + alpha_est * (raw_gnss.z - pred.z)),
        )
        # Raw open-loop MANUAL mode (used only by explicit unit tests)
        if self.flight_mode == "MANUAL" and not self.pilot_session:
            self.last_yaw_deg = (self.last_yaw_deg + self.manual_yaw_rate * dt) % 360.0
            return self.manual_vel, self.last_yaw_deg, None, False, False

        if self.flight_mode == "ABORTED":
            return Vec3(0.0, 0.0, 0.0), self.last_yaw_deg, None, False, False

        if self.flight_mode == "MISSION_COMPLETE" and not self.pilot_session:
            return Vec3(0.0, 0.0, 0.0), self.last_yaw_deg, None, False, False

        # Build outgoing C2 packet (either live PILOT stick command or autonomous WAYPOINT target)
        self._seq += 1
        if self.pilot_session:
            yaw_rad = math.radians(self.last_yaw_deg)
            cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
            # Body (+Fwd, +Right, +Up) -> ENU World (+East, +North, +Up)
            # Forward = (cos(yaw), sin(yaw)); Right = (sin(yaw), -cos(yaw))
            vx_w = self.pilot_body_vel.x * cy + self.pilot_body_vel.y * sy
            vy_w = self.pilot_body_vel.x * sy - self.pilot_body_vel.y * cy
            vz_w = self.pilot_body_vel.z
            pkt_ts = self._pilot_source_timestamp_s if self._pilot_source_timestamp_s is not None else t
            upstream_seq_anomaly = self._pilot_source_seq_anomaly
            nominal_pkt = CommandPacket(
                seq=self._seq,
                timestamp_s=pkt_ts,
                command_type="PILOT_VEL",
                target_pos=self._pilot_hold_anchor,
                authenticated=True,
                vel_cmd=Vec3(vx_w, vy_w, vz_w),
                yaw_rate_dps=self.pilot_yaw_rate_dps,
            )
        else:
            upstream_seq_anomaly = False
            active_wp = self.waypoints[min(self.waypoint_index, len(self.waypoints) - 1)]
            nominal_pkt = CommandPacket(
                seq=self._seq,
                timestamp_s=t,
                command_type="WAYPOINT_TARGET",
                target_pos=active_wp,
                authenticated=True,
            )

        # Pass packet through CyberattackEffectSimulator (DoS drop/delay, Replay, Unauthorized Cmd)
        if self.pilot_session and self.pilot_link_lost:
            rx_pkt, dropped_or_altered = None, True
        else:
            rx_pkt, dropped_or_altered = attack_sim.transform_c2_command(
                nominal_pkt,
                t,
                rng,
                safe_divert=self.pilot_session or allow_guided_recovery,
                current_pos=truth.position,
            )

        seq_anomaly = upstream_seq_anomaly
        if rx_pkt is not None:
            if not rx_pkt.authenticated:
                if self.cfg.attack.target_requires_auth:
                    ev_key = f"REJECTED:{rx_pkt.command_type}"
                    if self._unauth_event_logged != ev_key:
                        self._unauth_event_logged = ev_key
                        self.bus.record_event(
                            t,
                            "FLIGHT",
                            "TargetUAVController",
                            "UNAUTH_CMD_REJECTED",
                            f"Rejected unauthenticated command {rx_pkt.command_type} (auth required)",
                        )
                else:
                    self._unauth_override_target = rx_pkt.target_pos
                    self._unauth_override_mode = rx_pkt.command_type
                    ev_key = f"ACCEPTED:{rx_pkt.command_type}"
                    if self._unauth_event_logged != ev_key:
                        self._unauth_event_logged = ev_key
                        self.bus.record_event(
                            t,
                            "FLIGHT",
                            "TargetUAVController",
                            "UNAUTH_CMD_ACCEPTED",
                            f"Executed unauthenticated command {rx_pkt.command_type} (auth disabled)",
                        )
                self.last_command_response = {
                    "status": "REJECTED" if self.cfg.attack.target_requires_auth else "ACCEPTED", "command": rx_pkt.command_type, "time_s": t,
                }
                if self.cfg.attack.target_requires_auth:
                    # Forged frame was rejected; keep processing the concurrent legitimate C2 packet
                    # so auth defense neither drops legitimate ticks nor relies on a rogue heartbeat.
                    self._prev_rx_seq = max(self._prev_rx_seq, nominal_pkt.seq)
                    self.last_c2_rx_time_s = t
                    self.last_packet = nominal_pkt
                    if nominal_pkt.command_type == "PILOT_VEL":
                        self._last_rx_pilot_vel = nominal_pkt.vel_cmd
                        self._last_rx_yaw_rate = nominal_pkt.yaw_rate_dps
                else:
                    self.last_c2_rx_time_s = t
            else:
                # Sequence non-monotonicity indicates replayed frames (distinct from monotonic high-latency DoS)
                if rx_pkt.seq <= self._prev_rx_seq:
                    seq_anomaly = True
                self._prev_rx_seq = max(self._prev_rx_seq, rx_pkt.seq)
                self.last_c2_rx_time_s = t
                self.last_packet = rx_pkt
                if rx_pkt.command_type == "PILOT_VEL":
                    self._last_rx_pilot_vel = rx_pkt.vel_cmd
                    self._last_rx_yaw_rate = rx_pkt.yaw_rate_dps

        # Clear unauthorized command override whenever the attack window expires or stops
        # (for both interactive sessions and scripted runs so duration_s and auto-abort are honored).
        link_silence = t - self.last_c2_rx_time_s
        if self._unauth_override_target is not None and not attack_sim.is_effect_window(t):
            self._unauth_override_target = None
            self._unauth_override_mode = None
            if not self._rth_latched and link_silence < 2.0 and self.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "UNAUTH_DIVERT"):
                if self.pilot_session:
                    self.flight_mode = "PILOT"
                    self._pilot_hold_anchor = self.p_reported
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "PILOT_CONTROL_RESTORED", "C2 link clean; pilot regained control"
                    )
                else:
                    self.flight_mode = self._guided_mode
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "GUIDED_MISSION_RESUMED", "C2 link clean; guided mission resumed"
                    )

        # In interactive sessions (PILOT or live operator Guided), auto-recover from DoS failsafes
        # once the attack window ends and clean C2 packets are flowing again.
        if (self.pilot_session or allow_guided_recovery) and not attack_sim.is_effect_window(t) and link_silence < 0.35:
            if self.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "UNAUTH_DIVERT") or self._unauth_override_target is not None:
                self._rth_latched = False
                self._rth_logged = False
                self._hover_logged = False
                self._unauth_override_target = None
                self._unauth_override_mode = None
                if self.pilot_session:
                    self.flight_mode = "PILOT"
                    self._pilot_hold_anchor = self.p_reported
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "PILOT_CONTROL_RESTORED", "C2 link clean; pilot regained control"
                    )
                else:
                    self.flight_mode = self._guided_mode
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "GUIDED_MISSION_RESUMED", "C2 link clean; guided mission resumed"
                    )

        # Contingency behavior on C2 link loss (DoS / Jamming)
        if self._rth_latched or link_silence >= 5.0:
            if not self._rth_logged:
                self._rth_logged = True
                self.bus.record_event(
                    t,
                    "FLIGHT",
                    "TargetUAVController",
                    "CONTINGENCY_RTH",
                    f"Link unavailable for {link_silence:.1f}s; Return-To-Home contingency active",
                )
            self._rth_latched = True
            self.flight_mode = "CONTINGENCY_RTH"
            home = Vec3(*self.cfg.site.default_start)
            vel_out = self._p_control_to(home, max_speed=7.5)
            self.last_vel_cmd = vel_out
            return vel_out, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        if link_silence >= 2.0:
            if not self._hover_logged:
                self._hover_logged = True
                self.bus.record_event(
                    t,
                    "FLIGHT",
                    "TargetUAVController",
                    "CONTINGENCY_HOVER",
                    f"Link loss {link_silence:.1f}s >= 2.0s; holding position",
                )
            self.flight_mode = "CONTINGENCY_HOVER"
            self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)
            return self.last_vel_cmd, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        # Reset unauth log deduplication once attack window ends
        if not attack_sim.is_effect_window(t):
            self._unauth_event_logged = None

        # Forged unauthorized command override (RTH / HOVER / DIVERT)
        if self._unauth_override_target is not None:
            if self._unauth_override_mode == "HOVER":
                self.flight_mode = "CONTINGENCY_HOVER"
                self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)
                return self.last_vel_cmd, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly
            self.flight_mode = "CONTINGENCY_RTH" if self._unauth_override_mode == "RTH" else "UNAUTH_DIVERT"
            vel_out = self._p_control_to(self._unauth_override_target, max_speed=8.0)
            self.last_vel_cmd = vel_out
            return vel_out, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        self._hover_logged = False

        # --- Interactive PILOT Game Mode (GPS-Assisted POSHOLD + C2 Stick Loop) ---
        if self.pilot_session:
            if self.flight_mode == "CONTINGENCY_HOVER":
                self.flight_mode = "PILOT"

            is_gnss_spoofing = (
                attack_sim.is_effect_window(t) and attack_sim.atk.attack_type == "gnss_spoofing"
            )
            if self._was_gnss_spoofing and not is_gnss_spoofing:
                # Re-anchor cleanly where the UAV currently is once spoofing ends (no artificial snap-back)
                self._pilot_hold_anchor = self.p_reported
            self._was_gnss_spoofing = is_gnss_spoofing

            cmd_v = self._last_rx_pilot_vel
            self.last_yaw_deg = (self.last_yaw_deg + self._last_rx_yaw_rate * dt) % 360.0

            stick_active = (
                math.hypot(cmd_v.x, cmd_v.y) > 0.05 or abs(cmd_v.z) > 0.05
            )

            if is_gnss_spoofing:
                # Under GNSS spoofing, advance intended GPS POSHOLD anchor strictly by commanded velocity
                # so the spoofed p_reported divergence physically pulls the drone via 6-DoF dynamics.
                self._pilot_hold_anchor = Vec3(
                    self._pilot_hold_anchor.x + cmd_v.x * dt,
                    self._pilot_hold_anchor.y + cmd_v.y * dt,
                    clamp(self._pilot_hold_anchor.z + cmd_v.z * dt, 1.0, self.cfg.safety.max_alt - 2.0),
                )
                err_anchor = vec_sub(self._pilot_hold_anchor, self.p_reported)
            elif stick_active or truth.speed > 0.35:
                # Normal un-spoofed manual flight or deceleration: follow current position cleanly
                # with zero waypoint steering, zero wall windup, and zero stop rubber-banding.
                self._pilot_hold_anchor = self.p_reported
                err_anchor = Vec3(0.0, 0.0, 0.0)
            else:
                # Stationary un-spoofed hover: hold gently at the stopped spot against wind,
                # with tight anti-windup bounds so contacts never accumulate spring tension.
                err_anchor = vec_sub(self._pilot_hold_anchor, self.p_reported)
                err_xy = math.hypot(err_anchor.x, err_anchor.y)
                if err_xy > 2.0:
                    s = 2.0 / err_xy
                    self._pilot_hold_anchor = Vec3(
                        self.p_reported.x + err_anchor.x * s,
                        self.p_reported.y + err_anchor.y * s,
                        self._pilot_hold_anchor.z,
                    )
                if abs(self._pilot_hold_anchor.z - self.p_reported.z) > 1.0:
                    self._pilot_hold_anchor = Vec3(
                        self._pilot_hold_anchor.x,
                        self._pilot_hold_anchor.y,
                        self.p_reported.z + clamp(self._pilot_hold_anchor.z - self.p_reported.z, -1.0, 1.0),
                    )
                err_anchor = vec_sub(self._pilot_hold_anchor, self.p_reported)

            # GPS Position-Hold correction: gentle wind hold normally; physical pull when GNSS is spoofed
            kp_hold = 0.85
            vx_corr = clamp(err_anchor.x * kp_hold, -7.0, 7.0)
            vy_corr = clamp(err_anchor.y * kp_hold, -7.0, 7.0)
            vz_corr = clamp(err_anchor.z * 0.9, -2.5, 2.5)

            total_vel = Vec3(cmd_v.x + vx_corr, cmd_v.y + vy_corr, cmd_v.z + vz_corr)
            self.last_vel_cmd = total_vel

            return total_vel, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        # --- Autonomous SCRIPTED / WAYPOINT Mode ---
        if self.flight_mode == "CONTINGENCY_HOVER":
            self.flight_mode = self._guided_mode

        active_wp = self.waypoints[min(self.waypoint_index, len(self.waypoints) - 1)]
        guided_target = rx_pkt.target_pos if (rx_pkt is not None and rx_pkt.authenticated) else active_wp

        dist_perceived = vec_dist(self.p_reported, guided_target)
        is_final_wp = self.waypoint_index >= len(self.waypoints) - 1
        if not is_final_wp and dist_perceived <= 4.0:
            self.waypoint_index += 1
            active_wp = self.waypoints[self.waypoint_index]
            guided_target = active_wp
            self.bus.record_event(
                t,
                "FLIGHT",
                "TargetUAVController",
                "WAYPOINT_REACHED",
                f"Advanced to waypoint {self.waypoint_index + 1}/{len(self.waypoints)}",
            )

        vel_cmd = self._p_control_to(guided_target, max_speed=8.5)
        self.last_vel_cmd = vel_cmd
        return vel_cmd, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

    def _p_control_to(self, target: Vec3, max_speed: float) -> Vec3:
        err = vec_sub(target, self.p_reported)
        horiz_d = math.hypot(err.x, err.y)
        if horiz_d > 1e-6:
            self.last_yaw_deg = math.degrees(math.atan2(err.y, err.x)) % 360.0
        kp_xy = 1.15
        kp_z = 1.2
        vx = err.x * kp_xy
        vy = err.y * kp_xy
        v_mag = math.hypot(vx, vy)
        if v_mag > max_speed:
            scale = max_speed / v_mag
            vx *= scale
            vy *= scale
        vz = clamp(err.z * kp_z, -3.0, 3.0)
        return Vec3(vx, vy, vz)
