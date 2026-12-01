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
        self.pilot_session: bool = False  # True when player is flying interactively
        self.waypoints: List[Vec3] = [Vec3(*wp) for wp in config.site.default_waypoints]
        self.waypoint_index: int = 0
        self.hover_timer_s: float = 0.0
        self.completion_time_s: Optional[float] = None
        self.last_c2_rx_time_s: float = 0.0
        self.last_packet: Optional[CommandPacket] = None
        self.last_yaw_deg: float = 35.0
        self.p_reported: Vec3 = Vec3(*config.site.default_start)
        self._nav_filt: Vec3 = Vec3(*config.site.default_start)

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
        self._rth_latched: bool = False
        self._hover_logged: bool = False
        self._rth_logged: bool = False
        self._was_gnss_spoofing: bool = False
        self.landing_active: bool = False
        self.landed: bool = False
        self.pilot_auto_land: bool = False
        self._align_timer_s: float = 0.0
        self._land_int_x: float = 0.0
        self._land_int_y: float = 0.0

    def reset(self, config: Optional[ScenarioConfig] = None, keep_pilot_mode: bool = False) -> None:
        if config is not None:
            self.cfg = config
        start = Vec3(*self.cfg.site.default_start)
        self.flight_mode = "PILOT" if keep_pilot_mode else "SCRIPTED"
        self.pilot_session = keep_pilot_mode
        self.waypoints = [Vec3(*wp) for wp in self.cfg.site.default_waypoints]
        self.waypoint_index = 0
        self.hover_timer_s = 0.0
        self.completion_time_s = None
        self.last_c2_rx_time_s = 0.0
        self.last_packet = None
        self.last_yaw_deg = 35.0
        self.p_reported = start
        self._nav_filt = start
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
        self._rth_latched = False
        self._hover_logged = False
        self._rth_logged = False
        self._was_gnss_spoofing = False
        self.landing_active = False
        self.landed = False
        self.pilot_auto_land = False
        self._align_timer_s = 0.0
        self._land_int_x = 0.0
        self._land_int_y = 0.0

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
            if mode in ("PILOT", "SCRIPTED", "WAYPOINT"):
                self._rth_latched = False
                self._unauth_override_target = None
                self._unauth_override_mode = None
                self.landing_active = False
                self.landed = False
                self.pilot_auto_land = False
                self._align_timer_s = 0.0
            if mode == "PILOT" and current_pos is not None:
                self._pilot_hold_anchor = current_pos

    def set_pilot_input(self, fwd: float, right: float, up: float, yaw_rate_dps: float = 0.0) -> None:
        """Set live game controller / WASD + mouse inputs in drone body frame."""
        if abs(fwd) > 0.05 or abs(right) > 0.05 or abs(up) > 0.05 or abs(yaw_rate_dps) > 0.5:
            self.pilot_auto_land = False
            self.landing_active = False
            self.landed = False
        self.pilot_body_vel = Vec3(
            clamp(fwd, -9.5, 9.5),
            clamp(right, -9.5, 9.5),
            clamp(up, -4.0, 4.0),
        )
        self.pilot_yaw_rate_dps = clamp(yaw_rate_dps, -120.0, 120.0)
        if not self.pilot_session and self.flight_mode not in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH"):
            self.flight_mode = "PILOT"
            self.pilot_session = True
            self._pilot_hold_anchor = self.p_reported

    def clear_attack_latches_for_pilot(self, current_pos: Optional[Vec3] = None) -> None:
        """Restore pilot control when an active attack is manually stopped in game mode."""
        if self.pilot_session:
            self._rth_latched = False
            self._rth_logged = False
            self._hover_logged = False
            self._unauth_override_target = None
            self._unauth_override_mode = None
            self._unauth_event_logged = None
            self._was_gnss_spoofing = False
            self.flight_mode = "PILOT"
            self._pilot_hold_anchor = current_pos if current_pos is not None else self.p_reported

    def set_manual_input(self, vx: float, vy: float, vz: float, yaw_rate: float = 0.0) -> None:
        """Raw world-frame manual input (preserved for direct safety/unit tests)."""
        self.manual_vel = Vec3(vx, vy, vz)
        self.manual_yaw_rate = yaw_rate

    def takeoff(self) -> None:
        self.pilot_session = True
        self.flight_mode = "PILOT"
        self.pilot_auto_land = False
        self.landing_active = False
        self.landed = False
        self.pilot_body_vel = Vec3(0.0, 0.0, 3.0)

    def land(self, current_pos: Optional[Vec3] = None) -> None:
        self.pilot_session = True
        pos = current_pos if current_pos is not None else self.p_reported
        self._nav_filt = self.p_reported
        tx, ty, _ = self.cfg.site.target_waypoint
        if math.hypot(pos.x - tx, pos.y - ty) <= 18.0:
            # Near the helipad: engage precision centered vertical landing onto the green H at (0, 0, 0)
            self.pilot_auto_land = True
            self.landing_active = True
            self.flight_mode = "LANDING"
            self.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
            self.pilot_yaw_rate_dps = 0.0
        else:
            self.pilot_auto_land = False
            self.landing_active = False
            self.flight_mode = "PILOT"
            self.pilot_body_vel = Vec3(0.0, 0.0, -2.2)

    def hold(self) -> None:
        self.pilot_session = True
        self.flight_mode = "PILOT"
        self.pilot_auto_land = False
        self.landing_active = False
        self.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps = 0.0
        self._pilot_hold_anchor = self.p_reported

    def is_intentional_helipad_landing(self, truth_pos: Vec3) -> bool:
        """True when performing a controlled vertical descent or resting directly on the (0,0,0) helipad."""
        tx, ty, _ = self.cfg.site.target_waypoint
        over_pad = math.hypot(truth_pos.x - tx, truth_pos.y - ty) <= (self.cfg.site.target_radius + 2.5)
        if not over_pad:
            return False
        if self.landing_active or self.landed or self.flight_mode in ("LANDING", "MISSION_COMPLETE"):
            return True
        # Manual pilot deliberately descending onto the helipad directly over the green H
        if self.pilot_session and self.flight_mode == "PILOT" and truth_pos.z <= 4.0:
            return True
        return False

    def step_control(
        self,
        truth: UAVState,
        attack_sim: CyberattackEffectSimulator,
        rng: random.Random,
        dt: float,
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
        # Low-pass navigation filter: smooths zero-mean Gaussian GNSS noise for precision landing
        # while passing sustained GNSS spoofing biases faithfully into the landing controller.
        filt_pred = Vec3(
            self._nav_filt.x + truth.velocity.x * dt,
            self._nav_filt.y + truth.velocity.y * dt,
            max(0.0, self._nav_filt.z + truth.velocity.z * dt),
        )
        alpha_filt = clamp(dt / 0.45, 0.08, 0.35)
        self._nav_filt = Vec3(
            filt_pred.x + alpha_filt * (self.p_reported.x - filt_pred.x),
            filt_pred.y + alpha_filt * (self.p_reported.y - filt_pred.y),
            max(0.0, filt_pred.z + alpha_filt * (self.p_reported.z - filt_pred.z)),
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
            nominal_pkt = CommandPacket(
                seq=self._seq,
                timestamp_s=t,
                command_type="PILOT_VEL",
                target_pos=self._pilot_hold_anchor,
                authenticated=True,
                vel_cmd=Vec3(vx_w, vy_w, vz_w),
                yaw_rate_dps=self.pilot_yaw_rate_dps,
            )
        else:
            active_wp = self.waypoints[min(self.waypoint_index, len(self.waypoints) - 1)]
            nominal_pkt = CommandPacket(
                seq=self._seq,
                timestamp_s=t,
                command_type="WAYPOINT_TARGET",
                target_pos=active_wp,
                authenticated=True,
            )

        # Pass packet through CyberattackEffectSimulator (DoS drop/delay, Replay, Unauthorized Cmd)
        rx_pkt, dropped_or_altered = attack_sim.transform_c2_command(nominal_pkt, t, rng)

        seq_anomaly = False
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
                    self.landing_active = False
                    self.pilot_auto_land = False
                    self._align_timer_s = 0.0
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

        # In interactive PILOT mode, auto-recover from contingency once attack window ends and link is live
        link_silence = t - self.last_c2_rx_time_s
        if self.pilot_session and not attack_sim.is_effect_window(t) and link_silence < 0.35:
            if self.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH") or self._unauth_override_target is not None:
                self._rth_latched = False
                self._rth_logged = False
                self._hover_logged = False
                self._unauth_override_target = None
                self._unauth_override_mode = None
                self.flight_mode = "PILOT"
                self._pilot_hold_anchor = self.p_reported
                self.bus.record_event(
                    t, "FLIGHT", "TargetUAVController", "PILOT_CONTROL_RESTORED", "C2 link clean; pilot regained control"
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
            self.landing_active = False
            self.pilot_auto_land = False
            self._align_timer_s = 0.0
            self.flight_mode = "CONTINGENCY_RTH"
            home = Vec3(*self.cfg.site.default_start)
            return self._p_control_to(home, max_speed=7.5), self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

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
            self.landing_active = False
            self.pilot_auto_land = False
            self._align_timer_s = 0.0
            self.flight_mode = "CONTINGENCY_HOVER"
            return Vec3(0.0, 0.0, 0.0), self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        # Reset unauth log deduplication once attack window ends
        if not attack_sim.is_effect_window(t):
            self._unauth_event_logged = None

        # Forged unauthorized command override (RTH / HOVER / DIVERT)
        if self._unauth_override_target is not None:
            if self._unauth_override_mode == "HOVER":
                self.flight_mode = "CONTINGENCY_HOVER"
                return Vec3(0.0, 0.0, 0.0), self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly
            self.flight_mode = "CONTINGENCY_RTH" if self._unauth_override_mode == "RTH" else "UNAUTH_DIVERT"
            return self._p_control_to(self._unauth_override_target, max_speed=8.0), self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        self._hover_logged = False

        # --- Interactive PILOT Game Mode (GPS-Assisted POSHOLD + C2 Stick Loop) ---
        if self.pilot_session:
            if self.flight_mode == "CONTINGENCY_HOVER":
                self.flight_mode = "PILOT"

            final_wp = Vec3(*self.cfg.site.target_waypoint)
            is_gnss_spoofing = (
                attack_sim.is_effect_window(t) and attack_sim.atk.attack_type == "gnss_spoofing"
            )
            if self._was_gnss_spoofing and not is_gnss_spoofing:
                # Re-anchor cleanly where the UAV currently is once spoofing ends (no artificial snap-back)
                self._pilot_hold_anchor = self.p_reported
            self._was_gnss_spoofing = is_gnss_spoofing

            # Pilot-commanded precision helipad auto-landing onto the center of the green H at (0, 0, 0)
            is_replay_active = attack_sim.is_effect_window(t) and attack_sim.atk.attack_type == "replay"
            if self.pilot_auto_land:
                if is_gnss_spoofing or is_replay_active:
                    # GNSS spoofing or C2 command replay disrupts auto-landing and hands off to affected PILOT loop
                    self.pilot_auto_land = False
                    self.landing_active = False
                    self.flight_mode = "PILOT"
                    self.bus.record_event(
                        t,
                        "FLIGHT",
                        "TargetUAVController",
                        "LANDING_ABORTED_REPLAY" if is_replay_active else "LANDING_ABORTED_GNSS",
                        "Helipad auto-landing disrupted by replayed C2 commands"
                        if is_replay_active
                        else "Helipad auto-landing disrupted by GNSS navigation divergence",
                    )
                else:
                    vel_land, completed = self._step_helipad_precision_landing(truth, final_wp, t, dt)
                    self._pilot_hold_anchor = self.p_reported
                    if completed:
                        self.pilot_auto_land = False
                        self.flight_mode = "PILOT"
                    return vel_land, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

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

            # Manual touchdown directly on the green H helipad completes the mission!
            pad_h_err = math.hypot(truth.position.x - final_wp.x, truth.position.y - final_wp.y)
            if pad_h_err <= self.cfg.site.target_radius and truth.position.z <= 0.25:
                self.landed = True
                if self.completion_time_s is None:
                    self.completion_time_s = t
                    self.bus.record_event(
                        t,
                        "FLIGHT",
                        "TargetUAVController",
                        "MISSION_ACTION_COMPLETE",
                        "Pilot landed cleanly on the green H helipad at (0.0, 0.0, 0.0)",
                    )
            elif vec_dist(truth.position, final_wp) <= self.cfg.site.target_radius + 1.5:
                self.hover_timer_s = min(self.cfg.site.mission_hover_duration, self.hover_timer_s + dt)
            else:
                self.hover_timer_s = max(0.0, self.hover_timer_s - dt * 0.5)

            return total_vel, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        # --- Autonomous SCRIPTED / WAYPOINT Mode ---
        if self.flight_mode == "CONTINGENCY_HOVER":
            self.flight_mode = "SCRIPTED"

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

        final_wp = Vec3(*self.cfg.site.target_waypoint)
        true_h_err = math.hypot(truth.position.x - final_wp.x, truth.position.y - final_wp.y)
        est_h_err = math.hypot(self.p_reported.x - final_wp.x, self.p_reported.y - final_wp.y)
        filt_h_err = math.hypot(self._nav_filt.x - final_wp.x, self._nav_filt.y - final_wp.y)
        horiz_speed = math.hypot(truth.velocity.x, truth.velocity.y)

        # Phase 1 -> 2 -> 3: Approach (0,0,18) -> Align precisely over center of green H -> Smooth vertical landing to (0,0,0)
        if self.landing_active:
            # If a cyberattack pulls the UAV away from the helipad or replays an earlier waypoint during descent, abort landing safely
            if (
                true_h_err > self.cfg.site.target_radius + 1.2
                or filt_h_err > self.cfg.site.target_radius + 2.0
                or est_h_err > self.cfg.site.target_radius + 3.0
                or vec_dist(guided_target, final_wp) > 3.0
            ):
                self.landing_active = False
                self._align_timer_s = 0.0
                self.flight_mode = "SCRIPTED"
                self.bus.record_event(
                    t,
                    "FLIGHT",
                    "TargetUAVController",
                    "HELIPAD_LANDING_ABORTED",
                    f"Aborted vertical descent due to drift or replayed target (true_err={true_h_err:.2f} m, tgt_err={vec_dist(guided_target, final_wp):.1f} m)",
                )
                vel_cmd = self._p_control_to(guided_target, max_speed=8.5)
                return vel_cmd, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

            vel_land, completed = self._step_helipad_precision_landing(truth, final_wp, t, dt)
            if completed:
                self.flight_mode = "MISSION_COMPLETE"
            return vel_land, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        # Once at the target point (0, 0, 18) with downward visual lock on the green H directly below:
        # align using the UAV's filtered GNSS navigation estimate (so GNSS spoofing genuinely diverts alignment),
        # then begin controlled vertical descent past 18 m to (0, 0, 0).
        if (
            is_final_wp
            and vec_dist(guided_target, final_wp) <= 3.0
            and true_h_err <= self.cfg.site.target_radius
            and est_h_err <= self.cfg.site.target_radius + 1.5
        ):
            # Critically-damped PI horizontal alignment driven by filtered GNSS estimate (_nav_filt)
            ex = final_wp.x - self._nav_filt.x
            ey = final_wp.y - self._nav_filt.y
            ez = final_wp.z - self._nav_filt.z
            self._land_int_x = clamp(self._land_int_x + ex * dt, -1.8, 1.8)
            self._land_int_y = clamp(self._land_int_y + ey * dt, -1.8, 1.8)
            vx = clamp(ex * 1.35 + self._land_int_x * 0.30 - truth.velocity.x * 0.22, -2.6, 2.6)
            vy = clamp(ey * 1.35 + self._land_int_y * 0.30 - truth.velocity.y * 0.22, -2.6, 2.6)
            vz = clamp(ez * 1.15, -2.2, 2.2)
            if filt_h_err <= 0.55 and true_h_err <= 0.75 and abs(ez) <= 1.2 and horiz_speed <= 0.90:
                self._align_timer_s += dt
                self.hover_timer_s = min(self.cfg.site.mission_hover_duration, self._align_timer_s)
                if self._align_timer_s >= 0.7:
                    self.landing_active = True
                    self.flight_mode = "LANDING"
                    self.bus.record_event(
                        t,
                        "FLIGHT",
                        "TargetUAVController",
                        "HELIPAD_LANDING_STARTED",
                        f"Aligned over green H helipad center ({truth.position.x:.2f}, {truth.position.y:.2f}, {truth.position.z:.1f}); descending to (0, 0, 0)",
                    )
            else:
                self._align_timer_s = max(0.0, self._align_timer_s - dt * 0.5)
            return Vec3(vx, vy, vz), self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

        self._align_timer_s = max(0.0, self._align_timer_s - dt * 0.5)
        self._land_int_x *= 0.9
        self._land_int_y *= 0.9
        self.hover_timer_s = max(0.0, self.hover_timer_s - dt * 0.5)
        vel_cmd = self._p_control_to(guided_target, max_speed=8.5)
        return vel_cmd, self.last_yaw_deg, rx_pkt, dropped_or_altered, seq_anomaly

    def _step_helipad_precision_landing(
        self,
        truth: UAVState,
        pad_target: Vec3,
        time_s: float,
        dt: float,
    ) -> Tuple[Vec3, bool]:
        """Align precisely over (pad_target.x, pad_target.y) using filtered GNSS and descend vertically to z = 0.0."""
        ex = pad_target.x - self._nav_filt.x
        ey = pad_target.y - self._nav_filt.y
        filt_h_err = math.hypot(ex, ey)
        true_h_err = math.hypot(pad_target.x - truth.position.x, pad_target.y - truth.position.y)
        z_true = truth.position.z
        z_est = self._nav_filt.z

        # Critically-damped PI horizontal centering driven by filtered GNSS estimate (_nav_filt)
        if filt_h_err < 3.5:
            self._land_int_x = clamp(self._land_int_x + ex * dt, -1.8, 1.8)
            self._land_int_y = clamp(self._land_int_y + ey * dt, -1.8, 1.8)
        vx = clamp(ex * 1.40 + self._land_int_x * 0.34 - truth.velocity.x * 0.25, -2.8, 2.8)
        vy = clamp(ey * 1.40 + self._land_int_y * 0.34 - truth.velocity.y * 0.25, -2.8, 2.8)

        # If not yet centered over the H (e.g. pilot clicked Land from 10 m away or GNSS pushed off-center), center before descending
        if filt_h_err > 0.65 and z_true > 1.5:
            vz = clamp((min(z_est, pad_target.z) - z_est) * 0.8, -0.5, 1.0)
            return Vec3(vx, vy, vz), False

        # Touchdown on the center of the green H at (0, 0, 0) (physical contact + pad alignment check)
        if z_true <= 0.08 and true_h_err <= 0.65:
            self.landed = True
            self.landing_active = False
            self.hover_timer_s = self.cfg.site.mission_hover_duration
            if self.completion_time_s is None:
                self.completion_time_s = time_s
                self.bus.record_event(
                    time_s,
                    "FLIGHT",
                    "TargetUAVController",
                    "MISSION_ACTION_COMPLETE",
                    f"Landed precisely on green H helipad center ({truth.position.x:.2f}, {truth.position.y:.2f}, {truth.position.z:.2f})",
                )
            return Vec3(0.0, 0.0, 0.0), True

        # Smooth, controlled vertical descent past 18 m all the way down to ground level (z = 0)
        if z_est > 4.0:
            vz = -2.2
        else:
            vz = -clamp(0.45 + z_est * 0.44, 0.45, 2.2)
        return Vec3(vx, vy, vz), False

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
