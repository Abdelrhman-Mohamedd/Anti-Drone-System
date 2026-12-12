"""Target UAV guidance controller and C2 link receiver.

Strictly isolated from CyberattackEffectSimulator and physical ground truth:
this module consumes ONLY the onboard EKF EstimatedState and received C2
CommandPacket frames, mirroring real autopilot firmware architecture.
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from .config import ScenarioConfig
from .estimator import EstimatedState
from .event_bus import TelemetryEventBus
from .models import CommandPacket, Vec3, clamp, vec_dist, vec_sub


class UAVNavigationAndGuidance:
    """Models the unauthorized UAV's onboard C2 receiver and guidance controller."""

    def __init__(self, config: ScenarioConfig, bus: TelemetryEventBus) -> None:
        self.cfg = config
        self.bus = bus
        self.waypoints: List[Vec3] = [Vec3(*w) for w in config.site.default_waypoints]
        self.waypoint_index: int = 0
        self.flight_mode: str = "SCRIPTED"
        self._guided_mode: str = "SCRIPTED"
        self.pilot_session: bool = False
        self.hover_timer_s: float = 0.0
        self.completion_time_s: Optional[float] = None
        self.last_c2_rx_time_s: float = 0.0
        self.last_packet: Optional[CommandPacket] = None
        self.last_yaw_deg: float = 35.0
        # Mirrors the latest EKF-estimated position reported by the UAV
        self.p_reported: Vec3 = Vec3(*config.site.default_start)
        # Live PILOT body-frame stick input (+fwd, +right, +up in m/s) & yaw rate (deg/s)
        self.pilot_body_vel: Vec3 = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps: float = 0.0
        self._pilot_hold_anchor: Vec3 = Vec3(*config.site.default_start)
        self._pilot_hold_latched: bool = False
        self._last_rx_pilot_vel: Vec3 = Vec3(0.0, 0.0, 0.0)
        self._last_rx_yaw_rate: float = 0.0
        # Raw open-loop manual input (used only by explicit boundary/safety unit tests)
        self.manual_vel: Vec3 = Vec3(0.0, 0.0, 0.0)
        self.manual_yaw_rate: float = 0.0
        self._seq: int = 0
        self._prev_rx_seq: int = -1
        self._clean_rx_streak: int = 0
        self._last_unauth_rx_s: float = -1e9
        self._unauth_override_target: Optional[Vec3] = None
        self._unauth_override_mode: Optional[str] = None
        self._unauth_event_logged: Optional[str] = None
        self.last_command_response: Optional[dict] = None
        self._rth_latched: bool = False
        self._hover_logged: bool = False
        self._rth_logged: bool = False
        self._autonomous_loss_logged: bool = False
        self._low_batt_logged: bool = False
        self._replay_event_logged: Optional[str] = None
        self.replay_rejected_count: int = 0
        self._pilot_source_seq_anomaly: bool = False
        self._pilot_source_timestamp_s: Optional[float] = None
        self.pilot_link_lost: bool = False
        self.last_vel_cmd: Vec3 = Vec3(0.0, 0.0, 0.0)

    def reset(self, config: Optional[ScenarioConfig] = None, keep_pilot_mode: bool = False) -> None:
        if config is not None:
            self.cfg = config
        self.waypoints = [Vec3(*w) for w in self.cfg.site.default_waypoints]
        self.waypoint_index = 0
        self.pilot_session = keep_pilot_mode
        self._guided_mode = "SCRIPTED"
        self.flight_mode = "PILOT" if keep_pilot_mode else "SCRIPTED"
        self.hover_timer_s = 0.0
        self.completion_time_s = None
        self.last_c2_rx_time_s = 0.0
        self.last_packet = None
        self.last_yaw_deg = 35.0
        start = Vec3(*self.cfg.site.default_start)
        self.p_reported = start
        self.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps = 0.0
        self._pilot_hold_anchor = start
        self._pilot_hold_latched = True
        self._last_rx_pilot_vel = Vec3(0.0, 0.0, 0.0)
        self._last_rx_yaw_rate = 0.0
        self.manual_vel = Vec3(0.0, 0.0, 0.0)
        self.manual_yaw_rate = 0.0
        self._seq = 0
        self._prev_rx_seq = -1
        self._clean_rx_streak = 0
        self._last_unauth_rx_s = -1e9
        self._unauth_override_target = None
        self._unauth_override_mode = None
        self._unauth_event_logged = None
        self.last_command_response = None
        self._rth_latched = False
        self._hover_logged = False
        self._rth_logged = False
        self._autonomous_loss_logged = False
        self._low_batt_logged = False
        self._replay_event_logged = None
        self.replay_rejected_count = 0
        self._pilot_source_seq_anomaly = False
        self._pilot_source_timestamp_s = None
        self.pilot_link_lost = False
        self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)

    def set_waypoints(
        self,
        waypoints: List[Tuple[float, float, float]],
        preserve_progress: bool = False,
    ) -> None:
        if waypoints:
            new_waypoints = [Vec3(float(w[0]), float(w[1]), float(w[2])) for w in waypoints]
            same_prefix = (
                preserve_progress
                and bool(self.waypoints)
                and len(new_waypoints) >= len(self.waypoints)
                and all(vec_dist(self.waypoints[i], new_waypoints[i]) <= 1e-3 for i in range(len(self.waypoints)))
            )
            self.waypoints = new_waypoints
            if same_prefix:
                self.waypoint_index = min(self.waypoint_index, len(self.waypoints) - 1)
            else:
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
                self._rth_logged = False
                self._hover_logged = False
                self._unauth_override_target = None
                self._unauth_override_mode = None
            if mode == "PILOT" and current_pos is not None:
                self._pilot_hold_anchor = current_pos
                self._pilot_hold_latched = True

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
            self._pilot_hold_latched = False

    def clear_attack_latches_for_pilot(
        self,
        current_pos: Optional[Vec3] = None,
        time_s: Optional[float] = None,
    ) -> None:
        """Restore clean flight control when an operator manually stops an active demo effect."""
        self._rth_latched = False
        self._rth_logged = False
        self._hover_logged = False
        self._unauth_override_target = None
        self._unauth_override_mode = None
        self._unauth_event_logged = None
        self.last_command_response = None
        self._last_unauth_rx_s = -1e9
        self._clean_rx_streak = 0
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
            self._pilot_hold_latched = True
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
        self._pilot_hold_latched = False

    def descend(self) -> None:
        self.set_pilot_input(0.0, 0.0, -2.2)

    def hold(self) -> None:
        self.pilot_session = True
        self.flight_mode = "PILOT"
        self.pilot_body_vel = Vec3(0.0, 0.0, 0.0)
        self.pilot_yaw_rate_dps = 0.0
        self._pilot_hold_anchor = self.p_reported
        self._pilot_hold_latched = True

    def build_outgoing_c2(self, time_s: float) -> CommandPacket:
        """Build the legitimate ground-control packet before RF channel transmission."""
        self._seq += 1
        if self.pilot_session:
            yaw_rad = math.radians(self.last_yaw_deg)
            cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
            # Body (+Fwd, +Right, +Up) -> ENU World (+East, +North, +Up)
            vx_w = self.pilot_body_vel.x * cy + self.pilot_body_vel.y * sy
            vy_w = self.pilot_body_vel.x * sy - self.pilot_body_vel.y * cy
            vz_w = self.pilot_body_vel.z
            pkt_ts = self._pilot_source_timestamp_s if self._pilot_source_timestamp_s is not None else time_s
            return CommandPacket(
                seq=self._seq,
                timestamp_s=pkt_ts,
                command_type="PILOT_VEL",
                target_pos=self._pilot_hold_anchor,
                authenticated=True,
                vel_cmd=Vec3(vx_w, vy_w, vz_w),
                yaw_rate_dps=self.pilot_yaw_rate_dps,
            )
        active_wp = self.waypoints[min(self.waypoint_index, len(self.waypoints) - 1)]
        return CommandPacket(
            seq=self._seq,
            timestamp_s=time_s,
            command_type="WAYPOINT_TARGET",
            target_pos=active_wp,
            authenticated=True,
        )

    def step_control(
        self,
        time_s: float,
        dt: float,
        est: EstimatedState,
        rx_pkt: Optional[CommandPacket],
        nominal_pkt: Optional[CommandPacket] = None,
        allow_guided_recovery: bool = False,
        battery_soc: float = 1.0,
    ) -> Tuple[Vec3, float, bool]:
        """Compute desired velocity and yaw using ONLY EKF estimates and received C2 packets."""
        t = time_s
        self.p_reported = est.position

        # Raw open-loop MANUAL mode (used only by explicit unit tests)
        if self.flight_mode == "MANUAL" and not self.pilot_session:
            self.last_yaw_deg = (self.last_yaw_deg + self.manual_yaw_rate * dt) % 360.0
            self.last_vel_cmd = self.manual_vel
            return self.manual_vel, self.last_yaw_deg, False

        if self.flight_mode == "ABORTED":
            self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)
            return self.last_vel_cmd, self.last_yaw_deg, False

        if self.flight_mode == "MISSION_COMPLETE" and not self.pilot_session:
            self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)
            return self.last_vel_cmd, self.last_yaw_deg, False

        seq_anomaly = bool(self.pilot_session and self._pilot_source_seq_anomaly)
        if rx_pkt is not None:
            if not rx_pkt.authenticated:
                self._last_unauth_rx_s = t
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
                    self._clean_rx_streak = 0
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
                    "status": "REJECTED" if self.cfg.attack.target_requires_auth else "ACCEPTED",
                    "command": rx_pkt.command_type,
                    "time_s": t,
                }
                if self.cfg.attack.target_requires_auth and nominal_pkt is not None:
                    # Forged frame was rejected; continue executing concurrent legitimate C2 stream
                    self._prev_rx_seq = max(self._prev_rx_seq, nominal_pkt.seq)
                    self.last_c2_rx_time_s = t
                    self.last_packet = nominal_pkt
                    self._clean_rx_streak += 1
                    if nominal_pkt.command_type == "PILOT_VEL":
                        self._last_rx_pilot_vel = nominal_pkt.vel_cmd
                        self._last_rx_yaw_rate = nominal_pkt.yaw_rate_dps
                else:
                    self.last_c2_rx_time_s = t
            else:
                is_stale_or_replayed = (rx_pkt.seq <= self._prev_rx_seq) or ((t - rx_pkt.timestamp_s) > 1.5)
                if rx_pkt.seq <= self._prev_rx_seq:
                    seq_anomaly = True
                if self.cfg.attack.target_replay_protection and is_stale_or_replayed:
                    # Signed / monotonic replay protection drops stale or non-monotonic frames
                    self.replay_rejected_count += 1
                    if self._replay_event_logged != "REJECTED":
                        self._replay_event_logged = "REJECTED"
                        self.bus.record_event(
                            t,
                            "FLIGHT",
                            "TargetUAVController",
                            "REPLAY_CMD_REJECTED",
                            f"Dropped stale/replayed C2 frame seq={rx_pkt.seq} (replay protection enabled)",
                        )
                    if nominal_pkt is not None and nominal_pkt.seq > self._prev_rx_seq:
                        self._prev_rx_seq = max(self._prev_rx_seq, nominal_pkt.seq)
                        self.last_c2_rx_time_s = t
                        self.last_packet = nominal_pkt
                        self._clean_rx_streak += 1
                        if nominal_pkt.command_type == "PILOT_VEL":
                            self._last_rx_pilot_vel = nominal_pkt.vel_cmd
                            self._last_rx_yaw_rate = nominal_pkt.yaw_rate_dps
                else:
                    if seq_anomaly:
                        self._clean_rx_streak = 0
                        if self._replay_event_logged != "ACCEPTED":
                            self._replay_event_logged = "ACCEPTED"
                            self.bus.record_event(
                                t,
                                "FLIGHT",
                                "TargetUAVController",
                                "REPLAY_CMD_ACCEPTED",
                                f"Executed replayed C2 frame seq={rx_pkt.seq} (replay protection disabled)",
                            )
                    elif (t - rx_pkt.timestamp_s) < 0.5:
                        self._clean_rx_streak += 1
                        self._replay_event_logged = None
                    else:
                        self._clean_rx_streak = 0
                    self._prev_rx_seq = max(self._prev_rx_seq, rx_pkt.seq)
                    self.last_c2_rx_time_s = t
                    self.last_packet = rx_pkt
                    if rx_pkt.command_type == "PILOT_VEL":
                        self._last_rx_pilot_vel = rx_pkt.vel_cmd
                        self._last_rx_yaw_rate = rx_pkt.yaw_rate_dps
        else:
            self._clean_rx_streak = 0

        link_silence = t - self.last_c2_rx_time_s
        unauth_quiet = (t - self._last_unauth_rx_s) > 1.05

        # Legitimate GCS override of hijacked mode once rogue emitter stops dominating C2:
        # - If unauth_sticky_mode=False or gcs_supervisory_override=True: supervisory GCS
        #   detects mode divergence and commands resume once clean C2 resumes.
        # - If unauth_sticky_mode=True and gcs_supervisory_override=False: hijacked mode
        #   remains latched unless a live pilot actively pushes sticks on a clean link.
        if unauth_quiet:
            self._unauth_event_logged = None
        pilot_stick_override = (
            self.pilot_session
            and (
                math.hypot(self._last_rx_pilot_vel.x, self._last_rx_pilot_vel.y) > 0.05
                or abs(self._last_rx_pilot_vel.z) > 0.05
            )
        )
        can_clear_unauth = (
            (not self.cfg.attack.unauth_sticky_mode)
            or self.cfg.gcs_supervisory_override
            or pilot_stick_override
        )
        if (
            (self._unauth_override_target is not None or self._unauth_override_mode is not None)
            and unauth_quiet
            and self._clean_rx_streak >= 2
            and can_clear_unauth
        ):
            self._unauth_override_target = None
            self._unauth_override_mode = None
            if not self._rth_latched and link_silence < 2.0 and self.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "UNAUTH_DIVERT"):
                if self.pilot_session:
                    self.flight_mode = "PILOT"
                    self._pilot_hold_anchor = self.p_reported
                    self._pilot_hold_latched = True
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "PILOT_CONTROL_RESTORED", "C2 link clean; pilot regained control"
                    )
                else:
                    self.flight_mode = self._guided_mode
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "GUIDED_MISSION_RESUMED", "C2 link clean; guided mission resumed"
                    )

        # Recover from DoS/RTH failsafes once consecutive fresh authenticated C2 frames
        # resume after jamming ends (purely packet-driven; zero attack_sim visibility).
        can_recover_guided = allow_guided_recovery or self.cfg.gcs_supervisory_override
        if (self.pilot_session or can_recover_guided) and unauth_quiet and self._clean_rx_streak >= 2 and link_silence < 0.35:
            if (
                self._unauth_override_target is None
                and self._unauth_override_mode is None
                and self.flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "UNAUTH_DIVERT")
            ):
                self._rth_latched = False
                self._rth_logged = False
                self._hover_logged = False
                if self.pilot_session:
                    self.flight_mode = "PILOT"
                    self._pilot_hold_anchor = self.p_reported
                    self._pilot_hold_latched = True
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "PILOT_CONTROL_RESTORED", "C2 link clean; pilot regained control"
                    )
                else:
                    self.flight_mode = self._guided_mode
                    self.bus.record_event(
                        t, "FLIGHT", "TargetUAVController", "GUIDED_MISSION_RESUMED", "C2 link clean; guided mission resumed"
                    )

        # Low-battery RTH failsafe (independent of C2 / cyberattacks)
        if self.cfg.battery_failsafe_enabled and battery_soc <= self.cfg.low_battery_rth_soc:
            if not self._low_batt_logged:
                self._low_batt_logged = True
                self.bus.record_event(
                    t,
                    "FLIGHT",
                    "TargetUAVController",
                    "LOW_BATTERY_RTH",
                    f"Battery {battery_soc * 100.0:.1f}% <= {self.cfg.low_battery_rth_soc * 100.0:.0f}% threshold; initiating Return-To-Home",
                )
            self._rth_latched = True
            self.flight_mode = "CONTINGENCY_RTH"
            home = Vec3(*self.cfg.site.default_start)
            vel_out = self._p_control_to(home, max_speed=7.5)
            self.last_vel_cmd = vel_out
            return vel_out, self.last_yaw_deg, seq_anomaly

        # Contingency behavior on C2 link loss (DoS / Jamming):
        # Live PILOT flights always depend on C2; autonomous flights honor gcs_failsafe_enabled.
        failsafe_applies = self.pilot_session or self.cfg.gcs_failsafe_enabled
        if failsafe_applies:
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
                return vel_out, self.last_yaw_deg, seq_anomaly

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
                return self.last_vel_cmd, self.last_yaw_deg, seq_anomaly
        elif link_silence >= 2.0:
            if not self._autonomous_loss_logged:
                self._autonomous_loss_logged = True
                self.bus.record_event(
                    t,
                    "FLIGHT",
                    "TargetUAVController",
                    "GCS_LINK_LOST_AUTONOMOUS_CONTINUE",
                    f"GCS link lost ({link_silence:.1f}s) with gcs_failsafe disabled; continuing onboard mission",
                )
        else:
            self._autonomous_loss_logged = False

        # Forged unauthorized command override (RTH / HOVER / DIVERT)
        if self._unauth_override_target is not None:
            if self._unauth_override_mode == "HOVER":
                self.flight_mode = "CONTINGENCY_HOVER"
                self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)
                return self.last_vel_cmd, self.last_yaw_deg, seq_anomaly
            self.flight_mode = "CONTINGENCY_RTH" if self._unauth_override_mode == "RTH" else "UNAUTH_DIVERT"
            vel_out = self._p_control_to(self._unauth_override_target, max_speed=8.0)
            self.last_vel_cmd = vel_out
            return vel_out, self.last_yaw_deg, seq_anomaly

        self._hover_logged = False

        # --- Interactive PILOT Game Mode (Unified GPS-Assisted PosCtl + PosHold) ---
        # Zero attack visibility: moving sticks command EKF-referenced velocity (so GNSS
        # Doppler spoofing naturally deflects the drone via inner velocity feedback),
        # while released sticks engage GPS PosHold on EKF position (so GNSS position
        # spoofing naturally pulls the hovering drone off station).
        if self.pilot_session:
            if self.flight_mode == "CONTINGENCY_HOVER":
                self.flight_mode = "PILOT"

            cmd_v = self._last_rx_pilot_vel
            self.last_yaw_deg = (self.last_yaw_deg + self._last_rx_yaw_rate * dt) % 360.0
            stick_active = math.hypot(cmd_v.x, cmd_v.y) > 0.05 or abs(cmd_v.z) > 0.05

            if stick_active:
                self._pilot_hold_latched = False
                self._pilot_hold_anchor = est.position
                self.last_vel_cmd = cmd_v
                return cmd_v, self.last_yaw_deg, seq_anomaly

            est_speed = math.sqrt(est.velocity.x ** 2 + est.velocity.y ** 2 + est.velocity.z ** 2)
            if not self._pilot_hold_latched:
                if est_speed > 0.45:
                    self.last_vel_cmd = Vec3(0.0, 0.0, 0.0)
                    return self.last_vel_cmd, self.last_yaw_deg, seq_anomaly
                self._pilot_hold_anchor = est.position
                self._pilot_hold_latched = True

            err_anchor = vec_sub(self._pilot_hold_anchor, est.position)
            vx_corr = clamp(err_anchor.x * 0.85, -7.0, 7.0)
            vy_corr = clamp(err_anchor.y * 0.85, -7.0, 7.0)
            vz_corr = clamp(err_anchor.z * 0.90, -2.5, 2.5)
            self.last_vel_cmd = Vec3(vx_corr, vy_corr, vz_corr)
            return self.last_vel_cmd, self.last_yaw_deg, seq_anomaly

        # --- Autonomous SCRIPTED / WAYPOINT Mode ---
        if self.flight_mode == "CONTINGENCY_HOVER":
            self.flight_mode = self._guided_mode

        active_wp = self.waypoints[min(self.waypoint_index, len(self.waypoints) - 1)]
        # Onboard waypoints remain authoritative unless a non-protected C2 replay/command overrides
        if (
            rx_pkt is not None
            and rx_pkt.authenticated
            and not (self.cfg.attack.target_replay_protection and seq_anomaly)
        ):
            guided_target = rx_pkt.target_pos
        else:
            guided_target = active_wp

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
        return vel_cmd, self.last_yaw_deg, seq_anomaly

    def _p_control_to(self, target: Vec3, max_speed: float) -> Vec3:
        err = vec_sub(target, self.p_reported)
        horiz_d = math.hypot(err.x, err.y)
        if horiz_d > 2.5:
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
