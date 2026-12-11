"""PhonePilot: maps post-attack `phone_sensors` tilt & heading to virtual UAV setpoints.

Physical rationale:
- A quadrotor tilted by angle theta accelerates horizontally by approximately g * tan(theta).
- PhonePilot applies a first-order mapping from relative pitch/roll (measured relative to the
  ARM-captured neutral pose) with a 5 deg dead zone, saturating cleanly at max_speed_mps
  (default 9.5 m/s matching AERIS 6-DoF physics, configurable up to 15.0 m/s).
- Smartphone IMU accelerations are NEVER double-integrated for position (double integration
  drifts metres within seconds); UAV position always comes from the simulator.
- Stale phone stream watchdog: > stick_timeout_s (0.6 s) neutralizes sticks;
  > link_timeout_s (2.0 s) flags link_lost=True so AERIS's existing onboard
  CONTINGENCY_HOVER (2 s) and CONTINGENCY_RTH (5 s) failsafes activate safely.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from ..models import Vec3, clamp
from .channel import (
    PhoneSensorSample,
    quat_conjugate,
    quat_multiply,
    quat_normalize,
    quat_to_euler_deg,
)
from .protocol import BTN_ARM, BTN_CLIMB, BTN_DESCEND, BTN_DISARM


def _wrap_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class PhoneControlOutput:
    """Velocity/yaw setpoint emitted by PhonePilot in UAV body frame."""

    fwd_mps: float = 0.0
    right_mps: float = 0.0
    up_mps: float = 0.0
    yaw_rate_dps: float = 0.0
    rel_pitch_deg: float = 0.0
    rel_roll_deg: float = 0.0
    rel_yaw_deg: float = 0.0
    armed: bool = False
    stream_stale: bool = False
    link_lost: bool = False
    source_seq_anomaly: bool = False
    source_timestamp_s: Optional[float] = None


class PhonePilot:
    """Converts (post-attack) `phone_sensors` samples into `PILOT_VEL` setpoints."""

    def __init__(
        self,
        *,
        deadzone_deg: float = 5.0,
        full_tilt_deg: float = 30.0,
        max_speed_mps: float = 9.5,
        climb_speed_mps: float = 2.0,
        kp_yaw: float = 2.5,
        max_yaw_rate_dps: float = 90.0,
        stick_timeout_s: float = 0.6,
        link_timeout_s: float = 2.0,
    ) -> None:
        self.deadzone_deg = float(deadzone_deg)
        self.full_tilt_deg = max(self.deadzone_deg + 5.0, float(full_tilt_deg))
        self.max_speed_mps = float(max_speed_mps)
        self.climb_speed_mps = float(climb_speed_mps)
        self.kp_yaw = float(kp_yaw)
        self.max_yaw_rate_dps = float(max_yaw_rate_dps)
        self.stick_timeout_s = float(stick_timeout_s)
        self.link_timeout_s = float(link_timeout_s)

        self.armed: bool = False
        self._neutral_quat: Optional[Tuple[float, float, float, float]] = None
        self._neutral_phone_heading_deg: float = 0.0
        self._neutral_uav_yaw_deg: float = 35.0
        self._last_rx_wall_s: Optional[float] = None
        self._last_output: PhoneControlOutput = PhoneControlOutput()

    def reset(self) -> None:
        self.armed = False
        self._neutral_quat = None
        self._neutral_phone_heading_deg = 0.0
        self._neutral_uav_yaw_deg = 35.0
        self._last_rx_wall_s = None
        self._last_output = PhoneControlOutput()

    def arm(self, sample: PhoneSensorSample, current_uav_yaw_deg: float) -> None:
        """Capture neutral pose and neutral heading from the current sample."""
        self._neutral_quat = quat_normalize(sample.quat_wxyz)
        az, _, _ = quat_to_euler_deg(self._neutral_quat)
        self._neutral_phone_heading_deg = az
        self._neutral_uav_yaw_deg = current_uav_yaw_deg % 360.0
        self.armed = True

    def disarm(self) -> None:
        self.armed = False
        self._neutral_quat = None

    def tilt_to_speed(self, tilt_deg: float) -> float:
        """Map relative tilt (deg) to horizontal speed (m/s) via deadzone + g*tan(theta) curve."""
        mag = abs(tilt_deg)
        if mag <= self.deadzone_deg:
            return 0.0
        span = self.full_tilt_deg - self.deadzone_deg
        eff = min(mag - self.deadzone_deg, span)
        norm = math.tan(math.radians(eff)) / math.tan(math.radians(span))
        speed = clamp(norm * self.max_speed_mps, 0.0, self.max_speed_mps)
        return speed if tilt_deg >= 0.0 else -speed

    def speed_to_equivalent_tilt(self, speed_mps: float) -> float:
        """Inverse of tilt_to_speed (atan(a/g) style) for displaying accepted command as equivalent tilt."""
        mag = abs(speed_mps)
        if mag < 0.05:
            return 0.0
        span = self.full_tilt_deg - self.deadzone_deg
        frac = clamp(mag / max(1e-6, self.max_speed_mps), 0.0, 1.0)
        eff = math.degrees(math.atan(frac * math.tan(math.radians(span))))
        tilt = self.deadzone_deg + eff
        return tilt if speed_mps >= 0.0 else -tilt

    def world_vel_to_equivalent_tilt(self, vel_world: Vec3, uav_yaw_deg: float) -> Tuple[float, float]:
        """Convert world-frame accepted velocity setpoint into equivalent body (pitch_deg, roll_deg)."""
        yaw_rad = math.radians(uav_yaw_deg)
        cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
        # World ENU -> Body (+Fwd, +Right): inverse of controller.py lines 211-212
        v_fwd = vel_world.x * cy + vel_world.y * sy
        v_right = vel_world.x * sy - vel_world.y * cy
        return (
            self.speed_to_equivalent_tilt(v_fwd),
            self.speed_to_equivalent_tilt(v_right),
        )

    def relative_orientation_deg(self, sample: PhoneSensorSample) -> Tuple[float, float, float]:
        """Return (rel_yaw_deg, rel_pitch_deg, rel_roll_deg) relative to armed neutral pose.

        Uses gravity-aligned intrinsic ZYX Euler differences rather than raw q_neutral^-1 * q_cur
        so turning around vertical gravity while holding the phone tilted comfortably at e.g. -50 deg
        pitch does NOT couple yaw into spurious roll/pitch commands.
        """
        cur_az, cur_pitch, cur_roll = quat_to_euler_deg(quat_normalize(sample.quat_wxyz))
        if self._neutral_quat is None:
            return (_wrap_deg(cur_az), cur_pitch, cur_roll)
        n_az, n_pitch, n_roll = quat_to_euler_deg(self._neutral_quat)
        rel_yaw = _wrap_deg(cur_az - n_az)
        rel_pitch = cur_pitch - n_pitch
        rel_roll = _wrap_deg(cur_roll - n_roll)
        return (rel_yaw, rel_pitch, rel_roll)

    @property
    def neutral_phone_heading_deg(self) -> float:
        return self._neutral_phone_heading_deg

    @property
    def neutral_uav_yaw_deg(self) -> float:
        return self._neutral_uav_yaw_deg

    def update(
        self,
        *,
        sample: Optional[PhoneSensorSample],
        seq_anomaly: bool,
        now_s: float,
        current_uav_yaw_deg: float,
        raw_button_flags: Optional[int] = None,
    ) -> PhoneControlOutput:
        """Compute body-frame control output from the latest delivered `phone_sensors` sample.

        `raw_button_flags` allows ARM/DISARM button presses on the physical phone to remain
        responsive even while sensor attitude samples are being replayed.
        """
        btn = raw_button_flags if raw_button_flags is not None else (sample.button_flags if sample is not None else 0)

        if sample is not None:
            self._last_rx_wall_s = now_s
            if btn & BTN_DISARM:
                self.disarm()
            elif (btn & BTN_ARM) and not self.armed:
                self.arm(sample, current_uav_yaw_deg)

        if self._last_rx_wall_s is None:
            out = PhoneControlOutput(armed=self.armed, stream_stale=False, link_lost=False)
            self._last_output = out
            return out

        silence_s = max(0.0, now_s - self._last_rx_wall_s)
        if silence_s > self.link_timeout_s:
            out = PhoneControlOutput(
                armed=self.armed,
                stream_stale=True,
                link_lost=True,
            )
            self._last_output = out
            return out

        if silence_s > self.stick_timeout_s:
            out = PhoneControlOutput(
                armed=self.armed,
                stream_stale=True,
                link_lost=False,
            )
            self._last_output = out
            return out

        if sample is None:
            # Brief inter-sample jitter (< stick_timeout_s): hold previous velocity smoothly
            # without repeating any one-shot seq_anomaly flag.
            prev = self._last_output
            out = PhoneControlOutput(
                fwd_mps=prev.fwd_mps,
                right_mps=prev.right_mps,
                up_mps=prev.up_mps,
                yaw_rate_dps=prev.yaw_rate_dps,
                rel_pitch_deg=prev.rel_pitch_deg,
                rel_roll_deg=prev.rel_roll_deg,
                rel_yaw_deg=prev.rel_yaw_deg,
                armed=self.armed,
                stream_stale=False,
                link_lost=False,
                source_seq_anomaly=prev.source_seq_anomaly,
                source_timestamp_s=prev.source_timestamp_s,
            )
            self._last_output = out
            return out

        if not self.armed:
            out = PhoneControlOutput(
                armed=False,
                stream_stale=False,
                link_lost=False,
                source_seq_anomaly=seq_anomaly,
                source_timestamp_s=sample.t_measured_s,
            )
            self._last_output = out
            return out

        rel_yaw, rel_pitch, rel_roll = self.relative_orientation_deg(sample)
        fwd = self.tilt_to_speed(rel_pitch)
        right = self.tilt_to_speed(rel_roll)

        up = 0.0
        if btn & BTN_CLIMB:
            up = self.climb_speed_mps
        elif btn & BTN_DESCEND:
            up = -self.climb_speed_mps

        # Desired UAV heading tracks phone heading relative to armed heading (rate-limited).
        cur_az, _, _ = quat_to_euler_deg(sample.quat_wxyz)
        delta_heading = _wrap_deg(cur_az - self._neutral_phone_heading_deg)
        # Note: phone compass azimuth increases clockwise while ENU yaw increases CCW;
        # we follow the same sign convention as quat_from_euler_deg (CCW yaw).
        desired_yaw = (self._neutral_uav_yaw_deg + delta_heading) % 360.0
        yaw_err = _wrap_deg(desired_yaw - current_uav_yaw_deg)
        yaw_rate = clamp(yaw_err * self.kp_yaw, -self.max_yaw_rate_dps, self.max_yaw_rate_dps)
        if abs(yaw_err) < 1.5:
            yaw_rate = 0.0

        out = PhoneControlOutput(
            fwd_mps=fwd,
            right_mps=right,
            up_mps=up,
            yaw_rate_dps=yaw_rate,
            rel_pitch_deg=rel_pitch,
            rel_roll_deg=rel_roll,
            rel_yaw_deg=rel_yaw,
            armed=True,
            stream_stale=False,
            link_lost=False,
            source_seq_anomaly=seq_anomaly,
            source_timestamp_s=sample.t_measured_s,
        )
        self._last_output = out
        return out
