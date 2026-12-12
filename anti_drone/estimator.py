"""Onboard UAV Extended Kalman Filter (EKF) state estimator.

Fuses noisy IMU specific force & angular rates, atmospheric barometer altitude,
magnetometer heading, and 5 Hz GNSS position + Doppler velocity measurements.
Implements chi-square (NIS) innovation gating, GNSS glitch rejection, barometer-
anchored vertical estimation, and configurable PX4-style persistent-lock reset.

Strictly isolated from CyberattackEffectSimulator and ground truth.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from .config import ScenarioConfig
from .event_bus import TelemetryEventBus
from .models import Attitude, Vec3, clamp
from .sensors import GRAVITY_MPS2, SensorBundle, rotate_body_to_world, rotate_world_to_body


def _wrap_rad(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


class _AxisKalman:
    """3-state linear Kalman filter for one ENU axis: x = [pos, vel, accel_bias]."""

    def __init__(self, pos: float = 0.0, vel: float = 0.0) -> None:
        self.p = pos
        self.v = vel
        self.ba = 0.0
        # Symmetric 3x3 covariance P
        self.p00 = 0.25
        self.p01 = 0.0
        self.p02 = 0.0
        self.p11 = 0.16
        self.p12 = 0.0
        self.p22 = 0.01

    def reset(self, pos: float, vel: float = 0.0, pos_var: float = 0.25, vel_var: float = 0.16) -> None:
        self.p = pos
        self.v = vel
        self.ba = 0.0
        self.p00 = pos_var
        self.p01 = 0.0
        self.p02 = 0.0
        self.p11 = vel_var
        self.p12 = 0.0
        self.p22 = 0.01

    def predict(self, accel_meas: float, dt: float, sigma_a: float = 0.55, sigma_ba: float = 0.025) -> None:
        dt2 = dt * dt
        half_dt2 = 0.5 * dt2
        a_corr = accel_meas - self.ba
        self.p += self.v * dt + half_dt2 * a_corr
        self.v += a_corr * dt

        # F = [[1, dt, -0.5*dt^2], [0, 1, -dt], [0, 0, 1]]
        p00, p01, p02 = self.p00, self.p01, self.p02
        p11, p12, p22 = self.p11, self.p12, self.p22

        # M = F @ P
        m00 = p00 + dt * p01 - half_dt2 * p02
        m01 = p01 + dt * p11 - half_dt2 * p12
        m02 = p02 + dt * p12 - half_dt2 * p22
        m10 = p01 - dt * p02
        m11 = p11 - dt * p12
        m12 = p12 - dt * p22
        m20 = p02
        m21 = p12
        m22 = p22

        # P_new = M @ F^T + Q
        qa = sigma_a * sigma_a
        qba = sigma_ba * sigma_ba * dt
        q00 = 0.25 * qa * dt2 * dt2 + 1e-6 * dt
        q01 = 0.5 * qa * dt2 * dt
        q11 = qa * dt2 + 1e-5 * dt

        n00 = m00 + dt * m01 - half_dt2 * m02 + q00
        n01 = m01 - dt * m02 + q01
        n02 = m02
        n11 = m11 - dt * m12 + q11
        n12 = m12
        n22 = m22 + qba

        # Cap dead-reckoning variance to keep numerical conditioning healthy
        self.p00 = clamp(n00, 1e-6, 1e4)
        self.p01 = clamp(n01, -500.0, 500.0)
        self.p02 = clamp(n02, -50.0, 50.0)
        self.p11 = clamp(n11, 1e-6, 400.0)
        self.p12 = clamp(n12, -20.0, 20.0)
        self.p22 = clamp(n22, 1e-6, 0.25)

    def update_pos(self, z_meas: float, r_var: float) -> Tuple[float, float]:
        """Scalar Joseph-form position update (H = [1, 0, 0]). Returns (innov, nis)."""
        y = z_meas - self.p
        s = max(1e-9, self.p00 + r_var)
        nis = (y * y) / s
        k0 = self.p00 / s
        k1 = self.p01 / s
        k2 = self.p02 / s

        self.p += k0 * y
        self.v += k1 * y
        self.ba = clamp(self.ba + k2 * y, -1.2, 1.2)

        # Joseph form: P = (I - K H) P (I - K H)^T + R K K^T
        a = 1.0 - k0
        p00, p01, p02 = self.p00, self.p01, self.p02
        p11, p12, p22 = self.p11, self.p12, self.p22

        # B = (I - K H) P
        b00, b01, b02 = a * p00, a * p01, a * p02
        b10, b11, b12 = p01 - k1 * p00, p11 - k1 * p01, p12 - k1 * p02
        b20, b21, b22 = p02 - k2 * p00, p12 - k2 * p01, p22 - k2 * p02

        # P_new = B (I - K H)^T + R K K^T
        self.p00 = max(1e-6, a * b00 + r_var * k0 * k0)
        self.p01 = b01 - k1 * b00 + r_var * k0 * k1
        self.p02 = b02 - k2 * b00 + r_var * k0 * k2
        self.p11 = max(1e-6, b11 - k1 * b10 + r_var * k1 * k1)
        self.p12 = b12 - k2 * b10 + r_var * k1 * k2
        self.p22 = max(1e-6, b22 - k2 * b20 + r_var * k2 * k2)
        return y, nis

    def update_vel(self, v_meas: float, r_var: float) -> Tuple[float, float]:
        """Scalar Joseph-form velocity update (H = [0, 1, 0]). Returns (innov, nis)."""
        y = v_meas - self.v
        s = max(1e-9, self.p11 + r_var)
        nis = (y * y) / s
        k0 = self.p01 / s
        k1 = self.p11 / s
        k2 = self.p12 / s

        self.p += k0 * y
        self.v += k1 * y
        self.ba = clamp(self.ba + k2 * y, -1.2, 1.2)

        a = 1.0 - k1
        p00, p01, p02 = self.p00, self.p01, self.p02
        p11, p12, p22 = self.p11, self.p12, self.p22

        # B = (I - K H) P
        b00, b01, b02 = p00 - k0 * p01, p01 - k0 * p11, p02 - k0 * p12
        b10, b11, b12 = a * p01, a * p11, a * p12
        b20, b21, b22 = p02 - k2 * p01, p12 - k2 * p11, p22 - k2 * p12

        # P_new = B (I - K H)^T + R K K^T
        self.p00 = max(1e-6, b00 - k0 * b01 + r_var * k0 * k0)
        self.p01 = a * b01 + r_var * k0 * k1
        self.p02 = b02 - k2 * b01 + r_var * k0 * k2
        self.p11 = max(1e-6, a * b11 + r_var * k1 * k1)
        self.p12 = b12 - k2 * b11 + r_var * k1 * k2
        self.p22 = max(1e-6, b22 - k2 * b21 + r_var * k2 * k2)
        return y, nis


@dataclass(frozen=True)
class EkfDiagnostics:
    gnss_fix_valid: bool
    gnss_satellites: int
    gnss_hdop: float
    gnss_sky_occlusion: float
    gnss_glitch_active: bool
    gnss_rejected_count: int
    gnss_vel_rejected_count: int
    gnss_vert_rejected_count: int
    gnss_reset_count: int
    pos_innovation_m: float
    vel_innovation_mps: float
    pos_nis: float
    vel_nis: float
    baro_alt_m: float
    baro_gnss_diff_m: float
    pos_std_xy_m: float

    def to_dict(self) -> Dict[str, Any]:
        return {
            "gnss_fix_valid": self.gnss_fix_valid,
            "gnss_satellites": self.gnss_satellites,
            "gnss_hdop": round(self.gnss_hdop, 2),
            "gnss_sky_occlusion": round(self.gnss_sky_occlusion, 2),
            "gnss_glitch_active": self.gnss_glitch_active,
            "gnss_rejected_count": self.gnss_rejected_count,
            "gnss_vel_rejected_count": self.gnss_vel_rejected_count,
            "gnss_vert_rejected_count": self.gnss_vert_rejected_count,
            "gnss_reset_count": self.gnss_reset_count,
            "pos_innovation_m": round(self.pos_innovation_m, 3),
            "vel_innovation_mps": round(self.vel_innovation_mps, 3),
            "pos_nis": round(self.pos_nis, 2),
            "vel_nis": round(self.vel_nis, 2),
            "baro_alt_m": round(self.baro_alt_m, 3),
            "baro_gnss_diff_m": round(self.baro_gnss_diff_m, 3),
            "pos_std_xy_m": round(self.pos_std_xy_m, 3),
        }


@dataclass(frozen=True)
class EstimatedState:
    time_s: float
    position: Vec3
    velocity: Vec3
    attitude: Attitude
    diagnostics: EkfDiagnostics


class OnboardEKF:
    """Onboard GNSS-aided INS / Barometer-anchored EKF."""

    def __init__(self, config: ScenarioConfig, bus: TelemetryEventBus) -> None:
        self.cfg = config
        self.bus = bus
        self._x = _AxisKalman()
        self._y = _AxisKalman()
        self._z = _AxisKalman()
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = math.radians(35.0)
        self._bg_x = 0.0
        self._bg_y = 0.0
        self._prev_ekf_v = Vec3()
        self._a_kin_world = Vec3()
        self._last_gnss_time_s = -1.0
        self._gnss_reject_duration_s = 0.0
        self._glitch_logged = False
        self._gnss_fix_valid = True
        self._gnss_satellites = 12
        self._gnss_hdop = 0.9
        self._gnss_sky_occlusion = 0.0
        self._gnss_glitch_active = False
        self._gnss_rejected_count = 0
        self._gnss_vel_rejected_count = 0
        self._gnss_vert_rejected_count = 0
        self._gnss_reset_count = 0
        self._last_pos_innov_m = 0.0
        self._last_vel_innov_mps = 0.0
        self._last_pos_nis = 0.0
        self._last_vel_nis = 0.0
        self._last_baro_alt_m = 0.0
        self._last_baro_gnss_diff_m = 0.0
        self.reset(config)

    def reset(
        self,
        config: Optional[ScenarioConfig] = None,
        start_pos: Optional[Vec3] = None,
        start_vel: Optional[Vec3] = None,
        start_att: Optional[Attitude] = None,
    ) -> None:
        if config is not None:
            self.cfg = config
        p0 = start_pos if start_pos is not None else Vec3(*self.cfg.site.default_start)
        v0 = start_vel if start_vel is not None else Vec3()
        att0 = start_att if start_att is not None else Attitude(0.0, 0.0, 35.0)
        self._x.reset(p0.x, v0.x)
        self._y.reset(p0.y, v0.y)
        self._z.reset(p0.z, v0.z)
        self._roll = math.radians(att0.roll_deg)
        self._pitch = math.radians(att0.pitch_deg)
        self._yaw = math.radians(att0.yaw_deg)
        self._bg_x = 0.0
        self._bg_y = 0.0
        self._prev_ekf_v = Vec3(v0.x, v0.y, v0.z)
        self._a_kin_world = Vec3()
        self._last_gnss_time_s = -1.0
        self._gnss_reject_duration_s = 0.0
        self._glitch_logged = False
        self._gnss_fix_valid = True
        self._gnss_satellites = 12
        self._gnss_hdop = 0.9
        self._gnss_sky_occlusion = 0.0
        self._gnss_glitch_active = False
        self._gnss_rejected_count = 0
        self._gnss_vel_rejected_count = 0
        self._gnss_vert_rejected_count = 0
        self._gnss_reset_count = 0
        self._last_pos_innov_m = 0.0
        self._last_vel_innov_mps = 0.0
        self._last_pos_nis = 0.0
        self._last_vel_nis = 0.0
        self._last_baro_alt_m = p0.z
        self._last_baro_gnss_diff_m = 0.0

    def sync_state(
        self,
        position: Vec3,
        velocity: Optional[Vec3] = None,
        attitude: Optional[Attitude] = None,
    ) -> None:
        """Re-initialize EKF kinematic state (used for manual reset or test teleport)."""
        v0 = velocity if velocity is not None else Vec3(self._x.v, self._y.v, self._z.v)
        self._x.reset(position.x, v0.x)
        self._y.reset(position.y, v0.y)
        self._z.reset(position.z, v0.z)
        if attitude is not None:
            self._roll = math.radians(attitude.roll_deg)
            self._pitch = math.radians(attitude.pitch_deg)
            self._yaw = math.radians(attitude.yaw_deg)
        self._bg_x = 0.0
        self._bg_y = 0.0
        self._prev_ekf_v = Vec3(v0.x, v0.y, v0.z)
        self._a_kin_world = Vec3()
        self._gnss_reject_duration_s = 0.0
        self._gnss_glitch_active = False
        self._glitch_logged = False

    @property
    def position(self) -> Vec3:
        return Vec3(self._x.p, self._y.p, max(0.0, self._z.p))

    @property
    def velocity(self) -> Vec3:
        return Vec3(self._x.v, self._y.v, self._z.v)

    @property
    def attitude(self) -> Attitude:
        return Attitude(
            roll_deg=math.degrees(self._roll),
            pitch_deg=math.degrees(self._pitch),
            yaw_deg=math.degrees(self._yaw) % 360.0,
        )

    def current_state(self, time_s: float) -> EstimatedState:
        diag = EkfDiagnostics(
            gnss_fix_valid=self._gnss_fix_valid,
            gnss_satellites=self._gnss_satellites,
            gnss_hdop=self._gnss_hdop,
            gnss_sky_occlusion=self._gnss_sky_occlusion,
            gnss_glitch_active=self._gnss_glitch_active,
            gnss_rejected_count=self._gnss_rejected_count,
            gnss_vel_rejected_count=self._gnss_vel_rejected_count,
            gnss_vert_rejected_count=self._gnss_vert_rejected_count,
            gnss_reset_count=self._gnss_reset_count,
            pos_innovation_m=self._last_pos_innov_m,
            vel_innovation_mps=self._last_vel_innov_mps,
            pos_nis=self._last_pos_nis,
            vel_nis=self._last_vel_nis,
            baro_alt_m=self._last_baro_alt_m,
            baro_gnss_diff_m=self._last_baro_gnss_diff_m,
            pos_std_xy_m=math.sqrt(max(1e-6, 0.5 * (self._x.p00 + self._y.p00))),
        )
        return EstimatedState(
            time_s=time_s,
            position=self.position,
            velocity=self.velocity,
            attitude=self.attitude,
            diagnostics=diag,
        )

    def update(self, sensors: SensorBundle, dt: float) -> EstimatedState:
        """Run one EKF predict + Baro/Mag + optional 5 Hz GNSS update cycle."""
        t = sensors.time_s

        # 1. Attitude estimation: integrate bias-compensated IMU gyro and align
        #    roll/pitch to the acceleration-compensated gravity vector (Mahony PI
        #    complementary filter). Avoids any circular gate on estimated attitude
        #    so gyro bias cannot cause unbounded roll/pitch drift over long flights.
        g_body = sensors.imu.gyro_body_rps
        gx = g_body.x - self._bg_x
        gy = g_body.y - self._bg_y
        self._roll = clamp(self._roll + gx * dt, math.radians(-45.0), math.radians(45.0))
        self._pitch = clamp(self._pitch + gy * dt, math.radians(-45.0), math.radians(45.0))
        self._yaw = (self._yaw + g_body.z * dt) % (2.0 * math.pi)

        ab = sensors.imu.accel_body
        a_kin_body = rotate_world_to_body(self._a_kin_world, self._roll, self._pitch, self._yaw)
        g_meas = Vec3(ab.x - a_kin_body.x, ab.y - a_kin_body.y, ab.z - a_kin_body.z)
        g_norm = math.sqrt(g_meas.x * g_meas.x + g_meas.y * g_meas.y + g_meas.z * g_meas.z)
        a_kin_mag = math.sqrt(
            self._a_kin_world.x * self._a_kin_world.x
            + self._a_kin_world.y * self._a_kin_world.y
            + self._a_kin_world.z * self._a_kin_world.z
        )
        gyro_norm = math.sqrt(gx * gx + gy * gy)
        if abs(g_norm - GRAVITY_MPS2) < 0.75 and g_meas.z > 2.0 and gyro_norm < 0.60 and a_kin_mag < 2.2:
            roll_acc = math.atan2(g_meas.y, g_meas.z)
            pitch_acc = math.atan2(-g_meas.x, math.sqrt(g_meas.y * g_meas.y + g_meas.z * g_meas.z))
            weight = clamp(1.0 - a_kin_mag / 2.5, 0.25, 1.0)
            e_roll = _wrap_rad(roll_acc - self._roll)
            e_pitch = _wrap_rad(pitch_acc - self._pitch)
            k_att = clamp((dt / 1.5) * weight, 0.0, 0.25)
            self._roll = clamp(self._roll + k_att * e_roll, math.radians(-45.0), math.radians(45.0))
            self._pitch = clamp(self._pitch + k_att * e_pitch, math.radians(-45.0), math.radians(45.0))
            if a_kin_mag < 1.0 and gyro_norm < 0.25:
                k_bi = 0.04 * dt * weight
                self._bg_x = clamp(self._bg_x - k_bi * e_roll, -0.03, 0.03)
                self._bg_y = clamp(self._bg_y - k_bi * e_pitch, -0.03, 0.03)

        yaw_mag = math.radians(sensors.mag.yaw_deg)
        k_mag = clamp(dt / 0.8, 0.0, 0.35)
        self._yaw = (self._yaw + k_mag * _wrap_rad(yaw_mag - self._yaw)) % (2.0 * math.pi)

        # 2. Recompute world-frame acceleration with updated estimated attitude
        sf_world = rotate_body_to_world(ab, self._roll, self._pitch, self._yaw)
        ax_meas = sf_world.x
        ay_meas = sf_world.y
        az_meas = sf_world.z - GRAVITY_MPS2

        # 3. EKF inertial prediction (NEVER uses ground-truth velocity!)
        self._x.predict(ax_meas, dt)
        self._y.predict(ay_meas, dt)
        self._z.predict(az_meas, dt)

        # 4. Barometer primary vertical fusion (unspoofable atmospheric pressure)
        self._last_baro_alt_m = sensors.baro.altitude_m
        r_baro = max(0.06, (self.cfg.baro_noise_std * 1.4) ** 2)
        self._z.update_pos(sensors.baro.altitude_m, r_baro)
        if self._z.p < 0.0:
            self._z.p = 0.0

        # 5. GNSS update (at 5 Hz when a GNSS epoch arrives)
        did_pos_reset = False
        gnss = sensors.gnss
        if gnss is not None:
            gnss_dt = (t - self._last_gnss_time_s) if self._last_gnss_time_s >= 0.0 else (1.0 / max(1.0, self.cfg.gnss_rate_hz))
            self._last_gnss_time_s = t
            self._gnss_fix_valid = gnss.fix_valid
            self._gnss_satellites = gnss.satellites
            self._gnss_hdop = gnss.hdop
            self._gnss_sky_occlusion = gnss.sky_occlusion

            if gnss.fix_valid:
                self._last_baro_gnss_diff_m = gnss.position.z - sensors.baro.altitude_m

                r_px = max(0.42, gnss.pos_std_xy * gnss.hdop) ** 2
                r_py = r_px
                r_pz = max(1.25, gnss.pos_std_z * gnss.vdop) ** 2
                r_vx = max(0.22, gnss.vel_std_xy * gnss.hdop) ** 2
                r_vy = r_vx
                r_vz = max(0.35, gnss.vel_std_z * gnss.vdop) ** 2

                # 2D horizontal position innovation & chi-square NIS
                yx = gnss.position.x - self._x.p
                yy = gnss.position.y - self._y.p
                sx = max(1e-9, self._x.p00 + r_px)
                sy = max(1e-9, self._y.p00 + r_py)
                nis_pos_xy = (yx * yx) / sx + (yy * yy) / sy
                self._last_pos_innov_m = math.hypot(yx, yy)
                self._last_pos_nis = nis_pos_xy

                # 2D horizontal velocity innovation & chi-square NIS
                yvx = gnss.velocity.x - self._x.v
                yvy = gnss.velocity.y - self._y.v
                svx = max(1e-9, self._x.p11 + r_vx)
                svy = max(1e-9, self._y.p11 + r_vy)
                nis_vel_xy = (yvx * yvx) / svx + (yvy * yvy) / svy
                self._last_vel_innov_mps = math.hypot(yvx, yvy)
                self._last_vel_nis = nis_vel_xy

                if nis_pos_xy <= self.cfg.ekf_gnss_pos_gate:
                    self._x.update_pos(gnss.position.x, r_px)
                    self._y.update_pos(gnss.position.y, r_py)
                    self._gnss_reject_duration_s = 0.0
                    self._gnss_glitch_active = False
                    self._glitch_logged = False
                else:
                    # Chi-square innovation gate rejected sudden GNSS jump!
                    self._gnss_rejected_count += 1
                    self._gnss_glitch_active = True
                    self._gnss_reject_duration_s += max(0.05, gnss_dt)
                    if not self._glitch_logged:
                        self._glitch_logged = True
                        self.bus.record_event(
                            t,
                            "FLIGHT",
                            "OnboardEKF",
                            "EKF_GNSS_GLITCH",
                            f"Rejected GNSS horizontal jump (innov={self._last_pos_innov_m:.1f} m, NIS={nis_pos_xy:.1f} > {self.cfg.ekf_gnss_pos_gate:.1f})",
                        )
                    # Optional PX4-style persistent-lock timeout reset (when no VIO/optical-flow fallback exists)
                    if (
                        self.cfg.ekf_allow_gnss_reset
                        and self._gnss_reject_duration_s >= self.cfg.ekf_gnss_reset_timeout_s
                        and gnss.satellites >= 6
                        and gnss.hdop <= 2.5
                    ):
                        self._x.reset(gnss.position.x, gnss.velocity.x, pos_var=4.0, vel_var=1.5)
                        self._y.reset(gnss.position.y, gnss.velocity.y, pos_var=4.0, vel_var=1.5)
                        self._gnss_reset_count += 1
                        self._gnss_reject_duration_s = 0.0
                        self._gnss_glitch_active = False
                        self._glitch_logged = False
                        did_pos_reset = True
                        self.bus.record_event(
                            t,
                            "FLIGHT",
                            "OnboardEKF",
                            "EKF_GNSS_POS_RESET",
                            f"Persistent GNSS lock exceeded {self.cfg.ekf_gnss_reset_timeout_s:.1f} s rejection timeout; reset horizontal EKF position and velocity",
                        )

                # Horizontal Doppler velocity fusion (independently gated)
                if did_pos_reset or nis_vel_xy <= self.cfg.ekf_gnss_vel_gate:
                    self._x.update_vel(gnss.velocity.x, r_vx)
                    self._y.update_vel(gnss.velocity.y, r_vy)
                else:
                    self._gnss_vel_rejected_count += 1

                # Vertical GNSS fusion (weakly weighted vs Barometer & gated against Z spoofing)
                yz = gnss.position.z - self._z.p
                sz = max(1e-9, self._z.p00 + r_pz)
                nis_pos_z = (yz * yz) / sz
                if nis_pos_z <= self.cfg.ekf_gnss_pos_gate:
                    self._z.update_pos(gnss.position.z, r_pz)
                else:
                    self._gnss_vert_rejected_count += 1

                yvz = gnss.velocity.z - self._z.v
                svz = max(1e-9, self._z.p11 + r_vz)
                if (yvz * yvz) / svz <= self.cfg.ekf_gnss_vel_gate:
                    self._z.update_vel(gnss.velocity.z, r_vz)

                if self._z.p < 0.0:
                    self._z.p = 0.0

        # 6. Update low-pass filtered kinematic acceleration from EKF velocity (no truth leakage)
        if did_pos_reset:
            self._a_kin_world = Vec3()
        elif dt > 1e-4:
            inv_dt = 1.0 / dt
            a_raw = Vec3(
                clamp((self._x.v - self._prev_ekf_v.x) * inv_dt, -6.0, 6.0),
                clamp((self._y.v - self._prev_ekf_v.y) * inv_dt, -6.0, 6.0),
                clamp((self._z.v - self._prev_ekf_v.z) * inv_dt, -5.0, 5.0),
            )
            alpha_ak = clamp(dt / 0.35, 0.0, 0.5)
            self._a_kin_world = Vec3(
                self._a_kin_world.x + alpha_ak * (a_raw.x - self._a_kin_world.x),
                self._a_kin_world.y + alpha_ak * (a_raw.y - self._a_kin_world.y),
                self._a_kin_world.z + alpha_ak * (a_raw.z - self._a_kin_world.z),
            )
        self._prev_ekf_v = Vec3(self._x.v, self._y.v, self._z.v)

        return self.current_state(t)
