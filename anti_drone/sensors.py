"""Onboard UAV physical sensor suite (IMU, Barometer, Magnetometer, 5 Hz GNSS receiver).

Models authentic physical sensor outputs with MEMS noise, slow bias random walk,
and 3D urban-canyon / overpass sky occlusion using the shared New York I-95
building geometry. Only the GNSS receiver RF front-end is exposed to synthetic
GNSS spoofing; IMU, barometer, and magnetometer remain physically unspoofable.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import TYPE_CHECKING, Dict, List, Optional, Tuple

from .attacks import CyberattackEffectSimulator
from .config import ScenarioConfig
from .geography import distance_to_footprint, load_world, nearby_collision_buildings
from .models import UAVState, Vec3, clamp

if TYPE_CHECKING:
    from .rf_channel import RfLinkState

GRAVITY_MPS2 = 9.81


def body_to_world_matrix(roll_rad: float, pitch_rad: float, yaw_rad: float) -> Tuple[Tuple[float, float, float], ...]:
    """Orthonormal rotation matrix R_b2w = Rz(yaw) @ Ry(pitch) @ Rx(roll).

    Matches RigidBody6DoFUAVBackend thrust axis exactly:
    col 2 (thrust +Z_b) = (cy*sp*cr + sy*sr, sy*sp*cr - cy*sr, cp*cr).
    """
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rotate_world_to_body(vec: Vec3, roll_rad: float, pitch_rad: float, yaw_rad: float) -> Vec3:
    r = body_to_world_matrix(roll_rad, pitch_rad, yaw_rad)
    return Vec3(
        r[0][0] * vec.x + r[1][0] * vec.y + r[2][0] * vec.z,
        r[0][1] * vec.x + r[1][1] * vec.y + r[2][1] * vec.z,
        r[0][2] * vec.x + r[1][2] * vec.y + r[2][2] * vec.z,
    )


def rotate_body_to_world(vec: Vec3, roll_rad: float, pitch_rad: float, yaw_rad: float) -> Vec3:
    r = body_to_world_matrix(roll_rad, pitch_rad, yaw_rad)
    return Vec3(
        r[0][0] * vec.x + r[0][1] * vec.y + r[0][2] * vec.z,
        r[1][0] * vec.x + r[1][1] * vec.y + r[1][2] * vec.z,
        r[2][0] * vec.x + r[2][1] * vec.y + r[2][2] * vec.z,
    )


@dataclass(frozen=True)
class ImuReading:
    time_s: float
    accel_body: Vec3  # Specific force in body frame (m/s^2); hover -> (0, 0, +g)
    gyro_body_rps: Vec3  # Body angular velocity (rad/s)


@dataclass(frozen=True)
class BaroReading:
    time_s: float
    altitude_m: float


@dataclass(frozen=True)
class MagReading:
    time_s: float
    yaw_deg: float


@dataclass(frozen=True)
class GnssReading:
    time_s: float
    position: Vec3
    velocity: Vec3
    fix_valid: bool
    hdop: float
    vdop: float
    satellites: int
    pos_std_xy: float
    pos_std_z: float
    vel_std_xy: float
    vel_std_z: float
    sky_occlusion: float


@dataclass(frozen=True)
class SensorBundle:
    time_s: float
    imu: ImuReading
    baro: BaroReading
    mag: MagReading
    gnss: Optional[GnssReading]


class UAVSensorSuite:
    """Generates realistic onboard UAV sensor measurements from ground truth."""

    def __init__(self, config: ScenarioConfig) -> None:
        self.cfg = config
        self._rng = random.Random(config.seed + 101)
        self._accel_bias = Vec3()
        self._gyro_bias_rps = Vec3()
        self._baro_bias_m = 0.0
        self._next_gnss_time_s = 0.0
        self._last_gnss: Optional[GnssReading] = None
        self._grid_cell_m = 64.0
        self._structures_grid: Dict[Tuple[int, int], Tuple[Tuple[dict, float, float, float, float], ...]] = {}
        self._indexed_world_id: Optional[str] = None
        self._indexed_extra_sig: Tuple[Tuple[str, float, float, float, float, float], ...] = ()
        self.reset(config)

    def _ensure_structure_index(self, cfg: ScenarioConfig) -> None:
        extra_sig = tuple(
            (b.name, b.x_min, b.x_max, b.y_min, b.y_max, b.height)
            for b in cfg.site.buildings
        )
        if self._indexed_world_id == cfg.site.world_id and self._indexed_extra_sig == extra_sig:
            return
        self._indexed_world_id = cfg.site.world_id
        self._indexed_extra_sig = extra_sig
        world_extent = max(abs(bound) for bound in load_world(cfg.site.world_id)["bounds"])
        obstacles = list(
            nearby_collision_buildings(
                max(cfg.site.outer_half_size + 20.0, world_extent + 1.0),
                world_id=cfg.site.world_id,
            )
        )
        for b in cfg.site.buildings:
            obstacles.append(
                {
                    "id": b.name,
                    "name": b.name,
                    "height": b.height,
                    "base_z": 0.0,
                    "polygon": [
                        [b.x_min, b.y_min],
                        [b.x_max, b.y_min],
                        [b.x_max, b.y_max],
                        [b.x_min, b.y_max],
                    ],
                }
            )
        grid: Dict[Tuple[int, int], List[Tuple[dict, float, float, float, float]]] = {}
        margin = 24.0
        for obs in obstacles:
            poly = obs["polygon"]
            xmin = min(p[0] for p in poly)
            xmax = max(p[0] for p in poly)
            ymin = min(p[1] for p in poly)
            ymax = max(p[1] for p in poly)
            entry = (obs, xmin, xmax, ymin, ymax)
            for col in range(
                math.floor((xmin - margin) / self._grid_cell_m),
                math.floor((xmax + margin) / self._grid_cell_m) + 1,
            ):
                for row in range(
                    math.floor((ymin - margin) / self._grid_cell_m),
                    math.floor((ymax + margin) / self._grid_cell_m) + 1,
                ):
                    grid.setdefault((col, row), []).append(entry)
        self._structures_grid = {k: tuple(v) for k, v in grid.items()}

    def reset(self, config: Optional[ScenarioConfig] = None) -> None:
        if config is not None:
            self.cfg = config
        self._rng = random.Random(self.cfg.seed * 31 + 101)
        # Small turn-on MEMS sensor biases (typical calibrated BMI088/ICM-42688)
        self._accel_bias = Vec3(
            self._rng.gauss(0.0, 0.025),
            self._rng.gauss(0.0, 0.025),
            self._rng.gauss(0.0, 0.03),
        )
        gyro_bias_std = math.radians(0.04)
        self._gyro_bias_rps = Vec3(
            self._rng.gauss(0.0, gyro_bias_std),
            self._rng.gauss(0.0, gyro_bias_std),
            self._rng.gauss(0.0, gyro_bias_std),
        )
        self._baro_bias_m = self._rng.gauss(0.0, 0.08)
        self._next_gnss_time_s = 0.0
        self._last_gnss = None
        self._ensure_structure_index(self.cfg)

    def sky_occlusion_at(self, pos: Vec3) -> float:
        """Estimate 0..1 GNSS sky blockage from overhead spans and tall urban walls."""
        cell = (
            math.floor(pos.x / self._grid_cell_m),
            math.floor(pos.y / self._grid_cell_m),
        )
        entries = self._structures_grid.get(cell, ())
        if not entries:
            return 0.0
        canyon_sum = 0.0
        for obs, xmin, xmax, ymin, ymax in entries:
            if pos.x < xmin - 24.0 or pos.x > xmax + 24.0 or pos.y < ymin - 24.0 or pos.y > ymax + 24.0:
                continue
            roof = float(obs["height"])
            base = float(obs.get("base_z", 0.0))
            if roof <= pos.z + 2.0:
                continue
            dist = distance_to_footprint(pos.x, pos.y, obs["polygon"])
            # Overhead deck/bridge span (e.g. I-95 Overpass underpass)
            if base > 0.0 and pos.z < base and dist <= 2.5:
                return 0.85
            # Adjacent skyscraper/building masking elevation angle > 25 deg
            if dist < 24.0:
                elev = math.atan2(roof - pos.z, max(1.0, dist))
                if elev > math.radians(25.0):
                    canyon_sum += clamp((elev - math.radians(25.0)) / math.radians(55.0), 0.0, 0.45)
        return clamp(canyon_sum, 0.0, 0.60)

    def sample(
        self,
        truth: UAVState,
        accel_world_true: Vec3,
        attack_sim: CyberattackEffectSimulator,
        dt: float,
        gyro_avg_rps: Optional[Vec3] = None,
        rf_state: Optional["RfLinkState"] = None,
    ) -> SensorBundle:
        """Sample all onboard sensors for the current tick."""
        t = truth.time_s
        sqrt_dt = math.sqrt(max(1e-4, dt))

        # 1. Slowly drifting MEMS biases (random walk)
        self._accel_bias = Vec3(
            clamp(self._accel_bias.x + self._rng.gauss(0.0, 0.002 * sqrt_dt), -0.15, 0.15),
            clamp(self._accel_bias.y + self._rng.gauss(0.0, 0.002 * sqrt_dt), -0.15, 0.15),
            clamp(self._accel_bias.z + self._rng.gauss(0.0, 0.0025 * sqrt_dt), -0.15, 0.15),
        )
        gyro_rw = math.radians(0.005) * sqrt_dt
        self._gyro_bias_rps = Vec3(
            clamp(self._gyro_bias_rps.x + self._rng.gauss(0.0, gyro_rw), -0.02, 0.02),
            clamp(self._gyro_bias_rps.y + self._rng.gauss(0.0, gyro_rw), -0.02, 0.02),
            clamp(self._gyro_bias_rps.z + self._rng.gauss(0.0, gyro_rw), -0.02, 0.02),
        )
        self._baro_bias_m = clamp(
            self._baro_bias_m + self._rng.gauss(0.0, 0.004 * sqrt_dt),
            -0.8,
            0.8,
        )

        # 2. 6-axis IMU reading (body frame specific force + angular rate)
        roll_rad = math.radians(truth.attitude.roll_deg)
        pitch_rad = math.radians(truth.attitude.pitch_deg)
        yaw_rad = math.radians(truth.attitude.yaw_deg)

        specific_force_world = Vec3(
            accel_world_true.x,
            accel_world_true.y,
            accel_world_true.z + GRAVITY_MPS2,
        )
        sf_body = rotate_world_to_body(specific_force_world, roll_rad, pitch_rad, yaw_rad)
        a_std = self.cfg.imu_accel_noise_std
        accel_meas = Vec3(
            sf_body.x + self._accel_bias.x + self._rng.gauss(0.0, a_std),
            sf_body.y + self._accel_bias.y + self._rng.gauss(0.0, a_std),
            sf_body.z + self._accel_bias.z + self._rng.gauss(0.0, a_std),
        )
        g_std = math.radians(self.cfg.imu_gyro_noise_dps)
        g_true = gyro_avg_rps if gyro_avg_rps is not None else Vec3(
            math.radians(truth.angular_vel_dps.x),
            math.radians(truth.angular_vel_dps.y),
            math.radians(truth.angular_vel_dps.z),
        )
        gyro_meas = Vec3(
            g_true.x + self._gyro_bias_rps.x + self._rng.gauss(0.0, g_std),
            g_true.y + self._gyro_bias_rps.y + self._rng.gauss(0.0, g_std),
            g_true.z + self._gyro_bias_rps.z + self._rng.gauss(0.0, g_std),
        )
        imu = ImuReading(time_s=t, accel_body=accel_meas, gyro_body_rps=gyro_meas)

        # 3. Barometer (atmospheric pressure altitude — unaffected by GNSS spoofing)
        baro_alt = max(0.0, truth.position.z + self._baro_bias_m + self._rng.gauss(0.0, self.cfg.baro_noise_std))
        baro = BaroReading(time_s=t, altitude_m=baro_alt)

        # 4. Magnetometer (heading — unaffected by GNSS spoofing)
        mag_yaw = (truth.attitude.yaw_deg + self._rng.gauss(0.0, self.cfg.mag_noise_deg)) % 360.0
        mag = MagReading(time_s=t, yaw_deg=mag_yaw)

        # 5. GNSS Receiver at realistic rate (default 5 Hz -> every 0.2 s)
        gnss_reading: Optional[GnssReading] = None
        gnss_period = 1.0 / max(1.0, self.cfg.gnss_rate_hz)
        if t + 1e-6 >= self._next_gnss_time_s:
            # Advance schedule cleanly without drift across dt=0.04, 0.05, 0.1
            while self._next_gnss_time_s <= t + 1e-6:
                self._next_gnss_time_s += gnss_period
            occ = self.sky_occlusion_at(truth.position)
            p_meas, v_meas, fix_valid, hdop, vdop, sats, p_std_xy, v_std_xy = attack_sim.sample_gnss_rf(
                truth.position,
                truth.velocity,
                t,
                self._rng,
                sky_occlusion=occ,
                rf_state=rf_state,
            )
            gnss_reading = GnssReading(
                time_s=t,
                position=p_meas,
                velocity=v_meas,
                fix_valid=fix_valid,
                hdop=hdop,
                vdop=vdop,
                satellites=sats,
                pos_std_xy=p_std_xy,
                pos_std_z=max(0.55, p_std_xy * 1.6),
                vel_std_xy=v_std_xy,
                vel_std_z=max(0.10, v_std_xy * 1.5),
                sky_occlusion=occ,
            )
            self._last_gnss = gnss_reading

        return SensorBundle(time_s=t, imu=imu, baro=baro, mag=mag, gnss=gnss_reading)

    @property
    def last_gnss(self) -> Optional[GnssReading]:
        return self._last_gnss
