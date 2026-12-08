"""Defender-side C-UAS external Radar / EO-IR tracker and Remote-ID telemetry receiver.

Replaces omniscient ground-truth monitoring with a realistic site-mounted
independent tracker subject to measurement noise, detection range, and NY I-95
building line-of-sight (LOS) occlusion, plus an observable Remote-ID receiver
dependent on downlink RF availability.
"""

from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Any, Dict, Optional

from .config import ScenarioConfig
from .models import Vec3
from .rf_channel import RfLinkState


@dataclass(frozen=True)
class TrackerObservation:
    time_s: float
    radar_position: Vec3
    radar_velocity: Vec3
    radar_quality: str  # LOCKED | DEGRADED | COASTING
    radar_range_m: float
    radar_los_blocked: bool
    remote_id_position: Vec3
    remote_id_available: bool
    remote_id_age_s: float

    def to_dict(self) -> Dict[str, Any]:
        return {
            "radar_position": self.radar_position.to_dict(),
            "radar_velocity": self.radar_velocity.to_dict(),
            "radar_quality": self.radar_quality,
            "radar_range_m": round(self.radar_range_m, 1),
            "radar_los_blocked": self.radar_los_blocked,
            "remote_id_position": self.remote_id_position.to_dict(),
            "remote_id_available": self.remote_id_available,
            "remote_id_age_s": round(self.remote_id_age_s, 2),
        }


class DefenderCUASTracker:
    """Alpha-beta site radar/EO tracker + Remote-ID telemetry observer."""

    def __init__(self, config: ScenarioConfig) -> None:
        self.cfg = config
        self._rng = random.Random(config.seed * 53 + 307)
        self._track_pos = Vec3(*config.site.default_start)
        self._track_vel = Vec3()
        self._track_init = False
        self._last_remote_id = Vec3(*config.site.default_start)
        self._last_remote_id_time_s = 0.0
        self.reset(config)

    def reset(
        self,
        config: Optional[ScenarioConfig] = None,
        start_pos: Optional[Vec3] = None,
    ) -> None:
        if config is not None:
            self.cfg = config
        self._rng = random.Random(self.cfg.seed * 53 + 307)
        p0 = start_pos if start_pos is not None else Vec3(*self.cfg.site.default_start)
        self._track_pos = p0
        self._track_vel = Vec3()
        self._track_init = False
        self._last_remote_id = p0
        self._last_remote_id_time_s = 0.0

    def observe(
        self,
        time_s: float,
        truth_pos: Vec3,
        uav_reported_pos: Vec3,
        rf_state: RfLinkState,
        dt: float,
    ) -> TrackerObservation:
        """Produce defender-side radar track and Remote-ID observation."""
        rng_m = rf_state.def_distance_m
        in_range = rng_m <= self.cfg.site.threat_detection_radius
        los_blocked = rf_state.def_los_blocked

        if not self.cfg.defender_realistic_sensing:
            self._track_pos = truth_pos
            self._last_remote_id = uav_reported_pos
            self._last_remote_id_time_s = time_s
            return TrackerObservation(
                time_s=time_s,
                radar_position=truth_pos,
                radar_velocity=Vec3(),
                radar_quality="LOCKED",
                radar_range_m=rng_m,
                radar_los_blocked=False,
                remote_id_position=uav_reported_pos,
                remote_id_available=True,
                remote_id_age_s=0.0,
            )

        # 1. External site Radar / EO-IR track update (alpha-beta filter)
        if not self._track_init:
            self._track_pos = truth_pos
            self._track_vel = Vec3()
            self._track_init = True

        pred = Vec3(
            self._track_pos.x + self._track_vel.x * dt,
            self._track_pos.y + self._track_vel.y * dt,
            max(0.0, self._track_pos.z + self._track_vel.z * dt),
        )

        if in_range and not los_blocked:
            quality = "LOCKED"
            sigma_xy = 0.20 + 0.00035 * rng_m
            sigma_z = 0.28 + 0.00045 * rng_m
            alpha, beta = 0.70, 0.30
            meas = Vec3(
                truth_pos.x + self._rng.gauss(0.0, sigma_xy),
                truth_pos.y + self._rng.gauss(0.0, sigma_xy),
                max(0.0, truth_pos.z + self._rng.gauss(0.0, sigma_z)),
            )
            rx = meas.x - pred.x
            ry = meas.y - pred.y
            rz = meas.z - pred.z
            self._track_pos = Vec3(pred.x + alpha * rx, pred.y + alpha * ry, max(0.0, pred.z + alpha * rz))
            inv_dt = 1.0 / max(1e-3, dt)
            self._track_vel = Vec3(
                self._track_vel.x + (beta * inv_dt) * rx,
                self._track_vel.y + (beta * inv_dt) * ry,
                self._track_vel.z + (beta * inv_dt) * rz,
            )
        elif in_range and rf_state.def_nlos_loss_db < 24.0:
            quality = "DEGRADED"
            sigma_xy = 1.4 + 0.001 * rng_m
            sigma_z = 1.8 + 0.0012 * rng_m
            alpha, beta = 0.30, 0.10
            meas = Vec3(
                truth_pos.x + self._rng.gauss(0.0, sigma_xy),
                truth_pos.y + self._rng.gauss(0.0, sigma_xy),
                max(0.0, truth_pos.z + self._rng.gauss(0.0, sigma_z)),
            )
            rx = meas.x - pred.x
            ry = meas.y - pred.y
            rz = meas.z - pred.z
            self._track_pos = Vec3(pred.x + alpha * rx, pred.y + alpha * ry, max(0.0, pred.z + alpha * rz))
            inv_dt = 1.0 / max(1e-3, dt)
            self._track_vel = Vec3(
                self._track_vel.x + (beta * inv_dt) * rx,
                self._track_vel.y + (beta * inv_dt) * ry,
                self._track_vel.z + (beta * inv_dt) * rz,
            )
        else:
            quality = "COASTING"
            self._track_pos = pred
            self._track_vel = Vec3(self._track_vel.x * 0.96, self._track_vel.y * 0.96, self._track_vel.z * 0.92)

        # 2. Observable Remote-ID / RF Telemetry broadcast receiver
        if rf_state.telem_available:
            self._last_remote_id = uav_reported_pos
            self._last_remote_id_time_s = time_s
            rid_age = 0.0
        else:
            rid_age = max(0.0, time_s - self._last_remote_id_time_s)

        return TrackerObservation(
            time_s=time_s,
            radar_position=self._track_pos,
            radar_velocity=self._track_vel,
            radar_quality=quality,
            radar_range_m=rng_m,
            radar_los_blocked=los_blocked,
            remote_id_position=self._last_remote_id,
            remote_id_available=rf_state.telem_available,
            remote_id_age_s=rid_age,
        )
