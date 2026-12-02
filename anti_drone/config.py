"""Configurable scenario, site geometry, safety envelope, and attack parameters.

All numeric values here are configurable simulated scenario assumptions (CCY4301).
"""

from __future__ import annotations

from dataclasses import dataclass, field, asdict
from typing import Any, Dict, List, Tuple

from .geography import geography_metadata


@dataclass(frozen=True)
class BuildingBox:
    """Axis-aligned 3D industrial site structure."""

    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    height: float

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class SiteGeometry:
    """Protected zone, outer containment perimeter, and default mission route."""

    outer_half_size: float = 1200.0  # New York I-95 safety envelope, 2400 m square
    protected_half_size: float = 50.0  # 100 m x 100 m inner protected geofence
    protected_max_alt: float = 55.0
    threat_detection_radius: float = 1150.0
    target_waypoint: Tuple[float, float, float] = (0.0, 0.0, 18.0)
    target_radius: float = 3.0
    mission_hover_duration: float = 5.0
    default_start: Tuple[float, float, float] = (-125.0, -90.0, 22.0)
    default_waypoints: List[Tuple[float, float, float]] = field(
        default_factory=lambda: [
            (-80.0, -60.0, 22.0),
            (-40.0, -25.0, 20.0),
            (-10.0, -10.0, 18.0),
            (0.0, 0.0, 18.0),
        ]
    )
    buildings: List[BuildingBox] = field(default_factory=list)
    world_id: str = "ny_i95"

    def reference_route(self) -> List[Tuple[float, float, float]]:
        """Full nominal mission path, including the intentional helipad descent.

        A custom route ending away from the target does not imply a landing.
        The 3 m arrival tolerance matches the controller's helipad approach.
        """
        route = [self.default_start, *self.default_waypoints]
        target = self.target_waypoint
        if sum((a - b) ** 2 for a, b in zip(route[-1], target)) <= 3.0 ** 2:
            if route[-1] != target:
                route.append(target)
            ground = (target[0], target[1], 0.0)
            if route[-1] != ground:
                route.append(ground)
        return route

    def to_dict(self) -> Dict[str, Any]:
        return {
            "world_id": self.world_id,
            "outer_half_size": self.outer_half_size,
            "protected_half_size": self.protected_half_size,
            "protected_max_alt": self.protected_max_alt,
            "threat_detection_radius": self.threat_detection_radius,
            "target_waypoint": list(self.target_waypoint),
            "target_radius": self.target_radius,
            "mission_hover_duration": self.mission_hover_duration,
            "default_start": list(self.default_start),
            "default_waypoints": [list(wp) for wp in self.default_waypoints],
            "reference_route": [list(point) for point in self.reference_route()],
            "buildings": [b.to_dict() for b in self.buildings],
            "geography": geography_metadata(self.world_id),
        }


@dataclass
class SafetyLimits:
    """Physical safety envelope limits and outcome classification thresholds."""

    min_alt: float = 2.0
    max_alt: float = 220.0
    max_tilt_deg: float = 35.0
    max_descent_rate: float = 4.0
    min_clearance: float = 2.0
    max_oscillation_rms: float = 8.0
    divert_threshold_m: float = 20.0
    mission_deadline_s: float = 120.0
    safety_abort_margin_m: float = 15.0

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class AttackConfig:
    """Abstract software cyberattack-effect configuration (no real RF/GNSS)."""

    attack_type: str = "none"  # none | benign_noisy | gnss_spoofing | comms_dos | replay | unauthorized_cmd
    start_time_s: float = 6.0
    duration_s: float = 115.0
    spoof_bias_xyz: Tuple[float, float, float] = (45.0, -35.0, 0.0)
    spoof_mode: str = "ramp"  # step | ramp
    spoof_ramp_s: float = 6.0
    dos_drop_rate: float = 0.85
    dos_latency_s: float = 1.2
    dos_blackout: bool = True
    replay_window_s: float = 10.0
    unauth_command: str = "RTH"  # RTH | HOVER | DIVERT
    target_requires_auth: bool = False
    auto_safety_abort: bool = True

    def to_dict(self) -> Dict[str, Any]:
        return {
            "attack_type": self.attack_type,
            "start_time_s": self.start_time_s,
            "duration_s": self.duration_s,
            "spoof_bias_xyz": list(self.spoof_bias_xyz),
            "spoof_mode": self.spoof_mode,
            "spoof_ramp_s": self.spoof_ramp_s,
            "dos_drop_rate": self.dos_drop_rate,
            "dos_latency_s": self.dos_latency_s,
            "dos_blackout": self.dos_blackout,
            "replay_window_s": self.replay_window_s,
            "unauth_command": self.unauth_command,
            "target_requires_auth": self.target_requires_auth,
            "auto_safety_abort": self.auto_safety_abort,
        }


@dataclass
class ScenarioConfig:
    """Top-level configuration for a deterministic simulation trial."""

    dt: float = 0.1
    seed: int = 42
    authorized_uav: bool = False
    wind_std: float = 0.35
    gnss_noise_std: float = 0.4
    benign_gnss_noise_std: float = 1.1
    benign_packet_drop: float = 0.05
    benign_burst_start_s: float = 0.0
    benign_burst_duration_s: float = 0.0
    benign_multipath_bias_m: float = 0.0
    benign_rf_fade_drop: float = 0.0
    site: SiteGeometry = field(default_factory=SiteGeometry)
    safety: SafetyLimits = field(default_factory=SafetyLimits)
    attack: AttackConfig = field(default_factory=AttackConfig)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "dt": self.dt,
            "seed": self.seed,
            "authorized_uav": self.authorized_uav,
            "wind_std": self.wind_std,
            "gnss_noise_std": self.gnss_noise_std,
            "benign_gnss_noise_std": self.benign_gnss_noise_std,
            "benign_packet_drop": self.benign_packet_drop,
            "benign_burst_start_s": self.benign_burst_start_s,
            "benign_burst_duration_s": self.benign_burst_duration_s,
            "benign_multipath_bias_m": self.benign_multipath_bias_m,
            "benign_rf_fade_drop": self.benign_rf_fade_drop,
            "site": self.site.to_dict(),
            "safety": self.safety.to_dict(),
            "attack": self.attack.to_dict(),
        }


def apply_world_profile(cfg: ScenarioConfig, world_id: str) -> ScenarioConfig:
    """Configure site obstacles and engagement/safety envelope for the selected geographic world."""
    if world_id != "ny_i95":
        raise ValueError(f"Unknown world_id: {world_id}")
    cfg.site.world_id = world_id
    cfg.site.buildings = []
    cfg.site.outer_half_size = 1200.0
    cfg.site.threat_detection_radius = 1150.0
    cfg.safety.max_alt = 220.0
    return cfg
