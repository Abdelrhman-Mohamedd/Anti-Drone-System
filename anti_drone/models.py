"""Data models and pure-Python vector math helpers for the CPS simulator."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, asdict
from typing import Any, Dict, List, Optional, Tuple


@dataclass(frozen=True)
class Vec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def to_list(self) -> List[float]:
        return [round(self.x, 4), round(self.y, 4), round(self.z, 4)]

    def to_dict(self) -> Dict[str, float]:
        return {"x": round(self.x, 4), "y": round(self.y, 4), "z": round(self.z, 4)}


def vec_add(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def vec_sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def vec_scale(v: Vec3, s: float) -> Vec3:
    return Vec3(v.x * s, v.y * s, v.z * s)


def vec_norm(v: Vec3) -> float:
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def vec_dist(a: Vec3, b: Vec3) -> float:
    return vec_norm(vec_sub(a, b))


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def point_to_polyline_dist_3d(p: Vec3, polyline: List[Vec3]) -> float:
    """Minimum 3D distance from point p to a piecewise-linear path."""
    if not polyline:
        return 0.0
    if len(polyline) == 1:
        return vec_dist(p, polyline[0])
    best = float("inf")
    for i in range(len(polyline) - 1):
        a = polyline[i]
        b = polyline[i + 1]
        ab = vec_sub(b, a)
        ab_len2 = ab.x * ab.x + ab.y * ab.y + ab.z * ab.z
        if ab_len2 <= 1e-12:
            d = vec_dist(p, a)
        else:
            ap = vec_sub(p, a)
            t = clamp((ap.x * ab.x + ap.y * ab.y + ap.z * ab.z) / ab_len2, 0.0, 1.0)
            proj = Vec3(a.x + t * ab.x, a.y + t * ab.y, a.z + t * ab.z)
            d = vec_dist(p, proj)
        if d < best:
            best = d
    return best


@dataclass(frozen=True)
class Attitude:
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0

    def to_dict(self) -> Dict[str, float]:
        return {
            "roll_deg": round(self.roll_deg, 3),
            "pitch_deg": round(self.pitch_deg, 3),
            "yaw_deg": round(self.yaw_deg, 3),
        }


@dataclass
class UAVState:
    time_s: float
    position: Vec3
    velocity: Vec3
    attitude: Attitude
    speed: float = 0.0
    angular_vel_dps: Vec3 = field(default_factory=Vec3)
    motor_rpms: Tuple[float, float, float, float] = (5200.0, 5200.0, 5200.0, 5200.0)
    battery_soc: float = 1.0
    battery_voltage_v: float = 16.6
    power_w: float = 182.0
    crashed: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return {
            "time_s": round(self.time_s, 3),
            "position": self.position.to_dict(),
            "velocity": self.velocity.to_dict(),
            "attitude": self.attitude.to_dict(),
            "speed": round(self.speed, 3),
            "angular_vel_dps": self.angular_vel_dps.to_dict(),
            "motor_rpms": [round(r, 1) for r in self.motor_rpms],
            "battery_soc": round(self.battery_soc, 4),
            "battery_pct": round(self.battery_soc * 100.0, 1),
            "battery_voltage_v": round(self.battery_voltage_v, 2),
            "power_w": round(self.power_w, 1),
            "crashed": self.crashed,
        }


@dataclass
class CommandPacket:
    seq: int
    timestamp_s: float
    command_type: str  # WAYPOINT_TARGET | PILOT_VEL | HOVER | RTH | DIVERT
    target_pos: Vec3
    authenticated: bool = True
    vel_cmd: Vec3 = field(default_factory=Vec3)
    yaw_rate_dps: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        return {
            "seq": self.seq,
            "timestamp_s": round(self.timestamp_s, 3),
            "command_type": self.command_type,
            "target_pos": self.target_pos.to_dict(),
            "authenticated": self.authenticated,
            "vel_cmd": self.vel_cmd.to_dict(),
            "yaw_rate_dps": round(self.yaw_rate_dps, 2),
        }


@dataclass
class Alert:
    time_s: float
    severity: str  # INFO | WARNING | CRITICAL
    source_module: str
    code: str
    message: str
    evidence: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "time_s": round(self.time_s, 3),
            "severity": self.severity,
            "source_module": self.source_module,
            "code": self.code,
            "message": self.message,
            "evidence": self.evidence,
        }


@dataclass
class EventRecord:
    time_s: float
    phase: str  # PRE_INTERVENTION | POST_INTERVENTION | FLIGHT | SAFETY | SYSTEM
    source_module: str
    event_type: str
    detail: str

    def to_dict(self) -> Dict[str, Any]:
        return {
            "time_s": round(self.time_s, 3),
            "phase": self.phase,
            "source_module": self.source_module,
            "event_type": self.event_type,
            "detail": self.detail,
        }


@dataclass
class TimelineMarkers:
    threat_identified_s: Optional[float] = None
    auth_checked_s: Optional[float] = None
    attack_start_s: Optional[float] = None
    effect_observed_s: Optional[float] = None
    decision_s: Optional[float] = None
    outcome_s: Optional[float] = None

    def to_dict(self) -> Dict[str, Optional[float]]:
        return {
            "threat_identified_s": _r(self.threat_identified_s),
            "auth_checked_s": _r(self.auth_checked_s),
            "attack_start_s": _r(self.attack_start_s),
            "effect_observed_s": _r(self.effect_observed_s),
            "decision_s": _r(self.decision_s),
            "outcome_s": _r(self.outcome_s),
        }


def _r(val: Optional[float]) -> Optional[float]:
    return round(val, 3) if val is not None else None


@dataclass
class TelemetrySnapshot:
    time_s: float
    p_reference: Vec3
    p_reported: Vec3
    velocity: Vec3
    attitude: Attitude
    speed: float
    e_k: float
    path_deviation: float
    flight_mode: str
    nav_status: str
    link_status: str
    link_health: float
    packet_loss_rate: float
    message_age_s: float
    mission_progress: float
    waypoint_index: int
    total_waypoints: int
    security_status: str
    attack_active: bool
    attack_type: str
    protected_zone_intrusion: bool
    safety_breach: bool
    safety_reasons: List[str] = field(default_factory=list)
    motor_rpms: Tuple[float, float, float, float] = (5200.0, 5200.0, 5200.0, 5200.0)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "time_s": round(self.time_s, 3),
            "p_reference": self.p_reference.to_dict(),
            "p_reported": self.p_reported.to_dict(),
            "velocity": self.velocity.to_dict(),
            "attitude": self.attitude.to_dict(),
            "speed": round(self.speed, 3),
            "e_k": round(self.e_k, 3),
            "path_deviation": round(self.path_deviation, 3),
            "flight_mode": self.flight_mode,
            "nav_status": self.nav_status,
            "link_status": self.link_status,
            "link_health": round(self.link_health, 3),
            "packet_loss_rate": round(self.packet_loss_rate, 3),
            "message_age_s": round(self.message_age_s, 3),
            "mission_progress": round(self.mission_progress, 3),
            "waypoint_index": self.waypoint_index,
            "total_waypoints": self.total_waypoints,
            "security_status": self.security_status,
            "attack_active": self.attack_active,
            "attack_type": self.attack_type,
            "protected_zone_intrusion": self.protected_zone_intrusion,
            "safety_breach": self.safety_breach,
            "safety_reasons": list(self.safety_reasons),
            "motor_rpms": [round(r, 1) for r in self.motor_rpms],
        }


@dataclass
class TrialSummary:
    scenario_label: str
    attack_type: str
    seed: int
    outcome: str  # completed | interrupted | diverted | delayed
    success: bool
    safety_breach: bool
    safety_reasons: List[str]
    protected_zone_intruded: bool
    duration_s: float
    completion_time_s: Optional[float]
    max_ek_m: float
    mean_ek_m: float
    max_path_deviation_m: float
    rmse_path_deviation_m: float
    pre_intervention_delay_s: Optional[float]
    post_intervention_delay_s: Optional[float]
    ground_truth_attack: bool
    anomaly_detected: bool
    timeline: TimelineMarkers
    simulated: bool = True
    params: Dict[str, Any] = field(default_factory=dict)
    first_anomaly_s: Optional[float] = None
    detection_decision_delay_s: Optional[float] = None

    def to_dict(self) -> Dict[str, Any]:
        data = asdict(self)
        data["timeline"] = self.timeline.to_dict()
        return data
