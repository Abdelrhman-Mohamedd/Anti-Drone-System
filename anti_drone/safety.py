"""Safety and evaluation module: geofence separation, physical limits, and metrics."""

from __future__ import annotations

import math
from collections import deque
from typing import Any, Deque, Dict, List, Optional

from .config import BuildingBox, ScenarioConfig
from .event_bus import TelemetryEventBus
from .geography import distance_to_footprint, nearby_collision_buildings, terrain_height
from .models import (
    TrialSummary,
    UAVState,
    Vec3,
    point_to_polyline_dist_3d,
)


def _distance_to_building(p: Vec3, b: BuildingBox) -> float:
    dx = max(b.x_min - p.x, 0.0, p.x - b.x_max)
    dy = max(b.y_min - p.y, 0.0, p.y - b.y_max)
    dz = max(0.0, p.z - b.height)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _geographic_collision_subset(half_size: float, world_id: str = "ny_i95") -> tuple:
    return tuple((building,
                  min(p[0] for p in building["polygon"]), max(p[0] for p in building["polygon"]),
                  min(p[1] for p in building["polygon"]), max(p[1] for p in building["polygon"]))
                 for building in nearby_collision_buildings(half_size, world_id=world_id))


class SafetyAndEvaluationModule:
    """Tracks Protected Zone intrusions separately from Physical Safety Envelope breaches."""

    def __init__(self, config: ScenarioConfig, bus: TelemetryEventBus) -> None:
        self.cfg = config
        self.bus = bus
        self.protected_zone_intruded: bool = False
        self.safety_breach: bool = False
        self.active_safety_breach: bool = False
        self.active_safety_reasons: List[str] = []
        self.safety_reasons: List[str] = []
        self.max_path_deviation_m: float = 0.0
        self._dev_sq_sum: float = 0.0
        self._step_count: int = 0
        self._planned_polyline: List[Vec3] = []
        self._vz_history: Deque[float] = deque(maxlen=25)
        self._geographic_obstacles = _geographic_collision_subset(
            self.cfg.site.outer_half_size + 20, world_id=self.cfg.site.world_id
        )

    def reset(self, config: Optional[ScenarioConfig] = None) -> None:
        if config is not None:
            self.cfg = config
        self.protected_zone_intruded = False
        self.safety_breach = False
        self.active_safety_breach = False
        self.active_safety_reasons = []
        self.safety_reasons = []
        self.max_path_deviation_m = 0.0
        self._dev_sq_sum = 0.0
        self._step_count = 0
        self._vz_history.clear()
        self._planned_polyline = [Vec3(*point) for point in self.cfg.site.reference_route()]
        self._geographic_obstacles = _geographic_collision_subset(
            self.cfg.site.outer_half_size + 20, world_id=self.cfg.site.world_id
        )

    def update_route(self, config: Optional[ScenarioConfig] = None) -> None:
        """Update the reference route geometry without clearing safety breach history."""
        if config is not None:
            self.cfg = config
        self._planned_polyline = [Vec3(*point) for point in self.cfg.site.reference_route()]

    def evaluate_step(self, truth: UAVState) -> dict:
        p = truth.position
        site = self.cfg.site
        lim = self.cfg.safety

        # 1. Inner Protected Zone (Security Boundary)
        in_protected = (
            abs(p.x - site.target_waypoint[0]) <= site.protected_half_size
            and abs(p.y - site.target_waypoint[1]) <= site.protected_half_size
            and p.z <= site.protected_max_alt
        )
        if in_protected and not self.protected_zone_intruded:
            self.protected_zone_intruded = True
            self.bus.record_event(
                truth.time_s,
                "SAFETY",
                "SafetyModule",
                "PROTECTED_ZONE_INTRUSION",
                f"UAV entered inner protected zone at ({p.x:.1f}, {p.y:.1f}, {p.z:.1f})",
            )

        # 2. Outer Containment & Physical Safety Envelope (Safety Boundary)
        step_reasons: List[str] = []
        ground_z = terrain_height(p.x, p.y, site.world_id)
        altitude_agl = p.z - ground_z
        if abs(p.x) > site.outer_half_size or abs(p.y) > site.outer_half_size:
            step_reasons.append("OUTER_PERIMETER_BREACH")
        if altitude_agl < lim.min_alt:
            step_reasons.append("LOW_ALTITUDE")
        if p.z > lim.max_alt:
            step_reasons.append("HIGH_ALTITUDE")
        if abs(truth.attitude.roll_deg) > lim.max_tilt_deg or abs(truth.attitude.pitch_deg) > lim.max_tilt_deg:
            step_reasons.append("EXCESSIVE_TILT")
        if -truth.velocity.z > lim.max_descent_rate:
            step_reasons.append("EXCESSIVE_DESCENT")
        if truth.crashed:
            step_reasons.append("CRASH_IMPACT")

        probe_margin = lim.min_clearance + 15.0
        min_obs_clearance = math.inf
        breached_obstacle: Optional[str] = None
        for b in site.buildings:
            dist = _distance_to_building(p, b)
            if dist < min_obs_clearance:
                min_obs_clearance = dist
            if dist < lim.min_clearance and breached_obstacle is None:
                breached_obstacle = b.name

        # The same bundled footprints/heights are rendered in both geographic views.
        # The controlled training enclosure and approach corridor have already been
        # removed from this extract, so only the visible surrounding city is checked.
        for building, xmin, xmax, ymin, ymax in self._geographic_obstacles:
            if (p.x < xmin - probe_margin or p.x > xmax + probe_margin
                    or p.y < ymin - probe_margin or p.y > ymax + probe_margin):
                continue
            base_z = float(building.get("base_z", 0.0))
            vertical = max(0.0, p.z - float(building["height"]), base_z - p.z)
            if vertical >= probe_margin:
                continue
            horizontal = distance_to_footprint(p.x, p.y, building["polygon"])
            dist = math.hypot(horizontal, vertical)
            if dist < min_obs_clearance:
                min_obs_clearance = dist
            if dist < lim.min_clearance and breached_obstacle is None:
                breached_obstacle = building.get("name") or f"OSM-{building['id']}"

        if breached_obstacle is not None:
            step_reasons.append(f"OBSTACLE_CLEARANCE({breached_obstacle})")

        self._vz_history.append(truth.velocity.z)
        if len(self._vz_history) == self._vz_history.maxlen:
            mean_vz = sum(self._vz_history) / len(self._vz_history)
            rms_vz = math.sqrt(sum((v - mean_vz) ** 2 for v in self._vz_history) / len(self._vz_history))
            if rms_vz > lim.max_oscillation_rms:
                step_reasons.append("UNSTABLE_OSCILLATION")

        self.active_safety_breach = bool(step_reasons)
        self.active_safety_reasons = list(step_reasons)
        for reason in step_reasons:
            if reason not in self.safety_reasons:
                self.safety_reasons.append(reason)
                self.safety_breach = True
                self.bus.record_alert(
                    truth.time_s,
                    "CRITICAL",
                    "SafetyModule",
                    reason,
                    f"Physical safety envelope limit breached: {reason}",
                    f"pos=({p.x:.1f},{p.y:.1f},{p.z:.1f}), tilt=({truth.attitude.roll_deg:.1f},{truth.attitude.pitch_deg:.1f})",
                )
                self.bus.record_event(
                    truth.time_s,
                    "SAFETY",
                    "SafetyModule",
                    "SAFETY_BREACH",
                    f"Safety limit breached: {reason}",
                )

        # 3. Path deviation relative to planned reference route
        dev = point_to_polyline_dist_3d(p, self._planned_polyline)
        self.max_path_deviation_m = max(self.max_path_deviation_m, dev)
        self._dev_sq_sum += dev * dev
        self._step_count += 1

        return {
            "protected_zone_intrusion": in_protected,
            "safety_breach": self.safety_breach,
            "active_safety_breach": self.active_safety_breach,
            "safety_reasons": list(self.safety_reasons),
            "path_deviation": dev,
            "min_obstacle_clearance_m": min_obs_clearance,
            "altitude_agl_m": altitude_agl,
        }

    @property
    def rmse_path_deviation_m(self) -> float:
        return math.sqrt(self._dev_sq_sum / max(1, self._step_count))


def aggregate_trials(trials: List[TrialSummary]) -> Dict[str, Any]:
    """Compute PDF §8 performance measures and confusion matrix from simulated trials."""
    by_scenario: Dict[str, List[TrialSummary]] = {}
    for tr in trials:
        by_scenario.setdefault(tr.scenario_label, []).append(tr)

    scenario_stats: Dict[str, Any] = {}
    for label, group in by_scenario.items():
        n = len(group)
        completed = sum(1 for g in group if g.outcome == "completed")
        safe_disrupted = sum(1 for g in group if g.outcome != "completed" and not g.safety_breach)
        total_disrupted = sum(1 for g in group if g.outcome != "completed")
        breaches = sum(1 for g in group if g.safety_breach)
        anomalies = sum(1 for g in group if g.anomaly_detected)
        pre_delays = [g.pre_intervention_delay_s for g in group if g.pre_intervention_delay_s is not None]
        post_delays = [g.post_intervention_delay_s for g in group if g.post_intervention_delay_s is not None]
        decision_delays = [g.detection_decision_delay_s for g in group if g.detection_decision_delay_s is not None]
        comp_times = [g.completion_time_s for g in group if g.completion_time_s is not None]
        outcome_counts = {
            "completed": sum(1 for g in group if g.outcome == "completed"),
            "interrupted": sum(1 for g in group if g.outcome == "interrupted"),
            "diverted": sum(1 for g in group if g.outcome == "diverted"),
            "delayed": sum(1 for g in group if g.outcome == "delayed"),
        }
        scenario_stats[label] = {
            "trials": n,
            "mean_completion_time_s": round(sum(comp_times) / len(comp_times), 3) if comp_times else None,
            "mission_completion_rate": round(completed / n, 4),
            "safe_disruption_rate": round(safe_disrupted / n, 4),
            "total_disruption_rate": round(total_disrupted / n, 4),
            "safety_breach_rate": round(breaches / n, 4),
            "anomaly_flag_rate": round(anomalies / n, 4),
            "mean_max_ek_m": round(sum(g.max_ek_m for g in group) / n, 3),
            "mean_max_path_deviation_m": round(sum(g.max_path_deviation_m for g in group) / n, 3),
            "mean_rmse_path_deviation_m": round(sum(g.rmse_path_deviation_m for g in group) / n, 3),
            "mean_pre_delay_s": round(sum(pre_delays) / len(pre_delays), 3) if pre_delays else None,
            "mean_post_delay_s": round(sum(post_delays) / len(post_delays), 3) if post_delays else None,
            "mean_detection_decision_delay_s": round(sum(decision_delays) / len(decision_delays), 3) if decision_delays else None,
            "decision_delay_samples": len(decision_delays),
            "outcome_counts": outcome_counts,
            "simulated": True,
        }

    # Confusion matrix across all trials with ground_truth_attack label
    tp = sum(1 for t in trials if t.ground_truth_attack and t.anomaly_detected)
    fn = sum(1 for t in trials if t.ground_truth_attack and not t.anomaly_detected)
    fp = sum(1 for t in trials if (not t.ground_truth_attack) and t.anomaly_detected)
    tn = sum(1 for t in trials if (not t.ground_truth_attack) and (not t.anomaly_detected))

    total = max(1, tp + tn + fp + fn)
    accuracy = (tp + tn) / total
    precision = tp / max(1, tp + fp)
    recall = tp / max(1, tp + fn)
    f1 = (2.0 * precision * recall) / max(1e-9, precision + recall)
    fpr = fp / max(1, fp + tn)

    return {
        "simulated": True,
        "total_trials": len(trials),
        "scenarios": scenario_stats,
        "confusion_matrix": {
            "tp": tp,
            "fp": fp,
            "tn": tn,
            "fn": fn,
            "accuracy": round(accuracy, 4),
            "precision": round(precision, 4),
            "recall": round(recall, 4),
            "f1_score": round(f1, 4),
            "false_positive_rate": round(fpr, 4),
        },
    }
