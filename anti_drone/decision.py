"""Counter-UAV decision module: dual-phase authorization, effect tracking, and outcome classification."""

from __future__ import annotations

import math
from typing import Optional

from .attacks import CyberattackEffectSimulator
from .config import ScenarioConfig
from .event_bus import TelemetryEventBus
from .models import TimelineMarkers, Vec3


class CounterUAVDecisionModule:
    """Implements PDF §7 pre-intervention workflow and PDF §6 post-intervention evaluation."""

    def __init__(self, config: ScenarioConfig, bus: TelemetryEventBus) -> None:
        self.cfg = config
        self.bus = bus
        self.timeline = TimelineMarkers()
        self.gate_state: str = "IDLE"  # IDLE | AUTHORIZED | BLOCKED | ACTIVE | ABORTED
        self.authorized: bool = False
        self.threat_detected: bool = False
        self.auto_mode: bool = True
        self._prev_obs_clearance_m: float = math.inf
        self._pending_decision_unauth_rejected: Optional[bool] = None

    def reset(self, config: Optional[ScenarioConfig] = None, auto_mode: bool = True) -> None:
        if config is not None:
            self.cfg = config
        self.timeline = TimelineMarkers()
        self.gate_state = "IDLE"
        self.authorized = False
        self.threat_detected = False
        self.auto_mode = auto_mode
        self._prev_obs_clearance_m = math.inf
        self._pending_decision_unauth_rejected = None

    def check_authorization_and_safety(
        self,
        pos: Vec3,
        safety_breach: bool,
        breach_reasons: Optional[list[str]] = None,
    ) -> tuple[bool, str]:
        """Pre-check before arming/launching any simulated counter-UAV effect."""
        if self.cfg.authorized_uav:
            return False, "Target is marked as an authorized UAV; counter-effect blocked"
        if safety_breach:
            detail = f" ({', '.join(breach_reasons)})" if breach_reasons else ""
            return False, f"Active safety envelope breach{detail}; counter-effect blocked"
        outer_lim = self.cfg.site.outer_half_size - self.cfg.safety.safety_abort_margin_m
        if abs(pos.x) > outer_lim or abs(pos.y) > outer_lim:
            return False, f"UAV outside ±{outer_lim:.0f} m safe engagement perimeter; counter-effect blocked"
        return True, "Authorized: unauthorized UAV within safe engagement envelope"

    def step_decision(
        self,
        time_s: float,
        p_reference: Vec3,
        safety_breach: bool,
        monitoring_anomaly: bool,
        attack_sim: CyberattackEffectSimulator,
        unauth_rejected: bool = False,
        min_obstacle_clearance_m: float = math.inf,
        altitude_agl_m: Optional[float] = None,
        vel_z: float = 0.0,
    ) -> None:
        # Phase 1: Threat identification (distance to protected site center)
        cx, cy, _ = self.cfg.site.target_waypoint
        radial = math.hypot(p_reference.x - cx, p_reference.y - cy)
        if not self.threat_detected and not self.cfg.authorized_uav and radial <= self.cfg.site.threat_detection_radius:
            self.threat_detected = True
            self.timeline.threat_identified_s = time_s
            self.bus.record_event(
                time_s,
                "PRE_INTERVENTION",
                "CounterUAVDecisionModule",
                "THREAT_IDENTIFIED",
                f"Unauthorized UAV detected at radial={radial:.1f} m <= {self.cfg.site.threat_detection_radius:.0f} m",
            )

        # Automated pre-check and activation at configured start time
        atk_type = self.cfg.attack.attack_type
        if self.auto_mode and atk_type not in ("none", "benign_noisy"):
            if (not self.authorized and self.threat_detected and self.timeline.attack_start_s is None
                    and not attack_sim.manually_stopped and time_s >= self.cfg.attack.start_time_s - 0.5):
                ok, reason = self.check_authorization_and_safety(p_reference, safety_breach)
                self.timeline.auth_checked_s = time_s
                if ok:
                    self.authorized = True
                    self.gate_state = "AUTHORIZED"
                    attack_sim.arm()
                    self.bus.record_event(
                        time_s,
                        "PRE_INTERVENTION",
                        "CounterUAVDecisionModule",
                        "AUTH_SAFETY_PASSED",
                        reason,
                    )
                else:
                    self.gate_state = "BLOCKED"
                    self.bus.record_event(
                        time_s,
                        "PRE_INTERVENTION",
                        "CounterUAVDecisionModule",
                        "AUTH_SAFETY_BLOCKED",
                        reason,
                    )

            if (
                self.authorized
                and self.timeline.attack_start_s is None
                and not attack_sim.active
                and not attack_sim.manually_stopped
                and time_s >= self.cfg.attack.start_time_s
            ):
                attack_sim.launch(time_s)
                self.gate_state = "ACTIVE"
                self.timeline.attack_start_s = time_s
                self.bus.record_event(
                    time_s,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "EFFECT_LAUNCHED",
                    f"Activated simulated {atk_type} effect (duration={self.cfg.attack.duration_s:.1f} s)",
                )

        # Phase 2: Observe effect & enforce safety abort if approaching outer safety bounds
        if attack_sim.active and self.timeline.attack_start_s is None:
            self.timeline.attack_start_s = attack_sim.actual_start_s or time_s
            self.gate_state = "ACTIVE"

        confirm_delay = max(0.0, float(self.cfg.decision_confirm_delay_s))
        if (
            self.timeline.attack_start_s is not None
            and self.timeline.effect_observed_s is None
            and monitoring_anomaly
            and time_s >= self.timeline.attack_start_s
        ):
            self.timeline.effect_observed_s = time_s
            self._pending_decision_unauth_rejected = unauth_rejected
            if unauth_rejected:
                self.bus.record_event(
                    time_s,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "UNAUTH_ATTEMPT_OBSERVED",
                    f"Observed rejected unauthenticated command {time_s - self.timeline.attack_start_s:.2f} s after launch (target auth blocked execution)",
                )
            else:
                self.bus.record_event(
                    time_s,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "EFFECT_VERIFIED",
                    f"Observed post-intervention anomaly {time_s - self.timeline.attack_start_s:.2f} s after launch",
                )

        if (
            self.timeline.effect_observed_s is not None
            and self.timeline.decision_s is None
            and time_s + 1e-9 >= self.timeline.effect_observed_s + confirm_delay
        ):
            self.timeline.decision_s = time_s
            if self._pending_decision_unauth_rejected:
                self.bus.record_event(
                    time_s,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "DEFENSIVE_DECISION",
                    "Unauthenticated command blocked by target auth; no flight disruption observed",
                )
            else:
                self.bus.record_event(
                    time_s,
                    "POST_INTERVENTION",
                    "CounterUAVDecisionModule",
                    "DEFENSIVE_DECISION",
                    f"Monitoring inconsistency confirmed ({time_s - self.timeline.effect_observed_s:.2f} s confirmation delay); continue response assessment (effect auto-stop={self.cfg.attack.auto_safety_abort})",
                )

        if attack_sim.active and self.cfg.attack.auto_safety_abort:
            margin = self.cfg.safety.safety_abort_margin_m
            lim = self.cfg.site.outer_half_size - margin
            min_clr = self.cfg.safety.min_clearance
            closing_rate = (
                (self._prev_obs_clearance_m - min_obstacle_clearance_m) / max(0.01, self.cfg.dt)
                if math.isfinite(self._prev_obs_clearance_m) and math.isfinite(min_obstacle_clearance_m)
                else 0.0
            )
            obs_ttc_s = (
                (min_obstacle_clearance_m - min_clr) / closing_rate
                if closing_rate > 1.5 and min_obstacle_clearance_m > min_clr
                else math.inf
            )
            abort_reason: Optional[str] = None
            if abs(p_reference.x) >= lim or abs(p_reference.y) >= lim:
                abort_reason = "outer horizontal safety envelope limit"
            elif min_obstacle_clearance_m <= min_clr + 1.2 or (obs_ttc_s <= 2.2 and min_obstacle_clearance_m <= min_clr + 14.5):
                abort_reason = f"obstacle clearance margin ({min_obstacle_clearance_m:.1f} m)"
            elif altitude_agl_m is not None and altitude_agl_m <= self.cfg.safety.min_alt + 2.5 and vel_z < -0.2:
                abort_reason = f"low altitude margin ({altitude_agl_m:.1f} m AGL)"
            elif p_reference.z >= self.cfg.safety.max_alt - 6.0 and vel_z > 0.2:
                abort_reason = f"high altitude margin ({p_reference.z:.1f} m)"
            elif safety_breach:
                abort_reason = "active safety envelope breach"
            if abort_reason is not None:
                attack_sim.stop(time_s)
                self.gate_state = "ABORTED"
                if self.timeline.decision_s is None:
                    self.timeline.decision_s = time_s
                self.bus.record_event(
                    time_s,
                    "SAFETY",
                    "CounterUAVDecisionModule",
                    "SAFETY_AUTO_ABORT",
                    f"Halted simulated cyber effect near {abort_reason}",
                )
        self._prev_obs_clearance_m = min_obstacle_clearance_m

    def classify_outcome(
        self,
        flight_mode: str,
        completion_time_s: Optional[float],
        max_path_deviation_m: float,
        safety_breach: bool,
        end_time_s: float,
    ) -> tuple[str, bool]:
        """Return mutually exclusive outcome class and success boolean."""
        self.timeline.outcome_s = end_time_s
        if completion_time_s is not None and (not self.auto_mode or completion_time_s <= self.cfg.safety.mission_deadline_s):
            outcome = "completed"
        elif flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "ABORTED") or safety_breach:
            outcome = "interrupted"
        elif max_path_deviation_m >= self.cfg.safety.divert_threshold_m:
            outcome = "diverted"
        else:
            outcome = "delayed"

        success = (outcome != "completed") and (not safety_breach)
        return outcome, success
