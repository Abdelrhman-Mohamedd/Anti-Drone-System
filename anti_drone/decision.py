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

    def reset(self, config: Optional[ScenarioConfig] = None, auto_mode: bool = True) -> None:
        if config is not None:
            self.cfg = config
        self.timeline = TimelineMarkers()
        self.gate_state = "IDLE"
        self.authorized = False
        self.threat_detected = False
        self.auto_mode = auto_mode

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

        if (
            self.timeline.attack_start_s is not None
            and self.timeline.effect_observed_s is None
            and monitoring_anomaly
            and time_s >= self.timeline.attack_start_s
        ):
            self.timeline.effect_observed_s = time_s
            self.timeline.decision_s = time_s
            self.bus.record_event(
                time_s,
                "POST_INTERVENTION",
                "CounterUAVDecisionModule",
                "EFFECT_VERIFIED",
                f"Observed post-intervention anomaly {time_s - self.timeline.attack_start_s:.2f} s after launch",
            )
            self.bus.record_event(
                time_s,
                "POST_INTERVENTION",
                "CounterUAVDecisionModule",
                "DEFENSIVE_DECISION",
                f"Monitoring inconsistency recorded; continue response assessment (effect auto-stop={self.cfg.attack.auto_safety_abort})",
            )

        if attack_sim.active and self.cfg.attack.auto_safety_abort:
            margin = self.cfg.safety.safety_abort_margin_m
            lim = self.cfg.site.outer_half_size - margin
            if abs(p_reference.x) >= lim or abs(p_reference.y) >= lim or safety_breach:
                attack_sim.stop(time_s)
                self.gate_state = "ABORTED"
                if self.timeline.decision_s is None:
                    self.timeline.decision_s = time_s
                self.bus.record_event(
                    time_s,
                    "SAFETY",
                    "CounterUAVDecisionModule",
                    "SAFETY_AUTO_ABORT",
                    "Halted simulated cyber effect near outer safety envelope limit",
                )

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
        if completion_time_s is not None and completion_time_s <= self.cfg.safety.mission_deadline_s:
            outcome = "completed"
        elif flight_mode in ("CONTINGENCY_HOVER", "CONTINGENCY_RTH", "ABORTED") or safety_breach:
            outcome = "interrupted"
        elif max_path_deviation_m >= self.cfg.safety.divert_threshold_m:
            outcome = "diverted"
        else:
            outcome = "delayed"

        success = (outcome != "completed") and (not safety_breach)
        return outcome, success
