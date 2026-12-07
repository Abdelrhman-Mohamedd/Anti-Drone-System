"""Closed-loop simulation orchestrator integrating all five required CPS modules."""

from __future__ import annotations

import copy
import random
from uuid import uuid4
from typing import Any, Dict, List, Optional

from .attacks import CyberattackEffectSimulator
from .config import ScenarioConfig
from .controller import UAVNavigationAndGuidance
from .decision import CounterUAVDecisionModule
from .event_bus import TelemetryEventBus
from .geography import to_geographic
from .models import TelemetrySnapshot, TrialSummary, Vec3
from .monitoring import MonitoringModule
from .physics import DeterministicUAVBackend, SimulationBackend
from .safety import SafetyAndEvaluationModule


class SimulationEngine:
    """Runs deterministic closed-loop simulation trials and serves live GUI state."""

    def __init__(
        self,
        config: Optional[ScenarioConfig] = None,
        backend: Optional[SimulationBackend] = None,
        auto_decision: bool = True,
    ) -> None:
        self.cfg = copy.deepcopy(config) if config is not None else ScenarioConfig()
        self.bus = TelemetryEventBus()
        self.backend: SimulationBackend = backend or DeterministicUAVBackend(wind_std=self.cfg.wind_std)
        self.attack_sim = CyberattackEffectSimulator(self.cfg)
        self.controller = UAVNavigationAndGuidance(self.cfg, self.bus)
        self.monitoring = MonitoringModule(self.cfg, self.bus)
        self.decision = CounterUAVDecisionModule(self.cfg, self.bus)
        self.safety = SafetyAndEvaluationModule(self.cfg, self.bus)
        self.rng = random.Random(self.cfg.seed)
        self.auto_decision = auto_decision
        self.finished: bool = False
        self.outcome: Optional[str] = None
        self.success: Optional[bool] = None
        self.scenario_label: str = self.cfg.attack.attack_type
        self.reset(self.cfg, auto_decision=auto_decision)

    def reset(
        self,
        config: Optional[ScenarioConfig] = None,
        auto_decision: Optional[bool] = None,
        scenario_label: Optional[str] = None,
        pilot_mode: bool = False,
    ) -> None:
        if config is not None:
            self.cfg = copy.deepcopy(config)
        if auto_decision is not None:
            self.auto_decision = auto_decision
        self.scenario_label = scenario_label or (
            "baseline" if self.cfg.attack.attack_type == "none" else self.cfg.attack.attack_type
        )
        self.rng = random.Random(self.cfg.seed)
        self.photo_capture = None
        self.bus.reset()
        if isinstance(self.backend, DeterministicUAVBackend):
            self.backend.wind_std = self.cfg.wind_std
            self.backend.set_collision_geometry(
                self.cfg.site.buildings,
                self.cfg.site.outer_half_size,
                world_id=self.cfg.site.world_id,
            )
        start = Vec3(*self.cfg.site.default_start)
        truth = self.backend.reset(start, self.cfg.seed)
        self.attack_sim.reset(self.cfg)
        self.controller.reset(self.cfg, keep_pilot_mode=pilot_mode)
        self.monitoring.reset(self.cfg)
        self.decision.reset(self.cfg, auto_mode=self.auto_decision)
        self.safety.reset(self.cfg)
        self.finished = False
        self.outcome = None
        self.success = None

        self.bus.record_event(
            0.0,
            "SYSTEM",
            "SimulationEngine",
            "SIM_INITIALIZED",
            f"Initialized simulated trial (scenario={self.scenario_label}, seed={self.cfg.seed}, backend={self.backend.name})",
        )
        # Push initial t=0 telemetry snapshot
        snap = TelemetrySnapshot(
            time_s=0.0,
            p_reference=truth.position,
            p_reported=truth.position,
            velocity=truth.velocity,
            attitude=truth.attitude,
            speed=truth.speed,
            e_k=0.0,
            path_deviation=0.0,
            flight_mode=self.controller.flight_mode,
            nav_status="NOMINAL",
            link_status="NOMINAL",
            link_health=1.0,
            packet_loss_rate=0.0,
            message_age_s=0.0,
            mission_progress=0.0,
            waypoint_index=0,
            total_waypoints=len(self.controller.waypoints),
            security_status="NOMINAL",
            attack_active=False,
            attack_type=self.cfg.attack.attack_type,
            protected_zone_intrusion=False,
            safety_breach=False,
            safety_reasons=[],
            motor_rpms=truth.motor_rpms,
        )
        self.bus.push_telemetry(snap)

    def step(self) -> TelemetrySnapshot:
        if self.finished and self.bus.latest() is not None:
            return self.bus.latest()  # type: ignore[return-value]

        dt = self.cfg.dt
        truth = self.backend.get_ground_truth()

        # 1. Closed-loop guidance + attack transform + control command
        vel_cmd, yaw_cmd, rx_pkt, pkt_dropped, seq_anomaly = self.controller.step_control(
            truth=truth,
            attack_sim=self.attack_sim,
            rng=self.rng,
            dt=dt,
            allow_guided_recovery=not self.auto_decision,
        )

        # 2. Advance physics with resulting closed-loop command
        new_truth = self.backend.step(vel_cmd, yaw_cmd, dt)

        # 3. Safety & evaluation step
        safety_res = self.safety.evaluate_step(new_truth)
        self._evaluate_imagery(new_truth, safety_res, dt)

        # 4. Monitoring observation step
        mon_res = self.monitoring.observe(
            time_s=new_truth.time_s,
            p_reference=new_truth.position,
            p_reported=self.controller.p_reported,
            rx_packet=rx_pkt,
            packet_dropped=pkt_dropped,
            seq_anomaly=seq_anomaly,
            last_rx_time_s=self.controller.last_c2_rx_time_s,
            safety_breach=safety_res["active_safety_breach"],
            dt=dt,
            unauth_rejected=(
                self.controller.last_command_response is not None
                and self.controller.last_command_response.get("status") == "REJECTED"
            ),
            attack_active=self.attack_sim.is_effect_window(new_truth.time_s),
        )

        # 5. Counter-UAV decision step
        decision_breach = (
            safety_res["active_safety_breach"]
            if self.controller.pilot_session
            else safety_res["safety_breach"]
        )
        self.decision.step_decision(
            time_s=new_truth.time_s,
            p_reference=new_truth.position,
            safety_breach=decision_breach,
            monitoring_anomaly=mon_res["step_anomaly"],
            attack_sim=self.attack_sim,
            unauth_rejected=mon_res["unauth_only_rejected"],
            min_obstacle_clearance_m=safety_res["min_obstacle_clearance_m"],
            altitude_agl_m=safety_res["altitude_agl_m"],
            vel_z=new_truth.velocity.z,
        )

        n_wp = max(1, len(self.controller.waypoints))
        exposure = min(1.0, self.controller.hover_timer_s / self.cfg.site.mission_hover_duration)
        if self.controller.completion_time_s is not None:
            progress = 1.0
        elif self.controller.pilot_session:
            progress = min(0.99, exposure)
        else:
            progress = min(0.99, 0.75 * self.controller.waypoint_index / n_wp + 0.25 * exposure)

        effect_active = self.attack_sim.is_effect_window(new_truth.time_s)
        if not effect_active and self.decision.gate_state == "ACTIVE" and self.attack_sim.actual_stop_s is not None:
            self.decision.gate_state = "EXPIRED"
            self.attack_sim.armed = False
            self.decision.authorized = False
        snap = TelemetrySnapshot(
            time_s=new_truth.time_s,
            p_reference=new_truth.position,
            p_reported=self.controller.p_reported,
            velocity=new_truth.velocity,
            attitude=new_truth.attitude,
            speed=new_truth.speed,
            e_k=mon_res["e_k"],
            path_deviation=safety_res["path_deviation"],
            flight_mode=self.controller.flight_mode,
            nav_status=mon_res["nav_status"],
            link_status=mon_res["link_status"],
            link_health=mon_res["link_health"],
            packet_loss_rate=mon_res["loss_rate"],
            message_age_s=mon_res["msg_age"],
            mission_progress=progress,
            waypoint_index=self.controller.waypoint_index,
            total_waypoints=n_wp,
            security_status=mon_res["security_status"],
            attack_active=effect_active,
            attack_type=self.cfg.attack.attack_type,
            protected_zone_intrusion=safety_res["protected_zone_intrusion"],
            safety_breach=safety_res["safety_breach"],
            safety_reasons=safety_res["safety_reasons"],
            motor_rpms=new_truth.motor_rpms,
        )
        self.bus.push_telemetry(snap)

        # Check end-of-trial conditions (only auto-terminate non-interactive scripted/waypoint runs)
        if self.controller.flight_mode != "MANUAL" and not self.controller.pilot_session:
            rth_returned = (
                self.auto_decision
                and self.controller.flight_mode == "CONTINGENCY_RTH"
                and (new_truth.position.x - self.cfg.site.default_start[0]) ** 2
                + (new_truth.position.y - self.cfg.site.default_start[1]) ** 2
                <= 25.0
            )
            if (
                self.controller.flight_mode == "MISSION_COMPLETE"
                or self.safety.safety_breach
                or rth_returned
                or new_truth.time_s >= self.cfg.safety.mission_deadline_s
            ):
                self._finalize(new_truth.time_s)
        return snap

    def _evaluate_imagery(self, truth, safety, dt: float) -> None:
        """Score a symbolic photograph using simulated physical position."""
        controller = self.controller
        if controller.completion_time_s is not None:
            return
        site = self.cfg.site
        p = truth.position
        target = site.target_waypoint
        distance_sq = (p.x - target[0])**2 + (p.y - target[1])**2 + (p.z - target[2])**2
        eligible = (safety["protected_zone_intrusion"] and not safety["active_safety_breach"]
                    and distance_sq <= site.target_radius**2
                    and truth.time_s <= self.cfg.safety.mission_deadline_s
                    and controller.flight_mode in ("PILOT", "SCRIPTED", "WAYPOINT", "MANUAL"))
        if not eligible:
            controller.hover_timer_s = 0.0
            return
        controller.hover_timer_s += dt
        if controller.hover_timer_s + 1e-9 >= site.mission_hover_duration:
            controller.completion_time_s = truth.time_s
            self.photo_capture = dict(id=uuid4().hex, time_s=round(truth.time_s, 2),
                                      position=p.to_dict(), scenario=self.scenario_label)
            if not controller.pilot_session:
                controller.flight_mode = "MISSION_COMPLETE"
            self.bus.record_event(truth.time_s, "FLIGHT", "SimulationEngine",
                                  "MISSION_ACTION_COMPLETE", "Simulated aerial photograph collected over the fictional industrial compound.")

    def _finalize(self, end_time_s: float) -> None:
        if self.finished:
            return
        self.finished = True
        if self.attack_sim.active:
            self.attack_sim.stop(end_time_s)
        self.attack_sim.armed = False
        self.decision.authorized = False
        if self.decision.gate_state in ("AUTHORIZED", "ACTIVE"):
            self.decision.gate_state = "FINISHED"
        self.outcome, self.success = self.decision.classify_outcome(
            flight_mode=self.controller.flight_mode,
            completion_time_s=self.controller.completion_time_s,
            max_path_deviation_m=self.safety.max_path_deviation_m,
            safety_breach=self.safety.safety_breach,
            end_time_s=end_time_s,
        )
        self.bus.record_event(
            end_time_s,
            "POST_INTERVENTION",
            "CounterUAVDecisionModule",
            "FINAL_OUTCOME",
            f"Outcome={self.outcome}, success={self.success}, safety_breach={self.safety.safety_breach}",
        )

    def run_to_completion(self) -> TrialSummary:
        max_steps = int(self.cfg.safety.mission_deadline_s / self.cfg.dt) + 10
        for _ in range(max_steps):
            if self.finished:
                break
            self.step()
        if not self.finished:
            self._finalize(self.backend.get_ground_truth().time_s)

        tl = self.decision.timeline
        pre_delay: Optional[float] = None
        if tl.threat_identified_s is not None and tl.attack_start_s is not None:
            pre_delay = max(0.0, tl.attack_start_s - tl.threat_identified_s)
        elif tl.threat_identified_s is not None and tl.auth_checked_s is not None:
            pre_delay = max(0.0, tl.auth_checked_s - tl.threat_identified_s)

        post_delay: Optional[float] = None
        if tl.attack_start_s is not None and tl.effect_observed_s is not None:
            post_delay = max(0.0, tl.effect_observed_s - tl.attack_start_s)

        # PDF section 8 measures observed anomaly -> recorded decision, separately
        # from effect launch -> detection. No observation/decision is not zero.
        first_anomaly = self.monitoring.first_anomaly_s
        decision_delay: Optional[float] = None
        if first_anomaly is not None and tl.decision_s is not None and tl.decision_s >= first_anomaly:
            decision_delay = tl.decision_s - first_anomaly

        ground_truth_attack = self.cfg.attack.attack_type not in ("none", "benign_noisy")
        return TrialSummary(
            scenario_label=self.scenario_label,
            attack_type=self.cfg.attack.attack_type,
            seed=self.cfg.seed,
            outcome=self.outcome or "delayed",
            success=bool(self.success),
            safety_breach=self.safety.safety_breach,
            safety_reasons=list(self.safety.safety_reasons),
            protected_zone_intruded=self.safety.protected_zone_intruded,
            duration_s=round(self.backend.get_ground_truth().time_s, 3),
            completion_time_s=round(self.controller.completion_time_s, 3) if self.controller.completion_time_s is not None else None,
            max_ek_m=round(self.monitoring.max_ek_m, 3),
            mean_ek_m=round(self.monitoring.mean_ek_m, 3),
            max_path_deviation_m=round(self.safety.max_path_deviation_m, 3),
            rmse_path_deviation_m=round(self.safety.rmse_path_deviation_m, 3),
            pre_intervention_delay_s=round(pre_delay, 3) if pre_delay is not None else None,
            post_intervention_delay_s=round(post_delay, 3) if post_delay is not None else None,
            ground_truth_attack=ground_truth_attack,
            anomaly_detected=self.monitoring.anomaly_detected,
            timeline=tl,
            simulated=True,
            first_anomaly_s=round(first_anomaly, 3) if first_anomaly is not None else None,
            detection_decision_delay_s=round(decision_delay, 3) if decision_delay is not None else None,
        )

    def get_live_state(self) -> Dict[str, Any]:
        latest = self.bus.latest()
        latest_dict: Optional[Dict[str, Any]] = None
        if latest is not None:
            latest_dict = latest.to_dict()
            # Live controls may change between samples. The history keeps the
            # values that were actually recorded at each simulation tick.
            latest_dict["attack_active"] = self.attack_sim.active and not self.finished
            latest_dict["attack_type"] = self.cfg.attack.attack_type
            latest_dict["command_response"] = self.controller.last_command_response
            latest_dict["unauth_target"] = (
                self.controller._unauth_override_target.to_dict()
                if self.controller._unauth_override_target is not None
                else None
            )
            if not self.finished:
                latest_dict["flight_mode"] = self.controller.flight_mode
                latest_dict["p_reported"] = self.controller.p_reported.to_dict()
                latest_dict["e_k"] = round(
                    ((self.controller.p_reported.x - latest.p_reference.x) ** 2
                     + (self.controller.p_reported.y - latest.p_reference.y) ** 2
                     + (self.controller.p_reported.z - latest.p_reference.z) ** 2) ** 0.5,
                    4,
                )
            wid = self.cfg.site.world_id
            ref_lon, ref_lat = to_geographic(latest.p_reference.x, latest.p_reference.y, world_id=wid)
            rep_pos = self.controller.p_reported if not self.finished else latest.p_reported
            rep_lon, rep_lat = to_geographic(rep_pos.x, rep_pos.y, world_id=wid)
            latest_dict["p_reference_geo"] = {"lat": round(ref_lat, 8), "lon": round(ref_lon, 8)}
            latest_dict["p_reported_geo"] = {"lat": round(rep_lat, 8), "lon": round(rep_lon, 8)}
            latest_dict["photo_exposure_s"] = round(self.controller.hover_timer_s, 2)
            latest_dict["contact_surface"] = self.backend.contact_surface
            latest_dict["contact_building"] = self.backend.last_collision
            latest_dict["active_safety_breach"] = self.safety.active_safety_breach
            latest_dict["active_safety_reasons"] = list(self.safety.active_safety_reasons)
        return {
            "simulated": True,
            "backend": self.backend.name,
            "scenario_label": self.scenario_label,
            "photo_capture": self.photo_capture,
            "finished": self.finished,
            "outcome": self.outcome,
            "success": self.success,
            "gate_state": self.decision.gate_state,
            "authorized": self.decision.authorized,
            "threat_detected": self.decision.threat_detected,
            "timeline": self.decision.timeline.to_dict(),
            "config": self.cfg.to_dict(),
            "waypoints": [wp.to_dict() for wp in self.controller.waypoints],
            "latest": latest_dict,
            "history": self.bus.to_dict(tail_telemetry=600, tail_events=80, tail_alerts=40),
        }
