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
from .estimator import EstimatedState, OnboardEKF
from .event_bus import TelemetryEventBus
from .geography import to_geographic
from .logger import SimulationSessionLogger
from .models import TelemetrySnapshot, TrialSummary, Vec3, vec_dist
from .monitoring import MonitoringModule
from .physics import DeterministicUAVBackend, SimulationBackend
from .rf_channel import RFChannelModel, RfLinkState
from .safety import SafetyAndEvaluationModule
from .sensors import UAVSensorSuite
from .tracker import DefenderCUASTracker, TrackerObservation


class SimulationEngine:
    """Runs deterministic closed-loop simulation trials and serves live GUI state."""

    def __init__(
        self,
        config: Optional[ScenarioConfig] = None,
        backend: Optional[SimulationBackend] = None,
        auto_decision: bool = True,
        session_logger: Optional[SimulationSessionLogger] = None,
    ) -> None:
        self.cfg = copy.deepcopy(config) if config is not None else ScenarioConfig()
        self.logger: Optional[SimulationSessionLogger] = session_logger
        self._logged_event_total: int = 0
        self._logged_alert_total: int = 0
        self.bus = TelemetryEventBus()
        self.backend: SimulationBackend = backend or DeterministicUAVBackend(wind_std=self.cfg.wind_std)
        self.attack_sim = CyberattackEffectSimulator(self.cfg)
        self.rf_channel = RFChannelModel(self.cfg)
        self.sensors = UAVSensorSuite(self.cfg)
        self.estimator = OnboardEKF(self.cfg, self.bus)
        self.controller = UAVNavigationAndGuidance(self.cfg, self.bus)
        self.tracker = DefenderCUASTracker(self.cfg)
        self.monitoring = MonitoringModule(self.cfg, self.bus)
        self.decision = CounterUAVDecisionModule(self.cfg, self.bus)
        self.safety = SafetyAndEvaluationModule(self.cfg, self.bus)
        self.rng = random.Random(self.cfg.seed)
        self.auto_decision = auto_decision
        self._last_truth_pos: Vec3 = Vec3(*self.cfg.site.default_start)
        self._last_est: EstimatedState = self.estimator.current_state(0.0)
        self._last_rf: RfLinkState = self.rf_channel.evaluate(0.0, self._last_truth_pos)
        self._last_tracker: TrackerObservation = self.tracker.observe(
            0.0, self._last_truth_pos, self._last_truth_pos, self._last_rf, self.cfg.dt
        )
        self.finished: bool = False
        self.outcome: Optional[str] = None
        self.success: Optional[bool] = None
        self.stop_reason: Optional[str] = None
        self.scenario_label: str = self.cfg.attack.attack_type
        self.reset(self.cfg, auto_decision=auto_decision)

    def set_logger(
        self,
        session_logger: Optional[SimulationSessionLogger],
        start_reason: str = "LOGGER_ATTACHED",
    ) -> None:
        self.logger = session_logger
        if self.logger is not None:
            truth = self.backend.get_ground_truth()
            self.logger.start_session(
                reason=start_reason,
                cfg=self.cfg,
                scenario_label=self.scenario_label,
                backend_name=self.backend.name,
                pilot_mode=self.controller.pilot_session,
                auto_decision=self.auto_decision,
                start_pos=truth.position,
                waypoints=list(self.controller.waypoints),
            )
            self._logged_event_total = self.bus.total_events_recorded
            self._logged_alert_total = self.bus.total_alerts_recorded

    def reset(
        self,
        config: Optional[ScenarioConfig] = None,
        auto_decision: Optional[bool] = None,
        scenario_label: Optional[str] = None,
        pilot_mode: bool = False,
        log_reason: str = "SIM_RESET",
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
            self.backend.crash_impact_speed_mps = (
                self.cfg.crash_impact_speed_mps if self.cfg.crash_impact_speed_mps > 0.0 else None
            )
            self.backend.set_collision_geometry(
                self.cfg.site.buildings,
                self.cfg.site.outer_half_size,
                world_id=self.cfg.site.world_id,
            )
        start = Vec3(*self.cfg.site.default_start)
        if isinstance(self.backend, DeterministicUAVBackend):
            truth = self.backend.reset(start, self.cfg.seed, initial_battery_soc=self.cfg.initial_battery_soc)
        else:
            truth = self.backend.reset(start, self.cfg.seed)
        self.attack_sim.reset(self.cfg)
        self.rf_channel.reset(self.cfg)
        self.sensors.reset(self.cfg)
        self.estimator.reset(
            self.cfg,
            start_pos=truth.position,
            start_vel=truth.velocity,
            start_att=truth.attitude,
        )
        self.controller.reset(self.cfg, keep_pilot_mode=pilot_mode)
        self.tracker.reset(self.cfg, start_pos=truth.position)
        self.monitoring.reset(self.cfg)
        self.decision.reset(self.cfg, auto_mode=self.auto_decision)
        self.safety.reset(self.cfg)
        self._last_truth_pos = truth.position
        self._last_est = self.estimator.current_state(0.0)
        self._last_rf = self.rf_channel.evaluate(0.0, truth.position)
        self._last_tracker = self.tracker.observe(
            0.0, truth.position, truth.position, self._last_rf, self.cfg.dt
        )
        self.finished = False
        self.outcome = None
        self.success = None
        self.stop_reason = None
        self._logged_event_total = 0
        self._logged_alert_total = 0

        if self.logger is not None:
            self.logger.start_session(
                reason=log_reason,
                cfg=self.cfg,
                scenario_label=self.scenario_label,
                backend_name=self.backend.name,
                pilot_mode=self.controller.pilot_session,
                auto_decision=self.auto_decision,
                start_pos=truth.position,
                waypoints=list(self.controller.waypoints),
            )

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

        # If an external test teleported the rigid body directly (> 5 m in one tick),
        # re-synchronize the onboard EKF and hover anchor to the teleported physical pose.
        if vec_dist(truth.position, self._last_truth_pos) > 5.0:
            self.estimator.sync_state(truth.position, truth.velocity, truth.attitude)
            self._last_est = self.estimator.current_state(truth.time_s)
            self.controller.p_reported = self._last_est.position
            self.tracker.reset(self.cfg, start_pos=truth.position)
            if self.controller._pilot_hold_latched:
                self.controller._pilot_hold_anchor = self._last_est.position
            self._last_truth_pos = truth.position

        est_before = self._last_est
        rf_active = self.attack_sim.is_effect_window(truth.time_s)
        jam_boost = 6.0 if (rf_active and self.cfg.attack.attack_type == "comms_dos" and self.cfg.attack.dos_blackout) else 0.0
        rf_state = self.rf_channel.evaluate(
            time_s=truth.time_s,
            uav_pos=truth.position,
            defender_rf_active=rf_active,
            jammer_boost_db=jam_boost,
        )
        self._last_rf = rf_state

        # 1. C2 RF channel transform + isolated onboard controller (zero attack_sim reference)
        open_loop_manual = self.controller.flight_mode == "MANUAL" and not self.controller.pilot_session
        inactive_c2 = (
            open_loop_manual
            or self.controller.flight_mode == "ABORTED"
            or (self.controller.flight_mode == "MISSION_COMPLETE" and not self.controller.pilot_session)
        )
        if inactive_c2:
            nominal_pkt = None
            rx_pkt = None
            pkt_dropped = False
        elif self.controller.pilot_session and self.controller.pilot_link_lost:
            nominal_pkt = None
            rx_pkt = None
            pkt_dropped = True
        else:
            nominal_pkt = self.controller.build_outgoing_c2(truth.time_s)
            rx_pkt, pkt_dropped = self.attack_sim.transform_c2_command(
                nominal_pkt,
                truth.time_s,
                self.rng,
                safe_divert=self.controller.pilot_session or (not self.auto_decision),
                current_pos=truth.position,
                rf_state=rf_state,
            )

        vel_cmd, yaw_cmd, seq_anomaly = self.controller.step_control(
            time_s=truth.time_s,
            dt=dt,
            est=est_before,
            rx_pkt=rx_pkt,
            nominal_pkt=nominal_pkt,
            allow_guided_recovery=not self.auto_decision,
            battery_soc=truth.battery_soc,
        )
        self.controller.last_vel_cmd = vel_cmd

        # 2. Advance 6-DoF rigid-body plant; inner velocity & attitude loops consume EKF estimates
        if isinstance(self.backend, DeterministicUAVBackend) and not open_loop_manual:
            new_truth = self.backend.step(
                vel_cmd,
                yaw_cmd,
                dt,
                est_vel=est_before.velocity,
                est_attitude=est_before.attitude,
            )
        else:
            new_truth = self.backend.step(vel_cmd, yaw_cmd, dt)
        self._last_truth_pos = new_truth.position

        # 3. Sample onboard physical sensors at t + dt (ONLY GNSS antenna sees GNSS spoofing / meaconing)
        accel_true = getattr(self.backend, "last_accel_world", Vec3())
        gyro_avg_rps = getattr(self.backend, "last_gyro_avg_rps", None)
        sensor_bundle = self.sensors.sample(
            new_truth,
            accel_true,
            self.attack_sim,
            dt,
            gyro_avg_rps=gyro_avg_rps,
            rf_state=rf_state,
        )

        # 4. Onboard EKF fuses IMU + Barometer + Magnetometer + gated 5 Hz GNSS at t + dt
        est = self.estimator.update(sensor_bundle, dt)
        self._last_est = est
        self.controller.p_reported = est.position

        # 3. Safety & evaluation step
        safety_res = self.safety.evaluate_step(new_truth)
        self._evaluate_imagery(new_truth, safety_res, dt)

        # 5. Defender-side C-UAS site radar/EO tracker + Remote-ID observation
        tracker_obs = self.tracker.observe(
            time_s=new_truth.time_s,
            truth_pos=new_truth.position,
            uav_reported_pos=self.controller.p_reported,
            rf_state=rf_state,
            dt=dt,
        )
        self._last_tracker = tracker_obs

        # 6. Monitoring observation step (uses site radar + Remote-ID, not omniscient truth)
        mon_res = self.monitoring.observe(
            time_s=new_truth.time_s,
            p_reference=tracker_obs.radar_position,
            p_reported=tracker_obs.remote_id_position,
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
            gnss_meacon_age_s=self.attack_sim.last_gnss_meacon_age_s,
            radar_quality=tracker_obs.radar_quality,
            remote_id_available=tracker_obs.remote_id_available,
        )

        # 7. Counter-UAV decision step
        decision_breach = (
            safety_res["active_safety_breach"]
            if self.controller.pilot_session
            else safety_res["safety_breach"]
        )
        decision_pos = (
            tracker_obs.radar_position
            if tracker_obs.radar_quality != "COASTING"
            else new_truth.position
        )
        self.decision.step_decision(
            time_s=new_truth.time_s,
            p_reference=decision_pos,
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
        just_finalized = False
        if self.controller.flight_mode != "MANUAL" and not self.controller.pilot_session:
            rth_returned = (
                self.auto_decision
                and self.controller.flight_mode == "CONTINGENCY_RTH"
                and (new_truth.position.x - self.cfg.site.default_start[0]) ** 2
                + (new_truth.position.y - self.cfg.site.default_start[1]) ** 2
                <= 25.0
            )
            term_reason: Optional[str] = None
            if self.controller.flight_mode == "MISSION_COMPLETE":
                term_reason = "MISSION_COMPLETE"
            elif (self.auto_decision and self.safety.safety_breach) or new_truth.crashed:
                term_reason = f"SAFETY_BREACH({','.join(self.safety.safety_reasons)})"
            elif rth_returned:
                term_reason = "RTH_RETURNED_HOME"
            elif self.auto_decision and new_truth.time_s >= self.cfg.safety.mission_deadline_s:
                term_reason = "MISSION_DEADLINE_REACHED"
            if term_reason is not None:
                self._finalize(new_truth.time_s, reason=term_reason, emit_log_end=False)
                just_finalized = True

        if self.logger is not None:
            self._emit_tick_log(
                new_truth=new_truth,
                accel_true=accel_true,
                sensor_bundle=sensor_bundle,
                est=est,
                rf_state=rf_state,
                nominal_pkt=nominal_pkt,
                rx_pkt=rx_pkt,
                pkt_dropped=pkt_dropped,
                seq_anomaly=seq_anomaly,
                vel_cmd=vel_cmd,
                yaw_cmd=yaw_cmd,
                tracker_obs=tracker_obs,
                mon_res=mon_res,
                safety_res=safety_res,
                effect_active=effect_active,
                progress=progress,
            )
            if just_finalized:
                self.logger.log_session_end(
                    end_time_s=new_truth.time_s,
                    stop_reason=self.stop_reason or "FINALIZED",
                    outcome=self.outcome,
                    success=self.success,
                )
        return snap

    @staticmethod
    def _pkt_dict(pkt: Any) -> Optional[Dict[str, Any]]:
        if pkt is None:
            return None
        return {
            "seq": pkt.seq,
            "timestamp_s": round(pkt.timestamp_s, 3),
            "command_type": pkt.command_type,
            "authenticated": pkt.authenticated,
            "target_pos": pkt.target_pos.to_dict(),
            "vel_cmd": pkt.vel_cmd.to_dict(),
            "yaw_rate_dps": round(pkt.yaw_rate_dps, 2),
        }

    def _emit_tick_log(
        self,
        new_truth: Any,
        accel_true: Vec3,
        sensor_bundle: Any,
        est: EstimatedState,
        rf_state: RfLinkState,
        nominal_pkt: Any,
        rx_pkt: Any,
        pkt_dropped: bool,
        seq_anomaly: bool,
        vel_cmd: Vec3,
        yaw_cmd: float,
        tracker_obs: TrackerObservation,
        mon_res: Dict[str, Any],
        safety_res: Dict[str, Any],
        effect_active: bool,
        progress: float,
    ) -> None:
        assert self.logger is not None
        n_ev = self.bus.total_events_recorded - self._logged_event_total
        new_events = self.bus.events[-n_ev:] if n_ev > 0 else []
        self._logged_event_total = self.bus.total_events_recorded

        n_al = self.bus.total_alerts_recorded - self._logged_alert_total
        new_alerts = self.bus.alerts[-n_al:] if n_al > 0 else []
        self._logged_alert_total = self.bus.total_alerts_recorded

        gnss = sensor_bundle.gnss
        gnss_dict = (
            {
                "fix_valid": gnss.fix_valid,
                "position": gnss.position.to_dict(),
                "velocity": gnss.velocity.to_dict(),
                "satellites": gnss.satellites,
                "hdop": round(gnss.hdop, 2),
                "sky_occlusion": round(gnss.sky_occlusion, 2),
            }
            if gnss is not None
            else None
        )
        tick_record: Dict[str, Any] = {
            "sim_time_s": round(new_truth.time_s, 4),
            "truth": {
                **new_truth.to_dict(),
                "accel_world": accel_true.to_dict(),
                "crash_reason": getattr(self.backend, "crash_reason", None),
                "contact_surface": self.backend.contact_surface,
                "contact_building": self.backend.last_collision,
            },
            "sensors": {
                "imu_accel_body": sensor_bundle.imu.accel_body.to_dict(),
                "imu_gyro_rps": sensor_bundle.imu.gyro_body_rps.to_dict(),
                "imu_accel_bias": self.sensors._accel_bias.to_dict(),
                "imu_gyro_bias_rps": self.sensors._gyro_bias_rps.to_dict(),
                "baro_alt_m": round(sensor_bundle.baro.altitude_m, 3),
                "mag_yaw_deg": round(sensor_bundle.mag.yaw_deg, 2),
                "gnss": gnss_dict,
            },
            "ekf": {
                "position": est.position.to_dict(),
                "velocity": est.velocity.to_dict(),
                "attitude": est.attitude.to_dict(),
                "diagnostics": est.diagnostics.to_dict(),
            },
            "rf": rf_state.to_dict(),
            "c2": {
                "nominal_pkt": self._pkt_dict(nominal_pkt),
                "rx_pkt": self._pkt_dict(rx_pkt),
                "packet_dropped": pkt_dropped,
                "seq_anomaly": seq_anomaly,
                "last_c2_rx_time_s": round(self.controller.last_c2_rx_time_s, 3),
                "clean_rx_streak": self.controller._clean_rx_streak,
                "replay_rejected_count": self.controller.replay_rejected_count,
                "last_command_response": self.controller.last_command_response,
            },
            "controller": {
                "flight_mode": self.controller.flight_mode,
                "pilot_session": self.controller.pilot_session,
                "waypoint_index": self.controller.waypoint_index,
                "total_waypoints": len(self.controller.waypoints),
                "mission_progress": round(progress, 4),
                "hover_timer_s": round(self.controller.hover_timer_s, 3),
                "vel_cmd": vel_cmd.to_dict(),
                "yaw_cmd_deg": round(yaw_cmd, 2),
                "pilot_body_vel": self.controller.pilot_body_vel.to_dict(),
                "pilot_hold_latched": self.controller._pilot_hold_latched,
                "pilot_hold_anchor": self.controller._pilot_hold_anchor.to_dict(),
                "rth_latched": self.controller._rth_latched,
                "unauth_override_mode": self.controller._unauth_override_mode,
                "unauth_override_target": (
                    self.controller._unauth_override_target.to_dict()
                    if self.controller._unauth_override_target is not None
                    else None
                ),
                "completion_time_s": self.controller.completion_time_s,
            },
            "attack": {
                "attack_type": self.cfg.attack.attack_type,
                "armed": self.attack_sim.armed,
                "active": self.attack_sim.active,
                "effect_window": effect_active,
                "actual_start_s": self.attack_sim.actual_start_s,
                "actual_stop_s": self.attack_sim.actual_stop_s,
                "manually_stopped": self.attack_sim.manually_stopped,
                "gnss_meacon_age_s": round(self.attack_sim.last_gnss_meacon_age_s, 3),
                "rf_capture_won": self.attack_sim.last_rf_capture_won,
                "spoof_pos_bias": self.attack_sim._last_spoof_bias.to_dict(),
                "spoof_vel_bias": self.attack_sim._last_spoof_vel.to_dict(),
            },
            "tracker": tracker_obs.to_dict(),
            "monitoring": {
                **mon_res,
                "anomaly_detected": self.monitoring.anomaly_detected,
                "first_anomaly_s": self.monitoring.first_anomaly_s,
            },
            "safety": safety_res,
            "decision": {
                "gate_state": self.decision.gate_state,
                "authorized": self.decision.authorized,
                "threat_detected": self.decision.threat_detected,
                "auto_mode": self.decision.auto_mode,
                "timeline": self.decision.timeline.to_dict(),
            },
            "engine": {
                "finished": self.finished,
                "outcome": self.outcome,
                "success": self.success,
                "stop_reason": self.stop_reason,
            },
        }
        self.logger.log_tick(tick_record, new_events, new_alerts)

    def _evaluate_imagery(self, truth, safety, dt: float) -> None:
        """Score a symbolic photograph using simulated physical position."""
        controller = self.controller
        if controller.completion_time_s is not None:
            return
        site = self.cfg.site
        p = truth.position
        target = site.target_waypoint
        distance_sq = (p.x - target[0])**2 + (p.y - target[1])**2 + (p.z - target[2])**2
        within_deadline = (not self.auto_decision) or (truth.time_s <= self.cfg.safety.mission_deadline_s)
        eligible = (safety["protected_zone_intrusion"] and not safety["active_safety_breach"]
                    and distance_sq <= site.target_radius**2
                    and within_deadline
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

    def _finalize(
        self,
        end_time_s: float,
        reason: str = "FINALIZED",
        emit_log_end: bool = True,
    ) -> None:
        if self.finished:
            return
        self.finished = True
        self.stop_reason = reason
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
            f"Outcome={self.outcome}, success={self.success}, safety_breach={self.safety.safety_breach}, stop_reason={reason}",
        )
        if emit_log_end and self.logger is not None:
            self.logger.log_session_end(
                end_time_s=end_time_s,
                stop_reason=reason,
                outcome=self.outcome,
                success=self.success,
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
            latest_dict["est_velocity"] = self._last_est.velocity.to_dict()
            latest_dict["ekf"] = self._last_est.diagnostics.to_dict()
            latest_dict["rf"] = self._last_rf.to_dict()
            latest_dict["tracker"] = self._last_tracker.to_dict()
            truth_now = self.backend.get_ground_truth()
            latest_dict["battery_pct"] = round(truth_now.battery_soc * 100.0, 1)
            latest_dict["battery_voltage_v"] = round(truth_now.battery_voltage_v, 2)
            latest_dict["power_w"] = round(truth_now.power_w, 1)
            latest_dict["crashed"] = truth_now.crashed
        return {
            "simulated": True,
            "backend": self.backend.name,
            "scenario_label": self.scenario_label,
            "photo_capture": self.photo_capture,
            "finished": self.finished,
            "outcome": self.outcome,
            "success": self.success,
            "stop_reason": self.stop_reason,
            "logging": self.logger.get_metadata() if self.logger is not None else None,
            "gate_state": self.decision.gate_state,
            "authorized": self.decision.authorized,
            "threat_detected": self.decision.threat_detected,
            "timeline": self.decision.timeline.to_dict(),
            "config": self.cfg.to_dict(),
            "waypoints": [wp.to_dict() for wp in self.controller.waypoints],
            "latest": latest_dict,
            "history": self.bus.to_dict(tail_telemetry=600, tail_events=80, tail_alerts=40),
        }
