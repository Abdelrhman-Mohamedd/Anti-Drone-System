"""Comprehensive per-session black-box flight & cyber-physical logger.

Writes two synchronized files under ``results/logs/`` for every logged session:
  1. ``session_<UTC>_<id>.jsonl`` — Every-tick machine-readable JSON Lines stream
     capturing ground-truth 6-DoF physics, raw onboard sensors, EKF diagnostics,
     RF link budgets, C2 packets, attack state, Defender Radar/Remote-ID tracks,
     4S LiPo battery & crash status, monitoring, safety, decision timeline,
     API/operator commands, events, and alerts.
  2. ``session_<UTC>_<id>.log`` — Human-readable chronological diagnostic log
     highlighting session config, every operator/API action, every discrete event
     and alert, every mode/attack/EKF/RF/radar/crash state transition, periodic
     1 Hz telemetry lines, and exact final stop reason.

100% pure Python stdlib; zero hardcoded paths.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Dict, List, Optional, TextIO
from uuid import uuid4

from .config import ScenarioConfig
from .models import Alert, EventRecord, Vec3


def _utc_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def _json_safe(value: Any) -> Any:
    """Recursively convert non-finite floats (inf/nan) to None for strict JSON."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    return value


def _sanitize_payload(payload: Dict[str, Any]) -> Dict[str, Any]:
    """Redact sensitive pairing tokens before writing API actions to disk."""
    cleaned: Dict[str, Any] = {}
    for k, v in payload.items():
        if str(k).lower() in {"token", "authorization", "x-lab-token", "key"}:
            cleaned[k] = "<redacted>"
        elif isinstance(v, dict):
            cleaned[k] = _sanitize_payload(v)
        else:
            cleaned[k] = _json_safe(v)
    return cleaned


class SimulationSessionLogger:
    """Thread-safe black-box logger writing paired `.log` and `.jsonl` files."""

    def __init__(self, log_dir: Path, max_sessions: int = 20) -> None:
        self.log_dir = Path(log_dir)
        self.max_sessions = max(1, int(max_sessions))
        self._lock = threading.RLock()
        self._text_fh: Optional[TextIO] = None
        self._jsonl_fh: Optional[TextIO] = None
        self.session_id: Optional[str] = None
        self.text_path: Optional[Path] = None
        self.jsonl_path: Optional[Path] = None
        self.ticks_logged: int = 0
        self.events_logged: int = 0
        self.alerts_logged: int = 0
        self.actions_logged: int = 0
        self._last_flush_mono: float = 0.0
        self._last_summary_sim_t: float = -1e9
        self._last_pilot_sig: Optional[tuple[float, float, float, float]] = None

        # State-transition trackers for crisp human-readable `.log` lines
        self._prev_mode: Optional[str] = None
        self._prev_attack_active: Optional[bool] = None
        self._prev_gate: Optional[str] = None
        self._prev_ekf_glitch: Optional[bool] = None
        self._prev_ekf_resets: int = 0
        self._prev_radar_quality: Optional[str] = None
        self._prev_c2_los: Optional[bool] = None
        self._prev_telem_avail: Optional[bool] = None
        self._prev_crashed: bool = False
        self._prev_contact: Optional[str] = None
        self._prev_safety_breach: bool = False
        self._prev_finished: bool = False

    def _prune_old_sessions(self) -> None:
        if not self.log_dir.is_dir():
            return
        log_files = sorted(self.log_dir.glob("session_*.log"), key=lambda p: p.stat().st_mtime)
        excess = len(log_files) - (self.max_sessions - 1)
        for old_log in log_files[: max(0, excess)]:
            old_jsonl = old_log.with_suffix(".jsonl")
            try:
                old_log.unlink(missing_ok=True)
            except OSError:
                pass
            try:
                old_jsonl.unlink(missing_ok=True)
            except OSError:
                pass

    def _close_locked(self) -> None:
        if self._text_fh is not None:
            try:
                self._text_fh.flush()
                self._text_fh.close()
            except OSError:
                pass
            self._text_fh = None
        if self._jsonl_fh is not None:
            try:
                self._jsonl_fh.flush()
                self._jsonl_fh.close()
            except OSError:
                pass
            self._jsonl_fh = None

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _write_text_locked(self, line: str, flush: bool = False) -> None:
        if self._text_fh is None:
            return
        self._text_fh.write(line + "\n")
        if flush:
            self._text_fh.flush()

    def _write_jsonl_locked(self, record: Dict[str, Any], flush: bool = False) -> None:
        if self._jsonl_fh is None:
            return
        safe = _json_safe(record)
        self._jsonl_fh.write(json.dumps(safe, separators=(",", ":"), allow_nan=False) + "\n")
        if flush:
            self._jsonl_fh.flush()

    def _maybe_flush_locked(self, force: bool = False) -> None:
        now = time.monotonic()
        if force or (now - self._last_flush_mono) >= 0.25:
            if self._text_fh is not None:
                self._text_fh.flush()
            if self._jsonl_fh is not None:
                self._jsonl_fh.flush()
            self._last_flush_mono = now

    def start_session(
        self,
        reason: str,
        cfg: ScenarioConfig,
        scenario_label: str,
        backend_name: str,
        pilot_mode: bool,
        auto_decision: bool,
        start_pos: Vec3,
        waypoints: List[Vec3],
    ) -> str:
        with self._lock:
            prev_text = self.text_path
            prev_jsonl = self.jsonl_path
            prev_ticks = self.ticks_logged
            self._close_locked()
            if prev_ticks == 0 and prev_text is not None and prev_jsonl is not None:
                try:
                    prev_text.unlink(missing_ok=True)
                    prev_jsonl.unlink(missing_ok=True)
                except OSError:
                    pass
            self.log_dir.mkdir(parents=True, exist_ok=True)
            self._prune_old_sessions()

            stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
            sid = f"{stamp}_{uuid4().hex[:6]}"
            self.session_id = sid
            self.text_path = self.log_dir / f"session_{sid}.log"
            self.jsonl_path = self.log_dir / f"session_{sid}.jsonl"
            self._text_fh = self.text_path.open("w", encoding="utf-8", newline="\n")
            self._jsonl_fh = self.jsonl_path.open("w", encoding="utf-8", newline="\n")

            self.ticks_logged = 0
            self.events_logged = 0
            self.alerts_logged = 0
            self.actions_logged = 0
            self._last_summary_sim_t = -1e9
            self._last_pilot_sig = None
            self._prev_mode = None
            self._prev_attack_active = None
            self._prev_gate = None
            self._prev_ekf_glitch = None
            self._prev_ekf_resets = 0
            self._prev_radar_quality = None
            self._prev_c2_los = None
            self._prev_telem_avail = None
            self._prev_crashed = False
            self._prev_contact = None
            self._prev_safety_breach = False
            self._prev_finished = False

            wall = _utc_iso()
            self._write_text_locked("=" * 96)
            self._write_text_locked(f"ANTI-DRONE CPS BLACK-BOX SESSION LOG  |  session_id={sid}  |  utc={wall}")
            self._write_text_locked(
                f"reason={reason}  scenario={scenario_label}  world={cfg.site.world_id}  seed={cfg.seed}  "
                f"dt={cfg.dt}s  pilot_mode={pilot_mode}  auto_decision={auto_decision}  backend={backend_name}"
            )
            self._write_text_locked(
                f"start=({start_pos.x:.2f}, {start_pos.y:.2f}, {start_pos.z:.2f})  "
                f"waypoints={[(round(w.x, 1), round(w.y, 1), round(w.z, 1)) for w in waypoints]}"
            )
            self._write_text_locked(
                f"physics: rf_enabled={cfg.rf_physics_enabled} gcs_tx={cfg.gcs_tx_dbm}dBm def_tx={cfg.defender_tx_dbm}dBm "
                f"gcs_failsafe={cfg.gcs_failsafe_enabled} gcs_override={cfg.gcs_supervisory_override} "
                f"ekf_reset={cfg.ekf_allow_gnss_reset}({cfg.ekf_gnss_reset_timeout_s}s) "
                f"batt={cfg.initial_battery_soc*100:.0f}%(rth@{cfg.low_battery_rth_soc*100:.0f}%) "
                f"crash>={cfg.crash_impact_speed_mps}m/s radar_real={cfg.defender_realistic_sensing} "
                f"confirm_delay={cfg.decision_confirm_delay_s}s"
            )
            self._write_text_locked(f"attack_cfg: {json.dumps(cfg.attack.to_dict(), sort_keys=True)}")
            self._write_text_locked("=" * 96)

            self._write_jsonl_locked(
                {
                    "record_type": "session_start",
                    "session_id": sid,
                    "wall_utc": wall,
                    "sim_time_s": 0.0,
                    "reason": reason,
                    "scenario_label": scenario_label,
                    "backend": backend_name,
                    "pilot_mode": pilot_mode,
                    "auto_decision": auto_decision,
                    "start_pos": start_pos.to_dict(),
                    "waypoints": [w.to_dict() for w in waypoints],
                    "config": cfg.to_dict(),
                },
                flush=True,
            )
            self._maybe_flush_locked(force=True)
            return sid

    def log_action(
        self,
        source: str,
        action: str,
        payload: Dict[str, Any],
        sim_time_s: Optional[float] = None,
        ok: bool = True,
        detail: Optional[str] = None,
    ) -> None:
        with self._lock:
            if self._jsonl_fh is None:
                return
            clean_payload = _sanitize_payload(payload)
            # Deduplicate repeated identical pilot_input heartbeats so logs stay concise yet exact
            if action == "pilot_input" and ok:
                sig = (
                    round(float(payload.get("fwd", 0.0)), 2),
                    round(float(payload.get("right", 0.0)), 2),
                    round(float(payload.get("up", 0.0)), 2),
                    round(float(payload.get("yaw_rate", 0.0)), 1),
                )
                if sig == self._last_pilot_sig:
                    return
                self._last_pilot_sig = sig

            self.actions_logged += 1
            wall = _utc_iso()
            t_str = f"t={sim_time_s:6.2f}s" if sim_time_s is not None else "t=   n/a"
            status_str = "OK" if ok else "REJECTED/ERR"
            extra = f" | {detail}" if detail else ""
            self._write_text_locked(
                f"[{t_str}] ACTION ({source}) {action} [{status_str}] payload={json.dumps(clean_payload, sort_keys=True)}{extra}"
            )
            self._write_jsonl_locked(
                {
                    "record_type": "api_action",
                    "session_id": self.session_id,
                    "wall_utc": wall,
                    "sim_time_s": round(sim_time_s, 3) if sim_time_s is not None else None,
                    "source": source,
                    "action": action,
                    "ok": ok,
                    "detail": detail,
                    "payload": clean_payload,
                }
            )
            self._maybe_flush_locked(force=not ok or action != "pilot_input")

    def log_tick(
        self,
        tick: Dict[str, Any],
        new_events: List[EventRecord],
        new_alerts: List[Alert],
    ) -> None:
        with self._lock:
            if self._jsonl_fh is None:
                return
            self.ticks_logged += 1
            wall = _utc_iso()
            t = float(tick["sim_time_s"])
            t_str = f"t={t:6.2f}s"

            # 1. Full every-tick black-box record in JSONL
            tick_entry = {
                "record_type": "tick",
                "session_id": self.session_id,
                "wall_utc": wall,
                **tick,
            }
            self._write_jsonl_locked(tick_entry)

            # 2. Emit every discrete event & alert into both `.jsonl` and `.log`
            important = False
            for ev in new_events:
                self.events_logged += 1
                important = True
                self._write_text_locked(
                    f"[{t_str}] EVENT  [{ev.phase}/{ev.source_module}] {ev.event_type}: {ev.detail}"
                )
                self._write_jsonl_locked(
                    {
                        "record_type": "event",
                        "session_id": self.session_id,
                        "wall_utc": wall,
                        "sim_time_s": ev.time_s,
                        **ev.to_dict(),
                    }
                )
            for al in new_alerts:
                self.alerts_logged += 1
                important = True
                self._write_text_locked(
                    f"[{t_str}] ALERT  [{al.severity}/{al.source_module}] {al.code}: {al.message} ({al.evidence})"
                )
                self._write_jsonl_locked(
                    {
                        "record_type": "alert",
                        "session_id": self.session_id,
                        "wall_utc": wall,
                        "sim_time_s": al.time_s,
                        **al.to_dict(),
                    }
                )

            # 3. High-signal state transitions in `.log`
            ctrl = tick["controller"]
            atk = tick["attack"]
            ekf_diag = tick["ekf"]["diagnostics"]
            rf = tick["rf"]
            trk = tick["tracker"]
            truth = tick["truth"]
            safety = tick["safety"]
            dec = tick["decision"]
            mon = tick["monitoring"]
            eng = tick["engine"]

            mode = str(ctrl["flight_mode"])
            if self._prev_mode is not None and mode != self._prev_mode:
                important = True
                note = ""
                if mode == "PILOT" and ctrl.get("pilot_hold_latched"):
                    note = " (GPS PosHold latched; stationary hover until stick/WASD input)"
                self._write_text_locked(f"[{t_str}] STATE  flight_mode: {self._prev_mode} -> {mode}{note}")
            self._prev_mode = mode

            atk_active = bool(atk["effect_window"])
            if self._prev_attack_active is not None and atk_active != self._prev_attack_active:
                important = True
                if atk_active:
                    self._write_text_locked(
                        f"[{t_str}] ATTACK STARTED type={atk['attack_type']} start={atk['actual_start_s']}s"
                    )
                else:
                    why = "STOPPED_BY_OPERATOR" if atk["manually_stopped"] else "DURATION_EXPIRED_OR_ABORTED"
                    extra_hold = (
                        " (PILOT mode holds hover with no stick input)"
                        if ctrl["pilot_session"]
                        else f" (guided mode={mode}, finished={eng['finished']})"
                    )
                    self._write_text_locked(
                        f"[{t_str}] ATTACK ENDED   type={atk['attack_type']} reason={why} "
                        f"stop={atk['actual_stop_s']}s{extra_hold}"
                    )
            self._prev_attack_active = atk_active

            gate = str(dec["gate_state"])
            if self._prev_gate is not None and gate != self._prev_gate:
                important = True
                self._write_text_locked(f"[{t_str}] GATE   {self._prev_gate} -> {gate}")
            self._prev_gate = gate

            glitch = bool(ekf_diag["gnss_glitch_active"])
            if self._prev_ekf_glitch is not None and glitch != self._prev_ekf_glitch:
                important = True
                self._write_text_locked(
                    f"[{t_str}] EKF    gnss_glitch: {self._prev_ekf_glitch} -> {glitch} "
                    f"(NIS={ekf_diag['pos_nis']:.1f}, innov={ekf_diag['pos_innovation_m']:.2f}m, "
                    f"rej={ekf_diag['gnss_rejected_count']})"
                )
            self._prev_ekf_glitch = glitch

            resets = int(ekf_diag["gnss_reset_count"])
            if resets > self._prev_ekf_resets:
                important = True
                self._write_text_locked(
                    f"[{t_str}] EKF    gnss_pos_reset #{resets} (e_k={mon['e_k']:.2f}m)"
                )
            self._prev_ekf_resets = resets

            rq = str(trk["radar_quality"])
            if self._prev_radar_quality is not None and rq != self._prev_radar_quality:
                important = True
                self._write_text_locked(
                    f"[{t_str}] RADAR  quality: {self._prev_radar_quality} -> {rq} "
                    f"(range={trk['radar_range_m']:.0f}m, los_blocked={trk['radar_los_blocked']})"
                )
            self._prev_radar_quality = rq

            c2_los = bool(rf["c2_los_blocked"])
            if self._prev_c2_los is not None and c2_los != self._prev_c2_los:
                self._write_text_locked(
                    f"[{t_str}] RF     c2_los_blocked: {self._prev_c2_los} -> {c2_los} "
                    f"(c2_snr={rf['c2_snr_db']:.1f}dB, nlos={rf['c2_nlos_loss_db']:.0f}dB)"
                )
            self._prev_c2_los = c2_los

            telem_ok = bool(rf["telem_available"])
            if self._prev_telem_avail is not None and telem_ok != self._prev_telem_avail:
                important = True
                self._write_text_locked(
                    f"[{t_str}] RF     remote_id_downlink: {self._prev_telem_avail} -> {telem_ok} "
                    f"(telem_snr={rf['telem_snr_db']:.1f}dB)"
                )
            self._prev_telem_avail = telem_ok

            contact = truth["contact_surface"]
            if contact != self._prev_contact and contact is not None:
                important = True
                self._write_text_locked(
                    f"[{t_str}] IMPACT contact={contact} building={truth['contact_building']} "
                    f"speed={truth['speed']:.2f}m/s crashed={truth['crashed']}"
                )
            self._prev_contact = contact

            if truth["crashed"] and not self._prev_crashed:
                important = True
                self._write_text_locked(
                    f"[{t_str}] CRASH  reason={truth['crash_reason']} pos={truth['position']}"
                )
            self._prev_crashed = bool(truth["crashed"])

            if safety["safety_breach"] and not self._prev_safety_breach:
                important = True
                self._write_text_locked(
                    f"[{t_str}] SAFETY BREACH reasons={safety['safety_reasons']}"
                )
            self._prev_safety_breach = bool(safety["safety_breach"])

            # 4. Periodic 1.0 s full-spectrum telemetry summary line in `.log`
            if t - self._last_summary_sim_t >= 0.999 or self.ticks_logged == 1:
                self._last_summary_sim_t = t
                p = truth["position"]
                rpms = truth["motor_rpms"]
                avg_rpm = sum(rpms) / max(1, len(rpms))
                js_txt = f"{rf['js_ratio_db']:.1f}dB" if rf["js_ratio_db"] > -50 else "n/a"
                self._write_text_locked(
                    f"[{t_str}] TELEM  mode={mode:<17s} pos=({p['x']:6.1f},{p['y']:6.1f},{p['z']:5.1f}) "
                    f"spd={truth['speed']:4.1f}m/s e_k={mon['e_k']:5.2f}m dev={safety['path_deviation']:5.1f}m "
                    f"ekf=({'GLITCH' if glitch else ('LOCK' if ekf_diag['gnss_fix_valid'] else 'DR')},sat={ekf_diag['gnss_satellites']},nis={ekf_diag['pos_nis']:.1f}) "
                    f"rf=(c2={rf['c2_snr_db']:.0f}dB,js={js_txt},loss={mon['loss_rate']*100:.0f}%) "
                    f"radar=({rq},rid={'OK' if trk['remote_id_available'] else 'LOST'}) "
                    f"batt=({truth['battery_soc']*100:.1f}%,{truth['battery_voltage_v']:.2f}V,{truth['power_w']:.0f}W,{avg_rpm:.0f}rpm) "
                    f"sec={mon['security_status']} atk={'ON:' + atk['attack_type'] if atk_active else 'OFF'}"
                )

            if eng["finished"] and not self._prev_finished:
                self._prev_finished = True
                important = True
                self._write_text_locked(
                    f"[{t_str}] FINISH stop_reason={eng['stop_reason']} outcome={eng['outcome']} "
                    f"success={eng['success']} safety_breach={safety['safety_breach']}"
                )

            self._maybe_flush_locked(force=important)

    def log_session_end(
        self,
        end_time_s: float,
        stop_reason: str,
        outcome: Optional[str],
        success: Optional[bool],
        summary: Optional[Dict[str, Any]] = None,
    ) -> None:
        with self._lock:
            if self._jsonl_fh is None:
                return
            wall = _utc_iso()
            self._write_text_locked("-" * 96)
            self._write_text_locked(
                f"[t={end_time_s:6.2f}s] SESSION_END stop_reason={stop_reason} outcome={outcome} "
                f"success={success} ticks={self.ticks_logged} events={self.events_logged} "
                f"alerts={self.alerts_logged} actions={self.actions_logged}"
            )
            if summary is not None:
                self._write_text_locked(f"SUMMARY: {json.dumps(_json_safe(summary), sort_keys=True)}")
            self._write_text_locked("-" * 96)
            self._write_jsonl_locked(
                {
                    "record_type": "session_end",
                    "session_id": self.session_id,
                    "wall_utc": wall,
                    "sim_time_s": round(end_time_s, 3),
                    "stop_reason": stop_reason,
                    "outcome": outcome,
                    "success": success,
                    "ticks_logged": self.ticks_logged,
                    "events_logged": self.events_logged,
                    "alerts_logged": self.alerts_logged,
                    "actions_logged": self.actions_logged,
                    "summary": summary,
                },
                flush=True,
            )
            self._maybe_flush_locked(force=True)

    def read_text_log(self) -> str:
        with self._lock:
            self._maybe_flush_locked(force=True)
            if self.text_path is None or not self.text_path.is_file():
                return ""
            return self.text_path.read_text(encoding="utf-8")

    def read_jsonl_log(self) -> str:
        with self._lock:
            self._maybe_flush_locked(force=True)
            if self.jsonl_path is None or not self.jsonl_path.is_file():
                return ""
            return self.jsonl_path.read_text(encoding="utf-8")

    def get_metadata(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "enabled": self._jsonl_fh is not None,
                "session_id": self.session_id,
                "log_file": self.text_path.name if self.text_path is not None else None,
                "jsonl_file": self.jsonl_path.name if self.jsonl_path is not None else None,
                "ticks_logged": self.ticks_logged,
                "events_logged": self.events_logged,
                "alerts_logged": self.alerts_logged,
                "actions_logged": self.actions_logged,
            }
