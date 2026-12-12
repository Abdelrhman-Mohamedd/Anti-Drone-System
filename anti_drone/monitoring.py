"""Monitoring module: telemetry consistency, link health, freshness, and alerts."""

from __future__ import annotations

from collections import deque
from typing import Deque, Optional

from .config import ScenarioConfig
from .event_bus import TelemetryEventBus
from .models import CommandPacket, Vec3, clamp, vec_dist


class MonitoringModule:
    """Observes p_reference(k), p_reported(k), link status, and message freshness.

    Explicitly treats high e(k) or link degradation as *inconsistencies* rather
    than definitive proof of a specific attack type.
    """

    def __init__(self, config: ScenarioConfig, bus: TelemetryEventBus) -> None:
        self.cfg = config
        self.bus = bus
        self._drop_window: Deque[int] = deque(maxlen=30)
        self._ek_sustained_s: float = 0.0
        self._link_sustained_s: float = 0.0
        self._stale_sustained_s: float = 0.0
        self._last_unauth_frame_s: float = -1e9
        self.security_status: str = "NOMINAL"
        self.anomaly_detected: bool = False
        self.first_anomaly_s: Optional[float] = None
        self.max_ek_m: float = 0.0
        self._ek_sum: float = 0.0
        self._ek_count: int = 0

    def reset(self, config: Optional[ScenarioConfig] = None) -> None:
        if config is not None:
            self.cfg = config
        self._drop_window.clear()
        self._ek_sustained_s = 0.0
        self._link_sustained_s = 0.0
        self._stale_sustained_s = 0.0
        self._last_unauth_frame_s = -1e9
        self.security_status = "NOMINAL"
        self.anomaly_detected = False
        self.first_anomaly_s = None
        self.max_ek_m = 0.0
        self._ek_sum = 0.0
        self._ek_count = 0

    def observe(
        self,
        time_s: float,
        p_reference: Vec3,
        p_reported: Vec3,
        rx_packet: Optional[CommandPacket],
        packet_dropped: bool,
        seq_anomaly: bool,
        last_rx_time_s: float,
        safety_breach: bool,
        dt: float,
        unauth_rejected: bool = False,
        attack_active: bool = False,
        gnss_meacon_age_s: float = 0.0,
        radar_quality: str = "LOCKED",
        remote_id_available: bool = True,
    ) -> dict:
        track_comparable = (radar_quality != "COASTING") and remote_id_available
        if track_comparable:
            e_k = vec_dist(p_reported, p_reference)
            self.max_ek_m = max(self.max_ek_m, e_k)
            self._ek_sum += e_k
            self._ek_count += 1
        else:
            e_k = 0.0

        self._drop_window.append(1 if (rx_packet is None or packet_dropped) else 0)
        loss_rate = sum(self._drop_window) / max(1, len(self._drop_window))
        link_silence = max(0.0, time_s - last_rx_time_s)
        c2_age = max(0.0, time_s - rx_packet.timestamp_s) if rx_packet is not None else link_silence
        msg_age = max(c2_age, max(0.0, gnss_meacon_age_s))
        latency_penalty = clamp((msg_age - 0.4) * 0.16, 0.0, 0.55)
        link_health = clamp(1.0 - 0.65 * loss_rate - 0.12 * link_silence - latency_penalty, 0.0, 1.0)

        # Navigation consistency check (sustained e(k) > 4.5 m avoids benign 1-step jitter spikes)
        if track_comparable and e_k > 4.5:
            self._ek_sustained_s += dt
        elif not track_comparable:
            self._ek_sustained_s = max(0.0, self._ek_sustained_s - dt)
        else:
            self._ek_sustained_s = max(0.0, self._ek_sustained_s - dt * 2.0)

        # Link degradation check (packet loss, link silence, or non-replay high latency >= 1.5 s)
        if loss_rate > 0.35 or link_silence >= 1.5 or (msg_age >= 1.5 and not seq_anomaly):
            self._link_sustained_s += dt
        else:
            self._link_sustained_s = max(0.0, self._link_sustained_s - dt * 2.0)

        # Freshness / sequence check (replay or high-latency stale message detection)
        if seq_anomaly or (rx_packet is not None and msg_age >= 1.95):
            self._stale_sustained_s += dt
        else:
            self._stale_sustained_s = max(0.0, self._stale_sustained_s - dt * 2.0)

        nav_status = "NOMINAL"
        link_status = "NOMINAL"
        step_anomaly = False

        if self._ek_sustained_s >= 0.5:
            nav_status = "INCONSISTENCY"
            step_anomaly = True
            self.bus.record_alert(
                time_s,
                "WARNING",
                "MonitoringModule",
                "NAV_INCONSISTENCY",
                "Reported vs. reference position disagreement above threshold (inconsistency, not proof)",
                f"e(k)={e_k:.2f} m > 4.5 m for {self._ek_sustained_s:.1f} s",
            )

        if self._link_sustained_s >= 0.6:
            link_status = "LOST" if link_silence >= 2.0 else "DEGRADED"
            step_anomaly = True
            self.bus.record_alert(
                time_s,
                "WARNING",
                "MonitoringModule",
                "LINK_DEGRADATION",
                "Command/telemetry link degradation inconsistency observed",
                f"loss={loss_rate * 100:.0f}%, silence={link_silence:.1f} s",
            )

        if self._stale_sustained_s >= 0.4:
            link_status = "STALE"
            step_anomaly = True
            self.bus.record_alert(
                time_s,
                "WARNING",
                "MonitoringModule",
                "STALE_MESSAGE",
                "Stale or non-monotonic message freshness inconsistency observed",
                f"msg_age={msg_age:.1f} s",
            )

        if rx_packet is not None and not rx_packet.authenticated:
            step_anomaly = True
            self._last_unauth_frame_s = time_s
            self.bus.record_alert(
                time_s,
                "CRITICAL",
                "MonitoringModule",
                "UNAUTH_COMMAND",
                "Unauthenticated command frame observed on C2 channel",
                f"cmd={rx_packet.command_type}, seq={rx_packet.seq}",
            )

        if step_anomaly:
            self.anomaly_detected = True
            if self.first_anomaly_s is None:
                self.first_anomaly_s = time_s

        unauth_frame_now = rx_packet is not None and not rx_packet.authenticated
        unauth_recent = attack_active and (time_s - self._last_unauth_frame_s <= 1.25)
        unauth_only_rejected = (
            unauth_rejected
            and (unauth_frame_now or unauth_recent)
            and nav_status == "NOMINAL"
            and link_status == "NOMINAL"
        )
        if safety_breach:
            self.security_status = "SAFETY_ALERT"
        elif step_anomaly or unauth_recent:
            self.security_status = (
                "EFFECT_VERIFIED" if (attack_active and not unauth_only_rejected) else "SUSPICIOUS"
            )
        elif e_k > 3.0 or loss_rate > 0.15:
            self.security_status = "SUSPICIOUS"
        else:
            self.security_status = "NOMINAL"

        return {
            "e_k": e_k,
            "loss_rate": loss_rate,
            "link_health": link_health,
            "msg_age": msg_age,
            "nav_status": nav_status,
            "link_status": link_status,
            "security_status": self.security_status,
            "step_anomaly": step_anomaly,
            "unauth_only_rejected": unauth_only_rejected,
        }

    @property
    def mean_ek_m(self) -> float:
        return self._ek_sum / max(1, self._ek_count)
