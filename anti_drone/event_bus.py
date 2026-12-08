"""Shared telemetry & event bus backing all modules and GUI tabs."""

from __future__ import annotations

from typing import Any, Dict, List

from .models import Alert, EventRecord, TelemetrySnapshot


class TelemetryEventBus:
    """In-memory shared state store and chronological event log."""

    def __init__(self, max_history: int = 2500) -> None:
        self.max_history = max_history
        self.telemetry_history: List[TelemetrySnapshot] = []
        self.events: List[EventRecord] = []
        self.alerts: List[Alert] = []
        self._seen_alert_keys: set[tuple[str, int]] = set()
        self.total_events_recorded: int = 0
        self.total_alerts_recorded: int = 0

    def reset(self) -> None:
        self.telemetry_history.clear()
        self.events.clear()
        self.alerts.clear()
        self._seen_alert_keys.clear()
        self.total_events_recorded = 0
        self.total_alerts_recorded = 0

    def push_telemetry(self, snap: TelemetrySnapshot) -> None:
        self.telemetry_history.append(snap)
        if len(self.telemetry_history) > self.max_history:
            self.telemetry_history = self.telemetry_history[-self.max_history :]

    def record_event(
        self, time_s: float, phase: str, source_module: str, event_type: str, detail: str
    ) -> EventRecord:
        ev = EventRecord(
            time_s=time_s,
            phase=phase,
            source_module=source_module,
            event_type=event_type,
            detail=detail,
        )
        self.events.append(ev)
        self.total_events_recorded += 1
        if len(self.events) > self.max_history:
            self.events = self.events[-self.max_history :]
        return ev

    def record_alert(
        self,
        time_s: float,
        severity: str,
        source_module: str,
        code: str,
        message: str,
        evidence: str,
        cooldown_bucket_s: float = 2.0,
    ) -> Alert | None:
        bucket = int(time_s / max(0.5, cooldown_bucket_s))
        key = (code, bucket)
        if key in self._seen_alert_keys:
            return None
        self._seen_alert_keys.add(key)
        al = Alert(
            time_s=time_s,
            severity=severity,
            source_module=source_module,
            code=code,
            message=message,
            evidence=evidence,
        )
        self.alerts.append(al)
        self.total_alerts_recorded += 1
        if len(self.alerts) > 500:
            self.alerts = self.alerts[-500:]
        return al

    def latest(self) -> TelemetrySnapshot | None:
        return self.telemetry_history[-1] if self.telemetry_history else None

    def to_dict(self, tail_telemetry: int = 400, tail_events: int = 80, tail_alerts: int = 40) -> Dict[str, Any]:
        return {
            "telemetry": [t.to_dict() for t in self.telemetry_history[-tail_telemetry:]],
            "events": [e.to_dict() for e in self.events[-tail_events:]],
            "alerts": [a.to_dict() for a in self.alerts[-tail_alerts:]],
        }
