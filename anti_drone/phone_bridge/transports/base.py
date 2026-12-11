"""Abstract plain-transport interface and link statistics."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Optional

from ..protocol import DisplayFrame, SensorFrame


@dataclass
class TransportStats:
    """Observable transport health statistics (read-only telemetry)."""

    transport_name: str = "none"
    connected: bool = False
    peer_name: str = ""
    peer_address: str = ""
    rssi_dbm: Optional[int] = None
    mtu: int = 247
    rx_frames: int = 0
    tx_frames: int = 0
    bad_frames: int = 0
    reconnects: int = 0
    rx_rate_hz: float = 0.0
    last_rx_age_s: float = 0.0

    def to_dict(self) -> dict:
        return {
            "transport_name": self.transport_name,
            "connected": self.connected,
            "peer_name": self.peer_name,
            "peer_address": self.peer_address,
            "rssi_dbm": self.rssi_dbm,
            "mtu": self.mtu,
            "rx_frames": self.rx_frames,
            "tx_frames": self.tx_frames,
            "bad_frames": self.bad_frames,
            "reconnects": self.reconnects,
            "rx_rate_hz": round(self.rx_rate_hz, 2),
            "last_rx_age_s": round(self.last_rx_age_s, 3),
        }


class PhoneTransport(ABC):
    """Plain bidirectional frame transport between phone and laptop."""

    name: str = "abstract"

    @abstractmethod
    def start(self) -> None:
        """Start transport and prepare to accept/connect to the allowlisted phone."""

    @abstractmethod
    def stop(self) -> None:
        """Cleanly close the transport and background resources."""

    @abstractmethod
    def poll_sensor(self, sim_time_s: float) -> Optional[SensorFrame]:
        """Return the latest received SensorFrame if available, else None."""

    @abstractmethod
    def send_display(self, frame: DisplayFrame) -> bool:
        """Send a DisplayFrame to the phone. Returns True if queued/sent."""

    @abstractmethod
    def stats(self) -> TransportStats:
        """Return current transport link statistics."""
