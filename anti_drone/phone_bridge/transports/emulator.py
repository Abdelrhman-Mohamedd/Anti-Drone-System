"""Deterministic scripted synthetic phone transport for phone-less testing & demos.

Produces realistic SensorFrames (gravity-projected accel, angular velocity gyro,
unit rotation quaternion, magnetometer) on a scripted timeline, encoded and decoded
through the exact same binary protocol path used by BLE and USB WebSocket.
Strictly a plain sensor source — contains zero cyber-effect logic.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence

from ..channel import quat_from_euler_deg
from ..protocol import (
    BTN_ARM,
    DisplayFrame,
    SensorFrame,
    decode_frame,
    encode_display,
    encode_sensor,
)
from .base import PhoneTransport, TransportStats


@dataclass(frozen=True)
class ScriptSegment:
    """One deterministic phone-pose segment in a synthetic showcase script."""

    start_s: float
    end_s: float
    azimuth_deg: float
    pitch_deg: float
    roll_deg: float
    button_flags: int = 0


def default_act_script(act: str) -> List[ScriptSegment]:
    """Return a clean, deterministic stage pose script for the requested act.

    Note: initial UAV yaw in the phone demo faces the refinery (~36.2 deg ENU).
    - Positive pitch tilts forward toward the refinery.
    - Negative roll banks LEFT toward the NW safe-diversion corridor.
    """
    if act == "replay":
        return [
            # Neutral pose + ARM press at start
            ScriptSegment(0.0, 1.0, azimuth_deg=0.0, pitch_deg=0.0, roll_deg=0.0, button_flags=BTN_ARM),
            # Brief forward start
            ScriptSegment(1.0, 2.0, azimuth_deg=0.0, pitch_deg=14.0, roll_deg=0.0),
            # Early scripted bank LEFT (~8 s) — recorded as the clean history window
            ScriptSegment(2.0, 10.0, azimuth_deg=0.0, pitch_deg=4.0, roll_deg=-22.0),
            # Level out and tilt FORWARD steadily toward the facility (kept forward during replay!)
            ScriptSegment(10.0, 125.0, azimuth_deg=0.0, pitch_deg=22.0, roll_deg=0.0),
        ]
    if act in ("unauth_off", "unauth_on"):
        return [
            ScriptSegment(0.0, 1.0, azimuth_deg=0.0, pitch_deg=0.0, roll_deg=0.0, button_flags=BTN_ARM),
            # Steady forward approach toward the refinery (~254 m -> arrives dead-center at ~38.5 s under V2 6-DoF physics)
            ScriptSegment(1.0, 38.5, azimuth_deg=0.0, pitch_deg=23.5, roll_deg=0.0),
            # Level out to hover over the target compound for the 5 s exposure hold
            ScriptSegment(38.5, 125.0, azimuth_deg=0.0, pitch_deg=0.0, roll_deg=0.0),
        ]
    # Generic manual cruise
    return [
        ScriptSegment(0.0, 1.0, azimuth_deg=0.0, pitch_deg=0.0, roll_deg=0.0, button_flags=BTN_ARM),
        ScriptSegment(1.0, 125.0, azimuth_deg=0.0, pitch_deg=18.0, roll_deg=0.0),
    ]


class EmulatorPhoneTransport(PhoneTransport):
    """Deterministic scripted synthetic phone using exact binary frame round-trip."""

    name = "emulator"

    def __init__(
        self,
        *,
        script: Optional[Sequence[ScriptSegment]] = None,
        act: str = "replay",
        sample_rate_hz: float = 25.0,
        stop_stream_after_s: Optional[float] = None,
        peer_name: str = "Samsung-Emulator",
    ) -> None:
        self._script: List[ScriptSegment] = list(script) if script is not None else default_act_script(act)
        self._period_s = 1.0 / max(1.0, float(sample_rate_hz))
        self._stop_stream_after_s = stop_stream_after_s
        self._peer_name = peer_name

        self._started = False
        self._seq = 0
        self._last_sample_t: float = -1e9
        self._prev_euler = (0.0, 0.0, 0.0)
        self.received_displays: List[DisplayFrame] = []
        self._stats = TransportStats(
            transport_name="emulator",
            connected=False,
            peer_name=peer_name,
            peer_address="EMULATOR:00:00:00:00:01",
            rssi_dbm=-48,
            mtu=247,
        )

    def start(self) -> None:
        self._started = True
        self._seq = 0
        self._last_sample_t = -1e9
        self._prev_euler = (0.0, 0.0, 0.0)
        self.received_displays.clear()
        self._stats.connected = True
        self._stats.rx_frames = 0
        self._stats.tx_frames = 0

    def stop(self) -> None:
        self._started = False
        self._stats.connected = False

    def _pose_at(self, t_s: float) -> ScriptSegment:
        for seg in self._script:
            if seg.start_s <= t_s < seg.end_s:
                return seg
        return self._script[-1]

    def poll_sensor(self, sim_time_s: float) -> Optional[SensorFrame]:
        if not self._started:
            return None
        if self._stop_stream_after_s is not None and sim_time_s >= self._stop_stream_after_s:
            return None
        if sim_time_s - self._last_sample_t + 1e-9 < self._period_s:
            return None

        dt = self._period_s if self._last_sample_t < 0 else max(1e-3, sim_time_s - self._last_sample_t)
        self._last_sample_t = sim_time_s
        self._seq += 1
        seg = self._pose_at(sim_time_s)
        quat = quat_from_euler_deg(seg.azimuth_deg, seg.pitch_deg, seg.roll_deg)

        # Gravity vector projected into phone body axes (m/s^2)
        p_rad = math.radians(seg.pitch_deg)
        r_rad = math.radians(seg.roll_deg)
        g = 9.81
        ax = -g * math.sin(p_rad)
        ay = g * math.sin(r_rad) * math.cos(p_rad)
        az = g * math.cos(r_rad) * math.cos(p_rad)

        # Angular rates (rad/s) from finite difference of pose
        d_az = ((seg.azimuth_deg - self._prev_euler[0] + 180.0) % 360.0) - 180.0
        d_pi = seg.pitch_deg - self._prev_euler[1]
        d_ro = seg.roll_deg - self._prev_euler[2]
        self._prev_euler = (seg.azimuth_deg, seg.pitch_deg, seg.roll_deg)
        gyro = (
            math.radians(d_ro) / dt,
            math.radians(d_pi) / dt,
            math.radians(d_az) / dt,
        )

        # Nominal Earth magnetic field rotated by azimuth (uT, display-only)
        az_rad = math.radians(seg.azimuth_deg)
        mag = (22.0 * math.cos(az_rad), -22.0 * math.sin(az_rad), -41.0)

        frame = SensorFrame(
            seq=self._seq,
            t_ms=max(0, int(round(sim_time_s * 1000.0))),
            accel_xyz=(ax, ay, az),
            gyro_xyz=gyro,
            quat_wxyz=quat,
            mag_xyz=mag,
            battery_pct=94,
            button_flags=seg.button_flags,
        )
        # Round-trip through the real binary wire codec so emulator exercises protocol framing
        wire = encode_sensor(frame)
        decoded = decode_frame(wire)
        assert isinstance(decoded, SensorFrame)
        self._stats.rx_frames += 1
        self._stats.rx_rate_hz = 1.0 / self._period_s
        return decoded

    def send_display(self, frame: DisplayFrame) -> bool:
        if not self._started:
            return False
        wire = encode_display(frame)
        decoded = decode_frame(wire)
        assert isinstance(decoded, DisplayFrame)
        self.received_displays.append(decoded)
        self._stats.tx_frames += 1
        return True

    def stats(self) -> TransportStats:
        return TransportStats(
            transport_name=self._stats.transport_name,
            connected=self._stats.connected,
            peer_name=self._stats.peer_name,
            peer_address=self._stats.peer_address,
            rssi_dbm=self._stats.rssi_dbm,
            mtu=self._stats.mtu,
            rx_frames=self._stats.rx_frames,
            tx_frames=self._stats.tx_frames,
            bad_frames=self._stats.bad_frames,
            reconnects=self._stats.reconnects,
            rx_rate_hz=self._stats.rx_rate_hz,
            last_rx_age_s=0.0,
        )
