"""In-memory `phone_sensors` channel and pure-software replay hook (Act 1).

Compliance rules #1, #2, #6:
- Receives RAW sensor samples ONLY after a plain transport has already delivered them.
- Never touches BLE/radio links or the phone's hardware sensors.
- Produces PERCEIVED samples purely in memory; during Act 1 Replay,
  perceived(t) = raw(t - delta), keeping original `seq` and `t_measured_s`.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Tuple

from .protocol import SensorFrame

CHANNEL_PHONE_SENSORS = "phone_sensors"


def quat_normalize(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / n, x / n, y / n, z / n)


def quat_conjugate(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    w, x, y, z = q
    return (w, -x, -y, -z)


def quat_multiply(
    a: Tuple[float, float, float, float],
    b: Tuple[float, float, float, float],
) -> Tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_from_euler_deg(azimuth_deg: float, pitch_deg: float, roll_deg: float) -> Tuple[float, float, float, float]:
    """Build unit quaternion (w, x, y, z) from intrinsic ZYX (yaw=azimuth, pitch, roll) degrees.

    Convention (consistent with phone held screen-up, top pointing forward):
    - +pitch_deg: nose pitched forward (tilting top of phone down -> forward flight)
    - +roll_deg: right side rolled down (banking right -> rightward flight)
    - +azimuth_deg: clockwise/heading angle in degrees
    """
    hy = math.radians(azimuth_deg) * 0.5
    hp = math.radians(pitch_deg) * 0.5
    hr = math.radians(roll_deg) * 0.5
    cy, sy = math.cos(hy), math.sin(hy)
    cp, sp = math.cos(hp), math.sin(hp)
    cr, sr = math.cos(hr), math.sin(hr)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return quat_normalize((w, x, y, z))


def quat_to_euler_deg(q: Tuple[float, float, float, float]) -> Tuple[float, float, float]:
    """Extract (azimuth_deg, pitch_deg, roll_deg) from unit quaternion (w, x, y, z)."""
    w, x, y, z = quat_normalize(q)
    # Roll (x-axis)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))
    # Pitch (y-axis)
    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.degrees(math.asin(sinp))
    # Azimuth / yaw (z-axis)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    azimuth = math.degrees(math.atan2(siny_cosp, cosy_cosp)) % 360.0
    return (azimuth, pitch, roll)


@dataclass(frozen=True)
class PhoneSensorSample:
    """In-memory message flowing on the `phone_sensors` channel."""

    seq: int
    t_measured_s: float
    accel_xyz: Tuple[float, float, float]
    gyro_xyz: Tuple[float, float, float]
    quat_wxyz: Tuple[float, float, float, float]
    mag_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    battery_pct: int = 100
    button_flags: int = 0
    channel: str = CHANNEL_PHONE_SENSORS

    @classmethod
    def from_frame(cls, frame: SensorFrame, t_measured_s: float) -> "PhoneSensorSample":
        return cls(
            seq=frame.seq,
            t_measured_s=t_measured_s,
            accel_xyz=frame.accel_xyz,
            gyro_xyz=frame.gyro_xyz,
            quat_wxyz=quat_normalize(frame.quat_wxyz),
            mag_xyz=frame.mag_xyz,
            battery_pct=frame.battery_pct,
            button_flags=frame.button_flags,
        )

    def euler_deg(self) -> Tuple[float, float, float]:
        return quat_to_euler_deg(self.quat_wxyz)

    def to_dict(self) -> dict:
        az, pi, ro = self.euler_deg()
        return {
            "seq": self.seq,
            "t_measured_s": round(self.t_measured_s, 3),
            "accel_xyz": [round(v, 3) for v in self.accel_xyz],
            "gyro_xyz": [round(v, 3) for v in self.gyro_xyz],
            "euler_deg": [round(az, 2), round(pi, 2), round(ro, 2)],
            "mag_xyz": [round(v, 2) for v in self.mag_xyz],
            "battery_pct": self.battery_pct,
            "button_flags": self.button_flags,
        }


class PhoneSensorReplayHook:
    """Pure in-memory replay transform on the `phone_sensors` channel (Act 1).

    Records clean RAW samples in a rolling history — and optionally captures an
    action-driven bank-left clip when the user actually banks left (`record_sample_if_tagged`) —
    and when active re-delivers the recorded samples preserving original `seq`
    and `t_measured_s` so perceived(t) = raw(t - delta).
    """

    def __init__(
        self,
        record_start_s: Optional[float] = None,
        record_end_s: Optional[float] = None,
        fallback_window_s: float = 8.0,
        max_history: int = 4000,
    ) -> None:
        self.record_start_s = record_start_s
        self.record_end_s = record_end_s
        self.fallback_window_s = max(1.0, fallback_window_s)
        self._history: Deque[PhoneSensorSample] = deque(maxlen=max_history)
        self._tagged_clip: List[PhoneSensorSample] = []
        self._clip: List[PhoneSensorSample] = []
        self._clip_idx: int = 0
        self.active: bool = False
        self.delta_s: float = 0.0

    def reset(self) -> None:
        self._history.clear()
        self._tagged_clip.clear()
        self._clip.clear()
        self._clip_idx = 0
        self.active = False
        self.delta_s = 0.0

    def record_tagged_sample(self, sample: PhoneSensorSample) -> None:
        """Capture a genuine user maneuver sample (e.g. left bank) for action-driven replay."""
        if not self.active:
            self._tagged_clip.append(sample)

    @property
    def tagged_count(self) -> int:
        return len(self._tagged_clip)

    def activate(self, now_s: float) -> None:
        """Freeze the recorded clip from clean pre-attack history and start replaying."""
        if self.active:
            return
        clip: List[PhoneSensorSample] = []
        if len(self._tagged_clip) >= 10:
            clip = list(self._tagged_clip)
        if not clip and self.record_start_s is not None and self.record_end_s is not None:
            clip = [
                s for s in self._history
                if self.record_start_s <= s.t_measured_s <= self.record_end_s
            ]
        if not clip and self._history:
            cutoff = now_s - self.fallback_window_s
            clip = [s for s in self._history if cutoff <= s.t_measured_s < now_s]
        if not clip and self._history:
            clip = [self._history[0]]
        self._clip = clip
        self._clip_idx = 0
        self.active = True

    def deactivate(self) -> None:
        self.active = False
        self.delta_s = 0.0

    def transform(self, raw_sample: PhoneSensorSample, now_s: float) -> PhoneSensorSample:
        """Apply pure in-memory pass-through or replay transform."""
        if not self.active:
            self._history.append(raw_sample)
            self.delta_s = 0.0
            return raw_sample
        if not self._clip:
            self.delta_s = 0.0
            return raw_sample
        replayed = self._clip[self._clip_idx % len(self._clip)]
        self._clip_idx += 1
        self.delta_s = max(0.0, now_s - replayed.t_measured_s)
        return replayed


class PhoneSensorChannel:
    """In-memory `phone_sensors` channel tracking RAW vs. PERCEIVED and monotonicity."""

    name = CHANNEL_PHONE_SENSORS

    def __init__(self, replay_hook: Optional[PhoneSensorReplayHook] = None) -> None:
        self.replay_hook = replay_hook
        self.last_raw: Optional[PhoneSensorSample] = None
        self.last_perceived: Optional[PhoneSensorSample] = None
        self._prev_perceived_seq: int = -1
        self.last_seq_anomaly: bool = False

    def reset(self) -> None:
        if self.replay_hook is not None:
            self.replay_hook.reset()
        self.last_raw = None
        self.last_perceived = None
        self._prev_perceived_seq = -1
        self.last_seq_anomaly = False

    def push(self, raw_sample: PhoneSensorSample, now_s: float) -> Tuple[PhoneSensorSample, bool]:
        """Deliver RAW sample through optional in-memory hook; return (perceived, seq_anomaly)."""
        self.last_raw = raw_sample
        if self.replay_hook is not None:
            perceived = self.replay_hook.transform(raw_sample, now_s)
        else:
            perceived = raw_sample
        seq_anomaly = perceived.seq <= self._prev_perceived_seq
        self._prev_perceived_seq = max(self._prev_perceived_seq, perceived.seq)
        self.last_perceived = perceived
        self.last_seq_anomaly = seq_anomaly
        return perceived, seq_anomaly
