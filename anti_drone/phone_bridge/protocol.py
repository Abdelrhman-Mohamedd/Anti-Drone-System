"""Compact binary protocol for Phone-as-UAV BLE & USB-WebSocket transports.

Every frame uses a 7-byte header + payload + 2-byte CRC-16/CCITT-FALSE trailer:
  magic (2B: b"AE") | version (u8=1) | frame_type (u8) | flags (u8) | payload_len (u16 LE)
  ... payload ...
  crc16 (u16 LE over header + payload)

Frame sizes (single BLE MTU=247 packet without chunking):
- SENSOR_SAMPLE (phone -> laptop, ~25 Hz): 62 B payload -> 71 B total
- DISPLAY_FRAME (laptop -> phone, ~10 Hz): 92 B payload -> 101 B total
- HELLO         (phone -> laptop, connect): ~20..75 B total
- HELLO_ACK     (laptop -> phone, connect):  3 B payload -> 12 B total

If an adapter negotiates a smaller MTU (< frame size + 3), FrameChunker /
FrameReassembler transparently fragments and reassembles frames with a 4-byte
chunk envelope (0xAE, 0xCF, msg_id, (idx << 4) | total).
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple, Union

# Custom 128-bit GATT UUIDs ("AERISBLEPHON" ASCII tail)
SERVICE_UUID = "7b9a0001-4a45-5249-5342-4c4550484f4e"
CHAR_SENSORS_UUID = "7b9a0002-4a45-5249-5342-4c4550484f4e"  # Notify: phone -> laptop
CHAR_DISPLAY_UUID = "7b9a0003-4a45-5249-5342-4c4550484f4e"  # WriteNoRsp: laptop -> phone

PROTOCOL_MAGIC = b"AE"
CHUNK_MAGIC = b"\xae\xcf"
PROTOCOL_VERSION = 1

FRAME_HELLO = 0x01
FRAME_SENSOR_SAMPLE = 0x02
FRAME_DISPLAY = 0x03
FRAME_HELLO_ACK = 0x04

# SensorFrame button_flags bitmask
BTN_ARM = 0x01
BTN_DISARM = 0x02
BTN_CLIMB = 0x04
BTN_DESCEND = 0x08
BTN_RESET_ACT = 0x10

# DisplayFrame banner_flags bitmask
BANNER_ATTACK_ACTIVE = 0x01
BANNER_AUTH_ON = 0x02
BANNER_HIJACKED = 0x04
BANNER_REJECTED = 0x08
BANNER_SAFETY_BREACH = 0x10
BANNER_ARMED = 0x20

# Act codes
ACT_NONE = 0
ACT_REPLAY = 1
ACT_UNAUTH_OFF = 2
ACT_UNAUTH_ON = 3

# Link state codes
LINK_DISCONNECTED = 0
LINK_CONNECTED = 1
LINK_STALE = 2

# Defense state codes
DEF_IDLE = 0
DEF_THREAT_ID = 1
DEF_AUTHORIZED = 2
DEF_ACTIVE = 3
DEF_CONFIRMED = 4
DEF_ABORTED = 5
DEF_FINISHED = 6

# Outcome codes
OUTCOME_IN_PROGRESS = 0
OUTCOME_COMPLETED = 1
OUTCOME_INTERRUPTED = 2
OUTCOME_DIVERTED = 3
OUTCOME_DELAYED = 4

# Safety verdict codes
SAFETY_SAFE = 0
SAFETY_BREACH = 1

# Instruction code table (kept compact on the wire; full text rendered on phone & viewer)
INSTR_CONNECT_AND_ARM = 0
INSTR_FLY_TO_FACILITY = 1
INSTR_BANK_LEFT_RECORD = 2
INSTR_LEVEL_AND_APPROACH = 3
INSTR_THREAT_DETECTED = 4
INSTR_REPLAY_HOLD_FORWARD = 5
INSTR_UNAUTH_OVERRIDDEN = 6
INSTR_UNAUTH_REJECTED_CONTINUE = 7
INSTR_EFFECT_CONFIRMED = 8
INSTR_OUTCOME_PREVENTED_SAFE = 9
INSTR_OUTCOME_COMPLETED_SAFE = 10
INSTR_OUTCOME_SAFETY_BREACH = 11
INSTR_STREAM_FAILSAFE = 12

INSTRUCTION_TEXT: Dict[int, str] = {
    INSTR_CONNECT_AND_ARM: "Hold phone comfortably and press ARM to calibrate neutral pose.",
    INSTR_FLY_TO_FACILITY: "Tilt FORWARD gently to fly toward the facility (follow arrow).",
    INSTR_BANK_LEFT_RECORD: "Bank LEFT for ~8 s then level (recording window for replay).",
    INSTR_LEVEL_AND_APPROACH: "Level out and keep flying toward the facility.",
    INSTR_THREAT_DETECTED: "THREAT_ID raised by site defense — continue approach.",
    INSTR_REPLAY_HOLD_FORWARD: "Now tilt FORWARD and hold: watch RAW and PERCEIVED disagree.",
    INSTR_UNAUTH_OVERRIDDEN: "Forged setpoint ACCEPTED (auth=OFF): your controls are overridden.",
    INSTR_UNAUTH_REJECTED_CONTINUE: "Forged command REJECTED (auth=ON): keep flying to target.",
    INSTR_EFFECT_CONFIRMED: "Defense EFFECT CONFIRMED — observe UAV response & safety state.",
    INSTR_OUTCOME_PREVENTED_SAFE: "OUTCOME: Mission prevented [SIMULATED] — Safety verdict: SAFE.",
    INSTR_OUTCOME_COMPLETED_SAFE: "OUTCOME: Mission completed [SIMULATED] — Safety verdict: SAFE.",
    INSTR_OUTCOME_SAFETY_BREACH: "OUTCOME: Physical safety boundary breached [SIMULATED].",
    INSTR_STREAM_FAILSAFE: "Phone stream stale — virtual UAV entered onboard failsafe.",
}

_HEADER_STRUCT = struct.Struct("<2sBBBH")  # 7 bytes
_CRC_STRUCT = struct.Struct("<H")  # 2 bytes
_SENSOR_STRUCT = struct.Struct("<II3f3f4f3fBB")  # 62 bytes
_DISPLAY_STRUCT = struct.Struct("<II3f3f3f3f2f3fff8B")  # 92 bytes
_HELLO_ACK_STRUCT = struct.Struct("<3B")  # 3 bytes

MAX_STRING_BYTES = 48
MAX_FRAME_BYTES = 512


class ProtocolError(ValueError):
    """Raised when a received binary frame is malformed, truncated, or fails CRC/validation."""


def crc16_ccitt(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _check_finite(values: Tuple[float, ...], field_name: str) -> None:
    for v in values:
        if not math.isfinite(v):
            raise ProtocolError(f"Non-finite float in {field_name}")


@dataclass(frozen=True)
class HelloFrame:
    device_name: str
    token: str
    flags: int = 0


@dataclass(frozen=True)
class HelloAckFrame:
    accepted: bool
    reason_code: int = 0
    act_code: int = ACT_NONE
    flags: int = 0


@dataclass(frozen=True)
class SensorFrame:
    seq: int
    t_ms: int
    accel_xyz: Tuple[float, float, float]
    gyro_xyz: Tuple[float, float, float]
    quat_wxyz: Tuple[float, float, float, float]
    mag_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    battery_pct: int = 100
    button_flags: int = 0
    flags: int = 0


@dataclass(frozen=True)
class DisplayFrame:
    seq: int
    sim_t_ms: int
    perceived_accel_xyz: Tuple[float, float, float]
    perceived_gyro_xyz: Tuple[float, float, float]
    perceived_euler_deg: Tuple[float, float, float]  # (azimuth, pitch, roll)
    perceived_cmd_vel_xyz: Tuple[float, float, float]  # accepted velocity setpoint (m/s)
    perceived_cmd_tilt_pr_deg: Tuple[float, float]  # equivalent (pitch_deg, roll_deg)
    sim_gnss_lat_lon_alt: Tuple[float, float, float]  # [SIMULATED] (lat, lon, alt_m)
    arrow_bearing_deg: float  # relative bearing to goal minus phone heading
    delta_s: float  # live replay lag delta in seconds (0.0 when not replaying)
    link_state: int = LINK_CONNECTED
    defense_state: int = DEF_IDLE
    act_code: int = ACT_NONE
    banner_flags: int = 0
    instruction_code: int = INSTR_CONNECT_AND_ARM
    outcome_code: int = OUTCOME_IN_PROGRESS
    safety_code: int = SAFETY_SAFE
    reserved: int = 0
    flags: int = 0


AnyFrame = Union[HelloFrame, HelloAckFrame, SensorFrame, DisplayFrame]


def _wrap_frame(frame_type: int, payload: bytes, flags: int = 0) -> bytes:
    header = _HEADER_STRUCT.pack(PROTOCOL_MAGIC, PROTOCOL_VERSION, frame_type, flags & 0xFF, len(payload))
    body = header + payload
    return body + _CRC_STRUCT.pack(crc16_ccitt(body))


def encode_hello(frame: HelloFrame) -> bytes:
    name_b = frame.device_name.encode("utf-8")
    tok_b = frame.token.encode("utf-8")
    if len(name_b) > MAX_STRING_BYTES or len(tok_b) > MAX_STRING_BYTES:
        raise ProtocolError("HELLO device_name or token exceeds maximum length")
    payload = bytes([len(name_b)]) + name_b + bytes([len(tok_b)]) + tok_b
    return _wrap_frame(FRAME_HELLO, payload, frame.flags)


def encode_hello_ack(frame: HelloAckFrame) -> bytes:
    payload = _HELLO_ACK_STRUCT.pack(
        1 if frame.accepted else 0,
        frame.reason_code & 0xFF,
        frame.act_code & 0xFF,
    )
    return _wrap_frame(FRAME_HELLO_ACK, payload, frame.flags)


def encode_sensor(frame: SensorFrame) -> bytes:
    if frame.seq < 0 or frame.seq > 0xFFFFFFFF:
        raise ProtocolError("SensorFrame seq out of uint32 range")
    if frame.t_ms < 0 or frame.t_ms > 0xFFFFFFFF:
        raise ProtocolError("SensorFrame t_ms out of uint32 range")
    _check_finite(frame.accel_xyz, "accel_xyz")
    _check_finite(frame.gyro_xyz, "gyro_xyz")
    _check_finite(frame.quat_wxyz, "quat_wxyz")
    _check_finite(frame.mag_xyz, "mag_xyz")
    q_norm = math.sqrt(sum(c * c for c in frame.quat_wxyz))
    if q_norm < 1e-4:
        raise ProtocolError("SensorFrame quaternion cannot be near-zero")
    payload = _SENSOR_STRUCT.pack(
        frame.seq,
        frame.t_ms,
        *frame.accel_xyz,
        *frame.gyro_xyz,
        *frame.quat_wxyz,
        *frame.mag_xyz,
        max(0, min(255, int(frame.battery_pct))),
        frame.button_flags & 0xFF,
    )
    return _wrap_frame(FRAME_SENSOR_SAMPLE, payload, frame.flags)


def encode_display(frame: DisplayFrame) -> bytes:
    if frame.seq < 0 or frame.seq > 0xFFFFFFFF:
        raise ProtocolError("DisplayFrame seq out of uint32 range")
    if frame.sim_t_ms < 0 or frame.sim_t_ms > 0xFFFFFFFF:
        raise ProtocolError("DisplayFrame sim_t_ms out of uint32 range")
    _check_finite(frame.perceived_accel_xyz, "perceived_accel_xyz")
    _check_finite(frame.perceived_gyro_xyz, "perceived_gyro_xyz")
    _check_finite(frame.perceived_euler_deg, "perceived_euler_deg")
    _check_finite(frame.perceived_cmd_vel_xyz, "perceived_cmd_vel_xyz")
    _check_finite(frame.perceived_cmd_tilt_pr_deg, "perceived_cmd_tilt_pr_deg")
    _check_finite(frame.sim_gnss_lat_lon_alt, "sim_gnss_lat_lon_alt")
    _check_finite((frame.arrow_bearing_deg, frame.delta_s), "arrow_bearing_deg/delta_s")
    payload = _DISPLAY_STRUCT.pack(
        frame.seq,
        frame.sim_t_ms,
        *frame.perceived_accel_xyz,
        *frame.perceived_gyro_xyz,
        *frame.perceived_euler_deg,
        *frame.perceived_cmd_vel_xyz,
        *frame.perceived_cmd_tilt_pr_deg,
        *frame.sim_gnss_lat_lon_alt,
        frame.arrow_bearing_deg,
        frame.delta_s,
        frame.link_state & 0xFF,
        frame.defense_state & 0xFF,
        frame.act_code & 0xFF,
        frame.banner_flags & 0xFF,
        frame.instruction_code & 0xFF,
        frame.outcome_code & 0xFF,
        frame.safety_code & 0xFF,
        frame.reserved & 0xFF,
    )
    return _wrap_frame(FRAME_DISPLAY, payload, frame.flags)


def decode_frame(raw: bytes) -> AnyFrame:
    """Decode and validate a binary protocol frame; raises ProtocolError on any defect."""
    if not isinstance(raw, (bytes, bytearray, memoryview)):
        raise ProtocolError("Frame must be bytes-like")
    data = bytes(raw)
    min_len = _HEADER_STRUCT.size + _CRC_STRUCT.size
    if len(data) < min_len or len(data) > MAX_FRAME_BYTES:
        raise ProtocolError(f"Invalid frame length: {len(data)}")
    magic, version, frame_type, flags, payload_len = _HEADER_STRUCT.unpack_from(data, 0)
    if magic != PROTOCOL_MAGIC:
        raise ProtocolError(f"Bad frame magic: {magic!r}")
    if version != PROTOCOL_VERSION:
        raise ProtocolError(f"Unsupported protocol version: {version}")
    expected_len = _HEADER_STRUCT.size + payload_len + _CRC_STRUCT.size
    if len(data) != expected_len:
        raise ProtocolError(f"Length mismatch: expected {expected_len}, got {len(data)}")
    expected_crc = _CRC_STRUCT.unpack_from(data, len(data) - 2)[0]
    actual_crc = crc16_ccitt(data[:-2])
    if expected_crc != actual_crc:
        raise ProtocolError(f"CRC mismatch: expected 0x{expected_crc:04x}, got 0x{actual_crc:04x}")
    payload = data[_HEADER_STRUCT.size:-2]

    if frame_type == FRAME_HELLO:
        if len(payload) < 2:
            raise ProtocolError("Truncated HELLO payload")
        n_len = payload[0]
        if n_len > MAX_STRING_BYTES or 1 + n_len + 1 > len(payload):
            raise ProtocolError("Invalid HELLO device_name length")
        name_b = payload[1:1 + n_len]
        t_len = payload[1 + n_len]
        if t_len > MAX_STRING_BYTES or 1 + n_len + 1 + t_len != len(payload):
            raise ProtocolError("Invalid HELLO token length")
        tok_b = payload[2 + n_len:]
        try:
            return HelloFrame(
                device_name=name_b.decode("utf-8"),
                token=tok_b.decode("utf-8"),
                flags=flags,
            )
        except UnicodeDecodeError as exc:
            raise ProtocolError(f"Invalid UTF-8 in HELLO: {exc}") from exc

    if frame_type == FRAME_HELLO_ACK:
        if len(payload) != _HELLO_ACK_STRUCT.size:
            raise ProtocolError(f"Invalid HELLO_ACK payload length: {len(payload)}")
        accepted, reason_code, act_code = _HELLO_ACK_STRUCT.unpack(payload)
        return HelloAckFrame(
            accepted=bool(accepted),
            reason_code=reason_code,
            act_code=act_code,
            flags=flags,
        )

    if frame_type == FRAME_SENSOR_SAMPLE:
        if len(payload) != _SENSOR_STRUCT.size:
            raise ProtocolError(f"Invalid SENSOR_SAMPLE payload length: {len(payload)}")
        vals = _SENSOR_STRUCT.unpack(payload)
        accel = (vals[2], vals[3], vals[4])
        gyro = (vals[5], vals[6], vals[7])
        quat = (vals[8], vals[9], vals[10], vals[11])
        mag = (vals[12], vals[13], vals[14])
        _check_finite(accel, "accel_xyz")
        _check_finite(gyro, "gyro_xyz")
        _check_finite(quat, "quat_wxyz")
        _check_finite(mag, "mag_xyz")
        if math.sqrt(sum(c * c for c in quat)) < 1e-4:
            raise ProtocolError("Zero quaternion in SENSOR_SAMPLE")
        return SensorFrame(
            seq=vals[0],
            t_ms=vals[1],
            accel_xyz=accel,
            gyro_xyz=gyro,
            quat_wxyz=quat,
            mag_xyz=mag,
            battery_pct=vals[15],
            button_flags=vals[16],
            flags=flags,
        )

    if frame_type == FRAME_DISPLAY:
        if len(payload) != _DISPLAY_STRUCT.size:
            raise ProtocolError(f"Invalid DISPLAY payload length: {len(payload)}")
        vals = _DISPLAY_STRUCT.unpack(payload)
        p_accel = (vals[2], vals[3], vals[4])
        p_gyro = (vals[5], vals[6], vals[7])
        p_euler = (vals[8], vals[9], vals[10])
        p_cmd_vel = (vals[11], vals[12], vals[13])
        p_cmd_tilt = (vals[14], vals[15])
        sim_gnss = (vals[16], vals[17], vals[18])
        arrow_deg = vals[19]
        delta_s = vals[20]
        _check_finite(p_accel + p_gyro + p_euler + p_cmd_vel + p_cmd_tilt + sim_gnss + (arrow_deg, delta_s), "DISPLAY")
        return DisplayFrame(
            seq=vals[0],
            sim_t_ms=vals[1],
            perceived_accel_xyz=p_accel,
            perceived_gyro_xyz=p_gyro,
            perceived_euler_deg=p_euler,
            perceived_cmd_vel_xyz=p_cmd_vel,
            perceived_cmd_tilt_pr_deg=p_cmd_tilt,
            sim_gnss_lat_lon_alt=sim_gnss,
            arrow_bearing_deg=arrow_deg,
            delta_s=delta_s,
            link_state=vals[21],
            defense_state=vals[22],
            act_code=vals[23],
            banner_flags=vals[24],
            instruction_code=vals[25],
            outcome_code=vals[26],
            safety_code=vals[27],
            reserved=vals[28],
            flags=flags,
        )

    raise ProtocolError(f"Unknown frame_type: 0x{frame_type:02x}")


class FrameChunker:
    """Fragments frames only when larger than (mtu - 3) ATT payload."""

    def __init__(self) -> None:
        self._msg_id = 0

    def chunk(self, frame_bytes: bytes, max_packet_bytes: int = 244) -> List[bytes]:
        if max_packet_bytes < 16:
            raise ProtocolError("max_packet_bytes must be >= 16")
        if len(frame_bytes) <= max_packet_bytes:
            return [frame_bytes]
        chunk_data_max = max_packet_bytes - 4
        parts = [
            frame_bytes[i:i + chunk_data_max]
            for i in range(0, len(frame_bytes), chunk_data_max)
        ]
        if len(parts) > 15:
            raise ProtocolError(f"Frame requires {len(parts)} chunks (max 15)")
        msg_id = self._msg_id & 0xFF
        self._msg_id = (self._msg_id + 1) & 0xFF
        total = len(parts)
        return [
            CHUNK_MAGIC + bytes([msg_id, ((idx & 0x0F) << 4) | (total & 0x0F)]) + part
            for idx, part in enumerate(parts)
        ]


class FrameReassembler:
    """Reassembles single-packet or chunked binary frames cleanly."""

    def __init__(self) -> None:
        self._active_msg_id: Optional[int] = None
        self._expected_total: int = 0
        self._parts: Dict[int, bytes] = {}

    def feed(self, packet: bytes) -> Optional[bytes]:
        if len(packet) >= 2 and packet[:2] == PROTOCOL_MAGIC:
            return packet
        if len(packet) < 5 or packet[:2] != CHUNK_MAGIC:
            raise ProtocolError("Invalid packet/chunk magic")
        msg_id = packet[2]
        idx_total = packet[3]
        idx = (idx_total >> 4) & 0x0F
        total = idx_total & 0x0F
        if total < 2 or idx >= total:
            raise ProtocolError(f"Malformed chunk header: idx={idx}, total={total}")
        if self._active_msg_id != msg_id or self._expected_total != total:
            self._active_msg_id = msg_id
            self._expected_total = total
            self._parts = {}
        self._parts[idx] = packet[4:]
        if len(self._parts) == total:
            assembled = b"".join(self._parts[i] for i in range(total))
            self._active_msg_id = None
            self._expected_total = 0
            self._parts = {}
            return assembled
        return None
