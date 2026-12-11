"""Hardware-in-the-loop Phone-as-UAV bridge for AERIS (CCY4301 bonus).

Compliance boundary:
- Transports (BLE / USB WebSocket / Emulator) are strictly plain data pipes.
- All cyberattack transforms occur exclusively in memory inside the laptop process.
- All simulator GNSS and attack banners are labeled [SIMULATED].
"""

from .allowlist import DeviceAllowlist
from .channel import PhoneSensorChannel, PhoneSensorReplayHook, PhoneSensorSample
from .pilot import PhoneControlOutput, PhonePilot
from .protocol import (
    BTN_ARM,
    BTN_CLIMB,
    BTN_DESCEND,
    BTN_DISARM,
    BTN_RESET_ACT,
    CHAR_DISPLAY_UUID,
    CHAR_SENSORS_UUID,
    FRAME_DISPLAY,
    FRAME_HELLO,
    FRAME_HELLO_ACK,
    FRAME_SENSOR_SAMPLE,
    INSTRUCTION_TEXT,
    SERVICE_UUID,
    DisplayFrame,
    FrameChunker,
    FrameReassembler,
    HelloAckFrame,
    HelloFrame,
    ProtocolError,
    SensorFrame,
    decode_frame,
    encode_display,
    encode_hello,
    encode_hello_ack,
    encode_sensor,
)

__all__ = [
    "BTN_ARM",
    "BTN_CLIMB",
    "BTN_DESCEND",
    "BTN_DISARM",
    "BTN_RESET_ACT",
    "CHAR_DISPLAY_UUID",
    "CHAR_SENSORS_UUID",
    "DeviceAllowlist",
    "DisplayFrame",
    "FRAME_DISPLAY",
    "FRAME_HELLO",
    "FRAME_HELLO_ACK",
    "FRAME_SENSOR_SAMPLE",
    "FrameChunker",
    "FrameReassembler",
    "HelloAckFrame",
    "HelloFrame",
    "INSTRUCTION_TEXT",
    "PhoneControlOutput",
    "PhonePilot",
    "PhoneSensorChannel",
    "PhoneSensorReplayHook",
    "PhoneSensorSample",
    "ProtocolError",
    "SERVICE_UUID",
    "SensorFrame",
    "decode_frame",
    "encode_display",
    "encode_hello",
    "encode_hello_ack",
    "encode_sensor",
]
