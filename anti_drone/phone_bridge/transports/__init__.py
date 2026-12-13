"""Plain data transports for the Phone-as-UAV bridge (BLE, USB WebSocket, Emulator).

All transports are strictly plain data pipes with allowlist verification and
protocol framing only. No simulation or cyber-effect logic belongs here.
"""

from .auto_transport import AutoPhoneTransport
from .base import PhoneTransport, TransportStats
from .ble_transport import BlePhoneTransport
from .emulator import EmulatorPhoneTransport, ScriptSegment, default_act_script
from .ws_transport import WebSocketPhoneTransport

__all__ = [
    "AutoPhoneTransport",
    "BlePhoneTransport",
    "EmulatorPhoneTransport",
    "PhoneTransport",
    "ScriptSegment",
    "TransportStats",
    "WebSocketPhoneTransport",
    "default_act_script",
]
