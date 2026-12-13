"""Automatic dual-link plain transport (USB WebSocket + BLE GATT in parallel).

Starts both the loopback USB WebSocket server (running `adb reverse` automatically
when an authorized Android device is attached) and the allowlisted BLE central
scanner (when `bleak` is installed and an allowlist is configured). Whichever
link connects first carries frames; switching between wired USB and wireless BLE
happens automatically without restarting the simulator.

Strictly a plain data pipe — zero simulation or cyber-effect logic.
"""

from __future__ import annotations

import shutil
import subprocess
import threading
import time
from typing import Optional

from ..allowlist import DeviceAllowlist
from ..protocol import ACT_NONE, DisplayFrame, SensorFrame
from .base import PhoneTransport, TransportStats
from .ble_transport import BlePhoneTransport
from .ws_transport import WebSocketPhoneTransport


def _try_adb_reverse(port: int) -> bool:
    """Best-effort `adb reverse tcp:<port> tcp:<port>` if an Android device is plugged in."""
    if shutil.which("adb") is None:
        return False
    try:
        res = subprocess.run(
            ["adb", "reverse", f"tcp:{port}", f"tcp:{port}"],
            capture_output=True,
            text=True,
            timeout=3.0,
            check=False,
        )
        return res.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


class AutoPhoneTransport(PhoneTransport):
    """Plain data transport that accepts either USB WebSocket or BLE automatically."""

    name = "auto"

    def __init__(
        self,
        *,
        allowlist: DeviceAllowlist,
        act_code: int = ACT_NONE,
        ws_host: str = "127.0.0.1",
        ws_port: int = 8766,
        enable_ble: bool = True,
        enable_adb_reverse: bool = True,
    ) -> None:
        self.allowlist = allowlist
        self.act_code = act_code
        self.ws_host = ws_host
        self.ws_port = int(ws_port)
        self._enable_adb_reverse = bool(enable_adb_reverse)

        self._ws = WebSocketPhoneTransport(
            host=ws_host,
            port=self.ws_port,
            allowlist=allowlist,
            act_code=act_code,
        )
        self._ble: Optional[BlePhoneTransport] = None
        if enable_ble and allowlist.is_configured():
            try:
                import bleak  # type: ignore[import-not-found]  # noqa: F401
                self._ble = BlePhoneTransport(allowlist=allowlist, act_code=act_code)
            except ImportError:
                self._ble = None

        self._active: Optional[PhoneTransport] = None
        self._stop_event = threading.Event()
        self._adb_thread: Optional[threading.Thread] = None
        self._adb_ready = False

    def start(self) -> None:
        self._stop_event.clear()
        self._ws.start()
        if self._ble is not None:
            try:
                self._ble.start()
            except RuntimeError:
                self._ble = None
        if self._enable_adb_reverse:
            self._adb_ready = _try_adb_reverse(self.ws_port)
            self._adb_thread = threading.Thread(target=self._adb_watch_loop, daemon=True)
            self._adb_thread.start()

    def _adb_watch_loop(self) -> None:
        """Periodically refresh `adb reverse` when USB is not yet connected."""
        while not self._stop_event.is_set():
            if not self._ws.stats().connected:
                self._adb_ready = _try_adb_reverse(self.ws_port)
            self._stop_event.wait(4.0)

    def stop(self) -> None:
        self._stop_event.set()
        if self._adb_thread is not None:
            self._adb_thread.join(timeout=1.0)
            self._adb_thread = None
        self._ws.stop()
        if self._ble is not None:
            self._ble.stop()
        self._active = None

    def _pick_active(self) -> Optional[PhoneTransport]:
        ws_up = self._ws.stats().connected
        ble_up = self._ble is not None and self._ble.stats().connected
        if ws_up:
            self._active = self._ws
        elif ble_up:
            self._active = self._ble
        elif self._active is not None and not self._active.stats().connected:
            self._active = None
        return self._active

    def poll_sensor(self, sim_time_s: float) -> Optional[SensorFrame]:
        ws_frame = self._ws.poll_sensor(sim_time_s)
        ble_frame = self._ble.poll_sensor(sim_time_s) if self._ble is not None else None
        if ws_frame is not None:
            self._active = self._ws
            return ws_frame
        if ble_frame is not None:
            self._active = self._ble
            return ble_frame
        self._pick_active()
        return None

    def send_display(self, frame: DisplayFrame) -> bool:
        active = self._pick_active()
        if active is not None:
            return active.send_display(frame)
        return False

    def stats(self) -> TransportStats:
        active = self._pick_active()
        if active is not None:
            return active.stats()
        mode_hint = "auto(usb+ble)" if self._ble is not None else "auto(usb)"
        return TransportStats(
            transport_name=mode_hint,
            connected=False,
            peer_name="adb-ready" if self._adb_ready else "",
            mtu=247,
        )
