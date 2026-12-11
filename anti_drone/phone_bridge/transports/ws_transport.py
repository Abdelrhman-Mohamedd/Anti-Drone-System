"""USB WebSocket backup transport (`adb reverse tcp:8766 tcp:8766`).

Runs a loopback-only RFC 6455 WebSocket server accepting our phone app over USB
port forwarding, validating HELLO allowlist + session token, and exchanging the
exact same binary protocol frames as BLE. Pure transport — zero effect logic.
"""

from __future__ import annotations

import socket
import threading
import time
from collections import deque
from typing import Deque, Optional

from ..allowlist import DeviceAllowlist
from ..protocol import (
    ACT_NONE,
    DisplayFrame,
    HelloAckFrame,
    HelloFrame,
    ProtocolError,
    SensorFrame,
    decode_frame,
    encode_display,
    encode_hello_ack,
)
from .base import PhoneTransport, TransportStats
from .ws_rfc6455 import (
    OPCODE_BINARY,
    OPCODE_CLOSE,
    OPCODE_PING,
    OPCODE_PONG,
    encode_ws_frame,
    read_ws_frame,
    server_handshake,
)


class WebSocketPhoneTransport(PhoneTransport):
    """Plain loopback WebSocket server for USB `adb reverse` and local dev testing."""

    name = "ws"

    def __init__(
        self,
        *,
        host: str = "127.0.0.1",
        port: int = 8766,
        allowlist: Optional[DeviceAllowlist] = None,
        act_code: int = ACT_NONE,
    ) -> None:
        self.host = host
        self.port = port
        self.allowlist = allowlist or DeviceAllowlist()
        self.act_code = act_code

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._server_sock: Optional[socket.socket] = None
        self._client_sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._bound_port: int = port

        self._rx_queue: Deque[SensorFrame] = deque(maxlen=64)
        self._rx_times: Deque[float] = deque(maxlen=64)
        self._stats = TransportStats(transport_name="ws", mtu=65535)
        self._last_rx_mono: Optional[float] = None
        self._has_connected_once: bool = False

    @property
    def bound_port(self) -> int:
        return self._bound_port

    def start(self) -> None:
        self._stop_event.clear()
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(2)
        srv.settimeout(0.25)
        self._bound_port = srv.getsockname()[1]
        self._server_sock = srv
        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        with self._lock:
            if self._client_sock is not None:
                try:
                    self._client_sock.sendall(encode_ws_frame(b"", opcode=OPCODE_CLOSE))
                except OSError:
                    pass
                try:
                    self._client_sock.close()
                except OSError:
                    pass
                self._client_sock = None
            if self._server_sock is not None:
                try:
                    self._server_sock.close()
                except OSError:
                    pass
                self._server_sock = None
            self._stats.connected = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _accept_loop(self) -> None:
        while not self._stop_event.is_set():
            srv = self._server_sock
            if srv is None:
                break
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._serve_client(conn, f"{addr[0]}:{addr[1]}")

    def _serve_client(self, conn: socket.socket, peer_addr: str) -> None:
        conn.settimeout(1.0)
        try:
            server_handshake(conn)
            # First binary frame must be HELLO for allowlist & token verification
            opcode, raw = read_ws_frame(conn)
            if opcode != OPCODE_BINARY:
                return
            hello = decode_frame(raw)
            if not isinstance(hello, HelloFrame):
                return
            ok, _reason = self.allowlist.verify_hello(
                device_name=hello.device_name,
                token=hello.token,
                address=None,
                require_device_match=self.allowlist.is_configured(),
            )
            ack = HelloAckFrame(accepted=ok, reason_code=0 if ok else 1, act_code=self.act_code)
            conn.sendall(encode_ws_frame(encode_hello_ack(ack), opcode=OPCODE_BINARY))
            if not ok:
                return

            with self._lock:
                self._client_sock = conn
                if self._has_connected_once:
                    self._stats.reconnects += 1
                self._has_connected_once = True
                self._stats.connected = True
                self._stats.peer_name = hello.device_name
                self._stats.peer_address = peer_addr

            while not self._stop_event.is_set():
                try:
                    opcode, payload = read_ws_frame(conn)
                except socket.timeout:
                    continue
                if opcode == OPCODE_CLOSE:
                    break
                if opcode == OPCODE_PING:
                    conn.sendall(encode_ws_frame(payload, opcode=OPCODE_PONG))
                    continue
                if opcode != OPCODE_BINARY:
                    continue
                try:
                    frame = decode_frame(payload)
                except ProtocolError:
                    with self._lock:
                        self._stats.bad_frames += 1
                    continue
                if isinstance(frame, SensorFrame):
                    now = time.monotonic()
                    with self._lock:
                        self._rx_queue.append(frame)
                        self._rx_times.append(now)
                        self._last_rx_mono = now
                        self._stats.rx_frames += 1
        except (OSError, ConnectionError, ValueError, ProtocolError):
            pass
        finally:
            with self._lock:
                if self._client_sock is conn:
                    self._client_sock = None
                self._stats.connected = False
            try:
                conn.close()
            except OSError:
                pass

    def poll_sensor(self, sim_time_s: float) -> Optional[SensorFrame]:
        del sim_time_s
        with self._lock:
            if not self._rx_queue:
                return None
            return self._rx_queue.popleft()

    def send_display(self, frame: DisplayFrame) -> bool:
        raw = encode_display(frame)
        ws_bytes = encode_ws_frame(raw, opcode=OPCODE_BINARY)
        with self._lock:
            conn = self._client_sock
            if conn is None:
                return False
            try:
                conn.sendall(ws_bytes)
                self._stats.tx_frames += 1
                return True
            except OSError:
                self._stats.connected = False
                return False

    def stats(self) -> TransportStats:
        now = time.monotonic()
        with self._lock:
            while self._rx_times and self._rx_times[0] < now - 2.0:
                self._rx_times.popleft()
            rate = len(self._rx_times) / 2.0 if self._rx_times else 0.0
            age = (now - self._last_rx_mono) if self._last_rx_mono is not None else 0.0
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
                rx_rate_hz=rate,
                last_rx_age_s=age,
            )
