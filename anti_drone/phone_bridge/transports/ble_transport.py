"""Bluetooth LE central transport using `bleak` with strict device allowlist.

Compliance rules #1, #4, #6:
- Plain data transport ONLY (GATT SENSORS notify + DISPLAY write-without-response).
- Scans for SERVICE_UUID and connects ONLY to a device matched by DeviceAllowlist.
- Never scans-and-connects to arbitrary devices.
- Lazy-imports `bleak` so core tests, emulator, and USB-WS backup work on stdlib alone.
"""

from __future__ import annotations

import asyncio
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Callable, Deque, List, Optional

from ..allowlist import DeviceAllowlist
from ..protocol import (
    ACT_NONE,
    CHAR_DISPLAY_UUID,
    CHAR_SENSORS_UUID,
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
    encode_hello_ack,
)
from .base import PhoneTransport, TransportStats


@dataclass(frozen=True)
class DiscoveredBleDevice:
    """Minimal BLE advertisement record used by allowlist filtering."""

    address: str
    name: str
    rssi: Optional[int] = None
    service_uuids: tuple[str, ...] = ()
    handle: Any = None


def select_allowlisted_device(
    discovered: List[DiscoveredBleDevice],
    allowlist: DeviceAllowlist,
) -> Optional[DiscoveredBleDevice]:
    """Return the first discovered device advertising SERVICE_UUID and matching allowlist.

    Strictly requires SERVICE_UUID in the advertisement so random nearby devices are
    ignored even if their name were similar. MAC address is optional (Android rotates RPAs).
    """
    target_uuid = SERVICE_UUID.lower()
    for dev in discovered:
        uuids = {u.lower() for u in dev.service_uuids}
        if target_uuid not in uuids:
            continue
        if allowlist.matches_ble_device(address=dev.address, name=dev.name):
            return dev
    return None


class BlePhoneTransport(PhoneTransport):
    """BLE central transport (laptop connects to Samsung phone GATT server)."""

    name = "ble"

    def __init__(
        self,
        *,
        allowlist: DeviceAllowlist,
        act_code: int = ACT_NONE,
        scan_timeout_s: float = 5.0,
        reconnect_pause_s: float = 1.5,
        ble_backend: Optional[Any] = None,
    ) -> None:
        if not allowlist.is_configured():
            raise ValueError(
                "BLE transport requires an explicit allowlist (--allow-name, plus optional --allow-addr). "
                "Scanning and connecting to arbitrary devices is forbidden."
            )
        self.allowlist = allowlist
        self.act_code = act_code
        self.scan_timeout_s = scan_timeout_s
        self.reconnect_pause_s = reconnect_pause_s
        self._ble_backend = ble_backend

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._tx_queue: Optional[asyncio.Queue[bytes]] = None

        self._rx_queue: Deque[SensorFrame] = deque(maxlen=64)
        self._rx_times: Deque[float] = deque(maxlen=64)
        self._reassembler = FrameReassembler()
        self._chunker = FrameChunker()
        self._hello_verified: bool = False
        self._has_connected_once: bool = False
        self._last_rx_mono: Optional[float] = None
        self._stats = TransportStats(transport_name="ble", mtu=247)

    def _load_bleak(self) -> Any:
        if self._ble_backend is not None:
            return self._ble_backend
        try:
            import bleak  # type: ignore[import-not-found]
            return bleak
        except ImportError as exc:
            raise RuntimeError(
                "bleak is not installed. Install it in a virtualenv (`pip install bleak`) "
                "or run with `--transport ws` (USB adb reverse) or `--transport emulator`."
            ) from exc

    def start(self) -> None:
        self._load_bleak()
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_event_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        loop = self._loop
        if loop is not None and loop.is_running():
            loop.call_soon_threadsafe(lambda: None)
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        with self._lock:
            self._stats.connected = False

    def _run_event_loop(self) -> None:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._loop = loop
        self._tx_queue = asyncio.Queue(maxsize=32)
        try:
            loop.run_until_complete(self._ble_session_loop())
        finally:
            loop.close()
            self._loop = None

    async def _ble_session_loop(self) -> None:
        bleak = self._load_bleak()
        last_diag_msg = ""
        last_diag_mono = 0.0

        def _log_diag(msg: str) -> None:
            nonlocal last_diag_msg, last_diag_mono
            now = time.monotonic()
            if msg != last_diag_msg or (now - last_diag_mono) >= 15.0:
                print(f"[Phone BLE] {msg}", flush=True)
                last_diag_msg = msg
                last_diag_mono = now

        while not self._stop_event.is_set():
            try:
                discovered_map = await bleak.BleakScanner.discover(
                    timeout=self.scan_timeout_s,
                    return_adv=True,
                )
                candidates: List[DiscoveredBleDevice] = []
                service_hits: List[str] = []
                target_uuid = SERVICE_UUID.lower()
                for dev, adv in discovered_map.values():
                    uuids = tuple(getattr(adv, "service_uuids", ()) or ())
                    # Prefer fresh scan-response local_name over potentially cached dev.name
                    local_name = str(getattr(adv, "local_name", None) or "")
                    dev_name = str(getattr(dev, "name", None) or "")
                    best_name = local_name or dev_name
                    addr = str(getattr(dev, "address", ""))
                    candidates.append(
                        DiscoveredBleDevice(
                            address=addr,
                            name=best_name,
                            rssi=getattr(adv, "rssi", None),
                            service_uuids=uuids,
                            handle=dev,
                        )
                    )
                    if target_uuid in {u.lower() for u in uuids}:
                        service_hits.append(f"{best_name!r} ({addr})")
                chosen = select_allowlisted_device(candidates, self.allowlist)
                if chosen is None:
                    if service_hits:
                        _log_diag(
                            f"Saw AERIS phone advertising {service_hits}, but it did not match allowlist "
                            f"{sorted(self.allowlist.allowed_names)}. Pass --phone-allow-name with the exact name."
                        )
                    await asyncio.sleep(self.reconnect_pause_s)
                    continue

                _log_diag(f"Connecting to allowlisted phone {chosen.name!r} ({chosen.address})...")
                await self._connect_and_stream(bleak, chosen)
            except Exception as exc:
                _log_diag(f"Scan/connect error ({type(exc).__name__}: {exc}); retrying...")
                with self._lock:
                    self._stats.connected = False
                await asyncio.sleep(self.reconnect_pause_s)

    async def _connect_and_stream(self, bleak: Any, device: DiscoveredBleDevice) -> None:
        self._hello_verified = False
        self._reassembler = FrameReassembler()

        async with bleak.BleakClient(device.handle or device.address) as client:
            acquire_mtu = getattr(client, "_acquire_mtu", None)
            if callable(acquire_mtu):
                try:
                    await acquire_mtu()
                except Exception:
                    pass
            mtu = int(getattr(client, "mtu_size", 23) or 23)
            att_max = max(20, mtu - 3)
            with self._lock:
                if self._has_connected_once:
                    self._stats.reconnects += 1
                self._has_connected_once = True
                self._stats.connected = True
                self._stats.peer_name = device.name
                self._stats.peer_address = device.address
                self._stats.rssi_dbm = device.rssi
                self._stats.mtu = mtu

            ack_pending: asyncio.Queue[bytes] = asyncio.Queue(maxsize=4)

            def on_notify(_sender: Any, data: bytearray) -> None:
                self._handle_incoming_packet(bytes(data), device, ack_pending)

            await client.start_notify(CHAR_SENSORS_UUID, on_notify)
            try:
                while not self._stop_event.is_set() and getattr(client, "is_connected", True):
                    # Send HELLO_ACK promptly if queued
                    while not ack_pending.empty():
                        ack_bytes = ack_pending.get_nowait()
                        for part in self._chunker.chunk(ack_bytes, max_packet_bytes=att_max):
                            await client.write_gatt_char(CHAR_DISPLAY_UUID, part, response=False)
                    # Drain outbound DISPLAY frames
                    assert self._tx_queue is not None
                    try:
                        frame_bytes = await asyncio.wait_for(self._tx_queue.get(), timeout=0.05)
                    except asyncio.TimeoutError:
                        continue
                    if not self._hello_verified:
                        continue
                    for part in self._chunker.chunk(frame_bytes, max_packet_bytes=att_max):
                        await client.write_gatt_char(CHAR_DISPLAY_UUID, part, response=False)
                    with self._lock:
                        self._stats.tx_frames += 1
            finally:
                try:
                    await client.stop_notify(CHAR_SENSORS_UUID)
                except Exception:
                    pass
                with self._lock:
                    self._stats.connected = False

    def _handle_incoming_packet(
        self,
        packet: bytes,
        device: DiscoveredBleDevice,
        ack_queue: Optional[asyncio.Queue[bytes]] = None,
    ) -> None:
        try:
            assembled = self._reassembler.feed(packet)
            if assembled is None:
                return
            frame = decode_frame(assembled)
        except ProtocolError:
            with self._lock:
                self._stats.bad_frames += 1
            return

        if isinstance(frame, HelloFrame):
            ok, _reason = self.allowlist.verify_hello(
                device_name=frame.device_name or device.name,
                token=frame.token,
                address=device.address,
                require_device_match=True,
            )
            self._hello_verified = ok
            ack = encode_hello_ack(
                HelloAckFrame(accepted=ok, reason_code=0 if ok else 1, act_code=self.act_code)
            )
            if ack_queue is not None:
                try:
                    ack_queue.put_nowait(ack)
                except asyncio.QueueFull:
                    pass
            return

        if isinstance(frame, SensorFrame):
            if not self._hello_verified and self.allowlist.shared_token:
                # Reject sensor data until HELLO token has been verified
                with self._lock:
                    self._stats.bad_frames += 1
                return
            now = time.monotonic()
            with self._lock:
                self._rx_queue.append(frame)
                self._rx_times.append(now)
                self._last_rx_mono = now
                self._stats.rx_frames += 1

    def poll_sensor(self, sim_time_s: float) -> Optional[SensorFrame]:
        del sim_time_s
        with self._lock:
            if not self._rx_queue:
                return None
            return self._rx_queue.popleft()

    def send_display(self, frame: DisplayFrame) -> bool:
        loop = self._loop
        tx_q = self._tx_queue
        if loop is None or tx_q is None or not loop.is_running():
            return False
        raw = encode_display(frame)

        def _enqueue() -> None:
            if tx_q.full():
                try:
                    tx_q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                tx_q.put_nowait(raw)
            except asyncio.QueueFull:
                pass

        loop.call_soon_threadsafe(_enqueue)
        return True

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
