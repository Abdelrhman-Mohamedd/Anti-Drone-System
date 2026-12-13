"""Comprehensive unit, compliance/AST separation, determinism, and E2E tests for Phone-as-UAV bridge."""

from __future__ import annotations

import ast
import json
import math
import socket
import struct
import tempfile
import threading
import time
import unittest
from pathlib import Path

from anti_drone.models import Vec3
from anti_drone.phone_bridge.allowlist import DeviceAllowlist
from anti_drone.phone_bridge.channel import (
    PhoneSensorChannel,
    PhoneSensorReplayHook,
    PhoneSensorSample,
    quat_from_euler_deg,
)
from anti_drone.phone_bridge.pilot import PhonePilot
from anti_drone.phone_bridge.protocol import (
    ACT_REPLAY,
    BTN_ARM,
    BTN_CLIMB,
    BTN_DESCEND,
    BTN_DISARM,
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
    encode_hello,
    encode_hello_ack,
    encode_sensor,
)
from anti_drone.phone_bridge.runner import PhoneLiveRunner, ViewerLivePublisher
from anti_drone.phone_bridge.showcase import ShowcaseController
from anti_drone.phone_bridge.transports.ble_transport import (
    BlePhoneTransport,
    DiscoveredBleDevice,
    select_allowlisted_device,
)
from anti_drone.phone_bridge.transports.emulator import EmulatorPhoneTransport, ScriptSegment
from anti_drone.phone_bridge.transports.ws_rfc6455 import (
    OPCODE_BINARY,
    OPCODE_TEXT,
    client_handshake,
    encode_ws_frame,
    read_ws_frame,
)
from anti_drone.phone_bridge.transports.ws_transport import WebSocketPhoneTransport


REPO_ROOT = Path(__file__).resolve().parent.parent


class TestPhoneProtocolAndAllowlist(unittest.TestCase):
    def test_frame_round_trip_and_compact_sizes(self) -> None:
        hello = HelloFrame(device_name="Galaxy-S23", token="tok42")
        self.assertEqual(decode_frame(encode_hello(hello)), hello)

        ack = HelloAckFrame(accepted=True, reason_code=0, act_code=ACT_REPLAY)
        ack_bytes = encode_hello_ack(ack)
        self.assertEqual(len(ack_bytes), 12)
        self.assertEqual(decode_frame(ack_bytes), ack)

        s_frame = SensorFrame(
            seq=123,
            t_ms=4567,
            accel_xyz=(0.25, -0.5, 9.75),
            gyro_xyz=(0.01, -0.02, 0.03),
            quat_wxyz=quat_from_euler_deg(45.0, 12.0, -8.0),
            mag_xyz=(20.0, -15.0, -40.0),
            battery_pct=88,
            button_flags=BTN_ARM,
        )
        s_bytes = encode_sensor(s_frame)
        self.assertEqual(len(s_bytes), 71)  # Fits cleanly in single BLE MTU 247 packet
        s_dec = decode_frame(s_bytes)
        self.assertIsInstance(s_dec, SensorFrame)
        assert isinstance(s_dec, SensorFrame)
        self.assertEqual(s_dec.seq, s_frame.seq)
        self.assertEqual(s_dec.t_ms, s_frame.t_ms)
        self.assertEqual(s_dec.battery_pct, 88)
        self.assertEqual(s_dec.button_flags, BTN_ARM)
        for a, b in zip(s_dec.quat_wxyz, s_frame.quat_wxyz):
            self.assertAlmostEqual(a, b, places=5)

        d_frame = DisplayFrame(
            seq=99,
            sim_t_ms=12340,
            perceived_accel_xyz=(0.1, -0.2, 9.8),
            perceived_gyro_xyz=(0.0, 0.05, -0.02),
            perceived_euler_deg=(36.0, 15.0, -10.0),
            perceived_cmd_vel_xyz=(4.5, 3.2, 0.0),
            perceived_cmd_tilt_pr_deg=(18.5, -12.0),
            sim_gnss_lat_lon_alt=(40.8415, -73.9412, 92.5),
            arrow_bearing_deg=-14.5,
            delta_s=8.25,
            act_code=ACT_REPLAY,
        )
        d_bytes = encode_display(d_frame)
        self.assertEqual(len(d_bytes), 101)  # Fits cleanly in single BLE MTU 247 packet
        d_dec = decode_frame(d_bytes)
        self.assertIsInstance(d_dec, DisplayFrame)
        assert isinstance(d_dec, DisplayFrame)
        self.assertEqual(d_dec.seq, 99)
        self.assertAlmostEqual(d_dec.delta_s, 8.25, places=4)
        self.assertAlmostEqual(d_dec.arrow_bearing_deg, -14.5, places=4)

    def test_chunking_and_reassembly_on_small_mtu(self) -> None:
        d_frame = DisplayFrame(
            seq=7,
            sim_t_ms=500,
            perceived_accel_xyz=(0.0, 0.0, 9.81),
            perceived_gyro_xyz=(0.0, 0.0, 0.0),
            perceived_euler_deg=(0.0, 0.0, 0.0),
            perceived_cmd_vel_xyz=(1.0, 2.0, 0.0),
            perceived_cmd_tilt_pr_deg=(5.0, 6.0),
            sim_gnss_lat_lon_alt=(40.84, -73.94, 92.0),
            arrow_bearing_deg=12.0,
            delta_s=3.5,
        )
        wire = encode_display(d_frame)
        chunker = FrameChunker()
        reassembler = FrameReassembler()
        parts = chunker.chunk(wire, max_packet_bytes=20)
        self.assertGreater(len(parts), 5)
        assembled = None
        for p in parts:
            self.assertLessEqual(len(p), 20)
            assembled = reassembler.feed(p)
        self.assertEqual(assembled, wire)
        assert assembled is not None
        self.assertEqual(decode_frame(assembled).seq, 7)

    def test_malformed_frames_rejected(self) -> None:
        good = encode_hello_ack(HelloAckFrame(accepted=True))
        # Corrupted CRC
        bad_crc = good[:-1] + bytes([good[-1] ^ 0xFF])
        with self.assertRaises(ProtocolError):
            decode_frame(bad_crc)
        # Bad magic
        with self.assertRaises(ProtocolError):
            decode_frame(b"XX" + good[2:])
        # Truncated
        with self.assertRaises(ProtocolError):
            decode_frame(good[:-3])
        # Unknown version
        with self.assertRaises(ProtocolError):
            decode_frame(b"AE\x99" + good[3:])
        # NaN float rejected on encode
        with self.assertRaises(ProtocolError):
            encode_sensor(
                SensorFrame(
                    seq=1,
                    t_ms=10,
                    accel_xyz=(float("nan"), 0.0, 9.8),
                    gyro_xyz=(0.0, 0.0, 0.0),
                    quat_wxyz=(1.0, 0.0, 0.0, 0.0),
                )
            )
        # Zero quaternion rejected
        with self.assertRaises(ProtocolError):
            encode_sensor(
                SensorFrame(
                    seq=1,
                    t_ms=10,
                    accel_xyz=(0.0, 0.0, 9.8),
                    gyro_xyz=(0.0, 0.0, 0.0),
                    quat_wxyz=(0.0, 0.0, 0.0, 0.0),
                )
            )

    def test_allowlist_fail_closed_and_ble_filtering(self) -> None:
        empty = DeviceAllowlist()
        self.assertFalse(empty.matches_ble_device(address="AA:BB:CC:DD:EE:FF", name="Galaxy-S23"))
        with self.assertRaises(ValueError):
            BlePhoneTransport(allowlist=empty)

        al = DeviceAllowlist.from_config(
            addresses=["aa-bb-cc-dd-ee-ff"],
            names=["AERIS-Samsung"],
            shared_token="secret99",
        )
        self.assertTrue(al.matches_ble_device(address="AA:BB:CC:DD:EE:FF", name="AERIS-Samsung"))
        self.assertFalse(al.matches_ble_device(address="AA:BB:CC:DD:EE:00", name="AERIS-Samsung"))
        self.assertFalse(al.matches_ble_device(address="AA:BB:CC:DD:EE:FF", name="Other-Phone"))

        ok, _ = al.verify_hello(device_name="AERIS-Samsung", token="secret99", address="AA:BB:CC:DD:EE:FF")
        self.assertTrue(ok)
        ok_bad_tok, _ = al.verify_hello(device_name="AERIS-Samsung", token="wrong", address="AA:BB:CC:DD:EE:FF")
        self.assertFalse(ok_bad_tok)

        devices = [
            DiscoveredBleDevice(address="11:22:33:44:55:66", name="Stranger", service_uuids=(SERVICE_UUID,)),
            DiscoveredBleDevice(address="AA:BB:CC:DD:EE:FF", name="AERIS-Samsung", service_uuids=("00001800-0000-1000-8000-00805f9b34fb",)),
            DiscoveredBleDevice(address="AA:BB:CC:DD:EE:FF", name="AERIS-Samsung", rssi=-52, service_uuids=(SERVICE_UUID,)),
        ]
        chosen = select_allowlisted_device(devices, al)
        self.assertIsNotNone(chosen)
        assert chosen is not None
        self.assertEqual(chosen.address, "AA:BB:CC:DD:EE:FF")
        self.assertEqual(chosen.rssi, -52)

        # Android RPA MAC rotation: name + SERVICE_UUID + HELLO token works across arbitrary MACs
        name_only_al = DeviceAllowlist.from_config(names=["Galaxy S21"], shared_token="stage42")
        rpa1 = DiscoveredBleDevice(address="4E:12:9A:00:11:22", name="galaxy s21", service_uuids=(SERVICE_UUID,))
        rpa2 = DiscoveredBleDevice(address="7A:88:CC:33:44:55", name="Galaxy S21", service_uuids=(SERVICE_UUID,))
        no_svc = DiscoveredBleDevice(address="7A:88:CC:33:44:55", name="Galaxy S21", service_uuids=())
        self.assertIsNone(select_allowlisted_device([no_svc], name_only_al))
        self.assertEqual(select_allowlisted_device([rpa1], name_only_al), rpa1)
        self.assertEqual(select_allowlisted_device([rpa2], name_only_al), rpa2)
        ok_rot, _ = name_only_al.verify_hello(device_name="Galaxy S21", token="stage42", address=rpa2.address)
        self.assertTrue(ok_rot)

    def test_ble_transport_mock_session_and_arrow_bearing(self) -> None:
        # Verify ShowcaseController rotating arrow math
        # Facing East (0 deg): goal directly North (90 deg ENU) is 90 deg to the LEFT (-90 deg screen clockwise)
        self.assertAlmostEqual(
            ShowcaseController.goal_arrow_bearing_deg(Vec3(0, 0, 90), Vec3(0, 100, 90), 0.0),
            -90.0,
            places=2,
        )
        # Facing East (0 deg): goal directly South (-90 deg ENU) is 90 deg to the RIGHT (+90 deg screen clockwise)
        self.assertAlmostEqual(
            ShowcaseController.goal_arrow_bearing_deg(Vec3(0, 0, 90), Vec3(0, -100, 90), 0.0),
            90.0,
            places=2,
        )

        # Verify BlePhoneTransport with an in-memory mock bleak backend (strictly allowlisted + chunked MTU)
        written_packets: list[bytes] = []
        notify_cb_holder: dict = {}

        class _FakeDev:
            def __init__(self, address: str, name: str) -> None:
                self.address = address
                self.name = name

        class _FakeAdv:
            def __init__(self, local_name: str, rssi: int, service_uuids: list[str]) -> None:
                self.local_name = local_name
                self.rssi = rssi
                self.service_uuids = service_uuids

        class _FakeScanner:
            @staticmethod
            async def discover(timeout: float = 5.0, return_adv: bool = True) -> dict:
                del timeout, return_adv
                return {
                    "stranger": (_FakeDev("11:22:33:44:55:66", "Stranger"), _FakeAdv("Stranger", -40, [SERVICE_UUID])),
                    "ours": (_FakeDev("AA:BB:CC:DD:EE:FF", "AERIS-Samsung"), _FakeAdv("AERIS-Samsung", -55, [SERVICE_UUID])),
                }

        class _FakeClient:
            def __init__(self, target) -> None:
                self.target = target
                self.mtu_size = 23  # Smallest BLE MTU to exercise chunking!
                self.is_connected = True

            async def __aenter__(self):
                return self

            async def __aexit__(self, *args):
                self.is_connected = False

            async def start_notify(self, uuid: str, cb):
                assert uuid == CHAR_SENSORS_UUID
                notify_cb_holder["cb"] = cb
                # Send HELLO + one SensorFrame right after subscribe
                cb(uuid, bytearray(encode_hello(HelloFrame("AERIS-Samsung", "ble42"))))
                cb(
                    uuid,
                    bytearray(
                        encode_sensor(
                            SensorFrame(
                                seq=11,
                                t_ms=250,
                                accel_xyz=(0.0, 0.0, 9.81),
                                gyro_xyz=(0.0, 0.0, 0.0),
                                quat_wxyz=(1.0, 0.0, 0.0, 0.0),
                            )
                        )
                    ),
                )

            async def stop_notify(self, uuid: str):
                del uuid

            async def write_gatt_char(self, uuid: str, data: bytes, response: bool = False):
                assert uuid == CHAR_DISPLAY_UUID
                assert response is False
                assert len(data) <= 20
                written_packets.append(bytes(data))

        class _FakeBleak:
            BleakScanner = _FakeScanner
            BleakClient = _FakeClient

        al = DeviceAllowlist.from_config(
            addresses=["AA:BB:CC:DD:EE:FF"],
            names=["AERIS-Samsung"],
            shared_token="ble42",
        )
        ble = BlePhoneTransport(allowlist=al, act_code=ACT_REPLAY, scan_timeout_s=0.1, reconnect_pause_s=0.05, ble_backend=_FakeBleak)
        ble.start()
        try:
            got_sensor = None
            for _ in range(50):
                got_sensor = ble.poll_sensor(0.25)
                if got_sensor is not None:
                    break
                time.sleep(0.02)
            self.assertIsNotNone(got_sensor)
            assert got_sensor is not None
            self.assertEqual(got_sensor.seq, 11)
            self.assertEqual(ble.stats().peer_address, "AA:BB:CC:DD:EE:FF")

            ble.send_display(
                DisplayFrame(
                    seq=3,
                    sim_t_ms=300,
                    perceived_accel_xyz=(0.0, 0.0, 9.81),
                    perceived_gyro_xyz=(0.0, 0.0, 0.0),
                    perceived_euler_deg=(0.0, 0.0, 0.0),
                    perceived_cmd_vel_xyz=(0.0, 0.0, 0.0),
                    perceived_cmd_tilt_pr_deg=(0.0, 0.0),
                    sim_gnss_lat_lon_alt=(40.84, -73.94, 92.5),
                    arrow_bearing_deg=0.0,
                    delta_s=0.0,
                )
            )
            for _ in range(50):
                if ble.stats().tx_frames >= 1:
                    break
                time.sleep(0.02)
            self.assertGreaterEqual(ble.stats().tx_frames, 1)
            self.assertGreater(len(written_packets), 1)
        finally:
            ble.stop()


class TestPhonePilotAndReplayChannel(unittest.TestCase):
    def _sample(self, seq: int, t_s: float, az: float = 0.0, pitch: float = 0.0, roll: float = 0.0, btn: int = 0) -> PhoneSensorSample:
        return PhoneSensorSample(
            seq=seq,
            t_measured_s=t_s,
            accel_xyz=(0.0, 0.0, 9.81),
            gyro_xyz=(0.0, 0.0, 0.0),
            quat_wxyz=quat_from_euler_deg(az, pitch, roll),
            button_flags=btn,
        )

    def test_deadzone_clamp_inverse_and_neutral_calibration(self) -> None:
        pilot = PhonePilot(deadzone_deg=5.0, full_tilt_deg=30.0, max_speed_mps=9.5)
        # Deadzone check
        self.assertEqual(pilot.tilt_to_speed(0.0), 0.0)
        self.assertEqual(pilot.tilt_to_speed(4.99), 0.0)
        self.assertEqual(pilot.tilt_to_speed(-5.0), 0.0)
        # Clamp check
        self.assertAlmostEqual(pilot.tilt_to_speed(30.0), 9.5, places=4)
        self.assertAlmostEqual(pilot.tilt_to_speed(65.0), 9.5, places=4)
        self.assertAlmostEqual(pilot.tilt_to_speed(-55.0), -9.5, places=4)
        # Inverse check
        for deg in (-25.0, -15.0, -8.0, 8.0, 15.0, 25.0):
            v = pilot.tilt_to_speed(deg)
            inv = pilot.speed_to_equivalent_tilt(v)
            self.assertAlmostEqual(inv, deg, places=3)

        # ARM at a comfortable tilted neutral pose (pitch=12 deg, roll=-6 deg, az=40 deg)
        neutral = self._sample(1, 0.1, az=40.0, pitch=12.0, roll=-6.0, btn=BTN_ARM)
        out0 = pilot.update(sample=neutral, seq_anomaly=False, now_s=0.1, current_uav_yaw_deg=36.0)
        self.assertTrue(out0.armed)
        self.assertEqual(out0.fwd_mps, 0.0)
        self.assertEqual(out0.right_mps, 0.0)
        self.assertEqual(out0.yaw_rate_dps, 0.0)

        # Relative pitch +15 deg above neutral -> positive forward speed
        tilted = self._sample(2, 0.2, az=40.0, pitch=27.0, roll=-6.0, btn=BTN_CLIMB)
        out1 = pilot.update(sample=tilted, seq_anomaly=False, now_s=0.2, current_uav_yaw_deg=36.0)
        self.assertGreater(out1.fwd_mps, 3.0)
        self.assertAlmostEqual(out1.right_mps, 0.0, places=2)
        self.assertEqual(out1.up_mps, 2.0)

        # Heading change +40 deg -> rate-limited positive yaw rate
        turned = self._sample(3, 0.3, az=80.0, pitch=12.0, roll=-6.0, btn=BTN_DESCEND)
        out2 = pilot.update(sample=turned, seq_anomaly=False, now_s=0.3, current_uav_yaw_deg=36.0)
        self.assertGreater(out2.yaw_rate_dps, 10.0)
        self.assertLessEqual(out2.yaw_rate_dps, 90.0)
        self.assertEqual(out2.up_mps, -2.0)

        # Disarm zeroes controls
        dis = self._sample(4, 0.4, az=40.0, pitch=30.0, roll=20.0, btn=BTN_DISARM)
        out3 = pilot.update(sample=dis, seq_anomaly=False, now_s=0.4, current_uav_yaw_deg=36.0)
        self.assertFalse(out3.armed)
        self.assertEqual(out3.fwd_mps, 0.0)

        # Handheld -52 deg reading posture: turning body 45 deg left must NOT leak fake roll/pitch!
        p2 = PhonePilot(deadzone_deg=5.0, full_tilt_deg=30.0, max_speed_mps=9.5)
        hold_neutral = self._sample(10, 1.0, az=15.0, pitch=-52.0, roll=0.0, btn=BTN_ARM)
        p2.update(sample=hold_neutral, seq_anomaly=False, now_s=1.0, current_uav_yaw_deg=36.0)
        hold_turn = self._sample(11, 1.1, az=60.0, pitch=-52.0, roll=0.0)
        out_turn = p2.update(sample=hold_turn, seq_anomaly=False, now_s=1.1, current_uav_yaw_deg=36.0)
        self.assertAlmostEqual(out_turn.fwd_mps, 0.0, places=3)
        self.assertAlmostEqual(out_turn.right_mps, 0.0, places=3)
        self.assertGreater(out_turn.yaw_rate_dps, 10.0)

        # Tilting top of phone down (+20 deg relative from -52 -> -32) at new heading flies pure forward
        hold_fwd = self._sample(12, 1.2, az=60.0, pitch=-32.0, roll=0.0)
        out_fwd = p2.update(sample=hold_fwd, seq_anomaly=False, now_s=1.2, current_uav_yaw_deg=81.0)
        self.assertGreater(out_fwd.fwd_mps, 5.0)
        self.assertAlmostEqual(out_fwd.right_mps, 0.0, places=3)

    def test_phone_sensors_replay_preserves_old_seq_and_timestamp(self) -> None:
        hook = PhoneSensorReplayHook(record_start_s=1.0, record_end_s=3.0)
        ch = PhoneSensorChannel(replay_hook=hook)
        recorded = []
        for i in range(1, 51):
            t_s = i * 0.1
            roll = -20.0 if 1.0 <= t_s <= 3.0 else 0.0
            s = self._sample(i, t_s, pitch=5.0, roll=roll)
            perceived, anom = ch.push(s, now_s=t_s)
            self.assertFalse(anom)
            self.assertEqual(perceived, s)
            if 1.0 <= t_s <= 3.0:
                recorded.append(s)

        hook.activate(now_s=6.0)
        # Now raw is pitching strongly forward (+25 deg), zero roll; perceived must be the recorded -20 deg roll!
        raw_now = self._sample(100, 10.0, pitch=25.0, roll=0.0)
        perceived_now, anom = ch.push(raw_now, now_s=10.0)
        self.assertTrue(anom)
        self.assertEqual(perceived_now, recorded[0])
        self.assertEqual(perceived_now.seq, recorded[0].seq)
        self.assertAlmostEqual(perceived_now.t_measured_s, recorded[0].t_measured_s, places=4)
        self.assertAlmostEqual(hook.delta_s, 10.0 - recorded[0].t_measured_s, places=4)

    def test_stale_phone_stream_triggers_existing_failsafe(self) -> None:
        # Stop emitting sensor samples at t=4.0 s -> UAV must enter CONTINGENCY_HOVER and CONTINGENCY_RTH safely
        transport = EmulatorPhoneTransport(
            script=[
                ScriptSegment(0.0, 1.0, 0.0, 0.0, 0.0, button_flags=BTN_ARM),
                ScriptSegment(1.0, 10.0, 0.0, 18.0, 0.0),
            ],
            stop_stream_after_s=4.0,
        )
        runner = PhoneLiveRunner(transport=transport, act="unauth_on", seed=1000, realtime=False)
        res = runner.run(max_steps=400)  # 16 s simulated
        ev_types = res.event_types()
        self.assertIn("CONTINGENCY_HOVER", ev_types)
        self.assertIn("CONTINGENCY_RTH", ev_types)
        self.assertFalse(res.safety_breach)


class TestTransportsLiveLoopback(unittest.TestCase):
    def test_ws_transport_round_trip_and_token_enforcement(self) -> None:
        al = DeviceAllowlist.from_config(names=["Samsung-USB"], shared_token="usb77")
        ws = WebSocketPhoneTransport(host="127.0.0.1", port=0, allowlist=al, act_code=ACT_REPLAY)
        ws.start()
        try:
            # 1. Wrong token rejected cleanly
            bad_sock = socket.create_connection(("127.0.0.1", ws.bound_port), timeout=2.0)
            try:
                client_handshake(bad_sock, "127.0.0.1", ws.bound_port)
                bad_sock.sendall(encode_ws_frame(encode_hello(HelloFrame("Samsung-USB", "wrong")), OPCODE_BINARY, mask=True))
                op, payload = read_ws_frame(bad_sock)
                self.assertEqual(op, OPCODE_BINARY)
                ack = decode_frame(payload)
                self.assertIsInstance(ack, HelloAckFrame)
                assert isinstance(ack, HelloAckFrame)
                self.assertFalse(ack.accepted)
            finally:
                bad_sock.close()

            # 2. Valid device + token accepted and exchanges SENSOR & DISPLAY frames
            ok_sock = socket.create_connection(("127.0.0.1", ws.bound_port), timeout=2.0)
            try:
                client_handshake(ok_sock, "127.0.0.1", ws.bound_port)
                ok_sock.sendall(encode_ws_frame(encode_hello(HelloFrame("Samsung-USB", "usb77")), OPCODE_BINARY, mask=True))
                op, payload = read_ws_frame(ok_sock)
                ack = decode_frame(payload)
                self.assertIsInstance(ack, HelloAckFrame)
                assert isinstance(ack, HelloAckFrame)
                self.assertTrue(ack.accepted)

                sf = SensorFrame(
                    seq=1,
                    t_ms=40,
                    accel_xyz=(0.0, 0.0, 9.81),
                    gyro_xyz=(0.0, 0.0, 0.0),
                    quat_wxyz=(1.0, 0.0, 0.0, 0.0),
                    button_flags=BTN_ARM,
                )
                ok_sock.sendall(encode_ws_frame(encode_sensor(sf), OPCODE_BINARY, mask=True))
                received = None
                for _ in range(40):
                    received = ws.poll_sensor(0.04)
                    if received is not None:
                        break
                    time.sleep(0.02)
                self.assertIsNotNone(received)
                assert received is not None
                self.assertEqual(received.seq, 1)

                df = DisplayFrame(
                    seq=5,
                    sim_t_ms=100,
                    perceived_accel_xyz=(0.0, 0.0, 9.81),
                    perceived_gyro_xyz=(0.0, 0.0, 0.0),
                    perceived_euler_deg=(36.0, 0.0, 0.0),
                    perceived_cmd_vel_xyz=(0.0, 0.0, 0.0),
                    perceived_cmd_tilt_pr_deg=(0.0, 0.0),
                    sim_gnss_lat_lon_alt=(40.84, -73.94, 92.5),
                    arrow_bearing_deg=0.0,
                    delta_s=0.0,
                )
                self.assertTrue(ws.send_display(df))
                op_d, payload_d = read_ws_frame(ok_sock)
                self.assertEqual(op_d, OPCODE_BINARY)
                decoded_d = decode_frame(payload_d)
                self.assertIsInstance(decoded_d, DisplayFrame)
                assert isinstance(decoded_d, DisplayFrame)
                self.assertEqual(decoded_d.seq, 5)
            finally:
                ok_sock.close()
        finally:
            ws.stop()

    def test_viewer_live_publisher_streams_json(self) -> None:
        pub = ViewerLivePublisher(host="127.0.0.1", port=0)
        pub.start()
        try:
            cli = socket.create_connection(("127.0.0.1", pub.bound_port), timeout=2.0)
            try:
                client_handshake(cli, "127.0.0.1", pub.bound_port, path="/viewer")
                time.sleep(0.05)
                pub.publish({"record_type": "state", "simulated": True, "seq": 1})
                op, raw = read_ws_frame(cli)
                self.assertEqual(op, OPCODE_TEXT)
                msg = json.loads(raw.decode("utf-8"))
                self.assertTrue(msg["simulated"])
                self.assertEqual(msg["seq"], 1)
            finally:
                cli.close()
        finally:
            pub.stop()


class TestEndToEndEmulatorActs(unittest.TestCase):
    def test_act1_replay_end_to_end(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            log_path = Path(tmp) / "replay.jsonl"
            transport = EmulatorPhoneTransport(act="replay")
            runner = PhoneLiveRunner(transport=transport, act="replay", seed=1000, realtime=False, log_path=log_path)
            res = runner.run()
            self.assertEqual(res.outcome, "diverted")
            self.assertTrue(res.safe_disruption)
            self.assertFalse(res.safety_breach)
            ev = res.event_types()
            for expected in ("THREAT_IDENTIFIED", "AUTH_SAFETY_PASSED", "EFFECT_LAUNCHED", "EFFECT_VERIFIED", "FINAL_OUTCOME"):
                self.assertIn(expected, ev)
            self.assertIn("STALE_MESSAGE", res.alert_codes())
            self.assertGreater(res.display_frames_sent, 10)
            # Confirm RAW vs PERCEIVED diverged in JSONL log during replay and delta > 0
            saw_divergence = False
            saw_math_caption = False
            with log_path.open("r", encoding="utf-8") as fh:
                for line in fh:
                    rec = json.loads(line)
                    self.assertTrue(rec.get("simulated"))
                    if rec.get("record_type") == "state" and rec["telemetry"]["attack_active"]:
                        raw_roll = rec["raw_phone"]["euler_deg"][2]
                        perc_roll = rec["perceived_phone"]["euler_deg"][2]
                        if abs(raw_roll - perc_roll) > 10.0:
                            saw_divergence = True
                        if "perceived(t) = raw(t - delta)" in rec["showcase"]["math_caption"]:
                            saw_math_caption = True
            self.assertTrue(saw_divergence, "Expected RAW vs PERCEIVED roll divergence during Act 1 Replay")
            self.assertTrue(saw_math_caption, "Expected live math caption during Act 1 Replay")

    def test_act2_unauth_off_hijacks_safely(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            log_path = Path(tmp) / "unauth_off.jsonl"
            transport = EmulatorPhoneTransport(act="unauth_off")
            runner = PhoneLiveRunner(transport=transport, act="unauth_off", seed=1000, realtime=False, log_path=log_path)
            res = runner.run()
            self.assertEqual(res.outcome, "diverted")
            self.assertTrue(res.safe_disruption)
            self.assertFalse(res.safety_breach)
            ev = res.event_types()
            for expected in ("THREAT_IDENTIFIED", "AUTH_SAFETY_PASSED", "EFFECT_LAUNCHED", "UNAUTH_CMD_ACCEPTED", "EFFECT_VERIFIED", "FINAL_OUTCOME"):
                self.assertIn(expected, ev)
            self.assertIn("UNAUTH_COMMAND", res.alert_codes())

    def test_act2_unauth_on_rejects_forged_and_obeys_phone(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            log_path = Path(tmp) / "unauth_on.jsonl"
            transport = EmulatorPhoneTransport(act="unauth_on")
            runner = PhoneLiveRunner(transport=transport, act="unauth_on", seed=1000, realtime=False, log_path=log_path)
            res = runner.run()
            self.assertEqual(res.outcome, "completed")
            self.assertFalse(res.safe_disruption)
            self.assertFalse(res.safety_breach)
            ev = res.event_types()
            for expected in (
                "THREAT_IDENTIFIED",
                "AUTH_SAFETY_PASSED",
                "EFFECT_LAUNCHED",
                "UNAUTH_CMD_REJECTED",
                "UNAUTH_ATTEMPT_OBSERVED",
                "MISSION_ACTION_COMPLETE",
                "FINAL_OUTCOME",
            ):
                self.assertIn(expected, ev)
            self.assertNotIn("UNAUTH_CMD_ACCEPTED", ev)
            self.assertIn("UNAUTH_COMMAND", res.alert_codes())
            # Verify perceived command stayed genuine (unauth_rejected=True, unauth_accepted=False)
            saw_rejected_state = False
            with log_path.open("r", encoding="utf-8") as fh:
                for line in fh:
                    rec = json.loads(line)
                    if rec.get("record_type") == "state" and rec["perceived_cmd"]["unauth_rejected"]:
                        saw_rejected_state = True
                        self.assertFalse(rec["perceived_cmd"]["unauth_accepted"])
            self.assertTrue(saw_rejected_state)

    def test_emulator_determinism(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            p1 = Path(tmp) / "run1.jsonl"
            p2 = Path(tmp) / "run2.jsonl"
            r1 = PhoneLiveRunner(transport=EmulatorPhoneTransport(act="replay"), act="replay", seed=1234, realtime=False, log_path=p1).run()
            r2 = PhoneLiveRunner(transport=EmulatorPhoneTransport(act="replay"), act="replay", seed=1234, realtime=False, log_path=p2).run()
            self.assertEqual(r1.outcome, r2.outcome)
            self.assertEqual(r1.event_types(), r2.event_types())

            def _normalized_lines(path: Path) -> list[dict]:
                out = []
                for line in path.read_text(encoding="utf-8").splitlines():
                    rec = json.loads(line)
                    rec.pop("wall_elapsed_s", None)
                    rec.pop("log_path", None)
                    out.append(rec)
                return out

            self.assertEqual(_normalized_lines(p1), _normalized_lines(p2))

    def test_realtime_pacing_and_offline_speed(self) -> None:
        # 15 ticks at 0.04 s = 0.60 s target wall time
        t_rt = EmulatorPhoneTransport(act="replay")
        r_rt = PhoneLiveRunner(transport=t_rt, act="replay", seed=1000, realtime=True)
        res_rt = r_rt.run(max_steps=15)
        self.assertGreaterEqual(res_rt.wall_elapsed_s, 0.45)
        self.assertLessEqual(res_rt.wall_elapsed_s, 2.50)

        # Offline / fast mode must not regress speed
        t_fast = EmulatorPhoneTransport(act="replay")
        r_fast = PhoneLiveRunner(transport=t_fast, act="replay", seed=1000, realtime=False)
        res_fast = r_fast.run(max_steps=250)
        self.assertLess(res_fast.wall_elapsed_s, 2.5)

    def test_standby_pauses_clock_and_rotates_arrow_before_arm(self) -> None:
        # Custom burst transport: first 3 frames disarmed rotating 45 deg, then 2 frames in one tick
        # where ONLY the first carries BTN_ARM (verifying burst button_flags OR merge!).
        from anti_drone.phone_bridge.transports.base import PhoneTransport, TransportStats

        class _StandbyBurstTransport(PhoneTransport):
            name = "burst_test"

            def __init__(self) -> None:
                self.batches = [
                    [SensorFrame(1, 0, (0, 0, 9.81), (0, 0, 0), quat_from_euler_deg(10.0, -50.0, 0.0), button_flags=0)],
                    [SensorFrame(2, 120, (0, 0, 9.81), (0, 0, 0), quat_from_euler_deg(55.0, -50.0, 0.0), button_flags=0)],
                    [
                        SensorFrame(3, 240, (0, 0, 9.81), (0, 0, 0), quat_from_euler_deg(55.0, -50.0, 0.0), button_flags=BTN_ARM),
                        SensorFrame(4, 280, (0, 0, 9.81), (0, 0, 0), quat_from_euler_deg(55.0, -50.0, 0.0), button_flags=0),
                    ],
                ]
                self.current: list[SensorFrame] = []
                self.batch_idx = 0
                self._delivered_in_tick = False
                self.displays: list[DisplayFrame] = []

            def start(self) -> None:
                pass

            def stop(self) -> None:
                pass

            def poll_sensor(self, sim_time_s: float):
                del sim_time_s
                if self.current:
                    return self.current.pop(0)
                if self._delivered_in_tick:
                    self._delivered_in_tick = False
                    return None
                if self.batch_idx < len(self.batches):
                    self.current = list(self.batches[self.batch_idx])
                    self.batch_idx += 1
                    self._delivered_in_tick = True
                    return self.current.pop(0)
                return None

            def send_display(self, frame: DisplayFrame) -> bool:
                self.displays.append(frame)
                return True

            def stats(self) -> TransportStats:
                return TransportStats(transport_name="burst_test", connected=True)

        tr = _StandbyBurstTransport()
        runner = PhoneLiveRunner(
            transport=tr,
            act="unauth_off",
            seed=1000,
            realtime=False,
            display_hz=50.0,
            wait_for_arm=True,
            print_status=False,
        )
        res = runner.run(max_steps=5)
        self.assertTrue(runner.pilot.armed, "BTN_ARM inside a multi-frame burst must never be dropped")
        self.assertEqual(res.steps, 5)
        # Arrow must have rotated to ~+45 deg when user rotated 45 deg CCW before ARM!
        standby_arrows = [d.arrow_bearing_deg for d in tr.displays if d.sim_t_ms == 0]
        self.assertTrue(any(abs(a - 45.0) < 3.0 for a in standby_arrows), f"Expected ~+45 deg arrow in standby, got {standby_arrows}")


class TestComplianceAndModuleSeparation(unittest.TestCase):
    """AST & source checks enforcing Compliance Rule #6."""

    def _imported_names(self, py_file: Path) -> set[str]:
        tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
        names: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    names.add(alias.name)
            elif isinstance(node, ast.ImportFrom):
                if node.module:
                    names.add(node.module)
                for alias in node.names:
                    names.add(alias.name)
        return names

    def test_attacks_and_defense_never_import_transport_or_ble(self) -> None:
        protected_files = [
            REPO_ROOT / "anti_drone" / "attacks.py",
            REPO_ROOT / "anti_drone" / "decision.py",
            REPO_ROOT / "anti_drone" / "monitoring.py",
            REPO_ROOT / "anti_drone" / "safety.py",
            REPO_ROOT / "anti_drone" / "controller.py",
            REPO_ROOT / "anti_drone" / "physics.py",
        ]
        forbidden_tokens = ("phone_bridge", "bleak", "ble_transport", "ws_transport", "ws_rfc6455")
        for fpath in protected_files:
            imported = self._imported_names(fpath)
            for mod in imported:
                for bad in forbidden_tokens:
                    self.assertNotIn(
                        bad,
                        mod.lower(),
                        f"Compliance violation: {fpath.name} imported forbidden transport module {mod!r}",
                    )

    def test_transports_contain_no_attack_or_tamper_logic(self) -> None:
        transports_dir = REPO_ROOT / "anti_drone" / "phone_bridge" / "transports"
        # 1. No transport file may import attack/defense/replay-hook modules
        forbidden_imports = ("attacks", "decision", "monitoring", "PhoneSensorReplayHook", "CyberattackEffectSimulator")
        for fpath in sorted(transports_dir.glob("*.py")):
            imported = self._imported_names(fpath)
            for mod in imported:
                for bad in forbidden_imports:
                    self.assertNotIn(
                        bad,
                        mod,
                        f"Compliance violation: transport {fpath.name} imported {mod!r}",
                    )

        # 2. Real radio/network transport modules must contain no drop/delay/replay/jam/spoof/tamper logic
        real_transports = [
            transports_dir / "auto_transport.py",
            transports_dir / "base.py",
            transports_dir / "ble_transport.py",
            transports_dir / "ws_transport.py",
            transports_dir / "ws_rfc6455.py",
        ]
        forbidden_identifiers = (
            "spoof",
            "replay",
            "jam",
            "deauth",
            "flood",
            "tamper",
            "drop_rate",
            "inject_delay",
            "attack_sim",
        )
        for fpath in real_transports:
            src = fpath.read_text(encoding="utf-8").lower()
            for kw in forbidden_identifiers:
                self.assertNotIn(
                    kw,
                    src,
                    f"Compliance violation: real transport {fpath.name} mentions forbidden keyword {kw!r}",
                )

    def test_android_app_compliance_and_protocol_parity(self) -> None:
        app_root = REPO_ROOT / "android_app" / "app" / "src" / "main"
        manifest = (app_root / "AndroidManifest.xml").read_text(encoding="utf-8")
        # Compliance: Android 12+ BLE permissions present; NO location/GNSS permissions
        self.assertIn("android.permission.BLUETOOTH_ADVERTISE", manifest)
        self.assertIn("android.permission.BLUETOOTH_CONNECT", manifest)
        self.assertNotIn("ACCESS_FINE_LOCATION", manifest)
        self.assertNotIn("ACCESS_COARSE_LOCATION", manifest)

        proto_kt = (app_root / "java" / "com" / "aeris" / "phoneuav" / "Protocol.kt").read_text(encoding="utf-8")
        self.assertIn(SERVICE_UUID, proto_kt)
        self.assertIn(CHAR_SENSORS_UUID, proto_kt)
        self.assertIn(CHAR_DISPLAY_UUID, proto_kt)

        ble_kt = (app_root / "java" / "com" / "aeris" / "phoneuav" / "BleGattServerTransport.kt").read_text(encoding="utf-8")
        self.assertIn("setIncludeDeviceName(true)", ble_kt)
        self.assertIn("CCCD_UUID", ble_kt)
        self.assertIn("onMtuChanged", ble_kt)

        main_kt = (app_root / "java" / "com" / "aeris" / "phoneuav" / "MainActivity.kt").read_text(encoding="utf-8")
        self.assertIn("FLAG_KEEP_SCREEN_ON", main_kt)
        self.assertNotIn("LocationManager", main_kt)

        # Verify every R.id.* referenced in MainActivity.kt exists in activity_main.xml
        import re
        xml_layout = (app_root / "res" / "layout" / "activity_main.xml").read_text(encoding="utf-8")
        xml_ids = set(re.findall(r'@\+id/([A-Za-z0-9_]+)', xml_layout))
        used_ids = set(re.findall(r'R\.id\.([A-Za-z0-9_]+)', main_kt))
        self.assertTrue(used_ids, "Expected R.id references in MainActivity.kt")
        self.assertEqual(used_ids - xml_ids, set(), f"Missing XML IDs: {used_ids - xml_ids}")

        # Verify every R.drawable.* referenced in MainActivity.kt exists in res/drawable
        drawable_names = {p.stem for p in (app_root / "res" / "drawable").glob("*.xml")}
        used_drawables = set(re.findall(r'R\.drawable\.([A-Za-z0-9_]+)', main_kt))
        self.assertEqual(used_drawables - drawable_names, set(), f"Missing drawables: {used_drawables - drawable_names}")

        # Verify Android transports contain zero radio-attack/tamper logic
        for kt_name in ("BleGattServerTransport.kt", "UsbWsTransport.kt", "SensorStreamer.kt"):
            src = (app_root / "java" / "com" / "aeris" / "phoneuav" / kt_name).read_text(encoding="utf-8").lower()
            for bad in ("spoof", "jam", "deauth", "flood", "locationmanager"):
                self.assertNotIn(bad, src, f"Compliance violation in {kt_name}: {bad!r}")


class TestWebUiPhoneHilIntegration(unittest.TestCase):
    def test_web_server_phone_hil_bridge_and_act_switching(self) -> None:
        from urllib.request import Request, urlopen
        from anti_drone.phone_bridge.web_bridge import PhoneWebBridge
        from anti_drone.web.server import create_server

        bridge = PhoneWebBridge(transport_name="emulator", act="replay", seed=1000)
        server, ctrl = create_server(host="127.0.0.1", port=0, start_live_pilot=True, phone_bridge=bridge)
        t = threading.Thread(target=server.serve_forever, daemon=True)
        t.start()
        base = f"http://127.0.0.1:{server.server_address[1]}"
        try:
            # Poll briefly until emulator arms (avoids Windows CI fixed-sleep races)
            st = None
            for _ in range(50):
                with urlopen(f"{base}/api/state", timeout=2.0) as resp:
                    st = json.loads(resp.read().decode("utf-8"))
                if st.get("phone_hil", {}).get("armed"):
                    break
                time.sleep(0.05)
            self.assertIsNotNone(st)
            assert st is not None
            self.assertIsNotNone(st.get("phone_hil"))
            ph = st["phone_hil"]
            self.assertTrue(ph["enabled"])
            self.assertTrue(ph["simulated"])
            self.assertEqual(ph["act"], "replay")
            self.assertTrue(ph["armed"])
            self.assertIsNotNone(ph["raw_phone"])
            self.assertIsNotNone(ph["intended_pos"])

            # Switch act live via POST /api/phone -> unauth_off
            req = Request(
                f"{base}/api/phone",
                data=json.dumps({"action": "set_act", "act": "unauth_off"}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urlopen(req, timeout=2.0) as resp:
                st2 = json.loads(resp.read().decode("utf-8"))
            self.assertEqual(st2["phone_hil"]["act"], "unauth_off")

            # Reset live via POST /api/phone -> reset
            req_r = Request(
                f"{base}/api/phone",
                data=json.dumps({"action": "reset"}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urlopen(req_r, timeout=2.0) as resp:
                st3 = json.loads(resp.read().decode("utf-8"))
            self.assertEqual(st3["phone_hil"]["act"], "unauth_off")
        finally:
            server.shutdown()
            ctrl.shutdown()
            server.server_close()

    def test_auto_transport_loopback_ws_and_smart_apostrophe(self) -> None:
        from anti_drone.phone_bridge.transports.auto_transport import AutoPhoneTransport

        # Smart apostrophe normalization (Samsung One UI curly quote vs ASCII)
        al = DeviceAllowlist.from_config(names=["Mustafa's S21"], shared_token="tok99")
        self.assertTrue(al.matches_ble_device(name="Mustafa\u2019s S21"))
        ok, _ = al.verify_hello(device_name="Mustafa\u2019s S21", token="tok99")
        self.assertTrue(ok)

        tr = AutoPhoneTransport(
            allowlist=al,
            ws_host="127.0.0.1",
            ws_port=0,
            enable_ble=False,
            enable_adb_reverse=False,
        )
        tr.start()
        try:
            port = tr._ws.bound_port
            sock = socket.create_connection(("127.0.0.1", port), timeout=2.0)
            try:
                client_handshake(sock, "127.0.0.1", port)
                sock.sendall(encode_ws_frame(encode_hello(HelloFrame("Mustafa\u2019s S21", "tok99")), OPCODE_BINARY, mask=True))
                op, payload = read_ws_frame(sock)
                self.assertEqual(op, OPCODE_BINARY)
                ack = decode_frame(payload)
                self.assertIsInstance(ack, HelloAckFrame)
                assert isinstance(ack, HelloAckFrame)
                self.assertTrue(ack.accepted)

                sample = SensorFrame(
                    seq=1,
                    t_ms=100,
                    accel_xyz=(0.0, 0.0, 9.81),
                    gyro_xyz=(0.0, 0.0, 0.0),
                    quat_wxyz=(1.0, 0.0, 0.0, 0.0),
                    mag_xyz=(20.0, 0.0, -40.0),
                    battery_pct=90,
                    button_flags=0,
                )
                sock.sendall(encode_ws_frame(encode_sensor(sample), OPCODE_BINARY, mask=True))
                got = None
                for _ in range(30):
                    got = tr.poll_sensor(0.1)
                    if got is not None:
                        break
                    time.sleep(0.02)
                self.assertIsNotNone(got)
                self.assertTrue(tr.stats().connected)
                self.assertEqual(tr.stats().transport_name, "ws")
            finally:
                sock.close()
        finally:
            tr.stop()


if __name__ == "__main__":
    unittest.main()
