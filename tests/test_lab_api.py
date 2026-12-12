"""Integration checks for explicitly paired, simulation-only second-device access."""

import http.client
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from anti_drone.web.server import create_server


class TestPairedLabAPI(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.server, self.ctrl = create_server(port=0, results_dir=Path(self.temp.name), lan_enabled=True)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.port = self.server.server_address[1]

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.ctrl.shutdown()
        self.thread.join(timeout=2)
        self.temp.cleanup()

    def request(self, method, path, body=None, token=None, remote=False, headers=None, raw=None):
        client = http.client.HTTPConnection('127.0.0.1', self.port, timeout=5)
        fields = {'Content-Type': 'application/json', **(headers or {})}
        if token:
            fields['X-Aeris-Lab-Token'] = token
        data = raw if raw is not None else (json.dumps(body) if body is not None else None)
        try:
            with patch.object(self.server.RequestHandlerClass, '_local', return_value=not remote):
                client.request(method, path, body=data, headers=fields)
                response = client.getresponse()
                return response.status, json.loads(response.read())
        finally:
            client.close()

    def pair(self):
        status, result = self.request('POST', '/api/lab/pair', {})
        self.assertEqual(status, 200)
        return result['token']

    def test_pairing_is_host_only_and_explicitly_lan_enabled(self):
        status, _ = self.request('POST', '/api/lab/pair', {}, remote=True,
                                 headers={'X-Forwarded-For': '127.0.0.1'})
        self.assertEqual(status, 403)
        self.server.lab_access.lan_enabled = False
        status, result = self.request('POST', '/api/lab/pair', {})
        self.assertEqual(status, 400)
        self.assertIn('--lan', result['error'])

    def test_remote_reads_require_header_token_and_expiry_is_enforced(self):
        token = self.pair()
        self.assertEqual(self.request('GET', '/api/lab/state', remote=True)[0], 401)
        self.assertEqual(self.request('GET', '/api/lab/state?token=' + token, remote=True)[0], 401)
        status, result = self.request('GET', '/api/lab/state', token=token, remote=True)
        self.assertEqual(status, 200)
        self.assertTrue(result['simulated'])
        self.server.lab_access.expires_at = time.monotonic() - 1
        self.assertEqual(self.request('GET', '/api/lab/state', token=token, remote=True)[0], 401)

    def test_rotation_and_disable_revoke_existing_tokens(self):
        old = self.pair()
        current = self.pair()
        self.assertNotEqual(old, current)
        self.assertEqual(self.request('GET', '/api/lab/state', token=old, remote=True)[0], 401)
        self.assertEqual(self.request('POST', '/api/lab/disable', {}, remote=True)[0], 403)
        self.assertEqual(self.request('POST', '/api/lab/disable', {})[0], 200)
        self.assertEqual(self.request('GET', '/api/lab/state', token=current, remote=True)[0], 401)

    def test_remote_cannot_access_pilot_or_exports_even_when_paired(self):
        token = self.pair()
        self.assertEqual(self.request('POST', '/api/control', {'action': 'pilot_input', 'fwd': 8},
                                     token=token, remote=True)[0], 403)
        self.assertEqual(self.request('GET', '/api/state', token=token, remote=True)[0], 403)
        self.assertEqual(self.request('GET', '/api/export/json', token=token, remote=True)[0], 403)
        self.assertEqual(self.request('GET', '/api/lab/status', token=token, remote=True)[0], 403)
        for path in ('/api/export/csv', '/api/charts/outcome_metrics.svg'):
            self.assertEqual(self.request('GET', path, token=token, remote=True)[0], 403)
        for path in ('/api/attack', '/api/evaluate'):
            self.assertEqual(self.request('POST', path, {}, token=token, remote=True)[0], 403)

    def test_lab_gate_live_effect_and_stop_preserve_session(self):
        token = self.pair()
        self.ctrl.handle_control({'action': 'set_mode', 'mode': 'PILOT'})
        self.ctrl.handle_control({'action': 'step'})
        before = self.ctrl.get_state()['latest']['time_s']
        fields = {'attack_type': 'gnss_spoofing', 'duration_s': 30,
                  'spoof_bias_x': 0, 'spoof_bias_y': 40}
        self.request('POST', '/api/lab/attack', {'action': 'configure', **fields}, token=token, remote=True)
        status, result = self.request('POST', '/api/lab/attack', {'action': 'launch', **fields}, token=token, remote=True)
        self.assertEqual(status, 200)
        self.assertFalse(result['ok'])
        _, result = self.request('POST', '/api/lab/attack', {'action': 'authorize_arm', **fields}, token=token, remote=True)
        self.assertTrue(result['ok'])
        _, result = self.request('POST', '/api/lab/attack', {'action': 'launch', **fields}, token=token, remote=True)
        self.assertTrue(result['ok'])
        self.assertTrue(self.ctrl.engine.attack_sim.active)
        self.assertGreaterEqual(result['state']['latest']['time_s'], before)
        self.assertEqual(result['state']['config']['attack']['spoof_bias_xyz'], [0, 40, 0])
        _, result = self.request('POST', '/api/lab/attack', {'action': 'stop'}, token=token, remote=True)
        self.assertTrue(result['ok'])
        self.assertFalse(self.ctrl.engine.attack_sim.active)
        self.assertEqual(result['state']['gate_state'], 'IDLE')

    def test_lab_rejects_noncore_effect_and_disabling_safety(self):
        token = self.pair()
        for body in ({'attack_type': 'unauthorized_cmd'}, {'attack_type': 'comms_dos', 'duration_s': -1},
                     {'attack_type': 'replay', 'replay_window_s': 31},
                     {'attack_type': 'gnss_spoofing', 'spoof_bias_y': 1000},
                     {'attack_type': 'gnss_spoofing', 'auto_safety_abort': False}):
            self.assertEqual(self.request('POST', '/api/lab/attack', body, token=token, remote=True)[0], 400)
        self.assertEqual(self.ctrl.engine.cfg.attack.attack_type, 'none')

    def test_authorization_blocks_unsafe_and_friendly_targets(self):
        token = self.pair()
        for friendly, breach in ((True, False), (False, True)):
            self.ctrl.engine.cfg.authorized_uav = friendly
            self.ctrl.engine.safety.safety_breach = breach
            _, result = self.request('POST', '/api/lab/attack',
                                     {'action': 'authorize_arm', 'attack_type': 'replay'}, token=token, remote=True)
            self.assertFalse(result['ok'])
            self.assertEqual(result['state']['gate_state'], 'BLOCKED')

    def test_parameter_change_requires_rearming(self):
        token = self.pair()
        self.request('POST', '/api/lab/attack', {'action': 'authorize_arm', 'attack_type': 'replay',
                                              'duration_s': 20}, token=token, remote=True)
        _, result = self.request('POST', '/api/lab/attack', {'action': 'launch', 'duration_s': 25},
                                 token=token, remote=True)
        self.assertFalse(result['ok'])
        self.assertFalse(self.ctrl.engine.attack_sim.active)
        _, configured = self.request('POST', '/api/lab/attack', {'action': 'configure', 'duration_s': 25},
                                     token=token, remote=True)
        self.assertEqual(configured['state']['gate_state'], 'IDLE')
        self.assertFalse(self.ctrl.engine.attack_sim.armed)
        _, result = self.request('POST', '/api/lab/attack', {'action': 'launch'}, token=token, remote=True)
        self.assertFalse(result['ok'])

    def test_guided_flight_effect_selection_never_auto_launches(self):
        token = self.pair()
        self.ctrl.handle_control({'action': 'set_scenario', 'attack_type': 'none'})
        self.assertTrue(self.ctrl.engine.auto_decision)
        # Advance a guided baseline beyond the benchmark's default 6 s start.
        with self.ctrl.lock:
            for _ in range(70):
                self.ctrl.engine.step()
        _, result = self.request('POST', '/api/lab/attack', {'action': 'configure', 'attack_type': 'replay'},
                                 token=token, remote=True)
        self.assertTrue(result['ok'])
        with self.ctrl.lock:
            for _ in range(20):
                self.ctrl.engine.step()
            self.assertFalse(self.ctrl.engine.auto_decision)
            self.assertFalse(self.ctrl.engine.decision.auto_mode)
            self.assertFalse(self.ctrl.engine.attack_sim.active)
            self.assertIsNone(self.ctrl.engine.decision.timeline.attack_start_s)
        self.request('POST', '/api/lab/attack', {'action': 'authorize_arm'}, token=token, remote=True)
        with self.ctrl.lock:
            for _ in range(10):
                self.ctrl.engine.step()
            self.assertFalse(self.ctrl.engine.attack_sim.active)
        _, result = self.request('POST', '/api/lab/attack', {'action': 'launch'}, token=token, remote=True)
        self.assertTrue(result['ok'])
        self.assertTrue(self.ctrl.engine.attack_sim.active)

    def test_local_live_configuration_defaults_to_operator_intervention(self):
        self.ctrl.handle_control({'action': 'set_scenario', 'attack_type': 'none'})
        self.ctrl.handle_attack({'action': 'configure', 'attack_type': 'gnss_spoofing'})
        self.assertFalse(self.ctrl.engine.auto_decision)
        self.assertFalse(self.ctrl.engine.decision.auto_mode)
        self.ctrl.handle_attack({'action': 'configure', 'auto_decision': True})
        self.assertTrue(self.ctrl.engine.auto_decision)

    def test_local_parameter_change_invalidates_previous_arm(self):
        self.ctrl.handle_attack({'action': 'configure', 'attack_type': 'replay', 'duration_s': 20})
        armed = self.ctrl.handle_attack({'action': 'authorize_arm'})
        self.assertTrue(armed['ok'])
        unchanged = self.ctrl.handle_attack({'action': 'configure', 'duration_s': 20})
        self.assertEqual(unchanged['state']['gate_state'], 'AUTHORIZED')
        changed = self.ctrl.handle_attack({'action': 'configure', 'duration_s': 25})
        self.assertEqual(changed['state']['gate_state'], 'IDLE')
        self.assertFalse(self.ctrl.engine.attack_sim.armed)
        self.assertFalse(self.ctrl.engine.decision.authorized)
        self.assertFalse(self.ctrl.engine.attack_sim.active)

    def test_json_validation_host_origin_and_rate_limit(self):
        for raw in ('[]', '{"action":"pilot_input","fwd":NaN}',
                    '{"action":"pilot_input","fwd":1e999}'):
            self.assertEqual(self.request('POST', '/api/control', raw=raw)[0], 400)
        self.assertEqual(self.request('GET', '/api/state', headers={'Host': 'evil.example:' + str(self.port)})[0], 403)
        self.assertEqual(self.request('POST', '/api/control', {'action': 'pause'},
                                     headers={'Origin': 'http://evil.example'})[0], 403)
        token = self.pair()
        with patch('anti_drone.web.server.time.monotonic', return_value=time.monotonic()):
            statuses = [self.request('POST', '/api/lab/attack', {'action': 'stop'}, token=token, remote=True)[0]
                        for _ in range(11)]
        self.assertEqual(statuses[-1], 429)

    def test_paired_mutation_rejects_malformed_nonfinite_and_deep_json(self):
        token = self.pair()
        values = ('[]', '{"attack_type":"gnss_spoofing","spoof_bias_x":NaN}',
                  '{"attack_type":"replay","replay_window_s":1e999}',
                  '{"deep":' + '[' * 22 + '0' + ']' * 22 + '}')
        for raw in values:
            self.assertEqual(self.request('POST', '/api/lab/attack', token=token, remote=True, raw=raw)[0], 400)
        self.assertEqual(self.ctrl.engine.cfg.attack.attack_type, 'none')

    def test_oversized_bodies_deliver_json_error_without_socket_reset(self):
        # Exercise the Windows unread-body close path repeatedly, without retries.
        for size in (65537, 98304, 131072) * 6:
            status, result = self.request('POST', '/api/control', raw='x' * size)
            self.assertEqual(status, 413)
            self.assertIn('64 KiB', result['error'])
        token = self.pair()
        status, result = self.request('POST', '/api/lab/attack', token=token, remote=True, raw='x' * 65537)
        self.assertEqual(status, 413)
        self.assertIn('64 KiB', result['error'])

    def test_constructor_defaults_to_unpaired_loopback_only_lab(self):
        server, ctrl = create_server(port=0, results_dir=Path(self.temp.name))
        try:
            self.assertEqual(server.server_address[0], '127.0.0.1')
            self.assertFalse(server.lab_access.lan_enabled)
            self.assertEqual(server.lab_access.status()['urls'], [])
            with self.assertRaisesRegex(ValueError, '--lan'):
                server.lab_access.pair()
        finally:
            ctrl.shutdown()
            server.server_close()

    def test_lost_pilot_input_releases_sticks_without_changing_effect(self):
        self.ctrl.handle_control({'action': 'set_mode', 'mode': 'PILOT'})
        self.ctrl.handle_control({'action': 'pilot_input', 'fwd': 8, 'right': 2, 'up': 1, 'yaw_rate': 30})
        self.ctrl.handle_attack({'action': 'authorize_arm', 'attack_type': 'gnss_spoofing'})
        self.ctrl.handle_attack({'action': 'launch', 'attack_type': 'gnss_spoofing'})
        with self.ctrl.lock:
            self.ctrl._pilot_input_at = time.monotonic() - 1
            self.ctrl._expire_pilot_input_locked()
            self.assertEqual(self.ctrl.engine.controller.pilot_body_vel.x, 0)
            self.assertEqual(self.ctrl.engine.controller.pilot_body_vel.y, 0)
            self.assertEqual(self.ctrl.engine.controller.pilot_body_vel.z, 0)
            self.assertEqual(self.ctrl.engine.controller.pilot_yaw_rate_dps, 0)
            self.assertTrue(self.ctrl.engine.attack_sim.active)
            self.assertEqual(self.ctrl.engine.cfg.attack.attack_type, 'gnss_spoofing')
        self.ctrl.handle_control({'action': 'pilot_input', 'fwd': 3})
        self.assertEqual(self.ctrl.engine.controller.pilot_body_vel.x, 3)

    def test_switching_to_guided_route_cancels_pilot_watchdog(self):
        self.ctrl.handle_control({'action': 'set_mode', 'mode': 'PILOT'})
        self.ctrl.handle_control({'action': 'pilot_input', 'fwd': 8})
        self.ctrl.handle_control({'action': 'set_mode', 'mode': 'SCRIPTED'})
        with self.ctrl.lock:
            self.ctrl._expire_pilot_input_locked()
            self.assertEqual(self.ctrl.engine.controller.flight_mode, 'SCRIPTED')
            self.assertIsNone(self.ctrl._pilot_input_at)

    def test_watchdog_clears_stale_sticks_without_releasing_failsafe(self):
        self.ctrl.handle_control({'action': 'pilot_input', 'fwd': 8, 'yaw_rate': 40})
        with self.ctrl.lock:
            controller = self.ctrl.engine.controller
            controller.pilot_session = False
            controller.flight_mode = 'CONTINGENCY_HOVER'
            self.ctrl._pilot_input_at = time.monotonic() - 1
            self.ctrl._expire_pilot_input_locked()
            self.assertEqual(controller.pilot_body_vel.x, 0)
            self.assertEqual(controller.pilot_yaw_rate_dps, 0)
            self.assertEqual(controller.flight_mode, 'CONTINGENCY_HOVER')
            self.assertFalse(controller.pilot_session)
        self.ctrl.handle_control({'action': 'set_mode', 'mode': 'PILOT'})
        self.assertEqual(self.ctrl.engine.controller.pilot_body_vel.x, 0)

    def test_remote_blocked_from_benchmark_exports_and_early_post_rejects_drain_body(self):
        token = self.pair()
        for path in ('/api/export/trials.csv', '/api/export/summary.json'):
            self.assertEqual(self.request('GET', path, token=token, remote=True)[0], 403)

        # BUG-08: Repeated early-rejected POSTs with non-empty bodies must never reset Windows sockets.
        pad = {'action': 'stop', 'pad': 'x' * 4096}
        for _ in range(12):
            status, body = self.request('POST', '/api/lab/attack', pad, remote=True)
            self.assertEqual(status, 401)
            self.assertIn('error', body)
            status, body = self.request('POST', '/api/control', pad, token=token, remote=True)
            self.assertEqual(status, 403)
            self.assertIn('error', body)


if __name__ == '__main__':
    unittest.main()
