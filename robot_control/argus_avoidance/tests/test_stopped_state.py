import http.client
import json
import ssl
import unittest
from unittest.mock import patch

from argus_avoidance.v33 import stopped_state


STOPPED = dict(mode='stopped', stop_confirmed=True, left=0, right=0,
               max_auto_percent=0, usb_lost=False, available=['manual'],
               simulation=False, guard_latched=True, epoch=0,
               drive_enabled=True)


class Response:
    status = 200

    def __init__(self, body):
        self.body = body
        self.length = len(body)

    def getheaders(self):
        return [('Content-Type', 'application/json'), ('Content-Length', str(self.length))]

    def read(self, length):
        return self.body[:length]


class StoppedStateTest(unittest.TestCase):
    def setUp(self):
        self.response = Response(json.dumps(STOPPED).encode())
        self.is_file = self.start_patch('Path.is_file', return_value=True)
        self.trust = self.start_patch('trust_context')
        self.connection = self.start_patch('http.client.HTTPSConnection')
        self.transport = self.start_patch('bounded_get', side_effect=self.fake_get)

    def start_patch(self, name, **kwargs):
        patcher = patch(f'{stopped_state.__name__}.{name}', **kwargs)
        self.addCleanup(patcher.stop)
        return patcher.start()

    def fake_get(self, connection, path, headers, deadline, read):
        return read(self.response)

    def set_state(self, state):
        self.response = Response(json.dumps(state).encode())

    def read(self):
        return stopped_state.read_stopped_epoch('local-certificate')

    def test_fixed_verified_get_and_uint32_bounds(self):
        for epoch in (0, 2**32 - 1):
            with self.subTest(epoch=epoch):
                self.set_state(dict(STOPPED, epoch=epoch))
                self.assertEqual(self.read(), epoch)
        self.trust.assert_called_with('local-certificate')
        self.assertEqual(self.connection.call_args.args, ('10.42.0.1', 8833))
        self.assertIs(self.connection.call_args.kwargs['context'], self.trust.return_value)
        self.assertGreater(self.connection.call_args.kwargs['timeout'], 0)
        self.assertEqual(self.transport.call_args.args[:3],
                         (self.connection.return_value, '/state', {'X-Argus-Direct': '1'}))
        self.assertEqual(self.transport.call_count, 2)

    def test_each_stop_condition_must_hold(self):
        for field, values in {
            'mode': ('manual', 'disconnected'),
            'stop_confirmed': (False, 1),
            'left': (1, False, 0.0),
            'right': (-1, False, 0.0),
            'max_auto_percent': (35, False, 0.0),
            'usb_lost': (True, 0),
            'available': ([], ['manual', 'auto'], 'manual'),
            'simulation': (True, 0),
            'guard_latched': (False, 1),
            'epoch': (-1, 2**32, False, 0.0),
        }.items():
            with self.subTest(field=field, missing=True):
                state = dict(STOPPED)
                del state[field]
                self.set_state(state)
                self.assertIsNone(self.read())
            for value in values:
                with self.subTest(field=field, value=value):
                    self.set_state(dict(STOPPED, **{field: value}))
                    self.assertIsNone(self.read())

    def test_invalid_http_and_json(self):
        repeated_epoch = json.dumps(STOPPED).encode()[:-1] + b', "epoch": 1}'
        for body in (b'[]', repeated_epoch, b'{"epoch":NaN}', b'\xff'):
            with self.subTest(body=body):
                self.response = Response(body)
                self.assertIsNone(self.read())
        self.set_state(STOPPED)
        self.response.status = 302
        self.assertIsNone(self.read())
        self.response.status = 200
        self.response.length = 4097
        self.assertIsNone(self.read())
        self.response.length = len(self.response.body) + 1
        self.assertIsNone(self.read())

    def test_transport_and_trust_failure(self):
        for error in (TimeoutError, ssl.SSLCertVerificationError, http.client.HTTPException,
                      stopped_state.WatchdogUnavailable):
            with self.subTest(error=error):
                self.transport.side_effect = error
                self.assertIsNone(self.read())
        self.transport.reset_mock()
        self.trust.side_effect = OSError
        self.assertIsNone(self.read())
        self.transport.assert_not_called()

    def test_certificate_must_be_a_regular_file(self):
        self.is_file.return_value = False
        self.assertIsNone(self.read())
        self.trust.assert_not_called()
        self.transport.assert_not_called()

    def test_expires_during_trust_setup_or_decoding(self):
        with patch(f'{stopped_state.__name__}.time.monotonic', side_effect=(0, .27)):
            self.assertIsNone(self.read())
        self.transport.assert_not_called()
        with patch(f'{stopped_state.__name__}.time.monotonic', side_effect=(0, .01, .27)):
            self.assertIsNone(self.read())
        self.transport.assert_called_once()
