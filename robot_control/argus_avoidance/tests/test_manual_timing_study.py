"""Offline ManualControl admission and lease checks with a simulated clock."""

import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from argus_avoidance.v33.manual import ManualControl
from tests.test_manual33 import FakeMotor


FAKE_SESSION = 'offline-test-session'


class ManualTimingStudyTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.token = Mock(return_value=FAKE_SESSION)
        patcher = patch('argus_avoidance.v33.manual.secrets',
                        SimpleNamespace(randbits=lambda _bits: 17, token_hex=self.token))
        patcher.start()
        self.addCleanup(patcher.stop)

    def make_control(self):
        motor = FakeMotor()
        return motor, ManualControl(motor, clock=lambda: self.now)

    def test_admission_one_microsecond_either_side_of_age_limit(self):
        for origin in (1., 1000., 1_000_000.):
            for age_us, admitted in ((99_999, True), (100_001, False)):
                with self.subTest(origin=origin, age_us=age_us):
                    self.now = origin
                    motor, control = self.make_control()
                    args = ('/manual/arm', {'epoch': control.epoch}, self.now - age_us / 1e6)
                    with patch.object(motor, 'arm', wraps=motor.arm) as arm:
                        if admitted:
                            self.assertEqual(control.request(*args)['session'], FAKE_SESSION)
                            arm.assert_called_once_with()
                        else:
                            with self.assertRaises(PermissionError):
                                control.request(*args)
                            arm.assert_not_called()

    def test_nonfinite_and_future_receipts_cannot_arm(self):
        for received in (math.nan, math.inf, -math.inf, self.now + .000001):
            with self.subTest(received=received):
                motor, control = self.make_control()
                with patch.object(motor, 'arm', wraps=motor.arm) as arm:
                    with self.assertRaises(PermissionError):
                        control.request('/manual/arm', {'epoch': control.epoch}, received)
                    arm.assert_not_called()
                self.assertIsNone(control.session)

    def test_stop_bypasses_age_that_rejects_an_ordinary_request(self):
        motor, control = self.make_control()
        stale = self.now - .101
        with patch.object(motor, 'arm', wraps=motor.arm) as arm:
            with self.assertRaises(PermissionError):
                control.request('/manual/arm', {'epoch': control.epoch}, stale)
            arm.assert_not_called()
        control.request('/manual/arm', {'epoch': control.epoch}, self.now)
        self.assertIsNotNone(control.session)
        with patch.object(motor, 'stop', wraps=motor.stop) as stop:
            state = control.request('/stop', {}, stale)
            stop.assert_called_once_with()
        self.assertTrue(state['stop_confirmed'])
        self.assertIsNone(control.session)
        self.assertEqual(motor.drives, [])

    def delayed_token(self, _size):
        # Model a delay after the fake arm exchange and its first clock check.
        self.now += .350001
        return FAKE_SESSION

    def test_grant_delayed_past_lease_cannot_authorize_the_next_operation(self):
        self.token.side_effect = self.delayed_token
        for attempt_neutral in (False, True):
            with self.subTest(attempt_neutral=attempt_neutral):
                self.now = 10.
                motor, control = self.make_control()
                session = None
                with patch.object(motor, 'arm', wraps=motor.arm) as arm:
                    try:
                        grant = control.request('/manual/arm', {'epoch': control.epoch}, self.now)
                        session = grant.get('session')
                    except PermissionError:
                        pass  # Rejecting the expired grant before returning it also works.
                    arm.assert_called_once_with()

                invalid_drive = AssertionError('Expired grant reached fake drive')
                with patch.object(motor, 'drive', side_effect=invalid_drive) as drive:
                    if attempt_neutral and session is not None:
                        with self.assertRaises(PermissionError):
                            control.request('/drive', dict(session=session, seq=1, l=0, r=0), self.now)
                        self.assertIsNone(control.session)
                        self.assertEqual(motor.confirmed_stop, motor.identity)
                    state = control.state()
                    drive.assert_not_called()
                self.assertEqual(state['mode'], 'stopped')
                self.assertTrue(state['stop_confirmed'])
                self.assertIsNone(control.session)
                self.assertEqual(motor.drives, [])

    def test_expired_grant_latches_fault_when_cleanup_stop_is_unconfirmed(self):
        for outcome, error in (('unconfirmed', None), ('error', OSError('Fake Stop ACK lost'))):
            with self.subTest(cleanup=outcome):
                self.now = 10.
                motor, control = self.make_control()
                session = control.request('/manual/arm', {'epoch': control.epoch}, self.now)['session']
                self.assertEqual(session, FAKE_SESSION)
                self.now += .350001
                neutral = dict(session=session, seq=1, l=0, r=0)
                invalid_drive = AssertionError('Expired grant reached fake drive')
                with (patch.object(motor, 'drive', side_effect=invalid_drive) as drive,
                      patch.object(motor, 'stop', return_value=None, side_effect=error) as stop):
                    with self.assertRaises(OSError):
                        control.request('/drive', neutral, self.now)
                    self.assertIsNone(control.session)
                    self.assertTrue(control.fault)
                    with self.assertRaises(PermissionError):
                        control.request('/drive', neutral, self.now)
                    drive.assert_not_called()
                    stop.assert_called_once_with()
                    state = control.state()
                self.assertEqual(state['mode'], 'stopped')
                self.assertFalse(state['stop_confirmed'])
                self.assertFalse(state['drive_enabled'])
                self.assertEqual(state['available'], [])
