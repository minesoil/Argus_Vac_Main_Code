"""Offline tests for the optional stationary sweep timing observer."""

from contextlib import ExitStack, contextmanager
from functools import partial
import socket
import unittest
from unittest.mock import patch

from argus_avoidance.v33 import stationary_shadow as launcher, sweep_shadow as shadow
from tests.test_shared_stationary import CERTIFICATE, ENDPOINT, PROFILE, packet
from tests.test_sweep_shadow import Clock, matched


class TimingTests(unittest.TestCase):
    def test_deadline_caps_first_and_last_socket_requests(self):
        for limit, expected in ((1.02, [1.02]), (1.22, [1.15, 1.22, 1.22]),
                                (8., [1.15, 1.16])):
            with self.subTest(limit=limit):
                clock = Clock()
                deadlines = []

                def fetch(deadline):
                    deadlines.append(deadline)
                    return b''

                report = shadow.observe(fetch, attempts=12, seconds=.16 if limit == 8. else 3.,
                                        clock=clock, wait=clock.wait, acquisition_deadline=limit)
                self.assertEqual(len(deadlines), len(expected))
                for actual, want in zip(deadlines, expected):
                    self.assertAlmostEqual(actual, want)
                self.assertEqual(report['termination'], 'time_limit')

    def test_expired_or_invalid_deadline_never_reads_socket(self):
        for limit, reason in ((1., 'time_limit'), (-1., 'time_limit'),
                              (True, 'invalid_acquisition_deadline'),
                              (float('inf'), 'invalid_acquisition_deadline'),
                              (float('nan'), 'invalid_acquisition_deadline')):
            with self.subTest(reason=reason):
                def fetch(_):
                    self.fail('Unexpected acquisition')

                report = shadow.observe(fetch, attempts=12, seconds=3., clock=Clock(),
                                        acquisition_deadline=limit)
                self.assertEqual(report['termination'], reason)
                self.assertNotIn('attempts', report['counts'])

    def test_window_preserves_callable_contract(self):
        accepted = []
        window = launcher.ObservationWindow(lambda *row: accepted.append(row), 2.)
        window(1, .88, .98)
        self.assertEqual(accepted, [(1, .88, .98)])
        self.assertEqual(window.deadline, 2.)

    def test_hook_reports_only_fresh_stationary_acceptances(self):
        for mode, termination, notifies in (
                ('accepted', 'acquisition_limit', True),
                ('hold', 'acquisition_limit', False),
                ('moved', 'stationary_pose_change', False),
                ('stale', 'stale_after_navigation', False),
                ('cancelled', 'cancelled', False),
                ('failed', 'unavailable', False),
                ('generic', 'acquisition_limit', False)):
            with self.subTest(mode=mode):
                clock = Clock()
                accepted = []
                stopped = False

                def tick(*args, **kwargs):
                    nonlocal stopped
                    if mode == 'stale':
                        clock.wait(.30)
                    if mode == 'cancelled':
                        stopped = True
                    if mode == 'hold':
                        return dict(matched(), state='HOLD', reason='low_overlap', accepted=False)
                    return matched(pose=(.01 if mode == 'moved' else 0., 0., 0.))

                with patch.object(shadow.Navigation, 'tick', side_effect=tick):
                    report = shadow.observe(
                        lambda _: b'' if mode == 'failed' else packet(clock, 1),
                        attempts=1, seconds=3., clock=clock, wait=clock.wait,
                        cancelled=lambda: stopped, require_stationary=mode != 'generic',
                        stop_on_failure=True, on_accepted=lambda *sample: accepted.append(sample))
                self.assertEqual(accepted, [(1, .88, .98)] if notifies else [])
                self.assertEqual(report['termination'], termination)
                self.assertFalse(report['drive_enabled'])

    def test_scope_brackets_observation_and_final_checks_still_run(self):
        for deadline in (None, 1.12):
            with self.subTest(deadline=deadline):
                self.check_scope_brackets_observation(deadline)

    def check_scope_brackets_observation(self, acquisition_deadline):
        events = []
        clock = Clock()
        deadlines = []

        @contextmanager
        def scope():
            events.append('enter')
            try:
                def accepted(*row):
                    events.append(row)

                if acquisition_deadline is None:
                    yield accepted
                else:
                    yield launcher.ObservationWindow(accepted, acquisition_deadline)
            finally:
                events.append('exit')

        def read(_, deadline, *, expected_pid):
            self.assertEqual(expected_pid, 17)
            self.assertLessEqual(deadline, clock() + shadow.REQUEST_SECONDS)
            deadlines.append(deadline)
            events.append('read')
            return packet(clock, 1) if events.count('read') == 1 else b''

        def epoch(_):
            events.append('epoch')
            return 0 if events.count('epoch') == 1 else 1

        def identity(*_):
            events.append('identity')
            return (1, 2, 3, 4)

        def pid():
            events.append('pid')
            return 17

        with ExitStack() as stack:
            for name, func in (
                    ('manual_service_pid', pid), ('endpoint_identity', identity),
                    ('read_stopped_epoch', epoch), ('read_record', read)):
                stack.enter_context(patch.object(launcher, name, side_effect=func))
            stack.enter_context(patch.object(launcher.os, 'geteuid', return_value=1000, create=True))
            stack.enter_context(patch.object(socket, 'AF_UNIX', 1, create=True))
            stack.enter_context(patch.object(socket, 'SO_PEERCRED', 17, create=True))
            stack.enter_context(patch.object(launcher, 'observe', partial(shadow.observe, clock=clock)))
            stack.enter_context(patch.object(launcher.time, 'monotonic', clock))
            stack.enter_context(patch.object(launcher.time, 'sleep', clock.wait))
            stack.enter_context(patch.object(shadow.Navigation, 'tick',
                                             return_value=matched(pose=(0., 0., 0.))))
            result = launcher.run_manual_socket(
                ENDPOINT, PROFILE, True, lambda: False, manual_cert=CERTIFICATE,
                observation_scope=scope)
        self.assertEqual(events, [
            'pid', 'identity', 'epoch', 'enter', 'read', (1, .88, .98), 'read', 'exit',
            'epoch', 'pid', 'identity',
        ])
        self.assertEqual(result['reason'], 'controller_session_changed')
        self.assertFalse(result['same_stopped_session'])
        self.assertEqual(result['counts']['accepted_observations'], 1)
        self.assertEqual(result['termination'], 'unavailable')
        if acquisition_deadline is not None:
            self.assertEqual(deadlines, [acquisition_deadline, acquisition_deadline])
