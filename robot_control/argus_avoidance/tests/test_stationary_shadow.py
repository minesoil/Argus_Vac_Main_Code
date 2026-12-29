"""Stationary launcher tests without a real serial connection."""

from dataclasses import replace
import json
import math
import os
from pathlib import Path
import socket
from subprocess import CompletedProcess, TimeoutExpired
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from argus_avoidance.v33 import stationary_shadow as shadow
from argus_avoidance.v33.sweep_export import encode_latest
from argus_avoidance.rooms_v2 import ROOMS, Sensor


class StationaryShadowTests(unittest.TestCase):
    def setUp(self):
        for target, name in ((shadow, 'C1Reader'), (shadow.subprocess, 'run')):
            guard = patch.object(target, name, side_effect=AssertionError('Live operation in test'))
            guard.start()
            self.addCleanup(guard.stop)

    def test_precheck_never_constructs_reader_or_export(self):
        with patch.object(shadow, 'read_pose', return_value=(7.5, .08, 0)), \
                patch.object(shadow, 'services_inactive', return_value=True), \
                patch.object(shadow, 'C1Reader') as reader, \
                patch.object(shadow, 'SweepExport') as export:
            for confirmed in (False, 1, 'yes'):
                self.assertEqual(shadow.run(Path('profile.json'), confirmed=confirmed),
                                 shadow.hold('precheck_only'))
        reader.assert_not_called()
        export.assert_not_called()

    def test_precheck_fails_closed_for_both_services(self):
        inactive = 'LoadState=loaded\nActiveState=inactive\n'
        with patch.object(shadow, 'read_pose', return_value=(0, 0, 0)), \
                patch.object(shadow, 'C1Reader') as reader, \
                patch.object(shadow.subprocess, 'run') as command:
            for invalid in ('LoadState=not-found\nActiveState=inactive\n',
                            'LoadState=loaded\nActiveState=active\n',
                            'ActiveState=inactive\n', inactive + inactive):
                with self.subTest(output=invalid):
                    command.side_effect = [CompletedProcess([], 0, inactive),
                                           CompletedProcess([], 0, invalid)]
                    report = shadow.run(Path('profile.json'), confirmed=True)
                    self.assertEqual(report, shadow.hold('services_not_verified_inactive'))
            command.side_effect = TimeoutExpired('systemctl', 2)
            self.assertEqual(shadow.run(Path('profile.json')),
                             shadow.hold('services_not_verified_inactive'))
            self.assertEqual(command.call_args.args[0][:2], ['systemctl', 'show'])
        reader.assert_not_called()

    @unittest.skipUnless(hasattr(os, 'O_PATH'), 'Linux descriptor checks required')
    def test_profile_requires_private_file_exact_port_and_finite_pose(self):
        data = dict(lidar=shadow.C1_PORT, front_deg=7.5, sensor_x=.08, sensor_y=0)
        with TemporaryDirectory() as directory:
            path = Path(directory) / 'profile.json'
            path.write_text(json.dumps(data), encoding='utf-8')
            path.chmod(0o600)
            self.assertEqual(shadow.read_pose(path), (7.5, .08, 0))
            for updates in (dict(lidar='Mega'), dict(front_deg=181), dict(sensor_x=float('nan')),
                            dict(sensor_y=True), dict(sensor_y=shadow.MAP_HALF_EXTENT + 1)):
                with self.subTest(updates=updates):
                    path.write_text(json.dumps(dict(data, **updates)), encoding='utf-8')
                    self.assertEqual(shadow.run(path, confirmed=True),
                                     shadow.hold('invalid_private_profile'))
            path.write_text(json.dumps(data), encoding='utf-8')
            path.chmod(0o644)
            self.assertEqual(shadow.run(path, confirmed=True), shadow.hold('invalid_private_profile'))
            path.chmod(0o600)
            for text in ('[' * 2000, ' ' * (shadow.MAX_PROFILE_BYTES + 1)):
                path.write_text(text, encoding='utf-8')
                self.assertEqual(shadow.run(path, confirmed=True),
                                 shadow.hold('invalid_private_profile'))

    def test_nonregular_profile_never_opens_for_read(self):
        with patch.object(shadow.os, 'O_PATH', 0x200000, create=True), \
                patch.object(shadow.os, 'O_NOFOLLOW', 0x20000, create=True), \
                patch.object(shadow.os, 'geteuid', return_value=1000, create=True), \
                patch.object(shadow.os, 'open', return_value=42) as pin, \
                patch.object(shadow.os, 'fstat', return_value=SimpleNamespace(st_mode=0o20600)), \
                patch.object(shadow.os, 'close') as close, \
                patch('builtins.open') as read:
            with self.assertRaises(ValueError):
                shadow.read_pose(Path('profile.json'))
        pin.assert_called_once_with(Path('profile.json'), 0x220000)
        read.assert_not_called()
        close.assert_called_once_with(42)

    def fake_reader(self, latest=None):
        reader = Mock(latest=latest, error=None, port=SimpleNamespace(exclusive=False))
        reader.thread.is_alive.return_value = True
        return reader

    def run_fixture(self, **options):
        with (patch.object(shadow, 'read_pose', return_value=(7.5, .08, 0.)),
              patch.object(socket, 'SO_PEERCRED', getattr(socket, 'SO_PEERCRED', 17), create=True)):
            return shadow.run(Path('fixture.json'), confirmed=True, **options)

    def test_first_sweep_timeout_closes_reader_without_exporting(self):
        reader = self.fake_reader()
        with patch.object(shadow, 'C1Reader', return_value=reader), \
                patch.object(shadow, 'services_inactive', return_value=True), \
                patch.object(shadow.time, 'monotonic', side_effect=(0., 3.)), \
                patch.object(shadow, 'SweepExport') as export:
            report = self.run_fixture()
        self.assertEqual(report, shadow.hold('first_sweep_timeout'))
        self.assertTrue(reader.port.exclusive)
        reader.close.assert_called_once()
        export.assert_not_called()

    def test_slow_scanner_waits_for_an_actual_new_sweep_within_budget(self):
        old, fresh = object(), object()
        reader = self.fake_reader(latest=old)
        with (patch.object(shadow.time, 'monotonic', side_effect=[1., 1.001, 1.003]),
              patch.object(shadow.time, 'sleep', side_effect=lambda _: setattr(reader, 'latest', fresh))):
            self.assertIs(shadow.next_sweep(reader, old, 1.15, lambda: False), fresh)
            self.assertIs(shadow.next_sweep(reader, fresh, 1.15, lambda: True), None)
            with self.assertRaises(TimeoutError):
                shadow.next_sweep(reader, fresh, 1.003, lambda: False)

    def test_frozen_cache_cannot_extend_the_original_request_deadline(self):
        reader = self.fake_reader(latest=object())
        with (patch.object(shadow.time, 'monotonic', side_effect=[1.149, 1.15]),
              patch.object(shadow.time, 'sleep') as wait):
            with self.assertRaises(TimeoutError):
                shadow.next_sweep(reader, reader.latest, 1.15, lambda: False)
            self.assertAlmostEqual(wait.call_args.args[0], .001)

    def test_125ms_cadence_and_frozen_tail_with_100ms_polling(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 37, 0.)
        real_observe = shadow.observe
        x, y, yaw = room.start
        for last, shift, gap in ((12, 0., False), (11, 0., False),
                                 (12, .012, False), (12, 0., True)):
            frames = [sensor.sweep((x + (shift if i == 1 else 0.), y, yaw),
                                   i+1, 1. + i * .125) for i in range(12)]
            for index in range(1, len(frames)):
                previous_finish = frames[index - 1].finished
                started = math.nextafter(previous_finish, math.inf) if gap and index == 1 else previous_finish
                frames[index] = replace(frames[index], started=started)
            now = 1.
            reader = self.fake_reader(frames[0])

            def advance(delay):
                nonlocal now
                now += delay
                # Publication follows the scanner clock, independent of poll count.
                reader.latest = frames[min(last-1, int((now-1.) / .125))]

            def read(_path, deadline):
                self.assertLess(now, deadline)
                _, latest, pose = export.call_args.args
                return encode_latest(latest(), pose, 'a' * 32, now)

            def observe(fetch, **options):
                return real_observe(fetch, clock=lambda: now, wait=advance, **options)

            with (self.subTest(last=last, shift=shift, gap=gap),
                  patch.object(shadow, 'C1Reader', return_value=reader),
                  patch.object(shadow, 'services_inactive', return_value=True),
                  patch.object(shadow.time, 'monotonic', side_effect=lambda: now),
                  patch.object(shadow.time, 'sleep', side_effect=advance),
                  patch.object(shadow, 'SweepExport') as export,
                  patch.object(shadow, 'read_record', side_effect=read),
                  patch.object(shadow, 'observe', observe)):
                report = self.run_fixture()
                self.assertEqual(report['counts'].get('consecutive_registrations', 0),
                                 0 if shift or gap else last - 1)
                self.assertNotIn('duplicate', report['counts'])
                if gap:
                    self.assertEqual(report['reason'], 'timestamp_gap')
                    self.assertEqual(report['counts']['attempts'], 2)
                    self.assertEqual(report['counts']['navigation_matched'], 1)
                elif shift:
                    self.assertEqual(report['reason'], 'stationary_pose_change')
                    self.assertEqual(report['counts']['attempts'], 2)
                    self.assertEqual(report['stationary']['count'], 2)
                    self.assertGreater(report['stationary']['max_translation_mm'], 5.)
                elif last == 12:
                    self.assertEqual(report['reason'], 'stationary_observations')
                else:
                    self.assertEqual(report['reason'], 'partial_observations')
                    self.assertEqual(report['counts']['socket_timeout'], 1)

    def test_stationary_success_requires_complete_bounded_evidence(self):
        clean = dict(attempts=12, accepted_observations=12, navigation_matched=12,
                     localization_references=1, consecutive_registrations=11)
        report = shadow.hold('observer', termination='acquisition_limit', counts=clean)
        evidence = dict(count=12, max_translation_mm=5., max_rotation_deg=.5)
        self.assertEqual(shadow.observation_reason(dict(report, stationary=evidence)), 'stationary_observations')
        self.assertEqual(shadow.observation_reason(report), 'partial_observations')
        for invalid in (None, {}, [], dict(evidence, count=11), dict(evidence, count=True),
                        dict(evidence, count=12.), dict(evidence, max_translation_mm=5.001),
                        dict(evidence, max_translation_mm=10**500), dict(evidence, max_translation_mm=-.01),
                        dict(evidence, max_rotation_deg=.501), dict(evidence, max_rotation_deg=float('nan')),
                        dict(evidence, max_rotation_deg=float('inf')), dict(evidence, max_rotation_deg=False)):
            with self.subTest(invalid=invalid):
                self.assertEqual(shadow.observation_reason(dict(report, stationary=invalid)), 'partial_observations')

    def test_startup_health_failure_closes_reader_without_exporting(self):
        reader = self.fake_reader()
        reader.start.side_effect = OSError('C1 health fault')
        with patch.object(shadow, 'read_pose', return_value=(0, 0, 0)), \
                patch.object(shadow, 'services_inactive', return_value=True), \
                patch.object(socket, 'SO_PEERCRED', 17, create=True), \
                patch.object(shadow, 'C1Reader', return_value=reader), \
                patch.object(shadow, 'SweepExport') as export:
            self.assertEqual(shadow.run(Path('profile.json'), confirmed=True),
                             shadow.hold('sensor_or_socket_failure'))
        reader.close.assert_called_once()
        export.assert_not_called()

    def test_partial_or_failed_observations_never_pass_on_earlier_matches(self):
        clean = dict(attempts=12, accepted_observations=12, navigation_matched=12,
                     localization_references=1, consecutive_registrations=11)
        cases = (
            ('acquisition_limit', {}, False, 'partial_observations'),
            ('navigation_stopped', {'consecutive_registrations': 1}, False, 'navigation_stopped'),
            ('time_limit', clean, False, 'partial_observations'),
            ('cancelled', {'consecutive_registrations': 1}, True, 'c1_reader_error'),
        ) + tuple(('acquisition_limit', dict(clean, **{error: 1}), False, 'partial_observations')
                  for error in ('invalid_timing', 'missing_sectors', 'sequence_gap',
                                'stale_or_clock', 'unavailable', 'duplicate', 'socket_timeout'))
        for termination, counts, disconnected, reason in cases:
            with self.subTest(reason=reason):
                reader = self.fake_reader(latest=object())

                def observe(fetch, *, attempts, seconds, cancelled, require_stationary, require_contiguous):
                    self.assertEqual((attempts, seconds), (12, 3.))
                    self.assertIs(require_stationary, True)
                    self.assertIs(require_contiguous, True)
                    self.assertFalse(cancelled())
                    reader.thread.is_alive.return_value = not disconnected
                    self.assertEqual(cancelled(), disconnected)
                    return shadow.hold('observer', termination=termination, counts=counts)

                with patch.object(shadow, 'C1Reader', return_value=reader), \
                        patch.object(shadow, 'services_inactive', return_value=True), \
                        patch.object(shadow, 'SweepExport') as export, \
                        patch.object(shadow, 'observe', observe):
                    report = self.run_fixture()
                self.assertEqual(report['reason'], reason)
                self.assertFalse(report['drive_enabled'])
                export.return_value.close.assert_called_once()
                reader.close.assert_called_once()
                self.assertFalse(export.call_args.args[0].parent.exists())

    def test_service_change_after_open_or_after_sampling_fails(self):
        clean = dict(attempts=12, accepted_observations=12, navigation_matched=12,
                     localization_references=1, consecutive_registrations=11)
        for service_checks in ((True, False), (True, True, False)):
            reader = self.fake_reader(latest=object())
            with patch.object(shadow, 'C1Reader', return_value=reader), \
                    patch.object(shadow, 'services_inactive', side_effect=service_checks) as check, \
                    patch.object(shadow, 'SweepExport') as export, \
                    patch.object(shadow, 'observe', return_value=shadow.hold(
                        'observer', termination='acquisition_limit', counts=clean)) as observe:
                report = self.run_fixture()
            self.assertEqual(report['reason'], 'services_not_verified_inactive')
            self.assertEqual(check.call_count, len(service_checks))
            self.assertEqual(observe.called, len(service_checks) == 3)
            if observe.called:
                export.return_value.close.assert_called_once()
            else:
                export.assert_not_called()
            reader.close.assert_called_once()

    def test_cancellation_during_final_service_check_or_reader_cleanup(self):
        for cancel_at in ('service check', 'reader close'):
            with self.subTest(cancel_at=cancel_at):
                cancelled = False
                checks = 0
                reader = self.fake_reader(latest=object())

                def close():
                    nonlocal cancelled
                    cancelled = cancelled or cancel_at == 'reader close'

                def services_inactive():
                    nonlocal cancelled, checks
                    checks += 1
                    if checks == 3 and cancel_at == 'service check':
                        cancelled = True
                    return True

                reader.close.side_effect = close
                with (patch.object(shadow, 'C1Reader', return_value=reader),
                      patch.object(shadow, 'services_inactive', side_effect=services_inactive),
                      patch.object(shadow, 'SweepExport'),
                      patch.object(shadow, 'observe', return_value=shadow.hold(
                          'observer', termination='acquisition_limit', counts={}))):
                    result = self.run_fixture(cancelled=lambda: cancelled)
                self.assertEqual(result, shadow.hold('cancelled'))
                self.assertEqual(checks, 3)
                reader.close.assert_called_once()

    @unittest.skipUnless(hasattr(socket, 'SO_PEERCRED'), 'Linux private Unix sockets required')
    def test_fake_reader_sweeps_reach_observer_over_real_socket(self):
        from tools.rehearse_sweep_socket import SyntheticCache

        cache = SyntheticCache('baseline')
        reader = self.fake_reader()

        def acquire():
            cache.acquire()
            reader.latest = (cache.latest if reader.latest is None else
                             replace(cache.latest, started=reader.latest.finished))

        reader.start.side_effect = acquire
        original_observe = shadow.observe

        def observe(fetch, **options):
            return original_observe(fetch, wait=lambda _delay: acquire(), **options)

        with patch.object(shadow, 'C1Reader', return_value=reader), \
                patch.object(shadow, 'services_inactive', return_value=True), \
                patch.object(shadow, 'observe', observe), \
                patch.object(shadow, 'SweepExport', wraps=shadow.SweepExport) as export:
            report = self.run_fixture()
        self.assertEqual(report['reason'], 'stationary_observations', report)
        self.assertEqual(report['counts']['consecutive_registrations'], 11)
        self.assertGreater(report['timing']['max_sweep_ms'], 0)
        self.assertEqual(report['timing']['min_nodes'], 360)
        self.assertFalse(report['drive_enabled'])
        self.assertFalse(export.call_args.args[0].parent.exists())
        reader.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
