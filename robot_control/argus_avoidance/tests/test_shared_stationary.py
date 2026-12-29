"""Isolated manual33 sharing tests. No controller, scanner or service is opened."""

from dataclasses import replace
import io
import json
import os
from pathlib import Path
import socket
from subprocess import CompletedProcess, TimeoutExpired
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import MagicMock, patch

from argus_avoidance.v33 import stationary_shadow as launcher, sweep_shadow as observer
from argus_avoidance.v33.sweep_export import SweepExport
from tests.test_sweep_shadow import Clock, packet as generic_packet, matched
from tools.rehearse_sweep_socket import PROFILE, SyntheticCache


ENDPOINT = Path('/run/argus-manual33/c1.sock')
PROFILE_FILE = Path('private.json')
CERTIFICATE = Path('controller.crt')


def packet(clock, sequence, *, source_port=launcher.C1_PORT, **kwargs):
    row = json.loads(generic_packet(clock, sequence, **kwargs))
    row.update(format=observer.MANUAL_FORMAT, source_port=source_port)
    if 'age' not in kwargs:
        row['sweep'].update(started=.98 + (sequence - 2) * .1,
                            finished=.98 + (sequence - 1) * .1)
    return (json.dumps(row) + '\n').encode()


class SharedTests(unittest.TestCase):
    def setUp(self):
        def stub(target, name, *args, **kwargs):
            guard = patch.object(target, name, *args, **kwargs)
            self.addCleanup(guard.stop)
            return guard.start()

        for name in ('C1Reader', 'SweepExport', 'services_inactive'):
            stub(launcher, name, side_effect=AssertionError('Unexpected direct scanner path'))
        self.command = stub(launcher.subprocess, 'run', side_effect=AssertionError('Live operation'))
        self.epoch = stub(launcher, 'read_stopped_epoch',
                          side_effect=AssertionError('Unexpected controller evidence read'))
        self.pose = stub(launcher, 'read_pose', return_value=PROFILE)
        self.identity = stub(launcher, 'endpoint_identity', return_value=(1, 2, 3, 4))
        stub(os, 'geteuid', return_value=1000, create=True)
        stub(socket, 'SO_PEERCRED', 17, create=True)
        stub(socket, 'AF_UNIX', getattr(socket, 'AF_UNIX', 1), create=True)

    def test_load_and_active_checks_reject_ambiguous_state(self):
        active = 'MainPID=17\nActiveState=active\nLoadState=loaded\n'
        inactive = 'LoadState=loaded\nActiveState=inactive\n'
        def result(s):
            return CompletedProcess([], 0, s)
        self.command.side_effect = [result(active), result(inactive)]
        self.assertEqual(launcher.manual_service_pid(), 17)
        for call, service in zip(self.command.call_args_list, launcher.SERVICES):
            self.assertEqual(call.args[0][:2], ['systemctl', 'show'])
            self.assertEqual(call.args[0][-1], service)
            self.assertTrue(call.kwargs['check'])
        for wrong in ('', '0', '17.0', '1 7', '-17', '2147483648', '17\nMainPID=17'):
            self.command.side_effect = [result(active.replace('17', wrong)), result(inactive)]
            self.assertIsNone(launcher.manual_service_pid())
        for manual, bridge in [(inactive, inactive), (active, active),
                               (active, inactive.replace('inactive', 'activating')),
                               (active.replace('loaded', 'not-found'), inactive),
                               (active, inactive + 'MainPID=0\n')]:
            self.command.side_effect = [result(manual), result(bridge)]
            self.assertIsNone(launcher.manual_service_pid())
        self.command.side_effect = TimeoutExpired('systemctl', 2)
        self.assertIsNone(launcher.manual_service_pid())

    def test_cli_default_precheck_does_not_connect(self):
        argv = ['stationary_shadow', '--profile', str(PROFILE_FILE), '--manual-socket', str(ENDPOINT)]
        with (patch.object(launcher, 'manual_service_pid', return_value=17),
              patch.object(launcher, 'read_record') as read, patch.object(sys, 'argv', argv),
              patch.object(sys, 'stdout', new_callable=io.StringIO) as output):
            self.assertEqual(launcher.main(), 0)
            self.assertEqual(json.loads(output.getvalue()), launcher.hold('precheck_only'))
            self.identity.assert_called_once_with(ENDPOINT, 1000)
            for value in (1, 'yes', None):
                self.assertEqual(self.shared(value), launcher.hold('precheck_only'))
            read.assert_not_called()

    def shared(self, read_cache=True, **opts):
        return launcher.run(PROFILE_FILE, manual_socket=ENDPOINT, read_cache=read_cache, **opts)

    def test_mixed_source_options_are_rejected_before_any_io(self):
        with patch.object(launcher, 'read_record') as read:
            for opts in (dict(read_cache=True), dict(manual_socket=ENDPOINT, confirmed=True)):
                self.assertEqual(launcher.run(PROFILE_FILE, **opts),
                                 launcher.hold('incompatible_source_options'))
            self.pose.assert_not_called()
            read.assert_not_called()

    def test_refusals_never_fall_back_to_the_scanner(self):
        with (patch.object(launcher, 'manual_service_pid', return_value=None) as pid,
              patch.object(launcher, 'read_record') as read):
            self.assertEqual(self.shared(), launcher.hold('services_not_verified_manual_socket'))
            pid.return_value = 17
            self.assertEqual(self.shared(cancelled=lambda: True), launcher.hold('cancelled'))
            self.identity.side_effect = FileNotFoundError
            self.assertEqual(self.shared(), launcher.hold('invalid_endpoint'))
            self.pose.side_effect = ValueError
            self.assertEqual(self.shared(), launcher.hold('invalid_private_profile'))
            read.assert_not_called()

    def test_same_user_wrong_service_never_receives_data(self):
        client = MagicMock()
        client.__enter__.return_value = client
        client.getsockopt.return_value = observer.PEER.pack(99, 1000, 1000)
        with (patch.object(socket, 'socket', return_value=client),
              patch.object(observer, 'endpoint_identity', return_value=(1, 2, 3, 4)),
              patch.object(launcher, 'manual_service_pid', return_value=17)):
            self.assertEqual(self.shared()['reason'], 'invalid_endpoint')
        client.recv.assert_not_called()
        client.send.assert_not_called()
        client.sendall.assert_not_called()

    def observe(self, source, *, pids=(17, 17), cancel=lambda: False, poses=None,
                wait_overrun=0., navigation_seconds=0., **options):
        clock = Clock()
        def wait(delay):
            clock.wait(delay + wait_overrun)
        def read(path, deadline, *, expected_pid):
            self.assertEqual((path, expected_pid), (ENDPOINT, 17))
            if deadline <= clock():
                raise TimeoutError
            return source(clock)
        def observe(*args, **opts):
            opts.setdefault('wait', wait)
            return observer.observe(*args, clock=clock, **opts)
        with (patch.object(launcher, 'manual_service_pid', side_effect=pids),
              patch.object(launcher, 'read_record', side_effect=read),
              patch.object(launcher, 'observe', observe),
              patch.object(launcher.time, 'monotonic', clock), patch.object(launcher.time, 'sleep', wait),
              patch.object(observer, 'Navigation') as nav):
            nav.return_value.tick.return_value = matched(pose=(0., 0., 0.))
            if poses is not None:
                nav.return_value.tick.side_effect = [matched(pose=pose) for pose in poses]
            elif navigation_seconds:
                def tick(*args, **kwargs):
                    clock.wait(navigation_seconds)
                    return nav.return_value.tick.return_value
                nav.return_value.tick.side_effect = tick
            result = self.shared(cancelled=cancel, **options)
            for call in nav.return_value.tick.call_args_list:
                self.assertEqual(call.kwargs, {'measurement': None})
            self.assertEqual(result['status'], 'HOLD')
            self.assertIs(result['drive_enabled'], False)
            return result

    def test_aged_100ms_cache_polls_before_the_next_revolution_is_overwritten(self):
        calls = []
        first_finish = .902

        def fetch(clock, fault):
            sent = clock()
            index = int((sent - first_finish) / .1)
            finished = first_finish + index * .1
            sequence = index + 1 + (fault == 'sequence_gap' and index > 0)
            row = json.loads(packet(clock, sequence))
            row['sweep'].update(started=first_finish + (index - 1) * .1, finished=finished)
            clock.wait(.004)
            calls.append((sent, clock(), sequence))
            if fault == 'unavailable' and index > 0:
                return b''
            return (json.dumps(row) + '\n').encode()

        for reason, sequences in [('stationary_observations', list(range(1, 13))),
                                  ('sequence_gap', [1, 3]), ('unavailable', [1, 2])]:
            with self.subTest(reason=reason):
                calls.clear()
                result = self.observe(lambda clock: fetch(clock, reason), wait_overrun=.003,
                                      navigation_seconds=.008)
                self.assertEqual([sequence for _, _, sequence in calls], sequences, result)
                self.assertTrue(all(next_sent - received >= .04 for (_, received, _),
                                    (next_sent, _, _) in zip(calls, calls[1:])))
                self.assertAlmostEqual(calls[1][0] - calls[0][1], .043)
                self.assertEqual(result['reason'], reason)

    def test_aged_cache_with_delayed_receipt_keeps_original_poll_bound(self):
        calls = []
        receipts = []

        def fetch(clock):
            calls.append(clock())
            if len(calls) > 1:
                return b''
            row = json.loads(packet(clock, 1))
            row['sweep'].update(started=.802, finished=.902)
            clock.wait(.075)
            receipts.append(clock())
            return (json.dumps(row) + '\n').encode()

        result = self.observe(fetch)
        self.assertEqual(len(calls), 2)
        self.assertAlmostEqual(calls[1] - calls[0], .100)
        self.assertAlmostEqual(calls[1] - receipts[0], .025)
        self.assertEqual(result['reason'], 'unavailable')

    def test_125ms_cache_checks_boundary_between_adjacent_sequences(self):
        for hole in (0., .015):
            with self.subTest(hole=hole):
                calls = []
                def fetch(clock):
                    index = int((clock() - .97) / .125)
                    calls.append(clock())
                    row = json.loads(packet(clock, index + 1))
                    previous_finish = .97 + (index - 1) * .125
                    row['sweep'].update(started=previous_finish + hole,
                                        finished=.97 + index * .125)
                    return (json.dumps(row) + '\n').encode()

                result = self.observe(fetch)
                self.assertAlmostEqual(calls[1] - calls[0], .1)
                self.assertAlmostEqual(calls[1] - .97, .13)
                if hole:
                    self.assertEqual(len(calls), 2)
                    self.assertEqual(result['reason'], 'timestamp_gap')
                    self.assertEqual(result['counts']['navigation_matched'], 1)
                    self.assertEqual(result['timing']['max_sweep_ms'], 110.)
                else:
                    self.assertGreater(len(calls), 12)
                    self.assertEqual(result['reason'], 'stationary_observations')
                    self.assertEqual(result['counts']['consecutive_registrations'], 11)
                    self.assertEqual(result['timing']['max_sweep_ms'], 125.)

    def test_cache_rejects_unpublished_revolution_with_adjacent_sequences(self):
        intervals = iter(((.802, .902), (1.002, 1.102)))
        sequences = iter((1, 2))

        def fetch(clock):
            started, finished = next(intervals)
            clock.wait(max(0., finished - clock()))
            row = json.loads(packet(clock, next(sequences)))
            row['sweep'].update(started=started, finished=finished)
            return (json.dumps(row) + '\n').encode()

        result = self.observe(fetch)
        self.assertEqual(result['reason'], 'timestamp_gap')
        self.assertEqual(result['counts']['attempts'], 2)
        self.assertEqual(result['counts']['navigation_matched'], 1)

    def test_manual_cache_pose_breach_terminates_before_return_to_origin(self):
        sequences = iter(range(1, 13))
        poses = [(0., 0., 0.), (.004, .004, 0.)] + [(0., 0., 0.)] * 10
        result = self.observe(lambda c: packet(c, next(sequences)), poses=poses)
        self.assertEqual(result['reason'], 'stationary_pose_change')
        self.assertEqual(result['counts']['attempts'], 2)
        self.assertEqual(result['counts']['navigation_matched'], 1)
        self.assertNotIn('consecutive_registrations', result['counts'])
        self.assertEqual(result['stationary']['count'], 2)
        self.assertGreater(result['stationary']['max_translation_mm'], 5.)

    def test_clean_counts_invalidated_by_restart_bridge_or_socket_replacement(self):
        def fresh():
            numbers = iter(range(1, 13))
            return lambda c: packet(c, next(numbers))
        for pid, reason in [(18, 'manual_service_restarted'), (None, 'services_not_verified_manual_socket')]:
            result = self.observe(fresh(), pids=(17, pid))
            self.assertEqual(result['counts']['consecutive_registrations'], 11)
            self.assertEqual(result['reason'], reason)
        self.identity.side_effect = [(1, 2, 3, 4), (1, 2, 3, 5)]
        self.assertEqual(self.observe(fresh())['reason'], 'invalid_endpoint')

    def test_certificate_option_rejects_invalid_combinations_before_io(self):
        for options in (
            dict(manual_cert=CERTIFICATE),
            dict(manual_cert=CERTIFICATE, manual_socket=ENDPOINT),
            dict(manual_cert=CERTIFICATE, manual_socket=ENDPOINT, read_cache=1),
            dict(manual_cert=CERTIFICATE, manual_socket=ENDPOINT, read_cache=True, confirmed=True),
        ):
            with self.subTest(options=options):
                self.assertEqual(launcher.run(PROFILE_FILE, **options)['reason'],
                                 'incompatible_source_options')
        for options in ([], ['--manual-socket', str(ENDPOINT)]):
            argv = ['stationary_shadow', '--profile', str(PROFILE_FILE),
                    '--manual-cert', str(CERTIFICATE), *options]
            with (patch.object(sys, 'argv', argv),
                  patch.object(sys, 'stderr', new_callable=io.StringIO) as output,
                  self.assertRaises(SystemExit)):
                launcher.main()
            self.assertIn('--manual-cert requires --manual-socket and --read-cache', output.getvalue())
        self.pose.assert_not_called()
        self.epoch.assert_not_called()

    def test_unverified_initial_controller_never_samples_cache(self):
        self.epoch.side_effect = None
        self.epoch.return_value = None
        with (patch.object(launcher, 'manual_service_pid', return_value=17),
              patch.object(launcher, 'read_record') as read):
            self.assertEqual(self.shared(manual_cert=CERTIFICATE),
                             launcher.hold('controller_stop_unverified', same_stopped_session=False))
        self.epoch.assert_called_once_with(CERTIFICATE)
        read.assert_not_called()

    def test_verified_stopped_epoch_brackets_sampling_and_keeps_counts(self):
        for end, reason in [(0, 'stationary_observations'), (None, 'controller_stop_unverified'),
                            (1, 'controller_session_changed')]:
            with self.subTest(end=end):
                self.epoch.reset_mock(side_effect=True)
                self.epoch.side_effect = [0, end]
                sequences = iter(range(1, 13))

                def fetch(clock):
                    self.assertEqual(self.epoch.call_count, 1)
                    return packet(clock, next(sequences))

                result = self.observe(fetch, manual_cert=CERTIFICATE)
                self.assertEqual(result['reason'], reason)
                self.assertEqual(result['termination'], 'acquisition_limit')
                self.assertEqual(result['counts']['navigation_matched'], 12)
                self.assertIs(result['same_stopped_session'], end == 0)
                self.assertTrue(all(call.args == (CERTIFICATE,) for call in self.epoch.call_args_list))
                self.assertEqual(self.epoch.call_count, 2)
                self.assertNotIn('epoch', result)

    def test_matching_epoch_does_not_upgrade_terminated_sampling(self):
        self.epoch.side_effect = [0, 0]
        result = self.observe(lambda _: b'', manual_cert=CERTIFICATE)
        self.assertEqual(result['reason'], 'unavailable')
        self.assertEqual(result['counts']['attempts'], 1)
        self.assertIs(result['same_stopped_session'], True)

    def test_cancellation_preempts_epoch_and_no_second_read_after_cancellation(self):
        cancelled = False

        def fetch(clock):
            nonlocal cancelled
            cancelled = True
            return packet(clock, 1)

        self.epoch.side_effect = [0]
        result = self.observe(fetch, cancel=lambda: cancelled, manual_cert=CERTIFICATE)
        self.assertEqual(result['reason'], 'cancelled')
        self.assertIn('counts', result)
        self.assertIs(result['same_stopped_session'], False)
        self.epoch.assert_called_once_with(CERTIFICATE)

    def test_service_and_endpoint_failures_take_precedence_over_changed_epoch(self):
        for end_pid, changed_endpoint, reason in (
            (18, False, 'manual_service_restarted'),
            (None, False, 'services_not_verified_manual_socket'),
            (17, True, 'invalid_endpoint'),
        ):
            with self.subTest(reason=reason):
                self.identity.side_effect = [(1, 2, 3, 4), (1, 2, 3, 5)] if changed_endpoint else None
                self.epoch.side_effect = [0, 1]
                numbers = iter(range(1, 13))
                result = self.observe(lambda c: packet(c, next(numbers)), pids=(17, end_pid),
                                      manual_cert=CERTIFICATE)
                self.assertEqual(result['reason'], reason)
                self.assertEqual(result['counts']['navigation_matched'], 12)
                self.assertIs(result['same_stopped_session'], False)

    def test_cli_passes_certificate_to_manual_cache_run(self):
        argv = ['stationary_shadow', '--profile', str(PROFILE_FILE), '--manual-socket', str(ENDPOINT),
                '--read-cache', '--manual-cert', str(CERTIFICATE)]
        with (patch.object(sys, 'argv', argv),
              patch.object(sys, 'stdout', new_callable=io.StringIO),
              patch.object(launcher, 'run', return_value=launcher.hold('stationary_observations')) as run):
            self.assertEqual(launcher.main(), 0)
        self.assertEqual(run.call_args.args, (PROFILE_FILE, False))
        self.assertEqual(run.call_args.kwargs['manual_socket'], ENDPOINT)
        self.assertIs(run.call_args.kwargs['read_cache'], True)
        self.assertEqual(run.call_args.kwargs['manual_cert'], CERTIFICATE)

    def test_sampling_identity_failure_preempts_epoch_evidence(self):
        for reason, second in (
            ('profile_changed', lambda c: packet(c, 2, pose=[0., 0., 0.])),
            ('generation_changed', lambda c: packet(c, 2, generation='b' * 32)),
        ):
            with self.subTest(reason=reason):
                self.epoch.side_effect = [0, 0]
                observations = iter([lambda c: packet(c, 1), second])
                result = self.observe(lambda c: next(observations)(c), manual_cert=CERTIFICATE)
                self.assertEqual(result['reason'], reason)
                self.assertIs(result['same_stopped_session'], False)

    def test_cancellation_during_final_endpoint_check_overrides_both_manual_modes(self):
        for options in ({}, dict(manual_cert=CERTIFICATE)):
            with self.subTest(options=options):
                cancelled = False
                calls = 0
                self.epoch.side_effect = [0, 0] if options else AssertionError('Network access')

                def identity(*_):
                    nonlocal calls, cancelled
                    calls += 1
                    cancelled = calls == 2
                    return (1, 2, 3, 4)

                self.identity.side_effect = identity
                numbers = iter(range(1, 13))
                result = self.observe(lambda c: packet(c, next(numbers)), cancel=lambda: cancelled,
                                      **options)
                self.assertEqual(result['reason'], 'cancelled')
                self.assertEqual(result['counts']['navigation_matched'], 12)
                if options:
                    self.assertIs(result['same_stopped_session'], False)
                else:
                    self.assertNotIn('same_stopped_session', result)

    def test_cancelled_manual_session_skips_remaining_prechecks(self):
        for point in ('entry', 'pid', 'endpoint'):
            with self.subTest(point=point):
                self.identity.reset_mock()
                cancelled = point == 'entry'

                def pid():
                    nonlocal cancelled
                    cancelled = point == 'pid'
                    return None if cancelled else 17

                def identity(*_):
                    nonlocal cancelled
                    cancelled = True
                    raise FileNotFoundError

                self.identity.side_effect = identity
                with patch.object(launcher, 'manual_service_pid', side_effect=pid) as lookup:
                    result = self.shared(cancelled=lambda: cancelled)
                self.assertEqual(result['reason'], 'cancelled')
                self.assertEqual(lookup.call_count, int(point != 'entry'))
                self.assertEqual(self.identity.call_count, int(point == 'endpoint'))

    def test_cancelled_sampling_or_closing_get_skips_final_lookups(self):
        for point in ('sampling callback', 'sampling termination', 'closing get'):
            with self.subTest(point=point):
                self.identity.reset_mock()
                self.epoch.reset_mock()
                cancelled = False

                def observe(*_):
                    nonlocal cancelled
                    cancelled = point == 'sampling callback'
                    termination = 'cancelled' if point == 'sampling termination' else 'acquisition_limit'
                    return launcher.hold('observer', termination=termination, counts={'attempts': 3})

                def epoch(_):
                    nonlocal cancelled
                    if self.epoch.call_count == 2:
                        cancelled = True
                    return 0

                self.epoch.side_effect = epoch
                with (patch.object(launcher, 'manual_service_pid', return_value=17) as lookup,
                      patch.object(launcher, 'observe_manual_socket', side_effect=observe)):
                    result = self.shared(cancelled=lambda: cancelled, manual_cert=CERTIFICATE)
                self.assertEqual(result['reason'], 'cancelled')
                self.assertEqual(result['counts'], {'attempts': 3})
                self.assertIs(result['same_stopped_session'], False)
                self.assertEqual(self.epoch.call_count, 2 if point == 'closing get' else 1)
                lookup.assert_called_once()
                self.identity.assert_called_once()

    def test_never_skips_bad_or_inconsistent_data_to_find_a_match(self):
        for reason, bad in [
            ('profile_changed', lambda c: packet(c, 2, pose=[0., 0., 0.])),
            ('generation_changed', lambda c: packet(c, 2, generation='b' * 32)),
            ('invalid_packet', lambda c: b'broken\n'),
            ('invalid_packet', lambda c: generic_packet(c, 2)),
            ('invalid_packet', lambda c: packet(c, 2, source_port='other')),
            ('invalid_packet', lambda c: packet(c, 2, source_port=None)),
            ('unavailable', lambda c: b''),
            ('sequence_gap', lambda c: packet(c, 3, age=.08)),
            ('duplicate', lambda c: packet(c, 1, nodes=404)),
            ('incomplete', lambda c: packet(c, 2, age=.08, ranges=[None] + [2.] * 71)),
            ('stale_or_clock', lambda c: packet(c, 2, age=.4)),
        ]:
            with self.subTest(reason=reason):
                frames = iter([lambda c: packet(c, 1), bad])
                result = self.observe(lambda c: next(frames)(c))
                self.assertEqual(result['reason'], reason)
                self.assertEqual(result['counts']['attempts'], 2)
        result = self.observe(lambda c: packet(c, 1, pose=[0., 0., 0.]))
        self.assertEqual(result['reason'], 'profile_changed')
        self.assertFalse(result['timing'])

    def test_frozen_revolution_times_out_even_as_server_refreshes_timestamp(self):
        first = json.loads(packet(Clock(), 1, age=.04))
        def fetch(c):
            first['served_at'] = c()
            return (json.dumps(first) + '\n').encode()
        result = self.observe(fetch)
        self.assertEqual(result['reason'], 'socket_timeout')
        self.assertEqual(result['counts']['attempts'], 2)


@unittest.skipUnless(hasattr(socket, 'SO_PEERCRED') and hasattr(os, 'O_PATH'), 'Linux private socket')
class LocalServiceTest(unittest.TestCase):
    def test_cached_scans_cross_real_private_socket_and_pid_check(self):
        cache = SyntheticCache('baseline')
        cache.acquire()
        with TemporaryDirectory() as tmp:
            directory = Path(tmp).resolve()
            endpoint = directory / 'c1.sock'
            profile = directory / 'profile.json'
            profile.write_text(json.dumps(dict(lidar=launcher.C1_PORT, front_deg=PROFILE[0],
                                               sensor_x=PROFILE[1], sensor_y=PROFILE[2])))
            profile.chmod(0o600)
            export = SweepExport(endpoint, lambda: (cache.latest, 42), PROFILE, source_port=launcher.C1_PORT)
            export.start()
            try:
                with self.assertRaises(observer.InvalidEndpoint):
                    observer.read_record(endpoint, time.monotonic() + .5, expected_pid=os.getpid() + 1)
                def observe(*args, **opts):
                    def wait(delay):
                        previous_finish = cache.latest.finished
                        cache.wait_then_acquire(delay)
                        cache.latest = replace(cache.latest, started=previous_finish)
                    opts['wait'] = wait
                    return observer.observe(*args, **opts)
                with (patch.object(launcher, 'manual_service_pid', return_value=os.getpid()),
                      patch.object(launcher, 'C1Reader', side_effect=AssertionError('Unexpected serial')),
                      patch.object(launcher, 'observe', observe)):
                    result = launcher.run(profile, manual_socket=endpoint, read_cache=True)
                self.assertEqual(result['reason'], 'stationary_observations', result)
                self.assertEqual(result['counts']['consecutive_registrations'], 11)
                self.assertIs(result['drive_enabled'], False)
                self.assertTrue(endpoint.is_socket())
            finally:
                export.close()
            self.assertFalse(endpoint.exists())
