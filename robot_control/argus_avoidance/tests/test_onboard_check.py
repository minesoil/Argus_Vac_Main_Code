"""Offline checks for the combined stationary report."""

from contextlib import ExitStack, contextmanager
from functools import partial
import io
import json
import unittest
from unittest.mock import patch

from argus_avoidance.v33 import onboard_check as check, sweep_shadow as shadow
from tests.test_shared_stationary import CERTIFICATE, ENDPOINT, PROFILE, packet
from tests.test_sweep_shadow import Clock, matched


def frame(grab, reason='tracked'):
    return dict(status='observed', flow=reason,
                frame=dict(grab=grab, earliest=grab - .001, latest=grab + .001,
                           reason=reason, dx_px=2. if reason == 'tracked' else None,
                           dy_px=3. if reason == 'tracked' else None),
                luma=41., contrast=90., image='must stay private')


class OnboardCheckTests(unittest.TestCase):
    def setUp(self):
        self.camera = type('Camera', (), {})()
        self.camera.rows = [frame(12345.020, 'reference'), frame(12345.040)]
        self.camera.ready_at = 12345.
        self.camera.deadline = 12348.
        self.camera.termination = 'window_closed'
        self.lidar = dict(reason='stationary_observations', termination='acquisition_limit',
                          same_stopped_session=True, counts={'accepted_observations': 12},
                          raw_scan='must stay private')
        self.events = []
        self.camera_identity = [(17, 'a' * 32), (17, 'a' * 32)]

    @contextmanager
    def open_camera(self, cancelled):
        self.events.append('camera_open')
        try:
            yield self.camera
        finally:
            self.events.append('camera_closed')

    def run_mock(self, cancelled=lambda: False, *, camera_lead_ms=0):
        def guarded_window(path, pose, read_cache, stop, *, manual_cert, observation_scope):
            self.assertEqual((path, pose, read_cache, manual_cert), ('socket', (0, 0, 0), True, 'cert'))
            self.assertIs(stop, cancelled)
            self.events.append('precheck')
            with observation_scope() as accepted:
                self.assertIsInstance(accepted, check.stationary_shadow.ObservationWindow)
                if self.camera.deadline is not None and 'camera_open' in self.events:
                    self.assertEqual(accepted.deadline, self.camera.deadline)
                self.window_deadline = accepted.deadline
                for index in range(self.lidar['counts']['accepted_observations']):
                    accepted(index, 12345. + index / 10, 12345. + (index + 1) / 10)
            self.events.append('postcheck')
            return self.lidar

        with (patch.object(check.stationary_shadow, 'read_pose', return_value=(0, 0, 0)),
              patch.object(check.stationary_shadow, 'run_manual_socket', side_effect=guarded_window),
              patch.object(check, 'camera_service_identity', side_effect=self.camera_identity),
              patch.object(check, 'open_camera', side_effect=self.open_camera)):
            report = check.run('profile', manual_socket='socket', manual_cert='cert', cancelled=cancelled,
                               camera_lead_ms=camera_lead_ms)
        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        return report

    def test_opt_in_lead_waits_until_ready_plus_200_ms_or_deadline(self):
        for requested, deadline, expected in ((0, 12348., 12345.), (200, 12348., 12345.2),
                                              (200, 12345.05, 12345.05)):
            with self.subTest(requested=requested, deadline=deadline):
                self.camera.deadline = deadline
                clock = Clock()
                clock.wait(12345. - clock())
                with (patch.object(check.time, 'monotonic', clock),
                      patch.object(check.time, 'sleep', clock.wait)):
                    report = self.run_mock(camera_lead_ms=requested)
                self.assertAlmostEqual(clock(), expected)
                self.assertEqual(report['camera_lead_ms'], requested)
                self.assertEqual(report['budget_remaining_after_last_scan_ms'],
                                 round(1000 * (deadline - expected), 3))

    def test_cancelled_lead_leaves_no_overlap(self):
        clock = Clock()
        clock.wait(12345. - clock())
        with (patch.object(check.time, 'monotonic', clock),
              patch.object(check.time, 'sleep', clock.wait)):
            report = self.run_mock(cancelled=lambda: clock() >= 12345.025, camera_lead_ms=200)
        self.assertLess(clock(), 12345.2)
        self.assertEqual(report['reason'], 'cancelled')
        self.assertIsNone(report['overlap'])

    def test_camera_startup_failure_retains_fallback_deadline(self):
        self.camera.termination = 'startup_failed'
        self.camera.ready_at = self.camera.deadline = None
        clock = Clock()
        clock.wait(12345. - clock())
        with (patch.object(check.time, 'monotonic', clock),
              patch.object(check.time, 'sleep', side_effect=clock.wait) as sleep):
            report = self.run_mock(camera_lead_ms=200)
        sleep.assert_not_called()
        self.assertEqual(self.window_deadline, 12348.)
        self.assertEqual(report['budget_remaining_after_last_scan_ms'], 3000.)
        self.assertIsNone(report['overlap'])

    def test_invalid_lead_never_opens_profile(self):
        with patch.object(check.stationary_shadow, 'read_pose') as profile:
            for invalid in (True, 200., '200', -200, 201, None):
                with self.subTest(invalid=invalid):
                    report = check.run('profile', manual_socket='socket', manual_cert='cert',
                                       camera_lead_ms=invalid)
                    self.assertEqual(report['reason'], 'invalid_arguments')
        profile.assert_not_called()

    def test_camera_closes_before_postcheck_and_reports_only_derived_data(self):
        report = self.run_mock()
        self.assertEqual(self.events, ['precheck', 'camera_open', 'camera_closed', 'postcheck'])
        self.assertEqual(report['overlap']['counts']['proven_pairs'], 1)
        self.assertEqual(report['overlap']['startup_timing']['first_scan_start_ms'], 0.)
        self.assertEqual(report['camera']['capture_counts']['observed'], 2)
        self.assertEqual(report['camera']['luma_range'], [41., 41.])
        encoded = json.dumps(report, allow_nan=False)
        for private in ('12345', 'must stay private', 'raw_scan', 'profile', 'cert', 'socket'):
            self.assertNotIn(private, encoded)
        self.assertIn('wheel_rest', report['unverified'])
        self.assertIn('stop_request_time', report['unverified'])

    def test_changed_session_preserves_counts_and_discards_overlap(self):
        for reason in ('controller_session_changed', 'manual_service_restarted'):
            with self.subTest(reason=reason):
                self.lidar.update(reason=reason, same_stopped_session=False)
                report = self.run_mock()
                self.assertEqual(report['reason'], reason)
                self.assertIsNone(report['overlap'])
                self.assertEqual(report['lidar']['counts']['accepted_observations'], 12)
                self.assertEqual(report['camera']['capture_counts']['observed'], 2)

    def test_camera_service_identity_failures(self):
        for identities, expected in (
                ([None], 'camera_service_unverified'),
                ([(17, 'a' * 32), None], 'camera_service_unverified'),
                ([(17, 'a' * 32), (17, 'b' * 32)], 'camera_service_changed'),
                ([(17, 'a' * 32), (18, 'a' * 32)], 'camera_service_changed')):
            with self.subTest(identities=identities):
                self.events.clear()
                self.camera_identity = identities
                report = self.run_mock()
                self.assertEqual(report['reason'], expected)
                self.assertIsNone(report['overlap'])
                if identities[0] is None:
                    self.assertNotIn('camera_open', self.events)
                else:
                    self.assertEqual(report['camera']['termination'], 'window_closed')
                    self.assertEqual(report['camera']['capture_counts']['observed'], 2)

    def test_camera_identity_requires_loaded_active_service_with_valid_id(self):
        valid = dict(LoadState='loaded', ActiveState='active', MainPID='17', InvocationID='a' * 32)
        for overrides in ({'LoadState': 'masked'}, {'ActiveState': 'inactive'},
                          {'MainPID': '0'}, {'MainPID': '٢'}, {'MainPID': '9999999999'},
                          {'InvocationID': '0' * 32}, {'InvocationID': 'g' * 32}, {'InvocationID': ''}):
            with self.subTest(overrides=overrides):
                with patch.object(check.stationary_shadow, 'service_properties',
                                  return_value=dict(valid, **overrides)):
                    self.assertIsNone(check.camera_service_identity())
        with patch.object(check.stationary_shadow, 'service_properties', return_value=valid):
            self.assertEqual(check.camera_service_identity(), (17, 'a' * 32))

    def test_partial_lidar_keeps_original_failure(self):
        self.lidar.update(reason='sequence_gap', termination='sequence_gap',
                          counts={'accepted_observations': 1})
        report = self.run_mock()
        self.assertEqual(report['reason'], 'sequence_gap')
        self.assertIsNone(report['overlap'])

    def test_camera_timeout_fault_and_missing_feed_invalidate_overlap(self):
        for termination, status in (('stop_timeout', 'observed'),
                                    ('window_closed', 'capture_clock_unavailable'),
                                    ('window_closed', 'network_failure')):
            with self.subTest(status=status, termination=termination):
                self.camera.termination = termination
                if status != 'observed':
                    self.camera.rows = [dict(status=status, flow=None, frame=None, luma=None, contrast=None)]
                report = self.run_mock()
                self.assertIsNone(report['overlap'])
                self.assertEqual(report['camera']['capture_counts'][status], len(self.camera.rows))

    def test_partial_camera_dropout_reports_coverage(self):
        self.camera.rows += [dict(status='invalid_capture', flow=None, frame=None, luma=None, contrast=None)]
        report = self.run_mock()
        self.assertEqual(report['overlap']['counts']['proven_pairs'], 1)
        self.assertEqual(report['reason'], 'partial_camera_observations')
        self.assertEqual(report['camera']['failed_attempts'], [{'attempt': 3, 'status': 'invalid_capture'}])

    def test_dropout_breaks_pair_chain(self):
        self.camera.rows.insert(1, dict(status='invalid_capture', flow=None, frame=None,
                                        luma=None, contrast=None))
        self.assertEqual(self.run_mock()['overlap']['counts']['proven_pairs'], 0)

    def test_cancellation_discards_overlap_even_after_postcheck(self):
        report = self.run_mock(cancelled=lambda: 'postcheck' in self.events)
        self.assertEqual(report['reason'], 'cancelled')
        self.assertIsNone(report['overlap'])
        self.assertFalse(report['lidar']['same_stopped_session'])

    def test_cancellation_during_window_skips_service_postcheck(self):
        self.camera_identity = [(17, 'a' * 32)]
        report = self.run_mock(cancelled=lambda: 'camera_closed' in self.events)
        self.assertEqual(report['reason'], 'cancelled')
        self.assertIsNone(report['overlap'])
        self.assertEqual(report['camera']['capture_counts']['observed'], 2)

    def test_cancellation_during_initial_service_check_skips_camera(self):
        stopped = False

        def identity():
            nonlocal stopped
            stopped = True
            return (17, 'a' * 32)

        self.camera_identity = identity
        report = self.run_mock(cancelled=lambda: stopped)
        self.assertEqual(report['reason'], 'cancelled')
        self.assertNotIn('camera_open', self.events)

    def test_invalid_profile_does_not_open_camera_or_manual_socket(self):
        with (patch.object(check.stationary_shadow, 'read_pose', side_effect=OSError('private path')),
              patch.object(check.stationary_shadow, 'run_manual_socket') as lidar,
              patch.object(check, 'open_camera') as camera):
            report = check.run('profile', manual_socket='socket', manual_cert='cert')
        lidar.assert_not_called()
        camera.assert_not_called()
        self.assertEqual(report['reason'], 'invalid_private_profile')
        self.assertNotIn('private path', json.dumps(report))

    def test_unbracketed_or_late_frame_can_be_followed_by_valid_overlap(self):
        for status in ('unbracketed', 'late_or_future'):
            with self.subTest(status=status):
                failed = frame(12345.010, 'reference')
                failed['status'] = status
                self.camera.rows = [failed, frame(12345.020, 'reference'), frame(12345.040)]
                report = self.run_mock()
                self.assertEqual(report['overlap']['counts']['frames'], 2)
                self.assertEqual(report['overlap']['counts']['proven_pairs'], 1)

    def test_mismatched_flow_and_timing_invalidates_overlaps(self):
        self.camera.rows[-1]['flow'] = 'texture'
        self.assertIsNone(self.run_mock()['overlap'])

    def test_missing_certificate_never_opens_any_reader(self):
        with (patch.object(check.stationary_shadow, 'read_pose') as profile,
              patch.object(check.stationary_shadow, 'run_manual_socket') as socket_reader,
              patch.object(check.stationary_shadow, 'run') as direct_runner,
              patch.object(check.stationary_shadow, 'C1Reader') as direct_reader,
              patch.object(check, 'open_camera') as camera):
            report = check.run('profile', manual_socket='socket', manual_cert=None)
        for method in (profile, socket_reader, direct_runner, direct_reader, camera):
            method.assert_not_called()
        self.assertEqual(report['reason'], 'invalid_arguments')

    @contextmanager
    def mock_manual_dependencies(self):
        launcher = check.stationary_shadow
        with ExitStack() as stack:
            stack.enter_context(patch.object(launcher, 'read_pose', return_value=PROFILE))
            stack.enter_context(patch.object(launcher, 'manual_service_pid', return_value=17))
            stack.enter_context(patch.object(launcher, 'endpoint_identity', return_value=(1, 2, 3, 4)))
            stack.enter_context(patch.object(launcher.os, 'geteuid', return_value=1000, create=True))
            stack.enter_context(patch.object(launcher.socket, 'AF_UNIX', 1, create=True))
            stack.enter_context(patch.object(launcher.socket, 'SO_PEERCRED', 17, create=True))
            direct = stack.enter_context(patch.object(launcher, 'C1Reader'))
            yield launcher
            direct.assert_not_called()

    def test_unverified_certificate_blocks_both_streams(self):
        with (self.mock_manual_dependencies() as launcher,
              patch.object(launcher, 'read_stopped_epoch', return_value=None) as epoch,
              patch.object(launcher, 'observe_manual_socket') as socket_reader,
              patch.object(check, 'open_camera') as camera):
            report = check.run('profile', manual_socket=ENDPOINT, manual_cert=CERTIFICATE)
        epoch.assert_called_once_with(CERTIFICATE)
        socket_reader.assert_not_called()
        camera.assert_not_called()
        self.assertEqual(report['reason'], 'controller_stop_unverified')

    def test_delayed_serial_keeps_accepted_count_without_overlap(self):
        clock = Clock()
        calls = 0

        def delayed_reply(path, deadline, *, expected_pid):
            nonlocal calls
            calls += 1
            if calls == 1:
                return packet(clock, 1)
            clock.wait(deadline - clock() + .001)
            return packet(clock, 2)

        with (self.mock_manual_dependencies() as launcher,
              patch.object(launcher, 'read_stopped_epoch', return_value=1) as epoch,
              patch.object(launcher, 'read_record', side_effect=delayed_reply),
              patch.object(launcher, 'observe', partial(shadow.observe, clock=clock)),
              patch.object(launcher.time, 'monotonic', clock),
              patch.object(launcher.time, 'sleep', clock.wait),
              patch.object(shadow.Navigation, 'tick', return_value=matched(pose=(0., 0., 0.))),
              patch.object(check, 'camera_service_identity', side_effect=self.camera_identity),
              patch.object(check, 'open_camera', side_effect=self.open_camera)):
            report = check.run('profile', manual_socket=ENDPOINT, manual_cert=CERTIFICATE)
        self.assertEqual(calls, 2)
        self.assertEqual(epoch.call_count, 2)
        self.assertEqual(report['lidar']['counts']['accepted_observations'], 1)
        self.assertEqual(report['lidar']['timing']['max_sweep_ms'], 100.)
        self.assertEqual(report['reason'], 'socket_timeout')
        self.assertIsNone(report['overlap'])

    def test_brief_summarizes_overlap_and_unverified_motion(self):
        brief = check.format_brief(self.run_mock())
        self.assertIn('HOLD | Drive disabled', brief)
        self.assertIn('12/12 scans accepted', brief)
        self.assertIn('Tracked frames 1 | Capture failures 0', brief)
        self.assertIn('Scans with a tracked pair 1, 0 uncertain, 11 missing', brief)
        self.assertIn('Wheel motion and braking unverified', brief)

    def test_brief_reports_peak_pixel_shift_and_tracking_failure(self):
        self.camera.rows.append(frame(12345.060, 'texture'))
        report = self.run_mock()
        self.assertEqual(report['reason'], 'partial_camera_observations')
        brief = check.format_brief(report)
        self.assertIn('Peak image shift 3.61 px', brief)
        self.assertIn('Most common tracking issue | texture (1) | First failed attempt 3', brief)

    def test_brief_reports_original_sensor_failures(self):
        self.lidar.update(reason='socket_timeout', termination='socket_timeout')
        self.camera.termination = 'stop_timeout'
        brief = check.format_brief(self.run_mock())
        self.assertIn('socket timeout', brief)
        self.assertIn('stop timeout', brief)
        self.assertIn('Overlap unavailable', brief)
        self.assertNotIn('Peak image shift', brief)

    def test_cli_defaults_to_json_and_accepts_brief(self):
        argv = ['--profile', 'profile', '--manual-socket', 'socket',
                '--manual-cert', 'cert', '--read-cache']
        report = check.diagnostics('invalid_private_profile')
        for flags in ([], ['--brief']):
            with (patch.object(check, 'run', return_value=report),
                  patch('sys.stdout', new_callable=io.StringIO) as output):
                self.assertEqual(check.main(argv + flags), 1)
            expected = check.format_brief(report) if flags else json.dumps(report)
            self.assertEqual(output.getvalue().strip(), expected)

    def test_cli_only_accepts_literal_0_or_200(self):
        args = ['--profile', 'profile', '--manual-socket', 'socket',
                '--manual-cert', 'cert', '--read-cache', '--camera-lead-ms']
        for invalid in ('true', '-200', '200.0', '+200', '0200', '100'):
            with (self.subTest(invalid=invalid), patch.object(check, 'run') as run,
                  patch('sys.stdout', new_callable=io.StringIO), self.assertRaises(SystemExit)):
                check.main(args + [invalid])
            run.assert_not_called()
        with (patch.object(check, 'run', return_value=check.diagnostics('cancelled')) as run,
              patch('sys.stdout', new_callable=io.StringIO)):
            check.main(args + ['200'])
        self.assertEqual(run.call_args.kwargs['camera_lead_ms'], 200)

    def test_cli_requires_all_arguments_and_reports_hold(self):
        for omitted in ('--profile', '--manual-socket', '--manual-cert', '--read-cache'):
            with self.subTest(omitted=omitted):
                argv = [arg for flag in ('--profile', '--manual-socket', '--manual-cert', '--read-cache')
                        if flag != omitted for arg in ([flag] if flag == '--read-cache' else [flag, 'private'])]
                with (patch('sys.stdout', new_callable=io.StringIO) as output,
                      patch.object(check, 'run') as run, self.assertRaises(SystemExit) as exit_result):
                    check.main(argv)
                run.assert_not_called()
                self.assertEqual(exit_result.exception.code, 2)
                self.assertEqual(json.loads(output.getvalue())['reason'], 'invalid_arguments')


if __name__ == '__main__':
    unittest.main()
