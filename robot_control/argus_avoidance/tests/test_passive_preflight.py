"""Offline tests for the passive manual33 sensor preflight."""

import json
from pathlib import Path
import unittest
from unittest.mock import MagicMock, Mock, patch

from argus_avoidance.v33 import passive_preflight as preflight
from tests.test_point_observer import Time, packet


def snapshot(grab, sent=None, online='true'):
    return dict(zip(preflight.CAMERA_HEADERS,
                    (online, str(grab), str(grab + .01 if sent is None else sent))))


def camera_reply(headers=(), *, status=200, body=b'\xff\xd8\xff\xd9'):
    reply = Mock(status=status)
    reply.getheaders.return_value = [('Content-Type', 'image/jpeg'),
                                     ('Content-Length', str(len(body))), *headers]
    reply.read.return_value = body
    return reply


class CameraEvidenceTests(unittest.TestCase):
    def probe(self, evaluate):
        timer = Time()
        return preflight.camera_evidence(lambda deadline: evaluate(timer, deadline), clock=timer,
                                         capture_clock=lambda: 20. + timer(), wait=timer.advance)

    def test_camera_keeps_real_grab_timestamps_and_never_credits_duplicates(self):
        frames = iter((snapshot(19.98), snapshot(19.98), snapshot(20.18), snapshot(20.28)))
        report = self.probe(lambda _, deadline: next(frames))
        self.assertEqual(report['status'], 'timestamps_observed')
        self.assertEqual(report['counts'], {'accepted': 3, 'attempts': 4, 'duplicate_or_regressed': 1})
        self.assertEqual(report['grab_clock'], 'CLOCK_MONOTONIC_RAW')
        self.assertEqual(report['first_grab_s'], 19.98)
        self.assertEqual(report['last_grab_s'], 20.28)
        self.assertEqual(report['max_grab_age_ms'], 20.)
        self.assertEqual(report['image_quality'], 'unassessed')
        self.assertEqual(report['motion_tracking'], 'unassessed')

    def test_offline_future_and_missing_metadata_do_not_show_readiness(self):
        frames = iter((snapshot(19.99, online='false'), snapshot(20.11, sent=20.11),
                       {}, snapshot(19.89)))
        report = self.probe(lambda _, deadline: next(frames))
        self.assertEqual(report['status'], 'unavailable')
        self.assertEqual(report['counts'], {'attempts': 4, 'invalid_response': 3, 'late_or_future': 1})
        self.assertIsNone(report['first_grab_s'])

    def test_one_frame_reports_partial_evidence(self):
        report = self.probe(lambda _, deadline: snapshot(19.99))
        self.assertEqual(report['status'], 'single_timestamp_observed')
        self.assertEqual(report['counts']['accepted'], 1)

    def test_deadline_prevents_late_capture_credit(self):
        deadlines = []

        def fetch(timer, deadline):
            deadlines.append(deadline)
            timer.now = deadline
            return snapshot(20. + timer() - .02)

        report = self.probe(fetch)
        self.assertEqual(deadlines, [.25, .50, .75])
        self.assertEqual(report['termination'], 'time_limit')
        self.assertEqual(report['counts'], {'attempts': 3, 'late_or_future': 3})

    def test_two_initial_timestamps_are_historical_after_final_timeouts(self):
        attempts = 0

        def fetch(timer, deadline):
            nonlocal attempts
            attempts += 1
            if attempts <= 2:
                return snapshot(20. + timer() - .02)
            timer.now = deadline
            raise TimeoutError

        report = self.probe(fetch)
        self.assertEqual(report['status'], 'timestamps_observed')
        self.assertEqual(report['counts'], {'accepted': 2, 'attempts': 4, 'network_failure': 2})

    def test_camera_watchdog_unavailable_is_distinct_from_clock_and_cancelled(self):
        for cancel_on_failure in (False, True):
            with self.subTest(cancel_on_failure=cancel_on_failure):
                connection = MagicMock()
                cancelled = False

                def fail_start():
                    nonlocal cancelled
                    cancelled = cancel_on_failure
                    raise RuntimeError('private watchdog failure')

                with (patch.object(preflight.http.client, 'HTTPConnection', return_value=connection),
                      patch.object(preflight.point_observer.threading, 'Timer') as timer):
                    timer.return_value.start.side_effect = fail_start
                    report = preflight.camera_evidence(preflight.fetch_camera,
                                                       cancelled=lambda: cancelled)
                expected = 'cancelled' if cancel_on_failure else 'watchdog_unavailable'
                self.assertEqual(report['termination'], expected)
                self.assertEqual(report['status'], 'unavailable')
                connection.request.assert_not_called()
                connection.close.assert_called_once_with()

    def test_camera_request_only_reads_the_fixed_loopback_path(self):
        connection = MagicMock()
        metadata = snapshot(19.99)
        reply = camera_reply(metadata.items())
        connection.getresponse.return_value.__enter__.return_value = reply
        with (patch.object(preflight.http.client, 'HTTPConnection', return_value=connection) as transport,
              patch.object(preflight.point_observer.threading, 'Timer') as watchdog,
              patch.object(preflight.time, 'monotonic', return_value=1.)):
            self.assertEqual(preflight.fetch_camera(1.2), metadata)
        self.assertEqual(transport.call_args.args, ('127.0.0.1', 8080))
        connection.request.assert_called_once_with('GET', '/snapshot', headers={'Cache-Control': 'no-cache'})
        connection.close.assert_called_once_with()
        watchdog.return_value.cancel.assert_called_once_with()

    def test_unusable_jpeg_responses_are_rejected(self):
        key = 'X-UStreamer-Grab-Timestamp'
        examples = [camera_reply(status=302), camera_reply(body=b'private text'),
                    camera_reply((('Content-Length', '4'),)),
                    camera_reply(((key, '1'), (key.lower(), '2')))]
        for reply in examples:
            with self.subTest(reply=reply), self.assertRaises(ValueError):
                preflight.camera_response(reply)


class PreflightTests(unittest.TestCase):
    def test_good_point_and_camera_evidence_still_report_hold(self):
        context = object()
        evidence = {'status': 'timestamps_observed', 'grab_clock': 'CLOCK_MONOTONIC_RAW'}
        with (patch.object(preflight.point_observer, 'trust_context', return_value=context) as trust,
              patch.object(preflight.point_observer, 'PointsReader') as points,
              patch.object(preflight, 'camera_evidence', return_value=evidence)):
            points.return_value.__enter__.return_value.read.return_value = packet(1)
            report = preflight.run(Path('server.crt'), attempts=1, seconds=1.)
        trust.assert_called_once_with(Path('server.crt'))
        points.assert_called_once_with(context)
        points.return_value.__exit__.assert_called_once_with(None, None, None)
        self.assertEqual(report['lidar']['counts']['agreed_frames'], 1)
        self.assertEqual(report['camera'], evidence)
        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        self.assertEqual(report['timestamped_navigation_shadow'], 'unavailable')
        self.assertIn('exact_c1_sweep_start_and_finish', report['unverified'])
        self.assertNotIn('server.crt', json.dumps(report, allow_nan=False))

    def test_missing_tls_trust_does_not_stop_passive_camera_check(self):
        with (patch.object(preflight.point_observer, 'trust_context', side_effect=OSError('private')),
              patch.object(preflight.point_observer, 'PointsReader') as points,
              patch.object(preflight, 'camera_evidence', return_value={'status': 'unavailable'}) as camera):
            report = preflight.run(Path('server.crt'), attempts=1, seconds=1.)
        points.assert_not_called()
        camera.assert_called_once()
        self.assertEqual(report['lidar']['termination'], 'trust_unavailable')
        self.assertEqual(report['camera']['status'], 'unavailable')
        self.assertNotIn('private', json.dumps(report))

    def test_lidar_cancellation_skips_camera_network(self):
        with (patch.object(preflight.point_observer, 'trust_context', return_value=object()),
              patch.object(preflight.point_observer, 'PointsReader') as points,
              patch.object(preflight, 'fetch_camera') as camera):
            points.return_value.__enter__.return_value.read.side_effect = KeyboardInterrupt
            report = preflight.run(Path('server.crt'), attempts=1, seconds=1.)
        camera.assert_not_called()
        points.return_value.__exit__.assert_called_once_with(None, None, None)
        self.assertEqual(report['camera']['termination'], 'cancelled')


if __name__ == '__main__':
    unittest.main()
