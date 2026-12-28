"""Offline tests for the combined fixed-feed sensor diagnostic."""

import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from argus_avoidance.v33 import camera_health, point_observer, relative_observer, sensor_check
from tests.test_point_observer import Time, packet
from tests.test_relative_observer import packet as relative_packet


class Reader:
    def __init__(self, frames):
        self.read = Mock(side_effect=frames)
        self.close = Mock()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class SensorCheckTests(unittest.TestCase):
    def test_human_hint_and_json_show_aggregate_heading_patterns_and_gates(self):
        clock = Time()
        samples = iter([packet(1), packet(2, extra_point=(110, .25, 3)),
                        packet(3, extra_point=(0, .55, 3))])
        geometry = point_observer.observe(lambda _: next(samples), attempts=3, seconds=1.,
                                          clock=clock, wait=clock.advance)
        report = dict(termination='completed', geometry=geometry, unverified=[],
                      registration={'termination': 'unavailable'}, camera={'termination': 'unavailable'})
        summary = sensor_check.format_report(report)
        self.assertIn('Heading-sensitive 2/3', summary)
        self.assertIn('sampled headings differ 1, interval alone differs 1', summary)
        self.assertIn('gate changes swept corridor 1, exit reserve 1, start reserve 0', summary)
        result = json.loads(json.dumps(report, allow_nan=False))
        self.assertEqual(result['geometry']['heading_sensitivity']['changing_gates'],
                         {'reserve_end': 1, 'swept_gap': 1})
        self.assertNotIn('points', result['geometry']['heading_sensitivity'])

    def test_independent_readers_and_dark_camera_aggregate_stay_at_hold(self):
        clock = Time()
        trust = object()
        geometry = Reader([packet(n, missing=(48,)) for n in range(1, 13)])
        registration = Reader([relative_packet(n, missing=(67,)) for n in range(101, 113)])

        def image_sample(fetch, **settings):
            geometry.close.assert_called_once_with()
            registration.close.assert_called_once_with()
            fetch(settings['clock']() + .05)
            return dict(termination='acquisition_limit', captures={'observed': 5},
                        lower_strip_luma_median_p05_p50_p95=[2., 2., 3.],
                        lower_strip_contrast_p95_minus_p05_p50_p95=[1., 2.],
                        image_space_tracking={'counts': {'texture': 4}})

        with (patch.object(point_observer, 'trust_context', return_value=trust) as certificate,
              patch.object(point_observer, 'PointsReader', side_effect=[geometry, registration]) as readers,
              patch.object(sensor_check, 'fetch_camera') as camera,
              patch.object(camera_health, 'observe', side_effect=image_sample),
              patch.object(camera_health.cv2, 'setNumThreads')):
            report = sensor_check.run(Path('private/trust.crt'), clock=clock, wait=clock.advance)
        certificate.assert_called_once_with(Path('private/trust.crt'))
        self.assertEqual([call.args for call in readers.call_args_list], [(trust,), (trust,)])
        self.assertEqual(geometry.read.call_count, 12)
        self.assertEqual(registration.read.call_count, 12)
        self.assertLessEqual(clock(), sensor_check.TOTAL_SECONDS)
        self.assertTrue(camera.call_args.kwargs['include_image'])
        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        self.assertEqual(report['sampling'], 'separate_sequential_samples')
        self.assertEqual(report['geometry']['sweep_continuity']['missing_by_sector'], {48: 12})
        self.assertEqual(report['registration']['sweep_continuity']['missing_by_sector'], {67: 12})
        self.assertEqual(report['unverified'], list(sensor_check.UNVERIFIED))
        self.assertNotIn('private/trust.crt', json.dumps(report, allow_nan=False))
        summary = sensor_check.format_report(report)
        self.assertIn('sector 48 missing in 12 sweeps', summary)
        self.assertIn('sector 67 missing in 12 sweeps', summary)
        self.assertIn('Lower-strip luma 2/255, contrast 1/255 | pixel tracking texture 4', summary)

    def test_one_budget_includes_trust_setup_and_clips_request_deadlines(self):
        clock = Time()
        geometry, registration = Reader([b'{}']), Reader([b'{}'])

        def load_trust(_):
            clock.advance(3.)
            return object()

        def spend_budget(fetch, *, seconds, **_):
            fetch(clock() + 10.)
            clock.advance(seconds)
            return {'termination': 'time_limit'}

        with (patch.object(point_observer, 'trust_context', side_effect=load_trust),
              patch.object(point_observer, 'PointsReader', side_effect=[geometry, registration]),
              patch.object(point_observer, 'observe', side_effect=spend_budget),
              patch.object(relative_observer, 'observe', side_effect=spend_budget),
              patch.object(sensor_check, 'fetch_camera') as camera):
            report = sensor_check.run(Path('trust.crt'), clock=clock, wait=clock.advance)
        geometry.read.assert_called_once_with(4.4)
        registration.read.assert_called_once_with(5.)
        self.assertEqual(clock(), 5.)
        camera.assert_not_called()
        self.assertEqual(report['termination'], 'time_limit')
        self.assertEqual(report['camera']['termination'], 'time_limit')
        self.assertEqual(report['status'], 'HOLD')

    def test_interrupt_in_registration_closes_both_readers_and_skips_camera(self):
        clock = Time()
        geometry = Reader([])
        registration = Reader([relative_packet(1), relative_packet(2)])
        with (patch.object(point_observer, 'trust_context', return_value=object()),
              patch.object(point_observer, 'PointsReader', side_effect=[geometry, registration]),
              patch.object(point_observer, 'observe', return_value={'termination': 'acquisition_limit'}),
              patch.object(relative_observer.relative, 'align', side_effect=KeyboardInterrupt) as align,
              patch.object(sensor_check, 'fetch_camera') as camera):
            report = sensor_check.run(Path('trust.crt'), clock=clock, wait=clock.advance)
        geometry.close.assert_called_once_with()
        registration.close.assert_called_once_with()
        align.assert_called_once()
        camera.assert_not_called()
        self.assertEqual(report['termination'], 'cancelled')
        self.assertEqual(report['registration']['termination'], 'cancelled')
        self.assertEqual(report['camera']['termination'], 'cancelled')
        self.assertIs(report['drive_enabled'], False)
        summary = sensor_check.format_report(report)
        self.assertIn('Registration (cancelled)', summary)
        self.assertIn('Camera skipped (cancelled)', summary)
        self.assertNotIn('Camera unavailable', summary)

    def test_interrupt_between_probes_stops_before_opening_another_reader(self):
        clock = Time()
        geometry = Reader([])
        geometry.close.side_effect = KeyboardInterrupt
        with (patch.object(point_observer, 'trust_context', return_value=object()),
              patch.object(point_observer, 'PointsReader', return_value=geometry) as readers,
              patch.object(point_observer, 'observe', return_value={'termination': 'acquisition_limit'}),
              patch.object(sensor_check, 'fetch_camera') as camera):
            report = sensor_check.run(Path('trust.crt'), clock=clock, wait=clock.advance)
        readers.assert_called_once()
        camera.assert_not_called()
        self.assertEqual(report['termination'], 'cancelled')
        self.assertEqual(report['registration']['termination'], 'cancelled')

    def test_no_trust_never_opens_a_point_connection_and_camera_is_independent(self):
        for cert in (None, Path('never-print-this-path')):
            with self.subTest(cert=cert):
                clock = Time()
                with (patch.object(point_observer, 'trust_context', side_effect=OSError('private')) as trust,
                      patch.object(point_observer, 'PointsReader') as readers,
                      patch.object(sensor_check, 'fetch_camera') as transport,
                      patch.object(camera_health.cv2, 'setNumThreads'),
                      patch.object(camera_health, 'observe', return_value={'termination': 'acquisition_limit',
                                                                           'captures': {'network_failure': 2}})):
                    report = sensor_check.run(cert, clock=clock, wait=clock.advance)
                self.assertEqual(trust.call_count, int(cert is not None))
                readers.assert_not_called()
                transport.assert_not_called()
                self.assertEqual(report['geometry']['termination'], 'trust_unavailable')
                self.assertEqual(report['registration']['termination'], 'trust_unavailable')
                summary = sensor_check.format_report(report)
                self.assertIn('Camera unavailable', summary)
                self.assertIn('No sector readings', summary)
                self.assertNotIn('no missing sectors', summary)
                self.assertNotIn('private', json.dumps(report))

    def test_cancelled_before_any_probe_avoids_trust_and_transport(self):
        with (patch.object(point_observer, 'trust_context') as trust,
              patch.object(point_observer, 'PointsReader') as reader,
              patch.object(sensor_check, 'fetch_camera') as camera):
            report = sensor_check.run(Path('unused'), cancelled=lambda: True)
        trust.assert_not_called()
        reader.assert_not_called()
        camera.assert_not_called()
        self.assertEqual(report['status'], 'HOLD')
        self.assertEqual(report['termination'], 'cancelled')

    def test_complete_coverage_reports_a_measured_zero(self):
        summary = sensor_check.sectors_text(dict(complete_sweeps=12, incomplete_sweeps=0,
                                                 longest_complete_run=12, missing_by_sector={}))
        self.assertEqual(summary, '12 complete · 0 incomplete · longest complete run 12 | no missing sectors')

    def test_camera_thread_setup_failure_preserves_prior_lidar_reports(self):
        clock = Time()
        geometry, registration = Reader([]), Reader([])
        result = {'termination': 'acquisition_limit', 'counts': {'attempts': 1}}
        with (patch.object(point_observer, 'trust_context', return_value=object()),
              patch.object(point_observer, 'PointsReader', side_effect=[geometry, registration]),
              patch.object(point_observer, 'observe', return_value=result),
              patch.object(relative_observer, 'observe', return_value=result),
              patch.object(camera_health.cv2, 'getNumThreads', return_value=4),
              patch.object(camera_health.cv2, 'setNumThreads', side_effect=[camera_health.cv2.error('private'), None]) as threads,
              patch.object(sensor_check, 'fetch_camera') as camera):
            report = sensor_check.run(Path('trust.crt'), clock=clock, wait=clock.advance)
        self.assertEqual([call.args for call in threads.call_args_list], [(1,), (4,)])
        geometry.close.assert_called_once()
        registration.close.assert_called_once()
        camera.assert_not_called()
        self.assertEqual(report['geometry'], result)
        self.assertEqual(report['registration'], result)
        self.assertEqual(report['camera']['termination'], 'probe_unavailable')
        self.assertEqual(report['status'], 'HOLD')
        self.assertNotIn('private', json.dumps(report))
        self.assertTrue(sensor_check.format_report(report).startswith('HOLD'))
        self.assertIn('Camera unavailable', sensor_check.format_report(report))

    def test_camera_threads_restore_on_success_and_interrupt(self):
        for result in ({'termination': 'acquisition_limit'}, KeyboardInterrupt()):
            with self.subTest(result=result):
                clock = Time()
                with (patch.object(camera_health.cv2, 'getNumThreads', return_value=3),
                      patch.object(camera_health.cv2, 'setNumThreads') as threads,
                      patch.object(camera_health, 'observe', side_effect=[result])):
                    report = sensor_check.run(None, clock=clock, wait=clock.advance)
                self.assertEqual([call.args for call in threads.call_args_list], [(1,), (3,)])
                self.assertEqual(report['termination'], 'cancelled' if isinstance(result, KeyboardInterrupt)
                                 else 'completed')
                self.assertEqual(report['status'], 'HOLD')


if __name__ == '__main__':
    unittest.main()
