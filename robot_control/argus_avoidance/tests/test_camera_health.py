"""Offline camera-health tests using generated images and an injected clock."""

import json
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

from argus_avoidance.v33 import camera_health
from tests.test_passive_preflight import snapshot
from tests.test_point_observer import Time


def encode(frame):
    ok, data = cv2.imencode('.jpg', frame)
    if not ok:
        raise AssertionError('Could not create test JPEG')
    return data.tobytes()


class CameraHealthTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        image = np.random.default_rng(7).integers(0, 256, (480, 640, 3), dtype=np.uint8)
        shift = np.float32([[1, 0, 3], [0, 1, 4]])
        cls.texture = encode(image)
        cls.shifted = encode(cv2.warpAffine(image, shift, (640, 480)))
        cls.dark = encode(np.full((480, 640, 3), 2, dtype=np.uint8))

    def observe_images(self, images):
        timer = Time()
        stream = iter(images)

        def fetch(deadline):
            image = next(stream)
            if isinstance(image, Exception):
                raise image
            return snapshot(20. + timer() - .015, sent=20. + timer() - .005), image

        return camera_health.observe(fetch, attempts=len(images), seconds=1., clock=timer,
                                     capture_clock=lambda: 20. + timer(), wait=timer.advance)

    def test_dark_jpegs_report_measured_luma_without_claiming_stillness(self):
        report = self.observe_images([self.dark, self.dark])
        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        self.assertEqual(report['captures'], {'attempts': 2, 'observed': 2})
        self.assertEqual(report['lower_strip_luma_median_p05_p50_p95'], [2., 2., 2.])
        self.assertEqual(report['lower_strip_contrast_p95_minus_p05_p50_p95'], [0., 0.])
        self.assertEqual(report['image_space_tracking']['counts'], {'initial': 1, 'texture': 1})
        self.assertIsNone(report['image_space_tracking']['shift_px_p50_p95'])
        self.assertIsNone(report['image_space_tracking']['speed_px_s_p50_p95'])
        self.assertEqual(report['wheel_motion'], 'unverified')

    def test_actual_tracked_pixels_are_summarized_as_image_space_only(self):
        report = self.observe_images([self.texture, self.shifted])
        tracking = report['image_space_tracking']
        self.assertEqual(tracking['counts'], {'initial': 1, 'tracked': 1})
        self.assertAlmostEqual(tracking['shift_px_p50_p95'][0], 5., delta=.15)
        self.assertAlmostEqual(tracking['speed_px_s_p50_p95'][0], 200., delta=6.)
        self.assertGreater(tracking['inliers_p50_p95'][0], 16)
        self.assertEqual(report['grab_clock'], 'CLOCK_MONOTONIC_RAW')
        self.assertAlmostEqual(report['last_grab_s'] - report['first_grab_s'], .025)
        json.dumps(report, allow_nan=False)

    def test_failed_capture_resets_tracking_before_comparing_next_pair(self):
        report = self.observe_images([self.texture, TimeoutError(), self.texture, self.shifted])
        self.assertEqual(report['captures'], {'attempts': 4, 'network_failure': 1, 'observed': 3})
        self.assertEqual(report['image_space_tracking']['counts'], {'initial': 2, 'tracked': 1})

    def test_fresh_capture_after_long_gap_starts_new_tracking_pair(self):
        timer = Time()

        def fetch(deadline):
            if timer() > 0.:
                timer.advance(.055)
            return snapshot(20. + timer() - .015, sent=20. + timer() - .005), self.texture

        report = camera_health.observe(fetch, attempts=2, seconds=1., clock=timer,
                                       capture_clock=lambda: 20. + timer(), wait=timer.advance)
        self.assertEqual(report['image_space_tracking']['counts'], {'gap': 1, 'initial': 1})

    def test_non_native_and_truncated_jpegs_do_not_reach_decoder(self):
        small = encode(np.zeros((100, 100, 3), dtype=np.uint8))
        bad = (small, b'\xff\xd8\xff\xd9', self.texture[:40] + b'\xff\xd9')
        with patch.object(camera_health.cv2, 'imdecode') as decoder:
            for data in bad:
                with self.subTest(length=len(data)), self.assertRaises(ValueError):
                    camera_health.decode_frame(data)
            decoder.assert_not_called()

    def test_duplicate_polls_and_late_frames_cannot_advance_observations(self):
        timer = Time()
        attempts = 0

        def fetch(deadline):
            nonlocal attempts
            attempts += 1
            if attempts == 3:
                timer.now = deadline
                return snapshot(20. + timer() - .015), self.shifted
            return snapshot(19.99), self.texture

        report = camera_health.observe(fetch, attempts=3, seconds=1., clock=timer,
                                       capture_clock=lambda: 20. + timer(), wait=timer.advance)
        self.assertEqual(report['captures'], {'attempts': 3, 'duplicate_poll': 1,
                                              'late_or_future': 1, 'observed': 1})
        self.assertEqual(report['image_space_tracking']['counts'], {'initial': 1})
        self.assertEqual(report['first_grab_s'], report['last_grab_s'])

    def test_cancelled_watchdog_failure_is_hold_without_private_error_text(self):
        timer = Time()
        for cancel_on_failure in (False, True):
            with self.subTest(cancel_on_failure=cancel_on_failure):
                cancelled = Mock(side_effect=[False, cancel_on_failure])
                source = Mock(side_effect=camera_health.WatchdogUnavailable('private'))
                report = camera_health.observe(source, attempts=3, seconds=1., clock=timer,
                                               wait=timer.advance, cancelled=cancelled)
                self.assertEqual(report['termination'],
                                 'cancelled' if cancel_on_failure else 'watchdog_unavailable')
                self.assertEqual(report['status'], 'HOLD')
                self.assertNotIn('private', json.dumps(report))
                source.assert_called_once_with(.10)

    def test_cancel_during_final_lower_strip_percentile_discards_observation(self):
        cancelled = False
        percentile = np.percentile

        def cancel_processing(image, quantiles):
            nonlocal cancelled
            cancelled = True
            return percentile(image, quantiles)

        with patch.object(camera_health.np, 'percentile', side_effect=cancel_processing):
            report = camera_health.observe(lambda _: (snapshot(19.985), self.texture),
                                           attempts=1, seconds=1., clock=lambda: 0.,
                                           capture_clock=lambda: 20., cancelled=lambda: cancelled)
        self.assertEqual(report['termination'], 'cancelled')
        self.assertEqual(report['captures'], {'attempts': 1})
        self.assertIsNone(report['first_grab_s'])
        self.assertEqual(report['image_space_tracking']['counts'], {})

    def test_lower_strip_processing_cannot_credit_elapsed_deadline_or_raw_age(self):
        for expire_deadline in (False, True):
            with self.subTest(expire_deadline=expire_deadline):
                timer = Time()
                raw_offset = 20.
                percentile = np.percentile

                def age_processing(image, quantiles):
                    nonlocal raw_offset
                    if expire_deadline:
                        timer.now = camera_health.REQUEST_SECONDS
                    else:
                        raw_offset += .04
                    return percentile(image, quantiles)

                with patch.object(camera_health.np, 'percentile', side_effect=age_processing):
                    report = camera_health.observe(lambda _: (snapshot(19.985), self.texture),
                                                   attempts=1, seconds=1., clock=timer,
                                                   capture_clock=lambda: raw_offset + timer())
                self.assertEqual(report['captures'], {'attempts': 1, 'late_or_future': 1})
                self.assertIsNone(report['lower_strip_luma_median_p05_p50_p95'])
                self.assertEqual(report['image_space_tracking']['counts'], {})

    def test_lower_strip_opencv_error_holds_and_resets_tracking(self):
        convert = cv2.cvtColor
        conversions = 0

        def fail_conversion(frame, mode):
            nonlocal conversions
            conversions += 1
            if conversions == 2:
                raise cv2.error('private image failure')
            return convert(frame, mode)

        with patch.object(camera_health.cv2, 'cvtColor', side_effect=fail_conversion):
            report = self.observe_images([self.texture, self.texture, self.shifted])
        self.assertEqual(report['status'], 'HOLD')
        self.assertEqual(report['captures'], {'attempts': 3, 'invalid_capture': 1, 'observed': 2})
        self.assertEqual(report['image_space_tracking']['counts'], {'initial': 1, 'tracked': 1})
        self.assertNotIn('private', json.dumps(report))


if __name__ == '__main__':
    unittest.main()
