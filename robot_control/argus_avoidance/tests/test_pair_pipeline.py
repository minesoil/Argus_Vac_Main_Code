"""Feed native camera observations into the stopped pair report offline."""

from contextlib import nullcontext
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from argus_avoidance.v33 import onboard_camera, onboard_check
from tests.test_camera_health import encode
from tests.test_onboard_camera import Clock


class PairPipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        image = np.random.default_rng(19).integers(0, 256, (480, 640, 3), dtype=np.uint8)
        cls.original = encode(image)
        cls.shifted = encode(cv2.warpAffine(image, np.float32([[1, 0, 3], [0, 1, 4]]), (640, 480)))
        cls.shifted_again = encode(cv2.warpAffine(image, np.float32([[1, 0, 6], [0, 1, 8]]), (640, 480)))

    def run_window(self, images, *, pause_after_first=0., first_scan_offset=0.):
        timer = Clock()

        def monotonic():
            return timer.monotonic() / 1e9

        ready = monotonic()
        deadline = ready + 3.
        scans = onboard_check.stationary_shadow.SWEEP_ATTEMPTS

        def open_camera(cancelled):
            rows = []
            pending = iter(images)
            last_reply = None

            def fetch(_deadline):
                nonlocal last_reply
                image = next(pending)
                if image is None:
                    return last_reply  # Reuse both the timestamp and the JPEG.
                timer.sleep(.005)
                last_reply = timer.reply(image, age=.003)
                return last_reply

            def emit(row):
                rows.append(row)
                if len(rows) == 1:
                    timer.sleep(pause_after_first)

            done = onboard_camera.collect(
                emit, lambda: cancelled() or len(rows) == len(images), fetch=fetch,
                monotonic_ns=timer.monotonic, raw_ns=timer.raw, sleep=timer.sleep,
                window_deadline=deadline,
            )
            return nullcontext(SimpleNamespace(ready_at=ready, deadline=deadline,
                                               rows=rows, termination=done))

        def stopped_window(_path, _pose, _read_cache, _stop, *, manual_cert, observation_scope):
            start = ready + first_scan_offset
            with observation_scope() as accept:
                for index in range(scans):
                    finished = start + (index + 1) / 10
                    timer.sleep(max(0., finished - monotonic()))
                    accept(500 + index, start + index / 10, finished)
            return dict(reason='stationary_observations', termination='acquisition_limit',
                        same_stopped_session=True, counts={'accepted_observations': scans})

        with (patch.object(onboard_check.stationary_shadow, 'read_pose', return_value=(0, 0, 0)),
              patch.object(onboard_check.stationary_shadow, 'run_manual_socket', side_effect=stopped_window),
              patch.object(onboard_check, 'camera_service_identity', return_value=(17, 'a' * 32)),
              patch.object(onboard_check, 'open_camera', side_effect=open_camera),
              patch.object(onboard_check, 'time', SimpleNamespace(monotonic=monotonic))):
            report = onboard_check.run('profile', manual_socket='socket', manual_cert='cert')

        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        self.assertIs(report['lidar']['same_stopped_session'], True)
        self.assertEqual(report['camera']['termination'], 'window_closed')
        overlap = report['overlap']
        self.assertEqual(overlap['status'], 'HOLD')
        self.assertIs(overlap['drive_enabled'], False)
        self.assertIs(overlap['rest_verified'], False)
        return report, overlap['pair_diagnostics']

    def assert_coverage(self, report, expected):
        overlap = report['overlap']
        counts = overlap['counts']
        self.assertEqual(counts['pairs'], expected)
        self.assertEqual(counts['proven_pairs'], expected)
        self.assertEqual(counts['proven_sweeps'], expected)
        self.assertEqual(len(overlap['pixel_changes']), expected)

    def test_repeated_crop_after_gap_cannot_become_reference(self):
        report, details = self.run_window(
            (self.original, self.original, self.shifted, self.shifted_again),
            pause_after_first=.065, first_scan_offset=.050,
        )
        attempts = details['attempts']
        reasons = ['initial', 'possible_freeze', 'initial', 'tracked']
        self.assertEqual([row['flow'] for row in attempts], reasons)
        self.assertEqual([row['effective_reason'] for row in attempts], reasons)
        self.assertGreater(attempts[1]['bounds_ms'][0] - attempts[0]['bounds_ms'][1], 60.)
        self.assertEqual(details['consecutive_pairs'], [
            dict(frames=[1, 2], tracking_reason='possible_freeze', possible_scans=[], definite_scan=None),
            dict(frames=[2, 3], tracking_reason='initial', possible_scans=[1], definite_scan=1),
            dict(frames=[3, 4], tracking_reason='tracked', possible_scans=[1], definite_scan=1),
        ])
        self.assertEqual(report['reason'], 'partial_camera_observations')
        self.assert_coverage(report, 1)

    def test_invalid_jpeg_breaks_reference_but_duplicate_poll_preserves_it(self):
        cases = (
            (b'invalid JPEG', 'invalid_capture', 'initial', 'overlap_unproven', 0),
            (None, 'duplicate_poll', 'tracked', 'overlap_observed', 1),
        )
        for middle, status, last_reason, reason, coverage in cases:
            with self.subTest(status=status):
                # Put the whole outward-rounded first camera bound inside scan 1.
                report, details = self.run_window((self.original, middle, self.shifted),
                                                  first_scan_offset=-.010)
                first, between, last = details['attempts']
                self.assertEqual((first['frame'], first['effective_reason']), (1, 'initial'))
                self.assertEqual(between, dict(attempt=2, status=status, flow=None))
                self.assertEqual((last['frame'], last['effective_reason']), (2, last_reason))
                self.assertLess(last['bounds_ms'][1] - first['bounds_ms'][0], 60.)
                tracked = dict(frames=[1, 2], tracking_reason='tracked', possible_scans=[1], definite_scan=1)
                self.assertEqual(details['consecutive_pairs'], [tracked] if coverage else [])
                self.assertEqual(report['reason'], reason)
                self.assert_coverage(report, coverage)
