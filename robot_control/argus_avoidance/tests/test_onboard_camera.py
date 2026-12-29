"""Offline camera collection with synthetic clocks and native JPEGs."""

import json
import unittest
from unittest.mock import MagicMock, patch

import cv2
import numpy as np

from argus_avoidance.v33 import onboard_camera
from argus_avoidance.v33.camera_session import _camera_worker
from argus_avoidance.v33.point_observer import WatchdogUnavailable
from tests.test_camera_health import encode
from tests.test_passive_preflight import snapshot


class Clock:
    now = 1_000_000_000
    raw_offset = 20_000_000_000

    def monotonic(self):
        return self.now

    def raw(self):
        return self.now + self.raw_offset

    def sleep(self, seconds):
        self.now += round(seconds * 1e9)

    def reply(self, jpeg, *, age=.010):
        grab = self.raw() / 1e9 - age
        return snapshot(f'{grab:.6f}', sent=grab + .002), jpeg


class CameraCollectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        image = np.random.default_rng(19).integers(0, 256, (480, 640, 3), dtype=np.uint8)
        cls.normal = encode(image)
        cls.shifted = encode(cv2.warpAffine(image, np.float32([[1, 0, 3], [0, 1, 4]]),
                                             (640, 480)))
        shift = np.float32([[1, 0, 6], [0, 1, 8]])
        cls.shifted2 = encode(cv2.warpAffine(image, shift, (640, 480)))
        shift[:, 2] *= 1.5
        cls.shifted3 = encode(cv2.warpAffine(image, shift, (640, 480)))
        cls.dark = encode(np.full((480, 640, 3), 2, dtype=np.uint8))

    def run_collector(self, clock, fetch, limit=None):
        records = []
        result = onboard_camera.collect(
            records.append, lambda: limit is not None and len(records) >= limit,
            monotonic_ns=clock.monotonic, raw_ns=clock.raw, sleep=clock.sleep, fetch=fetch)
        for record in records:
            self.assertEqual(set(record), {'status', 'flow', 'frame', 'luma', 'contrast'})
        json.dumps(records, allow_nan=False)
        return result, records

    def test_no_extrapolation_and_actual_tracking_between_bracketed_frames(self):
        timer = Clock()
        images = iter([self.dark, self.normal, self.shifted])

        def fetch(deadline):
            self.assertAlmostEqual(deadline, timer.monotonic() / 1e9 + .1)
            return timer.reply(next(images))

        done, records = self.run_collector(timer, fetch, 3)
        self.assertEqual(done, 'window_closed')
        self.assertEqual([r['status'] for r in records], ['unbracketed', 'observed', 'observed'])
        self.assertIsNone(records[0]['frame'])
        reference, tracked = [r['frame'] for r in records[1:]]
        self.assertEqual(reference['reason'], 'reference')
        self.assertEqual(tracked['reason'], 'tracked')
        self.assertAlmostEqual(tracked['dx_px'], 3, delta=.15)
        self.assertAlmostEqual(tracked['dy_px'], 4, delta=.15)
        for frame in (reference, tracked):
            truth = frame['grab'] - 20
            self.assertLess(frame['earliest'], truth)
            self.assertGreater(frame['latest'], truth)
            self.assertLess(frame['latest'] - frame['earliest'], .007)

    def test_first_repeated_crop_and_repeated_frozen_source_never_track(self):
        timer = Clock()

        def fetch(deadline):
            timer.sleep(.005)
            return timer.reply(self.normal, age=.003)

        _, records = self.run_collector(timer, fetch, 4)
        self.assertEqual([r['frame']['reason'] for r in records],
                         ['reference', 'possible_freeze', 'possible_freeze', 'possible_freeze'])

    def test_alternating_duplicate_crops_do_not_keep_earning_tracking_credit(self):
        timer = Clock()
        images = iter([self.normal, self.shifted, self.normal, self.shifted])

        def fetch(deadline):
            timer.sleep(.005)
            return timer.reply(next(images), age=.003)

        _, records = self.run_collector(timer, fetch, 4)
        self.assertEqual([r['frame']['reason'] for r in records],
                         ['reference', 'tracked', 'possible_freeze', 'possible_freeze'])

    def test_duplicate_poll_cannot_replace_tracker_reference(self):
        timer = Clock()
        reply = None
        index = 0

        def fetch(deadline):
            nonlocal index, reply
            index += 1
            if index == 1:
                timer.sleep(.005)
                reply = timer.reply(self.normal, age=.003)
                return reply
            if index == 2:
                return reply[0], self.shifted
            return timer.reply(self.shifted)

        _, records = self.run_collector(timer, fetch, 3)
        self.assertEqual(records[1]['status'], 'duplicate_poll')
        self.assertIsNone(records[1]['frame'])
        self.assertEqual(records[2]['frame']['reason'], 'tracked')

    def test_failed_capture_and_failed_fit_break_chain(self):
        timer = Clock()
        images = iter([self.dark, self.normal, self.shifted, None, self.shifted2, self.shifted3])

        def fetch(deadline):
            image = next(images)
            if image is None:
                raise TimeoutError()
            if timer.now == 1_000_000_000:
                timer.sleep(.005)
                return timer.reply(image, age=.003)
            return timer.reply(image)

        _, records = self.run_collector(timer, fetch, 6)
        self.assertEqual([r['flow'] for r in records],
                         ['initial', 'texture', 'initial', None, 'initial', 'tracked'])
        self.assertEqual(records[3]['status'], 'network_failure')

    def test_stop_during_attempt_discards_observation_but_preserves_watchdog_failure(self):
        for source_failure, expected in ((False, 'window_closed'), (True, 'watchdog_unavailable')):
            with self.subTest(source_failure=source_failure):
                timer = Clock()
                closed = False
                records = []

                def fetch(deadline):
                    nonlocal closed
                    timer.sleep(.005)
                    closed = True
                    if source_failure:
                        raise WatchdogUnavailable()
                    return timer.reply(self.normal, age=.003)

                result = onboard_camera.collect(
                    records.append, lambda: closed, fetch=fetch, monotonic_ns=timer.monotonic,
                    raw_ns=timer.raw, sleep=timer.sleep)
                self.assertEqual(result, expected)
                status = expected
                self.assertEqual(records, [
                    dict(status=status, flow=None, frame=None, luma=None, contrast=None)])

    def test_watchdog_failure_is_fatal_and_emitted_once(self):
        timer = Clock()

        def fetch(deadline):
            raise WatchdogUnavailable('private')

        result, records = self.run_collector(timer, fetch)
        self.assertEqual(result, 'watchdog_unavailable')
        self.assertEqual(records, [dict(status=result, flow=None, frame=None, luma=None, contrast=None)])

    def test_clock_regression_during_request_is_fatal(self):
        timer = Clock()

        def fetch(deadline):
            reply = timer.reply(self.normal)
            timer.raw_offset -= 1
            return reply

        result, records = self.run_collector(timer, fetch)
        self.assertEqual(result, 'clock_regression')
        self.assertEqual([r['status'] for r in records], [result])

    def test_timestamp_resolution_requires_bracket_on_both_sides(self):
        timer = Clock()
        results = []

        def fetch(deadline):
            if not results:
                timer.sleep(.012)
                return snapshot('21.00', sent=21.004), self.normal
            timer.sleep(.002)
            return timer.reply(self.shifted, age=.004)

        result = onboard_camera.collect(
            results.append, lambda: len(results) == 2, fetch=fetch,
            monotonic_ns=timer.monotonic, raw_ns=timer.raw, sleep=timer.sleep)
        self.assertEqual(result, 'window_closed')
        self.assertEqual([r['status'] for r in results], ['unbracketed', 'observed'])
        self.assertEqual(results[1]['frame']['reason'], 'reference')

    def test_clock_bridge_uses_only_observed_asymmetric_read_bounds(self):
        monotonic = iter([100, 200, 900, 1100, 8000, 8500])
        raw = iter([500, 520, 560])
        bridge = onboard_camera._ClockBridge(lambda: next(monotonic), lambda: next(raw))
        for _ in range(3):
            bridge.observe_raw()
        lower, upper = bridge.bounds(521e-9, 540e-9)
        self.assertAlmostEqual(lower, 900e-9, places=15)
        self.assertAlmostEqual(upper, 8500e-9, places=15)
        self.assertIsNone(bridge.bounds(460e-9, 480e-9))
        self.assertIsNone(bridge.bounds(559e-9, 580e-9))

    def test_missing_clock_cannot_start_acquisition(self):
        timer = Clock()
        result = onboard_camera.collect(
            lambda _: self.fail('no attempt should be made'),
            lambda: False, fetch=lambda _: self.fail('unexpected fetch'),
            monotonic_ns=timer.monotonic, raw_ns=lambda: None, sleep=timer.sleep)
        self.assertEqual(result, 'clock_unavailable')

    def test_regressed_grab_invalidates_camera_time_immediately(self):
        timer = Clock()
        calls = 0

        def fetch(deadline):
            nonlocal calls
            calls += 1
            timer.sleep(.005)
            grab = 21.003 if calls == 1 else 20.923
            return snapshot(f'{grab:.6f}', sent=timer.raw() / 1e9), self.normal

        result, records = self.run_collector(timer, fetch)
        self.assertEqual(result, 'sequence_regressed')
        self.assertEqual([r['status'] for r in records], ['observed', result])

    def test_widened_precision_cannot_regress_emitted_clock_bounds(self):
        timer = Clock()
        calls = 0

        def fetch(deadline):
            nonlocal calls
            calls += 1
            if calls == 2:
                return snapshot('21.024000', sent=21.0245), self.normal
            if calls == 3:
                return snapshot('21.03', sent=21.034), self.shifted
            return timer.reply(self.dark if calls == 1 else self.shifted2)

        _, records = self.run_collector(timer, fetch, 4)
        self.assertEqual([r['status'] for r in records],
                         ['unbracketed', 'observed', 'unbracketed', 'observed'])
        self.assertEqual(records[-1]['frame']['reason'], 'reference')

    def test_bad_raw_read_before_first_attempt(self):
        timer = Clock()

        def unavailable():
            raise OSError('clock access failed')

        for raw in (unavailable, lambda: float('nan'), lambda: 10**1000):
            with self.subTest(raw=raw):
                result = onboard_camera.collect(
                    lambda _: self.fail('no attempt should be made'), lambda: False,
                    fetch=lambda _: self.fail('unexpected fetch'),
                    monotonic_ns=timer.monotonic, raw_ns=raw, sleep=timer.sleep)
                self.assertEqual(result, 'clock_unavailable')

    def test_frozen_clocks_stop_without_spinning(self):
        for frozen_monotonic in (False, True):
            with self.subTest(frozen_monotonic=frozen_monotonic):
                timer = Clock()
                records = []
                result = onboard_camera.collect(
                    records.append, lambda: False, fetch=lambda _: (snapshot('20.990000', sent=20.994), self.normal),
                    monotonic_ns=lambda: 1_000_000_000 if frozen_monotonic else timer.monotonic(),
                    raw_ns=lambda: timer.raw() if frozen_monotonic else 21_000_000_000,
                    sleep=timer.sleep)
                self.assertEqual(result, 'clock_unavailable')
                self.assertLess(len(records), 4)

    def test_bounds_fixed_at_one_hundred_attempts_and_three_seconds(self):
        timer = Clock()

        def failure(deadline):
            raise TimeoutError()

        result, records = self.run_collector(timer, failure)
        self.assertEqual((result, len(records)), ('acquisition_limit', 100))
        timer = Clock()

        def delayed_failure(deadline):
            timer.sleep(deadline - timer.monotonic() / 1e9)
            raise TimeoutError()

        result, records = self.run_collector(timer, delayed_failure)
        self.assertEqual((result, len(records)), ('time_limit', 30))
        self.assertEqual(timer.now, 4_000_000_000)

    def test_shared_deadline_caps_requests_and_polling(self):
        for request_duration in (0, .05):
            with self.subTest(request_duration=request_duration):
                timer = Clock()
                records = []
                requests = []

                def fetch(deadline):
                    requests.append(deadline)
                    timer.sleep(min(request_duration, deadline - timer.monotonic() / 1e9))
                    raise TimeoutError()

                result = onboard_camera.collect(
                    records.append, lambda: False, fetch=fetch, monotonic_ns=timer.monotonic,
                    raw_ns=timer.raw, sleep=timer.sleep, window_deadline=1.011)
                self.assertEqual(result, 'time_limit')
                self.assertEqual(requests, [1.011])
                self.assertEqual(timer.now, 1_011_000_000)

    def test_expired_shared_deadline_skips_acquisition(self):
        timer = Clock()
        result = onboard_camera.collect(
            lambda _: self.fail('unexpected row'), lambda: False,
            fetch=lambda _: self.fail('unexpected fetch'), monotonic_ns=timer.monotonic,
            raw_ns=lambda: self.fail('unexpected raw clock read'), sleep=timer.sleep,
            window_deadline=1)
        self.assertEqual(result, 'time_limit')

    def test_worker_passes_the_shared_deadline_to_real_collector(self):
        connection = MagicMock()
        with patch.object(onboard_camera, 'collect', return_value='time_limit') as collect:
            _camera_worker(connection, None, 5.25)
        self.assertEqual(collect.call_args.kwargs, {'window_deadline': 5.25})
