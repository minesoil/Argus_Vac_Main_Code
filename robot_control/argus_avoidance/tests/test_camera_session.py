import multiprocessing
import os
import time
import unittest
from unittest.mock import patch

from argus_avoidance.v33.camera_session import CameraSession


def collect_until_stopped(emit, stopped):
    emit({"grab": 1})
    emit({"grab": 2})
    while not stopped():
        time.sleep(0.005)
    return "window_closed"


def raise_after_row(emit, stopped):
    emit({"grab": 1})
    raise RuntimeError("private error")


def hang_after_row(emit, stopped):
    emit({"grab": 1})
    time.sleep(60)


def exit_without_row(emit, stopped):
    os._exit(1)


def exit_after_row(emit, stopped):
    emit({"grab": 1})
    os._exit(1)


def clock_failure(emit, stopped):
    return "clock_regression"


def collect_full_rows(emit, stopped):
    for _ in range(100):
        emit({"grab": float.fromhex("0x1.fffffffffffffp1023"), "payload": [0.0] * 117})
    return "acquisition_limit"


def exceed_row_limit(emit, stopped):
    for index in range(101):
        emit({"grab": index})
    return "acquisition_limit"


class CameraSessionTest(unittest.TestCase):
    def setUp(self):
        self.original_children = {child.pid for child in multiprocessing.active_children()}

    def tearDown(self):
        children = {child.pid for child in multiprocessing.active_children()}
        self.assertFalse(children - self.original_children)

    def test_stopped_window_preserves_rows_in_order(self):
        before = time.monotonic()
        with CameraSession(lambda: False, collector=collect_until_stopped) as camera:
            self.assertIsNone(camera.termination)
            self.assertGreaterEqual(camera.deadline, before + 3)
            self.assertLessEqual(camera.deadline - 3, camera.ready_at)
            self.assertLessEqual(camera.ready_at, time.monotonic())
        self.assertEqual(camera.rows, [{"grab": 1}, {"grab": 2}])
        self.assertEqual(camera.termination, "window_closed")

    def test_worker_failure_preserves_partial_evidence(self):
        with CameraSession(lambda: False, collector=raise_after_row) as camera:
            pass
        self.assertEqual(camera.rows, [{"grab": 1}])
        self.assertEqual(camera.termination, "collection_failed")

    def test_hanging_worker_is_stopped_without_losing_its_row(self):
        started = time.monotonic()
        with CameraSession(lambda: False, collector=hang_after_row, stop_timeout=0.2) as camera:
            pass
        self.assertLess(time.monotonic() - started, 4)
        self.assertEqual(camera.rows, [{"grab": 1}])
        self.assertEqual(camera.termination, "stop_timeout")

    def test_failed_startup_is_reported(self):
        with patch("argus_avoidance.v33.camera_session.multiprocessing.get_context") as context:
            context.side_effect = OSError("spawn failed")
            with patch("argus_avoidance.v33.camera_session.time.monotonic", return_value=20):
                with CameraSession(lambda: False) as camera:
                    self.assertEqual(camera.deadline, 23)
                    self.assertIsNone(camera.ready_at)
        self.assertEqual(camera.rows, [])
        self.assertEqual(camera.termination, "startup_failed")

    def test_ready_timeout_cannot_outlast_acquisition_deadline(self):
        with patch.object(CameraSession, "_start"), patch.object(CameraSession, "_await_ready") as wait:
            with patch("argus_avoidance.v33.camera_session.time.monotonic", return_value=20):
                with CameraSession(lambda: False, startup_timeout=10):
                    wait.assert_called_once_with(23)

    def test_child_crash_before_first_row_is_reported(self):
        with CameraSession(lambda: False, collector=exit_without_row) as camera:
            pass
        self.assertEqual(camera.rows, [])
        self.assertEqual(camera.termination, "collection_failed")

    def test_child_crash_preserves_last_complete_row(self):
        with CameraSession(lambda: False, collector=exit_after_row) as camera:
            pass
        self.assertEqual(camera.rows, [{"grab": 1}])
        self.assertEqual(camera.termination, "collection_failed")

    def test_clock_failure_before_first_row_is_preserved(self):
        with CameraSession(lambda: False, collector=clock_failure) as camera:
            pass
        self.assertEqual(camera.rows, [])
        self.assertEqual(camera.termination, "clock_regression")

    def test_full_burst_fits_before_parent_reads_rows(self):
        with CameraSession(lambda: False, collector=collect_full_rows) as camera:
            camera._process.join(2)
            self.assertFalse(camera._process.is_alive())
            self.assertEqual(camera.rows, [])
        self.assertEqual(len(camera.rows), 100)
        self.assertEqual(camera.termination, "acquisition_limit")

    def test_ready_handshake_is_bounded(self):
        with CameraSession(
            lambda: False, collector=hang_after_row, startup_timeout=0, stop_timeout=0.2
        ) as camera:
            pass
        self.assertEqual(camera.rows, [])
        self.assertEqual(camera.termination, "startup_timeout")

    def test_cancellation_during_startup(self):
        checks = iter((False, True))
        started = time.monotonic()
        with CameraSession(
            lambda: next(checks, True), collector=hang_after_row, stop_timeout=0.2
        ) as camera:
            pass
        self.assertLess(time.monotonic() - started, 1)
        self.assertEqual(camera.rows, [])
        self.assertEqual(camera.termination, "cancelled")

    def test_row_limit_is_enforced(self):
        with CameraSession(lambda: False, collector=exceed_row_limit) as camera:
            pass
        self.assertEqual(camera.rows, [{"grab": index} for index in range(100)])
        self.assertEqual(camera.termination, "collection_failed")

    def test_context_body_exception_propagates(self):
        with self.assertRaisesRegex(RuntimeError, "body"):
            with CameraSession(lambda: False, collector=collect_until_stopped) as camera:
                raise RuntimeError("body")
        self.assertEqual(camera.termination, "window_closed")
