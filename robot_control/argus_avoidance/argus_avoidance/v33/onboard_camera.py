"""Bounded camera observations for the stopped onboard timing check."""

from collections import deque
from dataclasses import asdict
from decimal import Decimal, InvalidOperation
from hashlib import blake2s
import math
import time

import cv2

from . import camera_health, camera_motion
from .overlap import Frame, MAX_RAW_GAP_SECONDS

_NS_PER_SECOND = 1_000_000_000
_CLOCK_POLL_SECONDS = .003
_FATAL_CAPTURE = {'watchdog_unavailable', 'capture_clock_unavailable', 'sequence_regressed'}
_GRAB_HEADER = 'x-ustreamer-grab-timestamp'


class _ClockError(Exception):
    """A clock lost validity during this observation."""


def _raw_ns():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


class _ClockBridge:
    def __init__(self, monotonic_ns, raw_ns):
        self.monotonic_ns = monotonic_ns
        self.raw_ns = raw_ns
        self.samples = deque(maxlen=64)
        self.last_mono = -1
        self.raw_since = None

    @staticmethod
    def _read(clock):
        try:
            stamp = clock()
        except (AttributeError, OSError, RuntimeError) as error:
            raise _ClockError('clock_unavailable') from error
        if type(stamp) is not int or not 0 <= stamp < 2**63:
            raise _ClockError('clock_unavailable')
        return stamp

    def _monotonic_ns(self):
        now = self._read(self.monotonic_ns)
        if now < self.last_mono:
            raise _ClockError('clock_regression')
        self.last_mono = now
        return now

    def monotonic(self):
        return self._monotonic_ns() / _NS_PER_SECOND

    def observe_raw(self):
        before = self._monotonic_ns()
        raw = self._read(self.raw_ns)
        if self.samples and raw < self.samples[-1][1]:
            raise _ClockError('clock_regression')
        after = self._monotonic_ns()
        if not self.samples or raw > self.samples[-1][1]:
            self.raw_since = after
        elif before - self.raw_since > camera_health.FRAME_AGE_SECONDS * _NS_PER_SECOND:
            raise _ClockError('clock_unavailable')
        self.samples.append((before, raw, after))
        return raw / _NS_PER_SECOND

    def bounds(self, lower, upper):
        """Bracket the whole reported RAW interval with actual clock reads."""
        earliest = None
        for before, raw, after in self.samples:
            raw_s = raw / _NS_PER_SECOND
            if raw_s < lower:
                earliest = before / _NS_PER_SECOND
            elif raw_s > upper:
                if earliest is None:
                    break
                return (math.nextafter(earliest, -math.inf),
                        math.nextafter(after / _NS_PER_SECOND, math.inf))
        return None


def _stamp_interval(grab, text):
    # Allow one full printed unit for decimal rounding or truncation, with a
    # one-microsecond floor, and round the floating-point endpoints outward.
    try:
        exponent = Decimal(text).as_tuple().exponent
    except (InvalidOperation, TypeError, ValueError):
        return None
    if type(exponent) is not int or exponent > 0:
        return None
    tolerance = 10. ** max(-6, exponent)
    return (math.nextafter(grab - tolerance, -math.inf),
            math.nextafter(grab + tolerance, math.inf))


class _Tracker:
    """Keep a single crop for fitting, plus up to one fingerprint per attempt."""

    def __init__(self, capture_clock):
        self.capture_clock = capture_clock
        self.header = None
        self.interval = None
        self.previous = None
        self.fingerprints = set()

    def reject(self):
        self.previous = None

    def update(self, frame, grab):
        self.interval = _stamp_interval(grab, self.header)
        crop = cv2.cvtColor(frame[320:], cv2.COLOR_BGR2GRAY)
        fingerprint = blake2s(memoryview(crop)).digest()
        repeated = fingerprint in self.fingerprints
        self.fingerprints.add(fingerprint)

        previous = self.previous
        self.reject()
        if repeated:
            return camera_motion.Flow('possible_freeze')
        if self.interval is None:
            return camera_motion.Flow('initial')
        if previous is None:
            self.previous = (crop, grab, self.interval)
            return camera_motion.Flow('initial')
        old_crop, old_grab, old_interval = previous
        if (self.interval[1] - old_interval[0] > MAX_RAW_GAP_SECONDS
                or self.interval[0] <= old_interval[1]):
            self.previous = (crop, grab, self.interval)
            return camera_motion.Flow('gap')
        try:
            flow = camera_motion.estimate(old_crop, crop, grab - old_grab)
        except cv2.error:
            return camera_motion.Flow('opencv')
        if not 0 <= self.capture_clock() - grab <= camera_health.FRAME_AGE_SECONDS:
            return camera_motion.Flow('late')
        if flow.reason == 'tracked':
            self.previous = (crop, grab, self.interval)
        return flow


def collect(emit, stopped, *, fetch=None, monotonic_ns=time.monotonic_ns,
            raw_ns=None, sleep=time.sleep, window_deadline=None):
    """Emit at most one bounded record per attempt in the camera child."""
    if stopped():
        return 'window_closed'
    cv2.setNumThreads(1)
    if fetch is None:
        def fetch(deadline):
            return camera_health.fetch_camera(deadline, include_image=True)

    clock = _ClockBridge(monotonic_ns, _raw_ns if raw_ns is None else raw_ns)
    tracker = _Tracker(clock.observe_raw)

    def snapshot(deadline):
        headers, jpeg = fetch(deadline)
        values = {key.lower(): value for key, value in headers.items()}
        tracker.header = values.get(_GRAB_HEADER)
        online = str(values.get('x-ustreamer-online', '')).strip().lower() == 'true'
        if last_grab is not None and online:
            try:
                grab = float(tracker.header)
            except (TypeError, ValueError):
                pass
            else:
                # Check sequence first, even if freshness will also fail.
                if 0 <= grab < last_grab:
                    raise _ClockError('sequence_regressed')
        return headers, jpeg

    last_grab = last_bounds = None
    try:
        end = clock.monotonic() + camera_health.MAX_SECONDS
        if window_deadline is not None:
            end = min(end, window_deadline)
        for index in range(camera_health.MAX_ATTEMPTS):
            if stopped():
                return 'window_closed'
            start = clock.monotonic()
            if start >= end:
                return 'time_limit'
            clock.observe_raw()
            deadline = min(end, start + camera_health.REQUEST_SECONDS)
            try:
                status, observation = camera_health.sample(
                    snapshot, deadline, clock.monotonic, clock.observe_raw, tracker, last_grab)
                if status not in _FATAL_CAPTURE:
                    now_raw = clock.observe_raw()
            except _ClockError as error:
                emit(dict(status=str(error), flow=None, frame=None, luma=None, contrast=None))
                return str(error)

            record = dict(status=status, flow=None, frame=None, luma=None, contrast=None)
            if status in _FATAL_CAPTURE:
                emit(record)
                return status
            if stopped():
                if status == 'observed':
                    record['status'] = 'window_closed'
                emit(record)
                return 'window_closed'

            if status == 'observed':
                last_grab, luma, contrast, flow = observation
                interval = tracker.interval
                bounds = clock.bounds(*interval) if interval is not None else None
                record.update(flow=flow.reason, luma=float(luma), contrast=float(contrast))
                if interval is not None and (interval[0] < now_raw - camera_health.FRAME_AGE_SECONDS
                                             or interval[1] > now_raw):
                    record.update(status='late_or_future', flow=None, luma=None, contrast=None)
                    tracker.reject()
                elif bounds is None or (last_bounds is not None
                                        and (bounds[0] < last_bounds[0] or bounds[1] < last_bounds[1]
                                             or bounds[1] <= last_bounds[0])):
                    record['status'] = 'unbracketed'
                    tracker.reject()
                else:
                    reason = ('reference' if flow.reason in ('initial', 'gap') else flow.reason)
                    record['frame'] = asdict(Frame(last_grab, *bounds, reason, flow.dx_px, flow.dy_px))
                    last_bounds = bounds
            elif status != 'duplicate_poll':
                tracker.reject()
            emit(record)

            if clock.monotonic() >= end:
                return 'time_limit'
            if index + 1 < camera_health.MAX_ATTEMPTS:
                following = min(start + camera_health.POLL_SECONDS, end)
                while not stopped():
                    now = clock.monotonic()
                    if now >= following:
                        break
                    sleep(min(_CLOCK_POLL_SECONDS, following - now))
                    if not stopped():
                        clock.observe_raw()
                        if clock.monotonic() == now:
                            raise _ClockError('clock_unavailable')
    except _ClockError as error:
        return str(error)

    return 'window_closed' if stopped() else 'acquisition_limit'
