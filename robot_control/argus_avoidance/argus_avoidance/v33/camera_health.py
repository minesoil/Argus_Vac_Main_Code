"""Bounded, motor-free camera visibility and image-space tracking diagnostic."""

import argparse
from collections import Counter
import http.client
import json
import math
import time

import cv2
import numpy as np

from ..line_preview import check_snapshot_headers, raw_clock
from . import camera_motion
from .passive_preflight import CaptureClockUnavailable, fetch_camera, read_capture_clock
from .point_observer import WatchdogUnavailable


MAX_ATTEMPTS = 100
MAX_SECONDS = 3.
POLL_SECONDS = .025
REQUEST_SECONDS = .10
FRAME_AGE_SECONDS = .050
MAX_JPEG_HEADER = 64 * 1024
NATIVE_WIDTH, NATIVE_HEIGHT = 640, 480
JPEG_FRAME_MARKERS = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
                      0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}


def check_native_jpeg(jpeg):
    """Check the native frame header before calling the image decoder."""
    if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
        raise ValueError('Invalid JPEG markers')
    stop = min(len(jpeg), MAX_JPEG_HEADER)
    index = 2
    native = False
    while index + 4 <= stop and jpeg[index] == 0xFF:
        while index + 1 < stop and jpeg[index + 1] == 0xFF:
            index += 1
        if index + 4 > stop:
            break
        marker = jpeg[index + 1]
        length = int.from_bytes(jpeg[index + 2:index + 4], 'big')
        next_marker = index + 2 + length
        if length < 2 or next_marker > stop:
            break
        if marker in JPEG_FRAME_MARKERS:
            if native or marker not in (0xC0, 0xC1, 0xC2) or length < 8:
                raise ValueError('Invalid JPEG frame header')
            precision = jpeg[index + 4]
            height = int.from_bytes(jpeg[index + 5:index + 7], 'big')
            width = int.from_bytes(jpeg[index + 7:index + 9], 'big')
            if precision != 8 or (width, height) != (NATIVE_WIDTH, NATIVE_HEIGHT):
                raise ValueError('Unsupported JPEG frame; camera must provide native 640x480')
            native = True
        if marker == 0xDA:
            if native:
                return
            break
        index = next_marker
    raise ValueError('Missing or malformed JPEG frame header')


def decode_frame(jpeg):
    check_native_jpeg(jpeg)
    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8),
                         cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    if frame is None or frame.shape != (NATIVE_HEIGHT, NATIVE_WIDTH, 3) or frame.dtype != np.uint8:
        raise ValueError('Invalid native camera frame')
    return frame


def percentiles(values, quantiles):
    return np.round(np.percentile(values, quantiles), 3).tolist() if values else None


def observe(fetch, *, attempts, seconds, clock=time.monotonic, capture_clock=raw_clock,
            wait=time.sleep, cancelled=lambda: False):
    if type(attempts) is not int or not 1 <= attempts <= MAX_ATTEMPTS:
        raise ValueError('Invalid acquisition count')
    if not math.isfinite(seconds) or not 0 < seconds <= MAX_SECONDS:
        raise ValueError('Invalid runtime')

    tracker = camera_motion.Tracker(lambda: read_capture_clock(capture_clock))
    counts, flow_counts = Counter(), Counter()
    lumas, contrasts, shifts, speeds, inliers = [], [], [], [], []
    first_grab = last_grab = None
    end = clock() + seconds
    termination = 'acquisition_limit'
    try:
        for index in range(attempts):
            start = clock()
            if cancelled():
                termination = 'cancelled'
                break
            if start >= end:
                termination = 'time_limit'
                break
            deadline = min(end, start + REQUEST_SECONDS)
            counts['attempts'] += 1
            status, observation = sample(fetch, deadline, clock, capture_clock, tracker, last_grab)
            if cancelled():
                termination = 'cancelled'
                break
            counts[status] += 1
            if status in ('watchdog_unavailable', 'capture_clock_unavailable'):
                termination = status
                break
            if status == 'observed':
                grab, median, contrast, motion = observation
                if first_grab is None:
                    first_grab = grab
                last_grab = grab
                lumas.append(median)
                contrasts.append(contrast)
                flow_counts[motion.reason] += 1
                if motion.reason == 'tracked':
                    shift = math.hypot(motion.dx_px, motion.dy_px)
                    shifts.append(shift)
                    speeds.append(shift / motion.dt_s)
                    inliers.append(motion.inliers)
            elif status != 'duplicate_poll':
                tracker.reject(status)
            now = clock()
            if now >= end:
                termination = 'time_limit'
                break
            delay = min(start + POLL_SECONDS, end) - now
            if delay > 0 and index + 1 < attempts:
                wait(delay)
    except KeyboardInterrupt:
        termination = 'cancelled'

    return dict(status='HOLD', drive_enabled=False, termination=termination,
                captures=dict(sorted(counts.items())), grab_clock='CLOCK_MONOTONIC_RAW',
                first_grab_s=first_grab, last_grab_s=last_grab,
                lower_strip_luma_median_p05_p50_p95=percentiles(lumas, (5, 50, 95)),
                lower_strip_contrast_p95_minus_p05_p50_p95=percentiles(contrasts, (50, 95)),
                image_space_tracking=dict(counts=dict(sorted(flow_counts.items())),
                                          shift_px_p50_p95=percentiles(shifts, (50, 95)),
                                          speed_px_s_p50_p95=percentiles(speeds, (50, 95)),
                                          inliers_p50_p95=percentiles(inliers, (50, 95))),
                wheel_motion='unverified')


def sample(fetch, deadline, clock, capture_clock, tracker, last_grab):
    try:
        headers, jpeg = fetch(deadline)
        now_raw = read_capture_clock(capture_clock)
        grab = check_snapshot_headers(headers, now_raw, max_age_s=FRAME_AGE_SECONDS)
        if clock() >= deadline or grab > now_raw:
            return 'late_or_future', None
        if grab == last_grab:
            return 'duplicate_poll', None
        if last_grab is not None and grab < last_grab:
            return 'sequence_regressed', None
        frame = decode_frame(jpeg)
        if clock() >= deadline or not 0 <= read_capture_clock(capture_clock) - grab <= FRAME_AGE_SECONDS:
            return 'late_or_future', None
        flow = tracker.update(frame, grab)
        if clock() >= deadline or flow.reason in ('stale', 'late'):
            return 'late_or_future', None
        gray = cv2.cvtColor(frame[320:], cv2.COLOR_BGR2GRAY)
        low, median, high = np.percentile(gray, (5, 50, 95))
        if clock() >= deadline or not 0 <= read_capture_clock(capture_clock) - grab <= FRAME_AGE_SECONDS:
            return 'late_or_future', None
    except (OSError, http.client.HTTPException):
        return 'network_failure', None
    except WatchdogUnavailable:
        return 'watchdog_unavailable', None
    except CaptureClockUnavailable:
        return 'capture_clock_unavailable', None
    except (ValueError, cv2.error):
        return 'invalid_capture', None
    return 'observed', (grab, median, high - low, flow)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--attempts', type=int, default=80)
    parser.add_argument('--seconds', type=float, default=2.)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    try:
        report = observe(lambda deadline: fetch_camera(deadline, include_image=True),
                         attempts=args.attempts, seconds=args.seconds)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(report, allow_nan=False))


if __name__ == '__main__':
    main()
