"""Motor-free preflight for the running manual33 sensor feeds."""

import argparse
from collections import Counter
import http.client
import json
from pathlib import Path
import time

from ..line_preview import check_snapshot_headers, raw_clock
from . import point_observer


CAMERA_ATTEMPTS = 4
CAMERA_SECONDS = .75
CAMERA_REQUEST_SECONDS = .25
CAMERA_POLL_SECONDS = .10
CAMERA_MAX_BODY = 4 * 1024 * 1024
CAMERA_HEADERS = ('x-ustreamer-online', 'x-ustreamer-grab-timestamp',
                  'x-ustreamer-send-timestamp')
UNVERIFIED = ('exact_c1_sweep_start_and_finish', 'independent_wheel_motion',
              'physical_braking', 'heading_calibration', 'operator_supervision',
              'physical_drive_power_isolation', 'cutoff_and_obstacle_guard')


class CaptureClockUnavailable(RuntimeError):
    """The camera timestamps cannot be compared to a local RAW clock."""


def snapshot_response(response):
    jpeg = point_observer.response_body(response, max_body=CAMERA_MAX_BODY,
                                        content_type='image/jpeg')
    if not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
        raise ValueError('Invalid JPEG markers')
    headers = {}
    for key, value in response.getheaders():
        key = key.lower()
        if key in CAMERA_HEADERS:
            if key in headers:
                raise ValueError('Repeated camera metadata')
            headers[key] = value
    return headers, jpeg


def camera_response(response):
    headers, _ = snapshot_response(response)
    return headers


def fetch_camera(deadline, *, include_image=False):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError
    connection = http.client.HTTPConnection('127.0.0.1', 8080, timeout=remaining / 2)
    reader = snapshot_response if include_image else camera_response
    return point_observer.bounded_get(connection, '/snapshot', {'Cache-Control': 'no-cache'},
                                      deadline, reader)


def read_capture_clock(capture_clock):
    try:
        return capture_clock()
    except RuntimeError as error:
        raise CaptureClockUnavailable from error


def camera_evidence(fetch, *, clock=time.monotonic, capture_clock=raw_clock, wait=time.sleep,
                    cancelled=lambda: False):
    counts = Counter()
    grabs, ages = [], []
    end = clock() + CAMERA_SECONDS
    termination = 'acquisition_limit'
    try:
        for index in range(CAMERA_ATTEMPTS):
            start = clock()
            if cancelled():
                termination = 'cancelled'
                break
            if start >= end:
                termination = 'time_limit'
                break
            deadline = min(end, start + CAMERA_REQUEST_SECONDS)
            counts['attempts'] += 1
            try:
                headers = fetch(deadline)
                now_raw = read_capture_clock(capture_clock)
                grab = check_snapshot_headers(headers, now_raw)
                if clock() >= deadline or grab > now_raw:
                    status = 'late_or_future'
                elif grabs and grab <= grabs[-1]:
                    status = 'duplicate_or_regressed'
                else:
                    status = 'accepted'
            except (OSError, http.client.HTTPException):
                status = 'network_failure'
            except ValueError:
                status = 'invalid_response'
            except point_observer.WatchdogUnavailable:
                status = 'watchdog_unavailable'
            except CaptureClockUnavailable:
                status = 'capture_clock_unavailable'
            if cancelled():
                termination = 'cancelled'
                break
            counts[status] += 1
            if status in ('watchdog_unavailable', 'capture_clock_unavailable'):
                termination = status
                break
            if status == 'accepted':
                grabs.append(grab)
                ages.append(1000 * (now_raw - grab))
            now = clock()
            if now >= end:
                termination = 'time_limit'
                break
            delay = min(start + CAMERA_POLL_SECONDS, end) - now
            if delay > 0 and index + 1 < CAMERA_ATTEMPTS:
                wait(delay)
    except KeyboardInterrupt:
        termination = 'cancelled'

    status = 'timestamps_observed' if len(grabs) >= 2 else 'single_timestamp_observed' if grabs else 'unavailable'
    return dict(status=status, termination=termination, counts=dict(sorted(counts.items())),
                grab_clock='CLOCK_MONOTONIC_RAW', first_grab_s=grabs[0] if grabs else None,
                last_grab_s=grabs[-1] if grabs else None,
                max_grab_age_ms=round(max(ages), 3) if ages else None,
                image_quality='unassessed', motion_tracking='unassessed')


def run(cert, *, attempts, seconds):
    try:
        context = point_observer.trust_context(cert)
    except (OSError, ValueError):
        lidar = point_observer.Observer().summary('trust_unavailable')
    else:
        with point_observer.PointsReader(context) as reader:
            lidar = point_observer.observe(reader.read, attempts=attempts, seconds=seconds,
                                           discard=reader.close)
    camera = camera_evidence(fetch_camera, cancelled=lambda: lidar['termination'] == 'cancelled')
    return dict(status='HOLD', drive_enabled=False, lidar=lidar, camera=camera,
                timestamped_navigation_shadow='unavailable',
                unverified=list(UNVERIFIED))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cert', type=Path, required=True, help='Trust certificate for Argus')
    parser.add_argument('--attempts', type=int, default=12)
    parser.add_argument('--seconds', type=float, default=3., help='LiDAR observation time limit')
    args = parser.parse_args()
    try:
        report = run(args.cert, attempts=args.attempts, seconds=args.seconds)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(report, allow_nan=False))


if __name__ == '__main__':
    main()
