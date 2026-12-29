"""Compare concurrent onboard sensor observations during one stopped session."""

import argparse
from collections import Counter
from contextlib import ExitStack, contextmanager
from dataclasses import replace
import json
import math
import re
from pathlib import Path
import signal
import threading
import time

from . import overlap, stationary_shadow


UNVERIFIED = ('wheel_motion', 'wheel_rest', 'stop_request_time', 'camera_exposure_time',
              'laser_measurement_time', 'braking_distance')
CAMERA_WINDOW_ENDS = ('window_closed', 'acquisition_limit', 'time_limit')
INVALID_CAMERA_TIMING = (
    'sequence_regressed', 'watchdog_unavailable', 'capture_clock_unavailable',
    'clock_unavailable', 'clock_invalid', 'clock_regression',
)
SOURCE_ERRORS = (OSError, ImportError, ValueError, RuntimeError, OverflowError, RecursionError)


def open_camera(cancelled):
    from .camera_session import CameraSession

    return CameraSession(cancelled)


def camera_service_identity():
    state = stationary_shadow.service_properties(
        'argus-camera.service', 'LoadState', 'ActiveState', 'MainPID', 'InvocationID',
    )
    pid = state.get('MainPID', '')
    invocation = state.get('InvocationID', '')
    if (state.get('LoadState') != 'loaded' or state.get('ActiveState') != 'active'
            or not re.fullmatch(r'[0-9]{1,10}', pid) or not 0 < int(pid) <= 2**31 - 1
            or not re.fullmatch(r'[0-9a-fA-F]{32}', invocation) or int(invocation, 16) == 0):
        return None
    return int(pid), invocation.lower()


def value_range(values):
    finite = [value for value in values if type(value) in (int, float) and math.isfinite(value)]
    return [round(min(finite), 3), round(max(finite), 3)] if finite else None


def camera_evidence(rows, termination):
    frames = []
    capture_counts = Counter()
    flow_counts = Counter()
    failed_attempts = []
    lost_capture = False
    for attempt, row in enumerate(rows, 1):
        status = row['status']
        flow = row['flow']
        capture_counts[status] += 1
        if flow is not None:
            flow_counts[flow] += 1
        if status not in ('duplicate_poll', 'window_closed') and (status != 'observed'
                                          or flow not in ('initial', 'reference', 'tracked')):
            failure = dict(attempt=attempt, status=status)
            if flow is not None:
                failure['flow'] = flow
            failed_attempts.append(failure)
        if status != 'observed' or row['frame'] is None:
            if status != 'duplicate_poll':
                lost_capture = True
            continue
        frame = overlap.Frame(**row['frame'])
        expected_reason = 'reference' if flow in ('initial', 'gap') else flow
        if frame.reason != expected_reason:
            raise ValueError('camera flow and timing disagree')
        if lost_capture and frame.reason == 'tracked':
            frame = replace(frame, reason='unpaired_after_capture_error', dx_px=None, dy_px=None)
        lost_capture = False
        frames.append(frame)

    report = dict(
        termination=termination, capture_counts=dict(capture_counts), flow_counts=dict(flow_counts),
        failed_attempts=failed_attempts,
        clock_interval_width_ms_range=value_range(
            (frame.latest - frame.earliest) * 1000 for frame in frames),
        luma_range=value_range(row['luma'] for row in rows),
        contrast_range=value_range(row['contrast'] for row in rows),
    )
    return frames, report


def diagnostics(reason, lidar=None, camera=None, matches=None, *, camera_lead_ms=0,
                budget_remaining_after_last_scan_ms=None):
    lidar = {} if lidar is None else lidar
    if camera is None:
        _, camera = camera_evidence((), 'not_started')
    return dict(
        status='HOLD', drive_enabled=False, reason=reason, camera_lead_ms=camera_lead_ms,
        budget_remaining_after_last_scan_ms=budget_remaining_after_last_scan_ms,
        timing_basis='lidar_software_decode_and_camera_software_grab', unverified=list(UNVERIFIED),
        lidar=dict(reason=lidar.get('reason'), termination=lidar.get('termination'),
                   counts=lidar.get('counts', {}), timing=lidar.get('timing', {}),
                   stationary=lidar.get('stationary'),
                   same_stopped_session=reason != 'cancelled' and lidar.get('same_stopped_session') is True),
        camera=camera, overlap=matches,
    )


def run(profile, *, manual_socket, manual_cert, cancelled=lambda: False, camera_lead_ms=0):
    if type(camera_lead_ms) is not int or camera_lead_ms not in (0, 200):
        return diagnostics('invalid_arguments')

    deadline = last_scan_at = None

    def finish(reason, lidar=None, camera=None, matches=None):
        remaining = None if last_scan_at is None else round(1000 * (deadline - last_scan_at), 3)
        return diagnostics(reason, lidar, camera, matches, camera_lead_ms=camera_lead_ms,
                           budget_remaining_after_last_scan_ms=remaining)

    if cancelled():
        return finish('cancelled')
    if profile is None or manual_socket is None or manual_cert is None:
        return finish('invalid_arguments')
    try:
        pose = stationary_shadow.read_pose(profile)
    except SOURCE_ERRORS:
        return finish('invalid_private_profile')
    except KeyboardInterrupt:
        return finish('cancelled')

    sweeps = []
    camera = None
    camera_fault = None
    camera_service = 'not_checked'
    lidar = None

    def accept_sweep(sequence, started, finished):
        nonlocal last_scan_at
        last_scan_at = time.monotonic()
        sweeps.append(overlap.Sweep(sequence, started, finished))

    @contextmanager
    def observation_scope():
        nonlocal camera, camera_fault, camera_service, deadline
        before = camera_service_identity()
        deadline = time.monotonic() + 3.
        if before is None or cancelled():
            camera_service = 'unverified'
            yield stationary_shadow.ObservationWindow(accept_sweep, deadline)
            return
        cleanup = ExitStack()
        try:
            try:
                camera = cleanup.enter_context(open_camera(cancelled))
                if camera.deadline is not None:
                    deadline = camera.deadline
                if camera_lead_ms and camera.ready_at is not None:
                    lead_until = min(camera.ready_at + camera_lead_ms / 1000, deadline)
                    while not cancelled():
                        remaining = lead_until - time.monotonic()
                        if remaining <= 0:
                            break
                        time.sleep(min(.01, remaining))
            except SOURCE_ERRORS:
                camera_fault = 'startup_failed'
            yield stationary_shadow.ObservationWindow(accept_sweep, deadline)
        finally:
            try:
                cleanup.close()
            except SOURCE_ERRORS:
                camera_fault = 'cleanup_failed'
            after = None if cancelled() else camera_service_identity()
            camera_service = ('unverified' if after is None else
                              'same' if before == after else 'changed')

    try:
        lidar = stationary_shadow.run_manual_socket(
            manual_socket, pose, True, cancelled, manual_cert=manual_cert,
            observation_scope=observation_scope,
        )
    except KeyboardInterrupt:
        reason = 'cancelled'
    except SOURCE_ERRORS:
        reason = 'lidar_observation_failed'
    else:
        reason = lidar['reason']

    rows = () if camera is None else camera.rows
    termination = camera_fault or ('not_started' if camera is None else camera.termination)
    if not isinstance(termination, str):
        termination = 'collection_failed'
    try:
        frames, camera_report = camera_evidence(rows, termination)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        frames, camera_report = camera_evidence((), 'invalid_camera_evidence')

    camera_report['service_identity'] = camera_service
    if cancelled() or reason == 'cancelled' or termination == 'cancelled':
        return finish('cancelled', lidar, camera_report)
    if reason != 'stationary_observations':
        return finish(reason, lidar, camera_report)
    if lidar.get('same_stopped_session') is not True:
        return finish('controller_stop_unverified', lidar, camera_report)
    if len(sweeps) != stationary_shadow.SWEEP_ATTEMPTS:
        return finish('partial_lidar_timing', lidar, camera_report)
    if camera_service != 'same':
        return finish('camera_service_' + camera_service, lidar, camera_report)
    if camera_report['termination'] not in CAMERA_WINDOW_ENDS:
        return finish('camera_' + camera_report['termination'], lidar, camera_report)
    if any(status in camera_report['capture_counts'] for status in INVALID_CAMERA_TIMING):
        return finish('camera_timing_unverified', lidar, camera_report)
    if not frames:
        return finish('camera_feed_unavailable', lidar, camera_report)
    try:
        attempts = ((row['status'], row['flow'], row['status'] == 'observed' and row['frame'] is not None)
                    for row in rows)
        matches = overlap.compare(sweeps, frames, ready_at=camera.ready_at, attempts=attempts)
    except (TypeError, ValueError, OverflowError):
        return finish('cancelled' if cancelled() else 'invalid_overlap_timing', lidar, camera_report)

    if not matches['counts']['proven_pairs']:
        reason = 'overlap_unproven'
    elif camera_report['failed_attempts']:
        reason = 'partial_camera_observations'
    else:
        reason = 'overlap_observed'
    if cancelled():
        return finish('cancelled', lidar, camera_report)
    return finish(reason, lidar, camera_report, matches)


def format_brief(report):
    def label(value):
        return value.replace('_', ' ') if value else 'not started'

    lidar = report['lidar']
    camera = report['camera']
    captures = camera['capture_counts']
    capture_failures = sum(count for status, count in captures.items()
                           if status not in ('observed', 'duplicate_poll', 'window_closed'))
    tracked = camera['flow_counts'].get('tracked', 0)
    tracking_failures = Counter({reason: count for reason, count in camera['flow_counts'].items()
                                if reason not in ('initial', 'reference', 'tracked')})
    tracking = 'none'
    if tracking_failures:
        reason, count = tracking_failures.most_common(1)[0]
        tracking = f'{label(reason)} ({count})'
    if camera['failed_attempts']:
        tracking += f" | First failed attempt {camera['failed_attempts'][0]['attempt']}"
    lines = [
        f"HOLD | Drive disabled | {label(report['reason'])}",
        f"LiDAR | {lidar['counts'].get('accepted_observations', 0)}/"
        f"{stationary_shadow.SWEEP_ATTEMPTS} scans accepted | {label(lidar['reason'])} "
        f"({label(lidar['termination'])})",
        f"Camera | Tracked frames {tracked} | Capture failures {capture_failures} | "
        f"{label(camera['termination'])}",
        f'Most common tracking issue | {tracking}',
    ]
    if report['overlap'] is None:
        lines.append('Software timing | Overlap unavailable')
    else:
        counts = report['overlap']['counts']
        lines.append(f"Software timing | Scans with a tracked pair {counts['proven_sweeps']}, "
                     f"{counts['ambiguous_sweeps']} uncertain, {counts['missing_sweeps']} missing")
        changes = report['overlap']['pixel_changes']
        if changes:
            peak = max(math.hypot(pair['dx_px'], pair['dy_px']) for pair in changes)
            lines[-1] += f' | Peak image shift {peak:.2f} px'
    lines.append('Wheel motion and braking unverified.')
    return '\n'.join(lines)


class ReportParser(argparse.ArgumentParser):
    def error(self, message):
        print(json.dumps(diagnostics('invalid_arguments'), allow_nan=False))
        self.exit(2)


def main(argv=None):
    parser = ReportParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--manual-socket', type=Path, required=True)
    parser.add_argument('--manual-cert', type=Path, required=True)
    parser.add_argument('--read-cache', action='store_true', required=True)
    parser.add_argument('--camera-lead-ms', choices=('0', '200'), default='0',
                        help='Start LiDAR immediately or allow a 200 ms camera lead')
    parser.add_argument('--brief', action='store_true', help='Print a short plain-text report')
    args = parser.parse_args(argv)

    cancelled = threading.Event()
    previous = {sig: signal.signal(sig, lambda *_: cancelled.set())
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        report = run(args.profile, manual_socket=args.manual_socket,
                     manual_cert=args.manual_cert, cancelled=cancelled.is_set,
                     camera_lead_ms=int(args.camera_lead_ms))
    except KeyboardInterrupt:
        report = diagnostics('cancelled', camera_lead_ms=int(args.camera_lead_ms))
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    print(format_brief(report) if args.brief else json.dumps(report, allow_nan=False))
    return int(report['reason'] != 'overlap_observed')


if __name__ == '__main__':
    raise SystemExit(main())
