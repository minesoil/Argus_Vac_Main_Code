"""Check stationary C1 sweeps without opening a motor controller."""

import argparse
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import socket
import stat
import subprocess
from tempfile import TemporaryDirectory
import threading
import time

from ..c1 import C1Reader
from ..lidar_hub import C1_PORT
from .navigation import MAP_HALF_EXTENT, STATIONARY_METRES, STATIONARY_RADIANS, finite_number
from .stopped_state import read_stopped_epoch
from .sweep_export import ACCEPT_INTERVAL, SweepExport
from .sweep_shadow import (
    MAX_AGE, POLL_SECONDS, InvalidEndpoint, InvalidPacket, decode_record, endpoint_identity,
    observe, read_record, reject_constant, remaining_time, unique_fields,
)


SERVICES = ('argus-manual33.service', 'argus-bridge.service')
FIRST_SWEEP_SECONDS = 3.
MAX_PROFILE_BYTES = 1024 * 1024
SWEEP_ATTEMPTS = 12
AGED_SWEEP_LAG_SECONDS = .060
FAST_SWEEP_MAX_SECONDS = .105


@dataclass(frozen=True)
class ObservationWindow:
    """A scan timing hook and optional absolute monotonic acquisition deadline."""

    on_accepted: Callable[[int, float, float], None]
    deadline: float | None = None

    def __call__(self, sequence: int, started: float, finished: float) -> None:
        self.on_accepted(sequence, started, finished)


def read_pose(path):
    if not all(hasattr(os, name) for name in ('geteuid', 'O_PATH', 'O_NOFOLLOW')):
        raise ValueError('Private profile ownership cannot be checked')
    handle = os.open(path, os.O_PATH | os.O_NOFOLLOW)
    try:
        info = os.fstat(handle)
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                or info.st_mode & 0o077 or info.st_size > MAX_PROFILE_BYTES):
            raise ValueError('Profile must be an owner-only regular file')
        # Read the checked inode, even if the selected path has since changed.
        with open(f'/proc/self/fd/{handle}', 'rb') as profile:
            body = profile.read(MAX_PROFILE_BYTES + 1)
        if len(body) > MAX_PROFILE_BYTES:
            raise ValueError('Profile exceeds the size limit')
        data = json.loads(body.decode('utf-8'), object_pairs_hook=unique_fields,
                          parse_constant=reject_constant)
    finally:
        os.close(handle)
    if not isinstance(data, dict) or data.get('lidar') != C1_PORT:
        raise ValueError('Expected the commissioned C1 port')
    pose = tuple(data.get(key) for key in ('front_deg', 'sensor_x', 'sensor_y'))
    if (not all(map(finite_number, pose)) or not -180 <= pose[0] <= 180
            or any(abs(offset) > MAP_HALF_EXTENT for offset in pose[1:])):
        raise ValueError('Invalid sensor pose')
    return pose


def service_properties(service, *properties):
    try:
        result = subprocess.run(
            ['systemctl', 'show', *(f'--property={key}' for key in properties), service],
            capture_output=True, text=True, timeout=2, check=True,
        )
    except (OSError, ValueError, subprocess.SubprocessError):
        return {}
    values = {}
    for line in result.stdout.splitlines():
        key, separator, value = line.partition('=')
        if not separator or key not in properties or key in values:
            return {}
        values[key] = value
    return values if values.keys() == set(properties) else {}


def service_inactive(service):
    return service_properties(service, 'LoadState', 'ActiveState') == {
        'LoadState': 'loaded', 'ActiveState': 'inactive',
    }


def services_inactive():
    return all(map(service_inactive, SERVICES))


def manual_service_pid():
    manual, bridge = SERVICES
    values = service_properties(manual, 'LoadState', 'ActiveState', 'MainPID')
    if values.get('LoadState') != 'loaded' or values.get('ActiveState') != 'active':
        return None
    pid = values['MainPID']
    if (not pid.isascii() or not pid.isdecimal() or len(pid) > 10
            or not 0 < int(pid) <= 2**31 - 1 or not service_inactive(bridge)):
        return None
    return int(pid)


def hold(reason, **details):
    return dict(status='HOLD', drive_enabled=False, reason=reason, **details)


def reader_failed(reader):
    return (reader.error is not None or reader.thread is None
            or not reader.thread.is_alive())


def next_sweep(reader, previous, deadline, cancelled):
    """Wait for one new cached revolution inside the original request budget."""
    while True:
        if cancelled() or reader_failed(reader):
            return None
        left = deadline - time.monotonic()
        if left <= 0:
            raise TimeoutError
        sweep = reader.latest
        # The C1 reader replaces the immutable Sweep once per revolution.
        # Pass through a new object even if its sequence regresses or has gaps.
        if sweep is not previous:
            return sweep
        time.sleep(min(.002, left))


def observe_reader(reader, pose, cancelled):
    """Observe an already open reader. Only run() can open the scanner."""
    with ExitStack() as cleanup:
        deadline = time.monotonic() + FIRST_SWEEP_SECONDS
        # Service snapshots supplement the exclusive C1 reader lock.
        if not services_inactive():
            return hold('services_not_verified_inactive')
        while reader.latest is None:
            if cancelled():
                return hold('cancelled')
            if reader_failed(reader):
                return hold('c1_reader_error')
            left = deadline - time.monotonic()
            if left <= 0:
                return hold('first_sweep_timeout')
            time.sleep(min(.025, left))
        if cancelled():
            return hold('cancelled')
        if reader_failed(reader):
            return hold('c1_reader_error')

        directory = cleanup.enter_context(TemporaryDirectory(prefix='argus-still-'))
        path = Path(directory).resolve() / 'sweep.sock'
        selected = None

        def fetch(deadline):
            nonlocal selected
            selected = next_sweep(reader, selected, deadline, cancelled)
            if selected is None:
                return b''
            return read_record(path, deadline)

        export = SweepExport(path, lambda: selected, pose)
        cleanup.callback(export.close)
        export.start()
        report = observe(
            fetch, attempts=SWEEP_ATTEMPTS, seconds=3.,
            cancelled=lambda: cancelled() or reader_failed(reader), require_stationary=True,
            require_contiguous=True,
        )
    still_inactive = services_inactive()
    if cancelled():
        reason = 'cancelled'
    elif reader_failed(reader):
        reason = 'c1_reader_error'
    elif not still_inactive:
        reason = 'services_not_verified_inactive'
    else:
        reason = observation_reason(report)
    return dict(report, reason=reason)


def observation_reason(report):
    termination = report['termination']
    if termination not in ('acquisition_limit', 'time_limit'):
        reason = termination
    elif termination != 'acquisition_limit' or report['counts'] != {
            'attempts': SWEEP_ATTEMPTS,
            'accepted_observations': SWEEP_ATTEMPTS,
            'navigation_matched': SWEEP_ATTEMPTS,
            'localization_references': 1,
            'consecutive_registrations': SWEEP_ATTEMPTS - 1} or not all(
                type(count) is int for count in report['counts'].values()
            ) or not complete_stationary_evidence(report.get('stationary')):
        reason = 'partial_observations'
    else:
        reason = 'stationary_observations'
    return reason


def complete_stationary_evidence(evidence):
    if type(evidence) is not dict:
        return False
    count = evidence.get('count')
    translation_mm = evidence.get('max_translation_mm')
    rotation_deg = evidence.get('max_rotation_deg')
    return (type(count) is int and count == SWEEP_ATTEMPTS
            and finite_number(translation_mm) and 0 <= translation_mm <= 1000 * STATIONARY_METRES
            and finite_number(rotation_deg) and 0 <= rotation_deg <= math.degrees(STATIONARY_RADIANS))


def observe_manual_socket(path, pid, pose, cancelled, *, on_accepted=None,
                          acquisition_deadline=None):
    previous = None
    last_received = None

    def fetch(deadline):
        nonlocal previous, last_received
        while not cancelled():
            sent = time.monotonic()
            body = read_record(path, deadline, expected_pid=pid)
            received = time.monotonic()
            if not body:
                return body
            frame = decode_record(body)
            sweep = frame.sweep
            if frame.source_port != C1_PORT or not sent <= frame.served_at <= received:
                raise InvalidPacket
            # Retry only an identical cached revolution with valid, fresh timing.
            # All other records go straight to the observer for validation.
            if not (previous is not None and frame.generation == previous.generation
                    and frame.pose == previous.pose and sweep == previous.sweep
                    and previous.served_at <= frame.served_at
                    and 0 <= sweep.started < sweep.finished <= frame.served_at
                    and received - sweep.started <= MAX_AGE):
                previous = frame
                last_received = received
                return body
            previous = frame
            time.sleep(min(.002, remaining_time(deadline, time.monotonic)))
        return b''

    def wait(delay):
        # The observer calls this only after accepting a sweep. An older fast
        # sweep is near replacement in the latest-only cache, so poll around
        # the expected next completion while allowing the exporter to accept.
        sweep = previous.sweep
        duration = sweep.finished - sweep.started
        if (previous.served_at - sweep.finished >= AGED_SWEEP_LAG_SECONDS
                and duration <= FAST_SWEEP_MAX_SECONDS):
            target = max(last_received, sweep.finished + max(POLL_SECONDS, duration))
            target += ACCEPT_INTERVAL
            # The receipt spacing applies only to polls we move earlier.
            # Ordinary and overdue polls keep the observer's schedule.
            delay = min(delay, target - time.monotonic())
        if delay > 0:
            time.sleep(delay)

    timing_hook = {} if on_accepted is None else {'on_accepted': on_accepted}
    if acquisition_deadline is not None:
        timing_hook['acquisition_deadline'] = acquisition_deadline
    return observe(fetch, attempts=SWEEP_ATTEMPTS, seconds=3., cancelled=cancelled,
                   expected_pose=pose, stop_on_failure=True, require_stationary=True,
                   require_contiguous=True, wait=wait, **timing_hook)


def run_manual_socket(path, pose, read_cache, cancelled, *, manual_cert=None,
                      observation_scope=None):
    """Open the optional timing observer only for the guarded scan window."""
    if cancelled():
        return hold('cancelled')
    pid = manual_service_pid()
    if cancelled():
        return hold('cancelled')
    if pid is None:
        return hold('services_not_verified_manual_socket')
    if not all((hasattr(os, 'geteuid'), hasattr(socket, 'AF_UNIX'), hasattr(socket, 'SO_PEERCRED'))):
        return hold('unsupported_private_socket_platform')
    uid = os.geteuid()
    try:
        identity = endpoint_identity(path, uid)
    except (OSError, InvalidEndpoint):
        identity = None
    if cancelled():
        return hold('cancelled')
    if identity is None:
        return hold('invalid_endpoint')
    if read_cache is not True:
        return hold('precheck_only')

    if manual_cert is not None:
        before = read_stopped_epoch(manual_cert)
        if cancelled():
            return hold('cancelled', same_stopped_session=False)
        if before is None:
            return hold('controller_stop_unverified', same_stopped_session=False)

    if observation_scope is None:
        report = observe_manual_socket(path, pid, pose, cancelled)
    else:
        with observation_scope() as on_accepted:
            timing_hook = {'on_accepted': on_accepted}
            if isinstance(on_accepted, ObservationWindow) and on_accepted.deadline is not None:
                timing_hook['acquisition_deadline'] = on_accepted.deadline
            report = observe_manual_socket(path, pid, pose, cancelled, **timing_hook)
    stopped_evidence = {'same_stopped_session': False} if manual_cert is not None else {}
    if cancelled() or report['termination'] == 'cancelled':
        return dict(report, reason='cancelled', **stopped_evidence)
    if manual_cert is not None:
        after = read_stopped_epoch(manual_cert)
        if cancelled():
            return dict(report, reason='cancelled', **stopped_evidence)

    current_pid = manual_service_pid()
    same_stopped_session = False
    if cancelled():
        reason = 'cancelled'
    elif current_pid is None:
        reason = 'services_not_verified_manual_socket'
    elif current_pid != pid:
        reason = 'manual_service_restarted'
    else:
        try:
            unchanged = endpoint_identity(path, uid) == identity
        except (OSError, InvalidEndpoint):
            unchanged = False
        if not unchanged:
            reason = 'invalid_endpoint'
        else:
            reason = observation_reason(report)
            if manual_cert is not None and reason not in (
                    'invalid_endpoint', 'profile_changed', 'generation_changed'):
                if after is None:
                    reason = 'controller_stop_unverified'
                elif before != after:
                    reason = 'controller_session_changed'
                else:
                    same_stopped_session = True
    if cancelled():
        reason = 'cancelled'
        same_stopped_session = False
    if manual_cert is not None:
        return dict(report, reason=reason, same_stopped_session=same_stopped_session)
    return dict(report, reason=reason)


def run(path, confirmed=False, *, manual_socket=None, read_cache=False, manual_cert=None,
        cancelled=lambda: False):
    if ((manual_socket is None and read_cache) or (manual_socket is not None and confirmed)
            or (manual_cert is not None and (manual_socket is None or read_cache is not True))):
        return hold('incompatible_source_options')
    try:
        pose = read_pose(path)
    except (OSError, ValueError, OverflowError, RecursionError):
        return hold('invalid_private_profile')
    if manual_socket is not None:
        try:
            return run_manual_socket(manual_socket, pose, read_cache, cancelled,
                                     manual_cert=manual_cert)
        except KeyboardInterrupt:
            return hold('cancelled')
    if not services_inactive():
        return hold('services_not_verified_inactive')
    if cancelled():
        return hold('cancelled')
    if confirmed is not True:
        return hold('precheck_only')
    if not hasattr(socket, 'SO_PEERCRED'):
        return hold('unsupported_private_socket_platform')
    try:
        with ExitStack() as cleanup:
            reader = C1Reader(C1_PORT)
            cleanup.callback(reader.close)
            reader.port.exclusive = True
            reader.first_sweep_timeout = FIRST_SWEEP_SECONDS
            if cancelled():
                return hold('cancelled')
            reader.start()
            report = observe_reader(reader, pose, cancelled)
        if cancelled():
            return hold('cancelled')
        if reader.error is not None:
            return dict(report, reason='c1_reader_error')
        return report
    except KeyboardInterrupt:
        return hold('cancelled')
    except (OSError, ImportError, ValueError, RuntimeError):
        return hold('sensor_or_socket_failure')


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--manual-socket', type=Path,
                        help='Read the active manual service export instead of opening C1 directly')
    parser.add_argument('--read-cache', action='store_true',
                        help='Sample the stopped manual service cache only. Requires --manual-socket')
    parser.add_argument('--manual-cert', type=Path,
                        help='Verify the stopped controller around manual cache sampling')
    parser.add_argument('--confirm-drive-isolated', action='store_true',
                        help='Only the physically present operator may confirm disconnected drive power')
    args = parser.parse_args()
    if args.manual_cert is not None and (args.manual_socket is None or not args.read_cache):
        parser.error('--manual-cert requires --manual-socket and --read-cache')
    if args.read_cache and args.manual_socket is None:
        parser.error('--read-cache requires --manual-socket')
    if args.manual_socket is not None and args.confirm_drive_isolated:
        parser.error('--confirm-drive-isolated is for the direct scanner only')
    cancelled = threading.Event()
    previous = signal.signal(signal.SIGTERM, lambda *_: cancelled.set())
    try:
        report = run(args.profile, args.confirm_drive_isolated, manual_socket=args.manual_socket,
                     read_cache=args.read_cache, manual_cert=args.manual_cert, cancelled=cancelled.is_set)
    except KeyboardInterrupt:
        report = hold('cancelled')
    finally:
        signal.signal(signal.SIGTERM, previous)
    print(json.dumps(report, allow_nan=False))
    return int(report['reason'] not in ('precheck_only', 'stationary_observations'))


if __name__ == '__main__':
    raise SystemExit(main())
