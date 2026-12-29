"""Check stationary C1 sweeps without opening a motor controller."""

import argparse
from contextlib import ExitStack
import json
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
from .navigation import MAP_HALF_EXTENT, finite_number
from .sweep_export import SweepExport
from .sweep_shadow import observe, read_record, reject_constant, unique_fields


SERVICES = ('argus-manual33.service', 'argus-bridge.service')
FIRST_SWEEP_SECONDS = 3.
MAX_PROFILE_BYTES = 1024 * 1024
SWEEP_ATTEMPTS = 12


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


def services_inactive():
    expected = {'LoadState=loaded', 'ActiveState=inactive'}
    for service in SERVICES:
        try:
            result = subprocess.run(
                ['systemctl', 'show', '--property=LoadState', '--property=ActiveState', service],
                capture_output=True, text=True, timeout=2, check=True,
            )
        except (OSError, ValueError, subprocess.SubprocessError):
            return False
        lines = result.stdout.splitlines()
        if len(lines) != len(expected) or set(lines) != expected:
            return False
    return True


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
            cancelled=lambda: cancelled() or reader_failed(reader),
        )
    still_inactive = services_inactive()
    termination = report['termination']
    if cancelled():
        reason = 'cancelled'
    elif reader_failed(reader):
        reason = 'c1_reader_error'
    elif not still_inactive:
        reason = 'services_not_verified_inactive'
    elif termination not in ('acquisition_limit', 'time_limit'):
        reason = termination
    elif termination != 'acquisition_limit' or report['counts'] != {
            'attempts': SWEEP_ATTEMPTS,
            'accepted_observations': SWEEP_ATTEMPTS,
            'navigation_matched': SWEEP_ATTEMPTS,
            'localization_references': 1,
            'consecutive_registrations': SWEEP_ATTEMPTS - 1}:
        reason = 'partial_observations'
    else:
        reason = 'stationary_observations'
    return dict(report, reason=reason)


def run(path, confirmed=False, *, cancelled=lambda: False):
    try:
        pose = read_pose(path)
    except (OSError, ValueError, OverflowError, RecursionError):
        return hold('invalid_private_profile')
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
    parser.add_argument('--confirm-drive-isolated', action='store_true',
                        help='Only the physically present operator may confirm disconnected drive power')
    args = parser.parse_args()
    cancelled = threading.Event()
    previous = signal.signal(signal.SIGTERM, lambda *_: cancelled.set())
    try:
        report = run(args.profile, args.confirm_drive_isolated, cancelled=cancelled.is_set)
    except KeyboardInterrupt:
        report = hold('cancelled')
    finally:
        signal.signal(signal.SIGTERM, previous)
    print(json.dumps(report, allow_nan=False))
    return int(report['reason'] not in ('precheck_only', 'stationary_observations'))


if __name__ == '__main__':
    raise SystemExit(main())
