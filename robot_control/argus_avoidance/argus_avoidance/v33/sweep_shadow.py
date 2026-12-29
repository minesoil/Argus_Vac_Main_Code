"""Observe genuine local C1 sweeps with V3.3 navigation in HOLD-only mode."""

import argparse
from collections import Counter
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import re
import socket
import stat
import struct
import time

from ..v3.sweep_data import Sweep, reject, unpack
from .navigation import Navigation, STATIONARY_METRES, STATIONARY_RADIANS, STILL, finite_number as finite_pose_number


# Wire constants mirror the local exporter; importing it would pull in sensor I/O.
FORMAT = 'argus-c1-sweep-v1'
MANUAL_FORMAT = 'argus-c1-manual-v1'
MAX_RECORD = 4096
PEER = struct.Struct('iII')
MAX_ATTEMPTS = 20
MAX_SECONDS = 5.
MAX_AGE = .30
POLL_SECONDS = .10
REQUEST_SECONDS = .15
FRAME_FIELDS = {'format', 'generation', 'served_at', 'pose', 'sweep'}
SWEEP_FIELDS = {'sequence', 'started', 'finished', 'ranges', 'nodes'}
GENERATION = re.compile(r'[0-9a-f]{32}')
MATCH_REASONS = {
    'ambiguous_geometry', 'fragmented', 'inconsistent', 'large_residual',
    'low_overlap', 'matched', 'narrow_view', 'no_convergence', 'outside_window',
    'rotational_alias',
}
NAV_REASONS = MATCH_REASONS | {
    'initial_reference_requires_stationary', 'mapping_rejected', 'motion_disagreement',
    'outside_map', 'poll_deadline', 'pose_disagreement', 'reacquired', 'reacquisition_disagreement',
    'reacquisition_exhausted', 'reacquisition_measurement_gap', 'reacquisition_requires_stationary',
}
for prefix in ('pair_', 'reverse_', 'pair_reverse_'):
    NAV_REASONS.update(prefix + reason for reason in MATCH_REASONS)


class InvalidEndpoint(ValueError):
    """The socket path or peer did not pass verification."""


class InvalidPacket(ValueError):
    """The socket did not return a single supported record."""


@dataclass(frozen=True)
class Frame:
    generation: str
    served_at: float
    pose: tuple
    sweep: Sweep
    source_port: str | None = None


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def endpoint_identity(path, uid):
    directory = path.parent
    if not path.is_absolute():
        raise InvalidEndpoint
    try:
        resolved = directory.resolve(strict=True)
        parent = directory.stat()
        endpoint = path.lstat()
    except (ValueError, RuntimeError) as error:
        raise InvalidEndpoint from error
    if (resolved != directory or not stat.S_ISDIR(parent.st_mode) or parent.st_uid != uid
            or stat.S_IMODE(parent.st_mode) != 0o700
            or not stat.S_ISSOCK(endpoint.st_mode) or endpoint.st_uid != uid
            or stat.S_IMODE(endpoint.st_mode) != 0o600):
        raise InvalidEndpoint
    return parent.st_dev, parent.st_ino, endpoint.st_dev, endpoint.st_ino


def remaining_time(deadline, clock):
    remaining = deadline - clock()
    if not finite_number(remaining) or remaining <= 0:
        raise TimeoutError
    return remaining


def read_record(path, deadline, *, clock=time.monotonic, expected_pid=None):
    if not all((hasattr(os, 'geteuid'), hasattr(socket, 'AF_UNIX'), hasattr(socket, 'SO_PEERCRED'))):
        raise InvalidEndpoint
    uid = os.geteuid()
    identity = endpoint_identity(path, uid)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(remaining_time(deadline, clock))
        connection.connect(str(path))
        try:
            peer_pid, peer_uid, _ = PEER.unpack(connection.getsockopt(
                socket.SOL_SOCKET, socket.SO_PEERCRED, PEER.size))
        except (OSError, struct.error) as error:
            raise InvalidEndpoint from error
        if (peer_uid != uid or (expected_pid is not None and peer_pid != expected_pid)
                or endpoint_identity(path, uid) != identity):
            raise InvalidEndpoint
        data = bytearray()
        while True:
            connection.settimeout(remaining_time(deadline, clock))
            chunk = connection.recv(MAX_RECORD + 1 - len(data))
            if not chunk:
                break
            data.extend(chunk)
            if len(data) > MAX_RECORD:
                raise InvalidPacket
        remaining_time(deadline, clock)
    return bytes(data)


def unique_fields(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise InvalidPacket
    return result


def parse_int(value):
    if len(value.lstrip('-')) > 19:
        raise InvalidPacket
    return int(value)


def reject_constant(_):
    raise InvalidPacket


def decode_record(body):
    if (type(body) is not bytes or not 0 < len(body) <= MAX_RECORD
            or not body.endswith(b'\n') or body.count(b'\n') != 1):
        raise InvalidPacket
    try:
        wire = json.loads(body.decode('utf-8'), object_pairs_hook=unique_fields,
                          parse_constant=reject_constant, parse_int=parse_int)
    except (ValueError, RecursionError) as error:
        raise InvalidPacket from error
    if type(wire) is not dict:
        raise InvalidPacket
    source_port = None
    if wire.get('format') == MANUAL_FORMAT:
        if set(wire) != FRAME_FIELDS | {'source_port'} or type(wire['source_port']) is not str:
            raise InvalidPacket
        source_port = wire['source_port']
    elif set(wire) != FRAME_FIELDS or wire['format'] != FORMAT:
        raise InvalidPacket
    generation, served, pose, raw = wire['generation'], wire['served_at'], wire['pose'], wire['sweep']
    if (type(generation) is not str or GENERATION.fullmatch(generation) is None
            or not finite_number(served) or type(pose) is not list or len(pose) != 3
            or not all(map(finite_number, pose)) or type(raw) is not dict or set(raw) != SWEEP_FIELDS):
        raise InvalidPacket
    if not (type(raw['sequence']) is int and 0 < raw['sequence'] <= 2**63 - 1
            and type(raw['nodes']) is int and 100 <= raw['nodes'] <= 2**63 - 1
            and finite_number(raw['started']) and finite_number(raw['finished'])
            and type(raw['ranges']) is list and len(raw['ranges']) == 72
            and all(value is None or (finite_number(value) and .05 <= value <= 12.)
                    for value in raw['ranges'])):
        raise InvalidPacket
    return Frame(generation, served, tuple(pose), unpack(raw), source_port)


@dataclass(frozen=True)
class NavigationSample:
    """The reportable fields of a fresh decision."""
    state: str
    reason: str
    nodes: int
    duration: float
    processing: float
    age: float


@dataclass(frozen=True)
class PendingObservation:
    """A fresh decision awaiting the last cancellation check."""

    sample: NavigationSample
    pose: object = field(repr=False)
    sequence: int
    started: float
    finished: float


def advisory_only(result):
    """A shadow tick has neither a drive proposal nor verified wheel motion."""
    return (type(result) is dict and result.get('drive_enabled') is False
            and 'proposal' in result and result['proposal'] is None
            and type(result.get('covered_cells')) is int and result['covered_cells'] == 0
            and type(result.get('reason')) is str
            and type(result.get('state')) is str
            and result.get('state') in ('ASSESS', 'HOLD', 'FAULT_STOP', 'CANCELLED')
            and result.get('accepted') is (result['state'] == 'ASSESS')
            and (not result['accepted'] or result['reason'] in ('matched', 'reacquired')))


class Observer:
    def __init__(self, expected_pose=None, *, require_stationary=False, require_contiguous=False):
        self.nav = self.generation = self.pose = None
        self.expected_pose = expected_pose
        self.require_contiguous = require_contiguous
        self.last_sequence, self.last_finish = 0, -math.inf
        self.has_reference = self.last_accepted = False
        self.counts = Counter()
        self.samples = []
        self.stationary = None
        self._stationary_poses = []
        if require_stationary:
            self.stationary = dict(count=0, max_translation_mm=0., max_rotation_deg=0.)
            self._stationary_poses.append(STILL)

    def discard(self, reason):
        self.nav = None
        self.has_reference = self.last_accepted = False
        self.counts[reason] += 1
        return reason

    def inspect(self, body, sent, received, end, clock, cancelled):
        if cancelled():
            return self.discard('cancelled')
        if body == b'':
            return self.discard('unavailable')
        try:
            frame = decode_record(body)
        except InvalidPacket:
            return self.discard('cancelled' if cancelled() else 'invalid_packet')
        if cancelled():
            return self.discard('cancelled')
        sweep = frame.sweep
        if (not all(map(finite_number, (sent, received)))
                or not 0 <= sent <= frame.served_at <= received
                or not 0 <= sweep.started < sweep.finished <= frame.served_at):
            return self.discard('invalid_timing')
        if self.generation is not None:
            if frame.generation != self.generation:
                return self.discard('generation_changed')
            if frame.pose != self.pose:
                return self.discard('profile_changed')
        if self.expected_pose is not None and frame.pose != self.expected_pose:
            return self.discard('profile_changed')
        if sweep.sequence < self.last_sequence:
            return self.discard('sequence_regression')
        if sweep.sequence == self.last_sequence:
            return self.discard('duplicate')
        issue = reject(sweep, received, self.last_sequence, self.last_finish)
        if issue not in (None, 'incomplete'):
            return self.discard(issue)
        gap = self.last_sequence and sweep.sequence != self.last_sequence + 1
        # Adjacent C1 revolutions share a boundary timestamp. Discarded
        # revolutions leave a time gap without advancing the published sequence.
        timestamp_gap = (self.require_contiguous and self.last_sequence
                         and sweep.started > self.last_finish)
        self.generation, self.pose = frame.generation, frame.pose
        self.last_sequence, self.last_finish = sweep.sequence, sweep.finished
        if issue == 'incomplete':
            self.counts['missing_sectors'] += sum(math.isnan(value) for value in sweep.ranges)
        if gap:
            return self.discard('sequence_gap')
        if issue:
            return self.discard(issue)
        if timestamp_gap:
            return self.discard('timestamp_gap')

        try:
            if self.nav is None:
                self.nav = Navigation(self.pose)
        except Exception:
            return self.discard('navigation_error')
        started = clock()
        if cancelled():
            return self.discard('cancelled')
        if not finite_number(started) or started < received:
            return self.discard('invalid_timing')
        if started >= end or started - sweep.started > MAX_AGE:
            return self.discard('stale_at_navigation')
        try:
            result = self.nav.tick(started, sweep, measurement=None)
        except Exception:
            return self.discard('navigation_error')
        finished = clock()
        if cancelled():
            return self.discard('cancelled')
        if not advisory_only(result):
            return self.discard('navigation_error')
        terminal = result['state'] in ('FAULT_STOP', 'CANCELLED')
        if not finite_number(finished) or finished < started:
            status = self.discard('invalid_timing')
            return 'navigation_stopped' if terminal else status
        if finished >= end or finished - sweep.started > MAX_AGE:
            status = self.discard('stale_after_navigation')
            return 'navigation_stopped' if terminal else status
        sample = NavigationSample(result['state'], result['reason'], sweep.nodes,
                                  sweep.finished - sweep.started, finished - started,
                                  finished - sweep.started)
        if self.stationary is not None and sample.state == 'ASSESS':
            return PendingObservation(sample, result.get('pose'), sweep.sequence,
                                      sweep.started, sweep.finished)
        return sample

    def check_stationary_pose(self, pose):
        if (type(pose) not in (list, tuple) or len(pose) != 3
                or not all(map(finite_pose_number, pose))):
            return 'navigation_error'
        # The window includes the navigation origin and every accepted estimate.
        x, y, yaw = pose
        yaw = math.remainder(yaw, math.tau)
        translation = rotation = 0.
        for prior_x, prior_y, prior_yaw in self._stationary_poses:
            translation = max(translation, math.hypot(x - prior_x, y - prior_y))
            rotation = max(rotation, abs(math.remainder(yaw - prior_yaw, math.tau)))
        translation_mm = 1000 * translation
        rotation_deg = math.degrees(rotation)
        if not math.isfinite(translation_mm) or not math.isfinite(rotation_deg):
            return 'navigation_error'
        self.stationary['count'] += 1
        self.stationary['max_translation_mm'] = max(self.stationary['max_translation_mm'], translation_mm)
        self.stationary['max_rotation_deg'] = max(self.stationary['max_rotation_deg'], rotation_deg)
        if translation > STATIONARY_METRES or rotation > STATIONARY_RADIANS:
            return 'stationary_pose_change'
        self._stationary_poses.append((x, y, yaw))
        return None

    def record(self, sample):
        pose = None
        if isinstance(sample, PendingObservation):
            pose, sample = sample.pose, sample.sample
        accepted = sample.state == 'ASSESS'
        if self.stationary is not None and accepted:
            issue = self.check_stationary_pose(pose)
            if issue is not None:
                return self.discard(issue)
        self.samples.append(sample)
        reason = sample.reason
        self.counts['navigation_' + (reason if reason in NAV_REASONS else 'other')] += 1
        if sample.state in ('FAULT_STOP', 'CANCELLED'):
            return 'navigation_stopped'
        if accepted:
            self.counts['accepted_observations'] += 1
            if not self.has_reference:
                self.counts['localization_references'] += 1
                self.has_reference = True
            elif self.last_accepted:
                self.counts['consecutive_registrations'] += 1
        self.last_accepted = accepted
        return 'processed'

    def summary(self, termination):
        self.nav = None
        self._stationary_poses.clear()
        timing = {}
        if self.samples:
            timing = dict(
                max_sweep_ms=round(1000 * max(s.duration for s in self.samples), 3),
                max_navigation_ms=round(1000 * max(s.processing for s in self.samples), 3),
                max_age_after_navigation_ms=round(1000 * max(s.age for s in self.samples), 3),
                min_nodes=min(s.nodes for s in self.samples),
                max_nodes=max(s.nodes for s in self.samples),
            )
        report = dict(status='HOLD', drive_enabled=False, termination=termination,
                      counts=dict(sorted(self.counts.items())), timing=timing)
        if self.stationary is not None:
            report['stationary'] = self.stationary
        return report


def observe(fetch, *, attempts, seconds, clock=time.monotonic, wait=time.sleep,
            cancelled=lambda: False, expected_pose=None, stop_on_failure=False,
            require_stationary=False, require_contiguous=False, on_accepted=None,
            acquisition_deadline=None):
    """Notify the optional nonblocking hook after a stationary sweep is accepted."""
    if type(attempts) is not int or not 1 <= attempts <= MAX_ATTEMPTS:
        raise ValueError('Invalid pull count')
    if type(seconds) not in (int, float) or not 0 < seconds <= MAX_SECONDS:
        raise ValueError('Invalid runtime')
    observer = Observer(expected_pose, require_stationary=require_stationary,
                        require_contiguous=require_contiguous)
    end = clock() + seconds
    if acquisition_deadline is not None:
        try:
            valid_deadline = finite_number(acquisition_deadline)
        except OverflowError:
            valid_deadline = False
        if not valid_deadline:
            return observer.summary('invalid_acquisition_deadline')
        end = min(end, acquisition_deadline)
    termination = 'acquisition_limit'
    try:
        for attempt in range(attempts):
            sent = clock()
            if cancelled():
                termination = observer.discard('cancelled')
                break
            if sent >= end:
                termination = 'time_limit'
                break
            observer.counts['attempts'] += 1
            deadline = min(end, sent + REQUEST_SECONDS)
            try:
                body = fetch(deadline)
                received = clock()
            except InvalidEndpoint:
                status = observer.discard('cancelled' if cancelled() else 'invalid_endpoint')
            except InvalidPacket:
                status = observer.discard('cancelled' if cancelled() else 'invalid_packet')
            except TimeoutError:
                status = observer.discard('cancelled' if cancelled() else 'socket_timeout')
            except OSError:
                status = observer.discard('cancelled' if cancelled() else 'socket_failure')
            else:
                if received >= deadline:
                    status = observer.discard('socket_timeout')
                else:
                    status = observer.inspect(body, sent, received, end, clock, cancelled)
            if status != 'cancelled' and cancelled():
                status = observer.discard('cancelled')
            if isinstance(status, (NavigationSample, PendingObservation)):
                candidate = status
                status = observer.record(candidate)
                if (on_accepted is not None and isinstance(candidate, PendingObservation)
                        and status == 'processed'):
                    if cancelled():
                        status = observer.discard('cancelled')
                    else:
                        on_accepted(candidate.sequence, candidate.started, candidate.finished)
            if ((stop_on_failure and status != 'processed')
                    or status in ('cancelled', 'generation_changed', 'invalid_endpoint',
                                  'navigation_error', 'navigation_stopped', 'profile_changed',
                                  'sequence_regression', 'stationary_pose_change', 'timestamp_gap')):
                termination = status
                break
            now = clock()
            if now >= end:
                termination = 'time_limit'
                break
            delay = min(sent + POLL_SECONDS, end) - now
            if delay > 0 and attempt + 1 < attempts:
                wait(delay)
    except KeyboardInterrupt:
        termination = observer.discard('cancelled')
    return observer.summary(termination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', type=Path, required=True, help='Absolute path to the private sweep socket')
    parser.add_argument('--attempts', type=int, default=12)
    parser.add_argument('--seconds', type=float, default=3.)
    args = parser.parse_args()
    try:
        result = observe(lambda deadline: read_record(args.socket, deadline),
                         attempts=args.attempts, seconds=args.seconds)
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
