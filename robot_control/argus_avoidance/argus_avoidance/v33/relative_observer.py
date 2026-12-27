"""Stationary LiDAR registration diagnostics from the existing read-only point feed."""

import argparse
from collections import Counter
from dataclasses import dataclass
import http.client
import json
import math
from pathlib import Path
import time

import numpy as np

from ..heading_replay import POINTS_FRONT_DEG, validated_minima
from ..v3 import relative
from . import point_observer as feed


BEARINGS = tuple(index * 5. + 2.5 for index in range(72))
INVALID_PACKET = {'bad_packet', 'profile_changed', 'too_few_returns', 'bad_point'}


@dataclass(frozen=True)
class Frame:
    points: np.ndarray
    expires: float


class Observer:
    def __init__(self):
        self.counts = Counter()
        self.previous = None
        self.max_receipt_ms = 0.
        self.max_alignment_ms = 0.
        self.continuity = feed.SweepContinuity()
        self.scan_observation = None

    def reject(self, reason):
        self.previous = None
        self.counts[reason] += 1
        return reason

    def inspect(self, body, sent, received, deadline, clock, cancelled):
        receipt_ms = (received - sent) * 1000
        if not math.isfinite(receipt_ms) or receipt_ms < 0:
            return self.reject('invalid_clock')
        self.max_receipt_ms = max(self.max_receipt_ms, receipt_ms)
        try:
            packet = feed.decode_packet(body)
        except (ValueError, RecursionError):
            return self.reject('bad_packet')
        if type(packet) is not dict or set(packet) != feed.PACKET_FIELDS:
            return self.reject('bad_packet')
        sequence, age, front = packet['sequence'], packet['age_ms'], packet['front']
        if type(sequence) is not int or sequence <= 0:
            return self.reject('bad_packet')
        if front != POINTS_FRONT_DEG:
            return self.reject('profile_changed')
        if type(age) is not int or age < 0:
            return self.reject('bad_packet')
        expires = sent + (feed.FRESH_MS - feed.ROUNDING_MS - age) / 1000
        if received >= min(expires, deadline):
            return self.reject('stale')
        previous_sequence = self.continuity.last_sequence
        if previous_sequence is not None and sequence <= previous_sequence:
            return self.reject('duplicate' if sequence == previous_sequence else 'sequence_regression')
        gap = previous_sequence is not None and sequence != previous_sequence + 1

        ranges, rejection = validated_minima(packet['points'])
        checked = clock()
        if not math.isfinite(checked) or checked < received:
            return self.reject('invalid_clock')
        if cancelled():
            return self.reject('cancelled')
        if checked >= min(expires, deadline):
            return self.reject('stale')
        reason = rejection.get('reason')
        if reason == 'missing_bins':
            self.scan_observation = (sequence, rejection['missing'])
        elif reason in (None, 'all_at_limit'):
            self.scan_observation = (sequence, ())
        if rejection:
            return self.reject(reason)
        if gap:
            self.previous = None
            return 'sequence_gap'
        try:
            # Use the sector centres in the sensor frame. The feed omits axle offsets.
            current = Frame(relative.cloud(ranges, BEARINGS, (front, 0., 0.)), expires)
        except ValueError:
            return self.reject('invalid_cloud')
        started = clock()
        if not math.isfinite(started) or started < checked:
            return self.reject('invalid_clock')
        if cancelled():
            return self.reject('cancelled')
        if started >= min(expires, deadline):
            return self.reject('stale')
        if self.previous is None:
            self.previous = current
            self.counts['reference_frames'] += 1
            return 'reference'
        if started >= self.previous.expires:
            return self.reject('reference_expired')

        try:
            match = relative.align(self.previous.points, current.points)
        except (ValueError, np.linalg.LinAlgError):
            return self.reject('alignment_error')
        finished = clock()
        elapsed_ms = (finished - started) * 1000
        if not math.isfinite(elapsed_ms) or elapsed_ms < 0:
            return self.reject('invalid_clock')
        self.max_alignment_ms = max(self.max_alignment_ms, elapsed_ms)
        if cancelled():
            return self.reject('cancelled')
        if finished >= min(expires, deadline):
            return self.reject('stale')
        if finished >= self.previous.expires:
            return self.reject('reference_expired')
        if match.reason != 'matched':
            return self.reject('alignment_' + match.reason)
        self.previous = current
        self.counts['matched_pairs'] += 1
        return 'matched'

    def summary(self, termination):
        self.previous = None
        return {
            'status': 'HOLD', 'drive_enabled': False, 'termination': termination,
            'representation': '72 measured minimum ranges at sector centres in the sensor frame',
            'counts': dict(sorted(self.counts.items())),
            'sweep_continuity': self.continuity.summary(),
            'max_receipt_latency_ms': round(self.max_receipt_ms, 3),
            'max_alignment_latency_ms': round(self.max_alignment_ms, 3),
        }


def observe(fetch, *, attempts, seconds, clock=time.monotonic, wait=time.sleep,
            cancelled=lambda: False, discard=lambda: None):
    if type(attempts) is not int or not 1 <= attempts <= feed.MAX_ATTEMPTS:
        raise ValueError('Invalid acquisition count')
    if type(seconds) not in (int, float) or not 0 < seconds <= feed.MAX_SECONDS:
        raise ValueError('Invalid runtime')
    observer = Observer()
    end = clock() + seconds
    termination = 'acquisition_limit'
    try:
        for attempt in range(attempts):
            start = clock()
            if cancelled():
                termination = observer.reject('cancelled')
                break
            if start >= end:
                termination = 'time_limit'
                break
            observer.counts['attempts'] += 1
            observer.scan_observation = None
            deadline = min(end, start + feed.ACQUISITION_SECONDS)
            try:
                body = fetch(deadline)
            except (OSError, http.client.HTTPException):
                status = observer.reject('network_failure')
            except ValueError:
                status = observer.reject('bad_response')
            except feed.WatchdogUnavailable:
                status = observer.reject('watchdog_unavailable')
            else:
                received = clock()
                if cancelled():
                    status = observer.reject('cancelled')
                else:
                    status = observer.inspect(body, start, received, deadline, clock, cancelled)
            if status != 'cancelled' and cancelled():
                status = observer.reject('cancelled')
            continuity_issue = observer.continuity.record(observer.scan_observation, status)
            if continuity_issue is not None:
                observer.counts[continuity_issue] += 1
            if status in INVALID_PACKET:
                discard()
            if status in ('sequence_regression', 'cancelled', 'watchdog_unavailable'):
                termination = status
                break
            now = clock()
            if now >= end:
                termination = 'time_limit'
                break
            delay = min(start + feed.POLL_SECONDS, end) - now
            if delay > 0 and attempt + 1 < attempts:
                wait(delay)
    except KeyboardInterrupt:
        termination = observer.reject('cancelled')
    return observer.summary(termination)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cert', type=Path, required=True, help='Trust certificate for Argus')
    parser.add_argument('--attempts', type=int, default=12)
    parser.add_argument('--seconds', type=float, default=3.)
    args = parser.parse_args()
    try:
        context = feed.trust_context(args.cert)
    except (OSError, ValueError):
        result = Observer().summary('trust_unavailable')
    else:
        try:
            with feed.PointsReader(context) as reader:
                result = observe(reader.read, attempts=args.attempts, seconds=args.seconds,
                                 discard=reader.close)
        except ValueError as error:
            parser.error(str(error))
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
