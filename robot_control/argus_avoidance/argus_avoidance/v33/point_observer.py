"""Brief, motor-disabled geometry advisory using the existing HTTPS point feed."""

import argparse
from collections import Counter
import http.client
import json
import math
from pathlib import Path
import socket
import ssl
import threading
import time

from ..heading_replay import POINTS_FRONT_DEG, Replay, validated_minima


HOST = '10.42.0.1'
PORT = 8833
MAX_BODY = 262144
MAX_ATTEMPTS = 20
MAX_SECONDS = 5.
ACQUISITION_SECONDS = .26
POLL_SECONDS = .10
FRESH_MS = 300.
ROUNDING_MS = .5
PACKET_FIELDS = {'sequence', 'front', 'age_ms', 'points'}
ELIGIBLE = {'ordinary_forward_candidate', 'straight_escape_candidate'}


class WatchdogUnavailable(RuntimeError):
    """The I/O deadline could not be enforced."""


def trust_context(certificate):
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.load_verify_locations(cafile=str(certificate))
    return context


def interrupt_socket(sock):
    try:
        sock.shutdown(socket.SHUT_RDWR)
    except OSError:
        pass


def response_body(response, *, max_body=MAX_BODY, content_type='application/json'):
    if response.status != 200:
        raise ValueError('Response unavailable')
    headers = {}
    for name, value in response.getheaders():
        headers.setdefault(name.lower(), []).append(value)
    lengths = headers.get('content-length', [])
    if (len(lengths) != 1 or not lengths[0].isascii() or not lengths[0].isdigit()
            or len(lengths[0]) > len(str(max_body)) or 'transfer-encoding' in headers
            or 'content-encoding' in headers or headers.get('content-type') != [content_type]):
        raise ValueError('Invalid response headers')
    length = int(lengths[0])
    if not 0 < length <= max_body:
        raise ValueError('Invalid response size')
    body = response.read(length)
    if len(body) != length:
        raise ValueError('Incomplete response')
    return body


def _read_get(connection, path, headers, deadline, read):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError
    sock = connection.sock
    sock.settimeout(remaining)
    # A peer sending one byte at a time cannot extend the HTTP deadline.
    timer = threading.Timer(remaining, interrupt_socket, (sock,))
    try:
        timer.start()
    except RuntimeError as error:
        timer.cancel()
        raise WatchdogUnavailable from error
    try:
        connection.request('GET', path, headers=headers)
        with connection.getresponse() as response:
            return read(response)
    finally:
        timer.cancel()
        timer.join()


def bounded_get(connection, path, headers, deadline, read):
    """Close the connection at the end of one deadline-bounded GET."""
    try:
        connection.connect()
        return _read_get(connection, path, headers, deadline, read)
    finally:
        connection.close()


class PointsReader:
    """Reuse verified TLS only for consecutive fixed point GETs in one run."""

    def __init__(self, context):
        self.context = context
        self.connection = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        connection = self.connection
        self.connection = None
        if connection is not None:
            connection.close()

    def read(self, deadline):
        try:
            if self.connection is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError
                # Both TCP connect and TLS can use up to half the remaining time.
                self.connection = http.client.HTTPSConnection(
                    HOST, PORT, context=self.context, timeout=remaining / 2)
                self.connection.connect()
            body = _read_get(self.connection, '/points', {'X-Argus-Direct': '1'}, deadline, response_body)
            if time.monotonic() >= deadline:
                raise TimeoutError
            if self.connection.sock is None:
                self.close()
            return body
        except BaseException:
            self.close()
            raise


def fetch_points(context, deadline):
    """Read one fixed GET and close its verified TLS connection."""
    with PointsReader(context) as reader:
        return reader.read(deadline)


def unique_fields(items):
    fields = dict(items)
    if len(fields) != len(items):
        raise ValueError('Repeated JSON field')
    return fields


def invalid_constant(_):
    raise ValueError('Nonfinite JSON constant')


def bounded_int(value):
    if len(value.lstrip('-')) > 19:
        raise ValueError('JSON integer exceeds sensor range')
    number = int(value)
    if not -(2**63) <= number < 2**63:
        raise ValueError('JSON integer exceeds sensor range')
    return number


def finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError('Nonfinite JSON number')
    return number


def decode_packet(body):
    if type(body) is not bytes or not 0 < len(body) <= MAX_BODY:
        raise ValueError('Invalid packet size')
    return json.loads(body.decode('utf-8'), object_pairs_hook=unique_fields,
                      parse_constant=invalid_constant, parse_int=bounded_int,
                      parse_float=finite_float)


class SweepContinuity:
    """Aggregate input completeness independently of route or registration."""

    def __init__(self):
        self.complete = self.usable = self.incomplete = self.longest_complete = self.unobserved = 0
        self.last_sequence = None
        self.adjacent_verified = False
        self.missing = Counter()
        self.longest_missing = Counter()
        self.break_run()

    def break_run(self):
        self.complete_run = 0
        self.missing_run = {}

    def record(self, observation, status):
        if observation is None or status in ('cancelled', 'stale', 'invalid_clock'):
            self.adjacent_verified = False
            self.break_run()
            return None
        sequence, missing = observation
        skipped = 0 if self.last_sequence is None else sequence - self.last_sequence - 1
        continuity_issue = None
        if skipped > 0:
            self.break_run()
            if self.adjacent_verified:
                self.unobserved += skipped
                continuity_issue = 'sequence_gap'
            else:
                continuity_issue = 'continuity_reset'
        self.last_sequence = sequence
        self.adjacent_verified = True
        if missing:
            self.incomplete += 1
            self.complete_run = 0
            self.missing.update(missing)
            self.missing_run = {sector: self.missing_run.get(sector, 0) + 1 for sector in missing}
            for sector, length in self.missing_run.items():
                self.longest_missing[sector] = max(self.longest_missing[sector], length)
        else:
            self.complete += 1
            if status != 'all_at_limit':
                self.usable += 1
            self.missing_run = {}
            self.complete_run += 1
            self.longest_complete = max(self.longest_complete, self.complete_run)
        return continuity_issue

    def summary(self):
        return dict(complete_sweeps=self.complete, usable_sweeps=self.usable,
                    incomplete_sweeps=self.incomplete,
                    longest_complete_run=self.longest_complete, unobserved_sequences=self.unobserved,
                    missing_by_sector=dict(sorted(self.missing.items())),
                    longest_missing_run_by_sector=dict(sorted(self.longest_missing.items())))


class Observer:
    def __init__(self):
        self.counts = Counter()
        self.max_age = self.max_receipt = self.max_processing = 0.
        self.continuity = SweepContinuity()
        self.scan_observation = None
        self.heading_observation = None
        self.heading_compared = 0
        self.heading_patterns = Counter()
        self.heading_labels = {}
        self.heading_gates = Counter()
        self.invalidate()

    def invalidate(self):
        self.replay = Replay()
        self.route = None
        self.agreement = 0
        self.expires = None

    def reject(self, status):
        self.invalidate()
        self.counts[status] += 1
        return status

    def inspect(self, body, sent, received, deadline, clock, cancelled):
        receipt = (received - sent) * 1000
        if not math.isfinite(receipt) or receipt < 0:
            return self.reject('invalid_clock')
        self.max_receipt = max(self.max_receipt, receipt)
        try:
            packet = decode_packet(body)
        except (ValueError, RecursionError):
            return self.reject('cancelled' if cancelled() else 'bad_packet')
        if type(packet) is not dict or set(packet) != PACKET_FIELDS:
            return self.reject('bad_packet')
        sequence, age = packet['sequence'], packet['age_ms']
        if type(sequence) is not int or sequence <= 0:
            return self.reject('bad_packet')
        if type(age) is not int or age < 0:
            return self.reject('bad_packet')
        expires = sent + (FRESH_MS - ROUNDING_MS - age) / 1000
        if received >= expires or received >= deadline:
            return self.reject('stale')
        previous = self.continuity.last_sequence
        if previous is not None and sequence <= previous:
            return self.reject('duplicate' if sequence == previous else 'sequence_regression')
        gap = previous is not None and sequence != previous + 1
        if gap:
            if packet['front'] != POINTS_FRONT_DEG:
                return self.reject('bad_packet')
            _, rejection = validated_minima(packet['points'])
            report = rejection or {'reason': 'complete_sweep'}
        else:
            report = self.replay.compare(packet, receipt)
        completed = clock()
        processing = (completed - received) * 1000
        if not math.isfinite(processing) or processing < 0:
            return self.reject('invalid_clock')
        self.max_processing = max(self.max_processing, processing)
        elapsed_age = age + ROUNDING_MS + (completed - sent) * 1000
        if cancelled():
            return self.reject('cancelled')
        if completed >= expires or completed >= deadline:
            return self.reject('stale')
        self.max_age = max(self.max_age, elapsed_age)
        reason = report.get('reason')
        if reason == 'missing_bins':
            self.scan_observation = (sequence, report['missing'])
            return self.reject('missing_bins')
        if reason in ('complete_sweep', 'all_at_limit', 'unverified_geometry_and_heading'):
            self.scan_observation = (sequence, ())
        if reason == 'all_at_limit':
            return self.reject('all_at_limit')
        if gap and self.scan_observation is not None:
            self.invalidate()
            return 'sequence_gap'
        if reason != 'unverified_geometry_and_heading':
            return self.reject('bad_packet')
        self.heading_observation = self.replay.heading_diagnostics or {}
        if report.get('sensitive') is not False:
            self.invalidate()
            return 'sensitive'
        route = report.get('conservative')
        if route not in ELIGIBLE:
            self.invalidate()
            return 'blocked'
        # Each decision must overlap the preceding one to extend a streak.
        # The current valid packet can start a new streak after an expiry.
        if self.route != route or self.expires is None or completed >= self.expires:
            self.agreement = 0
        self.route = route
        self.expires = expires
        self.agreement += 1
        return 'agreed'

    def record_comparison(self, status):
        """Credit a completed classification after the final cancellation check."""
        diagnostics = self.heading_observation
        if status not in ('agreed', 'blocked', 'sensitive') or diagnostics is None:
            return
        if status == 'agreed':
            self.counts['agreed_frames'] += 1
            if self.agreement == 3:
                self.counts['historical_opportunities'] += 1
        else:
            self.counts[status] += 1
        self.heading_compared += 1
        if diagnostics:
            self.heading_patterns[diagnostics['pattern']] += 1
            self.heading_gates.update(diagnostics['changing_gates'])
            for heading, label in diagnostics['labels'].items():
                self.heading_labels.setdefault(heading, Counter())[label] += 1

    def summary(self, termination):
        self.invalidate()
        return {
            'status': 'HOLD', 'drive_enabled': False, 'termination': termination,
            'counts': dict(sorted(self.counts.items())),
            'sweep_continuity': self.continuity.summary(),
            'heading_sensitivity': {
                'compared': self.heading_compared,
                'patterns': dict(sorted(self.heading_patterns.items())),
                'labels': {heading: dict(sorted(counts.items()))
                           for heading, counts in sorted(self.heading_labels.items())},
                'changing_gates': dict(sorted(self.heading_gates.items())),
            },
            'max_agreed_or_classified_age_upper_ms': round(self.max_age, 3),
            'max_receipt_latency_ms': round(self.max_receipt, 3),
            'max_processing_latency_ms': round(self.max_processing, 3),
        }


def observe(fetch, *, attempts, seconds, clock=time.monotonic, wait=time.sleep,
            cancelled=lambda: False, discard=lambda: None):
    if type(attempts) is not int or not 1 <= attempts <= MAX_ATTEMPTS:
        raise ValueError('Invalid acquisition count')
    if not math.isfinite(seconds) or not 0 < seconds <= MAX_SECONDS:
        raise ValueError('Invalid runtime')
    observer = Observer()
    end = clock() + seconds
    termination = 'acquisition_limit'
    try:
        for _ in range(attempts):
            start = clock()
            if cancelled() or start >= end:
                termination = 'cancelled' if cancelled() else 'time_limit'
                break
            observer.counts['attempts'] += 1
            observer.scan_observation = None
            observer.heading_observation = None
            deadline = min(end, start + ACQUISITION_SECONDS)
            try:
                body = fetch(deadline)
                received = clock()
                if cancelled():
                    termination = observer.reject('cancelled')
                    break
                status = observer.inspect(body, start, received, deadline, clock, cancelled)
            except (OSError, http.client.HTTPException):
                status = observer.reject('cancelled' if cancelled() else 'network_failure')
            except ValueError:
                status = observer.reject('cancelled' if cancelled() else 'bad_response')
            except WatchdogUnavailable:
                status = observer.reject('cancelled' if cancelled() else 'watchdog_unavailable')
            if status != 'cancelled' and cancelled():
                status = observer.reject('cancelled')
            observer.record_comparison(status)
            continuity_issue = observer.continuity.record(observer.scan_observation, status)
            if continuity_issue is not None:
                observer.counts[continuity_issue] += 1
            if status == 'bad_packet':
                discard()
            if status in ('sequence_regression', 'cancelled', 'watchdog_unavailable'):
                termination = status
                break
            now = clock()
            if now >= end:
                termination = 'time_limit'
                break
            delay = min(start + POLL_SECONDS, end) - now
            if delay > 0 and observer.counts['attempts'] < attempts:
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
        context = trust_context(args.cert)
    except (OSError, ValueError):
        result = Observer().summary('trust_unavailable')
    else:
        try:
            with PointsReader(context) as reader:
                result = observe(reader.read, attempts=args.attempts, seconds=args.seconds,
                                 discard=reader.close)
        except ValueError as error:
            parser.error(str(error))
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
