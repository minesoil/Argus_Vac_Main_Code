"""Rehearse the local sweep socket and navigation using synthetic data only."""

import argparse
import json
import math
import os
from pathlib import Path
import socket
import stat
import sys
from tempfile import TemporaryDirectory
import time
from unittest.mock import patch


if __name__ == '__main__' and not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from argus_avoidance.c1 import Sweep
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v33 import sweep_shadow
from argus_avoidance.v33.sweep_export import SweepExport


PROFILE = (7.5, .08, 0.)
ACQUISITION_SECONDS = .10
DROPOUT_SECTOR = 48
EXPECTED = {
    'baseline': ('acquisition_limit', dict(attempts=12, accepted_observations=12,
                                           navigation_matched=12, localization_references=1,
                                           consecutive_registrations=11)),
    'dropout': ('acquisition_limit', dict(attempts=12, accepted_observations=5,
                                          navigation_matched=5, localization_references=2,
                                          consecutive_registrations=3, incomplete=7, missing_sectors=7)),
    'stale_cache': ('acquisition_limit', dict(attempts=1, unavailable=1)),
    'cancelled_read': ('cancelled', dict(attempts=1, cancelled=1)),
}
TIMING_EXITS = ('time_limit', 'stale_or_clock', 'stale_at_navigation', 'stale_after_navigation',
                'socket_timeout', 'navigation_poll_deadline', 'duplicate', 'sequence_gap')


def supported():
    return all((hasattr(socket, 'AF_UNIX'), hasattr(socket, 'SO_PEERCRED'), hasattr(os, 'geteuid')))


def baseline_ranges():
    room = ROOMS['lounge']
    source = Sensor(room, 37, 0.)
    return tuple(source.rays(room.start).reshape(72, 5).min(axis=1).tolist())


def sweep_ranges(ranges, scenario, sequence):
    if scenario == 'dropout' and 4 <= sequence <= 10:
        return ranges[:DROPOUT_SECTOR] + (math.nan,) + ranges[DROPOUT_SECTOR + 1:]
    return ranges


class SyntheticCache:
    def __init__(self, scenario):
        self.scenario = scenario
        self.ranges = baseline_ranges()
        self.latest = None

    def acquire(self):
        sequence = self.latest.sequence + 1 if self.latest else 1
        ranges = sweep_ranges(self.ranges, self.scenario, sequence)
        started = time.monotonic()
        time.sleep(ACQUISITION_SECONDS)
        self.latest = Sweep(sequence, started, time.monotonic(), ranges, 360)

    def wait_then_acquire(self, _requested_delay):
        # Each next pull gets a newly finished sweep with real, disjoint times.
        self.acquire()


def outcome(scenario, report, audit, private_socket, socket_removed):
    if (report['status'] != 'HOLD' or report['drive_enabled'] is not False
            or audit['max_covered_cells'] != 0 or audit['proposals'] or audit['drive_enabled_ticks']
            or audit['measured_ticks']
            or not private_socket or not socket_removed):
        return 'failed'
    termination, counts = EXPECTED[scenario]
    if report['termination'] == termination and report['counts'] == counts:
        return 'passed' if audit['ticks'] == counts.get('accepted_observations', 0) else 'failed'
    timing_reasons = set(report['counts']).intersection(TIMING_EXITS)
    allowed_counts = set(counts).union(TIMING_EXITS)
    timing_exit = report['termination'] in (termination, 'time_limit', 'navigation_stopped')
    if timing_exit and timing_reasons and set(report['counts']) <= allowed_counts:
        return 'inconclusive_timing'
    if report['termination'] == 'time_limit' and set(report['counts']) <= allowed_counts:
        return 'inconclusive_timing'
    return 'failed'


def rehearse(scenario):
    cache = SyntheticCache(scenario)
    cache.acquire()
    read_ms, cache_age_ms, receipt_age_ms, acquisition_ms = [], [], [], []
    processing_ms, processed_age_ms = [], []
    audit = dict(ticks=0, max_covered_cells=0, proposals=0, drive_enabled_ticks=0, measured_ticks=0)
    returned_frame = False

    class AuditedNavigation(sweep_shadow.Navigation):
        def tick(self, now, sweep, *, measurement=None):
            started = time.monotonic()
            result = super().tick(now, sweep, measurement=measurement)
            finished = time.monotonic()
            processing_ms.append(1000 * (finished - started))
            processed_age_ms.append(1000 * (finished - sweep.started))
            audit['ticks'] += 1
            audit['max_covered_cells'] = max(audit['max_covered_cells'], result['covered_cells'])
            audit['proposals'] += result['proposal'] is not None
            audit['drive_enabled_ticks'] += result['drive_enabled'] is not False
            audit['measured_ticks'] += measurement is not None
            return result

    with TemporaryDirectory(prefix='argus-sweep-') as temporary:
        directory = Path(temporary).resolve()
        endpoint = directory / 'sweep.sock'
        exporter = SweepExport(endpoint, lambda: cache.latest, PROFILE)

        def fetch(deadline):
            nonlocal returned_frame
            sent = time.monotonic()
            cache_age_ms.append(1000 * (sent - cache.latest.started))
            body = sweep_shadow.read_record(endpoint, deadline)
            received = time.monotonic()
            read_ms.append(1000 * (received - sent))
            if body:
                sweep = sweep_shadow.decode_record(body).sweep
                receipt_age_ms.append(1000 * (received - sweep.started))
                acquisition_ms.append(1000 * (sweep.finished - sweep.started))
                returned_frame = True
            return body

        try:
            exporter.start()
            private_socket = (stat.S_IMODE(directory.stat().st_mode) == 0o700
                              and stat.S_IMODE(endpoint.stat().st_mode) == 0o600)
            if scenario == 'stale_cache':
                time.sleep(max(0., cache.latest.started + .33 - time.monotonic()))
            with patch.object(sweep_shadow, 'Navigation', AuditedNavigation):
                report = sweep_shadow.observe(fetch, attempts=EXPECTED[scenario][1]['attempts'], seconds=3.,
                                              wait=cache.wait_then_acquire,
                                              cancelled=lambda: scenario == 'cancelled_read' and returned_frame)
        finally:
            exporter.close()
        socket_removed = not endpoint.exists() and not endpoint.is_symlink()

    timing = {name: round(max(values), 3) if values else None for name, values in (
        ('max_local_read_ms', read_ms), ('max_synthetic_cache_age_at_pull_ms', cache_age_ms),
        ('max_received_synthetic_age_ms', receipt_age_ms),
        ('max_synthetic_acquisition_ms', acquisition_ms), ('max_navigation_processing_ms', processing_ms),
        ('max_synthetic_age_after_navigation_ms', processed_age_ms))}
    return dict(validation=outcome(scenario, report, audit, private_socket, socket_removed), navigation=audit,
                private_socket_modes=private_socket, socket_removed=socket_removed,
                conditional_timing=timing, **report)


def run():
    report = dict(status='HOLD', drive_enabled=False, source='synthetic_only',
                  timing_scope='isolated_socket_rehearsal', cases={})
    if not supported():
        return dict(report, validation='unsupported_platform')

    for scenario in EXPECTED:
        try:
            result = rehearse(scenario)
            report['cases'][scenario] = result
            if result['termination'] == 'cancelled' and scenario != 'cancelled_read':
                return dict(report, validation='cancelled')
        except KeyboardInterrupt:
            return dict(report, validation='cancelled')
        except (OSError, RuntimeError, ValueError):
            report['cases'][scenario] = {'validation': 'unavailable', 'status': 'HOLD', 'drive_enabled': False}
    validations = {case['validation'] for case in report['cases'].values()}
    if validations == {'passed'}:
        validation = 'passed'
    elif validations <= {'passed', 'inconclusive_timing'}:
        validation = 'inconclusive_timing'
    else:
        validation = 'failed'
    return dict(report, validation=validation)


if __name__ == '__main__':
    argparse.ArgumentParser(description=__doc__).parse_args()
    summary = run()
    print(json.dumps(summary, allow_nan=False, sort_keys=True))
    raise SystemExit(0 if summary['validation'] == 'passed' else 2)
