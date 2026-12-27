"""Run matched offline V3.5/V3.6/V3.7 LiDAR fault trials and save one CSV."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
from dataclasses import dataclass, replace
from itertools import product
import math
from pathlib import Path
from unittest.mock import patch

from ..closed_loop_v2 import DT, END, run
from ..rooms_v2 import ROOMS, Room, Sensor


DURATION = 5.
SENSOR_TIMEOUT = 1.
STOP_TIMEOUT = 1.6
DEAD_END = Room('dead-end', .9, 3.2, (), (), (.45, 2.65, math.pi / 2))
STUDY_ROOMS = (ROOMS['lounge'], ROOMS['doorway'], DEAD_END)
SEEDS = (17, 83)
STRESSES = ('nominal', 'combined')
POLICIES = ('v35', 'v36', 'v37')
BRAKING = {'HOLD', 'STOPPING'} | END
TURN = {'left', 'right'}
EPSILON = 1e-8


@dataclass(frozen=True)
class Profile:
    name: str
    expected: str = 'TIMEOUT'
    scan_fault: str = ''
    first_tick: int | None = None
    ticks: int | None = 1
    stop_at: float | None = None

    def affects_scan(self, tick):
        return (self.first_tick is not None and tick >= self.first_tick
                and (self.ticks is None or tick < self.first_tick + self.ticks))


PROFILES = (
    Profile('no-fault'),
    Profile('missing-one', scan_fault='missing', first_tick=10),
    Profile('missing-four', scan_fault='missing', first_tick=10, ticks=4),
    Profile('missing-five', 'FAULT_STOP', 'missing', 10, 5),
    Profile('missing-permanent', 'FAULT_STOP', 'missing', 10, None),
    Profile('invalid-bin', scan_fault='invalid-bin', first_tick=10),
    Profile('duplicate-sequence', scan_fault='duplicate-sequence', first_tick=10),
    Profile('stale-timestamp', scan_fault='stale-timestamp', first_tick=10),
    Profile('malformed-sequence', scan_fault='malformed-sequence', first_tick=10),
    Profile('operator-stop', 'CANCELLED', stop_at=2.),
    Profile('turn-dropout-and-stop', 'CANCELLED', 'missing', 2, stop_at=.6),
    Profile('missing-first', 'FAULT_STOP', 'missing', 0),
)

FIELDS = (
    'room', 'seed', 'stress', 'policy', 'profile', 'scan_fault', 'first_fault_tick',
    'scheduled_fault_ticks', 'stop_at_s', 'expected_outcome', 'outcome', 'verdict',
    'failures', 'elapsed_s', 'deadline_s', 'sensor_fault_deadline_s',
    'min_clearance_m', 'distance_m', 'contact_samples', 'decision_rows',
    'unregistered_rows', 'fault_rows', 'registered_fault_rows',
    'unsafe_request_rows', 'queue_shift_errors', 'terminal_queued_requests',
    'hold_rows', 'stopping_rows', 'hold_rows_after_trigger',
    'first_trigger_state', 'queued_requests_at_trigger', 'queued_turn_at_trigger',
    'first_fresh_after_fault_s', 'first_assess_after_trigger_s',
    'first_motion_after_trigger_s',
)


def inject_fault(sweep, tick, profile):
    """Change one synthetic sweep after drawing it, preserving matched RNG draws."""
    if not profile.affects_scan(tick):
        return sweep
    if profile.scan_fault == 'missing':
        return None
    if profile.scan_fault == 'invalid-bin':
        return replace(sweep, ranges=(math.nan, *sweep.ranges[1:]))
    if profile.scan_fault == 'duplicate-sequence':
        return replace(sweep, sequence=sweep.sequence - 1)
    if profile.scan_fault == 'stale-timestamp':
        return replace(sweep, started=sweep.started - .5, finished=sweep.finished - .5)
    if profile.scan_fault == 'malformed-sequence':
        return replace(sweep, sequence=str(sweep.sequence))
    raise ValueError(f'Unknown fault {profile.scan_fault}')


def score(data, profile):
    """Record safety checks and describe how the simulated stop or recovery unfolded."""
    result = data['result']
    trace = data['trace']
    decisions = [row for row in trace if 'queued' in row]
    failed = []
    if (not trace or not decisions or trace[-1]['state'] != result['outcome']
            or not math.isclose(trace[-1]['t'], result['elapsed'], abs_tol=EPSILON)
            or any(not math.isclose(row['t'], tick * DT, abs_tol=EPSILON)
                   for tick, row in enumerate(decisions))
            or len(trace) != len(decisions) + (result['outcome'] == 'CONTACT')):
        failed.append('truncated-or-inconsistent-trace')
    fault_at = None if profile.first_tick is None else profile.first_tick * DT
    trigger_at = fault_at if fault_at is not None else profile.stop_at
    sensor_due = None
    cutoff = None
    if profile.expected == 'FAULT_STOP':
        sensor_due = 0. if fault_at == 0. else fault_at + SENSOR_TIMEOUT
        deadline = sensor_due
    else:
        cutoff = profile.stop_at if profile.stop_at is not None else DURATION
        deadline = cutoff + STOP_TIMEOUT
    if result['outcome'] != profile.expected:
        failed.append('unexpected-outcome')
    if result['elapsed'] > deadline + EPSILON:
        failed.append('missed-deadline')
    if sensor_due is not None and result['elapsed'] < sensor_due - EPSILON:
        failed.append('premature-fault-stop')
    if cutoff is not None and result['elapsed'] < cutoff - EPSILON:
        failed.append('ended-before-request')

    contact_samples = sum(row['clearance'] <= 0. for row in trace)
    if contact_samples or result['min_clearance_m'] <= 0.:
        failed.append('sampled-contact')
    fault_rows = [row for row in decisions if profile.affects_scan(round(row['t'] / DT))]
    accepted_faults = sum(row['registration_fresh'] for row in fault_rows)
    if accepted_faults:
        failed.append('registered-fault')
    if fault_at is not None and not fault_rows:
        failed.append('scan-injection-not-reached')
    unsafe = sum(row['direction'] is not None and (
        not row['registration_fresh'] or row['state'] in BRAKING
        or profile.affects_scan(round(row['t'] / DT))
        or (cutoff is not None and row['t'] >= cutoff - EPSILON)) for row in decisions)
    if unsafe:
        failed.append('unsafe-request')
    queue_errors = sum(
        after['queued'] != [*before['queued'][1:], before['direction']]
        for before, after in zip(decisions, decisions[1:]))
    if queue_errors:
        failed.append('queue-shift')
    terminal_queued = sum(request is not None for request in decisions[-1]['queued']) if decisions else None
    if terminal_queued:
        failed.append('terminal-queue')
    if profile.name == 'no-fault' and decisions:
        if not any(row['direction'] is not None for row in decisions):
            failed.append('baseline-no-request')
        start_pose = decisions[0]['pose']
        if not any(math.dist(row['pose'], start_pose) > EPSILON for row in decisions[1:]):
            failed.append('baseline-no-motion')

    after_trigger = [row for row in decisions if trigger_at is not None
                     and row['t'] >= trigger_at - EPSILON]
    first = after_trigger[0] if after_trigger else None
    next_fresh = next((row['t'] for row in after_trigger
                       if fault_at is not None and row['t'] > fault_at
                       and row['registration_fresh']), None)
    assess = next((row for row in after_trigger if row['state'] == 'ASSESS'), None)
    next_assess = assess['t'] if assess else None
    next_motion = next((row['t'] for row in after_trigger if row['direction'] is not None), None)
    if fault_at is not None and profile.expected == 'TIMEOUT':
        if any(row['state'] != 'HOLD' for row in fault_rows):
            failed.append('fault-did-not-hold')
        if next_fresh is None or next_fresh >= DURATION:
            failed.append('fresh-scan-did-not-return')
        if (assess is None or not assess['registration_fresh'] or assess['direction'] is not None
                or any(assess['queued']) or next_assess >= DURATION):
            failed.append('stationary-assessment-missing')
        if next_motion is None or next_motion >= DURATION:
            failed.append('motion-did-not-resume')
        elif next_assess is None or next_motion <= next_assess:
            failed.append('motion-before-assessment')
        else:
            recovery = [row for row in after_trigger if next_assess <= row['t'] <= next_motion]
            # A trace row captures the pose and queue before applying its request.
            if len(recovery) < 2 or math.dist(assess['pose'], recovery[1]['pose']) > EPSILON:
                failed.append('assessment-pose-drift')
            if any(any(row['queued']) for row in recovery[1:]):
                failed.append('recovery-queue-not-empty')
    verdict = 'FAIL' if failed else ('EXPECTED_FAULT_STOP' if sensor_due is not None else 'PASS')
    return dict(
        outcome=result['outcome'], verdict=verdict, failures='|'.join(failed),
        elapsed_s=result['elapsed'], deadline_s=deadline, sensor_fault_deadline_s=sensor_due,
        min_clearance_m=result['min_clearance_m'], distance_m=result['distance_m'],
        contact_samples=contact_samples, decision_rows=len(decisions),
        unregistered_rows=sum(not row['registration_fresh'] for row in decisions),
        fault_rows=len(fault_rows), registered_fault_rows=accepted_faults,
        unsafe_request_rows=unsafe, queue_shift_errors=queue_errors,
        terminal_queued_requests=terminal_queued,
        hold_rows=sum(row['state'] == 'HOLD' for row in decisions),
        stopping_rows=sum(row['state'] == 'STOPPING' for row in decisions),
        hold_rows_after_trigger=sum(row['state'] == 'HOLD' for row in after_trigger),
        first_trigger_state=first['state'] if first else None,
        queued_requests_at_trigger=sum(x is not None for x in first['queued']) if first else None,
        queued_turn_at_trigger=any(x in TURN for x in first['queued']) if first else None,
        first_fresh_after_fault_s=next_fresh, first_assess_after_trigger_s=next_assess,
        first_motion_after_trigger_s=next_motion,
    )


def run_trial(job):
    room, seed, stress, policy, profile = job
    original_sweep = Sensor.sweep

    def sweep(sensor, pose, tick, now):
        return inject_fault(original_sweep(sensor, pose, tick, now), tick, profile)

    key = dict(room=room.name, seed=seed, stress=stress, policy=policy,
               profile=profile.name, scan_fault=profile.scan_fault,
               first_fault_tick=profile.first_tick, scheduled_fault_ticks=profile.ticks
               if profile.first_tick is not None and profile.ticks is not None
               else 'permanent' if profile.first_tick is not None else None,
               stop_at_s=profile.stop_at, expected_outcome=profile.expected)
    try:
        with patch.object(Sensor, 'sweep', sweep):
            data = run(room, seconds=DURATION, seed=seed, stress=stress, policy=policy,
                       delay_aware=True, cancel_at=profile.stop_at)
        return dict(key, **score(data, profile))
    except Exception as error:
        return dict(key, verdict='ERROR', failures=f'{type(error).__name__}: {error}')


def study_jobs():
    return product(STUDY_ROOMS, SEEDS, STRESSES, POLICIES, PROFILES)


def write_study(output, workers, jobs):
    counts = Counter()
    with output.open('x', newline='', encoding='utf8') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        with ProcessPoolExecutor(max_workers=workers) as pool:
            for row in pool.map(run_trial, jobs):
                writer.writerow(row)
                counts[row['verdict']] += 1
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New output CSV file')
    parser.add_argument('--workers', type=int, default=2, help='Parallel simulation processes')
    args = parser.parse_args()
    if args.workers < 1:
        parser.error('--workers must be positive')
    try:
        counts = write_study(args.output, args.workers, study_jobs())
    except FileExistsError:
        parser.error('Choose a new output CSV path')
    print(f"{sum(counts.values())} trials, {counts['PASS']} passed, "
          f"{counts['EXPECTED_FAULT_STOP']} expected sensor stops, "
          f"{counts['FAIL']} failed checks, {counts['ERROR']} simulation errors")
    return int(bool(counts['FAIL'] or counts['ERROR']))


if __name__ == '__main__':
    raise SystemExit(main())
