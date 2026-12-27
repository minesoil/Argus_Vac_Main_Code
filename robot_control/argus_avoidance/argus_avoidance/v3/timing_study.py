"""Measure synthetic navigation calls using a deterministic offline scenario."""

import argparse
from functools import wraps
import json
import math
from statistics import median
from time import perf_counter_ns
from unittest.mock import patch

from ..closed_loop_v2 import DT, run
from ..heldout_v2 import CASES
from ..lidar_v2 import LidarNavigator
from ..rooms_v2 import ROOMS
from .escape import EscapePilot
from .landing import LandingPilot
from .recovery import RecoveryPilot


STUDY_ROOMS = {name: ROOMS[name] for name in ('lounge', 'doorway', 'dining')}
STUDY_ROOMS['galley-b'] = CASES['galley-b']
PILOTS = {'v35': EscapePilot, 'v36': RecoveryPilot, 'v37': LandingPilot}
PHASES = ('observe', 'suggest', 'step', 'inclusive')
GROUPS = ('ordinary', 'stationary_assessment', 'stationary_failed_exit')
NANOSECONDS_PER_MS = 1_000_000
TICK_NS = round(DT * 1_000_000_000)


def summarize(samples):
    """Report milliseconds and nearest-rank p95, with nulls for empty samples."""
    count = len(samples)
    return {
        'count': count,
        'total_ms': sum(samples) / NANOSECONDS_PER_MS,
        'median_ms': median(samples) / NANOSECONDS_PER_MS if count else None,
        'p95_ms': sorted(samples)[math.ceil(.95 * count) - 1] / NANOSECONDS_PER_MS if count else None,
        'max_ms': max(samples) / NANOSECONDS_PER_MS if count else None,
        'over_budget': sum(sample > TICK_NS for sample in samples),
    }


def measure(room, *, seconds=60, seed=17, stress='combined', policy='v36', clock=perf_counter_ns):
    """Run one baseline and one instrumented trial, returning only aggregates."""
    options = dict(seconds=seconds, seed=seed, stress=stress, policy=policy, delay_aware=True)
    scene = STUDY_ROOMS[room]
    start = clock()
    baseline = run(scene, **options)
    baseline_ns = clock() - start

    pilot = PILOTS[policy]
    observe = pilot.observe
    suggest = pilot.suggest
    step = LidarNavigator.step
    samples = {group: {phase: [] for phase in PHASES} for group in GROUPS}
    tick_started = observe_ns = 0
    suggest_ns = None
    group = 'ordinary'

    @wraps(observe)
    def timed_observe(*args, **kwargs):
        nonlocal tick_started, observe_ns, suggest_ns, group
        suggest_ns = None
        group = 'ordinary'
        tick_started = clock()
        result = observe(*args, **kwargs)
        observe_ns = clock() - tick_started
        return result

    @wraps(suggest)
    def timed_suggest(planner, *args, **kwargs):
        nonlocal suggest_ns, group
        had_failure = bool(planner.failures)
        start = clock()
        result = suggest(planner, *args, **kwargs)
        suggest_ns = clock() - start
        # A failed departure can also be detected and reranked inside suggest.
        group = 'stationary_failed_exit' if had_failure or planner.failures else 'stationary_assessment'
        return result

    @wraps(step)
    def timed_step(*args, **kwargs):
        start = clock()
        result = step(*args, **kwargs)
        end = clock()
        current = samples[group]
        current['observe'].append(observe_ns)
        if suggest_ns is not None:
            current['suggest'].append(suggest_ns)
        current['step'].append(end - start)
        current['inclusive'].append(end - tick_started)
        return result

    # Patch only the selected top-level pilot so super() calls count once.
    with patch.object(pilot, 'observe', timed_observe), patch.object(pilot, 'suggest', timed_suggest), \
            patch.object(LidarNavigator, 'step', timed_step):
        start = clock()
        instrumented = run(scene, **options)
        instrumented_ns = clock() - start

    if instrumented['trace'] != baseline['trace']:
        raise RuntimeError('Instrumentation changed the simulation trace.')
    if instrumented['result'] != baseline['result']:
        raise RuntimeError('Instrumentation changed the simulation result.')

    samples['all'] = {
        phase: [sample for group in GROUPS for sample in samples[group][phase]]
        for phase in PHASES
    }
    return {
        'scenario': dict(room=room, **options),
        'budget_ms': TICK_NS / NANOSECONDS_PER_MS,
        'baseline_wall_ms': baseline_ns / NANOSECONDS_PER_MS,
        'instrumented_wall_ms': instrumented_ns / NANOSECONDS_PER_MS,
        'decisions_and_result_identical': True,
        'outcome': baseline['result']['outcome'],
        'simulated_seconds': baseline['result']['elapsed'],
        'inclusive_scope': 'From the start of observe through the end of LidarNavigator.step.',
        'failed_exit_scope': 'Stationary assessment with a retained or newly detected failed exit.',
        'groups': {group: {phase: summarize(times) for phase, times in phases.items()}
                   for group, phases in samples.items()},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        'Inclusive timing starts at observe and ends after LidarNavigator.step. '
        'The stationary failed-exit group includes retained and newly detected failures.'))
    parser.add_argument('room', choices=STUDY_ROOMS)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--seed', type=int, default=17)
    parser.add_argument('--stress', choices=('nominal', 'slip', 'lag', 'combined'), default='combined')
    parser.add_argument('--policy', choices=PILOTS, default='v36')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0 or args.seed < 0:
        parser.error('seconds must be positive and finite and seed must be nonnegative')
    print(json.dumps(measure(**vars(args)), indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
