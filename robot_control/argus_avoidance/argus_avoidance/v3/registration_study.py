"""Offline paired comparison of the strict and damped LiDAR registration fits."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from sys import float_info
import time

import numpy as np

from ..rooms_v2 import ROOMS, Sensor
from .relative import align, binned
from .sweep_data import FORMAT, record, unpack


STATIONARY_LIMIT = (.005, .5)  # metres and degrees
PAIR_LIMIT = (.012, .75)
MAX_AGE = .30
MAX_COUNT = 2**63 - 1
MODES = ('strict', 'study')
OUTCOMES = ('strict_only', 'study_only', 'both', 'neither')


def finite(value):
    return type(value) in (float, int) and -float_info.max <= value <= float_info.max


def count_valid(value, minimum):
    return type(value) is int and minimum <= value <= MAX_COUNT


def profile(data):
    pose = data.get('pose')
    if (type(pose) not in (tuple, list) or len(pose) != 3 or not all(map(finite, pose))
            or not -180 <= pose[0] <= 180 or any(abs(offset) > 12. for offset in pose[1:])):
        raise ValueError('Invalid C1 profile')
    return tuple(map(float, pose))


def sweep_issue(raw, now):
    if raw is None:
        return 'missing'
    if type(raw) is not dict or not count_valid(raw.get('sequence'), 1):
        return 'malformed'
    started, ended, ranges = raw.get('started'), raw.get('finished'), raw.get('ranges')
    if not finite(started) or not finite(ended):
        return 'malformed'
    if not started < ended <= now or now - started > MAX_AGE:
        return 'stale_or_clock'
    if (not count_valid(raw.get('nodes'), 100) or type(ranges) not in (tuple, list) or len(ranges) != 72
            or any(value is not None and (not finite(value) or not .05 <= value <= 12.) for value in ranges)):
        return 'malformed'
    return 'incomplete' if any(value is None for value in ranges) else None


def distribution(values):
    if not values:
        return None
    p50, p95 = np.percentile(values, (50, 95))
    return dict(p50=round(float(p50), 6), p95=round(float(p95), 6), worst=round(max(values), 6))


def difference(actual, expected):
    return (math.hypot(actual[0] - expected[0], actual[1] - expected[1]),
            abs(math.degrees(math.remainder(actual[2] - expected[2], math.tau))))


def validate_truth(truth, pair_count):
    if truth is None:
        return
    if type(truth) not in (list, tuple) or len(truth) != pair_count or any(
            type(step) not in (tuple, list) or len(step) != 3 or not all(map(finite, step))
            or math.hypot(*step[:2]) > .10 or abs(step[2]) > math.radians(6) for step in truth):
        raise ValueError('Invalid synthetic truth')


def study(data, *, truth=None, timing=False):
    if type(data) is not dict or data.get('format') != FORMAT:
        raise ValueError('Expected a stopped sweep capture')
    rows = data.get('rows')
    if type(rows) is not list or not rows or not count_valid(data.get('samples'), 1) or data['samples'] != len(rows):
        raise ValueError('Invalid recorded sample count')
    pose = profile(data)
    validate_truth(truth, len(rows) - 1)
    rejects, deltas = Counter(), Counter()
    outcomes = Counter(dict.fromkeys(OUTCOMES, 0))
    outside_truth = {kind: dict(truth_pairs=0, strict=0, study=0) for kind in OUTCOMES[:-1]}
    reasons = {mode: Counter() for mode in MODES}
    errors = {mode: [] for mode in MODES}
    elapsed = {mode: [] for mode in MODES}
    false_motion, stationary_matches = Counter(), Counter()
    stationary_pairs = truth_pairs = disagreement = decimated = skipped = eligible = 0
    highest_sequence, neighbor_sequence, last_now, finish = 0, None, -math.inf, -math.inf
    previous = None
    for index, row in enumerate(rows):
        # Every row consumes the previous endpoint, even if this row is rejected.
        prior, previous = previous, None
        prior_sequence, neighbor_sequence = neighbor_sequence, None
        if type(row) is not dict or not finite(row.get('now')):
            rejects['malformed'] += 1
            continue
        cancellation, error = row.get('cancel', False), row.get('error')
        if type(cancellation) is not bool or (error is not None and type(error) is not str):
            rejects['malformed'] += 1
            continue
        if cancellation or error:
            rejects['interrupted'] += 1
            continue

        now = row['now']
        if now <= last_now:
            rejects['stale_or_clock'] += 1
            continue
        raw = row.get('sweep')
        issue = sweep_issue(raw, now)
        if issue not in (None, 'incomplete'):
            rejects[issue] += 1
            continue
        sequence = raw['sequence']
        delta = sequence - prior_sequence if prior_sequence is not None else None
        if sequence <= highest_sequence:
            if delta is not None:
                deltas[str(delta)] += 1
            rejects['duplicate' if sequence == highest_sequence else 'sequence_regression'] += 1
            continue
        if raw['started'] < finish:
            rejects['stale_or_clock'] += 1
            continue
        if delta is not None:
            deltas[str(delta)] += 1
            if delta > 1:
                decimated += 1
                skipped += delta - 1
        highest_sequence = neighbor_sequence = sequence
        last_now, finish = now, raw['finished']
        if issue == 'incomplete':
            rejects[issue] += 1
            continue
        sweep = unpack(raw)
        points = binned(sweep, pose)
        previous = (sweep.started, points)
        if prior is None or delta != 1:
            continue
        if now - prior[0] > MAX_AGE:
            rejects['pair_expired'] += 1
            continue

        eligible += 1
        expected = truth[index - 1] if truth is not None else None
        stationary = expected is not None and tuple(expected) == (0., 0., 0.)
        stationary_pairs += stationary
        truth_pairs += expected is not None
        fits = {}
        outside = {}
        for mode in MODES if eligible % 2 else reversed(MODES):
            if timing:
                started = time.perf_counter()
            try:
                fit = align(prior[1], points, study_fit=mode == 'study')
            except np.linalg.LinAlgError:
                reasons[mode]['numeric_failure'] += 1
                continue
            finally:
                if timing:
                    elapsed[mode].append(1000 * (time.perf_counter() - started))
            reasons[mode][fit.reason] += 1
            if fit.pose is not None:
                fits[mode] = fit.pose
                if expected is not None:
                    absolute_error = difference(fit.pose, expected)
                    errors[mode].append(absolute_error)
                    outside[mode] = any(value > limit for value, limit in zip(absolute_error, PAIR_LIMIT))
                    if stationary:
                        stationary_matches[mode] += 1
                        false_motion[mode] += any(value > limit for value, limit in
                                                  zip(absolute_error, STATIONARY_LIMIT))
        if len(fits) == 2:
            outcome = 'both'
            disagreement += any(value > limit for value, limit in
                                zip(difference(fits['strict'], fits['study']), PAIR_LIMIT))
        else:
            outcome = next(iter(fits)) + '_only' if fits else 'neither'
        outcomes[outcome] += 1
        if outside:
            outside_truth[outcome]['truth_pairs'] += 1
            for mode, flagged in outside.items():
                outside_truth[outcome][mode] += flagged

    variants = {}
    for mode in MODES:
        variants[mode] = dict(
            reasons=dict(sorted(reasons[mode].items())),
            truth_error_samples=len(errors[mode]),
            translation_error_m=distribution([value[0] for value in errors[mode]]),
            yaw_error_deg=distribution([value[1] for value in errors[mode]]),
            stationary_matches=stationary_matches[mode],
            false_stationary_movement=false_motion[mode],
        )
        if timing:
            variants[mode]['runtime_ms'] = distribution(elapsed[mode])
            variants[mode]['runtime_samples'] = len(elapsed[mode])
    return dict(rows=len(rows), eligible_pairs=eligible, ground_truth_pairs=truth_pairs,
                stationary_truth_pairs=stationary_pairs, sequence_deltas=dict(deltas),
                decimated_transitions=decimated, skipped_revolutions=skipped,
                rejections=dict(sorted(rejects.items())), outcomes=dict(outcomes),
                cross_fit_disagreements=disagreement, truth_outside_pair_limit=outside_truth, variants=variants,
                flags=dict(stationary_m_and_deg=STATIONARY_LIMIT, pair_m_and_deg=PAIR_LIMIT))


def relative_step(before, after):
    dx, dy = after[0] - before[0], after[1] - before[1]
    c, s = math.cos(before[2]), math.sin(before[2])
    return c*dx+s*dy, c*dy-s*dx, after[2]-before[2]


def unique_fields(pairs):
    fields = dict(pairs)
    if len(fields) != len(pairs):
        raise ValueError('Duplicate capture field')
    return fields


def synthetic(seed=37, *, timing=False):
    outputs = {}
    profile_pose = (7.5, .08, 0.)
    moves = ((0., 0., 0.), (.02, -.01, 1.), (.04, -.018, 2.5),
             (.03, -.005, 1.), (.05, -.013, 3.))
    for name, room, trajectory in (
            ('known_motion', ROOMS['lounge'], moves),
            ('stationary_noise', ROOMS['lounge'], ((0., 0., 0.),) * len(moves)),
            ('repeated_features', ROOMS['dining'], moves),
            ('rotational_alias', ROOMS['lounge'], ((0., 0., 0.),) * len(moves))):
        sensor = Sensor(room, seed, .003)
        rows, poses = [], []
        for i, (dx, dy, degrees) in enumerate(trajectory):
            position = (room.start[0] + dx, room.start[1] + dy, room.start[2] + math.radians(degrees))
            now = 1. + i * .125
            sweep = record(sensor.sweep(position, i + 1, now))
            if name == 'rotational_alias':
                sweep['ranges'] = [3.] * 72
            rows.append(dict(now=now, sweep=sweep))
            poses.append(position)
        truth = [relative_step(a, b) for a, b in zip(poses, poses[1:])]
        pose = (7.5, 0., 0.) if name == 'rotational_alias' else profile_pose
        outputs[name] = study(dict(format=FORMAT, pose=pose, samples=len(rows), rows=rows),
                              truth=truth, timing=timing)
    return outputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--synthetic', action='store_true')
    source.add_argument('--capture', type=Path, help='Private stopped-sweep JSON capture')
    parser.add_argument('--timing', action='store_true', help='Include local fit timing distributions')
    args = parser.parse_args()
    try:
        if args.synthetic:
            output = synthetic(timing=args.timing)
        else:
            with args.capture.open(encoding='utf-8') as capture:
                output = study(json.load(capture, object_pairs_hook=unique_fields), timing=args.timing)
    except (OSError, ValueError, OverflowError, RecursionError):
        parser.error('Capture or study input is unavailable or invalid.')
    print(json.dumps(output, sort_keys=True, allow_nan=False))


if __name__ == '__main__':
    main()
