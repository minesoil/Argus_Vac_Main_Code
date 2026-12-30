"""Aggregate a declared partition of the offline V33 image-space comparison."""

import argparse
import json
from statistics import median

import cv2

from .challenge_cases import challenges
from .score import METHODS, score_trace
from .study import paired_trace


DEVELOPMENT = tuple(range(3012, 3016))
RESERVED = {
    'recipe': tuple(52021 + 97 * index for index in range(48)),
    'challenge': tuple(78013 + 131 * index for index in range(24)),
}
MANIFEST = {
    'recipe': (
        ('stationary_distinct_noise', 5), ('horizontal_uniform', 5), ('vertical_uniform', 5),
        ('horizontal_uneven', 5), ('scene_change', 5), ('blurred_vertical', 5), ('dim_horizontal', 5),
        ('missing_bad_duplicate_and_gap', 12), ('frozen_then_recovery', 6),
        ('tight_cluster_then_recovery', 5), ('dominant_cluster_with_weak_texture', 5),
    ),
    'challenge': tuple((name, 8) for name in (
        'still_noise', 'still_dim_quantized', 'right_subpixel', 'left_down', 'up_blurred',
        'edge_of_grid', 'one_small_patch', 'one_bright_patch', 'two_bright_patches',
        'tile_repeat', 'tile_repeat_highlights', 'tile_small_step', 'independent_foreground',
        'fixed_occluder', 'drop_corrupt_recover', 'outage_ends_clip',
    )),
}
RESULT_FIELDS = ('reason', 'reference_after', 'reset', 'fit_from', 'measured_px',
                 'bridges_duplicate_poll')


def _complete_partition(traces, family, seeds):
    manifest = MANIFEST[family]
    for seed, trace in zip(seeds, traces, strict=True):
        if trace['seed'] != seed:
            raise ValueError(f'Partition seed order mismatch: expected {seed}, got {trace["seed"]}')
        actual = tuple((case['name'], len(case['rows'])) for case in trace['cases'])
        if actual != manifest:
            raise ValueError(f'Partition clip names, order or slot counts differ for {family} seed {seed}')
        yield trace


def _compact_case(case):
    rows = []
    for index, row in enumerate(case['rows']):
        if not isinstance(row, dict) or type(row.get('slot')) is not int or row['slot'] != index:
            raise ValueError(f'Expected sequential integer slot {index} in {case["name"]}')
        if row.get('opportunity') is not (index > 0):
            raise ValueError(f'Invalid Boolean opportunity for slot {index} in {case["name"]}')
        scoring = dict(slot=row['slot'], opportunity=row['opportunity'], known=row['known'],
                       input={'now_ns': row['input']['now_ns']})
        for method in METHODS:
            scoring[method] = {key: row[method][key] for key in RESULT_FIELDS}
        rows.append(scoring)
    return dict(name=case['name'], rows=rows)


def _recovery(episodes):
    result = dict(episodes=len(episodes))
    for stage in ('reference', 'accepted', 'within_half_pixel', 'unflagged'):
        times = [row[f'{stage}_ms'] for row in episodes if row[f'{stage}_ms'] is not None]
        result[stage] = dict(observed=len(times), censored=len(episodes) - len(times),
                             median_ms=median(times) if times else None)
    return result


def aggregate_traces(traces):
    """Score compacted clips together to pool individual fit errors across seeds."""
    cases, seeds, versions = [], [], None
    for trace in traces:
        if trace['source'] != 'synthetic_only' or trace['seed'] in seeds:
            raise ValueError('Expected one generated trace per distinct seed')
        version = {name: trace[name] for name in ('recipe_version', 'opencv_version', 'numpy_version')}
        if versions is not None and versions != version:
            raise ValueError('Software or recipe version differs between traces')
        versions = version
        seeds.append(trace['seed'])
        cases.extend(_compact_case(case) for case in trace['cases'])
        del trace
    if not cases:
        raise ValueError('Expected at least one generated clip')

    scored = score_trace(dict(source='synthetic_only', seed=None, cases=cases,
                              recipe_version=versions['recipe_version']))
    total = scored['total']
    methods = {}
    for method in METHODS:
        result = total[method]
        methods[method] = dict(counts=result['counts'], reasons=result['reasons'],
                               continuity=result['continuity'], error_px=result['error_px'],
                               recovery=_recovery(result['recovery']))
    paired = total['paired'].copy()
    for flag in ('newly_large_error', 'newly_stationary_false_motion'):
        paired[f'{flag}_count'] = len(paired.pop(flag))
    paired['net_accepted_gain'] = paired['candidate_only_count'] - paired['baseline_only_count']
    paired['net_adjacent_gain'] = (methods['candidate']['counts']['accepted_adjacent']
                                   - methods['baseline']['counts']['accepted_adjacent'])
    return dict(source='synthetic_only', units=dict(error='px', recovery='ms'),
                seeds=seeds, clips=len(cases), versions=versions, methods=methods, paired=paired,
                false_motion_threshold_px=scored['false_motion_threshold_px'],
                large_error_threshold_px=scored['large_error_threshold_px'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--family', choices=RESERVED, required=True)
    parser.add_argument('--partition', choices=('development', 'reserved'), required=True)
    args = parser.parse_args()
    seeds = DEVELOPMENT if args.partition == 'development' else RESERVED[args.family]
    cv2.setNumThreads(1)
    traces = (paired_trace(seed, challenges(seed) if args.family == 'challenge' else None)
              for seed in seeds)
    report = aggregate_traces(_complete_partition(traces, args.family, seeds))
    report.update(family=args.family, partition=args.partition, opencv_threads=cv2.getNumThreads())
    print(json.dumps(report, separators=(',', ':'), allow_nan=False))


if __name__ == '__main__':
    main()
