"""Compare both V33 selectors on generated challenge clips and print evidence."""

import argparse
import math

from .challenge_cases import challenges
from .scenes import DEFAULT_SEED
from .score import FALSE_MOTION_PX, LARGE_ERROR_PX, METHODS, score_trace
from .study import paired_trace


LABELS = {'baseline': 'Current selector', 'candidate': '4 × 2 grid'}


def _example(case, start, target, truth):
    source = case['rows'][start]
    methods = {}
    for method in METHODS:
        row = target[method]
        estimate = row['measured_px'] if row['fit_from'] == start else None
        fit_truth = target['known']['fit_shift_px'][method]
        error = math.dist(estimate, fit_truth) if estimate is not None and fit_truth is not None else None
        methods[method] = dict(reason=row['reason'], fit_from=row['fit_from'],
                               estimate_px=estimate, error_px=error)
    return dict(endpoints=(source['slot'], target['slot']),
                digests=(source['input']['sha256'], target['input']['sha256']),
                truth_px=truth, methods=methods)


def _first_pair(case):
    target = case['rows'][1]
    return _example(case, 0, target, target['known']['adjacent_shift_px'])


def _highlight_example(case):
    first_error = None
    for row in case['rows']:
        for method in reversed(METHODS):
            fit = row[method]
            truth = row['known']['fit_shift_px'][method]
            measured = fit['measured_px']
            if (fit['reason'] != 'tracked' or truth is None or measured is None
                    or math.dist(measured, truth) <= LARGE_ERROR_PX):
                continue
            example = _example(case, fit['fit_from'], row, truth)
            if method == 'candidate' and example['methods']['baseline']['estimate_px'] is None:
                return dict(example, selection='grid_only_error')
            if first_error is None:
                first_error = example
    if first_error is not None:
        return dict(first_error, selection='first_large_error')
    return dict(_first_pair(case), selection='no_large_error')


def compare(seed=DEFAULT_SEED):
    """Return score aggregates and the first pairs in the repeated-pattern examples."""
    trace = paired_trace(seed, challenges(seed))
    examples = {case['name']: _first_pair(case) for case in trace['cases']
                if case['name'] in {'tile_repeat', 'tile_small_step'}}
    highlighted = next(case for case in trace['cases'] if case['name'] == 'tile_repeat_highlights')
    examples['tile_repeat_highlights'] = _highlight_example(highlighted)
    same_pair = examples['tile_repeat']['digests'] == examples['tile_small_step']['digests']
    return dict(scores=score_trace(trace), examples=examples, identical_aliased_inputs=same_pair)


def _shift(pair):
    if pair is None:
        return 'no estimate'
    return f'({pair[0]:+.3f}, {pair[1]:+.3f}) px'


def _number(value):
    return '—' if value is None else f'{value:.3f}'


def _show_example(title, example):
    first, second = (slot + 1 for slot in example['endpoints'])
    print(f'{title}, steps {first} to {second}, generated shift {_shift(example["truth_px"])}')
    for method, fit in example['methods'].items():
        reason = fit['reason']
        if fit['fit_from'] is not None and fit['fit_from'] != first - 1:
            reason += f' on a different pair starting at step {fit["fit_from"] + 1}'
        error = f' · error {fit["error_px"]:.3f} px' if fit['error_px'] is not None else ''
        print(f'  {LABELS[method]:17} {_shift(fit["estimate_px"]):>20}  {reason}{error}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED, help='Seed for generated pixels.')
    args = parser.parse_args()
    result = compare(args.seed)
    scores = result['scores']
    total = scores['total']
    pair = total['paired']
    print(f'Generated camera study | Seed {args.seed} | {len(scores["cases"])} clips | HOLD')
    print()
    for method in METHODS:
        counts = total[method]['counts']
        error = total[method]['error_px']
        common = pair['common_error_px'][method]
        only = pair[f'{method}_only_count']
        print(LABELS[method])
        print(f'  Immediate fits {counts["accepted_adjacent"]}/{counts["scheduled"]}  '
              f'Missed adjacent slots {counts["scheduled"] - counts["accepted_adjacent"]}  '
              f'Duplicate bridges {counts["accepted_duplicate_bridge"]}')
        print(f'  Accepted fits with known truth {error["count"]}  '
              f'Unknown truth {counts["unknown_accepted"]}  '
              f'Accepted by this method only {only}')
        print(f'  Known error median / p95 / max (px)  '
              f'{_number(error["median"])} / {_number(error["p95"])} / {_number(error["max"])}')
        print(f'  Common-pair error median / p95 (px)  {_number(common["median"])} / {_number(common["p95"])}')
        print(f'  Error > {LARGE_ERROR_PX:g} px  {counts["large_error"]}  '
              f'Still estimates > {FALSE_MOTION_PX:g} px  '
              f'{counts["stationary_false_motion"]}/{counts["stationary_accepted"]}')
    print(f'Common fits with known shifts {pair["common_both_known"]}/{pair["common_count"]}. '
          f'Baseline-only fits lost by grid {pair["baseline_only_count"]}.')
    print()
    examples = result['examples']
    _show_example('Periodic pattern, longer shift', examples['tile_repeat'])
    _show_example('Periodic pattern, shorter shift', examples['tile_small_step'])
    if result['identical_aliased_inputs']:
        print('Both pairs contain identical pictures. The pattern repeats every 16 columns, so shifts of '
              '17 and 1 pixels look the same to either selector.')
    print()
    highlighted = examples['tile_repeat_highlights']
    _show_example('Longer shift with bright highlights', highlighted)
    if highlighted['selection'] == 'grid_only_error':
        print(f'First fit accepted only by the grid with error above {LARGE_ERROR_PX:g} px.')
    elif highlighted['selection'] == 'first_large_error':
        print(f'First accepted fit with error above {LARGE_ERROR_PX:g} px in this clip.')
    else:
        print(f'No accepted fit with known error above {LARGE_ERROR_PX:g} px in this clip. Showing the first pair.')


if __name__ == '__main__':
    main()
