"""Score existing paired synthetic traces on identical frame endpoints."""

import argparse
from collections import Counter
import json
import math

import numpy as np

from .scenes import DEFAULT_SEED
from .study import paired_trace


METHODS = ('baseline', 'candidate')
FALSE_MOTION_PX = .25
LARGE_ERROR_PX = .5


def _error_stats(errors):
    errors = [error for error in errors if error is not None]
    if not errors:
        return dict(count=0, median=None, p95=None, max=None)
    return dict(count=len(errors), median=float(np.median(errors)),
                p95=float(np.percentile(errors, 95)), max=max(errors))


def _event(row, result=None):
    event = dict(slot=row['slot'], now_ns=row['input']['now_ns'])
    if result is not None:
        event['reason'] = result['reason']
    return event


def _elapsed_ms(first, last):
    return (last['now_ns'] - first['now_ns']) / 1_000_000 if last is not None else None


def _episode_end(episode, row, boundary):
    end = _event(row)
    failure = episode['failure']
    episode.update(
        end=end, boundary=boundary,
        reference_ms=_elapsed_ms(failure, episode['first_reference']),
        accepted_ms=_elapsed_ms(failure, episode['first_accepted']),
        within_half_pixel_ms=_elapsed_ms(failure, episode['first_within_half_pixel']),
        unflagged_ms=_elapsed_ms(failure, episode['first_unflagged']),
        observed_ms=_elapsed_ms(failure, end),
        accepted_censored=episode['first_accepted'] is None,
        within_half_pixel_censored=episode['first_within_half_pixel'] is None,
        unflagged_censored=episode['first_unflagged'] is None,
    )


def _continuity(edges, *, require_known=False, adjacent_only=False):
    longest = current = joins = 0
    previous_end = None
    for edge in edges.values():
        start, end = edge['endpoints']
        if ((require_known and edge['error_px'] is None)
                or (adjacent_only and end - start != 1)):
            previous_end, current = None, 0
            continue
        joined = start == previous_end
        joins += int(joined)
        current = current + 1 if joined else 1
        longest = max(longest, current)
        previous_end = end
    return dict(joins=joins, longest_chain_fits=longest)


def _measure(case, method):
    rows = case['rows']
    counts = dict(scheduled=0, accepted=0, accepted_adjacent=0, accepted_duplicate_bridge=0,
                  accepted_other=0, references=0, resets=0, invalid_or_missing=0,
                  unknown_scheduled=0, unknown_accepted=0, duplicate_polls=0, stationary_accepted=0,
                  stationary_false_motion=0, large_error=0)
    edges, reasons, episodes, flags = {}, Counter(), [], []
    episode = None
    for row in rows:
        result = row[method]
        reason = result['reason']
        reasons[reason] += 1
        reference = reason in ('initial', 'gap') and result['reference_after'] == row['slot']
        counts['scheduled'] += int(row['opportunity'])
        counts['unknown_scheduled'] += int(row['opportunity'] and row['known']['adjacent_shift_px'] is None)
        counts['references'] += int(reference)
        counts['resets'] += int(result['reset'])
        counts['invalid_or_missing'] += int(reason in ('invalid_capture', 'network_failure'))
        counts['duplicate_polls'] += int(reason == 'duplicate_poll')
        error, false_motion = None, False
        if reason == 'tracked':
            endpoints = (result['fit_from'], row['slot'])
            truth = row['known']['fit_shift_px'][method]
            observed = result['measured_px']
            stationary = truth is not None and not any(truth)
            error = math.dist(observed, truth) if truth is not None else None
            false_motion = stationary and math.hypot(*observed) > FALSE_MOTION_PX
            large_error = error is not None and error > LARGE_ERROR_PX
            edge = dict(endpoints=endpoints, error_px=error, known_px=truth, measured_px=observed,
                        stationary_false_motion=false_motion, large_error=large_error)
            edges[endpoints] = edge
            if false_motion or large_error:
                flags.append(edge)
            adjacent = endpoints[1] - endpoints[0] == 1
            bridge = result['bridges_duplicate_poll']
            counts['accepted'] += 1
            counts['accepted_adjacent'] += int(adjacent)
            counts['accepted_duplicate_bridge'] += int(bridge)
            counts['accepted_other'] += int(not adjacent and not bridge)
            counts['unknown_accepted'] += int(error is None)
            counts['stationary_accepted'] += int(stationary)
            counts['stationary_false_motion'] += int(false_motion)
            counts['large_error'] += int(large_error)
        elif row['opportunity'] and reason != 'duplicate_poll':
            if episode is not None and episode['first_accepted'] is not None:
                _episode_end(episode, row, 'next_break')
                episode = None
            if episode is None:
                episode = dict(failure=_event(row, result), first_reference=None,
                               first_accepted=None, first_within_half_pixel=None,
                               first_unflagged=None)
                episodes.append(episode)
        if episode is not None:
            if reference and episode['first_reference'] is None:
                episode['first_reference'] = _event(row, result)
            if reason == 'tracked' and episode['first_accepted'] is None:
                episode['first_accepted'] = _event(row, result)
            if error is not None and error <= LARGE_ERROR_PX:
                if episode['first_within_half_pixel'] is None:
                    episode['first_within_half_pixel'] = _event(row, result)
                if not false_motion and episode['first_unflagged'] is None:
                    episode['first_unflagged'] = _event(row, result)
    if episode is not None:
        _episode_end(episode, rows[-1], 'case_end')
    continuity = dict(all_accepted=_continuity(edges), known_only=_continuity(edges, require_known=True),
                      known_adjacent=_continuity(edges, require_known=True, adjacent_only=True))
    return dict(counts=counts, reasons=dict(reasons), continuity=continuity,
                error_px=_error_stats(edge['error_px'] for edge in edges.values()),
                flags=flags, recovery=episodes), edges


def _paired(baseline, candidate):
    common = sorted(baseline.keys() & candidate.keys())
    left = sorted(baseline.keys() - candidate.keys())
    right = sorted(candidate.keys() - baseline.keys())
    both_known = [k for k in common if baseline[k]['error_px'] is not None
                  and candidate[k]['error_px'] is not None]
    common_errors = {method: _error_stats(edges[key]['error_px'] for key in both_known)
                     for method, edges in zip(METHODS, (baseline, candidate), strict=True)}
    return dict(common_count=len(common), common_both_known=len(both_known),
                common_error_px=common_errors, baseline_only_count=len(left),
                baseline_only_error_px=_error_stats(baseline[key]['error_px'] for key in left),
                candidate_only_count=len(right),
                candidate_only_error_px=_error_stats(candidate[key]['error_px'] for key in right),
                newly_large_error=[key for key, edge in sorted(candidate.items())
                                   if edge['large_error'] and not baseline.get(key, {}).get('large_error')],
                newly_stationary_false_motion=[key for key, edge in sorted(candidate.items())
                                             if edge['stationary_false_motion']
                                             and not baseline.get(key, {}).get('stationary_false_motion')])


def _total(measured, edges, method):
    counts, reasons = Counter(), Counter()
    continuity = {}
    flags, recovery = [], []
    for index, case in enumerate(measured):
        result = case[method]
        counts.update(result['counts'])
        reasons.update(result['reasons'])
        for category, values in result['continuity'].items():
            aggregate = continuity.setdefault(category, dict(joins=0, longest_chain_fits=0))
            aggregate['joins'] += values['joins']
            aggregate['longest_chain_fits'] = max(aggregate['longest_chain_fits'], values['longest_chain_fits'])
        flags.extend(dict(case=case['name'], case_index=index, **event) for event in result['flags'])
        recovery.extend(dict(case=case['name'], case_index=index, **event) for event in result['recovery'])
    return dict(counts=dict(counts), reasons=dict(reasons), continuity=continuity,
                error_px=_error_stats(edge['error_px'] for edge in edges.values()),
                flags=flags, recovery=recovery)


def score_trace(trace):
    """Summarize one trace. Case indexes keep identically named cases independent."""
    cases = []
    all_edges = {method: {} for method in METHODS}
    for index, case in enumerate(trace['cases']):
        summary = dict(name=case['name'])
        case_edges = {}
        for method in METHODS:
            summary[method], case_edges[method] = _measure(case, method)
            all_edges[method].update({(index, *key): value for key, value in case_edges[method].items()})
        summary['paired'] = _paired(**case_edges)
        cases.append(summary)
    total = {method: _total(cases, all_edges[method], method) for method in METHODS}
    total['paired'] = _paired(**all_edges)
    return dict(source=trace['source'], seed=trace['seed'], recipe_version=trace['recipe_version'],
                false_motion_threshold_px=FALSE_MOTION_PX, large_error_threshold_px=LARGE_ERROR_PX,
                cases=cases, total=total)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED)
    parser.add_argument('--summary', action='store_true', help='Output only aggregate results.')
    args = parser.parse_args()
    report = score_trace(paired_trace(args.seed))
    if args.summary:
        del report['cases']
    print(json.dumps(report, allow_nan=False))


if __name__ == '__main__':
    main()
