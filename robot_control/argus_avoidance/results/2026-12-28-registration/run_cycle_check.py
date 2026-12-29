"""Audit opt-in cycle recovery on paired synthetic matrix and mirror fixtures."""

from collections import Counter
from dataclasses import dataclass
import json
import math

import numpy as np

from run_edge_study import (
    HELD_OUT_MIRROR_SEED,
    HELD_OUT_SEEDS,
    HERE,
    PACKAGE,
    input_identity,
    load_private,
)


EXPECTED_STRICT = {
    'original': (597, 557, 291, 273, 3, 261, 428, 10),
    'held_out': (597, 551, 291, 265, 3, 261, 426, 8),
}
RECOVERABLE_REASONS = {'no_convergence', 'reverse_no_convergence'}


def outside(error, limits):
    return error is not None and any(
        not math.isfinite(value) or value > limit
        for value, limit in zip(error, limits, strict=True)
    )


@dataclass
class Fit:
    identity: bytes
    match: object = None
    truth: tuple | None = None
    error: tuple | None = None

    @property
    def accepted(self):
        return self.match is not None and self.match.pose is not None

    @property
    def reason(self):
        return self.match.reason if self.match is not None else 'numeric_failure'


class Audit:
    def __init__(self, align, difference, *, recover):
        self.fit = align
        self.difference = difference
        self.recover = recover
        self.fits = []

    def align(self, reference, target, *, study_fit=False):
        if study_fit:
            raise ValueError('Cycle recovery must use the strict fitter')
        fit = Fit(input_identity(reference, target))
        self.fits.append(fit)
        if self.recover:
            fit.match = self.fit(reference, target, recover_cycles=True)
        else:
            fit.match = self.fit(reference, target)
        return fit.match

    def measure_error(self, actual, expected):
        fit = self.fits[-1]
        fit.truth = tuple(expected)
        fit.error = self.difference(actual, expected)
        return fit.error

    def mirror_record(self, reference, target, truth, study_fit, limits):
        try:
            self.align(reference, target, study_fit=study_fit)
        except np.linalg.LinAlgError:
            pass
        fit = self.fits[-1]
        fit.truth = tuple(truth)
        if fit.accepted:
            self.measure_error(fit.match.pose, truth)
        return fit.accepted, outside(fit.error, limits), fit.reason


def compare(strict, recovery, pair_limit, stationary_limit):
    counts = dict(pairs=len(strict), strict_matches=0, recovery_matches=0,
                  gained=0, lost=0, changed_accepts=0, changed_failures=0,
                  strict_stationary_matches=0, recovery_stationary_matches=0,
                  strict_false_stationary_movement=0, recovery_false_stationary_movement=0,
                  new_false_stationary_movement=0, strict_truth_breaches=0,
                  recovery_truth_breaches=0, new_truth_breaches=0)
    gains = Counter()
    for before, after in zip(strict, recovery, strict=True):
        if (before.identity != after.identity
                or before.truth is not None and after.truth is not None and before.truth != after.truth):
            raise ValueError('Paired fit inputs or truth differ')
        if any(fit.accepted != (fit.error is not None) for fit in (before, after)):
            raise ValueError('Missing truth error for an accepted fit')
        counts['strict_matches'] += before.accepted
        counts['recovery_matches'] += after.accepted
        if before.accepted and not after.accepted:
            counts['lost'] += 1
        elif after.accepted and not before.accepted:
            counts['gained'] += 1
            gains[before.reason] += 1
        elif before.match != after.match:
            counts['changed_accepts' if before.accepted else 'changed_failures'] += 1

        breaches = [outside(fit.error, pair_limit) for fit in (before, after)]
        stationary = [fit.accepted and fit.truth == (0., 0., 0.) for fit in (before, after)]
        false_motion = [still and outside(fit.error, stationary_limit)
                        for still, fit in zip(stationary, (before, after), strict=True)]
        for i, prefix in enumerate(('strict', 'recovery')):
            counts[prefix + '_truth_breaches'] += breaches[i]
            counts[prefix + '_stationary_matches'] += stationary[i]
            counts[prefix + '_false_stationary_movement'] += false_motion[i]
        counts['new_truth_breaches'] += breaches[1] and not breaches[0]
        counts['new_false_stationary_movement'] += false_motion[1] and not false_motion[0]
    return dict(**counts, gained_by_strict_reason=dict(gains))


def mirror_asymmetry(strict, recovery):
    def flags(fits):
        return [left.accepted != right.accepted
                for left, right in zip(fits[::2], fits[1::2], strict=True)]

    before, after = flags(strict), flags(recovery)
    return dict(reflected_pairs=len(before), strict_asymmetries=sum(before),
                recovery_asymmetries=sum(after),
                new_asymmetries=sum(not a and b for a, b in zip(before, after, strict=True)),
                resolved_asymmetries=sum(a and not b for a, b in zip(before, after, strict=True)))


def run(seed_set):
    matrix = load_private(HERE / 'run_matrix.py', '_cycle_matrix')
    mirrors = load_private(HERE / 'run_mirrors.py', '_cycle_mirrors')
    study = load_private(PACKAGE / 'v3/registration_study.py', 'argus_avoidance.v3._cycle_study')
    relative = load_private(PACKAGE / 'v3/relative.py', 'argus_avoidance.v3._cycle_relative')
    if seed_set == 'held_out':
        matrix.SEEDS, mirrors.SEED = HELD_OUT_SEEDS, HELD_OUT_MIRROR_SEED
    matrix.MODES = study.MODES = mirrors.MODES = ('strict',)

    matrix_audits = [Audit(relative.align, study.difference, recover=enabled) for enabled in (False, True)]
    mirror_audits = [Audit(relative.align, study.difference, recover=enabled) for enabled in (False, True)]

    def matrix_study(data, *, truth):
        reports = []
        for audit in matrix_audits:
            study.align, study.difference = audit.align, audit.measure_error
            reports.append(study.study(data, truth=truth))
        for field in ('eligible_pairs', 'ground_truth_pairs', 'stationary_truth_pairs'):
            if reports[0][field] != reports[1][field]:
                raise ValueError(f'Paired matrix counts differ for {field}')
        return reports[0]

    def mirror_record(reference, target, truth, study_fit):
        records = [audit.mirror_record(reference, target, truth, study_fit, study.PAIR_LIMIT)
                   for audit in mirror_audits]
        return records[0]

    matrix.study, mirrors.fit_record = matrix_study, mirror_record
    matrix_report = matrix.matrix()
    mirror_report = mirrors.measure()
    matrix_fits = [audit.fits for audit in matrix_audits]
    mirror_fits = [audit.fits for audit in mirror_audits]
    limits = study.PAIR_LIMIT, study.STATIONARY_LIMIT
    matrix_counts = compare(*matrix_fits, *limits)
    mirror_counts = dict(**compare(*mirror_fits, *limits), **mirror_asymmetry(*mirror_fits))
    stationary_cases = list(matrix_report['zero_noise_stationary'].values()) + [
        case['stationary_control'] for case in matrix_report['cases'] if case['noise_mm']
    ]
    matrix_counts['stationary_pairs'] = sum(case['stationary_truth_pairs'] for case in stationary_cases)
    actual_strict = (matrix_counts['pairs'], matrix_counts['strict_matches'],
                     matrix_counts['stationary_pairs'], matrix_counts['strict_stationary_matches'],
                     matrix_counts['strict_false_stationary_movement'], mirror_counts['reflected_pairs'],
                     mirror_counts['strict_matches'], mirror_counts['strict_asymmetries'])
    failures = []
    if (actual_strict != EXPECTED_STRICT[seed_set] or matrix_counts['strict_truth_breaches']
            or mirror_counts['strict_truth_breaches']):
        failures.append('strict_baseline_mismatch')
    if mirror_counts['reflected_pairs'] != sum(len(room['cases']) for room in mirror_report['rooms']):
        failures.append('mirror_pair_count_mismatch')
    if not matrix_counts['gained']:
        failures.append('matrix.no_gains')
    for name, counts in (('matrix', matrix_counts), ('mirrors', mirror_counts)):
        if counts['gained_by_strict_reason'].keys() - RECOVERABLE_REASONS:
            failures.append(f'{name}.unexpected_gain_reason')
        for field in ('lost', 'changed_accepts', 'changed_failures', 'new_truth_breaches',
                      'new_false_stationary_movement', 'new_asymmetries'):
            if counts.get(field, 0):
                failures.append(f'{name}.{field}')

    return dict(passed=not failures, failures=failures, matrix_seeds=matrix.SEEDS,
                mirror_seed=mirrors.SEED, matrix=matrix_counts, mirrors=mirror_counts)


def main():
    suites = {seed_set: run(seed_set) for seed_set in EXPECTED_STRICT}
    passed = all(report['passed'] for report in suites.values())
    print(json.dumps(dict(passed=passed, suites=suites), indent=2, sort_keys=True, allow_nan=False))
    return int(not passed)


if __name__ == '__main__':
    raise SystemExit(main())
