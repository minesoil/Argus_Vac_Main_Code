"""Offline 2×2 registration ablation. All fits use strict convergence."""

import argparse
from collections import Counter
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np


HERE = Path(__file__).resolve().parent
PACKAGE = HERE.parents[1] / 'argus_avoidance'
sys.path.insert(0, str(PACKAGE.parent))
VARIANTS = (('baseline', False, False), ('symmetric_edges', True, False),
            ('residual_ties', False, True), ('symmetric_edges_and_residual_ties', True, True))
HELD_OUT_SEEDS = (13, 23, 31, 43, 53, 61, 73, 97)
HELD_OUT_MIRROR_SEED = 113


def load_private(source, name):
    spec = importlib.util.spec_from_file_location(name, source)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module  # Dataclass decoration needs its defining module during import.
    try:
        spec.loader.exec_module(module)
    finally:
        del sys.modules[name]
    return module


def edge_masks(points, gap=None):
    """Compare the existing leading endpoint with the trailing endpoint."""
    lengths = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)
    limits = np.minimum(.48, .024 + 2.1 * (math.tau / len(points)) * np.linalg.norm(points, axis=1))
    forward = (lengths > .002) & (lengths < limits)
    reverse = (lengths > .002) & (lengths < np.roll(limits, -1))
    if gap is not None:
        forward[(gap - 1) % 71] = reverse[(gap - 1) % 71] = False
    return forward, reverse


def variant(symmetric, alternative_ties, masks):
    relative = load_private(PACKAGE / 'v3/relative.py', 'argus_avoidance.v3._edge_relative')
    segments, nearest = relative._segments, relative._nearest

    def select(points, gap=None):
        edges = segments(points, gap)
        forward, reverse = edge_masks(points, gap)
        masks['clouds'] += 1
        masks['edge_candidates'] += len(points)
        masks['orientation_dependent'] += int(np.count_nonzero(forward != reverse))
        masks['forward_only'] += int(np.count_nonzero(forward & ~reverse))
        masks['reverse_only'] += int(np.count_nonzero(reverse & ~forward))
        if len(edges[0]) != int(np.count_nonzero(forward)):
            raise ValueError('Diagnostic mask diverged from the baseline segment selector')
        keep = reverse[forward] if symmetric else slice(None)
        selected = tuple(part[keep] for part in edges)
        masks['retained_edges'] += len(selected[0])
        return selected

    def rank(points, edges, limit, study_fit=None):
        # The alias check omits the last argument; leave that ranking untouched.
        return nearest(points, edges, limit, alternative_ties and study_fit is not None)

    relative._segments, relative._nearest = select, rank
    return relative


def input_identity(reference, target):
    """Identify ordered fit inputs without emitting the clouds."""
    digest = hashlib.sha256()
    for cloud in (reference, target):
        digest.update(np.asarray(cloud.shape, dtype='<i8').tobytes())
        digest.update(np.asarray(cloud, dtype='<f8').tobytes())
    return digest.digest()


class Audit:
    def __init__(self, relative, difference, pair_limit):
        self.relative, self.difference = relative, difference
        self.pair_limit = pair_limit
        self.identities, self.accepted, self.errors = [], [], []

    def align(self, reference, target, *, study_fit=False):
        if study_fit:
            raise ValueError('All experimental variants must use strict convergence')
        self.identities.append(input_identity(reference, target))
        self.errors.append(None)
        try:
            match = self.relative.align(reference, target)
        except np.linalg.LinAlgError:
            self.accepted.append(False)
            raise
        self.accepted.append(match.pose is not None)
        return match

    def measure_error(self, actual, truth):
        metres, degrees = self.difference(actual, truth)
        self.errors[-1] = (metres, degrees)
        return metres, degrees

    def summary(self, baseline):
        if self.identities != baseline.identities:
            raise ValueError('Ordered fit identities differ from the baseline')
        if any(accepted != (error is not None) for accepted, error in zip(self.accepted, self.errors, strict=True)):
            raise ValueError('Missing known truth for an accepted fit')
        changed = Counter(zip(baseline.accepted, self.accepted, strict=True))
        common = [(before, after) for before, after in zip(baseline.errors, self.errors, strict=True)
                  if before is not None and after is not None]

        def outside(error):
            return error is not None and any(value > limit for value, limit in zip(error, self.pair_limit))

        outside_lost = sum(after is None and outside(before)
                           for before, after in zip(baseline.errors, self.errors, strict=True))
        outside_gained = sum(before is None and outside(after)
                             for before, after in zip(baseline.errors, self.errors, strict=True))
        common_crossings = Counter((outside(before), outside(after)) for before, after in common)
        return dict(fits=len(self.accepted), matches=sum(self.accepted),
                    lost_vs_baseline=changed[True, False], gained_vs_baseline=changed[False, True],
                    outside_limit_lost_vs_baseline=outside_lost,
                    outside_limit_gained_vs_baseline=outside_gained,
                    errors=error_summary([error for error in self.errors if error is not None]),
                    commonly_accepted=dict(pairs=len(common),
                                           moved_within_limit=common_crossings[True, False],
                                           moved_outside_limit=common_crossings[False, True],
                                           baseline=error_summary([before for before, _ in common]),
                                           variant=error_summary([after for _, after in common])))


def error_summary(errors):
    return dict(translation_error_mm=distribution([1000 * point[0] for point in errors]),
                yaw_error_deg=distribution([point[1] for point in errors]))


def distribution(values):
    if not values:
        return None
    median, p95, worst = np.percentile(values, (50, 95, 100))
    return dict(median=round(float(median), 6), p95=round(float(p95), 6), worst=round(float(worst), 6))


def strict_case(case):
    fields = ('requested_pairs', 'eligible_pairs', 'truth_pairs', 'stationary_truth_pairs', 'rejections')
    return {**{field: case[field] for field in fields}, 'strict': case['variants']['strict'],
            'outside': sum(item['strict'] for item in case['accepted_outside_truth_limit_by_outcome'].values())}


def matrix_projection(report):
    moving, stationary = [], []
    for case in report['cases']:
        identity = {key: case[key] for key in ('room', 'scenario', 'noise_mm', 'known_step_mm_deg')}
        moving.append(dict(**identity, **strict_case(case['motion'])))
        if case['noise_mm']:
            stationary.append(dict(**identity, **strict_case(case['stationary_control'])))
    stationary.extend(dict(room=room, **strict_case(case))
                      for room, case in sorted(report['zero_noise_stationary'].items()))
    return moving, stationary


def mirror_projection(report):
    return [(room['room'], room['verification'], room['totals']['strict'], [
        (tuple(case['step']), case['noise_mm'], case['modes']['strict']) for case in room['cases']
    ]) for room in report['rooms']]


def measure(symmetric, alternative_ties, *, held_out=False):
    matrix = load_private(HERE / 'run_matrix.py', '_edge_matrix')
    mirrors = load_private(HERE / 'run_mirrors.py', '_edge_mirrors')
    study = load_private(PACKAGE / 'v3/registration_study.py', 'argus_avoidance.v3._edge_study')
    masks = {'matrix': Counter(), 'mirrors': Counter()}
    if held_out:
        matrix.SEEDS, mirrors.SEED = HELD_OUT_SEEDS, HELD_OUT_MIRROR_SEED
    truth = Audit(variant(symmetric, alternative_ties, masks['matrix']), study.difference, study.PAIR_LIMIT)
    reflection = Audit(variant(symmetric, alternative_ties, masks['mirrors']), study.difference, study.PAIR_LIMIT)
    matrix.MODES = study.MODES = mirrors.MODES = ('strict',)
    matrix.study, study.align, study.difference = study.study, truth.align, truth.measure_error
    mirrors.align, mirrors.difference = reflection.align, reflection.measure_error
    return (matrix_projection(matrix.matrix()), mirror_projection(mirrors.measure()),
            truth, reflection, masks, matrix.SEEDS, mirrors.SEED)


def run(*, held_out=False):
    if not held_out:
        saved_matrix = matrix_projection(json.loads((HERE / 'matrix.json').read_text(encoding='utf-8')))
        saved_mirrors = mirror_projection(json.loads((HERE / 'mirrors.json').read_text(encoding='utf-8')))
    variants = {}
    for name, symmetric, alternative_ties in VARIANTS:
        matrix, mirrors, truth, reflection, masks, matrix_seeds, mirror_seed = measure(
            symmetric, alternative_ties, held_out=held_out)
        if name == 'baseline':
            if not held_out and (matrix != saved_matrix or mirrors != saved_mirrors):
                raise ValueError('Strict baseline does not match the saved reports')
            baseline_truth, baseline_reflection = truth, reflection
        moving, stationary = matrix
        variants[name] = dict(
            matrix=dict(**truth.summary(baseline_truth), masks=dict(masks['matrix']),
                        moving_pairs=sum(case['eligible_pairs'] for case in moving),
                        stationary_pairs=sum(case['eligible_pairs'] for case in stationary),
                        stationary_matches=sum(case['strict']['stationary_matches'] for case in stationary),
                        false_stationary_movement=sum(case['strict']['false_stationary_movement'] for case in stationary),
                        accepted_outside_truth_limit=sum(case['outside'] for case in moving + stationary)),
            mirrors=dict(**reflection.summary(baseline_reflection), masks=dict(masks['mirrors']),
                         by_room={room: totals for room, _, totals, _ in mirrors}),
        )
    return dict(baseline_matches_saved_matrix_and_mirrors=None if held_out else True,
                matrix_seeds=matrix_seeds, mirror_seed=mirror_seed, iterations=12, damping=False, variants=variants)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--held-out', action='store_true', help='Use separate fixed seeds without the saved comparison')
    args = parser.parse_args()
    print(json.dumps(run(held_out=args.held_out), allow_nan=False, sort_keys=True))
