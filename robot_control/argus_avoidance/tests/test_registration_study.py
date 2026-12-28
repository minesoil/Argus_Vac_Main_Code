"""Offline A/B registration denominators and gap isolation."""

import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from argus_avoidance.v3 import registration_study as experiment
from argus_avoidance.v3.relative import Match
from argus_avoidance.v3.sweep_data import FORMAT


def row(sequence, index, *, age=.08, ranges=None):
    now = 1. + index * .125
    return dict(now=now, sweep=dict(sequence=sequence, started=now-age, finished=now-.01,
                                    nodes=360, ranges=[2.] * 72 if ranges is None else ranges))


def capture(rows):
    return dict(format=FORMAT, pose=[7.5, .08, 0.], samples=len(rows), rows=rows)


class RegistrationStudyTests(unittest.TestCase):
    def test_decimation_duplicates_and_bad_rows_never_bridge(self):
        missing = [2.] * 71 + [None]
        rows = [row(1, 0), row(2, 1), row(5, 2), row(6, 3), row(6, 4), row(7, 5),
                dict(now=1. + 6 * .125, sweep=None), row(8, 7), row(9, 8, ranges=missing),
                row(10, 9), row(11, 10, age=.31), row(12, 11, ranges=[True] * 72),
                row(13, 12), row(14, 13)]
        with (patch.object(experiment, 'binned', side_effect=lambda sweep, _: sweep.sequence),
              patch.object(experiment, 'align', return_value=Match('matched', (0., 0., 0.))) as align):
            report = experiment.study(capture(rows))
        self.assertEqual([call.args for call in align.call_args_list],
                         [(1, 2), (1, 2), (5, 6), (5, 6), (13, 14), (13, 14)])
        self.assertEqual(report['eligible_pairs'], 3)
        self.assertEqual(report['sequence_deltas']['3'], 1)
        self.assertEqual(report['decimated_transitions'], 1)
        self.assertEqual(report['skipped_revolutions'], 2)
        self.assertEqual(report['rejections'], {'duplicate': 1, 'missing': 1, 'incomplete': 1,
                                               'malformed': 1, 'stale_or_clock': 1})
        self.assertEqual(report['ground_truth_pairs'], 0)
        self.assertIsNone(report['variants']['strict']['translation_error_m'])

    def test_pairs_require_nonoverlap_and_fresh_reference(self):
        overlapping = row(2, 1, age=.15)
        is_fresh = row(3, 2, age=.19)
        expired = row(4, 3)
        with patch.object(experiment, 'align') as align:
            report = experiment.study(capture([row(1, 0), overlapping, is_fresh, expired]))
        align.assert_not_called()
        self.assertEqual(report['eligible_pairs'], 0)
        self.assertEqual(report['rejections'], {'pair_expired': 1, 'stale_or_clock': 1})

    def test_rejected_high_sequence_cannot_poison_fresh_pairs_or_gap_counts(self):
        for bad in (row(999, 1, ranges=[True] * 72), row(999, 1, age=.31)):
            rows = [row(1, 0), bad, row(2, 2), row(3, 3)]
            with (patch.object(experiment, 'binned', side_effect=lambda sweep, _: sweep.sequence),
                  patch.object(experiment, 'align', return_value=Match('matched', (0., 0., 0.))) as align):
                report = experiment.study(capture(rows))
            self.assertEqual([call.args for call in align.call_args_list], [(2, 3), (2, 3)])
            self.assertEqual(report['eligible_pairs'], 1)
            self.assertEqual(report['sequence_deltas'], {'1': 1})
            self.assertEqual(report['decimated_transitions'], 0)
            self.assertEqual(report['skipped_revolutions'], 0)

    def test_same_pair_inputs_and_honest_threshold_denominators(self):
        rows = [row(i + 1, i) for i in range(5)]
        truth = [(0., 0., 0.)] * 4
        matches = {
            (1, False): Match('matched', (.006, 0., 0.)),
            (2, True): Match('matched', (0., 0., .02)),
            (3, False): Match('matched', (.015, 0., 0.)),
            (3, True): Match('matched', (0., 0., 0.)),
        }
        points = {i: object() for i in range(1, 6)}

        def fit(before, after, *, study_fit):
            index = next(i for i, value in points.items() if value is before)
            self.assertIs(after, points[index + 1])
            return matches.get((index, study_fit), Match('ambiguous_geometry'))

        with (patch.object(experiment, 'binned', side_effect=lambda sweep, _: points[sweep.sequence]),
              patch.object(experiment, 'align', side_effect=fit)):
            report = experiment.study(capture(rows), truth=truth)
        self.assertEqual(report['outcomes'], {'strict_only': 1, 'study_only': 1, 'both': 1, 'neither': 1})
        self.assertEqual(report['cross_fit_disagreements'], 1)
        self.assertEqual(report['ground_truth_pairs'], 4)
        self.assertEqual(report['stationary_truth_pairs'], 4)
        self.assertEqual(report['variants']['strict']['truth_error_samples'], 2)
        self.assertEqual(report['variants']['strict']['stationary_matches'], 2)
        self.assertEqual(report['variants']['strict']['false_stationary_movement'], 2)
        self.assertEqual(report['variants']['study']['stationary_matches'], 2)
        self.assertEqual(report['variants']['study']['false_stationary_movement'], 1)
        self.assertEqual(report['truth_outside_pair_limit'], {
            'strict_only': {'truth_pairs': 1, 'strict': 0, 'study': 0},
            'study_only': {'truth_pairs': 1, 'strict': 0, 'study': 1},
            'both': {'truth_pairs': 1, 'strict': 1, 'study': 0},
        })
        self.assertEqual(report['variants']['strict']['translation_error_m'],
                         dict(p50=.0105, p95=.01455, worst=.015))

    def test_real_synthetic_cases_are_repeatable_and_reject_symmetry(self):
        first = experiment.synthetic()
        self.assertEqual(experiment.synthetic(), first)
        self.assertEqual(set(first), {'known_motion', 'stationary_noise', 'repeated_features', 'rotational_alias'})
        for name in first:
            self.assertEqual(first[name]['eligible_pairs'], 4)
        self.assertEqual(first['rotational_alias']['outcomes']['neither'], 4)
        self.assertEqual(first['stationary_noise']['stationary_truth_pairs'], 4)
        self.assertEqual(first['known_motion']['stationary_truth_pairs'], 0)
        self.assertEqual(first['known_motion']['variants']['strict']['truth_error_samples'], 4)

    def test_invalid_capture_and_unrepresentable_input_do_not_escape_as_exceptions(self):
        for data in (None, dict(format=FORMAT, rows=[], samples=0),
                     capture([row(1, 0)]) | {'pose': [7.5, 10**400, 0.]}):
            with self.subTest(data=type(data)), self.assertRaises(ValueError):
                experiment.study(data)
        rows = [row(1, 0), row(10**400, 1), row(3, 2)]
        report = experiment.study(capture(rows))
        self.assertEqual(report['eligible_pairs'], 0)
        self.assertEqual(report['rejections'], {'malformed': 1})

    def test_capture_cli_emits_only_aggregate_data(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / 'private-label.json'
            data = capture([row(1, 0), row(2, 1)])
            data['raw_returns'] = 'private marker'
            path.write_text(json.dumps(data), encoding='utf-8')
            result = subprocess.run([sys.executable, '-B', '-m', experiment.__name__, '--capture',
                                     str(path)], capture_output=True, text=True, timeout=15)
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report['eligible_pairs'], 1)
        for private in ('private marker', 'private-label', 'drive_enabled', 'endpoint'):
            self.assertNotIn(private, result.stdout)

    def test_optional_timing_counts_both_fits_on_the_same_denominator(self):
        report = experiment.study(capture([row(1, 0), row(2, 1)]), timing=True)
        for result in report['variants'].values():
            self.assertEqual(result['runtime_samples'], report['eligible_pairs'])
            self.assertIsNotNone(result['runtime_ms'])


if __name__ == '__main__':
    unittest.main()
