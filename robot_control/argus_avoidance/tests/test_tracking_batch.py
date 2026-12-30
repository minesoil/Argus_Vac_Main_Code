"""Aggregate fabricated clips without generating any study inputs."""

from importlib import import_module
import json
import unittest
from unittest.mock import patch


batch = import_module('results.2026-12-30-tracking.batch')


def _result(reason, *, source=None, after=None, measured=None, reset=False):
    return dict(reason=reason, reference_after=after, reset=reset, fit_from=source,
                measured_px=measured, bridges_duplicate_poll=False, features={'unused': object()})


def _row(slot, baseline, candidate=None, true_shift=None):
    return dict(slot=slot, opportunity=slot > 0, input={'now_ns': slot * 25_000_000},
                known=dict(adjacent_shift_px=true_shift,
                           fit_shift_px={'baseline': true_shift, 'candidate': true_shift}),
                baseline=baseline, candidate=baseline if candidate is None else candidate)


def _tracked(slot, dx):
    return _result('tracked', source=slot - 1, after=slot, measured=[dx, 0])


def _trace(seed, rows):
    return dict(source='synthetic_only', seed=seed, recipe_version=2, opencv_version='sample',
                numpy_version='sample', cases=[dict(name='same name', rows=rows)])


def _manifest_trace(seed, family):
    return dict(seed=seed, cases=[dict(name=name, rows=[None] * count)
                                  for name, count in batch.MANIFEST[family]])


class TrackingBatchTests(unittest.TestCase):
    def test_uses_fixed_partition_definitions(self):
        self.assertEqual(batch.DEVELOPMENT, (3012, 3013, 3014, 3015))
        for family, length, first, stride in (('recipe', 48, 52021, 97), ('challenge', 24, 78013, 131)):
            seeds = batch.RESERVED[family]
            self.assertEqual(seeds, tuple(range(first, first + length * stride, stride)))

    def test_complete_partition_requires_seed_order_and_count(self):
        first, second = (_manifest_trace(seed, 'challenge') for seed in (10, 11))
        validate = batch._complete_partition
        self.assertEqual(list(validate([first, second], 'challenge', (10, 11))), [first, second])
        with self.assertRaisesRegex(ValueError, 'seed order mismatch'):
            list(validate([second, first], 'challenge', (10, 11)))
        with self.assertRaises(ValueError):
            list(validate([first], 'challenge', (10, 11)))
        with self.assertRaises(ValueError):
            list(validate([first, second], 'challenge', (10,)))

    def test_complete_partition_rejects_empty_and_uniformly_incomplete_clips(self):
        first, second = (_manifest_trace(seed, 'recipe') for seed in (10, 11))
        for trace in (first, second):
            trace['cases'].pop()
        with self.assertRaisesRegex(ValueError, 'clip names, order or slot counts'):
            list(batch._complete_partition([first, second], 'recipe', (10, 11)))
        with self.assertRaisesRegex(ValueError, 'clip names, order or slot counts'):
            list(batch._complete_partition([dict(seed=10, cases=[])], 'recipe', (10,)))

    def test_complete_partition_rejects_short_or_reordered_clips(self):
        short = _manifest_trace(10, 'recipe')
        short['cases'][0]['rows'].pop()
        reordered = _manifest_trace(10, 'challenge')
        reordered['cases'].reverse()
        for trace, family in ((short, 'recipe'), (reordered, 'challenge')):
            with self.subTest(family=family), self.assertRaisesRegex(ValueError, 'clip names, order or slot counts'):
                list(batch._complete_partition([trace], family, (10,)))

    def test_aggregate_checks_slot_identity_and_opportunity_before_scoring(self):
        origin = _row(0, _result('initial', after=0))
        first = _row(1, _tracked(1, 1), true_shift=[1, 0])
        second = _row(2, _tracked(2, 1), true_shift=[1, 0])
        poll = _row(3, _result('duplicate_poll', after=2))
        malformed = {
            'duplicate replacement': [origin, first, first, poll],
            'swapped slots': [origin, second, first, poll],
            'wrong opportunity': [origin, first, dict(second, opportunity=False), poll],
            'bool slot': [origin, dict(first, slot=True), second, poll],
        }
        for defect, rows in malformed.items():
            with self.subTest(defect=defect), patch.object(batch, 'score_trace') as scorer:
                with self.assertRaises(ValueError):
                    batch.aggregate_traces([_trace(10, rows)])
                scorer.assert_not_called()

        report = batch.aggregate_traces([_trace(10, [origin, first, second, poll])])
        self.assertEqual(report['methods']['baseline']['counts']['duplicate_polls'], 1)
        self.assertEqual(report['paired']['common_count'], 2)

    def test_pools_errors_and_does_not_join_equally_named_clips(self):
        origin = _row(0, _result('initial', after=0))
        short = _trace(10, [origin, _row(1, _tracked(1, 1), _tracked(1, 1.6), [1, 0])])
        long = _trace(11, [origin] + [_row(slot, _tracked(slot, dx), true_shift=[1, 0])
                                      for slot, dx in enumerate((1.8, 1.9, 2.), 1)])
        report = batch.aggregate_traces(iter((short, long)))
        json.dumps(report, allow_nan=False)
        self.assertEqual(report['seeds'], [10, 11])
        self.assertEqual(report['clips'], 2)
        baseline = report['methods']['baseline']
        self.assertEqual(baseline['continuity']['all_accepted'], dict(joins=2, longest_chain_fits=3))
        self.assertEqual(baseline['error_px']['count'], 4)
        self.assertAlmostEqual(baseline['error_px']['median'], .85)
        self.assertAlmostEqual(baseline['error_px']['p95'], .985)
        self.assertEqual(report['paired']['common_both_known'], 4)
        self.assertAlmostEqual(report['paired']['common_error_px']['baseline']['median'], .85)
        self.assertEqual(report['paired']['newly_large_error_count'], 1)

    def test_counts_paired_gains_losses_and_recovery_censoring(self):
        origin = _row(0, _result('initial', after=0))
        dropout = _result('network_failure', reset=True)
        first = _trace(10, [
            origin, _row(1, dropout), _row(2, _result('initial', after=2)),
            _row(3, _tracked(3, 1), true_shift=[1, 0]),
            _row(4, _tracked(4, 1), _result('clustered', reset=True), [1, 0]),
        ])
        second = _trace(11, [origin, _row(1, dropout, _tracked(1, 1), [1, 0])])
        report = batch.aggregate_traces([first, second])
        paired = report['paired']
        self.assertEqual(paired['common_count'], 1)
        self.assertEqual(paired['baseline_only_count'], 1)
        self.assertEqual(paired['candidate_only_count'], 1)
        self.assertEqual(paired['net_accepted_gain'], 0)
        for method in ('baseline', 'candidate'):
            recovery = report['methods'][method]['recovery']
            self.assertEqual(recovery['episodes'], 2)
            self.assertEqual(recovery['reference'], dict(observed=1, censored=1, median_ms=25))
            self.assertEqual(recovery['accepted'], dict(observed=1, censored=1, median_ms=50))
            self.assertEqual(recovery['unflagged'], dict(observed=1, censored=1, median_ms=50))
