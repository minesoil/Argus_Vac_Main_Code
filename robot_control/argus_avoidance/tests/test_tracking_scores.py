"""Small fabricated traces verify score bookkeeping independently of OpenCV."""

from importlib import import_module
import json
import unittest


score = import_module('results.2026-12-30-tracking.score')


def _result(reason, start=None, measured=None, *, reference=None, reset=False, bridge=False):
    return dict(reason=reason, fit_from=start, measured_px=measured, reference_after=reference,
                reset=reset, bridges_duplicate_poll=bridge)


def _row(slot, baseline, candidate=None, *, adjacent=None, known=None):
    return dict(slot=slot, opportunity=slot > 0, input={'now_ns': (slot + 1) * 25_000_000},
                known=dict(adjacent_shift_px=adjacent,
                           fit_shift_px=known or {'baseline': adjacent, 'candidate': adjacent}),
                baseline=baseline, candidate=baseline if candidate is None else candidate)


class TrackingScoreTests(unittest.TestCase):
    def test_faults_duplicate_and_recovery_are_in_opportunity_denominators(self):
        motion = [2, 0]
        rows = [
            _row(0, _result('initial', reference=0)),
            _row(1, _result('tracked', 0, motion, reference=1), adjacent=motion),
            _row(2, _result('duplicate_poll', reference=1)),
            _row(3, _result('tracked', 1, motion, reference=3, bridge=True),
                 known={'baseline': motion, 'candidate': motion}),
            _row(4, _result('invalid_capture', reset=True)),
            _row(5, _result('initial', reference=5)),
            _row(6, _result('tracked', 5, [3, 0], reference=6), adjacent=motion),
            _row(7, _result('tracked', 6, motion, reference=7), adjacent=motion),
            _row(8, _result('possible_freeze', reset=True)),
        ]
        trace = dict(source='synthetic_only', seed=0, recipe_version=2,
                     cases=[dict(name='small', rows=rows)])
        report = score.score_trace(trace)
        json.dumps(report, allow_nan=False)
        measured = report['total']['baseline']
        counts = measured['counts']
        self.assertEqual((counts['scheduled'], counts['unknown_scheduled']), (8, 5))
        self.assertEqual((counts['accepted_adjacent'], counts['accepted_duplicate_bridge']), (3, 1))
        self.assertEqual((counts['references'], counts['invalid_or_missing'], counts['resets']), (2, 1, 2))
        self.assertEqual(counts['large_error'], 1)
        self.assertEqual(measured['continuity']['known_only'], dict(joins=2, longest_chain_fits=2))
        self.assertEqual(measured['continuity']['known_adjacent'], dict(joins=1, longest_chain_fits=2))
        recovered, censored = measured['recovery']
        self.assertEqual((recovered['reference_ms'], recovered['accepted_ms'],
                          recovered['within_half_pixel_ms']),
                         (25, 50, 75))
        self.assertFalse(recovered['within_half_pixel_censored'])
        self.assertFalse(recovered['unflagged_censored'])
        self.assertTrue(censored['accepted_censored'])
        self.assertTrue(censored['within_half_pixel_censored'])
        self.assertTrue(censored['unflagged_censored'])
        self.assertIsNone(censored['accepted_ms'])

    def test_paired_matching_uses_both_endpoints(self):
        correct = dict(error_px=0., large_error=False, stationary_false_motion=False)
        unknown = dict(error_px=None, large_error=False, stationary_false_motion=False)
        false_motion = dict(error_px=.4, large_error=False, stationary_false_motion=True)
        large = dict(error_px=.6, large_error=True, stationary_false_motion=False)
        paired = score._paired({(0, 2): correct, (2, 3): correct, (3, 4): correct},
                               {(1, 2): false_motion, (2, 3): large, (3, 4): unknown})
        self.assertEqual(paired['common_count'], 2)
        self.assertEqual(paired['common_both_known'], 1)
        self.assertEqual(paired['common_error_px']['baseline']['count'], 1)
        self.assertEqual(paired['common_error_px']['candidate']['count'], 1)
        self.assertEqual(paired['candidate_only_count'], 1)
        self.assertEqual(paired['baseline_only_count'], 1)
        self.assertEqual(paired['newly_stationary_false_motion'], [(1, 2)])
        self.assertEqual(paired['newly_large_error'], [(2, 3)])

    def test_recovery_separates_half_pixel_from_unflagged_stationary_fits(self):
        stationary = [0, 0]
        rows = [
            _row(0, _result('initial', reference=0)),
            _row(1, _result('invalid_capture', reset=True)),
            _row(2, _result('initial', reference=2)),
            _row(3, _result('tracked', 2, [.3, 0], reference=3), adjacent=stationary),
            _row(4, _result('tracked', 3, [.1, 0], reference=4), adjacent=stationary),
            _row(5, _result('invalid_capture', reset=True)),
            _row(6, _result('initial', reference=6)),
            _row(7, _result('tracked', 6, [.3, 0], reference=7), adjacent=stationary),
        ]
        result, _ = score._measure({'rows': rows}, 'baseline')
        clean, censored = result['recovery']
        self.assertEqual(result['counts']['stationary_false_motion'], 2)
        self.assertEqual(clean['first_within_half_pixel']['slot'], 3)
        self.assertEqual(clean['first_unflagged']['slot'], 4)
        self.assertEqual(clean['within_half_pixel_ms'], 50)
        self.assertEqual(clean['unflagged_ms'], 75)
        self.assertFalse(clean['within_half_pixel_censored'])
        self.assertFalse(clean['unflagged_censored'])
        self.assertEqual(censored['first_within_half_pixel']['slot'], 7)
        self.assertEqual(censored['within_half_pixel_ms'], 50)
        self.assertFalse(censored['within_half_pixel_censored'])
        self.assertTrue(censored['unflagged_censored'])
        self.assertIsNone(censored['first_unflagged'])
        self.assertIsNone(censored['unflagged_ms'])

    def test_unknown_accepted_pairs_separate_measured_and_known_continuity(self):
        rows = [
            _row(0, _result('initial', reference=0)),
            _row(1, _result('tracked', 0, [0, 0], reference=1), adjacent=[0, 0]),
            _row(2, _result('tracked', 1, [0, 0], reference=2)),
            _row(3, _result('tracked', 2, [.3, 0], reference=3), adjacent=[0, 0]),
        ]
        result, _ = score._measure({'rows': rows}, 'baseline')
        self.assertEqual(result['counts']['unknown_accepted'], 1)
        self.assertEqual(result['counts']['stationary_false_motion'], 1)
        self.assertEqual(result['continuity']['all_accepted'], dict(joins=2, longest_chain_fits=3))
        self.assertEqual(result['continuity']['known_only'], dict(joins=0, longest_chain_fits=1))
