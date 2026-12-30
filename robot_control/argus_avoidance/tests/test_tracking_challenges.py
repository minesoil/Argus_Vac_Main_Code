"""Check generated comparison inputs and bookkeeping using the development seed."""

from importlib import import_module
import json
import unittest


compare = import_module('results.2026-12-30-tracking.compare')


class TrackingChallengeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = compare.compare()
        cls.cases = {case['name']: case for case in cls.report['scores']['cases']}

    def test_periodic_alias_matches_both_inputs_for_unequal_known_shifts(self):
        examples = self.report['examples']
        longer, shorter = examples['tile_repeat'], examples['tile_small_step']
        self.assertTrue(self.report['identical_aliased_inputs'])
        self.assertEqual(longer['digests'], shorter['digests'])
        self.assertNotEqual(*longer['digests'])
        self.assertEqual(longer['truth_px'], [17, 0])
        self.assertEqual(shorter['truth_px'], [1, 0])
        self.assertEqual(longer['endpoints'], (0, 1))
        self.assertEqual(shorter['endpoints'], (0, 1))
        highlighted = examples['tile_repeat_highlights']
        self.assertNotEqual(highlighted['digests'], longer['digests'])
        self.assertEqual(highlighted['truth_px'], longer['truth_px'])
        self.assertEqual(set(highlighted['methods']), {'baseline', 'candidate'})
        for observation in highlighted['methods'].values():
            matches = observation['fit_from'] == highlighted['endpoints'][0]
            self.assertEqual(observation['estimate_px'] is not None,
                             matches and observation['reason'] == 'tracked')

    def test_highlight_prefers_earliest_grid_only_error_with_exact_endpoints(self):
        def fit(source=None, dx=None):
            return dict(reason='tracked' if dx is not None else 'lost', fit_from=source,
                        measured_px=[dx, 0] if dx is not None else None)

        def row(slot, baseline, candidate):
            methods = dict(baseline=baseline, candidate=candidate)
            truth = {method: ([17 * (slot - result['fit_from']), 0]
                              if result['fit_from'] is not None else None)
                     for method, result in methods.items()}
            return dict(slot=slot, input={'sha256': str(slot)}, **methods,
                        known=dict(adjacent_shift_px=[17, 0], fit_shift_px=truth))

        first = row(0, fit(), fit())
        shared = row(1, fit(0, 1), fit(0, 17))
        different_source = row(2, fit(1, 17), fit(0, 2))
        later = row(3, fit(), fit(2, 1))
        example = compare._highlight_example({'rows': [first, shared, different_source, later]})
        self.assertEqual(example['selection'], 'grid_only_error')
        self.assertEqual(example['endpoints'], (0, 2))
        self.assertEqual(example['truth_px'], [34, 0])
        self.assertIsNone(example['methods']['baseline']['estimate_px'])
        self.assertEqual(example['methods']['baseline']['fit_from'], 1)
        self.assertEqual(example['methods']['candidate']['error_px'], 32)

        shared_only = compare._highlight_example({'rows': [first, shared]})
        self.assertEqual(shared_only['selection'], 'first_large_error')
        self.assertEqual(shared_only['methods']['baseline']['error_px'], 16)

        fallback = compare._highlight_example({'rows': [first, row(1, fit(0), fit(0))]})
        self.assertEqual(fallback['selection'], 'no_large_error')
        self.assertEqual(fallback['endpoints'], (0, 1))
        self.assertIsNone(fallback['methods']['candidate']['error_px'])

    def test_challenge_counts_keep_bad_slots_and_unobservable_truth(self):
        json.dumps(self.report, allow_nan=False)
        scores = self.report['scores']
        self.assertEqual(scores['seed'], 3012)
        for method in ('baseline', 'candidate'):
            fault = self.cases['drop_corrupt_recover'][method]['counts']
            self.assertEqual(fault['scheduled'], 7)
            self.assertEqual(fault['invalid_or_missing'], 2)
            foreground = self.cases['independent_foreground'][method]['counts']
            self.assertEqual(foreground['unknown_scheduled'], 7)
            self.assertEqual(foreground['unknown_accepted'], foreground['accepted'])
            total = scores['total'][method]['counts']
            self.assertEqual(total['scheduled'], 7 * len(self.cases))
            self.assertGreaterEqual(total['scheduled'], total['accepted_adjacent'])
