"""Focused offline checks for the registration matrix report driver."""

import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch


DRIVER_PATH = Path(__file__).resolve().parents[1] / 'results/2026-12-28-registration/run_matrix.py'
SPEC = importlib.util.spec_from_file_location('registration_matrix_driver', DRIVER_PATH)
driver = importlib.util.module_from_spec(SPEC)
with patch.object(sys, 'path', sys.path.copy()):
    SPEC.loader.exec_module(driver)


class RegistrationMatrixTests(unittest.TestCase):
    room = driver.ROOMS['lounge']

    def assert_denominators(self, report, pairs, stationary):
        self.assertEqual(report['requested_pairs'], pairs)
        self.assertEqual(report['eligible_pairs'], pairs)
        self.assertEqual(report['truth_pairs'], pairs)
        self.assertEqual(report['stationary_truth_pairs'], stationary)
        outcomes = report['outcomes']
        self.assertEqual(set(outcomes), {'strict_only', 'study_only', 'both', 'neither'})
        self.assertEqual(sum(outcomes.values()), pairs)
        for mode, fit in report['variants'].items():
            self.assertEqual(fit['matches'], outcomes[mode + '_only'] + outcomes['both'])
            self.assertEqual(fit['stationary_matches'], fit['matches'] if stationary else 0)
            self.assertLessEqual(fit['false_stationary_movement'], fit['stationary_matches'])
            for key in ('translation_error_mm', 'yaw_error_deg'):
                if fit['matches']:
                    error = fit[key]
                    self.assertLessEqual(0., error['p50'])
                    self.assertLessEqual(error['p50'], error['p95'])
                    self.assertLessEqual(error['p95'], error['worst'])
                else:
                    self.assertIsNone(fit[key])
        for outcome, limits in report['accepted_outside_truth_limit_by_outcome'].items():
            self.assertEqual(limits['truth_pairs'], outcomes[outcome])
            for mode in ('strict', 'study'):
                self.assertLessEqual(limits[mode], outcomes[outcome] if outcome in ('both', mode + '_only') else 0)

    def test_noisy_and_zero_noise_motion_keep_independent_pair_denominators(self):
        end = driver.compose(self.room.start, driver.STEPS['small_translation'])
        noisy = driver.summarize(self.room, 0, 1, end, 3, stationary=False)
        zero = driver.summarize(self.room, 0, 1, end, 0, stationary=False)
        self.assertEqual(driver.SEEDS, (11, 19, 29, 37, 47, 59, 71, 89))
        self.assert_denominators(noisy, 8, 0)
        self.assert_denominators(zero, 1, 0)

    def test_single_noisy_stationary_control_has_independent_repeatable_draws(self):
        def two_sweeps(seed, stationary):
            sensor = driver.make_sensor(self.room, seed, 0, 1, 9, stationary)
            start = self.room.start
            return sensor.sweep(start, 1, 1.).ranges, sensor.sweep(start, 2, 1.125).ranges

        a, b = two_sweeps(11, True)
        self.assertNotEqual(a, b)
        self.assertEqual((a, b), two_sweeps(11, True))
        self.assertNotEqual((a, b), two_sweeps(11, False))
        self.assertNotEqual((a, b), two_sweeps(19, True))
        with patch.object(driver, 'SEEDS', (11,)):
            result = driver.summarize(self.room, 0, 1, self.room.start, 9, stationary=True)
        self.assert_denominators(result, 1, 1)

    def test_zero_noise_stationary_reference_is_shared_once_per_room(self):
        steps = {name: driver.STEPS[name] for name in ('small_translation', 'small_turn')}
        with (patch.object(driver, 'ROOMS', {self.room.name: self.room}),
              patch.object(driver, 'STEPS', steps), patch.object(driver, 'NOISE_MM', (0,))):
            result = driver.matrix()
        self.assertEqual(result['motion_pairs_requested'], 2)
        self.assertEqual(result['stationary_pairs_requested'], 1)
        self.assertEqual([case['stationary_control'] for case in result['cases']], ['shared_room_zero_noise'] * 2)
        self.assert_denominators(result['zero_noise_stationary'][self.room.name], 1, 1)


if __name__ == '__main__':
    unittest.main()
