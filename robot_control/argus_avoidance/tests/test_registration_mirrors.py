"""Offline checks for the mirrored scene registration report."""

import importlib.util
from pathlib import Path
import unittest

import numpy as np


SCRIPT = Path(__file__).resolve().parents[1] / 'results/2026-12-28-registration/run_mirrors.py'
SPEC = importlib.util.spec_from_file_location('run_registration_mirrors', SCRIPT)
mirrors = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(mirrors)


class RegistrationMirrorTests(unittest.TestCase):
    def test_reflects_the_exact_ray_and_sector_lattices(self):
        rays = np.arange(360)
        np.testing.assert_array_equal(mirrors.RAY_MIRROR[mirrors.RAY_MIRROR], rays)
        np.testing.assert_allclose(np.sin(mirrors.BEARINGS[mirrors.RAY_MIRROR]),
                                   -np.sin(mirrors.BEARINGS), atol=1e-15, rtol=0)
        np.testing.assert_array_equal(mirrors.minima(rays[mirrors.RAY_MIRROR]),
                                      mirrors.minima(rays)[mirrors.SECTOR_MIRROR])

    def test_rejects_nonmatching_reflections_and_permutates_noise_with_rays(self):
        rays = np.linspace(.8, 3., 360)
        noise = np.random.default_rng(37).normal(0., .009, 360)
        reflected = rays[mirrors.RAY_MIRROR]
        pair = mirrors.verified_bins(rays, reflected, noise)
        self.assertIsNotNone(pair)
        np.testing.assert_array_equal(pair[0][mirrors.SECTOR_MIRROR], pair[1])
        self.assertIsNone(mirrors.verified_bins(rays, reflected + 1e-5, noise))

    def test_independent_raycasts_verify_in_each_room_before_fitting(self):
        report = mirrors.measure(steps=((.078, -.025, -5.75),))
        for room in report['rooms']:
            with self.subTest(room=room['room']):
                self.assertEqual(room['verification'], dict(attempted=3, verified=3,
                                                           reflection_mismatch=0, incomplete=0))
                self.assertEqual(len(room['cases']), 3)
                for variant in room['totals'].values():
                    self.assertEqual(sum(variant['paired'].values()), 3)
                    self.assertEqual(variant['asymmetry'],
                                     variant['paired']['original_only'] + variant['paired']['reflected_only'])
                    for side, only in (('original', 'original_only'), ('reflected', 'reflected_only')):
                        accepted = variant['paired']['both'] + variant['paired'][only]
                        self.assertLessEqual(variant['outside'][side], accepted)
                        self.assertEqual(sum(variant['rejected'][side].values()), 3 - accepted)

    def test_reports_forward_reverse_and_bidirectional_rejections(self):
        rejected = {'outcome': 'neither', 'original_outside': False, 'reflected_outside': False,
                    'original_reason': 'outside_window', 'reflected_reason': 'reverse_no_convergence'}
        accepted = {'outcome': 'original_only', 'original_outside': True, 'reflected_outside': False,
                    'original_reason': 'matched', 'reflected_reason': 'inconsistent'}
        cases = [
            {'modes': {mode: evidence for mode in mirrors.MODES}} for evidence in (rejected, accepted)
        ]
        expected = {'original': {'forward:outside_window': 1},
                    'reflected': {'reverse:reverse_no_convergence': 1, 'bidirectional:inconsistent': 1}}
        self.assertEqual(mirrors.totals(cases)['strict']['rejected'], expected)
        self.assertEqual(mirrors.totals(cases)['strict']['asymmetry'], 1)


if __name__ == '__main__':
    unittest.main()
