"""Offline edge and tie controls for the isolated registration study."""

from collections import Counter
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from argus_avoidance.v3 import relative


PATH = Path(__file__).resolve().parents[1] / 'results/2026-12-28-registration/run_edge_study.py'
SPEC = importlib.util.spec_from_file_location('registration_edge_driver', PATH)
driver = importlib.util.module_from_spec(SPEC)
with patch.object(sys, 'path', sys.path.copy()):
    SPEC.loader.exec_module(driver)


class RegistrationEdgeStudyTests(unittest.TestCase):
    def test_asymmetric_circular_seam_is_removed_by_endpoint_intersection(self):
        theta = np.linspace(0., -math.tau, 72, endpoint=False)
        points = np.column_stack((np.cos(theta), np.sin(theta)))
        # The last-to-first edge is .22 m. Only the 1.2 m endpoint admits it.
        angle = math.acos((1.2**2 + 1.**2 - .22**2) / (2 * 1.2))
        points[-1] = 1.2 * np.array([math.cos(angle), math.sin(angle)])
        forward, reverse = driver.edge_masks(points)
        self.assertAlmostEqual(np.linalg.norm(points[-1] - points[0]), .22)
        self.assertTrue(forward[-1])
        self.assertFalse(reverse[-1])
        masks = Counter()
        symmetric = driver.variant(True, False, masks)
        self.assertEqual(len(symmetric._segments(points)[0]), int((forward & reverse).sum()))
        self.assertEqual(masks['forward_only'], int((forward & ~reverse).sum()))
        self.assertGreater(masks['forward_only'], 0)

    def test_symmetric_mask_does_not_bridge_a_missing_sector(self):
        theta = np.arange(72) * math.tau / 72
        circle = np.column_stack((np.cos(theta), np.sin(theta)))
        points = circle[1:]
        forward, reverse = driver.edge_masks(points, gap=0)
        self.assertFalse(forward[-1])
        self.assertFalse(reverse[-1])
        self.assertEqual(len(driver.variant(True, False, Counter())._segments(points, 0)[0]), 70)

    def test_nondamping_alternative_ranks_residuals_but_exact_ties_depend_on_order(self):
        original_nearest, original_segments = relative._nearest, relative._segments
        original_align, original_solve = relative.align, relative._solve
        experimental = driver.variant(True, True, Counter())
        mid = np.array(((.05, 0.), (0., .05)))
        tangent = np.array(((1., 0.), (0., 1.)))
        normal = np.array(((0., 1.), (-1., 0.)))
        half = np.array((.05, .05))
        segments = mid, tangent, normal, half

        ranked, _, _ = experimental._nearest(np.array(((-.01, -.02),)), segments, .045, False)
        np.testing.assert_array_equal(ranked[0], normal[1])
        alias, _, _ = experimental._nearest(np.array(((-.01, -.02),)), segments, .045)
        np.testing.assert_array_equal(alias[0], normal[0])

        point = np.array(((-.01, -.01),))
        reflection = np.array((1., -1.))
        reversed_reflection = (mid[::-1] * reflection, tangent[::-1] * reflection,
                               normal[::-1] * reflection, half[::-1])
        first, _, distance = experimental._nearest(point, segments, .045, False)
        second, _, mirrored_distance = experimental._nearest(point * reflection, reversed_reflection, .045, False)
        np.testing.assert_allclose(distance, mirrored_distance)
        self.assertAlmostEqual(abs(np.dot(first[0] * reflection, second[0])), 0.)
        self.assertIs(relative._nearest, original_nearest)
        self.assertIs(relative._segments, original_segments)
        self.assertIs(relative.align, original_align)
        self.assertIs(relative._solve, original_solve)

    def test_residual_ranking_never_prefers_a_tied_outside_segment(self):
        limit = .045
        below = math.sqrt(limit**2 - 2e-13)
        above = math.sqrt(limit**2 + 2e-13)
        half = np.array((.01, .01))
        segments = (np.array(((above + .01, 0.), (0., below))),
                    np.array(((1., 0.), (1., 0.))), np.array(((0., 1.), (0., 1.))), half)
        experimental = driver.variant(False, True, Counter())
        _, residual, squared = experimental._nearest(np.zeros((1, 2)), segments, limit, False)
        self.assertLess(squared[0], limit**2)
        self.assertAlmostEqual(abs(residual[0]), below)

    def audit(self, pairs, estimates):
        matches = [relative.Match('outside_window') if value is None else relative.Match('matched', (value, 0., 0.))
                   for value in estimates]
        solver = SimpleNamespace(align=Mock(side_effect=matches))
        audit = driver.Audit(solver, lambda actual, truth: (abs(actual[0] - truth[0]), 0.), (.012, .75))
        for reference, current in pairs:
            match = audit.align(reference, current)
            if match.pose is not None:
                audit.measure_error(match.pose, (0., 0., 0.))
        return audit

    def test_equal_length_reordered_inputs_abort(self):
        pairs = [(np.zeros((3, 2)), np.full((3, 2), value)) for value in (1., 2.)]
        baseline = self.audit(pairs, (.01, .01))
        reordered = self.audit(list(reversed(pairs)), (.01, .01))
        with self.assertRaisesRegex(ValueError, 'Ordered fit identities differ'):
            reordered.summary(baseline)

    def test_common_accepts_and_outside_limit_transitions_use_unrounded_truth(self):
        pairs = [(np.zeros((3, 2)), np.full((3, 2), value)) for value in (1., 2., 3., 4.)]
        baseline = self.audit(pairs, (.01200000001, None, .03, .010))
        variant = self.audit(pairs, (.01199999999, .02, None, .020))
        summary = variant.summary(baseline)
        self.assertEqual(summary['commonly_accepted']['pairs'], 2)
        self.assertAlmostEqual(summary['commonly_accepted']['baseline']['translation_error_mm']['median'], 11.)
        self.assertAlmostEqual(summary['commonly_accepted']['variant']['translation_error_mm']['median'], 16.)
        self.assertEqual(summary['lost_vs_baseline'], 1)
        self.assertEqual(summary['gained_vs_baseline'], 1)
        self.assertEqual(summary['outside_limit_lost_vs_baseline'], 1)
        self.assertEqual(summary['outside_limit_gained_vs_baseline'], 1)
        self.assertEqual(summary['commonly_accepted']['moved_within_limit'], 1)
        self.assertEqual(summary['commonly_accepted']['moved_outside_limit'], 1)

    def test_distribution_rounds_only_the_report(self):
        self.assertEqual(driver.distribution([1.234567891]),
                         {'median': 1.234568, 'p95': 1.234568, 'worst': 1.234568})


if __name__ == '__main__':
    unittest.main()
