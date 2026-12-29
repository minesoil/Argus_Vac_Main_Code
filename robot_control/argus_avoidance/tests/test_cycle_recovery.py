"""Regression tests for opt-in, adjacent-segment cycle recovery."""
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3 import relative
from argus_avoidance.v3.sweep_data import Measurement
from argus_avoidance.v33.navigation import Navigation


SENSOR_POSE = (7.5, .08, 0.)


def sample_room():
    room = ROOMS['lounge']
    sensor = Sensor(room, 11, 0.)
    return relative.binned(sensor.sweep(room.start, 1, 1.), SENSOR_POSE)


def stationary_lounge_pair():
    room = ROOMS['lounge']
    seed = np.random.SeedSequence((29, 0, 2, 3, 1))
    sensor = Sensor(room, seed, .003)
    return sensor.sweep(room.start, 1, 1.), sensor.sweep(room.start, 2, 1.125)


def stationary_seed():
    return np.zeros(3), np.zeros(72, dtype=bool), np.zeros((2, 72), dtype=int), np.zeros((72, 2))


class CycleSeedTests(unittest.TestCase):
    def setUp(self):
        self.segments = (
            np.array([[-.05, 0.], [0., .05], [.3, .3]]),
            np.array([[1., 0.], [0., 1.], [1., 0.]]),
            np.array([[0., 1.], [-1., 0.], [0., 1.]]),
            np.full(3, .05),
        )
        self.history = []
        for i in range(6):
            labels = np.zeros(72, dtype=int)
            labels[2] = i % 2
            labels[7] = -1
            self.history.append((np.array([.002 * (i % 2), 0., 0.]), labels))

    def test_repeatable_adjacent_cycle_seeds_only_the_switched_point(self):
        seed, mask, edges, vertices = relative._cycle_retry_seed(self.history, self.segments)
        np.testing.assert_allclose(seed, [.001, 0., 0.])
        np.testing.assert_array_equal(np.flatnonzero(mask), [2])
        np.testing.assert_array_equal(edges[:, 2], [0, 1])
        np.testing.assert_allclose(vertices[2], [0., 0.])

    def test_incomplete_pattern_inlier_changes_and_nonadjacent_switches(self):
        for case, replacement in (('pattern', 0), ('inliers', -1), ('nonadjacent', 2)):
            with self.subTest(case=case):
                history = [(pose.copy(), labels.copy()) for pose, labels in self.history]
                for index in ([-1] if case == 'pattern' else (1, 3, 5)):
                    history[index][1][2] = replacement
                self.assertIsNone(relative._cycle_retry_seed(history, self.segments))
        self.assertIsNone(relative._cycle_retry_seed(self.history[1:], self.segments))

    def test_alternating_labels_with_pose_drift_do_not_seed(self):
        for i, (pose, _) in enumerate(self.history):
            pose[1] = .00002 * i
        self.assertIsNone(relative._cycle_retry_seed(self.history, self.segments))

    def test_first_return_must_also_repeat(self):
        self.history[0][0][1] = .00002
        self.assertIsNone(relative._cycle_retry_seed(self.history, self.segments))


class CycleAlignTests(unittest.TestCase):
    def test_noisy_stationary_pairs_stay_rejected_if_recovery_implies_motion(self):
        room = ROOMS['dining']
        for seed in (716016, 716332):
            with self.subTest(seed=seed):
                sensor = Sensor(room, seed, .009)
                yaw = np.random.default_rng(seed + 20000).uniform(-np.pi, np.pi)
                start = (*room.start[:2], yaw)
                points = [
                    relative.binned(sensor.sweep(start, i, 1. + i * .125), (7.5, .08, 0.))
                    for i in (0, 1)
                ]
                failure = relative.Match('reverse_no_convergence')
                self.assertEqual(relative.align(*points), failure)
                self.assertEqual(relative.align(*points, recover_cycles=True), failure)

    def test_recovery_motion_limit_applies_to_both_directions(self):
        points = sample_room()
        failure = relative.Match('no_convergence')
        stationary = relative.Match('matched', (0., 0., 0.))
        for pose in ((.0031, .004, 0.), (0., 0., np.deg2rad(.51))):
            motion = relative.Match('matched', pose)
            for forward, reverse in ((motion, stationary), (stationary, motion)):
                for failed_first in (True, False):
                    with self.subTest(pose=pose, forward=forward, forward_failed=failed_first):
                        fits = [failure, forward, reverse] if failed_first else [forward, failure, reverse]
                        reason = 'no_convergence' if failed_first else 'reverse_no_convergence'
                        with (patch.object(relative, '_solve', side_effect=fits),
                              patch.object(relative, '_cycle_retry_seed', return_value=stationary_seed())):
                            result = relative.align(points, points, recover_cycles=True)
                        self.assertEqual(result, relative.Match(reason))

    def test_strict_motion_can_exceed_recovery_limit(self):
        points = sample_room()
        forward = relative.Match('matched', (.020, 0., 0.))
        reverse = relative.Match('matched', (-.020, 0., 0.))
        with patch.object(relative, '_solve', side_effect=[forward, reverse] * 2):
            self.assertEqual(relative.align(points, points), forward)
            self.assertEqual(relative.align(points, points, recover_cycles=True), forward)

    def test_recovery_limits_are_inclusive(self):
        points = sample_room()
        failure = relative.Match('no_convergence')
        forward = relative.Match('matched', (.005, 0., np.deg2rad(.5)))
        reverse = relative.Match('matched', (-.005, 0., -np.deg2rad(.5)))
        with (patch.object(relative, '_solve', side_effect=[failure, forward, reverse]),
              patch.object(relative, '_cycle_retry_seed', return_value=stationary_seed())):
            self.assertEqual(relative.align(points, points, recover_cycles=True), forward)

    def test_recovers_a_known_stationary_pair_with_reverse_cycle(self):
        reference, current = (
            relative.binned(sweep, SENSOR_POSE) for sweep in stationary_lounge_pair()
        )
        self.assertEqual(relative.align(reference, current), relative.Match('reverse_no_convergence'))
        recovered = relative.align(reference, current, recover_cycles=True)
        self.assertEqual(recovered.reason, 'matched')
        self.assertLess(np.linalg.norm(recovered.pose[:2]), .005)
        self.assertLess(abs(recovered.pose[2]), np.deg2rad(.5))

    def test_navigation_accepts_the_recovered_pair_without_measurements(self):
        nav = Navigation(SENSOR_POSE)
        for sweep in stationary_lounge_pair():
            result = nav.tick(sweep.finished, sweep)
            self.assertTrue(result['accepted'])
            self.assertEqual(result['reason'], 'matched')
            self.assertIsNone(result['proposal'])
            self.assertFalse(result['drive_enabled'])
            self.assertEqual(result['covered_cells'], 0)

    def test_navigation_rejects_independent_motion_conflicting_with_recovery(self):
        nav = Navigation(SENSOR_POSE)
        reference, current = stationary_lounge_pair()
        initial = nav.tick(reference.finished, reference)
        self.assertTrue(initial['accepted'])
        result = nav.tick(current.finished, current, measurement=Measurement(.04, 0., False))
        self.assertFalse(result['accepted'])
        self.assertEqual(result['state'], 'HOLD')
        self.assertEqual(result['reason'], 'motion_disagreement')
        self.assertEqual(result['pose'], initial['pose'])
        self.assertIsNone(result['proposal'])
        self.assertFalse(result['drive_enabled'])
        self.assertEqual(result['covered_cells'], 0)

    def test_navigation_opts_in_for_anchor_and_adjacent_scan(self):
        nav = Navigation((0., 0., 0.))
        nav.key = object()
        nav.previous = object()
        current = object()
        stationary = relative.Match('matched', (0., 0., 0.))
        with patch('argus_avoidance.v33.navigation.align', return_value=stationary) as align:
            self.assertEqual(nav.match(current)[2], 'matched')
        self.assertEqual(
            [(call.args, call.kwargs) for call in align.call_args_list],
            [((nav.key, current), {'recover_cycles': True}),
             ((nav.previous, current), {'recover_cycles': True})],
        )

    def test_existing_success_is_identical_with_recovery_enabled(self):
        points = sample_room()
        baseline = relative.align(points, points)
        self.assertEqual(baseline.reason, 'matched')
        with patch.object(relative, '_cycle_retry_seed') as seed:
            self.assertEqual(relative.align(points, points, recover_cycles=True), baseline)
        seed.assert_not_called()

    def test_noncycle_rejection_keeps_original_result(self):
        points = sample_room()
        failure = relative.Match('ambiguous_geometry', support=65)
        with (patch.object(relative, '_solve', return_value=failure),
              patch.object(relative, '_cycle_retry_seed') as seed):
            self.assertEqual(relative.align(points, points, recover_cycles=True), failure)
        seed.assert_not_called()

    def test_retry_is_disabled_by_default_and_requires_two_complete_binned_scans(self):
        failure = relative.Match('no_convergence')
        ref = sample_room()
        angles = np.arange(216) * (2. * np.pi / 216)
        dense = np.column_stack((np.cos(angles), np.sin(angles)))
        cases = (
            (ref, ref, {}),
            (ref[:-1], ref, dict(reference_gap=71, recover_cycles=True)),
            (ref, ref[:-1], dict(current_gap=71, recover_cycles=True)),
            (dense, dense, dict(recover_cycles=True)),
            (ref, ref, dict(study_fit=True, recover_cycles=True)),
        )
        for reference, current, options in cases:
            with (self.subTest(shapes=(reference.shape, current.shape), options=options),
                  patch.object(relative, '_nearest', return_value=(None, None, np.ones(len(ref)))),
                  patch.object(relative, '_solve', return_value=failure) as solve,
                  patch.object(relative, '_cycle_retry_seed') as seed):
                self.assertEqual(relative.align(reference, current, **options), failure)
                self.assertEqual(solve.call_count, 1)
                seed.assert_not_called()

    def test_bidirectional_disagreement_preserves_original_failure(self):
        points = sample_room()
        failure = relative.Match('no_convergence')
        recovered = relative.Match('matched', (0., 0., np.deg2rad(.45)), 72, 0.)
        reverse = relative.Match('matched', (0., 0., np.deg2rad(.45)), 72, 0.)
        retry = stationary_seed()
        with (patch.object(relative, '_solve', side_effect=[failure, recovered, reverse]) as solve,
              patch.object(relative, '_cycle_retry_seed', return_value=retry) as seed):
            self.assertEqual(relative.align(points, points, recover_cycles=True), failure)
        self.assertEqual(solve.call_count, 3)
        seed.assert_called_once()

    def test_only_one_retry_and_reverse_rejection_keeps_its_direction(self):
        points = sample_room()
        failure = relative.Match('no_convergence')
        recovered = relative.Match('matched', (0., 0., 0.), 72, 0.)
        retry = stationary_seed()
        with (patch.object(relative, '_solve', side_effect=[failure, recovered, failure]) as solve,
              patch.object(relative, '_cycle_retry_seed', return_value=retry) as seed):
            self.assertEqual(relative.align(points, points, recover_cycles=True), failure)
        self.assertEqual(solve.call_count, 3)
        seed.assert_called_once()

        with (patch.object(relative, '_solve', side_effect=[recovered, failure, failure]),
              patch.object(relative, '_cycle_retry_seed', return_value=retry)):
            result = relative.align(points, points, recover_cycles=True)
        self.assertEqual(result, relative.Match('reverse_no_convergence'))


class CycleRetryTests(unittest.TestCase):
    def test_endpoint_terms_apply_only_at_the_shared_end_of_switching_edges(self):
        point = np.array([[.024, .032], [-.03, .032], [.024, .032], [-.032, -.024],
                          [-.12, .03], [-.024, .02]])
        # Edge 2 also ends at the shared vertex, but it is outside the switching pair.
        segments = (
            np.array([[-.05, 0.], [0., .05], [.05, 0.]]),
            np.array([[1., 0.], [0., 1.], [1., 0.]]),
            np.array([[0., 1.], [-1., 0.], [0., 1.]]),
            np.full(3, .05),
        )
        index = np.array([0, 0, 0, 1, 0, 2])
        switched = np.array([True, True, False, True, True, True])
        original_normals = segments[2][index]
        original_residuals = np.array([.032, .032, .032, .032, .03, .02])
        edges = np.repeat([[0], [1]], 6, axis=1)
        vertices = np.zeros((6, 2))
        normal, residual = relative._finite_segment_terms(
            point, segments, index, switched, original_normals, original_residuals,
            edges, vertices,
        )
        np.testing.assert_allclose(normal, [[.6, .8], [0., 1.], [0., 1.], [-.8, -.6],
                                            [0., 1.], [0., 1.]])
        np.testing.assert_allclose(residual, [.04, .032, .032, .04, .03, .02])
        np.testing.assert_allclose(original_normals[0], [0., 1.])
        np.testing.assert_allclose(original_residuals, [.032, .032, .032, .032, .03, .02])

    def test_retry_requires_raw_convergence_within_six_fine_steps(self):
        points = sample_room()
        retry = stationary_seed()

        def above_threshold(*args, **kwargs):
            return np.array([.00031, 0., 0.]), None, None, np.ones(3)

        with (patch.object(relative.np.linalg, 'lstsq', side_effect=above_threshold) as solve,
              patch.object(relative, '_nearest_indexed', wraps=relative._nearest_indexed) as nearest):
            result = relative._solve(relative._segments(points), points, retry=retry)
        self.assertEqual(result, relative.Match('no_convergence'))
        self.assertEqual(solve.call_count, 6)
        self.assertEqual([call.args[2] for call in nearest.call_args_list], [.045] * 6)

    def test_retry_keeps_geometry_check_even_for_zero_correction(self):
        points = sample_room()
        retry = stationary_seed()
        singular_fit = np.zeros(3), None, None, np.array([1., .5, .11])
        with patch.object(relative.np.linalg, 'lstsq', return_value=singular_fit) as solve:
            result = relative._solve(relative._segments(points), points, retry=retry)
        self.assertEqual(result.reason, 'ambiguous_geometry')
        solve.assert_called_once()


if __name__ == '__main__':
    unittest.main()
