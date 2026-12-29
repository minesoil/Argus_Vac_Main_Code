"""Offline V3.3 navigation supervision regressions."""
from dataclasses import replace
import math
from sys import float_info
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.c1 import Sweep
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.mapping import CELL, MID
from argus_avoidance.v3.relative import Match, compose
from argus_avoidance.v3.sweep_data import Measurement
from argus_avoidance.v33.navigation import Navigation


ZERO = Match('matched', (0., 0., 0.))
STEP = Match('matched', (.03, 0., 0.))
STOP = Measurement(0., 0., True)
MOVE = Measurement(.03, 0., False)
FAIL = Match('ambiguous_geometry')


def sweep(i):
    now = 10.+i*.2
    return now, Sweep(i+1, now-.10, now-.01, (1.,)*72, 150)


def lounge_ticks(distances, measurements):
    room = ROOMS['lounge']
    sensor = Sensor(room, 37, 0.)
    nav = Navigation([7.5, .08, 0.])
    x, y, yaw = room.start
    for i, (distance, measured) in enumerate(zip(distances, measurements)):
        now, _ = sweep(i)
        axle = (x + distance*math.cos(yaw), y + distance*math.sin(yaw), yaw)
        yield nav.tick(now, sensor.sweep(axle, i+1, now), measurement=measured)


class NavigationTests(unittest.TestCase):
    def test_invalid_inputs_latch_before_geometry_or_coverage(self):
        now, complete = sweep(1)
        huge = 10**400
        cases = [
            ('invalid_timestamp', dict(now=huge)),
            ('invalid_timestamp', dict(now=True)),
            ('incomplete', dict(sweep={'sequence': 2})),
            ('invalid_timestamp', dict(sweep=replace(complete, started=huge))),
            ('invalid_timestamp', dict(sweep=replace(complete, finished=False))),
            ('duplicate_or_reset', dict(sweep=replace(complete, sequence=huge))),
            ('duplicate_or_reset', dict(sweep=replace(complete, sequence=2**63))),
            ('duplicate_or_reset', dict(sweep=replace(complete, sequence=True))),
            ('incomplete', dict(sweep=replace(complete, nodes=huge))),
            ('incomplete', dict(sweep=replace(complete, nodes=2**63))),
            ('incomplete', dict(sweep=replace(complete, nodes=False))),
            ('incomplete', dict(sweep=replace(complete, ranges=complete.ranges[:-1]))),
            ('incomplete', dict(sweep=replace(complete, ranges=list(complete.ranges[:-1])))),
            ('incomplete', dict(sweep=replace(complete, ranges=(huge,) + complete.ranges[1:]))),
            ('incomplete', dict(sweep=replace(complete, ranges=(True,) + complete.ranges[1:]))),
            ('invalid_measurement', dict(measurement={'metres': 0., 'stopped': True})),
            ('invalid_measurement', dict(measurement=replace(STOP, metres=huge))),
            ('invalid_measurement', dict(measurement=replace(STOP, radians=huge))),
            ('invalid_measurement', dict(measurement=replace(STOP, metres=True))),
            ('invalid_measurement', dict(measurement=replace(STOP, stopped=1))),
            ('invalid_cancel', dict(cancel=[True])),
            ('invalid_error', dict(error={'reason': 'unexpected'})),
        ]
        for index, (reason, override) in enumerate(cases):
            with self.subTest(index=index, reason=reason):
                nav = Navigation((0., 0., 0.))
                with patch('argus_avoidance.v33.navigation.align', return_value=ZERO):
                    self.assertTrue(nav.tick(*sweep(0), measurement=STOP)['accepted'])
                evidence, coverage = nav.grid.evidence.copy(), nav.grid.covered.copy()
                with (patch('argus_avoidance.v33.navigation.binned') as binned,
                      patch('argus_avoidance.v33.navigation.align') as align,
                      patch.object(nav.grid, 'observe') as observe):
                    result = nav.tick(**(dict(now=now, sweep=complete) | override))
                    latched = nav.tick(*sweep(2))
                self.assertEqual((result['state'], result['reason']), ('FAULT_STOP', reason))
                self.assertEqual(latched, result)
                self.assertFalse(result['accepted'])
                self.assertFalse(result['drive_enabled'])
                self.assertEqual(result['route'], ())
                self.assertEqual(nav.last, 1)
                np.testing.assert_array_equal(nav.grid.evidence, evidence)
                np.testing.assert_array_equal(nav.grid.covered, coverage)
                for call in (binned, align, observe):
                    call.assert_not_called()

    def test_cancel_precedes_malformed_metadata_and_clock_origin_may_be_negative(self):
        now, complete = sweep(0)
        nav = Navigation([0, 0, 0])
        with patch('argus_avoidance.v33.navigation.align', return_value=ZERO):
            shifted = replace(complete, started=complete.started - now, finished=complete.finished - now)
            self.assertTrue(nav.tick(0, shifted, measurement=STOP, error='')['accepted'])
        result = nav.tick(None, object(), measurement=object(), cancel=True, error={})
        self.assertEqual((result['state'], result['reason']), ('CANCELLED', 'cancelled'))

    def test_invalid_or_oversized_constructor_fields_are_rejected(self):
        invalid_poses = (
            None, (0., 0.), {0: 0., 1: 0., 2: 0.}, (0., 10**400, 0.),
            (7.5, 10**100, 0), (7.5, 0., -float_info.max), (float_info.max, 0., 0.),
            (180.01, 0., 0.), (-180.01, 0., 0.), (0., MID * CELL + .01, 0.),
            (0., 0., -(MID * CELL + .01)), (0., False, 0.), (0., float('nan'), 0.),
        )
        for pose in invalid_poses:
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                Navigation(pose)
        for radius in (10**400, 10**100, float_info.max, True):
            with self.subTest(radius=radius), self.assertRaises(ValueError):
                Navigation((0., 0., 0.), radius=radius)

    def test_valid_calibration_and_radius_boundaries_are_supported(self):
        for arguments in ({'pose': [180., .08, 0.], 'radius': .331},
                          {'pose': (-180., -MID * CELL, MID * CELL), 'radius': 1.}):
            with self.subTest(arguments=arguments):
                nav = Navigation(**arguments)
                self.assertEqual(nav.sensor, tuple(arguments['pose']))
                self.assertEqual(nav.radius, arguments['radius'])

    def test_valid_list_ranges_reach_mapping_as_a_tuple(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 37, 0.)
        nav = Navigation((7.5, .08, 0.))
        first = sensor.sweep(room.start, 1, 10.)
        ranges = list(first.ranges)
        self.assertTrue(nav.tick(10., replace(first, ranges=ranges))['accepted'])
        self.assertEqual(ranges, list(first.ranges))
        second = sensor.sweep(room.start, 2, 10.2)
        self.assertTrue(nav.tick(10.2, second)['accepted'])

    def test_real_align_rejects_rotationally_symmetric_scan(self):
        nav = Navigation((0., 0., 0.))
        result = nav.tick(*sweep(0), measurement=STOP)
        self.assertEqual(result['state'], 'HOLD')
        self.assertFalse(result['accepted'])
        self.assertEqual(result['covered_cells'], 0)

    def test_real_align_asymmetric_room(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 37, 0.)
        nav = Navigation((7.5, .08, 0.))
        first = nav.tick(10., sensor.sweep(room.start, 1, 10.), measurement=STOP)
        self.assertTrue(first['accepted'])
        second = nav.tick(10.2, sensor.sweep(room.start, 2, 10.2), measurement=STOP)
        self.assertTrue(second['accepted'])
        self.assertEqual(second['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align')
    def test_verified_coverage_and_stationary_reacquisition(self, align):
        align.side_effect = [ZERO, STEP, FAIL, STEP, STEP, STEP, STEP, ZERO]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        self.assertTrue(nav.tick(*sweep(1), measurement=MOVE)['accepted'])
        before = nav.grid.covered.copy()
        self.assertGreater(before.sum(), 0)
        result = nav.tick(*sweep(2), measurement=STOP)
        self.assertEqual(result['state'], 'HOLD')
        self.assertEqual(result['route'], ())
        # Remaining at the last verified pose: key fit is still .03 and
        # previous scan fit is zero.
        align.side_effect = [STEP, ZERO, STEP, ZERO, ZERO]
        self.assertEqual(nav.tick(*sweep(3), measurement=STOP)['state'], 'HOLD')
        self.assertEqual(nav.tick(*sweep(4), measurement=STOP)['reason'], 'reacquired')
        np.testing.assert_array_equal(nav.grid.covered, before)

    def test_real_stopped_pose_jump_cannot_reacquire(self):
        results = list(lounge_ticks((0., .04, .04, .04), (STOP,)*4))
        self.assertTrue(results[0]['accepted'])
        for result in results[1:]:
            self.assertEqual(result['state'], 'HOLD')
            self.assertFalse(result['accepted'])
            self.assertEqual(result['pose'], results[0]['pose'])

    def test_real_cumulative_translation_drift_cannot_keep_earning_coverage(self):
        results = list(lounge_ticks((0., .02, .04, .06, .08, .10), (STOP,) + (MOVE,)*5))
        self.assertTrue(results[1]['accepted'])
        self.assertGreater(results[1]['covered_cells'], 0)
        for result in results[2:]:
            self.assertFalse(result['accepted'])
            self.assertEqual(result['covered_cells'], results[1]['covered_cells'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_failed_fit_motion_is_checked_through_stationary_recovery(self, align):
        for distance, accepted in ((.03, False), (.06, True)):
            with self.subTest(distance=distance):
                anchor = Match('matched', (distance, 0., 0.))
                step = Match('matched', (distance-.03, 0., 0.))
                align.side_effect = [ZERO, STEP, FAIL, anchor, step, anchor, step, ZERO]
                nav = Navigation((0., 0., 0.))
                nav.tick(*sweep(0), measurement=STOP)
                before = nav.tick(*sweep(1), measurement=MOVE)
                nav.tick(*sweep(2), measurement=MOVE)
                self.assertFalse(nav.tick(*sweep(3), measurement=STOP)['accepted'])
                result = nav.tick(*sweep(4), measurement=STOP)
                self.assertEqual(result['accepted'], accepted)
                self.assertEqual(result['covered_cells'], before['covered_cells'])
                if accepted:
                    self.assertEqual(result['pose'], (.06, 0., 0.))

    @patch('argus_avoidance.v33.navigation.align')
    def test_cumulative_yaw_drift_survives_a_keyframe(self, align):
        yaw_step = math.radians(3.)
        turn = Match('matched', (0., 0., yaw_step))
        measured = Measurement(0., math.radians(3.5), False)
        align.side_effect = [ZERO, turn, turn]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        self.assertTrue(nav.tick(*sweep(1), measurement=measured)['accepted'])
        result = nav.tick(*sweep(2), measurement=measured)
        self.assertEqual(result['state'], 'HOLD')
        self.assertEqual(result['pose'], turn.pose)

    @patch('argus_avoidance.v33.navigation.align')
    def test_measured_arcs_compose_through_successive_keyframes(self, align):
        angle = math.radians(6.)
        turn = Measurement(.08, angle, False)
        step = (.08*math.cos(angle/2), .08*math.sin(angle/2), angle)
        align.side_effect = [ZERO] + [Match('matched', step)]*6
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        pose = ZERO.pose
        for i in range(1, 7):
            pose = compose(pose, step)
            result = nav.tick(*sweep(i), measurement=turn)
            self.assertTrue(result['accepted'])
            self.assertEqual(result['pose'], pose)
        self.assertGreater(result['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align', return_value=ZERO)
    def test_stopped_jitter_does_not_accumulate(self, align):
        nav = Navigation((0., 0., 0.))
        jitter = Measurement(.005, math.radians(.5), True)
        for i in range(6):
            self.assertTrue(nav.tick(*sweep(i), measurement=jitter)['accepted'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_missing_interval_suppresses_coverage_until_stationary_anchor(self, align):
        twice = Match('matched', (.06, 0., 0.))
        align.side_effect = [ZERO, STEP, twice, STEP, ZERO, STEP, STEP]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        nav.tick(*sweep(1))
        result = nav.tick(*sweep(2), measurement=MOVE)
        self.assertTrue(result['accepted'])
        self.assertEqual(result['covered_cells'], 0)
        self.assertTrue(nav.tick(*sweep(3), measurement=STOP)['accepted'])
        self.assertGreater(nav.tick(*sweep(4), measurement=MOVE)['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align')
    def test_missing_interval_cannot_erase_hold_contradiction(self, align):
        align.side_effect = [ZERO, STEP, ZERO, ZERO, ZERO, ZERO]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        nav.tick(*sweep(1), measurement=STOP)
        nav.tick(*sweep(2))
        nav.tick(*sweep(3), measurement=STOP)
        self.assertFalse(nav.tick(*sweep(4), measurement=STOP)['accepted'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_missing_interval_that_enters_hold_cannot_be_reanchored(self, align):
        align.side_effect = [ZERO, FAIL, ZERO, ZERO, ZERO]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        self.assertEqual(nav.tick(*sweep(1))['state'], 'HOLD')
        self.assertFalse(nav.tick(*sweep(2), measurement=STOP)['accepted'])
        self.assertFalse(nav.tick(*sweep(3), measurement=STOP)['accepted'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_unmeasured_session_can_recover_with_stationary_evidence(self, align):
        align.side_effect = [ZERO, FAIL, ZERO, ZERO, ZERO]
        nav = Navigation((0., 0., 0.))
        self.assertTrue(nav.tick(*sweep(0))['accepted'])
        self.assertEqual(nav.tick(*sweep(1))['state'], 'HOLD')
        self.assertFalse(nav.tick(*sweep(2), measurement=STOP)['accepted'])
        result = nav.tick(*sweep(3), measurement=STOP)
        self.assertEqual(result['reason'], 'reacquired')
        self.assertEqual(result['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align')
    def test_provisional_stationary_anchor_retains_later_motion_evidence(self, align):
        for interrupt, final_fit, accepted in ((MOVE, ZERO, False), (None, ZERO, False),
                                               (MOVE, STEP, True)):
            with self.subTest(interrupt=interrupt, final_fit=final_fit):
                align.side_effect = [ZERO, FAIL, ZERO, ZERO, final_fit, final_fit, ZERO]
                nav = Navigation((0., 0., 0.))
                nav.tick(*sweep(0))
                nav.tick(*sweep(1))
                nav.tick(*sweep(2), measurement=STOP)
                nav.tick(*sweep(3), measurement=interrupt)
                self.assertFalse(nav.tick(*sweep(4), measurement=STOP)['accepted'])
                result = nav.tick(*sweep(5), measurement=STOP)
                self.assertEqual(result['accepted'], accepted)
                self.assertEqual(result['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align')
    def test_recovery_candidates_must_agree_directly_within_stationary_bounds(self, align):
        for drift in ((.011, 0., 0.), (0., 0., math.radians(.7))):
            with self.subTest(drift=drift):
                negative = Match('matched', tuple(-value for value in drift))
                positive = Match('matched', drift)
                align.side_effect = [ZERO, FAIL, negative, positive, positive]
                nav = Navigation((0., 0., 0.))
                nav.tick(*sweep(0), measurement=STOP)
                nav.tick(*sweep(1), measurement=STOP)
                nav.tick(*sweep(2), measurement=STOP)
                result = nav.tick(*sweep(3), measurement=STOP)
                self.assertFalse(result['accepted'])
                self.assertEqual(result['pose'], ZERO.pose)

    @patch('argus_avoidance.v33.navigation.align')
    def test_unmeasured_localization_cannot_erase_explicit_stopped_contradiction(self, align):
        for start_measured in (False, True):
            with self.subTest(start_measured=start_measured):
                nav = Navigation((0., 0., 0.))
                align.side_effect = [ZERO, ZERO, STEP, STEP, STEP, STEP, STEP, STEP, ZERO]
                nav.tick(*sweep(0), measurement=STOP if start_measured else None)
                nav.tick(*sweep(1))
                self.assertEqual(nav.tick(*sweep(2), measurement=STOP)['reason'],
                                 'motion_disagreement')
                self.assertFalse(nav.tick(*sweep(3), measurement=STOP)['accepted'])
                self.assertFalse(nav.tick(*sweep(4), measurement=STOP)['accepted'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_final_recovery_is_checked_independently_of_provisional(self, align):
        boundary = Match('matched', (.012, 0., math.radians(.75)))
        outside = Match('matched', (.02, 0., math.radians(.75)))
        near_step = Match('matched', (.008, 0., 0.))
        nav = Navigation((0., 0., 0.))
        align.side_effect = [ZERO, FAIL, boundary, outside, near_step, boundary, boundary, ZERO]
        nav.tick(*sweep(0), measurement=STOP)
        nav.tick(*sweep(1), measurement=STOP)
        self.assertFalse(nav.tick(*sweep(2), measurement=STOP)['accepted'])
        self.assertIsNotNone(nav.provisional)
        result = nav.tick(*sweep(3), measurement=STOP)
        self.assertFalse(result['accepted'])
        self.assertEqual(result['pose'], ZERO.pose)
        self.assertFalse(nav.tick(*sweep(4), measurement=STOP)['accepted'])
        self.assertTrue(nav.tick(*sweep(5), measurement=STOP)['accepted'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_stopped_measurement_outside_jitter_band_blocks_recovery(self, align):
        align.return_value = ZERO
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        result = nav.tick(*sweep(1), measurement=replace(STOP, metres=.006))
        self.assertEqual(result['reason'], 'motion_disagreement')
        self.assertFalse(nav.tick(*sweep(2), measurement=STOP)['accepted'])
        self.assertFalse(nav.tick(*sweep(3), measurement=STOP)['accepted'])

    @patch('argus_avoidance.v33.navigation.align')
    def test_measured_skip_localizes_without_earning_coverage(self, align):
        twice = Match('matched', (.06, 0., 0.))
        align.side_effect = [ZERO, STEP, twice, STEP]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        now, scan = sweep(1)
        result = nav.tick(now, replace(scan, sequence=3), measurement=MOVE)
        self.assertTrue(result['accepted'])
        self.assertEqual(result['covered_cells'], 0)
        now, scan = sweep(2)
        result = nav.tick(now, replace(scan, sequence=4), measurement=MOVE)
        self.assertTrue(result['accepted'])
        self.assertGreater(result['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align')
    def test_motion_disagreement_and_unmeasured_motion_do_not_count(self, align):
        align.side_effect = [ZERO, STEP, STEP, ZERO]
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        self.assertTrue(nav.tick(*sweep(1))['accepted'])
        self.assertEqual(nav.grid.covered.sum(), 0)
        result = nav.tick(*sweep(2), measurement=MOVE)
        self.assertEqual(result['reason'], 'motion_disagreement')
        self.assertEqual(result['covered_cells'], 0)

    @patch('argus_avoidance.v33.navigation.align', return_value=FAIL)
    def test_hold_is_bounded(self, align):
        nav = Navigation((0., 0., 0.))
        for i in range(5):
            result = nav.tick(*sweep(i), measurement=STOP)
        self.assertEqual(result['state'], 'FAULT_STOP')
        self.assertEqual(result['route'], ())
        self.assertFalse(result['drive_enabled'])

    @patch('argus_avoidance.v33.navigation.align', return_value=ZERO)
    def test_invalid_raw_scan_latches_and_cancel_never_integrates(self, align):
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        before = nav.grid.evidence.copy()
        now, scan = sweep(1)
        result = nav.tick(now, replace(scan, ranges=(float('nan'),)*72))
        self.assertEqual(result['state'], 'FAULT_STOP')
        self.assertEqual(result['route'], ())
        self.assertEqual(nav.tick(*sweep(2))['state'], 'FAULT_STOP')
        np.testing.assert_array_equal(before, nav.grid.evidence)
        nav = Navigation((0., 0., 0.))
        nav.tick(*sweep(0), measurement=STOP)
        before = nav.grid.evidence.copy()
        result = nav.tick(*sweep(1), measurement=MOVE, cancel=True)
        self.assertEqual(result['state'], 'CANCELLED')
        self.assertEqual(result['route'], ())
        self.assertIsNone(result['proposal'])
        self.assertEqual(nav.tick(*sweep(2), measurement=MOVE)['state'], 'CANCELLED')
        np.testing.assert_array_equal(before, nav.grid.evidence)


if __name__ == '__main__':
    unittest.main()
