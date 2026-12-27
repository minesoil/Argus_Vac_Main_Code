"""Offline V3.3 navigation supervision regressions."""
from dataclasses import replace
from sys import float_info
import unittest
from unittest.mock import patch

import numpy as np

from argus_avoidance.c1 import Sweep
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.mapping import CELL, MID
from argus_avoidance.v3.relative import Match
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
        result = nav.tick(*sweep(2), measurement=MOVE)
        self.assertEqual(result['state'], 'HOLD')
        self.assertEqual(result['route'], ())
        # Remaining at the last verified pose: key fit is still .03 and
        # previous scan fit is zero.
        align.side_effect = [STEP, ZERO, STEP, ZERO, ZERO]
        self.assertEqual(nav.tick(*sweep(3), measurement=STOP)['state'], 'HOLD')
        self.assertEqual(nav.tick(*sweep(4), measurement=STOP)['reason'], 'reacquired')
        np.testing.assert_array_equal(nav.grid.covered, before)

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
