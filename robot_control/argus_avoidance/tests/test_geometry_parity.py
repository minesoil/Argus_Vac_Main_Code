"""Parity checks for geometry caching and lower-bound pruning."""

from dataclasses import replace
import math
import struct
import sys
import unittest
from unittest.mock import patch

from argus_avoidance import clearance_v2, pivot_v2
from tests.test_clearance_v2 import DIMENSIONS, scan


BODY = clearance_v2.Envelope(**DIMENSIONS)


def packed(value):
    return struct.pack('!d', value)


def clearance_cases():
    obstacle = scan((0, .35), (19, .62), (43, .30), fill=4.)
    extreme = sys.float_info.max
    yield obstacle, BODY, 180., 179.999999999
    yield replace(obstacle, sensor_x=-0., sensor_y=-0., sensor_yaw=-math.pi), BODY, 18.5, 180.
    yield replace(obstacle, sensor_x=-.12, sensor_y=.07, sensor_yaw=math.pi), BODY, 180., .01
    yield replace(obstacle, angle_increment=-obstacle.angle_increment), BODY, 25., 160.
    yield replace(obstacle, sensor_x=extreme, sensor_y=-extreme), BODY, 1., 2.
    yield obstacle, replace(BODY, front=extreme, horizon=extreme), 1., 2.
    yield scan((0, math.nan), (6, math.inf), (12, -math.inf)), BODY, 1., 2.
    first = .4
    limit = BODY.front + BODY.horizon + BODY.half_width
    tie = (first - (BODY.front + BODY.horizon)) + limit
    for depth in (math.nextafter(tie, 0.), tie, math.nextafter(tie, math.inf)):
        yield replace(obstacle, ranges=(first, depth), angle_min=0., angle_increment=0.), BODY, 1., 2.


def pivot_cases():
    obstacle = scan((0, .37), (32, .28), fill=4.)
    yield obstacle, BODY, math.nextafter(.1, 0.)
    yield replace(obstacle, sensor_x=-0., sensor_y=-0.), BODY, .1
    yield replace(obstacle, sensor_x=-.12, sensor_y=.07), BODY, math.nextafter(.1, math.inf)
    yield replace(obstacle, sensor_x=sys.float_info.max, sensor_y=-sys.float_info.max), BODY, .15
    yield replace(obstacle, sensor_yaw=-math.pi), BODY, math.ulp(0.)
    yield obstacle, replace(BODY, horizon=12.), 10.25


class WithoutPruning:
    """Disable both clearance shortcuts and delegate standard geometry operations."""

    isfinite = staticmethod(lambda value: False)

    def __getattr__(self, name):
        return getattr(math, name)


class GeometryParityTests(unittest.TestCase):
    def test_each_clearance_bound_matches_an_unpruned_scan(self):
        for sample, body, left, right in clearance_cases():
            with self.subTest(sample=sample, body=body, left=left, right=right):
                angles = dict(left_deg=left, right_deg=right)
                actual = clearance_v2.clearance(sample, body, **angles)
                with patch.object(clearance_v2, 'math', WithoutPruning()):
                    expected = clearance_v2.clearance(sample, body, **angles)
                self.assertEqual({key: packed(gap) for key, gap in actual.items()},
                                 {key: packed(gap) for key, gap in expected.items()})

    def test_cached_and_streamed_pivots_match_bit_for_bit(self):
        for sample, body, travel in pivot_cases():
            with self.subTest(travel=travel, x=sample.sensor_x, y=sample.sensor_y):
                actual = pivot_v2.pivot_gap(sample, body, travel)
                with patch.object(pivot_v2, 'MAX_CACHED_MIDPOINTS', 0):
                    expected = pivot_v2.pivot_gap(sample, body, travel)
                self.assertEqual(packed(actual), packed(expected))

    def test_clearance_skips_trig_for_distant_sectors(self):
        sample = scan((0, .35), fill=4.)
        with patch.object(clearance_v2.math, 'cos', wraps=math.cos) as cosine:
            clearance_v2.clearance(sample, BODY, left_deg=1., right_deg=1.)
        pruned = cosine.call_count
        with patch.object(clearance_v2, 'math', WithoutPruning()), patch.object(
                math, 'cos', wraps=math.cos) as cosine:
            clearance_v2.clearance(sample, BODY, left_deg=1., right_deg=1.)
        self.assertEqual(cosine.call_count, 1 + 5 * (1 + len(sample.ranges)))
        self.assertLess(pruned, cosine.call_count)

    def test_clearance_keeps_bearing_overflow_error(self):
        sample = replace(scan(), ranges=(.1, 12., 12.), angle_min=0.,
                         angle_increment=sys.float_info.max)
        with self.assertRaisesRegex(ValueError, 'math domain error'):
            clearance_v2.clearance(sample, BODY, left_deg=1., right_deg=1.)

    def test_pivot_only_calculates_each_cached_midpoint_angle_once(self):
        with patch.object(pivot_v2.math, 'atan2', wraps=math.atan2) as angle:
            pivot_v2.pivot_gap(scan(), BODY, .1)
        self.assertEqual(angle.call_count, 10)

    def test_keeps_vetoes_on_either_side_of_zero(self):
        sample = scan((0, .60))
        travel = .15
        unrounded = BODY.margin + pivot_v2.pivot_gap(sample, BODY, travel)
        below = pivot_v2.pivot_gap(sample, replace(BODY, margin=unrounded + 1e-10), travel)
        above = pivot_v2.pivot_gap(sample, replace(BODY, margin=unrounded - 1e-10), travel)
        self.assertLessEqual(below, 0.)
        self.assertGreater(above, 0.)

        gap = clearance_v2.clearance(sample, BODY)['forward']
        touch = BODY.margin + gap
        blocked = clearance_v2.clearance(sample, replace(BODY, margin=touch + 1e-10))
        clear = clearance_v2.clearance(sample, replace(BODY, margin=touch - 1e-10))
        self.assertLessEqual(blocked['forward'], 0.)
        self.assertGreater(clear['forward'], 0.)

    def test_invalid_sweeps_limits_and_extreme_arithmetic_keep_existing_errors(self):
        with self.assertRaisesRegex(ValueError, 'complete clockwise C1 sweep'):
            pivot_v2.pivot_gap(scan((0, math.nan)), BODY, .15)
        with self.assertRaisesRegex(ValueError, 'Invalid stopping travel'):
            pivot_v2.pivot_gap(scan(), BODY, math.inf)
        with self.assertRaisesRegex(ValueError, 'turn magnitude'):
            clearance_v2.clearance(scan(), BODY, right_deg=-180.)
        with self.assertRaises(OverflowError):
            extreme = sys.float_info.max
            pivot_v2.pivot_gap(scan(), replace(BODY, horizon=extreme), extreme)
