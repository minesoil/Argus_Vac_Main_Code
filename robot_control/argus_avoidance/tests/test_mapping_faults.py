"""Reject malformed synthetic LiDAR data before V3 wall registration."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import run
from argus_avoidance.rooms_v2 import Room, Sensor
from argus_avoidance.v3.recovery import RecoveryPilot


OPEN = Room('malformed-open', 3.2, 2.8, (), (), (1., 1.4, 0.))
DEAD_END = Room('malformed-dead-end', .9, 3.2, (), (), (.45, 2.65, math.pi / 2))
SENSOR_POSE = (7.5, .08, 0.)


class MappingFaultTests(unittest.TestCase):
    def test_invalid_sequence_values_do_not_consume_the_next_real_id(self):
        sensor = Sensor(OPEN, 17, 0.)
        first = sensor.sweep(OPEN.start, 0, 0.)
        next_sweep = sensor.sweep(OPEN.start, 1, .2)
        for invalid in (None, True, 1.0, math.nan, math.inf, '1'):
            with self.subTest(sequence=invalid):
                pilot = RecoveryPilot(16)
                pilot.observe(0., first, SENSOR_POSE)
                self.assertTrue(pilot.fresh)
                with patch.object(pilot.grid, 'register', wraps=pilot.grid.register) as register:
                    pilot.observe(.2, replace(next_sweep, sequence=invalid), SENSOR_POSE)
                    self.assertFalse(pilot.fresh)
                    register.assert_not_called()
                    pilot.observe(.2, next_sweep, SENSOR_POSE)
                    self.assertTrue(pilot.fresh)
                    register.assert_called_once()

    def test_rejects_non_sweep_object_before_registration(self):
        pilot = RecoveryPilot(16)
        with patch.object(pilot.grid, 'register') as register:
            pilot.observe(0., object(), SENSOR_POSE)
        self.assertFalse(pilot.fresh)
        register.assert_not_called()

    def test_bad_payload_consumes_sequence_but_not_timestamp(self):
        sensor = Sensor(OPEN, 17, 0.)
        first = sensor.sweep(OPEN.start, 0, .8)
        next_sweep = sensor.sweep(OPEN.start, 1, 1.)
        # This complete capture overlaps the rejected payload's interval and
        # follows the last usable sweep.
        recovery = sensor.sweep(OPEN.start, 2, 1.05)
        faults = {
            'no start': {'started': None},
            'string start': {'started': '0.9'},
            'boolean finish': {'finished': True},
            'nonfinite start': {'started': -math.inf},
            'nonfinite finish': {'finished': math.nan},
            'unrepresentable start': {'started': -(10**400)},
            'missing nodes': {'nodes': None},
            'fractional node count': {'nodes': 360.5},
            'insufficient nodes': {'nodes': 99},
            'missing bins': {'ranges': None},
            'non-tuple bins': {'ranges': list(next_sweep.ranges)},
            'short bins': {'ranges': next_sweep.ranges[:-1]},
            'unknown bin': {'ranges': (math.nan, *next_sweep.ranges[1:])},
            'malformed bin': {'ranges': (None, *next_sweep.ranges[1:])},
            'boolean bin': {'ranges': (True, *next_sweep.ranges[1:])},
            'out-of-range bin': {'ranges': (12.01, *next_sweep.ranges[1:])},
        }
        for label, changes in faults.items():
            with self.subTest(fault=label):
                pilot = RecoveryPilot(16)
                pilot.observe(.8, first, SENSOR_POSE)
                self.assertTrue(pilot.fresh)
                with patch.object(pilot.grid, 'register', wraps=pilot.grid.register) as register:
                    pilot.observe(1., replace(next_sweep, **changes), SENSOR_POSE)
                    self.assertFalse(pilot.fresh)
                    pilot.observe(1., next_sweep, SENSOR_POSE)
                    self.assertFalse(pilot.fresh)
                    register.assert_not_called()
                    pilot.observe(1.05, recovery, SENSOR_POSE)
                    self.assertTrue(pilot.fresh)
                    self.assertIsNone(pilot.grid.registration_issue)
                    register.assert_called_once()

    def test_reordered_sequence_and_stale_capture_do_not_register(self):
        sensor = Sensor(OPEN, 17, 0.)
        pilot = RecoveryPilot(16)
        current = sensor.sweep(OPEN.start, 2, .4)
        pilot.observe(.4, current, SENSOR_POSE)
        self.assertTrue(pilot.fresh)
        next_sweep = sensor.sweep(OPEN.start, 3, .6)
        with patch.object(pilot.grid, 'register', wraps=pilot.grid.register) as register:
            for stale in (current, replace(next_sweep, sequence=1),
                          replace(current, sequence=3)):
                pilot.observe(.6, stale, SENSOR_POSE)
                self.assertFalse(pilot.fresh)
            register.assert_not_called()
            pilot.observe(.8, sensor.sweep(OPEN.start, 4, .8), SENSOR_POSE)
            self.assertTrue(pilot.fresh)
            register.assert_called_once()

    def test_touching_capture_intervals_register_but_overlap_is_rejected(self):
        sensor = Sensor(OPEN, 17, 0.)
        pilot = RecoveryPilot(16)
        first = sensor.sweep(OPEN.start, 0, 0.)
        touching = sensor.sweep(OPEN.start, 1, .1)
        overlapping = sensor.sweep(OPEN.start, 2, .19)
        follow_on = sensor.sweep(OPEN.start, 3, .2)
        self.assertEqual(touching.started, first.finished)
        self.assertLess(overlapping.started, touching.finished)
        self.assertEqual(follow_on.started, touching.finished)

        with patch.object(pilot.grid, 'register', wraps=pilot.grid.register) as register:
            for sample in (first, touching):
                pilot.observe(sample.finished, sample, SENSOR_POSE)
                self.assertTrue(pilot.fresh)
            pilot.observe(overlapping.finished, overlapping, SENSOR_POSE)
            self.assertFalse(pilot.fresh)
            self.assertEqual(register.call_count, 2)
            pilot.observe(follow_on.finished, follow_on, SENSOR_POSE)
            self.assertTrue(pilot.fresh)
            self.assertEqual(register.call_count, 3)

    def simulate(self, room, mutate, *, cancel_at=None):
        original = Sensor.sweep

        def sweep(sensor, pose, tick, now):
            return mutate(original(sensor, pose, tick, now), tick)

        with patch.object(Sensor, 'sweep', sweep):
            result = run(room, seconds=5., seed=17, policy='v36',
                         stress='combined', delay_aware=True, cancel_at=cancel_at)
        self.assertGreater(result['result']['min_clearance_m'], 0.)
        return result

    def test_malformed_scan_holds_forward_then_fresh_registration_recovers(self):
        fault_tick = 10

        def corrupt(sweep, tick):
            return replace(sweep, sequence=None) if tick == fault_tick else sweep

        result = self.simulate(OPEN, corrupt)
        trace = result['trace']
        self.assertEqual(trace[fault_tick - 1]['direction'], 'forward')
        hold = trace[fault_tick]
        self.assertEqual(hold['state'], 'HOLD')
        self.assertFalse(hold['registration_fresh'])
        self.assertIsNone(hold['direction'])
        self.assertTrue(trace[fault_tick + 1]['registration_fresh'])
        self.assertIsNone(trace[fault_tick + 1]['direction'])
        self.assertTrue(any(row['direction'] == 'forward' for row in trace[fault_tick + 2:]))
        self.assertEqual(result['result']['outcome'], 'TIMEOUT')

    def test_stop_during_malformed_turn_drains_queue_without_new_commands(self):
        baseline = self.simulate(DEAD_END, lambda sweep, tick: sweep)
        first_fault = next((tick for tick, row in enumerate(baseline['trace'])
                            if row['state'] == 'REORIENT'
                            and any(command in ('left', 'right') for command in row['queued'])),
                           None)
        self.assertIsNotNone(first_fault, 'fixture never queued a turn')
        stop_tick = first_fault + 1

        def corrupt(sweep, tick):
            if tick == first_fault:
                return replace(sweep, nodes=None)
            if tick == stop_tick:
                return replace(sweep, ranges=list(sweep.ranges))
            return sweep

        cancel_at = baseline['trace'][stop_tick]['t']
        result = self.simulate(DEAD_END, corrupt, cancel_at=cancel_at)
        stopped = result['trace'][first_fault:]
        self.assertEqual(stopped[0]['state'], 'HOLD')
        self.assertEqual(stopped[1]['state'], 'STOPPING')
        self.assertFalse(stopped[0]['registration_fresh'])
        self.assertFalse(stopped[1]['registration_fresh'])
        self.assertTrue(stopped[2]['registration_fresh'])
        self.assertTrue(any(stopped[0]['queued']))
        self.assertTrue(all(row['direction'] is None for row in stopped))
        self.assertFalse(any(stopped[-1]['queued']))
        self.assertEqual(result['result']['outcome'], 'CANCELLED')
        self.assertLessEqual(result['result']['elapsed'], cancel_at + 1.6)
