"""V3.6 navigation supervision with deterministic synthetic LiDAR faults."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import DT, run
from argus_avoidance.lidar_v2 import LidarNavigator
from argus_avoidance.rooms_v2 import Room, Sensor


OPEN = Room('fault-open', 3.2, 2.8, (), (), (1., 1.4, 0.))
DEAD_END = Room('fault-dead-end', .9, 3.2, (), (), (.45, 2.65, math.pi / 2))
FAULT_TICK = 10
FAULT_AT = FAULT_TICK * DT
SENSOR_TIMEOUT = 1.
STOP_TIMEOUT = 1.6


def incomplete(sweep):
    return replace(sweep, ranges=(math.nan, *sweep.ranges[1:]))


class NavigationFaultTests(unittest.TestCase):
    def trial(self, change_sweep, *, room=OPEN, seconds=5., cancel_at=None):
        original = Sensor.sweep

        def sweep(sensor, pose, tick, now):
            return change_sweep(original(sensor, pose, tick, now), tick)

        with patch.object(Sensor, 'sweep', sweep):
            data = run(room, seconds=seconds, seed=17, policy='v36',
                       stress='combined', delay_aware=True, cancel_at=cancel_at)
        self.assertEqual(data['result']['policy'], 'v36')
        self.assertGreater(data['result']['min_clearance_m'], 0.)
        for row in data['trace']:
            if row['direction'] is not None:
                self.assertTrue(row['registration_fresh'], f"t={row['t']}")
        return data

    def assert_unusable(self, row):
        self.assertFalse(row['registration_fresh'], f"t={row['t']}")
        self.assertIsNone(row['ranges'], f"t={row['t']}")
        self.assertIsNone(row['direction'], f"t={row['t']}")

    def assert_queue_drains(self, rows):
        self.assertTrue(any(rows[0]['queued']))
        for row in rows:
            self.assertIsNone(row['direction'], f"t={row['t']}")
        for before, after in zip(rows, rows[1:]):
            self.assertEqual(after['queued'], before['queued'][1:] + [None],
                             f"t={after['t']}")
        self.assertFalse(any(rows[-1]['queued']))

    def assert_transient_recovery(self, data):
        trace = data['trace']
        self.assertEqual(trace[FAULT_TICK - 1]['direction'], 'forward')
        missing = trace[FAULT_TICK]
        self.assertEqual(missing['state'], 'HOLD')
        self.assert_unusable(missing)
        self.assertTrue(any(missing['queued']))
        first_fresh = trace[FAULT_TICK + 1]
        self.assertTrue(first_fresh['registration_fresh'])
        self.assertIsNone(first_fresh['registration_issue'])
        self.assertIsNone(first_fresh['direction'])

        resumed = next((index for index in range(FAULT_TICK + 2, len(trace))
                        if trace[index]['direction'] is not None), None)
        self.assertIsNotNone(resumed, 'fresh observations never restored motion')
        self.assertEqual(trace[resumed - 1]['state'], 'ASSESS')
        self.assert_queue_drains(trace[FAULT_TICK:resumed])
        self.assertEqual(data['result']['outcome'], 'TIMEOUT')
        self.assertGreaterEqual(data['result']['elapsed'], 5.)
        self.assertLessEqual(data['result']['elapsed'], 5. + STOP_TIMEOUT)
        for row in trace:
            if row['t'] >= 5.:
                self.assertIsNone(row['direction'], f"t={row['t']}")
        self.assertFalse(any(trace[-1]['queued']))

    def test_stop_during_missing_sweeps_drains_queued_turn_then_brakes(self):
        baseline = self.trial(lambda sample, tick: sample, room=DEAD_END, seconds=8.)
        turn_tick = next((tick for tick, row in enumerate(baseline['trace'])
                          if row['state'] == 'REORIENT'
                          and any(command in ('left', 'right') for command in row['queued'])),
                         None)
        self.assertIsNotNone(turn_tick, 'fixture never queued a turn')
        stop_tick = turn_tick + 1
        fresh_tick = turn_tick + 2
        cancel_at = baseline['trace'][stop_tick]['t']

        def miss_sweeps(sample, tick):
            return None if turn_tick <= tick < fresh_tick else sample

        with patch.object(LidarNavigator, 'step', autospec=True,
                          side_effect=LidarNavigator.step) as step:
            data = self.trial(miss_sweeps, room=DEAD_END, seconds=8., cancel_at=cancel_at)
        trace = data['trace']
        halted = trace[turn_tick:]
        self.assertEqual(trace[turn_tick]['state'], 'HOLD')
        self.assertEqual(trace[stop_tick]['state'], 'STOPPING')
        self.assert_unusable(trace[turn_tick])
        self.assert_unusable(trace[stop_tick])
        self.assertTrue(trace[fresh_tick]['registration_fresh'])
        self.assertEqual(trace[fresh_tick]['state'], 'STOPPING')
        self.assertEqual(data['result']['outcome'], 'CANCELLED')
        self.assertLessEqual(data['result']['elapsed'], cancel_at + STOP_TIMEOUT)
        self.assert_queue_drains(halted)

        drained = next(row for row in halted if not any(row['queued']))
        self.assertGreater(abs(drained['pose'][2] - halted[0]['pose'][2]), 0.)
        self.assertGreater(abs(halted[-1]['pose'][2] - drained['pose'][2]), 0.)

        # The simulator exits at CANCELLED. Continue the same navigator with
        # fresh sweeps that clear a half-turn at this dead-end pose.
        navigator = step.call_args.args[0]
        sensor = Sensor(DEAD_END, 17, 0.)
        for tick in range(len(trace), len(trace) + 3):
            now = tick * DT
            sample = sensor.sweep(trace[-1]['pose'], tick, now)
            state = navigator.step(now, sample, stopped=True, left_deg=180., right_deg=180.)
            self.assertEqual(state, 'CANCELLED')
            self.assertEqual(navigator.observation.reason, 'available')
            self.assertIsNone(navigator.navigator.direction)

    def test_one_incomplete_sweep_holds_then_recovers_with_valid_registration(self):
        data = self.trial(lambda sample, tick: incomplete(sample) if tick == FAULT_TICK
                          else sample)
        self.assert_transient_recovery(data)

    def test_duplicate_reordered_and_invalid_metadata_cannot_authorize_motion(self):
        faults = {
            'duplicate sequence': {'sequence': 9},
            'reordered sequence': {'sequence': 8},
            'duplicate timestamps': {'started': 1.7, 'finished': 1.8},
            'reordered timestamps': {'started': 1.5, 'finished': 1.6},
            'overlapping sweep': {'started': 1.75, 'finished': 1.95},
            'reversed timestamp interval': {'started': 2., 'finished': 1.95},
            'future finish': {'finished': 2.05},
            'nonfinite start': {'started': math.nan},
            'nonfinite finish': {'finished': math.inf},
        }
        for label, fields in faults.items():
            with self.subTest(fault=label):
                def change_sweep(sample, tick):
                    return replace(sample, **fields) if tick == FAULT_TICK else sample

                self.assert_transient_recovery(self.trial(change_sweep))

    def assert_sensor_fault(self, data):
        trace = data['trace']
        self.assertEqual(trace[FAULT_TICK - 1]['direction'], 'forward')
        self.assertEqual(data['result']['outcome'], 'FAULT_STOP')
        self.assertAlmostEqual(data['result']['elapsed'], FAULT_AT + SENSOR_TIMEOUT)
        self.assertTrue(all(row['state'] == 'HOLD' for row in trace[FAULT_TICK:-1]))
        for row in trace[FAULT_TICK:-1]:
            self.assert_unusable(row)
        self.assert_queue_drains(trace[FAULT_TICK:])

    def test_contiguous_unusable_sweeps_fault_even_if_a_scan_returns_at_deadline(self):
        def change_sweep(sample, tick):
            offset = tick - FAULT_TICK
            if offset in (0, 3):
                return incomplete(sample)
            if offset == 1:
                return replace(sample, finished=sample.finished + DT)
            if offset == 2:
                return replace(sample, sequence=sample.sequence - 1)
            if offset == 4:
                return None
            return sample

        data = self.trial(change_sweep)
        self.assert_sensor_fault(data)
        self.assertTrue(data['trace'][-1]['registration_fresh'])
        self.assertIsNone(data['trace'][-1]['registration_issue'])

    def test_permanent_dropout_faults_and_drains_pending_requests(self):
        data = self.trial(lambda sample, tick: sample if tick < FAULT_TICK else None)
        self.assert_sensor_fault(data)
        self.assert_unusable(data['trace'][-1])
