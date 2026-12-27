"""Offline tests for the opt-in V3.7 landing preference."""
import math
import unittest
from unittest.mock import patch

from argus_avoidance.clearance_v2 import clearance
from argus_avoidance.closed_loop_v2 import BODY, PIVOT_TRAVEL, run
from argus_avoidance.loops_v22 import AttemptHistory
from argus_avoidance.pivot_v2 import pivot_gap
from argus_avoidance.rooms_v2 import Room, Sensor
from argus_avoidance.v3.landing import LandingPilot
from argus_avoidance.v3.recovery import RecoveryPilot


OPEN = Room('landing-open', 3.2, 2.8, (), (), (1., 1.4, 0.))
DEAD_END = Room('landing-dead-end', .9, 3.2, (), (), (.45, 2.65, math.pi / 2))
SENSOR_POSE = (7.5, .08, 0.)
FORWARD = ('forward', 90., 90.)


class LandingPreferenceTests(unittest.TestCase):
    def prepare(self, room=OPEN, planner=LandingPilot):
        pilot = planner(16)
        sensor = Sensor(room, 17, 0.)
        pilot.observe(0., sensor.sweep(room.start, 0, 0.), SENSOR_POSE)
        self.assertTrue(pilot.fresh)
        pilot.failures.append((math.pi, math.pi))
        pilot.started(0., math.pi / 2)
        if isinstance(pilot, LandingPilot):
            pilot.completed_turn()
        sweep = sensor.sweep(room.start, 1, .2)
        pilot.observe(.2, sweep, SENSOR_POSE)
        self.assertTrue(pilot.fresh)
        return pilot, sweep

    def suggest(self, pilot, sweep):
        return pilot.suggest(sweep.finished, sweep, SENSOR_POSE, BODY, (), PIVOT_TRAVEL,
                             AttemptHistory())

    def test_first_fresh_recovery_landing_prefers_clear_forward(self):
        pilot, sweep = self.prepare()
        with patch.object(RecoveryPilot, 'choose', autospec=True) as fallback:
            self.assertEqual(self.suggest(pilot, sweep), FORWARD)
        fallback.assert_not_called()
        self.assertAlmostEqual(pilot.chosen, pilot.yaw)
        self.assertAlmostEqual(pilot.landing, pilot.yaw)
        self.assertGreater(pilot.extra_gap, 0.)
        self.assertEqual(len(pilot.failures), 1)

    def test_without_previous_failure_or_pending_turn_uses_v36_ranking(self):
        for absent in ('previous failure', 'pending turn'):
            with self.subTest(absent=absent):
                pilot, sweep = self.prepare()
                if absent == 'previous failure':
                    pilot.failures.clear()
                else:
                    pilot.pending = None
                with patch.object(RecoveryPilot, 'choose', autospec=True,
                                  return_value=FORWARD) as fallback:
                    self.assertEqual(self.suggest(pilot, sweep), FORWARD)
                fallback.assert_called_once()

    def test_stale_registration_preserves_entitlement_until_fresh_landing(self):
        pilot, sweep = self.prepare()
        pilot.observe(sweep.finished, sweep, SENSOR_POSE)
        self.assertFalse(pilot.fresh)
        with patch.object(RecoveryPilot, 'choose', autospec=True) as fallback:
            self.assertIsNone(self.suggest(pilot, sweep)[0])
            self.assertIsNone(pilot.landing)
            fresh = Sensor(OPEN, 17, 0.).sweep(OPEN.start, 2, .4)
            pilot.observe(.4, fresh, SENSOR_POSE)
            self.assertTrue(pilot.fresh)
            self.assertEqual(self.suggest(pilot, fresh), FORWARD)
        fallback.assert_not_called()

    def test_absent_forward_candidate_leaves_no_proposal_to_the_adapter(self):
        pilot, sweep = self.prepare()
        with patch('argus_avoidance.v3.pilot.pivot_gap', return_value=0.), \
                patch('argus_avoidance.v3.landing.pivot_gap') as reserve, \
                patch.object(RecoveryPilot, 'choose', autospec=True,
                             return_value=(None, 1., 1.)) as fallback:
            self.assertEqual(self.suggest(pilot, sweep), (None, 1., 1.))
        reserve.assert_not_called()
        self.assertEqual(fallback.call_count, 2)
        self.assertTrue(all(deg != 0 for call in fallback.call_args_list
                            for _, deg in call.args[1]))

    def test_pivot_veto_uses_v36_fallback_and_spends_same_tick_preference(self):
        pilot, sweep = self.prepare()
        with patch('argus_avoidance.v3.landing.pivot_gap', return_value=0.) as reserve, \
                patch.object(RecoveryPilot, 'choose', autospec=True,
                             return_value=('left', 90., 90.)) as fallback:
            self.assertEqual(self.suggest(pilot, sweep), ('left', 90., 90.))
        reserve.assert_called_once()
        self.assertEqual(fallback.call_count, 2)
        for call in fallback.call_args_list:
            self.assertIn(0, [deg for _, deg in call.args[1]])

    def test_positive_pivot_reserve_does_not_override_straight_clearance(self):
        pilot, sweep = self.prepare(DEAD_END)
        reference, reference_sweep = self.prepare(DEAD_END, planner=RecoveryPilot)
        scan = sweep.scan(*SENSOR_POSE)
        self.assertGreater(pivot_gap(scan, BODY, PIVOT_TRAVEL), 0.)
        self.assertLess(clearance(scan, BODY)['forward'], 0.)
        with patch('argus_avoidance.v3.landing.pivot_gap', wraps=pivot_gap) as reserve:
            chosen = self.suggest(pilot, sweep)
        reserve.assert_called_once()
        self.assertNotEqual(chosen[0], 'forward')
        self.assertEqual(chosen, self.suggest(reference, reference_sweep))
        self.assertEqual(pilot.diagnostics(), reference.diagnostics())
        self.assertEqual(pilot.failures, reference.failures)

    def test_later_early_braking_does_not_renew_the_preference(self):
        pilot, sweep = self.prepare()
        self.assertEqual(self.suggest(pilot, sweep), FORWARD)
        pilot.early = True
        fresh = Sensor(OPEN, 17, 0.).sweep(OPEN.start, 2, .4)
        pilot.observe(.4, fresh, SENSOR_POSE)
        self.assertTrue(pilot.fresh)
        with patch('argus_avoidance.v3.landing.pivot_gap') as reserve, \
                patch.object(RecoveryPilot, 'choose', autospec=True, return_value=FORWARD) as fallback:
            self.assertEqual(self.suggest(pilot, fresh), FORWARD)
        reserve.assert_not_called()
        fallback.assert_called_once()


class LandingSimulationTests(unittest.TestCase):
    def test_only_a_completed_turn_enables_forward_preference(self):
        started = LandingPilot.started

        def seed_failed_exit(pilot, now, relative):
            started(pilot, now, relative)
            pilot.failures.append((math.pi, math.pi))

        for interrupted in (False, True):
            with self.subTest(interrupted=interrupted):
                fallback = iter((('left', 45., 45.),))
                with (
                    patch.object(LandingPilot, 'started', seed_failed_exit),
                    patch.object(RecoveryPilot, 'choose', autospec=True,
                                 side_effect=lambda *args: next(fallback, (None, 1., 1.))),
                ):
                    data = run(OPEN, seconds=4., seed=17, policy='v37',
                               stress='lag', delay_aware=True, dropout=(2,) if interrupted else ())
                trace = data['trace']
                first_turn = trace[1]
                self.assertEqual(first_turn['state'], 'REORIENT')
                hold_index = next(i for i, row in enumerate(trace) if row['state'] == 'HOLD')
                hold = trace[hold_index]
                self.assertEqual(trace[hold_index - 1]['state'], 'REORIENT')
                self.assertIn('left', hold['queued'])
                self.assertIsNone(hold['direction'])
                self.assertEqual(hold['registration_fresh'], not interrupted)
                if interrupted:
                    self.assertEqual(hold['pose'][2], first_turn['pose'][2])
                else:
                    self.assertGreater(hold['pose'][2], first_turn['pose'][2])

                assess_index = next(i for i in range(hold_index + 1, len(trace))
                                    if trace[i]['state'] == 'ASSESS')
                landing = trace[assess_index + 1]
                self.assertTrue(landing['registration_fresh'])
                self.assertFalse(any(landing['queued']))
                self.assertEqual(landing['direction'], None if interrupted else 'forward')
                self.assertEqual(landing['state'], 'RECOVER' if interrupted else 'EXPLORE')

    def test_adapter_veto_cannot_fall_back_to_an_unselected_turn(self):
        def forward_veto(scan, body, **angles):
            bounds = clearance(scan, body, **angles)
            self.assertGreater(max(bounds['left'], bounds['right']), 0.)
            bounds['forward'] = 0.
            return bounds

        with patch.object(LandingPilot, 'suggest', autospec=True, return_value=FORWARD), \
                patch('argus_avoidance.lidar_v2.clearance', side_effect=forward_veto):
            data = run(OPEN, seconds=2., policy='v37', delay_aware=True)
        self.assertEqual(data['result']['policy'], 'v37')
        self.assertEqual(data['result']['distance_m'], 0.)
        first = data['trace'][1]
        self.assertEqual(first['state'], 'RECOVER')
        self.assertTrue(first['registration_fresh'])
        self.assertEqual(first['preferred'], 'forward')
        self.assertTrue(all(row['direction'] is None for row in data['trace']))

    def test_operator_cancel_overrides_a_forward_proposal(self):
        with patch.object(LandingPilot, 'suggest', autospec=True, return_value=FORWARD):
            data = run(OPEN, seconds=5., policy='v37', stress='combined', delay_aware=True,
                       cancel_at=.2)
        self.assertEqual(data['result']['outcome'], 'CANCELLED')
        self.assertEqual(data['result']['distance_m'], 0.)
        terminal = data['trace'][-1]
        self.assertEqual(terminal['preferred'], 'forward')
        self.assertTrue(terminal['registration_fresh'])
        self.assertIsNone(terminal['direction'])
        self.assertFalse(any(terminal['queued']))
