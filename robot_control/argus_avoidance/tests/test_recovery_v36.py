import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from argus_avoidance.clearance_v2 import clearance
from argus_avoidance.closed_loop_v2 import BODY
from argus_avoidance.loops_v22 import AttemptHistory
from argus_avoidance.pivot_v2 import pivot_gap
from argus_avoidance.rooms_v2 import Room, Sensor
from argus_avoidance.v3.escape import EscapePilot, exit_reserve
from argus_avoidance.v3.recovery import RecoveryPilot


class RecoveryPilotTests(unittest.TestCase):
    def setUp(self):
        self.pilot = RecoveryPilot(16)
        self.scan = SimpleNamespace(angle_increment=-math.tau / 72)

    def test_first_failed_turn_adds_finer_probes(self):
        self.assertEqual(tuple(self.pilot.extra_probes()), ())
        self.pilot.failures.append((0., 0.))
        self.assertIn(20, self.pilot.extra_probes())

    def test_regular_scores_and_choice_match_v35(self):
        original = EscapePilot(16)
        self.assertEqual(self.pilot.preference(90, 2., None, .3, None),
                         original.preference(90, 2., None, .3, None))
        room = Room('regular navigation', 4., 4., (), (), (2., .41, 0.))
        sweep = Sensor(room, 1, 0.).sweep(room.start, 1, .2)
        pose = (7.5, .08, 0.)
        for pilot in (original, self.pilot):
            pilot.observe(.2, sweep, pose)
            self.assertTrue(pilot.fresh)
        self.assertEqual(self.pilot.suggest(.2, sweep, pose, BODY, (), .18, AttemptHistory()),
                         original.suggest(.2, sweep, pose, BODY, (), .18, AttemptHistory()))
        self.assertEqual(self.pilot.extra_gap, original.extra_gap)

    def test_projections_are_reused_only_within_the_current_ranking(self):
        self.pilot.failures.extend([(math.pi, math.pi)] * 2)
        next_scan = SimpleNamespace(angle_increment=self.scan.angle_increment)

        def projected_gap(scan, angle, body, travel):
            return .02 if scan is self.scan else 0.

        ranked = [(1., 20), (0., 25), (0., 26)]
        with patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap) as reserve, \
                patch('argus_avoidance.v3.escape.exit_reserve', return_value=0.), \
                patch('argus_avoidance.v3.pilot.clearance', return_value={'left': .1}):
            first = self.pilot.choose(ranked, self.scan, BODY, .18, None)
            first_angles = [call.args[1] for call in reserve.call_args_list]
            reserve.reset_mock()
            second = self.pilot.choose(ranked, next_scan, BODY, .18, None)
        self.assertEqual(first, ('left', 20, 20))
        self.assertIsNone(second[0])
        self.assertCountEqual(first_angles, map(math.radians, (15, 20, 21, 25, 26, 30, 31)))
        self.assertEqual([call.args[1] for call in reserve.call_args_list],
                         list(map(math.radians, (20, 25, 26))))
        self.assertTrue(all(call.args[0] is next_scan for call in reserve.call_args_list))

    def test_wraparound_probes_match_uncached_projection_after_turn_veto(self):
        yaw = math.radians(178)
        room = Room('recovery wrap', 4., 4., (), (), (2.25, 1.25, yaw))
        scan = Sensor(room, 1, 0.).sweep(room.start, 1, .2).scan(7.5, .08, 0.)
        self.pilot.grid.yaw = yaw
        self.pilot.failures.append((yaw, yaw))
        travel = .18
        ranked = [(4., -180), (3., -175), (2., 175), (1., 180)]

        def veto_right(scan, body, *, left_deg, right_deg):
            bounds = clearance(scan, body, left_deg=left_deg, right_deg=right_deg)
            bounds['right'] = 0.
            return bounds

        with patch('argus_avoidance.v3.recovery.exit_reserve', wraps=exit_reserve) as reserve, \
                patch('argus_avoidance.v3.pilot.clearance', side_effect=veto_right) as check:
            result = self.pilot.choose(ranked, scan, BODY, travel, None)
        self.assertEqual(result, ('left', 175, 175))
        self.assertEqual(check.call_args_list[0].kwargs['right_deg'], 180)
        self.assertCountEqual([call.args[1] for call in reserve.call_args_list],
                              map(math.radians, (-185, -180, -175, -170, 170, 175, 180, 185)))
        selected_angle = math.radians(175)
        self.assertEqual(self.pilot.extra_gap, exit_reserve(scan, selected_angle, BODY, travel))
        self.assertAlmostEqual(self.pilot.chosen, yaw + selected_angle)

    def test_stable_exit_beats_marginal_turn_near_wall(self):
        room = Room('recovery wall', 4., 4., (), (), (2., .41, 0.))
        scan = Sensor(room, 1, 0.).sweep(room.start, 1, .2).scan(7.5, .08, 0.)
        travel = .23
        marginal, stable = -15, 45
        self.assertGreater(exit_reserve(scan, math.radians(marginal), BODY, travel), 0.)
        self.assertLess(exit_reserve(scan, math.radians(marginal - 5), BODY, travel), 0.)

        original = EscapePilot(16)
        for pilot in (original, self.pilot):
            pilot.failures.append((math.pi, math.pi))
        ranked = [(10., marginal), (0., stable)]
        self.assertEqual(original.choose(ranked, scan, BODY, travel, None), ('right', 15, 15))
        self.assertEqual(self.pilot.choose(ranked, scan, BODY, travel, None), ('left', 45, 45))

    def test_turn_clearance_vetoes_highest_reserve(self):
        self.pilot.failures.append((0., 0.))

        def projected_gap(scan, angle, body, travel):
            return .03 if angle > 0 else .01

        with patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap), \
                patch('argus_avoidance.v3.pilot.clearance', return_value={'left': 0., 'right': .01}):
            result = self.pilot.choose([(10., 45), (0., -45)], self.scan, BODY, .18, None)
        self.assertEqual(result, ('right', 45, 45))

    def test_near_equal_reserves_follow_navigation_score(self):
        self.pilot.failures.append((math.pi, math.pi))

        def projected_gap(scan, angle, body, travel):
            return .0201 if angle > math.pi / 4 else .0200

        with patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap), \
                patch('argus_avoidance.v3.pilot.clearance', return_value={'left': .1, 'forward': .1}):
            result = self.pilot.choose([(10., 0), (0., 90)], self.scan, BODY, .18, None)
        self.assertEqual(result, ('forward', 90, 90))

    def test_reserve_tolerance_uses_best_cleared_exit(self):
        self.pilot.failures.append((math.pi, math.pi))

        def projected_gap(scan, angle, body, travel):
            if angle < -math.pi / 4:
                return .030
            return .023 if angle > 0 else .020

        def turn_clearance(scan, body, *, left_deg, right_deg):
            return {'left': .1, 'right': .1 if right_deg != 60 else 0.}

        ranked = [(0., -60), (1., 30), (10., -30)]
        with patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap), \
                patch('argus_avoidance.v3.pilot.clearance', side_effect=turn_clearance):
            result = self.pilot.choose(ranked, self.scan, BODY, .18, None)
        self.assertEqual(result, ('right', 30, 30))

    def test_near_equal_reserve_does_not_hide_unstable_exit(self):
        self.pilot.failures.append((math.pi, math.pi))

        def projected_gap(scan, angle, body, travel):
            return -.001 if math.degrees(angle) > 46. else .003

        with patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap), \
                patch('argus_avoidance.v3.pilot.clearance', return_value={'left': .1, 'right': .1}):
            result = self.pilot.choose([(10., 45), (0., -45)], self.scan, BODY, .18, None)
        self.assertEqual(result, ('right', 45, 45))

    def test_vetoed_tie_keeps_the_selected_heading_diagnostic(self):
        self.pilot.failures.append((math.pi, math.pi))

        def projected_gap(scan, angle, body, travel):
            return .021 if angle > math.pi / 8 else .020

        with patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap), \
                patch('argus_avoidance.v3.pilot.clearance', return_value={'forward': 0., 'left': .1}):
            result = self.pilot.choose([(10., 0), (0., 45)], self.scan, BODY, .18, None)
        self.assertEqual(result, ('left', 45, 45))
        self.assertAlmostEqual(self.pilot.chosen, math.pi / 4)
        self.assertEqual(self.pilot.extra_gap, .021)

    def test_pending_exit_consumes_second_attempt_without_translation(self):
        room = Room('recovery landing', 4., 4., (), (), (2., 2., 0.))
        sensor = Sensor(room, 1, 0.)
        sweep = sensor.sweep(room.start, 1, .2)
        pose = (7.5, .08, 0.)
        scan = sweep.scan(*pose)
        travel = .18
        self.assertGreater(clearance(scan, BODY)['forward'], 0.)
        self.assertGreater(pivot_gap(scan, BODY, travel), 0.)
        self.pilot.observe(0., sensor.sweep(room.start, 0, 0.), pose)
        self.pilot.failures.append((math.pi, math.pi))
        self.pilot.started(0., math.pi / 2)
        self.pilot.observe(.2, sweep, pose)
        self.assertTrue(self.pilot.fresh)
        choose = self.pilot.choose
        directions = []

        def record_choice(*args):
            result = choose(*args)
            directions.append(result[0])
            return result

        def projected_gap(scan, angle, body, travel):
            # Change the mocked result to isolate budget accounting, independent
            # of what a physical observation on this same sweep could show.
            if len(self.pilot.failures) >= 2:
                return 0.
            return .035 if angle > math.pi / 18 else .01

        with patch.object(self.pilot, 'choose', side_effect=record_choice), \
                patch('argus_avoidance.v3.recovery.exit_reserve', side_effect=projected_gap), \
                patch('argus_avoidance.v3.escape.exit_reserve', side_effect=projected_gap):
            result = self.pilot.suggest(.2, sweep, pose, BODY, (), travel, AttemptHistory())
        self.assertEqual(directions, ['left', None])
        self.assertIsNone(result[0])
        self.assertEqual(len(self.pilot.failures), 2)
        self.assertIsNone(self.pilot.pending)
        self.assertIsNone(self.pilot.landing)
        self.assertEqual(self.pilot.last_outcome, 'no_exit')

    def test_no_projected_exit_after_two_failures_holds(self):
        self.pilot.failures.extend([(0., 0.), (math.pi, math.pi)])
        with patch('argus_avoidance.v3.recovery.exit_reserve', return_value=0.), \
                patch('argus_avoidance.v3.escape.exit_reserve', return_value=0.), \
                patch('argus_avoidance.v3.pilot.clearance') as clearance:
            result = self.pilot.choose([(10., 45)], self.scan, BODY, .18, None)
        self.assertIsNone(result[0])
        clearance.assert_not_called()
