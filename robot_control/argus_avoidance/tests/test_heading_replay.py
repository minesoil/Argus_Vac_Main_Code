import unittest
from unittest.mock import patch

from argus_avoidance import heading_replay
from argus_avoidance.heading_replay import Replay


class HeadingReplayTests(unittest.TestCase):
    def setUp(self):
        self.points = [(a, 3., 1) for a in range(360)]
        self.packet = dict(sequence=2, age_ms=150, front=7.5, points=self.points)

    def compare(self, **changes):
        result = Replay().compare({**self.packet, **changes}, 20)
        self.assertEqual(result['status'], 'hold')
        self.assertIs(result['drive_enabled'], False)
        return result

    def test_nearest_wins_and_no_majority_override(self):
        obj = (110, .25, 3)
        for points in ([obj]+self.points, self.points+[obj]):
            r = self.compare(points=points)
            self.assertTrue(r['sensitive'])
            self.assertEqual(r['single_angle']['0.0'], 'straight_escape_candidate')
            self.assertEqual(r['single_angle']['7.5'], 'straight_escape_candidate')
            self.assertEqual(r['single_angle']['-5.74'], 'body_or_margin_conflict')
            self.assertEqual(r['conservative'], 'body_or_margin_conflict')

    def test_rear_cases(self):
        for obj, reason in [((180,.30,2),'straight_escape_candidate'),
                            ((145,.217,2),'body_or_margin_conflict')]:
            r = self.compare(points=self.points+[obj])
            self.assertFalse(r['sensitive'])
            self.assertEqual(r['conservative'], reason)

    def test_diagnostic_distinguishes_wedge_disagreements_without_changing_report_or_cost(self):
        replay = Replay()
        with (patch.object(heading_replay, 'analyze', wraps=heading_replay.analyze) as analyze,
              patch.object(heading_replay, '_geometry', wraps=heading_replay._geometry) as geometry):
            result = replay.compare({**self.packet, 'points': self.points + [(110, .25, 3)]}, 20)
        self.assertEqual(set(result), {'status', 'drive_enabled', 'reason', 'conservative', 'single_angle',
                                       'sensitive', 'consensus_count', 'consensus_direction',
                                       'direction_count', 'stable_direction', 'agreement_count',
                                       'stable_candidate'})
        analyze.assert_called_once()
        self.assertEqual(geometry.call_count, 3)
        self.assertEqual(replay.heading_diagnostics, {
            'pattern': 'individual_headings', 'changing_gates': ['swept_gap'],
            'labels': {'interval': result['conservative'], **result['single_angle']},
        })
        self.assertIsNone(result['stable_candidate'])

        result = replay.compare({**self.packet, 'sequence': 3, 'points': self.points + [(0, .55, 3)]}, 20)
        self.assertEqual(len(set(result['single_angle'].values())), 1)
        self.assertEqual(result['conservative'], 'no_exit_reserve')
        self.assertEqual(replay.heading_diagnostics['pattern'], 'interval_only')
        self.assertEqual(replay.heading_diagnostics['changing_gates'], ['reserve_end'])
        replay.compare({**self.packet, 'sequence': 4, 'points': self.points[5:]}, 20)
        self.assertIsNone(replay.heading_diagnostics)

    def test_unknown_and_limits(self):
        self.assertEqual(self.compare(points=self.points[5:])['missing'], [0])
        self.assertEqual(self.compare(points=[(i,12,3) for i in range(360)])['reason'],
                         'all_at_limit')
        for point in [(5,float('nan'),3),(360,1,1),(1,1,0),(False,1,1),None]:
            self.assertEqual(self.compare(points=self.points+[point])['reason'],'bad_point')
        self.assertEqual(self.compare(age_ms=280)['reason'],'stale')

    def test_reset_latches(self):
        for change in [dict(sequence=2),dict(sequence=1),dict(front=0,sequence=3)]:
            replay = Replay()
            replay.compare(self.packet, 20)
            self.assertNotIn('conservative', replay.compare({**self.packet, **change}, 20))
            self.assertEqual(replay.compare({**self.packet,'sequence':4},20)['reason'],
                             'recording_ended')
