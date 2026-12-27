"""Offline coverage, trace alignment and playback checks for comparison films."""

import unittest

import numpy as np

from argus_avoidance.closed_loop_v2 import run
from argus_avoidance.rooms_v2 import Room
from argus_avoidance.v3.comparison_video import (
    AMBER, BLUE, FPS, HEIGHT, WIDTH, Track, draw_frame, first_difference, playback,
)


class ComparisonVideoTests(unittest.TestCase):
    def test_first_difference_keeps_turn_angle_and_shared_timestamp(self):
        forward = {'t': 0., 'direction': 'forward', 'state': 'EXPLORE'}
        turn = {'t': .2, 'direction': 'right', 'state': 'REORIENT', 'right_deg': 45.}
        before = {'trace': [forward, turn]}
        self.assertIsNone(first_difference(before, before))

        after = {'trace': [forward, dict(turn, right_deg=30.)]}
        self.assertEqual(first_difference(before, after), (.2, ('right', 45.), ('right', 30.)))
        after['trace'][1]['t'] = .4
        with self.assertRaisesRegex(ValueError, 'clocks disagree'):
            first_difference(before, after)

    def test_time_validation_covers_rows_after_divergence_and_stop(self):
        a = {'t': 0., 'direction': 'forward', 'state': 'EXPLORE'}
        b = dict(a, direction=None, state='HOLD')
        stop = dict(b, t=.2, state='INCOMPLETE')
        final = dict(b, t=.4, state='TIMEOUT')
        before = {'trace': [a, stop]}
        after = {'trace': [b, dict(a, t=.2), final]}
        self.assertEqual(first_difference(before, after), (0., ('forward', None), (None, None)))
        final['t'] = .6
        with self.assertRaisesRegex(ValueError, 'clocks disagree'):
            first_difference(before, after)

    def test_playback_samples_exact_turn_and_finishes_with_four_second_hold(self):
        frames = list(playback(3., 16., 12., event=6.2, event_speed=2.))
        timing = [seconds for seconds, _ in frames]
        self.assertEqual(timing[0], 3.)
        self.assertIn((6.2, 2.), frames)
        self.assertEqual(frames[-4 * FPS:], [(16., 0.)] * (4 * FPS))
        self.assertTrue(all(a <= b for a, b in zip(timing, timing[1:])))
        for start, end, speed in ((1., 0., 1.), (0., 5., 0.), (0., 5., float('nan'))):
            with self.subTest(start=start, end=end, speed=speed), self.assertRaises(ValueError):
                list(playback(start, end, speed))

    def test_ground_truth_score_and_finished_panel_remain_frozen(self):
        room = Room('video-open', 3.2, 2.8, (), (), (1., 1.4, 0.))
        before = run(room, seconds=2., seed=17, delay_aware=True, policy='v35')
        after = run(room, seconds=3., seed=17, delay_aware=True, policy='v36')
        tracks = Track(before, BLUE), Track(after, AMBER)
        a, b = tracks
        self.assertLess(a.end, b.end)
        start = draw_frame(tracks, 0., b.end, a.end, 1., None)
        terminal = draw_frame(tracks, 0., b.end, b.end, 0., None)
        self.assertEqual(terminal.shape, (HEIGHT, WIDTH, 3))
        np.testing.assert_array_equal(start[128:613, 48:624], terminal[128:613, 48:624])
        self.assertEqual(int(a.covered(b.end).sum()), before['result']['covered_cells'])

        before['result']['coverage_pct'] += 1.
        with self.assertRaisesRegex(ValueError, 'disagrees with the original score'):
            Track(before, BLUE)


if __name__ == '__main__':
    unittest.main()
