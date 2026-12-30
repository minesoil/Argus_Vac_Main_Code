"""Model-only checks of the V3.7 Stop tail in one nominal dropout fixture."""

import math
import unittest
from unittest.mock import patch

from argus_avoidance import closed_loop_v2 as model
from argus_avoidance.rooms_v2 import ROOMS
from argus_avoidance.v3.fault_study import DEAD_END


class SimulatedStopTailTests(unittest.TestCase):
    def test_nominal_seed17_dropout_then_stop_keeps_requests_empty_until_cancelled(self):
        stop_at = .6
        sample_period = model.DT / model.SUBSTEPS
        original_update = model.Scorer.update

        for room, motion in ((ROOMS['lounge'], 'travel'), (DEAD_END, 'pivot')):
            with self.subTest(room=room.name, motion=motion):
                poses = []

                def record_pose(scorer, pose):
                    clearance = original_update(scorer, pose)
                    poses.append(tuple(pose))
                    return clearance

                with patch.object(model.Scorer, 'update', record_pose):
                    trial = model.run(room, seconds=5., seed=17, stress='nominal', policy='v37',
                                      dropout=(2,), cancel_at=stop_at, delay_aware=True)

                trace = trial['trace']
                missed = next(row for row in trace if math.isclose(row['t'], .4))
                self.assertEqual(missed['reason'], 'missing')
                self.assertIsNone(missed['ranges'])
                self.assertFalse(missed['registration_fresh'])
                self.assertIsNone(missed['direction'])

                stopping = [row for row in trace if row['t'] >= stop_at]
                self.assertEqual(stopping[0]['t'], stop_at)
                self.assertEqual(stopping[0]['state'], 'STOPPING')
                for row in stopping:
                    self.assertIsNone(row['direction'], row['t'])
                    self.assertTrue(all(request is None for request in row['queued']), row['t'])
                self.assertEqual(stopping[-1]['state'], 'CANCELLED')
                self.assertEqual(trial['result']['outcome'], 'CANCELLED')

                stop_sample = round(stop_at / sample_period)
                self.assertEqual(poses[stop_sample], tuple(stopping[0]['pose']))
                self.assertEqual(len(poses), 1 + round(stopping[-1]['t'] / sample_period))
                self.assertEqual(poses[-1], tuple(stopping[-1]['pose']))
                tail = poses[stop_sample:]
                pairs = tuple(zip(tail, tail[1:]))
                travel = sum(math.dist(before[:2], after[:2]) for before, after in pairs)
                # In this nominal fixture the queued request ramps for five 40 ms
                # samples. The Stop interval then has four positive braking samples
                # at 4, 3, 2, and 1 times acceleration * .04. Integrating their
                # velocities gives 10 * acceleration * .04**2, using .6 m/s²
                # for travel or 4 rad/s² for the pivot. These are model values.
                if motion == 'travel':
                    self.assertAlmostEqual(travel, .0096, delta=1e-9)
                else:
                    turning = sum(abs(after[2] - before[2]) for before, after in pairs)
                    self.assertAlmostEqual(turning, .064, delta=1e-9)
                    self.assertAlmostEqual(travel, 0., delta=1e-9)
                self.assertEqual(poses[-2], poses[-1], 'Final consecutive substep poses should be stationary')
