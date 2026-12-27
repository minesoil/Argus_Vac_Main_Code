"""Exercise the offline profiler without depending on wall-clock speed."""

from itertools import count
import unittest
from unittest.mock import patch

from argus_avoidance.v3 import timing_study as study


class TimingStudyTests(unittest.TestCase):
    def test_summarize_uses_nearest_rank_and_a_strict_budget(self):
        samples = [study.TICK_NS] * 19 + [study.TICK_NS + 1]
        summary = study.summarize(samples)
        self.assertEqual(summary['p95_ms'], 200)
        self.assertEqual(summary['median_ms'], 200)
        self.assertGreater(summary['max_ms'], 200)
        self.assertEqual(summary['over_budget'], 1)
        self.assertIsNone(study.summarize([])['median_ms'])

    def test_groups_and_inclusive_budget_with_a_fixed_clock(self):
        class Pilot:
            def __init__(self):
                self.failures = []

            def observe(self):
                pass

            def suggest(self, failed):
                if failed:
                    self.failures.append(True)

        class Adapter:
            def step(self):
                pass

        def simulate(*args, **kwargs):
            pilot, adapter = Pilot(), Adapter()
            for assessed, failed in ((False, False), (True, False), (True, True), (True, False)):
                pilot.observe()
                if assessed:
                    pilot.suggest(failed)
                adapter.step()
            return {'trace': [], 'result': {'outcome': 'TIMEOUT', 'elapsed': 1.0}}

        clock = count(step=50_000_000).__next__
        with patch.dict(study.PILOTS, v36=Pilot), patch.object(study, 'LidarNavigator', Adapter), \
                patch.object(study, 'run', side_effect=simulate) as run:
            report = study.measure('lounge', clock=clock)
        self.assertEqual(run.call_count, 2)
        self.assertTrue(report['decisions_and_result_identical'])
        groups = report['groups']
        self.assertEqual(groups['ordinary']['suggest']['count'], 0)
        self.assertEqual(groups['ordinary']['inclusive']['median_ms'], 150)
        self.assertEqual(groups['stationary_assessment']['inclusive']['median_ms'], 250)
        self.assertEqual(groups['stationary_failed_exit']['inclusive']['count'], 2)
        self.assertEqual(groups['all']['observe']['total_ms'], 200)
        self.assertEqual(groups['all']['inclusive']['over_budget'], 3)

    def test_patches_restore_after_instrumented_exception(self):
        pilot = study.PILOTS['v36']
        observe, suggest, step = pilot.observe, pilot.suggest, study.LidarNavigator.step
        baseline = {'trace': [], 'result': {'outcome': 'TIMEOUT', 'elapsed': 1.0}}

        def simulate(*args, **kwargs):
            if pilot.observe is observe:
                return baseline
            self.assertIsNot(pilot.suggest, suggest)
            self.assertIsNot(study.LidarNavigator.step, step)
            raise ValueError('synthetic failure')

        with patch.object(study, 'run', side_effect=simulate):
            with self.assertRaisesRegex(ValueError, 'synthetic failure'):
                study.measure('lounge')
        self.assertIs(pilot.observe, observe)
        self.assertIs(pilot.suggest, suggest)
        self.assertIs(study.LidarNavigator.step, step)

    def test_refuses_changed_trace_or_result(self):
        baseline = {'trace': ['ASSESS'], 'result': {'outcome': 'TIMEOUT'}}
        for key, change in [('trace', ['HOLD']), ('result', {'outcome': 'FAULT_STOP'})]:
            with self.subTest(key=key):
                with patch.object(study, 'run', side_effect=[baseline, dict(baseline, **{key: change})]):
                    with self.assertRaisesRegex(RuntimeError, key):
                        study.measure('lounge')

    def test_real_trial_returns_aggregates_only(self):
        report = study.measure('lounge', seconds=2, clock=count(step=1_000_000).__next__)
        self.assertTrue(report['decisions_and_result_identical'])
        self.assertGreater(report['groups']['all']['observe']['count'], 0)
        self.assertEqual(report['groups']['all']['observe']['count'],
                         report['groups']['all']['step']['count'])
        self.assertNotIn('trace', report)
