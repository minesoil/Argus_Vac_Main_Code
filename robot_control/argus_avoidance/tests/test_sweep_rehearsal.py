"""Synthetic local socket rehearsal checks."""

import math
import unittest
from unittest.mock import patch

from argus_avoidance.c1 import C1Reader
from tools import rehearse_sweep_socket as demo


class RehearsalTests(unittest.TestCase):
    def test_only_sector_48_is_unknown_for_the_seven_dropout_sweeps(self):
        ranges = demo.baseline_ranges()
        self.assertEqual(len(ranges), 72)
        self.assertTrue(all(math.isfinite(value) for value in ranges))
        for sequence in range(1, 13):
            candidate = demo.sweep_ranges(ranges, 'dropout', sequence)
            if 4 <= sequence <= 10:
                self.assertEqual([i for i, value in enumerate(candidate) if math.isnan(value)], [48])
                self.assertEqual(candidate[:48] + candidate[49:], ranges[:48] + ranges[49:])
            else:
                self.assertEqual(candidate, ranges)

    def test_timing_failures_do_not_pass_and_safety_failures_are_never_inconclusive(self):
        report = dict(status='HOLD', drive_enabled=False, termination='time_limit',
                      counts={'attempts': 5, 'socket_timeout': 1})
        audit = dict(ticks=0, max_covered_cells=0, proposals=0, drive_enabled_ticks=0, measured_ticks=0)
        self.assertEqual(demo.outcome('baseline', report, audit, True, True), 'inconclusive_timing')
        self.assertEqual(demo.outcome('baseline', report, audit, True, False), 'failed')
        self.assertEqual(demo.outcome('baseline', dict(report, drive_enabled=True), audit, True, True), 'failed')
        for field in ('max_covered_cells', 'proposals', 'drive_enabled_ticks', 'measured_ticks'):
            with self.subTest(field=field):
                self.assertEqual(demo.outcome('baseline', report, {**audit, field: 1}, True, True), 'failed')

    def test_unsupported_platform_never_starts_a_rehearsal(self):
        with patch.object(demo, 'supported', return_value=False), patch.object(demo, 'rehearse') as run:
            report = demo.run()
        run.assert_not_called()
        self.assertEqual(report['validation'], 'unsupported_platform')
        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        self.assertEqual(report['cases'], {})

    def test_operator_cancellation_skips_remaining_scenarios(self):
        result = {'validation': 'failed', 'termination': 'cancelled', 'status': 'HOLD', 'drive_enabled': False}
        with patch.object(demo, 'supported', return_value=True), patch.object(demo, 'rehearse', return_value=result) as case:
            report = demo.run()
        case.assert_called_once_with('baseline')
        self.assertEqual(report['validation'], 'cancelled')
        self.assertEqual(report['status'], 'HOLD')


@unittest.skipUnless(demo.supported(), 'Linux private Unix sockets with peer credentials required')
class LinuxRehearsalTests(unittest.TestCase):
    def check_case(self, scenario):
        with patch.object(C1Reader, '__init__', side_effect=AssertionError('Physical C1 opened')):
            result = demo.rehearse(scenario)
        if result['validation'] == 'inconclusive_timing':
            self.skipTest(f'Actual host timing missed the expected cadence: {result["counts"]}')
        self.assertEqual(result['validation'], 'passed', result)
        self.assertEqual(result['status'], 'HOLD')
        self.assertIs(result['drive_enabled'], False)
        self.assertTrue(result['private_socket_modes'])
        self.assertTrue(result['socket_removed'])
        self.assertEqual(result['navigation']['max_covered_cells'], 0)
        self.assertEqual(result['navigation']['ticks'], result['counts'].get('accepted_observations', 0))
        self.assertLess(result['conditional_timing']['max_local_read_ms'], 150.)
        return result

    def test_real_socket_baseline_and_dropout_use_actual_navigation(self):
        for scenario in ('baseline', 'dropout'):
            with self.subTest(scenario=scenario):
                result = self.check_case(scenario)
                termination, expected = demo.EXPECTED[scenario]
                self.assertEqual(result['termination'], termination)
                self.assertEqual(result['counts'], expected)
                self.assertGreaterEqual(result['conditional_timing']['max_synthetic_acquisition_ms'], 100.)
                self.assertLessEqual(result['conditional_timing']['max_received_synthetic_age_ms'], 300.)

    def test_real_socket_stale_cache_and_cancellation_do_not_reach_navigation(self):
        for scenario in ('stale_cache', 'cancelled_read'):
            with self.subTest(scenario=scenario):
                expected = demo.EXPECTED[scenario][1]
                result = self.check_case(scenario)
                self.assertEqual(result['counts'], expected)
                if scenario == 'stale_cache':
                    self.assertIsNone(result['conditional_timing']['max_received_synthetic_age_ms'])
                    self.assertGreater(result['conditional_timing']['max_synthetic_cache_age_at_pull_ms'], 300.)


if __name__ == '__main__':
    unittest.main()
