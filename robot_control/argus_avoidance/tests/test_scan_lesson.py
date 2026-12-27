"""Check the two traces shown in the missing-scan lesson."""

import unittest

from argus_avoidance.scan_lesson import simulate


class ScanLessonTests(unittest.TestCase):
    def test_one_missing_scan_holds_until_stationary_assessment(self):
        rows = {row['t']: row for row in simulate(1)['trace']}
        missing = rows[2.0]
        self.assertFalse(missing['registration_fresh'])
        self.assertEqual(missing['state'], 'HOLD')
        self.assertIsNone(missing['direction'])
        self.assertEqual(missing['queued'], ['forward', 'forward'])
        self.assertEqual(rows[2.2]['queued'], ['forward', None])
        self.assertEqual(rows[2.4]['queued'], [None, None])
        self.assertTrue(all(rows[t]['direction'] is None for t in (2.2, 2.4, 2.6, 2.8, 3.0)))
        self.assertTrue(rows[3.0]['registration_fresh'])
        self.assertEqual(rows[3.0]['state'], 'ASSESS')
        self.assertEqual(rows[3.0]['pose'], rows[3.2]['pose'])
        self.assertEqual(rows[3.2]['direction'], 'forward')

    def test_five_missing_scans_fault_at_deadline_even_with_fresh_registration(self):
        trial = simulate(5)
        self.assertEqual(trial['result']['outcome'], 'FAULT_STOP')
        self.assertEqual(trial['result']['elapsed'], 3.0)
        deadline = trial['trace'][-1]
        self.assertTrue(deadline['registration_fresh'])
        self.assertIsNone(deadline['direction'])
        self.assertEqual(deadline['queued'], [None, None])
