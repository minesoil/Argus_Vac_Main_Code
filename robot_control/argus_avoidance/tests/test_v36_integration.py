"""V3.6 offline policy selection and supervisory integration."""
from dataclasses import replace
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import run
from argus_avoidance.rooms_v2 import Room, Sensor
from argus_avoidance.v3.compare import tables


OPEN = Room('recovery-open', 3.2, 2.8, (), (), (1.0, 1.4, 0.0))
DEAD_END = Room('recovery-dead-end', 0.9, 3.2, (), (), (0.45, 2.65, math.pi / 2))


class V36IntegrationTests(unittest.TestCase):
    def assert_stopped(self, data, outcome):
        self.assertEqual(data['result']['outcome'], outcome)
        self.assertGreater(data['result']['min_clearance_m'], 0.)
        self.assertIsNone(data['trace'][-1]['direction'])
        self.assertFalse(any(data['trace'][-1]['queued']))

    def test_cli_selects_registered_policy_and_includes_corner_metrics(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'v36.json'
            command = [sys.executable, '-B', '-m', 'argus_avoidance.closed_loop_v2',
                       'doorway', '--seconds', '2', '--delay-aware', '--policy', 'v36',
                       '--output', str(path)]
            completed = subprocess.run(command, check=True, capture_output=True, text=True,
                                       timeout=30)
            data = json.loads(path.read_text(encoding='utf8'))
            self.assertEqual(json.loads(completed.stdout), data['result'])
            self.assertEqual(data['result']['policy'], 'v36')
            self.assertTrue(data['trace'][0]['registration_fresh'])
            measurement, = tables({'v36': [path]}, 1)['trials']
            self.assertIn('long_spins', measurement)
            self.assertIn('confined_s', measurement)
            self.assertIsNotNone(measurement['max_position_m'])

    def test_rejected_initial_registration_faults_without_motion(self):
        with patch('argus_avoidance.v3.registration.walls', return_value=None):
            data = run(OPEN, seconds=8, policy='v36', delay_aware=True)
        self.assert_stopped(data, 'FAULT_STOP')
        self.assertEqual(data['result']['distance_m'], 0.)
        initial, = data['trace']
        self.assertFalse(initial['registration_fresh'])
        self.assertTrue(initial['registration_issue'])

    def test_stale_scans_fault_and_drain_delayed_commands(self):
        original_sweep = Sensor.sweep

        def stale_sweep(sensor, pose, tick, now):
            sweep = original_sweep(sensor, pose, tick, now)
            if now >= 2.:
                return replace(sweep, started=now - 0.5, finished=now - 0.4)
            return sweep

        with patch.object(Sensor, 'sweep', stale_sweep):
            data = run(OPEN, seconds=8, seed=17, policy='v36', stress='combined',
                       delay_aware=True)
        self.assert_stopped(data, 'FAULT_STOP')
        self.assertTrue(any(row['direction'] == 'forward' for row in data['trace']
                            if row['t'] < 2.))
        after_stale = [row for row in data['trace'] if row['t'] >= 2.]
        self.assertTrue(any(after_stale[0]['queued']))
        self.assertTrue(all(not row['registration_fresh'] and row['direction'] is None
                            for row in after_stale))

    def test_cancel_during_turn_drains_delayed_commands(self):
        kwargs = dict(seconds=12, seed=17, policy='v36', stress='combined', delay_aware=True)
        original = run(DEAD_END, **kwargs)
        at = next(row['t'] for row in original['trace'] if row['state'] == 'REORIENT'
                  and any(command in ('left', 'right') for command in row['queued']))
        cancelled = run(DEAD_END, cancel_at=at, **kwargs)
        self.assert_stopped(cancelled, 'CANCELLED')
        after_cancel = [row for row in cancelled['trace'] if row['t'] >= at]
        self.assertTrue(any(after_cancel[0]['queued']))
        self.assertTrue(all(row['direction'] is None for row in after_cancel))
        self.assertLessEqual(cancelled['result']['elapsed'], at + 1.6)
