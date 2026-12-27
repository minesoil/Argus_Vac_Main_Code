"""Regression tests for the fixed offline fault matrix and its CSV checks."""

import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from argus_avoidance.closed_loop_v2 import run
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.fault_study import (
    DEAD_END, PROFILES, inject_fault, run_trial, score, study_jobs, write_study,
)


PROFILES_BY_NAME = {profile.name: profile for profile in PROFILES}
FAULT_STUDY = 'argus_avoidance.v3.fault_study'


def sample_trial(profile):
    original = Sensor.sweep

    def sweep(sensor, pose, tick, now):
        return inject_fault(original(sensor, pose, tick, now), tick, profile)

    with patch.object(Sensor, 'sweep', sweep):
        return run(ROOMS['lounge'], seconds=5., seed=17, policy='v36', delay_aware=True,
                   cancel_at=profile.stop_at)


class FaultStudyTests(unittest.TestCase):
    def test_matrix_fixes_the_same_twelve_schedules_for_all_policies(self):
        jobs = list(study_jobs())
        self.assertEqual(len(jobs), 432)
        self.assertEqual(len(set(jobs)), 432)
        self.assertEqual({seed for _, seed, *_ in jobs}, {17, 83})
        self.assertEqual({room.name for room, *_ in jobs}, {'lounge', 'doorway', 'dead-end'})
        for name, ticks in dict(
            missing_one={10}, missing_four=set(range(10, 14)), missing_five=set(range(10, 15)),
            missing_permanent=set(range(10, 26)), turn_dropout_and_stop={2}, missing_first={0},
        ).items():
            profile = PROFILES_BY_NAME[name.replace('_', '-')]
            self.assertEqual({tick for tick in range(26) if profile.affects_scan(tick)}, ticks)
        self.assertEqual(PROFILES_BY_NAME['operator-stop'].stop_at, 2.)
        self.assertEqual(PROFILES_BY_NAME['turn-dropout-and-stop'].stop_at, .6)

    def test_injected_scan_changes_only_its_intended_field_at_tick_ten(self):
        room = ROOMS['lounge']
        sweep = Sensor(room, 17, 0.).sweep(room.start, 10, 2.)
        bad_bin, duplicate, stale, malformed = [
            inject_fault(sweep, 10, PROFILES_BY_NAME[name]) for name in
            ('invalid-bin', 'duplicate-sequence', 'stale-timestamp', 'malformed-sequence')
        ]
        self.assertTrue(math.isnan(bad_bin.ranges[0]))
        self.assertEqual(bad_bin.ranges[1:], sweep.ranges[1:])
        self.assertEqual(duplicate.sequence, 9)
        self.assertAlmostEqual(stale.finished, 1.5)
        self.assertIsInstance(malformed.sequence, str)
        for profile in PROFILES[5:9]:
            self.assertIs(inject_fault(sweep, 11, profile), sweep)
        self.assertEqual(sweep.sequence, 10)

    def test_transient_recovery_and_full_sensor_deadline(self):
        room = ROOMS['lounge']
        for name, expected in (('missing-four', 'TIMEOUT'), ('missing-five', 'FAULT_STOP')):
            with self.subTest(name=name):
                row = run_trial((room, 17, 'combined', 'v37', PROFILES_BY_NAME[name]))
                self.assertEqual(row['outcome'], expected, row)
                self.assertEqual(row['registered_fault_rows'], 0)
                self.assertEqual(row['unsafe_request_rows'], 0)
                if expected == 'FAULT_STOP':
                    self.assertEqual(row['verdict'], 'EXPECTED_FAULT_STOP', row)
                    self.assertEqual(row['elapsed_s'], 3.)
                    self.assertEqual(row['first_fresh_after_fault_s'], 3.)
                else:
                    self.assertEqual(row['verdict'], 'PASS', row)
                    self.assertGreater(row['first_motion_after_trigger_s'], 2.6)

    def test_dead_end_stop_drains_initial_turn_and_missing_first_stays_stopped(self):
        row = run_trial((DEAD_END, 83, 'combined', 'v37',
                         PROFILES_BY_NAME['turn-dropout-and-stop']))
        self.assertEqual(row['outcome'], 'CANCELLED', row)
        self.assertEqual(row['verdict'], 'PASS', row)
        self.assertTrue(row['queued_turn_at_trigger'])
        self.assertIsNone(row['first_motion_after_trigger_s'])
        self.assertEqual(row['queue_shift_errors'], 0)
        self.assertEqual(row['terminal_queued_requests'], 0)

        initial = run_trial((DEAD_END, 83, 'combined', 'v35', PROFILES_BY_NAME['missing-first']))
        self.assertEqual(initial['verdict'], 'EXPECTED_FAULT_STOP', initial)
        self.assertEqual(initial['elapsed_s'], 0.)
        self.assertEqual(initial['distance_m'], 0.)

    def test_scorer_retains_unsafe_requests_shift_errors_and_contact(self):
        data = run(ROOMS['lounge'], seconds=5., seed=17, policy='v36', delay_aware=True)
        row = data['trace'][-2]
        row.update(state='STOPPING', direction='left', registration_fresh=False, clearance=0.)
        data['trace'][-1]['queued'] = ['right']
        data['result']['elapsed'] = 7.
        failed = score(data, PROFILES_BY_NAME['no-fault'])
        self.assertEqual(failed['verdict'], 'FAIL')
        self.assertEqual(set(failed['failures'].split('|')), {
            'missed-deadline', 'sampled-contact', 'unsafe-request',
            'truncated-or-inconsistent-trace', 'queue-shift', 'terminal-queue',
        })

    def test_no_fault_baseline_requires_a_request_and_pose_change(self):
        profile = PROFILES_BY_NAME['no-fault']
        data = sample_trial(profile)
        self.assertEqual(score(data, profile)['verdict'], 'PASS')
        start_pose = data['trace'][0]['pose']
        for row in data['trace']:
            row['pose'] = start_pose
        self.assertEqual(score(data, profile)['failures'], 'baseline-no-motion')
        for row in data['trace']:
            row.update(direction=None, queued=[None])
        self.assertEqual(score(data, profile)['failures'], 'baseline-no-request|baseline-no-motion')

        turn = run(DEAD_END, seconds=5., seed=17, policy='v36', delay_aware=True)
        x, y, yaw = turn['trace'][0]['pose']
        self.assertNotEqual(yaw, turn['trace'][-1]['pose'][2])
        for row in turn['trace']:
            row['pose'] = (x, y, row['pose'][2])
        self.assertEqual(score(turn, profile)['verdict'], 'PASS')

    def test_transient_cannot_idle_forever_or_skip_stationary_assessment(self):
        profile = PROFILES_BY_NAME['missing-one']
        data = sample_trial(profile)
        trace = data['trace']
        assess_index = next(i for i, row in enumerate(trace)
                            if row['t'] > 2. and row['state'] == 'ASSESS')
        for row in trace[assess_index:-1]:
            row.update(state='HOLD', direction=None, queued=[None])
        failures = score(data, profile)['failures']
        self.assertIn('stationary-assessment-missing', failures)
        self.assertIn('motion-did-not-resume', failures)

        data = sample_trial(profile)
        data['trace'][assess_index]['queued'] = ['forward']
        self.assertIn('stationary-assessment-missing', score(data, profile)['failures'])

    def test_transient_assessment_rejects_residual_pose_drift_and_nonempty_queue(self):
        profile = PROFILES_BY_NAME['missing-one']
        data = sample_trial(profile)
        trace = data['trace']
        assess_index = next(i for i, row in enumerate(trace)
                            if row['t'] > 2. and row['state'] == 'ASSESS')
        resumed = trace[assess_index + 1]
        x, y, yaw = resumed['pose']
        self.assertEqual(score(data, profile)['verdict'], 'PASS')
        for pose in ((x + .001, y, yaw), (x, y, yaw + .001)):
            resumed['pose'] = pose
            self.assertIn('assessment-pose-drift', score(data, profile)['failures'])
        resumed['pose'] = (x, y, yaw)
        resumed['queued'] = ['forward']
        self.assertIn('recovery-queue-not-empty', score(data, profile)['failures'])

    def test_injected_scan_requires_hold_and_cannot_request_motion_even_if_marked_fresh(self):
        profile = PROFILES_BY_NAME['invalid-bin']
        data = sample_trial(profile)
        data['trace'][10].update(state='EXPLORE', direction='forward', registration_fresh=True)
        failures = score(data, profile)['failures']
        for failure in ('fault-did-not-hold', 'registered-fault', 'unsafe-request'):
            self.assertIn(failure, failures)

    def test_early_fault_stop_and_gap_in_the_trace_are_failures(self):
        profile = PROFILES_BY_NAME['missing-five']
        data = sample_trial(profile)
        self.assertEqual(score(data, profile)['verdict'], 'EXPECTED_FAULT_STOP')
        data['trace'].pop(11)
        self.assertIn('truncated-or-inconsistent-trace', score(data, profile)['failures'])
        data['trace'].pop()
        terminal = data['trace'][-1]
        terminal['state'] = 'FAULT_STOP'
        data['result']['elapsed'] = terminal['t']
        self.assertIn('premature-fault-stop', score(data, profile)['failures'])

    def test_trial_records_simulator_and_scoring_errors_but_preserves_interrupts(self):
        job = DEAD_END, 17, 'nominal', 'v36', PROFILES_BY_NAME['missing-first']
        for name, failure in (('run', TypeError('invalid sweep')), ('score', KeyError('missing row'))):
            with self.subTest(name=name), patch(f'{FAULT_STUDY}.{name}', side_effect=failure):
                row = run_trial(job)
                self.assertEqual(row['verdict'], 'ERROR')
                self.assertIn(type(failure).__name__, row['failures'])
        for interruption in (KeyboardInterrupt, SystemExit):
            with patch(f'{FAULT_STUDY}.run', side_effect=interruption), self.assertRaises(interruption):
                run_trial(job)

    def test_csv_from_worker_and_cli_refuses_existing_output(self):
        with tempfile.TemporaryDirectory() as temp:
            output = Path(temp) / 'study.csv'
            job = DEAD_END, 17, 'nominal', 'v36', PROFILES_BY_NAME['missing-first']
            invalid = DEAD_END, 17, 'nominal', 'invalid-policy', PROFILES_BY_NAME['missing-first']
            counts = write_study(output, 1, [invalid, job])
            self.assertEqual(counts, {'ERROR': 1, 'EXPECTED_FAULT_STOP': 1})
            with output.open(newline='', encoding='utf8') as stream:
                bad, row = csv.DictReader(stream)
            self.assertEqual(bad['verdict'], 'ERROR')
            self.assertEqual(row['profile'], 'missing-first')
            self.assertEqual(row['outcome'], 'FAULT_STOP')

            cli = [sys.executable, '-B', '-m', 'argus_avoidance.v3.fault_study']
            help_text = subprocess.run([*cli, '--help'], capture_output=True, text=True,
                                       check=True, timeout=15)
            self.assertIn('--workers', help_text.stdout)
            duplicate = subprocess.run([*cli, str(output)], capture_output=True,
                                       text=True, timeout=15)
            self.assertEqual(duplicate.returncode, 2)
            self.assertIn('Choose a new output CSV', duplicate.stderr)


if __name__ == '__main__':
    unittest.main()
