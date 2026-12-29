"""Offline validation of replay evidence and verified coverage."""

from contextlib import redirect_stderr
from io import StringIO
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from argus_avoidance.v3.relative import Match
from argus_avoidance.v3.sweep_data import FORMAT
from argus_avoidance.v33 import replay


ZERO = Match('matched', (0., 0., 0.))
STEP = Match('matched', (.03, 0., 0.))
TWO_STEPS = Match('matched', (.06, 0., 0.))


def capture(*sequences):
    rows = []
    for index, sequence in enumerate(sequences):
        now = 1. + index * .2
        rows.append(dict(now=now, sweep=dict(sequence=sequence, nodes=360,
                                             started=now-.10, finished=now-.01, ranges=[1.] * 72)))
    return dict(format=FORMAT, pose=[0., 0., 0.], samples=len(rows), rows=rows)


def observations(*sequences):
    return [dict(sequence=sequence, metres=.03 if index else 0., radians=0., stopped=index == 0)
            for index, sequence in enumerate(sequences)]


class ReplayEvidenceTests(unittest.TestCase):
    def test_missing_timestamp_preserves_cancellation_precedence(self):
        data = capture(1)
        data['rows'][0] = dict(cancel=True)
        report = replay.replay(data)
        self.assertEqual(report['state'], 'CANCELLED')
        self.assertEqual(report['first_issue'], dict(row=1, reason='cancelled'))

    def test_missing_timestamp_without_cancel_faults(self):
        data = capture(1)
        data['rows'][0].pop('now')
        report = replay.replay(data)
        self.assertEqual(report['state'], 'FAULT_STOP')
        self.assertEqual(report['first_issue'], dict(row=1, reason='invalid_timestamp'))

    def test_missing_pose_raises_validation_error_without_export(self):
        data = capture(1)
        data.pop('pose')
        with TemporaryDirectory() as folder:
            coverage = Path(folder) / 'coverage.npz'
            with self.assertRaisesRegex(ValueError, 'Invalid sensor pose'):
                replay.replay(data, coverage=coverage)
            self.assertFalse(coverage.exists())

    def test_gap_allows_pose_replay_without_credit_then_consecutive_interval_can_count(self):
        with patch('argus_avoidance.v33.navigation.align', side_effect=[ZERO, STEP]):
            adjacent = replay.replay(capture(1, 2), observations(1, 2))
        self.assertGreater(adjacent['verified_cells'], 0)

        with patch('argus_avoidance.v33.navigation.align', side_effect=[ZERO, STEP]):
            gap = replay.replay(capture(1, 3), observations(1, 3))
        self.assertEqual(gap['accepted'], 2)
        self.assertEqual(gap['endpoint_mm_left_mm_ccw_deg'], [30., 0., 0.])
        self.assertEqual(gap['verified_cells'], 0)

        with patch('argus_avoidance.v33.navigation.align', side_effect=[ZERO, STEP, TWO_STEPS, STEP]):
            continued = replay.replay(capture(1, 3, 4), observations(1, 3, 4))
        self.assertGreater(continued['verified_cells'], 0)
        self.assertEqual(continued['endpoint_mm_left_mm_ccw_deg'], [60., 0., 0.])

        with patch('argus_avoidance.v33.navigation.align', side_effect=[ZERO, STEP, TWO_STEPS, STEP]):
            old_cells = replay.replay(capture(1, 2, 4), observations(1, 2, 4))
        self.assertEqual(old_cells['verified_cells'], adjacent['verified_cells'])

    def test_unmeasured_decimation_can_still_estimate_pose_without_coverage(self):
        with patch('argus_avoidance.v33.navigation.align', side_effect=[ZERO, STEP]):
            report = replay.replay(capture(1, 3))
        self.assertEqual(report['state'], 'ASSESS')
        self.assertEqual(report['verified_cells'], 0)
        self.assertEqual(report['endpoint_mm_left_mm_ccw_deg'], [30., 0., 0.])

    def test_every_observation_is_validated_before_replay_or_export(self):
        data = capture(1, 2, 3)
        data['rows'][1]['sweep']['ranges'][48] = None
        good = observations(1, 2, 3)
        with patch('argus_avoidance.v33.navigation.align', return_value=ZERO):
            stopped = replay.replay(data, good)
        self.assertEqual(stopped['state'], 'FAULT_STOP')
        self.assertEqual(stopped['first_issue'], dict(row=2, reason='incomplete'))
        self.assertEqual(stopped['missing_by_sector'], {48: 1})

        with TemporaryDirectory() as folder:
            coverage = Path(folder) / 'coverage.npz'
            wrong = observations(1, 2, 4)
            with (patch.object(replay, 'Navigation') as nav,
                  self.assertRaisesRegex(ValueError, 'sequence differs from recording at row 3')):
                replay.replay(data, wrong, coverage=coverage)
            nav.assert_not_called()
            self.assertFalse(coverage.exists())

    def test_boolean_float_and_malformed_measurements_raise_clear_errors(self):
        data = capture(1, 2)
        for index, field, value in (
                (0, 'sequence', True), (1, 'sequence', 2.0), (1, 'sequence', 1.5),
                (1, 'metres', 10**400), (1, 'metres', .101), (1, 'radians', float('inf')),
                (1, 'radians', True), (1, 'stopped', 0)):
            readings = observations(1, 2)
            readings[index][field] = value
            with self.subTest(index=index, field=field), self.assertRaisesRegex(ValueError, 'Observation|observation'):
                replay.replay(data, readings)
        for malformed in ({'1': observations(1)[0], '2': observations(2)[0]}, [None, None]):
            with self.subTest(container=type(malformed)), self.assertRaises(ValueError):
                replay.replay(data, malformed)

    def test_stopped_observation_accepts_inclusive_jitter_limits(self):
        readings = observations(1)
        readings[0].update(metres=-.005, radians=math.radians(.5))
        with patch('argus_avoidance.v33.navigation.align', return_value=ZERO):
            report = replay.replay(capture(1), readings)
        self.assertEqual(report['accepted'], 1)

    def test_contradictory_stopped_observation_after_cancel_is_rejected_before_mapping(self):
        data = capture(1, 2, 3)
        data['rows'][1]['cancel'] = True
        with TemporaryDirectory() as folder:
            coverage = Path(folder) / 'coverage.npz'
            for field, value in (('metres', .00501), ('radians', -math.radians(.5001))):
                readings = observations(1, 2, 3)
                readings[2].update(stopped=True, metres=0., radians=0.)
                readings[2][field] = value
                with (self.subTest(field=field), patch.object(replay, 'Navigation') as nav,
                      self.assertRaisesRegex(ValueError, 'Invalid independent observation at row 3')):
                    replay.replay(data, readings, coverage=coverage)
                nav.assert_not_called()
                self.assertFalse(coverage.exists())

    def test_paired_sequences_must_increase_even_after_cancel(self):
        with TemporaryDirectory() as folder:
            coverage = Path(folder) / 'coverage.npz'
            for sequence in (4, 3):
                data = capture(1, 4, sequence)
                data['rows'][1]['cancel'] = True
                with (self.subTest(sequence=sequence), patch.object(replay, 'Navigation') as nav,
                      self.assertRaisesRegex(ValueError, 'sequence must increase at row 3')):
                    replay.replay(data, observations(1, 4, sequence), coverage=coverage)
                nav.assert_not_called()
                self.assertFalse(coverage.exists())

    def test_invalid_references_are_rejected_before_mapping(self):
        with TemporaryDirectory() as folder:
            coverage = Path(folder) / 'coverage.npz'
            for value in (True, float('nan'), float('inf'), 10**400):
                with (self.subTest(value=value), patch.object(replay, 'Navigation') as nav,
                      self.assertRaisesRegex(ValueError, 'finite number')):
                    replay.replay(capture(1), reference_mm=value, coverage=coverage)
                nav.assert_not_called()
                self.assertFalse(coverage.exists())

    def test_cli_rejects_duplicate_json_fields_and_nonfinite_references(self):
        with TemporaryDirectory() as folder:
            recording = Path(folder) / 'capture.json'
            readings = Path(folder) / 'observations.json'
            coverage = Path(folder) / 'coverage.npz'
            clean_capture = json.dumps(capture(1))
            clean_observations = json.dumps(observations(1))
            for recording_text, observation_text, extra_args, message in (
                    (clean_capture.replace('"sequence": 1', '"sequence": true, "sequence": 1'),
                     clean_observations, [], 'Duplicate JSON field'),
                    (clean_capture,
                     clean_observations.replace('"stopped": true', '"stopped": false, "stopped": true'),
                     [], 'Duplicate JSON field'),
                    (clean_capture, clean_observations, ['--reference-mm=nan'], 'finite number'),
                    (clean_capture, clean_observations, ['--reference-mm=inf'], 'finite number'),
                    (clean_capture, clean_observations, ['--reference-mm=true'], 'invalid float')):
                recording.write_text(recording_text)
                readings.write_text(observation_text)
                argv = ['replay', str(recording), '--observations', str(readings),
                        '--coverage', str(coverage), *extra_args]
                stderr = StringIO()
                with (self.subTest(message=message, extra_args=extra_args),
                      patch('sys.argv', argv), patch.object(replay, 'Navigation') as nav,
                      redirect_stderr(stderr), self.assertRaises(SystemExit) as error):
                    replay.main()
                self.assertEqual(error.exception.code, 2)
                self.assertIn(message, stderr.getvalue())
                nav.assert_not_called()
                self.assertFalse(coverage.exists())

    def test_ambiguous_raw_range_types_are_rejected_and_null_stays_unknown(self):
        for invalid in ('0.3', False, 10**400, float('inf'), float('nan')):
            data = capture(1)
            data['rows'][0]['sweep']['ranges'][48] = invalid
            with self.subTest(value_type=type(invalid)), self.assertRaisesRegex(ValueError, 'Invalid sweep ranges'):
                replay.replay(data)
        data = capture(1, 2)
        for item in data['rows']:
            item['sweep']['ranges'][48] = None
        report = replay.replay(data)
        self.assertEqual(report['first_issue'], dict(row=1, reason='incomplete'))
        self.assertEqual(report['missing_by_sector'], {48: 2})

    def test_malformed_tail_sweep_does_not_export_prior_coverage(self):
        data = capture(1, 2, 3)
        data['rows'][1]['cancel'] = True
        with TemporaryDirectory() as folder:
            coverage = Path(folder) / 'coverage.npz'
            for invalid in ('unknown', float('inf')):
                data['rows'][2]['sweep']['ranges'][48] = invalid
                with (self.subTest(invalid=invalid),
                      patch('argus_avoidance.v33.navigation.align', return_value=ZERO),
                      self.assertRaisesRegex(ValueError, 'Invalid sweep ranges at row 3')):
                    replay.replay(data, coverage=coverage)
                self.assertFalse(coverage.exists())


if __name__ == '__main__':
    unittest.main()
