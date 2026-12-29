"""Exercise stopped pair diagnostics through the combined report entry point."""

from contextlib import nullcontext
import json
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from argus_avoidance.v33 import onboard_check as check


READY = 12345.
RAW_ORIGIN = 67890.
SCAN_SEQUENCE = 987654
CAMERA_ID = (123, 'a' * 32)


def attempt(status, flow=None, frame=None):
    return dict(status=status, flow=flow, frame=frame, luma=41., contrast=90.,
                image='private image payload')


def observed(ms, flow='tracked', bounds=None):
    earliest, latest = (ms - 1, ms + 1) if bounds is None else bounds
    reason = 'reference' if flow in ('initial', 'gap') else flow
    return attempt('observed', flow, dict(
        grab=RAW_ORIGIN + ms / 1000, earliest=READY + earliest / 1000,
        latest=READY + latest / 1000, reason=reason,
        dx_px=2. if flow == 'tracked' else None,
        dy_px=3. if flow == 'tracked' else None,
    ))


def pair(first, second, reason, possible, definite=None):
    return dict(frames=[first, second], tracking_reason=reason,
                possible_scans=possible, definite_scan=definite)


class PairDiagnosticsTests(unittest.TestCase):
    def run_report(self, rows, *, termination='window_closed', lidar_reason='stationary_observations',
                   same_stopped_session=True, identities=(CAMERA_ID, CAMERA_ID),
                   cancelled=lambda: False):
        scan_count = check.stationary_shadow.SWEEP_ATTEMPTS
        camera = SimpleNamespace(rows=rows, ready_at=READY, deadline=READY + 3.,
                                 termination=termination)

        def collect(path, pose, read_cache, stop, *, manual_cert, observation_scope):
            with observation_scope() as window:
                for index in range(scan_count):
                    window(SCAN_SEQUENCE + index, READY + index / 10, READY + (index + 1) / 10)
            return dict(reason=lidar_reason, termination='acquisition_limit',
                        same_stopped_session=same_stopped_session,
                        counts={'accepted_observations': scan_count}, raw_scan='private scan payload')

        with (patch.object(check.stationary_shadow, 'read_pose', return_value=(0, 0, 0)),
              patch.object(check.stationary_shadow, 'run_manual_socket', side_effect=collect),
              patch.object(check, 'camera_service_identity', side_effect=identities),
              patch.object(check, 'open_camera', return_value=nullcontext(camera)),
              patch.object(check.time, 'monotonic', return_value=READY)):
            report = check.run('private profile path', manual_socket='private socket path',
                               manual_cert='private certificate path', cancelled=cancelled)

        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        if report['overlap'] is not None:
            self.assertEqual(report['overlap']['status'], 'HOLD')
            self.assertIs(report['overlap']['drive_enabled'], False)
            self.assertIs(report['overlap']['rest_verified'], False)
        return report

    def overlap_details(self, report, *, covered, proven, ambiguous=0, unmatched=0):
        overlap = report['overlap']
        diagnostics = overlap['pair_diagnostics']
        counts = overlap['counts']
        self.assertEqual(counts['proven_sweeps'], covered)
        self.assertEqual(counts['proven_pairs'], proven)
        self.assertEqual(counts['ambiguous_pairs'], ambiguous)
        self.assertEqual(counts['unmatched_pairs'], unmatched)
        tracked = sum(row['tracking_reason'] == 'tracked' for row in diagnostics['consecutive_pairs'])
        self.assertEqual(tracked, counts['pairs'])
        self.assertEqual(tracked, proven + ambiguous + unmatched)
        return diagnostics

    def test_rejection_and_recovery_in_one_scan_earn_one_scan(self):
        report = self.run_report([observed(10, 'initial'), observed(30, 'clustered'),
                                  observed(50, 'reference'), observed(70)])
        details = self.overlap_details(report, covered=1, proven=1)
        self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'clustered', [1], 1),
                                                        pair(2, 3, 'reference', [1], 1),
                                                        pair(3, 4, 'tracked', [1], 1)])
        expected = [dict(attempt=index, status='observed', flow=flow, frame=index,
                         effective_reason=flow, bounds_ms=[ms - 1, ms + 1])
                    for index, (ms, flow) in enumerate(
                        [(10, 'initial'), (30, 'clustered'), (50, 'reference'), (70, 'tracked')], 1)]
        self.assertEqual(details['attempts'], expected)
        self.assertEqual(details['scans'], [dict(scan=index, bounds_ms=[100 * (index - 1), 100 * index])
                                            for index in range(1, check.stationary_shadow.SWEEP_ATTEMPTS + 1)])
        self.assertEqual(report['reason'], 'partial_camera_observations')
        encoded = json.dumps(report, allow_nan=False)
        self.assertNotIn('private ', encoded)
        for raw in (str(int(READY)), str(int(RAW_ORIGIN)), str(SCAN_SEQUENCE), CAMERA_ID[1]):
            self.assertNotIn(raw, json.dumps(details))

    def test_split_pair_stays_unmatched_at_shared_boundary(self):
        report = self.run_report([observed(80, 'reference'), observed(100, bounds=(100, 100))])
        details = self.overlap_details(report, covered=0, proven=0, unmatched=1)
        self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'tracked', [])])
        self.assertEqual(report['reason'], 'overlap_unproven')

    def test_display_rounding_never_decides_which_scan_contains_a_pair(self):
        # All three upper bounds print as 100.000 ms. Only the first is inside.
        for upper, definite in ((99.9999, 1), (100., None), (100.0001, None)):
            with self.subTest(upper=upper):
                report = self.run_report([observed(70, 'initial'), observed(98, bounds=(97, upper))])
                proven = int(definite is not None)
                details = self.overlap_details(report, covered=proven, proven=proven,
                                               ambiguous=1-proven)
                self.assertEqual(details['attempts'][1]['bounds_ms'], [97., 100.])
                self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'tracked', [1], definite)])

    def test_touching_the_same_scan_does_not_guarantee_strict_order(self):
        # Both ranges touch scan 2 at 100 ms, but the second cannot come later there.
        report = self.run_report([observed(80, 'initial', (79, 100)),
                                  observed(99, bounds=(98, 100))])
        details = self.overlap_details(report, covered=0, proven=0, ambiguous=1)
        self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'tracked', [1])])

    def test_raw_gap_breaks_chain_until_new_reference(self):
        report = self.run_report([observed(10, 'reference'), observed(75), observed(85),
                                  observed(150, 'gap'), observed(170)])
        details = self.overlap_details(report, covered=1, proven=1)
        self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'raw_gap', [1], 1),
                                                        pair(2, 3, 'without_reference', [1], 1),
                                                        pair(3, 4, 'gap', []),
                                                        pair(4, 5, 'tracked', [2], 2)])
        self.assertEqual(report['overlap']['counts']['raw_gap_breaks'], 1)

    def test_duplicate_poll_keeps_adjacency_but_frozen_frame_breaks_track(self):
        report = self.run_report([observed(10, 'reference'), attempt('duplicate_poll'),
                                  observed(30), observed(50, 'possible_freeze'),
                                  observed(70, 'reference'), observed(90)])
        details = self.overlap_details(report, covered=1, proven=2)
        self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'tracked', [1], 1),
                                                        pair(2, 3, 'possible_freeze', [1], 1),
                                                        pair(3, 4, 'reference', [1], 1),
                                                        pair(4, 5, 'tracked', [1], 1)])
        self.assertEqual(details['attempts'][1], dict(attempt=2, status='duplicate_poll', flow=None))
        self.assertEqual(details['attempts'][3]['frame'], 3)

    def test_unbounded_attempt_breaks_adjacency_and_cannot_earn_coverage(self):
        for status, flow in [('unbracketed', 'tracked'), ('invalid_capture', None)]:
            with self.subTest(status=status):
                report = self.run_report([observed(10, 'reference'), attempt(status, flow), observed(50)])
                details = self.overlap_details(report, covered=0, proven=0)
                self.assertEqual(details['attempts'][1], dict(attempt=2, status=status, flow=flow))
                self.assertEqual(details['attempts'][2],
                                 dict(attempt=3, status='observed', flow='tracked', frame=2,
                                      effective_reason='unpaired_after_capture_error', bounds_ms=[49, 51]))
                self.assertEqual(details['consecutive_pairs'], [])
                self.assertEqual(report['reason'], 'overlap_unproven')

    def test_one_uncertain_pair_can_be_possible_in_two_scans(self):
        report = self.run_report([observed(60, 'reference', (60, 110)), observed(80, bounds=(80, 130))])
        details = self.overlap_details(report, covered=0, proven=0, ambiguous=1)
        self.assertEqual(details['consecutive_pairs'], [pair(1, 2, 'tracked', [1, 2])])
        self.assertEqual(report['overlap']['counts']['ambiguous_sweeps'], 2)

    def test_unverified_windows_publish_no_pair_diagnostics(self):
        good = [observed(10, 'reference'), observed(30)]
        cases = [
            ('camera_timing_unverified', good + [attempt('watchdog_unavailable')], {}),
            ('camera_stop_timeout', good, {'termination': 'stop_timeout'}),
            ('controller_session_changed', good, {'lidar_reason': 'controller_session_changed',
                                                  'same_stopped_session': False}),
            ('controller_stop_unverified', good, {'same_stopped_session': False}),
            ('camera_service_changed', good, {'identities': (CAMERA_ID, (123, 'b' * 32))}),
        ]
        for reason, rows, settings in cases:
            with self.subTest(reason=reason):
                report = self.run_report(rows, **settings)
                self.assertEqual(report['reason'], reason)
                self.assertIsNone(report['overlap'])
                self.assertNotIn('pair_diagnostics', json.dumps(report))

    def test_cancellation_drops_computed_pairs(self):
        cancelled = Event()
        compare = check.overlap.compare

        def cancel_after_compare(*args, **kwargs):
            result = compare(*args, **kwargs)
            cancelled.set()
            return result

        with patch.object(check.overlap, 'compare', side_effect=cancel_after_compare) as comparison:
            report = self.run_report([observed(10, 'reference'), observed(30)], cancelled=cancelled.is_set)
        comparison.assert_called_once()
        self.assertEqual(report['reason'], 'cancelled')
        self.assertIs(report['lidar']['same_stopped_session'], False)
        self.assertIsNone(report['overlap'])
        self.assertNotIn('pair_diagnostics', json.dumps(report))
