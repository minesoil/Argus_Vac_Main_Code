"""Offline packet, pairing and timing checks for the HOLD-only observer."""

import http.client
import json
import math
import unittest
from unittest.mock import MagicMock, Mock, patch

from argus_avoidance.v33 import relative_observer as observer
from tests.test_point_observer import Time, point_reply


def packet(sequence, *, age_ms=65, front=7.5, points=None, missing=()):
    if points is None:
        points = []
        for angle in observer.BEARINGS:
            bearing = math.radians(front - angle)
            x, y = math.cos(bearing), math.sin(bearing)
            depth = min((1.1 if x > 0 else .7) / max(abs(x), 1e-12),
                        (1.7 if y > 0 else .9) / max(abs(y), 1e-12))
            points.extend(((angle, depth, 23), (angle + .1, depth + .08, 40)))
    points = [ray for ray in points if int(ray[0] // 5) not in missing] if missing else points
    return json.dumps(dict(sequence=sequence, front=front, age_ms=age_ms, points=points)).encode()


class RelativeObserverTests(unittest.TestCase):
    def observe(self, frames, *, clock=None, elapsed=0., cancelled=lambda: False, discard=lambda: None):
        clock = clock or Time()
        remaining = iter(frames)

        def fetch(deadline):
            self.assertGreater(deadline, clock())
            clock.advance(elapsed)
            frame = next(remaining)
            if isinstance(frame, BaseException):
                raise frame
            return frame

        result = observer.observe(fetch, attempts=len(frames), seconds=3., clock=clock,
                                  wait=clock.advance, cancelled=cancelled, discard=discard)
        self.assertEqual(result['status'], 'HOLD')
        self.assertIs(result['drive_enabled'], False)
        return result

    def test_real_matcher_uses_the_72_measured_minima_and_only_reports_aggregates(self):
        frames = [packet(1), packet(2), packet(3)]
        with patch.object(observer.relative, 'cloud', wraps=observer.relative.cloud) as cloud:
            result = self.observe(frames, elapsed=.01)
        self.assertEqual(result['counts'], {'attempts': 3, 'reference_frames': 1, 'matched_pairs': 2})
        self.assertEqual(result['max_receipt_latency_ms'], 10.)
        self.assertEqual(set(result), {'status', 'drive_enabled', 'termination', 'representation',
                                       'counts', 'max_receipt_latency_ms', 'max_alignment_latency_ms',
                                       'sweep_continuity'})
        ranges, angles, origin = cloud.call_args.args
        self.assertEqual(ranges, tuple(row[1] for row in json.loads(frames[0])['points'][::2]))
        self.assertEqual(angles, observer.BEARINGS)
        self.assertEqual(origin, (7.5, 0., 0.))
        self.assertEqual(len(ranges), 72)
        self.assertEqual(result['sweep_continuity']['longest_complete_run'], 3)

    def test_fresh_missing_scan_after_gap_counts_without_pairing_or_reconnecting(self):
        result = iter((packet(1), packet(3, missing=(48,)), packet(4, missing=(48,))))
        clock = Time()
        discard = Mock()
        with patch.object(observer.relative, 'align') as align:
            report = observer.observe(lambda _: next(result), attempts=3, seconds=1., clock=clock,
                                      wait=clock.advance, discard=discard)
        self.assertEqual(report['status'], 'HOLD')
        self.assertEqual(report['counts'], {'attempts': 3, 'missing_bins': 2,
                                            'reference_frames': 1, 'sequence_gap': 1})
        self.assertEqual(report['sweep_continuity'], {
            'complete_sweeps': 1, 'usable_sweeps': 1, 'incomplete_sweeps': 2, 'unobserved_sequences': 1,
            'longest_complete_run': 1, 'missing_by_sector': {48: 2},
            'longest_missing_run_by_sector': {48: 2},
        })
        align.assert_not_called()
        discard.assert_not_called()

    def test_all_at_limit_after_gap_is_complete_but_unusable(self):
        limit = [(angle, 12., 1) for angle in range(360)]
        discard = Mock()
        with patch.object(observer.relative, 'align') as align:
            result = self.observe([packet(1), packet(3, points=limit), packet(4)], discard=discard)
        self.assertEqual(result['counts'], {'all_at_limit': 1, 'attempts': 3,
                                            'reference_frames': 2, 'sequence_gap': 1})
        self.assertEqual(result['sweep_continuity']['complete_sweeps'], 3)
        self.assertEqual(result['sweep_continuity']['usable_sweeps'], 2)
        align.assert_not_called()
        discard.assert_not_called()

    def test_stale_and_malformed_high_sequences_do_not_poison_fresh_regression_check(self):
        frames = [packet(1), packet(999_999_999, age_ms=300), packet(888_888_888, points=[[]] * 100),
                  packet(3), packet(4), packet(3), packet(5)]
        with patch.object(observer.relative, 'align') as align:
            result = self.observe(frames)
        self.assertEqual(result['counts']['stale'], 1)
        self.assertEqual(result['counts']['bad_point'], 1)
        self.assertNotIn('sequence_gap', result['counts'])
        self.assertEqual(result['sweep_continuity']['unobserved_sequences'], 0)
        self.assertEqual(result['sweep_continuity']['complete_sweeps'], 3)
        self.assertEqual(result['termination'], 'sequence_regression')
        self.assertEqual(result['counts']['attempts'], 6)
        align.assert_not_called()

    def test_malformed_intervening_packet_explains_reset_without_seeding_reference(self):
        frames = [packet(1), packet(2, points=[[]] * 100), packet(3), packet(4)]
        with (patch.object(observer.relative, 'cloud', wraps=observer.relative.cloud) as cloud,
              patch.object(observer.relative, 'align') as align):
            result = self.observe(frames)
        self.assertEqual(cloud.call_count, 2)
        align.assert_not_called()
        self.assertEqual(result['counts'], {'attempts': 4, 'bad_point': 1,
                                            'continuity_reset': 1, 'reference_frames': 2})
        self.assertEqual(result['sweep_continuity']['unobserved_sequences'], 0)

    def test_overflowing_age_sequence_and_ray_values_are_malformed(self):
        rays = json.loads(packet(1))['points']
        frames = [packet(1, age_ms=2**63), packet(2**63), packet(1, points=[*rays, [2**63, 2., 1]]),
                  packet(1, points=[*rays, [0, 10.12345, 1]]).replace(b'10.12345', b'1e309')]
        with patch.object(observer.relative, 'cloud') as cloud:
            result = self.observe(frames)
        self.assertEqual(result['counts'], {'attempts': 4, 'bad_packet': 4})
        self.assertEqual(result['sweep_continuity']['unobserved_sequences'], 0)
        self.assertEqual(result['sweep_continuity']['complete_sweeps'], 0)
        cloud.assert_not_called()

    def test_reference_expiring_during_alignment_discards_the_match_and_pair(self):
        clock = Time()

        def align(*_):
            clock.advance(.025)
            return observer.relative.Match('matched', (1., 2., 3.))

        frames = [packet(1, age_ms=180), packet(2), packet(3)]
        with patch.object(observer.relative, 'align', side_effect=align) as match:
            result = self.observe(frames, clock=clock)
        self.assertEqual(match.call_count, 1)
        self.assertEqual(result['counts'], {'attempts': 3, 'reference_frames': 2, 'reference_expired': 1})
        self.assertEqual(result['max_alignment_latency_ms'], 25.)

    def test_real_matcher_reports_symmetric_geometry(self):
        points = [(angle, 3., 24) for angle in range(360)]
        result = self.observe([packet(1, points=points), packet(2, points=points)])
        self.assertEqual(result['counts']['alignment_rotational_alias'], 1)
        self.assertNotIn('matched_pairs', result['counts'])

    def test_silent_close_on_second_read_reconnects_next_poll_without_pairing(self):
        clock = Time()
        first, second = MagicMock(), MagicMock()
        first.getresponse.side_effect = [point_reply(packet(1)), http.client.RemoteDisconnected()]
        second.getresponse.return_value = point_reply(packet(2))
        watchdogs = [Mock(), Mock(), Mock()]
        feed = observer.feed
        with (patch.object(feed.http.client, 'HTTPSConnection', side_effect=[first, second]) as https,
              patch.object(feed.threading, 'Timer', side_effect=watchdogs),
              patch.object(feed.time, 'monotonic', clock),
              patch.object(observer.relative, 'align') as align,
              feed.PointsReader(object()) as reader):
            result = observer.observe(reader.read, attempts=3, seconds=1., clock=clock,
                                      wait=clock.advance, discard=reader.close)
            self.assertEqual(https.call_count, 2)
            align.assert_not_called()
        self.assertEqual(result['counts'], {'attempts': 3, 'network_failure': 1, 'reference_frames': 2})
        self.assertEqual(first.request.call_count, 2)
        second.request.assert_called_once()
        for connection in (first, second):
            connection.connect.assert_called_once_with()
            connection.close.assert_called_once_with()
        for watchdog in watchdogs:
            watchdog.cancel.assert_called_once_with()
            watchdog.join.assert_called_once_with()

    def test_expired_reference_and_stale_current_never_reach_alignment(self):
        for frames, reason in (
            ([packet(1, age_ms=200), packet(2)], 'reference_expired'),
            ([packet(1), packet(2, age_ms=300)], 'stale'),
        ):
            with self.subTest(reason=reason), patch.object(observer.relative, 'align') as align:
                result = self.observe(frames)
                self.assertEqual(result['counts'][reason], 1)
                align.assert_not_called()

    def test_rejections_clear_the_reference_and_regression_ends_the_run(self):
        frames = [packet(1), packet(1), packet(2), packet(4), packet(5),
                  packet(6, front=5.), packet(7), OSError('not for output'),
                  packet(8), packet(7), packet(9)]
        with patch.object(observer.relative, 'align') as align:
            result = self.observe(frames)
        self.assertEqual(result['termination'], 'sequence_regression')
        for reason in ('duplicate', 'sequence_gap', 'profile_changed', 'network_failure', 'sequence_regression'):
            self.assertEqual(result['counts'][reason], 1)
        self.assertEqual(result['counts']['attempts'], 10)
        self.assertNotIn('not for output', json.dumps(result))
        align.assert_not_called()

    def test_bad_rays_missing_bins_and_preview_schema_are_rejected(self):
        points = json.loads(packet(1))['points']
        preview = json.loads(packet(1))
        preview['source'] = 'sectors'
        frames = [
            packet(1, points=[*points, [0, .01, 4]]),
            packet(2, points=points[2:]),
            json.dumps(dict(preview, sequence=3)).encode(),
            packet(3, points=[(a, 12, q) for a, _, q in points]),
        ]
        with patch.object(observer.relative, 'cloud') as cloud:
            result = self.observe(frames)
        for reason in ('bad_point', 'missing_bins', 'bad_packet', 'all_at_limit'):
            self.assertEqual(result['counts'][reason], 1)
        self.assertNotIn('missing', result)
        cloud.assert_not_called()

    def test_cancellation_during_alignment_and_match_failure_do_not_keep_a_pair(self):
        interrupted = False

        def align(*_):
            nonlocal interrupted
            interrupted = True
            return observer.relative.Match('matched', (1., 2., 3.))

        frames = [packet(1), packet(2), packet(3)]
        with patch.object(observer.relative, 'align', side_effect=align):
            result = self.observe(frames, cancelled=lambda: interrupted)
        self.assertEqual(result['termination'], 'cancelled')
        self.assertEqual(result['counts'], {'attempts': 2, 'reference_frames': 1, 'cancelled': 1})

        with patch.object(observer.relative, 'align', return_value=observer.relative.Match('low_overlap')) as match:
            result = self.observe(frames)
        self.assertEqual(result['counts']['alignment_low_overlap'], 1)
        self.assertEqual(result['counts']['reference_frames'], 2)
        self.assertEqual(match.call_count, 1)

    def test_cancellation_after_fetch_does_not_decode(self):
        with patch.object(observer.feed, 'decode_packet') as decode:
            clock = Time()
            result = self.observe([packet(1)], clock=clock, elapsed=.01, cancelled=lambda: clock() > 0)
        self.assertEqual(result['termination'], 'cancelled')
        self.assertEqual(result['counts'], {'attempts': 1, 'cancelled': 1})
        decode.assert_not_called()


if __name__ == '__main__':
    unittest.main()
