"""Offline tests for the fixed-endpoint, motor-disabled point observer."""

import ast
import importlib
import json
from pathlib import Path
import unittest
from unittest.mock import MagicMock, Mock, patch

from argus_avoidance.v33 import point_observer as observer


def packet(sequence, age_ms=75, extra_point=None, missing=(), range_m=3.):
    points = [(angle, range_m, 1) for angle in range(360) if angle // 5 not in missing]
    if extra_point is not None:
        points.append(extra_point)
    return json.dumps(dict(sequence=sequence, age_ms=age_ms, front=7.5, points=points)).encode()


def point_reply(body):
    reply = MagicMock(status=200)
    reply.__enter__.return_value = reply
    reply.getheaders.return_value = [('Content-Type', 'application/json'),
                                     ('Content-Length', str(len(body)))]
    reply.read.return_value = body
    return reply


class Time:
    def __init__(self):
        self.now = 0.

    def __call__(self):
        return self.now

    def advance(self, seconds):
        self.now += seconds


class ObserverTests(unittest.TestCase):
    def run_frames(self, frames, *, elapsed=0., cancelled=lambda: False, clock=None, discard=lambda: None):
        clock = clock or Time()
        source = iter(frames)

        def fetch(deadline):
            self.assertGreater(deadline, clock())
            clock.advance(elapsed)
            frame = next(source)
            if isinstance(frame, Exception):
                raise frame
            return frame

        result = observer.observe(fetch, attempts=len(frames), seconds=3.,
                                  clock=clock, wait=clock.advance, cancelled=cancelled, discard=discard)
        self.assertEqual(result['status'], 'HOLD')
        self.assertIs(result['drive_enabled'], False)
        self.assertEqual(set(result), {'status', 'drive_enabled', 'termination', 'counts',
                                       'max_agreed_or_classified_age_upper_ms',
                                       'max_receipt_latency_ms', 'max_processing_latency_ms',
                                       'sweep_continuity', 'heading_sensitivity'})
        return result

    def test_heading_reasons_count_only_eligible_complete_classifications(self):
        result = self.run_frames([
            packet(1), packet(2, extra_point=(145, .217, 2)),
            packet(3, extra_point=(110, .25, 3)), packet(4, extra_point=(0, .55, 3)),
            packet(5, age_ms=300, extra_point=(110, .25, 3)),
            packet(6, extra_point=(0, .01, 3)), b'{invalid JSON', packet(7, missing=(48,)),
            packet(8, range_m=12.), packet(10, extra_point=(110, .25, 3)),
        ])
        self.assertEqual(result['counts']['sensitive'], 2)
        self.assertEqual(result['counts']['blocked'], 1)
        self.assertNotIn('historical_opportunities', result['counts'])
        self.assertEqual(result['heading_sensitivity'], {
            'compared': 4, 'patterns': {'individual_headings': 1, 'interval_only': 1},
            'changing_gates': {'reserve_end': 1, 'swept_gap': 1},
            'labels': {
                '-5.74': {'body_or_margin_conflict': 1, 'ordinary_forward_candidate': 1},
                '0.0': {'straight_escape_candidate': 1, 'ordinary_forward_candidate': 1},
                '7.5': {'straight_escape_candidate': 1, 'ordinary_forward_candidate': 1},
                'interval': {'body_or_margin_conflict': 1, 'no_exit_reserve': 1},
            },
        })

    def test_sensitive_classification_expiring_or_cancelled_in_processing_is_not_counted(self):
        compare = observer.Replay.compare
        body = packet(1, age_ms=299, extra_point=(110, .25, 3))
        for interrupt in (False, True):
            clock = Time()
            cancellation = False

            def finish_after_veto(replay, frame, elapsed):
                nonlocal cancellation
                result = compare(replay, frame, elapsed)
                if interrupt:
                    cancellation = True
                else:
                    clock.advance(.001)
                return result

            with (self.subTest(interrupt=interrupt),
                  patch.object(observer.Replay, 'compare', finish_after_veto)):
                result = self.run_frames([body], clock=clock, cancelled=lambda: cancellation)
            self.assertEqual(result['heading_sensitivity'],
                             {'compared': 0, 'patterns': {}, 'labels': {}, 'changing_gates': {}})
            self.assertEqual(result['counts'], {'attempts': 1, 'cancelled' if interrupt else 'stale': 1})

    def test_cancellation_after_inspect_discards_comparison_and_opportunity_credit(self):
        inspect = observer.Observer.inspect
        for extra_point in ((110, .25, 3), None):
            cancellation = False

            def inspect_then_cancel(instance, body, *args):
                nonlocal cancellation
                outcome = inspect(instance, body, *args)
                if json.loads(body)['sequence'] == 3:
                    self.assertEqual(outcome, 'sensitive' if extra_point else 'agreed')
                    cancellation = True
                return outcome

            with (self.subTest(extra_point=extra_point),
                  patch.object(observer.Observer, 'inspect', inspect_then_cancel)):
                result = self.run_frames([packet(1), packet(2), packet(3, extra_point=extra_point)],
                                         cancelled=lambda: cancellation)
            self.assertEqual(result['termination'], 'cancelled')
            self.assertEqual(result['counts'], {'attempts': 3, 'agreed_frames': 2, 'cancelled': 1})
            self.assertEqual(result['heading_sensitivity'],
                             {'compared': 2, 'patterns': {}, 'labels': {}, 'changing_gates': {}})

    def test_one_sensitive_comparison_can_have_two_gate_changes(self):
        frame = json.loads(packet(1, extra_point=(110, .25, 3)))
        frame['points'].append((0, .55, 3))
        body = json.dumps(frame).encode()
        result = self.run_frames([body])
        self.assertEqual(result['counts'], {'attempts': 1, 'sensitive': 1})
        breakdown = result['heading_sensitivity']
        self.assertEqual(breakdown['compared'], 1)
        self.assertEqual(breakdown['patterns'], {'individual_headings': 1})
        self.assertEqual(breakdown['changing_gates'], {'swept_gap': 1, 'reserve_end': 1})
        self.assertEqual(breakdown['labels']['interval'], {'body_or_margin_conflict': 1})

        inspect = observer.Observer.inspect
        cancelled = False

        def inspect_then_cancel(instance, *args):
            nonlocal cancelled
            status = inspect(instance, *args)
            self.assertEqual(status, 'sensitive')
            cancelled = True
            return status

        with patch.object(observer.Observer, 'inspect', inspect_then_cancel):
            result = self.run_frames([body], cancelled=lambda: cancelled)
        self.assertEqual(result['termination'], 'cancelled')
        self.assertEqual(result['counts'], {'attempts': 1, 'cancelled': 1})
        self.assertEqual(result['heading_sensitivity'],
                         {'compared': 0, 'patterns': {}, 'labels': {}, 'changing_gates': {}})

    def test_sector_dropout_and_gap_are_independent_of_bad_packets_and_routes(self):
        discard = Mock()
        result = self.run_frames([packet(1), packet(3, missing=(48,)), packet(4, missing=(48, 67)),
                                  packet(5, extra_point=(0, .01, 1), missing=(48,)),
                                  packet(6, missing=(48,)), packet(7, extra_point=(110, .25, 3))],
                                 discard=discard)
        self.assertEqual(result['counts']['sequence_gap'], 1)
        self.assertEqual(result['counts']['missing_bins'], 3)
        self.assertEqual(result['counts']['bad_packet'], 1)
        self.assertEqual(result['counts']['sensitive'], 1)
        self.assertEqual(result['sweep_continuity'], {
            'complete_sweeps': 2, 'usable_sweeps': 2, 'incomplete_sweeps': 3, 'unobserved_sequences': 1,
            'longest_complete_run': 1, 'missing_by_sector': {48: 3, 67: 1},
            'longest_missing_run_by_sector': {48: 2, 67: 1},
        })
        discard.assert_called_once_with()

    def test_duplicate_stale_and_transport_failure_break_dropout_runs(self):
        result = self.run_frames([packet(1, missing=(67,)), packet(1, missing=(67,)),
                                  packet(2, missing=(67,)), packet(3, age_ms=300, missing=(67,)),
                                  packet(4, missing=(67,)), TimeoutError(), packet(5, missing=(67,))])
        self.assertEqual(result['sweep_continuity']['missing_by_sector'], {67: 4})
        self.assertEqual(result['sweep_continuity']['longest_missing_run_by_sector'], {67: 1})

    def test_all_at_limit_after_gap_is_complete_but_unusable_and_skips_replay(self):
        replay = observer.Replay.compare
        discard = Mock()
        with patch.object(observer.Replay, 'compare', autospec=True, side_effect=replay) as compare:
            result = self.run_frames([packet(1), packet(3, range_m=12.), packet(4)], discard=discard)
        self.assertEqual([call.args[1]['sequence'] for call in compare.call_args_list], [1, 4])
        self.assertEqual(result['counts']['all_at_limit'], 1)
        self.assertEqual(result['counts']['sequence_gap'], 1)
        self.assertNotIn('bad_packet', result['counts'])
        self.assertEqual(result['sweep_continuity']['complete_sweeps'], 3)
        self.assertEqual(result['sweep_continuity']['usable_sweeps'], 2)
        discard.assert_not_called()

    def test_unverified_high_sequences_do_not_create_large_gaps_or_false_regressions(self):
        frames = [packet(1), packet(999_999_999, age_ms=300),
                  packet(888_888_888, extra_point=(0, .01, 4)), packet(3), packet(4), packet(3)]
        result = self.run_frames(frames)
        self.assertEqual(result['counts']['stale'], 1)
        self.assertEqual(result['counts']['bad_packet'], 1)
        self.assertNotIn('sequence_gap', result['counts'])
        self.assertEqual(result['sweep_continuity']['unobserved_sequences'], 0)
        self.assertEqual(result['sweep_continuity']['complete_sweeps'], 3)
        self.assertEqual(result['termination'], 'sequence_regression')

    def test_malformed_intervening_packet_explains_reset_without_counting_a_gap(self):
        compare = observer.Replay.compare
        with patch.object(observer.Replay, 'compare', autospec=True, side_effect=compare) as replay:
            result = self.run_frames([packet(1), packet(2, extra_point=(0, .01, 1)),
                                      packet(3), packet(4)])
        self.assertEqual([call.args[1]['sequence'] for call in replay.call_args_list], [1, 2, 4])
        self.assertEqual(result['counts'], {'attempts': 4, 'agreed_frames': 2,
                                            'bad_packet': 1, 'continuity_reset': 1})
        self.assertEqual(result['sweep_continuity']['unobserved_sequences'], 0)

    def test_overflowing_age_sequence_and_ray_values_are_malformed(self):
        frames = [packet(1, age_ms=2**63), packet(2**63), packet(1, extra_point=(2**63, 2., 1)),
                  packet(1, extra_point=(0, 10.12345, 1)).replace(b'10.12345', b'1e309')]
        result = self.run_frames(frames)
        self.assertEqual(result['counts'], {'attempts': 4, 'bad_packet': 4})
        self.assertEqual(result['sweep_continuity']['unobserved_sequences'], 0)
        self.assertEqual(result['sweep_continuity']['complete_sweeps'], 0)

    def test_unique_agreed_frames_create_one_historical_opportunity(self):
        result = self.run_frames([packet(n) for n in (1, 2, 3, 4)], elapsed=.020)
        self.assertEqual(result['counts'], {'agreed_frames': 4, 'attempts': 4,
                                            'historical_opportunities': 1})
        self.assertEqual(result['max_receipt_latency_ms'], 20.)
        self.assertEqual(result['max_agreed_or_classified_age_upper_ms'], 95.5)

    def test_only_adjacent_evidence_must_overlap(self):
        result = self.run_frames([packet(n, age_ms=170) for n in (1, 2, 3)])
        self.assertEqual(result['counts']['historical_opportunities'], 1)

    def test_expiry_at_next_decision_resets_and_valid_packet_seeds(self):
        real = observer.Replay.compare
        clock = Time()

        def compare(replay, frame, latency):
            result = real(replay, frame, latency)
            if frame['sequence'] == 2:
                clock.now = .1005
            return result

        frames = [packet(1, age_ms=199), packet(2), packet(3)]
        with patch.object(observer.Replay, 'compare', compare):
            result = self.run_frames(frames, clock=clock)
        self.assertEqual(result['counts']['agreed_frames'], 3)
        self.assertNotIn('historical_opportunities', result['counts'])
        with patch.object(observer.Replay, 'compare', compare):
            clock.now = 0.
            result = self.run_frames([*frames, packet(4)], clock=clock)
        self.assertEqual(result['counts']['historical_opportunities'], 1)

    def test_duplicate_and_skipped_sequence_clear_the_streak(self):
        duplicate = self.run_frames([packet(n) for n in (1, 2, 2, 3, 4)])
        self.assertEqual(duplicate['counts']['duplicate'], 1)
        self.assertNotIn('historical_opportunities', duplicate['counts'])
        gap = self.run_frames([packet(n) for n in (1, 2, 4, 5, 6)])
        self.assertEqual(gap['counts']['sequence_gap'], 1)
        self.assertNotIn('historical_opportunities', gap['counts'])

    def test_sequence_regression_latches_the_run(self):
        result = self.run_frames([packet(n) for n in (1, 2, 1, 3, 4, 5)])
        self.assertEqual(result['termination'], 'sequence_regression')
        self.assertEqual(result['counts']['attempts'], 3)
        self.assertNotIn('historical_opportunities', result['counts'])

    def test_age_at_receipt_equality_and_post_processing_staleness_are_vetoed(self):
        result = self.run_frames([packet(1, age_ms=299)], elapsed=.0005)
        self.assertEqual(result['counts']['stale'], 1)

        clock = Time()
        real = observer.Replay.compare

        def compare(replay, frame, latency):
            result = real(replay, frame, latency)
            if frame['sequence'] == 3:
                clock.advance(.025)
            return result

        frames = [packet(1), packet(2), packet(3, age_ms=280), packet(4), packet(5)]
        with patch.object(observer.Replay, 'compare', compare):
            result = self.run_frames(frames, clock=clock)
        self.assertEqual(result['counts']['stale'], 1)
        self.assertNotIn('historical_opportunities', result['counts'])
        self.assertEqual(result['max_processing_latency_ms'], 25.)

    def test_absolute_expiry_at_nonzero_clock_origin_is_exclusive(self):
        for expire_at_receipt in (True, False):
            with self.subTest(expire_at_receipt=expire_at_receipt):
                scan = observer.Observer()
                received = 1.0005 if expire_at_receipt else 1.
                status = scan.inspect(packet(1, age_ms=299), 1., received, 1.26,
                                      lambda: 1.0005, lambda: False)
                self.assertEqual(status, 'stale')
                self.assertNotIn('agreed_frames', scan.counts)

    def test_failed_acquisition_malformed_and_sensitive_frames_clear_consensus(self):
        failures = (
            (OSError('private failure detail'), 'network_failure'),
            (b'{"sequence":2,"sequence":3}', 'bad_packet'),
            (packet(3, extra_point=(110, .25, 3)), 'sensitive'),
        )
        for frame, expected in failures:
            with self.subTest(expected=expected):
                result = self.run_frames([packet(1), packet(2), frame, packet(3), packet(4)])
                self.assertEqual(result['counts'][expected], 1)
                self.assertNotIn('historical_opportunities', result['counts'])
                self.assertNotIn('private failure detail', str(result))

    def test_cancellation_after_classification_prevents_opportunity_credit(self):
        real = observer.Replay.compare
        cancelled = False

        def compare(replay, frame, latency):
            nonlocal cancelled
            result = real(replay, frame, latency)
            cancelled = frame['sequence'] == 3
            return result

        with patch.object(observer.Replay, 'compare', compare):
            result = self.run_frames([packet(n) for n in (1, 2, 3, 4)],
                                     cancelled=lambda: cancelled)
        self.assertEqual(result['termination'], 'cancelled')
        self.assertEqual(result['counts']['attempts'], 3)
        self.assertNotIn('historical_opportunities', result['counts'])

    def test_cancellation_during_final_request_takes_precedence_over_error(self):
        for error in (TimeoutError, ValueError, observer.http.client.HTTPException):
            with self.subTest(error=error):
                clock = Time()
                cancelled = False

                def fetch(_):
                    nonlocal cancelled
                    cancelled = True
                    raise error

                result = observer.observe(fetch, attempts=1, seconds=3., clock=clock,
                                          wait=clock.advance, cancelled=lambda: cancelled)
                self.assertEqual(result['termination'], 'cancelled')
                self.assertEqual(result['counts'], {'attempts': 1, 'cancelled': 1})

    def test_runtime_limit_takes_priority_when_last_request_uses_the_budget(self):
        clock = Time()
        starts = []

        def fetch(deadline):
            starts.append(clock())
            if len(starts) == 2:
                clock.now = deadline
            return packet(len(starts))

        result = observer.observe(fetch, attempts=2, seconds=.2, clock=clock, wait=clock.advance)
        self.assertEqual(starts, [0., .1])
        self.assertEqual(result['termination'], 'time_limit')
        self.assertEqual(result['counts']['stale'], 1)

    def test_slow_requests_do_not_trigger_catch_up_polls(self):
        clock = Time()
        starts = []

        def fetch(_):
            starts.append(clock())
            clock.advance(.13 if len(starts) == 1 else .01)
            return packet(len(starts))

        observer.observe(fetch, attempts=3, seconds=1., clock=clock, wait=clock.advance)
        self.assertEqual(starts, [0., .13, .23])

    def test_nonfinite_and_oversized_json_numbers_are_rejected(self):
        for value in (b'NaN', b'Infinity', b'1e10000', b'9' * 100):
            with self.subTest(value=value), self.assertRaises(ValueError):
                observer.decode_packet(b'{"sequence":' + value + b'}')

    def test_negative_elapsed_never_counts_at_receipt_or_after_processing(self):
        result = self.run_frames([packet(1)], elapsed=-.001)
        self.assertEqual(result['counts'], {'attempts': 1, 'invalid_clock': 1})
        real = observer.Replay.compare
        clock = Time()

        def compare(replay, frame, latency):
            result = real(replay, frame, latency)
            clock.advance(-.001)
            return result

        with patch.object(observer.Replay, 'compare', compare):
            result = self.run_frames([packet(1)], clock=clock)
        self.assertEqual(result['counts'], {'attempts': 1, 'invalid_clock': 1})

    def test_https_uses_only_fixed_get_and_closes(self):
        context = object()
        connection = MagicMock()
        response = Mock(status=200)
        response.getheaders.return_value = [('Content-Type', 'application/json'),
                                            ('Content-Length', '2')]
        response.read.return_value = b'{}'
        connection.getresponse.return_value.__enter__.return_value = response
        with (patch.object(observer.http.client, 'HTTPSConnection', return_value=connection) as https,
              patch.object(observer.threading, 'Timer') as timer,
              patch.object(observer.time, 'monotonic', return_value=1.)):
            self.assertEqual(observer.fetch_points(context, 1.2), b'{}')
        self.assertEqual(https.call_args.args, ('10.42.0.1', 8833))
        self.assertIs(https.call_args.kwargs['context'], context)
        connection.request.assert_called_once_with('GET', '/points', headers={'X-Argus-Direct': '1'})
        connection.close.assert_called_once_with()
        timer.return_value.cancel.assert_called_once_with()
        response.read.assert_called_once_with(2)

    def test_point_reader_reuses_connection_with_a_new_timeout_and_watchdog(self):
        clock = Time()
        context = object()
        connection = MagicMock()
        connection.getresponse.side_effect = [point_reply(packet(1)), point_reply(packet(2))]
        watchdogs = [Mock(), Mock()]
        with (patch.object(observer.http.client, 'HTTPSConnection', return_value=connection) as https,
              patch.object(observer.threading, 'Timer', side_effect=watchdogs) as timer,
              patch.object(observer.time, 'monotonic', clock), observer.PointsReader(context) as reader):
            self.assertEqual(reader.read(.20), packet(1))
            clock.advance(.10)
            self.assertEqual(reader.read(.35), packet(2))
            connection.close.assert_not_called()
        https.assert_called_once_with('10.42.0.1', 8833, context=context, timeout=.10)
        connection.connect.assert_called_once_with()
        connection.close.assert_called_once_with()
        self.assertEqual(connection.request.call_count, 2)
        for call, expected in zip(timer.call_args_list, (.20, .25), strict=True):
            self.assertAlmostEqual(call.args[0], expected)
            self.assertEqual(call.args[1:], (observer.interrupt_socket, (connection.sock,)))
        for watchdog in watchdogs:
            watchdog.start.assert_called_once_with()
            watchdog.cancel.assert_called_once_with()
            watchdog.join.assert_called_once_with()

    def test_point_reader_discards_a_body_finishing_at_the_deadline(self):
        clock = Time()
        connection = MagicMock()
        reply = point_reply(packet(1))

        def late_read(_):
            clock.advance(.20)
            return packet(1)

        reply.read.side_effect = late_read
        connection.getresponse.return_value = reply
        with (patch.object(observer.http.client, 'HTTPSConnection', return_value=connection),
              patch.object(observer.threading, 'Timer') as watchdog,
              patch.object(observer.time, 'monotonic', clock), observer.PointsReader(object()) as reader):
            with self.assertRaises(TimeoutError):
                reader.read(.20)
            connection.close.assert_called_once_with()
        watchdog.return_value.cancel.assert_called_once_with()
        watchdog.return_value.join.assert_called_once_with()

    def test_invalid_packet_discards_point_transport(self):
        discard = Mock()
        result = observer.observe(lambda _: b'{bad JSON', attempts=1, seconds=1., discard=discard)
        self.assertEqual(result['counts'], {'attempts': 1, 'bad_packet': 1})
        discard.assert_called_once_with()

    def test_cancellation_during_last_decode_closes_reader_and_reports_hold(self):
        connection = MagicMock()
        connection.getresponse.return_value = point_reply(packet(1))
        cancelled = False

        def fail_decode(_):
            nonlocal cancelled
            cancelled = True
            raise ValueError('invalid packet')

        with (patch.object(observer.http.client, 'HTTPSConnection', return_value=connection),
              patch.object(observer.threading, 'Timer'),
              patch.object(observer, 'decode_packet', side_effect=fail_decode),
              observer.PointsReader(object()) as reader):
            result = observer.observe(reader.read, attempts=1, seconds=1., cancelled=lambda: cancelled,
                                      discard=reader.close)
        connection.close.assert_called_once_with()
        self.assertEqual(result['status'], 'HOLD')
        self.assertIs(result['drive_enabled'], False)
        self.assertEqual(result['termination'], 'cancelled')
        self.assertEqual(result['counts'], {'attempts': 1, 'cancelled': 1})

    def test_watchdog_start_failure_closes_before_sending_request(self):
        for cancel_on_failure in (False, True):
            with self.subTest(cancel_on_failure=cancel_on_failure):
                connection = MagicMock()
                cancelled = False

                def fail_start():
                    nonlocal cancelled
                    cancelled = cancel_on_failure
                    raise RuntimeError('private watchdog failure')

                with (patch.object(observer.http.client, 'HTTPSConnection', return_value=connection),
                      patch.object(observer.threading, 'Timer') as timer):
                    timer.return_value.start.side_effect = fail_start
                    result = observer.observe(lambda end: observer.fetch_points(object(), end),
                                              attempts=1, seconds=1., cancelled=lambda: cancelled)
                expected = 'cancelled' if cancel_on_failure else 'watchdog_unavailable'
                self.assertEqual(result['termination'], expected)
                self.assertEqual(result['counts'], {'attempts': 1, expected: 1})
                self.assertEqual(result['status'], 'HOLD')
                connection.request.assert_not_called()
                connection.close.assert_called_once_with()

    def test_response_denies_redirect_duplicate_length_and_oversize(self):
        headers = [('Content-Type', 'application/json'), ('Content-Length', '2')]
        examples = ((302, headers), (200, headers + [('Content-Length', '2')]),
                    (200, [('Content-Type', 'application/json'), ('Content-Length', '262145')]))
        for status, supplied in examples:
            with self.subTest(status=status, supplied=supplied):
                reply = Mock(status=status)
                reply.getheaders.return_value = supplied
                with self.assertRaises(ValueError):
                    observer.response_body(reply)
                reply.read.assert_not_called()

    def test_project_import_graph_is_read_only_geometry_and_stdlib(self):
        allowed_project = {
            'argus_avoidance.v33.point_observer', 'argus_avoidance.heading_replay',
            'argus_avoidance.core', 'argus_avoidance.straight_escape',
        }
        allowed_stdlib = {'argparse', 'collections', 'dataclasses', 'http.client', 'itertools',
                          'json', 'math', 'pathlib', 'socket', 'ssl', 'sys', 'threading', 'time'}
        for name in allowed_project:
            module = importlib.import_module(name)
            tree = ast.parse(Path(module.__file__).read_text(encoding='utf-8'))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.level:
                    resolved = importlib.util.resolve_name('.' * node.level + node.module,
                                                           module.__package__)
                    self.assertIn(resolved, allowed_project)
                elif isinstance(node, ast.ImportFrom):
                    self.assertIn(node.module, allowed_stdlib)
                elif isinstance(node, ast.Import):
                    for target in node.names:
                        self.assertIn(target.name, allowed_stdlib)


if __name__ == '__main__':
    unittest.main()
