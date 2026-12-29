"""Offline protocol, expiry and filesystem checks for the local HOLD reader."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import socket
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

from argus_avoidance.c1 import Sweep
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.sweep_data import record
from argus_avoidance.v33 import sweep_shadow as shadow
from argus_avoidance.v33.navigation import Navigation
from tools.rehearse_sweep_socket import baseline_ranges


class Clock:
    def __init__(self):
        self.now = 1.

    def __call__(self):
        return self.now

    def wait(self, seconds):
        self.now += seconds


class ClockedSweepCache:
    """Model a latest-only C1 cache that advances independently of polling."""

    PERIOD_NS = 100_000_000
    NS_PER_SECOND = 1_000_000_000

    def __init__(self, clock=time.monotonic_ns):
        self.clock = clock
        self.epoch = None
        self.latest = None
        self.ranges = baseline_ranges()

    def __call__(self):
        now = self.clock()
        if self.epoch is None:
            self.epoch = now
        index = (now - self.epoch) // self.PERIOD_NS
        sequence = index + 1
        if self.latest is None or self.latest.sequence != sequence:
            finish = self.epoch + index * self.PERIOD_NS
            start = finish - self.PERIOD_NS
            self.latest = Sweep(sequence, start / self.NS_PER_SECOND,
                                finish / self.NS_PER_SECOND, self.ranges, 360)
        return self.latest


class ClockedSweepCacheTests(unittest.TestCase):
    def test_publication_follows_absolute_revolution_boundaries(self):
        epoch = 123_456_789_123_456
        now = epoch - 500_000_000
        cache = ClockedSweepCache(clock=lambda: now)
        now = epoch
        first = cache()
        self.assertEqual(first.sequence, 1)
        self.assertEqual(first.started, (epoch - 100_000_000) / 1_000_000_000)
        self.assertEqual(first.finished, epoch / 1_000_000_000)
        now = epoch + 99_999_999
        self.assertIs(cache(), first)
        now += 1
        second = cache()
        self.assertEqual(second.sequence, 2)
        self.assertEqual(second.started, first.finished)
        now = epoch + 106_000_000
        self.assertIs(cache(), second)
        now = epoch + 300_000_000
        fourth = cache()
        self.assertEqual(fourth.sequence, 4)
        self.assertEqual(fourth.started, (epoch + 200_000_000) / 1_000_000_000)
        self.assertGreater(fourth.started, second.finished)


def packet(clock, sequence, *, generation='a' * 32, pose=None, age=.08, ranges=None, nodes=360):
    return (json.dumps({
        'format': shadow.FORMAT, 'generation': generation,
        'served_at': clock(), 'pose': [7.5, .08, 0.] if pose is None else pose,
        'sweep': {'sequence': sequence, 'nodes': nodes, 'started': clock() - age,
                  'finished': clock() - .01,
                  'ranges': [2.] * 72 if ranges is None else ranges},
    }) + '\n').encode()


def matched(**changes):
    return {'reason': 'matched', 'accepted': True, 'state': 'ASSESS',
            'proposal': None, 'drive_enabled': False, 'covered_cells': 0, **changes}


class ProtocolTests(unittest.TestCase):
    def test_only_one_complete_utf8_record_with_exact_fields_is_accepted(self):
        valid = packet(Clock(), 1)
        frame = shadow.decode_record(valid)
        self.assertEqual(frame.pose, (7.5, .08, 0.))
        self.assertEqual(frame.sweep.nodes, 360)
        self.assertEqual(frame.sweep.ranges, (2.,) * 72)
        malformed = [
            valid.rstrip(), valid + b'\n', b'\xff\n', b'{}\n',
            valid.replace(b'"sequence": 1', b'"sequence": true'),
            valid.replace(b'"sequence": 1', b'"sequence": 1, "sequence": 2'),
            valid.replace(b'"nodes": 360', b'"nodes": 99'),
            valid.replace(b'"nodes": 360', b'"nodes": 12345678900000000000'),
            valid.replace(b'7.5,', b'1e10000,'),
            valid.replace(b'7.5,', b'true,'),
            valid.replace(b'2.0', b'12.1', 1),
            valid.replace(b'2.0', b'Infinity', 1),
            b' ' * shadow.MAX_RECORD + valid,
        ]
        for index, body in enumerate(malformed):
            with self.subTest(index=index), self.assertRaises(shadow.InvalidPacket):
                shadow.decode_record(body)

    def test_null_sector_stays_unknown(self):
        frame = shadow.decode_record(packet(Clock(), 1, ranges=[None, *([2.] * 71)]))
        self.assertTrue(math.isnan(frame.sweep.ranges[0]))
        self.assertEqual(frame.sweep.ranges[1:], (2.,) * 71)


class ObserverTests(unittest.TestCase):
    def run_frames(self, frames, *, clock=None, cancelled=lambda: False):
        clock = clock or Clock()
        remaining = iter(frames)

        def fetch(deadline):
            self.assertGreater(deadline, clock())
            frame = next(remaining)
            if isinstance(frame, BaseException):
                raise frame
            return frame(clock)

        report = shadow.observe(fetch, attempts=len(frames), seconds=3., clock=clock,
                                wait=clock.wait, cancelled=cancelled)
        self.assertEqual(set(report), {'status', 'drive_enabled', 'termination', 'counts', 'timing'})
        self.assertEqual(report['status'], 'HOLD')
        self.assertIs(report['drive_enabled'], False)
        return report

    def observe_stationary(self, poses, *, cancelled=lambda: False):
        clock = Clock()
        sequences = iter(range(1, len(poses) + 1))
        with patch.object(shadow.Navigation, 'tick', side_effect=poses):
            return shadow.observe(lambda _: packet(clock, next(sequences), nodes=400 if clock() > 1. else 360),
                                  attempts=len(poses), seconds=3., clock=clock, wait=clock.wait,
                                  cancelled=cancelled, require_stationary=True)

    def test_timestamp_gap_is_opt_in_and_cancellation_takes_precedence(self):
        for options, cancel_second, reason, matches in (
            ({}, False, 'acquisition_limit', 2),
            ({'require_stationary': True}, False, 'acquisition_limit', 2),
            ({'require_contiguous': True}, False, 'timestamp_gap', 1),
            ({'require_contiguous': True}, True, 'cancelled', 1),
        ):
            with self.subTest(options=options, cancel_second=cancel_second):
                clock = Clock()
                sequences = iter((20, 21))
                cancelled = False

                def fetch(_deadline):
                    nonlocal cancelled
                    sequence = next(sequences)
                    cancelled = cancel_second and sequence == 21
                    return packet(clock, sequence)

                with patch.object(shadow.Navigation, 'tick', return_value=matched(pose=(0., 0., 0.))) as tick:
                    report = shadow.observe(fetch, attempts=2, seconds=3., clock=clock,
                                            wait=clock.wait, cancelled=lambda: cancelled, **options)
                self.assertEqual(report['termination'], reason)
                self.assertEqual(tick.call_count, matches)

    def test_stationary_exact_bounds_and_wrapped_yaw(self):
        report = self.observe_stationary([
            matched(pose=(0., 0., 0.)), matched(pose=[.003, .004, math.radians(.5)]),
            matched(pose=(0., 0., math.tau + math.radians(.4))),
        ])
        self.assertEqual(report['termination'], 'acquisition_limit')
        self.assertEqual(report['counts']['accepted_observations'], 3)
        self.assertEqual(report['stationary'], dict(count=3, max_translation_mm=5., max_rotation_deg=.5))
        self.assertNotIn('pose', json.dumps(report))

    def test_stationary_checks_nonadjacent_estimates_within_origin_limits(self):
        for offset, translation_mm, rotation_deg in (
                ((.004, 0., 0.), 8., 0.),
                ((0., 0., math.radians(.35)), 0., .7)):
            with self.subTest(offset=offset):
                report = self.observe_stationary([
                    matched(pose=offset), matched(pose=(0., 0., 0.)),
                    matched(pose=tuple(-value for value in offset)), matched(pose=(0., 0., 0.)),
                ])
                self.assertEqual(report['termination'], 'stationary_pose_change')
                self.assertEqual(report['counts'], dict(attempts=3, accepted_observations=2,
                                                       navigation_matched=2, localization_references=1,
                                                       consecutive_registrations=1, stationary_pose_change=1))
                stationary = report['stationary']
                self.assertEqual(stationary['count'], 3)
                self.assertAlmostEqual(stationary['max_translation_mm'], translation_mm)
                self.assertAlmostEqual(stationary['max_rotation_deg'], rotation_deg)

    def test_stationary_passes_exact_bounds_between_two_estimates(self):
        yaw = math.radians(.25)
        report = self.observe_stationary([
            matched(pose=(-.0015, -.002, -yaw)), matched(pose=(0., 0., 0.)),
            matched(pose=(.0015, .002, yaw)),
        ])
        self.assertEqual(report['termination'], 'acquisition_limit')
        self.assertEqual(report['counts']['consecutive_registrations'], 2)
        self.assertEqual(report['stationary'], dict(count=3, max_translation_mm=5., max_rotation_deg=.5))

    def test_stationary_wraps_yaw_before_comparing_estimates(self):
        full_turns = math.ldexp(math.tau, 1021)
        yaw = math.radians(.2)
        report = self.observe_stationary([
            matched(pose=(0., 0., -full_turns)), matched(pose=(0., 0., full_turns)),
            matched(pose=(0., 0., math.tau - yaw)), matched(pose=(0., 0., yaw)),
        ])
        self.assertEqual(report['termination'], 'acquisition_limit')
        self.assertEqual(report['counts']['consecutive_registrations'], 3)
        self.assertEqual(report['stationary']['count'], 4)
        self.assertAlmostEqual(report['stationary']['max_rotation_deg'], .4)

    def test_stationary_breach_does_not_credit_or_wait_for_return(self):
        for pose in ((.004, .004, 0.), (0., 0., math.tau - math.radians(.6)),
                     (math.nextafter(.005, math.inf), 0., 0.),
                     (0., 0., math.nextafter(math.radians(.5), math.inf))):
            with self.subTest(pose=pose):
                report = self.observe_stationary([matched(pose=(0., 0., 0.)), matched(pose=pose),
                                                  matched(pose=(0., 0., 0.))])
                self.assertEqual(report['termination'], 'stationary_pose_change')
                self.assertEqual(report['counts'], dict(attempts=2, accepted_observations=1,
                                                       navigation_matched=1, localization_references=1,
                                                       stationary_pose_change=1))
                self.assertEqual(report['stationary']['count'], 2)
                self.assertAlmostEqual(report['stationary']['max_translation_mm'], 1000 * math.hypot(*pose[:2]))
                self.assertAlmostEqual(report['stationary']['max_rotation_deg'],
                                       math.degrees(abs(math.remainder(pose[2], math.tau))))
                self.assertEqual(report['timing']['max_nodes'], 360)

    def test_stationary_uses_fixed_origin_on_first_observation(self):
        report = self.observe_stationary([matched(pose=(.006, 0., 0.))])
        self.assertEqual(report['termination'], 'stationary_pose_change')
        self.assertEqual(report['stationary']['count'], 1)
        self.assertEqual(report['counts'], {'attempts': 1, 'stationary_pose_change': 1})
        self.assertEqual(report['timing'], {})

    def test_stationary_rejects_malformed_pose_without_diagnostics(self):
        for result in [matched()] + [matched(pose=pose) for pose in (
                None, {'private': 1}, (True, 0., 0.), (0., 'private', 0.), (0., 0.),
                (0., 0., 0., 0.), (float('nan'), 0., 0.), (0., float('inf'), 0.),
                (0., 0., 10**500), (1e308, 0., 0.), (1.7e308, 1.7e308, 0.))]:
            with self.subTest(result=result):
                report = self.observe_stationary([result, matched(pose=(0., 0., 0.))])
                self.assertEqual(report['termination'], 'navigation_error')
                self.assertEqual(report['counts'], {'attempts': 1, 'navigation_error': 1})
                self.assertEqual(report['stationary'], dict(count=0, max_translation_mm=0., max_rotation_deg=0.))
                self.assertEqual(report['timing'], {})
                self.assertNotIn('private', json.dumps(report, allow_nan=False))

    def test_cancellation_on_second_stationary_result_precedes_breach(self):
        inspect = shadow.Observer.inspect
        cancelled = False

        def cancel_after_second(observer, *args):
            nonlocal cancelled
            result = inspect(observer, *args)
            cancelled = observer.last_sequence == 2
            return result

        with patch.object(shadow.Observer, 'inspect', cancel_after_second):
            report = self.observe_stationary([matched(pose=(.001, 0., 0.)), matched(pose=(.02, 0., 0.))],
                                             cancelled=lambda: cancelled)
        self.assertEqual(report['termination'], 'cancelled')
        self.assertEqual(report['counts'], dict(attempts=2, accepted_observations=1,
                                               navigation_matched=1, localization_references=1, cancelled=1))
        self.assertEqual(report['stationary'], dict(count=1, max_translation_mm=1., max_rotation_deg=0.))
        self.assertEqual(report['timing']['max_nodes'], 360)

    def test_stationary_pose_is_only_checked_on_fresh_assessments(self):
        clock = Clock()
        frames = iter(range(1, 4))

        def tick(_now, sweep, *, measurement):
            if sweep.sequence == 1:
                return matched(state='HOLD', accepted=False, reason='pose_disagreement', pose='private')
            clock.wait(.23)
            if sweep.sequence == 2:
                return matched(pose=(.02, 0., 0.))
            return matched(state='FAULT_STOP', accepted=False, reason='mapping_rejected')

        with patch.object(shadow.Navigation, 'tick', side_effect=tick):
            report = shadow.observe(lambda _: packet(clock, next(frames)), attempts=3, seconds=3.,
                                    clock=clock, wait=clock.wait, require_stationary=True)
        self.assertEqual(report['termination'], 'navigation_stopped')
        self.assertEqual(report['counts'], dict(attempts=3, navigation_pose_disagreement=1,
                                               stale_after_navigation=2))
        self.assertEqual(report['stationary'], dict(count=0, max_translation_mm=0., max_rotation_deg=0.))

    def test_only_genuine_complete_frames_reach_navigation_without_measurements(self):
        result = matched(pose=['private'], route=['private'])
        unknown = [2.] * 71 + [None]
        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.return_value = result
            report = self.run_frames([lambda clock: packet(clock, 1, ranges=unknown),
                                      lambda clock: packet(clock, 2)])
        nav.assert_called_once_with((7.5, .08, 0.))
        ticks = nav.return_value.tick.call_args_list
        self.assertEqual(len(ticks), 1)
        now, sweep = ticks[0].args
        self.assertEqual(now, 1.1)
        self.assertEqual((sweep.sequence, sweep.started, sweep.finished), (2, 1.1-.08, 1.09))
        self.assertEqual(ticks[0].kwargs, {'measurement': None})
        self.assertEqual(report['counts'], {'accepted_observations': 1, 'attempts': 2,
                                            'incomplete': 1, 'missing_sectors': 1,
                                            'localization_references': 1, 'navigation_matched': 1})
        self.assertNotIn('private', json.dumps(report))

    def test_generic_observer_inspects_and_records_navigation_sample(self):
        clock = Clock()
        observer = shadow.Observer()
        with patch.object(shadow.Navigation, 'tick', return_value=matched()):
            sample = observer.inspect(packet(clock, 1), clock(), clock(), 4., clock, lambda: False)
        self.assertIs(type(sample), shadow.NavigationSample)
        self.assertEqual(observer.record(sample=sample), 'processed')
        report = observer.summary('acquisition_limit')
        self.assertEqual(report['counts']['accepted_observations'], 1)
        self.assertNotIn('stationary', report)

    def test_timing_uses_native_sweeps_and_preserves_node_counts(self):
        clock = Clock()

        def tick(_now, sweep, *, measurement):
            clock.wait(.012 if sweep.sequence == 1 else .007)
            return matched()

        with patch.object(shadow.Navigation, 'tick', side_effect=tick):
            report = self.run_frames([lambda c: packet(c, 1),
                                      lambda c: packet(c, 2, age=.09, nodes=427)],
                                     clock=clock)
        self.assertEqual(report['timing'], {
            'max_sweep_ms': 80., 'max_navigation_ms': 12., 'max_age_after_navigation_ms': 97.,
            'min_nodes': 360, 'max_nodes': 427,
        })
        self.assertEqual(report['counts']['consecutive_registrations'], 1)

    def test_non_advisory_or_malformed_output_ends_session_without_credit(self):
        results = [matched(drive_enabled=True), matched(drive_enabled=0), matched(proposal=(0, 0)),
                   matched(covered_cells=1), matched(covered_cells=False), matched(accepted=1),
                   matched(state='HOLD'), matched(reason=[]), matched(reason='unrecognized'), None]
        for name in ('drive_enabled', 'proposal', 'covered_cells', 'state', 'reason', 'accepted'):
            result = matched()
            del result[name]
            results.append(result)
        for result in results:
            with self.subTest(result=result), patch.object(shadow.Navigation, 'tick', return_value=result):
                report = self.run_frames([lambda c: packet(c, 1), lambda c: packet(c, 2)])
                self.assertEqual(report['termination'], 'navigation_error')
                self.assertEqual(report['counts'], {'attempts': 1, 'navigation_error': 1})
                self.assertEqual(report['timing'], {})

    def test_cancel_on_return_from_inspection_drops_pending_pair_and_timing(self):
        inspect = shadow.Observer.inspect
        cancelled = False

        def cancel_after_second(observer, *args):
            nonlocal cancelled
            result = inspect(observer, *args)
            cancelled = observer.last_sequence == 2
            return result

        with (patch.object(shadow.Navigation, 'tick', return_value=matched()),
              patch.object(shadow.Observer, 'inspect', cancel_after_second)):
            report = self.run_frames([lambda c: packet(c, 1), lambda c: packet(c, 2, age=.09)],
                                     cancelled=lambda: cancelled)
        self.assertEqual(report['termination'], 'cancelled')
        self.assertEqual(report['counts']['accepted_observations'], 1)
        self.assertNotIn('consecutive_registrations', report['counts'])
        self.assertEqual(report['timing']['max_age_after_navigation_ms'], 80.)

    def test_out_of_bracket_and_processing_expiry_do_not_count(self):
        clock = Clock()

        def slow_tick(*args, **kwargs):
            clock.wait(.23)
            return matched()

        def future(c):
            value = json.loads(packet(c, 1))
            value['served_at'] += .001
            return (json.dumps(value) + '\n').encode()

        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.side_effect = slow_tick
            report = self.run_frames([future, lambda c: packet(c, 2)], clock=clock)
        nav.return_value.tick.assert_called_once()
        self.assertEqual(report['timing'], {})
        self.assertEqual(report['counts'], {'attempts': 2, 'invalid_timing': 1,
                                            'stale_after_navigation': 1})

    def test_gap_and_duplicate_reset_and_session_change_terminates(self):
        result = matched()
        frames = [lambda c, i=i: packet(c, i) for i in (1, 1, 2, 4, 5)]
        frames.extend([lambda c: packet(c, 6, generation='b' * 32), lambda c: packet(c, 7)])
        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.return_value = result
            report = self.run_frames(frames)
        self.assertEqual(nav.call_count, 3)
        self.assertEqual(report['termination'], 'generation_changed')
        self.assertEqual(report['counts'], {'accepted_observations': 3, 'attempts': 6, 'duplicate': 1,
                                            'generation_changed': 1, 'navigation_matched': 3,
                                            'localization_references': 3, 'sequence_gap': 1})

    def test_late_terminal_navigation_fault_never_starts_a_new_session(self):
        clock = Clock()

        def fault(*args, **kwargs):
            clock.wait(.23)
            return matched(reason='mapping_rejected', accepted=False, state='FAULT_STOP')

        frames = [lambda c: packet(c, 1), lambda c: packet(c, 2)]
        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.side_effect = fault
            report = self.run_frames(frames, clock=clock)
        nav.return_value.tick.assert_called_once()
        self.assertEqual(report['termination'], 'navigation_stopped')
        self.assertEqual(report['counts'], {'attempts': 1, 'stale_after_navigation': 1})

    def test_initial_references_do_not_count_as_consecutive_registrations(self):
        result = matched()
        frames = [lambda c, i=i: packet(c, i) for i in (1, 2, 2, 3, 4)]
        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.return_value = result
            report = self.run_frames(frames)
        self.assertEqual(report['counts']['localization_references'], 2)
        self.assertEqual(report['counts']['consecutive_registrations'], 2)

    def test_missing_sectors_on_unique_fresh_gap_are_counted_without_bridging(self):
        unknown = [2.] * 70 + [None, None]
        result = matched()
        frames = [lambda c: packet(c, 1), lambda c: packet(c, 3, ranges=unknown),
                  lambda c: packet(c, 3, ranges=unknown), lambda c: packet(c, 4, age=.31, ranges=unknown),
                  lambda c: packet(c, 4)]
        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.return_value = result
            report = self.run_frames(frames)
        self.assertEqual(report['counts']['sequence_gap'], 1)
        self.assertEqual(report['counts']['duplicate'], 1)
        self.assertEqual(report['counts']['stale_or_clock'], 1)
        self.assertEqual(report['counts']['missing_sectors'], 2)
        self.assertEqual(report['counts']['localization_references'], 2)
        self.assertNotIn('consecutive_registrations', report['counts'])
        self.assertEqual([call.args[1].sequence for call in nav.return_value.tick.call_args_list], [1, 4])

    def test_regression_and_profile_change_are_terminal(self):
        for change, reason in ((lambda c: packet(c, 1), 'sequence_regression'),
                               (lambda c: packet(c, 3, pose=[8., .08, 0.]), 'profile_changed')):
            with self.subTest(reason=reason), patch.object(shadow, 'Navigation') as nav:
                nav.return_value.tick.return_value = matched()
                report = self.run_frames([lambda c: packet(c, 2), change])
            self.assertEqual(report['termination'], reason)
            self.assertEqual(report['counts'][reason], 1)
            nav.return_value.tick.assert_called_once()

    def test_cancellation_during_navigation_discards_result(self):
        interrupted = False

        def tick(*args, **kwargs):
            nonlocal interrupted
            interrupted = True
            return matched()

        with patch.object(shadow, 'Navigation') as nav:
            nav.return_value.tick.side_effect = tick
            report = self.run_frames([lambda c: packet(c, 1), lambda c: packet(c, 2)],
                                     cancelled=lambda: interrupted)
        self.assertEqual(report['termination'], 'cancelled')
        self.assertEqual(report['counts'], {'attempts': 1, 'cancelled': 1})

    def test_peer_mismatch_prevents_any_read(self):
        connection = MagicMock()
        connection.__enter__.return_value = connection
        connection.getsockopt.return_value = shadow.PEER.pack(17, 2000, 2000)
        with (patch.object(shadow.os, 'geteuid', return_value=1000, create=True),
              patch.object(shadow.socket, 'SO_PEERCRED', 17, create=True),
              patch.object(shadow.socket, 'socket', return_value=connection),
              patch.object(shadow, 'endpoint_identity', return_value=(1, 2, 3, 4)),
              self.assertRaises(shadow.InvalidEndpoint)):
            shadow.read_record(Path('/private/sweep.sock'), 1.2, clock=Clock())
        connection.recv.assert_not_called()
        connection.send.assert_not_called()
        connection.sendall.assert_not_called()

    def test_seven_sweep_sector_dropout_latches_navigation_and_breaks_shadow_registration(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 37, 0.)
        pose = (7.5, .08, 0.)
        period = .125
        complete = tuple(sensor.sweep(room.start, sequence, 1. + (sequence - 1) * period)
                         for sequence in range(1, 13))
        masked = tuple(
            replace(sweep, ranges=sweep.ranges[:48] + (math.nan,) + sweep.ranges[49:])
            if 4 <= sweep.sequence <= 10 else sweep
            for sweep in complete
        )

        for frames, dropout in ((complete, False), (masked, True)):
            with self.subTest(dropout=dropout, path='navigation'):
                nav = Navigation(pose)
                for sweep in frames:
                    result = nav.tick(sweep.finished, sweep, measurement=None)
                    self.assertFalse(result['drive_enabled'])
                    self.assertEqual(result['covered_cells'], 0)
                    if not dropout or sweep.sequence < 4:
                        self.assertTrue(result['accepted'])
                        self.assertEqual(result['state'], 'ASSESS')
                        before = nav.grid.evidence.copy()
                    else:
                        self.assertFalse(result['accepted'])
                        self.assertEqual((result['state'], result['reason']), ('FAULT_STOP', 'incomplete'))
                        self.assertEqual(result['route'], ())
                        self.assertTrue((nav.grid.evidence == before).all())

            with self.subTest(dropout=dropout, path='shadow'):
                clock = Clock()
                pending = iter(frames)

                def fetch(deadline):
                    sweep = next(pending)
                    self.assertEqual(clock(), sweep.finished)
                    self.assertGreater(deadline, clock())
                    return (json.dumps({'format': shadow.FORMAT, 'generation': 'a' * 32,
                                        'served_at': clock(), 'pose': pose, 'sweep': record(sweep)},
                                       allow_nan=False) + '\n').encode()

                def wait(delay):
                    self.assertLessEqual(delay, period)
                    # A modest scheduling delay keeps adjacent capture windows disjoint.
                    clock.wait(period)

                report = shadow.observe(fetch, attempts=len(frames), seconds=3., clock=clock, wait=wait)
                expected = {'attempts': 12, 'accepted_observations': 12, 'navigation_matched': 12,
                            'localization_references': 1, 'consecutive_registrations': 11}
                if dropout:
                    expected.update(accepted_observations=5, navigation_matched=5, localization_references=2,
                                    consecutive_registrations=3, incomplete=7, missing_sectors=7)
                self.assertEqual(report['timing']['min_nodes'], complete[0].nodes)
                self.assertEqual(report['timing']['max_navigation_ms'], 0.)
                self.assertEqual(report['status'], 'HOLD')
                self.assertIs(report['drive_enabled'], False)
                self.assertEqual(report['termination'], 'acquisition_limit')
                self.assertEqual(report['counts'], expected)

    def test_stationary_stops_on_real_registration_of_moving_lounge_sweeps(self):
        room = ROOMS['lounge']
        sensor = Sensor(room, 37, 0.)
        period = .125
        x, y, yaw = room.start

        def observe(require_stationary):
            clock = Clock()
            sequence = iter(range(1, 13))

            def fetch(_deadline):
                i = next(sequence)
                sweep = sensor.sweep((x + (i - 1) * .004, y, yaw), i, clock())
                return (json.dumps({'format': shadow.FORMAT, 'generation': 'a' * 32,
                                    'served_at': clock(), 'pose': [7.5, .08, 0.], 'sweep': record(sweep)},
                                   allow_nan=False) + '\n').encode()

            return shadow.observe(fetch, attempts=12, seconds=3., clock=clock,
                                  wait=lambda _: clock.wait(period), require_stationary=require_stationary)

        moving = observe(False)
        self.assertEqual(moving['counts']['consecutive_registrations'], 11, moving)
        stationary = observe(True)
        self.assertEqual(stationary['termination'], 'stationary_pose_change', stationary)
        self.assertGreater(stationary['stationary']['max_translation_mm'], 5.)
        self.assertLess(stationary['counts']['attempts'], 12)


@unittest.skipUnless(os.name == 'posix' and hasattr(socket, 'SO_PEERCRED'),
                     'Requires POSIX local sockets and Linux peer credentials')
class SocketTests(unittest.TestCase):
    def test_private_socket_reads_one_record_and_sends_nothing(self):
        with tempfile.TemporaryDirectory() as temp:
            directory = Path(temp).resolve()
            directory.chmod(0o700)
            endpoint = directory / 'sweep.sock'
            expected = packet(Clock(), 1)
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
                listener.bind(str(endpoint))
                listener.listen()
                endpoint.chmod(0o600)

                def serve():
                    with listener.accept()[0] as stream:
                        stream.settimeout(1)
                        stream.sendall(expected)
                        stream.shutdown(socket.SHUT_WR)
                        return stream.recv(1)

                listener.settimeout(1)
                with ThreadPoolExecutor() as worker:
                    future = worker.submit(serve)
                    self.assertEqual(shadow.read_record(endpoint, time.monotonic() + .5), expected)
                    self.assertEqual(future.result(timeout=1), b'')
                endpoint.chmod(0o666)
                with self.assertRaises(shadow.InvalidEndpoint):
                    shadow.read_record(endpoint, time.monotonic() + .5)
                endpoint.chmod(0o600)
                alias = directory / 'alias.sock'
                alias.symlink_to(endpoint)
                with self.assertRaises(shadow.InvalidEndpoint):
                    shadow.read_record(alias, time.monotonic() + .5)


if __name__ == '__main__':
    unittest.main()
