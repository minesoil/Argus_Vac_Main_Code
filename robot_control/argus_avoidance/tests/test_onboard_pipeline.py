"""Exercise the complete stationary pipeline with local, synthetic inputs."""

from contextlib import ExitStack
from functools import partial
import json
import multiprocessing
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from argus_avoidance.v33 import onboard_check, stationary_shadow, sweep_shadow
from argus_avoidance.v33.camera_session import CameraSession
from tests.test_onboard_check import frame
from tests.test_shared_stationary import CERTIFICATE, ENDPOINT, PROFILE, PROFILE_FILE, packet
from tests.test_sweep_shadow import Clock, matched


def collect_pair(final_request, hang, outcome, emit, stopped):
    emit(frame(1.020, 'reference'))
    emit(frame(1.040))
    # Leave the result open until LiDAR reaches its final request. A parent
    # waiting for camera completion before scanning would lose this result.
    if not final_request.wait(5):
        raise RuntimeError('LiDAR did not run alongside the camera')
    if outcome == 'raise':
        raise RuntimeError('synthetic camera failure')
    if outcome == 'hang':
        hang.wait()
    return 'window_closed'


class OnboardPipelineTest(unittest.TestCase):
    def run_pipeline(self, mode, *, combined, camera_outcome='normal', closing_epoch=7):
        clock = Clock()
        requests = []
        tick_ages = []
        camera_sessions = []
        context = multiprocessing.get_context('spawn')
        final_request = context.Event()
        hang = context.Event()
        collector = partial(collect_pair, final_request, hang, camera_outcome)
        children = {child.pid for child in multiprocessing.active_children()}
        initial_epoch = 7
        final_index = 2 if mode in ('stale', 'request_limit', 'window_limit') else 12

        def read(path, deadline, *, expected_pid):
            self.assertEqual((path, expected_pid), (ENDPOINT, 17))
            self.assertEqual(epoch.call_count, 1)
            requests.append((clock(), deadline))
            index = len(requests)
            if index == final_index:
                final_request.set()
            row = json.loads(packet(clock, index))
            if mode == 'delayed_decode':
                # Shift both decode boundaries while preserving the camera
                # grabs. The physical times are absent from the actual packet.
                for boundary in ('started', 'finished'):
                    row['sweep'][boundary] += .050
                clock.wait(.050)
                row['served_at'] = clock()
            else:
                clock.wait(.004)
            if index == 2 and mode in ('request_limit', 'window_limit'):
                clock.now = deadline
            return (json.dumps(row) + '\n').encode()

        def wait(delay):
            if mode == 'window_limit':
                clock.now = 3.94
            else:
                clock.wait(delay)

        def tick(started, sweep, *, measurement):
            self.assertIsNone(measurement)
            if mode == 'stale':
                # Identical decode windows can pass or fail the freshness
                # bound once the navigation processing time is included.
                age = .299 if sweep.sequence == 1 else .301
                clock.now = sweep.started + age
            else:
                clock.wait(.010)
            tick_ages.append(clock() - sweep.started)
            return matched(pose=(0., 0., 0.))

        def stopped_epoch(path):
            self.assertEqual(path, CERTIFICATE)
            if epoch.call_count == 1:
                self.assertFalse(camera_sessions)
                return initial_epoch
            if combined:
                self.assertIsNotNone(camera_sessions[0].termination)
            return closing_epoch

        def open_camera(cancelled):
            self.assertEqual(epoch.call_count, 1)
            session = CameraSession(cancelled, collector=collector, stop_timeout=.5)
            camera_sessions.append(session)
            return session

        with ExitStack() as stack:
            def stub(target, attr, **options):
                return stack.enter_context(patch.object(target, attr, **options))

            launcher = stationary_shadow
            stub(launcher, 'read_pose', return_value=PROFILE)
            stub(launcher, 'manual_service_pid', return_value=17)
            stub(launcher, 'endpoint_identity', return_value=(1, 2, 3, 4))
            stub(launcher, 'C1Reader', side_effect=AssertionError('Unexpected direct scanner'))
            stub(launcher.os, 'geteuid', return_value=1000, create=True)
            stub(launcher.socket, 'AF_UNIX', new=getattr(launcher.socket, 'AF_UNIX', 1), create=True)
            stub(launcher.socket, 'SO_PEERCRED', new=17, create=True)
            epoch = stub(launcher, 'read_stopped_epoch', side_effect=stopped_epoch)
            stub(launcher, 'read_record', side_effect=read)
            # Patch the launcher's clock binding, leaving real time available
            # for the spawned camera's startup and shutdown safeguards.
            stub(launcher, 'time', new=SimpleNamespace(monotonic=clock, sleep=wait))
            stub(launcher, 'observe', new=partial(sweep_shadow.observe, clock=clock))
            stub(sweep_shadow.Navigation, 'tick', side_effect=tick)
            stub(onboard_check, 'camera_service_identity', return_value=(123, 'a' * 32), create=True)
            camera = stub(onboard_check, 'open_camera', side_effect=open_camera)
            args = dict(manual_socket=ENDPOINT, manual_cert=CERTIFICATE)
            if combined:
                result = onboard_check.run(PROFILE_FILE, **args)
                camera.assert_called_once()
            else:
                result = launcher.run(PROFILE_FILE, read_cache=True, **args)
                camera.assert_not_called()

        self.assertEqual(epoch.call_count, 2)
        self.assertEqual(result['status'], 'HOLD')
        self.assertIs(result['drive_enabled'], False)
        self.assertFalse({child.pid for child in multiprocessing.active_children()} - children)
        self.assertEqual(len(requests), final_index)
        for sent, deadline in requests:
            self.assertAlmostEqual(deadline, min(4., sent + .150))
        if mode == 'window_limit':
            self.assertAlmostEqual(requests[-1][1], 4.)
        if mode == 'stale':
            self.assertLess(tick_ages[0], .300)
            self.assertGreater(tick_ages[1], .300)
        return result, requests

    def test_spawned_camera_and_lidar_share_the_guarded_window(self):
        cases = (
            ('normal', 'normal', 7, 'overlap_observed', 'window_closed', 12, 1),
            ('delayed_decode', 'normal', 7, 'overlap_unproven', 'window_closed', 12, 0),
            ('normal', 'raise', 7, 'camera_collection_failed', 'collection_failed', 12, None),
            ('normal', 'hang', 7, 'camera_stop_timeout', 'stop_timeout', 12, None),
            ('normal', 'normal', 8, 'controller_session_changed', 'window_closed', 12, None),
            ('stale', 'normal', 7, 'stale_after_navigation', 'window_closed', 1, None),
            ('request_limit', 'normal', 7, 'socket_timeout', 'window_closed', 1, None),
            ('window_limit', 'normal', 7, 'socket_timeout', 'window_closed', 1, None),
        )
        lidar_baselines = {}
        for mode, outcome, closing, reason, termination, accepted, pairs in cases:
            with self.subTest(mode=mode, camera=outcome, epoch=closing):
                key = mode, closing
                if key not in lidar_baselines:
                    lidar_baselines[key] = self.run_pipeline(mode, combined=False, closing_epoch=closing)
                baseline, lidar_requests = lidar_baselines[key]
                combined, combined_requests = self.run_pipeline(
                    mode, combined=True, camera_outcome=outcome, closing_epoch=closing,
                )
                self.assertEqual(combined_requests, lidar_requests)
                self.assertEqual(combined['lidar'], {key: baseline[key] for key in combined['lidar']})
                self.assertEqual(combined['lidar']['counts']['accepted_observations'], accepted)
                self.assertEqual(combined['reason'], reason)
                self.assertEqual(combined['camera']['termination'], termination)
                self.assertEqual(combined['camera']['capture_counts'], {'observed': 2})
                if pairs is None:
                    self.assertIsNone(combined['overlap'])
                else:
                    self.assertEqual(combined['overlap']['counts']['proven_pairs'], pairs)
                    self.assertFalse(combined['overlap']['rest_verified'])
                    self.assertIn('laser_measurement_time', combined['unverified'])
