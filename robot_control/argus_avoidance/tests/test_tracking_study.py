"""Checks for the developer-only synthetic camera study."""

from dataclasses import replace
from importlib import import_module
import json
import unittest
import warnings

import cv2
import numpy as np

from argus_avoidance.v33 import onboard_camera


study = import_module('results.2026-12-30-tracking.study')
scenes = import_module('results.2026-12-30-tracking.scenes')


class TrackingStudyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = study.paired_trace()
        cls.cases = {case['name']: case['rows'] for case in cls.report['cases']}

    def test_grid_reuses_globally_qualified_points_and_spacing(self):
        case = next(case for case in scenes.recipe() if case.name == 'horizontal_uneven')
        crop = cv2.cvtColor(case.inputs[0].frame[320:], cv2.COLOR_BGR2GRAY)
        pool = cv2.goodFeaturesToTrack(crop, 0, .01, 9)
        points, pool_count, counts = study._grid_features(crop, 120, .01, 9)
        selected = points.reshape(-1, 2)
        self.assertEqual(pool_count, len(pool))
        self.assertEqual(sum(counts), len(selected))
        self.assertGreater(pool_count - len(selected), 0)
        self.assertTrue(all(0 <= count <= 15 for count in counts))
        self.assertLessEqual(len(selected), 120)
        self.assertLessEqual(set(map(tuple, selected)), set(map(tuple, pool.reshape(-1, 2))))
        distance = np.linalg.norm(selected[:, None] - selected[None, :], axis=2)
        self.assertTrue((distance[np.triu_indices(len(selected), k=1)] >= 9).all())
        features = self.cases[case.name][1]['candidate']['features']
        self.assertEqual(features['discarded_count'], pool_count - len(selected))

    def test_baseline_matches_uninstrumented_onboard_tracker(self):
        case = next(case for case in scenes.recipe() if case.name == 'horizontal_uniform')
        now_ns = 0
        tracker = onboard_camera._Tracker(lambda: now_ns / 1_000_000_000)
        for item, row in zip(case.inputs, self.cases[case.name], strict=True):
            now_ns = item.now_ns
            tracker.header = item.header
            flow = tracker.update(item.frame, item.grab_ns / 1_000_000_000)
            actual = row['baseline']
            self.assertEqual(actual['reason'], flow.reason)
            self.assertEqual(actual['inliers'], flow.inliers)
            if flow.reason == 'tracked':
                self.assertAlmostEqual(actual['measured_px'][0], flow.dx_px, delta=.01)
                self.assertAlmostEqual(actual['measured_px'][1], flow.dy_px, delta=.01)

    def test_faults_retention_and_recovery_have_separate_truth(self):
        rows = self.cases['missing_bad_duplicate_and_gap']
        self.assertEqual([row['opportunity'] for row in rows], [False] + [True] * 11)
        for method in ('baseline', 'candidate'):
            self.assertEqual(rows[2][method]['reason'], 'duplicate_poll')
            self.assertEqual(rows[2][method]['reference_after'], 1)
            self.assertIsNone(rows[2][method]['measured_px'])
            self.assertTrue(rows[3][method]['bridges_duplicate_poll'])
            self.assertIsNone(rows[3]['known']['adjacent_shift_px'])
            self.assertEqual(rows[3]['known']['fit_shift_px'][method], [2, 0])
            for slot, reason in ((4, 'network_failure'), (7, 'invalid_capture')):
                self.assertEqual(rows[slot][method]['reason'], reason)
                self.assertTrue(rows[slot][method]['reset'])
                self.assertIsNone(rows[slot][method]['reference_after'])
                self.assertEqual(rows[slot + 1][method]['reason'], 'initial')
            self.assertEqual(rows[10][method]['reason'], 'gap')
            self.assertTrue(rows[10][method]['reset'])
            frozen = self.cases['frozen_then_recovery']
            self.assertEqual(frozen[2][method]['reason'], 'possible_freeze')
            self.assertIsNone(frozen[2][method]['reference_after'])
            self.assertEqual(frozen[4][method]['reason'], 'initial')
            self.assertIsNone(frozen[2]['known']['position_px'])

    def test_report_is_json_safe_and_stationary_inputs_are_distinct(self):
        json.dumps(self.report, allow_nan=False)
        rows = self.cases['stationary_distinct_noise']
        self.assertEqual(len({row['input']['sha256'] for row in rows}), len(rows))
        for row in rows[1:]:
            self.assertEqual(row['known']['adjacent_shift_px'], [0, 0])

    def test_tight_cluster_rejects_spread_before_the_scene_change(self):
        rows = self.cases['tight_cluster_then_recovery']
        self.assertEqual(self.report['recipe_version'], 2)
        self.assertEqual(rows[1]['known']['adjacent_shift_px'], [2, 0])
        self.assertIsNone(rows[2]['known']['adjacent_shift_px'])
        for method in ('baseline', 'candidate'):
            failed = rows[1][method]
            self.assertEqual(failed['reason'], 'clustered')
            self.assertGreaterEqual(sum(failed['features']['affine_inlier_mask']), 16)
            self.assertTrue(failed['reset'])
            self.assertIsNone(failed['measured_px'])
            self.assertIsNone(failed['reference_after'])
            self.assertEqual(rows[2][method]['reason'], 'initial')
            self.assertEqual(rows[2][method]['reference_after'], 2)
            self.assertEqual(rows[3][method]['reason'], 'tracked')
            self.assertEqual(rows[3][method]['fit_from'], 2)

    def test_scene_cut_does_not_assign_fit_truth(self):
        cut = self.cases['scene_change'][2]
        self.assertIsNone(cut['known']['adjacent_shift_px'])
        self.assertEqual(cut['known']['fit_shift_px'], {'baseline': None, 'candidate': None})

    def test_short_image_has_no_luma_and_clears_both_references(self):
        case = next(case for case in scenes.recipe() if case.name == 'horizontal_uniform')
        frames = list(case.inputs)
        frames[2] = replace(frames[2], frame=frames[2].frame[:200], kind='bad')
        positions = list(case.positions_px)
        positions[2] = None
        broken = replace(case, inputs=tuple(frames), positions_px=tuple(positions))
        with warnings.catch_warnings():
            warnings.simplefilter('error')
            report = study.paired_trace(cases=[broken])
            json.dumps(report, allow_nan=False)
        rows = report['cases'][0]['rows']
        self.assertEqual(rows[2]['input']['shape'], [200, 640, 3])
        self.assertIsNone(rows[2]['input']['lower_strip_mean_luma'])
        for method in ('baseline', 'candidate'):
            self.assertEqual(rows[2][method]['reason'], 'invalid_capture')
            self.assertTrue(rows[2][method]['reset'])
            self.assertIsNone(rows[2][method]['reference_after'])
            self.assertEqual(rows[3][method]['reason'], 'initial')
            self.assertEqual(rows[4][method]['reason'], 'tracked')
            self.assertEqual(rows[4][method]['fit_from'], 3)
