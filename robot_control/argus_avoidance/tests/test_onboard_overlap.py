import json
import unittest

from argus_avoidance.v33.overlap import Frame, Sweep, compare


class OnboardOverlap(unittest.TestCase):
    def clock_example(self, lower, upper, dx=3, dy=-4):
        first, second = 0.020, 0.060
        frames = [
            Frame(first, first + lower, first + upper, "reference"),
            Frame(second, second + lower, second + upper, "tracked", dx, dy),
        ]
        report = compare([Sweep(1, 0.0, 0.100)], frames)
        self.assertEqual(json.loads(json.dumps(report, allow_nan=False)), report)
        return report

    def test_approved_clock_examples(self):
        examples = [
            (-0.002, 0.002, "proven", (1, 0, 0), 2),
            (0.098, 0.102, "missing", (0, 0, 1), 0),
            (-0.030, 0.010, "ambiguous", (0, 1, 0), 2),
        ]
        pair_keys = ("proven_pairs", "ambiguous_pairs", "unmatched_pairs")
        for lower, upper, status, pair_counts, possible_frames in examples:
            with self.subTest(status=status):
                report = self.clock_example(lower, upper)
                self.assertEqual(report["counts"]["pairs"], 1)
                self.assertEqual(
                    tuple(report["counts"][key] for key in pair_keys), pair_counts
                )
                sweep, = report["sweeps"]
                self.assertEqual(sweep["status"], status)
                self.assertEqual(sweep["possible_frames"], possible_frames)
                self.assertEqual(report["pixel_changes"], [{"dx_px": 3, "dy_px": -4}])

    def test_identical_endpoints_cannot_rule_out_an_unobserved_excursion(self):
        paths = [(0, 0, 0), (0, 15, 0)]
        for start, hidden_middle, end in paths:
            with self.subTest(unobserved_position=hidden_middle):
                report = self.clock_example(0, 0, dx=end - start, dy=0)
                self.assertEqual(report["counts"]["proven_pairs"], 1)
                self.assertEqual(report["pixel_changes"], [{"dx_px": 0, "dy_px": 0}])
                self.assertEqual(report["status"], "HOLD")
                self.assertIs(report["drive_enabled"], False)
                self.assertIs(report["rest_verified"], False)

    def test_stale_frame_breaks_chain_until_new_reference(self):
        frames = [
            Frame(0.01, 0.01, 0.01, "reference"),
            Frame(0.02, 0.02, 0.02, "stale"),
            Frame(0.03, 0.03, 0.03, "tracked", 10, 20),
            Frame(0.04, 0.04, 0.04, "tracked", 30, 40),
            Frame(0.05, 0.05, 0.05, "reference"),
            Frame(0.06, 0.06, 0.06, "tracked", 2, 1),
        ]
        report = compare([Sweep(1, 0.0, 0.1)], frames)
        self.assertEqual(report["counts"]["pairs"], 1)
        self.assertEqual(report["pixel_changes"], [{"dx_px": 2, "dy_px": 1}])
        self.assertEqual(report["frame_reasons"]["stale"], 1)
        self.assertGreaterEqual(report["counts"]["tracking_failures"], 1)

    def test_oversized_raw_gap_breaks_tracking_chain(self):
        frames = [
            Frame(0.01, 0.01, 0.01, "reference"),
            Frame(0.08, 0.08, 0.08, "tracked", 10, 20),
            Frame(0.09, 0.09, 0.09, "tracked", 30, 40),
            Frame(0.10, 0.10, 0.10, "reference"),
            Frame(0.11, 0.11, 0.11, "tracked", 1, 2),
        ]
        report = compare([Sweep(1, 0.0, 0.2)], frames)
        self.assertEqual(report["counts"]["raw_gap_breaks"], 1)
        self.assertEqual(report["counts"]["pairs"], 1)
        self.assertEqual(report["pixel_changes"], [{"dx_px": 1, "dy_px": 2}])

    def test_pair_ambiguous_in_two_sweeps_is_counted_once_overall(self):
        sweeps = [Sweep(1, 0.0, 0.1), Sweep(2, 0.1, 0.2)]
        frames = [
            Frame(0.06, 0.06, 0.11, "reference"),
            Frame(0.08, 0.08, 0.13, "tracked", 1, 2),
        ]
        report = compare(sweeps, frames)
        self.assertEqual(report["counts"]["ambiguous_pairs"], 1)
        self.assertEqual(report["counts"]["ambiguous_sweeps"], 2)
        self.assertEqual([s["ambiguous_pairs"] for s in report["sweeps"]], [1, 1])

    def test_proven_sweep_preserves_ambiguous_pair_count(self):
        frames = [
            Frame(0.02, 0.02, 0.02, "reference"),
            Frame(0.06, 0.06, 0.06, "tracked", 1, 2),
            Frame(0.09, 0.08, 0.11, "tracked", 3, 4),
        ]
        report = compare([Sweep(1, 0.0, 0.1)], frames)
        sweep, = report["sweeps"]
        self.assertEqual(sweep["status"], "proven")
        self.assertEqual(sweep["proven_pairs"], 1)
        self.assertEqual(sweep["ambiguous_pairs"], 1)
        self.assertEqual(report["counts"]["proven_pairs"], 1)
        self.assertEqual(report["counts"]["ambiguous_pairs"], 1)

    def test_wholly_contained_frames_count_by_reason_without_pair_credit(self):
        sweeps = [Sweep(1, 0.0, 0.1), Sweep(2, 0.1, 0.2)]
        frames = [
            Frame(.01, .01, .02, 'reference'),
            Frame(.08, .08, .09, 'clustered'),
            Frame(.095, .09, .11, 'tracked', 2, 3),
            Frame(.12, .12, .13, 'texture'),
        ]
        first, second = compare(sweeps, frames)['sweeps']
        self.assertEqual(first['definite_frame_reasons'], {'reference': 1, 'clustered': 1})
        self.assertEqual(second['definite_frame_reasons'], {'texture': 1})
        self.assertEqual([first['definite_frames'], second['definite_frames']], [2, 1])
        self.assertEqual([first['possible_frames'], second['possible_frames']], [3, 2])
        self.assertEqual([first['proven_pairs'], second['proven_pairs']], [0, 0])

    def test_startup_relative_to_readiness_preserves_clock_uncertainty(self):
        sweeps = [Sweep(1, 35.1, 35.2)]
        frames = [Frame(10., 35.02, 35.03, 'reference'),
                  Frame(10.03, 35.05, 35.06, 'tracked', 1, 2)]
        report = compare(sweeps, frames, ready_at=35.)
        self.assertEqual(report['startup_timing'],
                         {'first_scan_start_ms': 100.,
                          'first_reference_bounds_ms': [20., 30.],
                          'first_tracked_pair_completion_bounds_ms': [50., 60.]})
        for invalid in (True, -1, '35', float('nan'), float('inf')):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                compare(sweeps, frames, ready_at=invalid)

    def test_exact_shared_boundary_belongs_to_next_sweep(self):
        sweeps = [Sweep(1, 0.0, 0.1), Sweep(2, 0.1, 0.2)]
        frames = [
            Frame(0.08, 0.08, 0.08, "reference"),
            Frame(0.10, 0.10, 0.10, "tracked", 1, 2),
            Frame(0.12, 0.12, 0.12, "tracked", 3, 4),
        ]
        report = compare(sweeps, frames)
        self.assertEqual(report["counts"]["proven_pairs"], 1)
        self.assertEqual(report["counts"]["ambiguous_pairs"], 0)
        self.assertEqual(report["counts"]["unmatched_pairs"], 1)
        self.assertEqual([s["status"] for s in report["sweeps"]], ["missing", "proven"])
        self.assertEqual([s["possible_frames"] for s in report["sweeps"]], [1, 2])

    def test_missing_pair_with_camera_sample_is_distinct_from_empty_sweep(self):
        scans = [Sweep(5, 0.0, 0.1), Sweep(6, 0.1, 0.2)]
        report = compare(scans, [Frame(0.05, 0.05, 0.05, "reference")])
        self.assertEqual(report["counts"]["missing_sweeps"], 2)
        self.assertEqual(
            [(s["status"], s["possible_frames"]) for s in report["sweeps"]],
            [("missing", 1), ("missing", 0)],
        )

    def test_report_is_independent_of_clock_origins(self):
        def report_at(lidar_origin, camera_origin):
            return compare(
                [Sweep(4, lidar_origin, lidar_origin + 0.100)],
                [
                    Frame(
                        camera_origin + 0.020,
                        lidar_origin + 0.018,
                        lidar_origin + 0.022,
                        "reference",
                    ),
                    Frame(
                        camera_origin + 0.060,
                        lidar_origin + 0.058,
                        lidar_origin + 0.062,
                        "tracked",
                        3,
                        -4,
                    ),
                ],
            )

        self.assertEqual(report_at(20.0, 100.0), report_at(2000.0, 1950.0))

    def test_rejects_invalid_or_duplicate_sweeps(self):
        invalid = [
            [Sweep(1, 0.1, 0.0)],
            [Sweep(1, -0.1, 0.0)],
            [Sweep(1, 0.0, float("inf"))],
            [Sweep(1, 0.0, 0.1), Sweep(1, 0.1, 0.2)],
            [Sweep(2, 0.0, 0.1), Sweep(1, 0.1, 0.2)],
            [Sweep(1, 0.0, 0.1), Sweep(2, 0.09, 0.2)],
        ]
        for scans in invalid:
            with self.subTest(scans=scans), self.assertRaises(ValueError):
                compare(scans, [])

    def test_rejects_invalid_or_duplicate_frame_times(self):
        sweep = Sweep(1, 0.0, 0.1)
        with self.assertRaises(ValueError):
            compare([sweep], [Frame(-0.01, 0.02, 0.03, "reference")])

        first = Frame(0.02, 0.02, 0.03, "reference")
        invalid = [
            Frame(0.03, 0.04, 0.03, "reference"),
            Frame(float("nan"), 0.03, 0.03, "reference"),
            Frame(0.03, float("-inf"), 0.03, "reference"),
            Frame(0.02, 0.03, 0.03, "reference"),
            Frame(0.01, 0.03, 0.03, "reference"),
            Frame(0.03, 0.01, 0.04, "reference"),
            Frame(0.03, 0.02, 0.025, "reference"),
        ]
        for second in invalid:
            with self.subTest(second=second), self.assertRaises(ValueError):
                compare([sweep], [first, second])

    def test_rejects_missing_or_nonfinite_tracked_deltas(self):
        first = Frame(0.02, 0.02, 0.02, "reference")
        for dx, dy in [(None, 2), (1, None), (float("nan"), 2), (1, float("inf"))]:
            with self.subTest(dx=dx, dy=dy), self.assertRaises(ValueError):
                second = Frame(0.04, 0.04, 0.04, "tracked", dx, dy)
                compare([Sweep(1, 0.0, 0.1)], [first, second])
