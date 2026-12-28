"""Isolate registration changes under exact left-right reflection of synthetic scans."""

from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path
import sys

import numpy as np

# Keep the checkout importable when this report script is run by path.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.v3.registration_study import MODES, PAIR_LIMIT, difference, relative_step
from argus_avoidance.v3.relative import align, cloud, compose


PROFILE = (7.5, .08, 0.)
BEARINGS = np.radians(7. - np.arange(360))
SECTOR_CENTERS = np.arange(72) * 5. + 2.5
RAY_MIRROR = (14 - np.arange(360)) % 360
SECTOR_MIRROR = (2 - np.arange(72)) % 72
YAW_DEG = (0., 4., -4., 5.5, -5.5, 5.75, -5.75, 6., -6.)
STEPS = (tuple((.078, dy, yaw) for dy in (-.025, .025) for yaw in YAW_DEG)
         + tuple((0., 0., yaw) for yaw in YAW_DEG if yaw)
         + ((.078, 0., 0.), (0., -.025, 0.), (0., .025, 0.)))
NOISE_MM = (0, 3, 9)
SEED = 37
REFLECTION_ATOL_M = 1e-10
PAIRED_OUTCOMES = ('both', 'original_only', 'reflected_only', 'neither')


def reflect_pose(pose, height):
    x, y, yaw = pose
    return x, height - y, -yaw


def reflect_room(room):
    return replace(room,
                   boxes=tuple((x0, room.height - y1, x1, room.height - y0)
                               for x0, y0, x1, y1 in room.boxes),
                   posts=tuple((x, room.height - y, r) for x, y, r in room.posts),
                   start=reflect_pose(room.start, room.height))


def minima(rays):
    return rays.reshape(72, 5).min(axis=1)


def perturb(rays, noise):
    ranges = rays + noise
    return np.where((.05 <= ranges) & (ranges <= 12.), ranges, np.inf)


def same_ranges(expected, observed):
    return (np.array_equal(np.isfinite(expected), np.isfinite(observed))
            and np.allclose(expected, observed, atol=REFLECTION_ATOL_M, rtol=0.))


def verified_bins(original, independently_reflected, noise):
    if not same_ranges(original[RAY_MIRROR], independently_reflected):
        return None
    original = perturb(original, noise)
    independently_reflected = perturb(independently_reflected, noise[RAY_MIRROR])
    if not same_ranges(original[RAY_MIRROR], independently_reflected):
        return None
    bins = minima(original)
    reflected = bins[SECTOR_MIRROR]
    if not same_ranges(reflected, minima(independently_reflected)):
        return None
    # Use the exact permutation after verifying the independent raycast.
    # This excludes sub-tolerance raycast rounding from the fit comparison.
    return bins, reflected


def direction(reason):
    if reason.startswith('reverse_'):
        return 'reverse'
    if reason == 'inconsistent':
        return 'bidirectional'
    if reason in ('fragmented', 'rotational_alias'):
        return 'precheck'
    return 'forward'


def fit_record(reference, target, truth, study_fit):
    match = align(reference, target, study_fit=study_fit)
    if match.pose is None:
        return False, False, match.reason
    flags = [error > limit for error, limit in zip(difference(match.pose, truth), PAIR_LIMIT)]
    return True, any(flags), match.reason


def measure(rooms=tuple(ROOMS.values()), steps=STEPS, noise_values=NOISE_MM):
    reports = []
    for room_index, room in enumerate(rooms):
        verified = Counter(dict.fromkeys(('attempted', 'verified', 'reflection_mismatch', 'incomplete'), 0))
        cases = []
        original_sensor = Sensor(room, SEED, 0.)
        mirror_sensor = Sensor(reflect_room(room), SEED, 0.)
        for case_index, (dx, dy, yaw_deg) in enumerate(steps):
            target = compose(room.start, (dx, dy, math.radians(yaw_deg)))
            poses = room.start, target
            mirror_poses = tuple(reflect_pose(pose, room.height) for pose in poses)
            originals = [original_sensor.rays(pose, BEARINGS) for pose in poses]
            mirrors = [mirror_sensor.rays(pose, BEARINGS) for pose in mirror_poses]
            truth = relative_step(*poses)
            mirror_truth = relative_step(*mirror_poses)
            mirrored_truth = (truth[0], -truth[1], -truth[2])
            for noise_mm in noise_values:
                verified['attempted'] += 1
                rng = np.random.default_rng(np.random.SeedSequence((SEED, room_index, case_index, noise_mm)))
                verified_scans = [verified_bins(original, mirror, rng.normal(0., noise_mm / 1000, 360))
                                  for original, mirror in zip(originals, mirrors)]
                if (any(scan is None for scan in verified_scans)
                        or not np.allclose(mirror_truth, mirrored_truth, atol=1e-12, rtol=0)):
                    verified['reflection_mismatch'] += 1
                    continue
                verified['verified'] += 1
                if not all(np.isfinite(scan).all() for scan in verified_scans):
                    verified['incomplete'] += 1
                    continue
                original_cloud, mirror_cloud = (
                    tuple(cloud(scan[side], SECTOR_CENTERS, PROFILE) for scan in verified_scans)
                    for side in (0, 1)
                )
                modes = {}
                for mode in MODES:
                    original = fit_record(*original_cloud, truth, mode == 'study')
                    mirror = fit_record(*mirror_cloud, mirror_truth, mode == 'study')
                    outcome = ('both' if original[0] and mirror[0] else 'original_only' if original[0]
                               else 'reflected_only' if mirror[0] else 'neither')
                    modes[mode] = dict(outcome=outcome, original_outside=original[1],
                                       reflected_outside=mirror[1], original_reason=original[2],
                                       reflected_reason=mirror[2])
                cases.append(dict(step=(dx, dy, yaw_deg), noise_mm=noise_mm, modes=modes))
        reports.append(dict(room=room.name, verification=dict(verified), totals=totals(cases), cases=cases))
    return dict(seed=SEED, reflection_atol_m=REFLECTION_ATOL_M, pair_limit_m_deg=PAIR_LIMIT,
                rooms=reports)


def totals(cases):
    output = {}
    for mode in MODES:
        paired = Counter(dict.fromkeys(PAIRED_OUTCOMES, 0))
        outside = dict(original=0, reflected=0)
        rejected = {side: Counter() for side in outside}
        for case in cases:
            item = case['modes'][mode]
            paired[item['outcome']] += 1
            for side in outside:
                outside[side] += item[side + '_outside']
                reason = item[side + '_reason']
                if reason != 'matched':
                    rejected[side][direction(reason) + ':' + reason] += 1
        output[mode] = dict(paired=dict(paired), asymmetry=paired['original_only'] + paired['reflected_only'],
                            outside=outside, rejected={side: dict(reasons) for side, reasons in rejected.items()})
    return output


if __name__ == '__main__':
    print(json.dumps(measure(), allow_nan=False, sort_keys=True))
