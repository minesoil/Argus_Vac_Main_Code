"""Compare two offline fitters on the same synthetic adjacent sweep pairs."""

import json
import math
from pathlib import Path
import sys

import numpy as np

# Keep the checkout importable when this report script is run by path.
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from argus_avoidance.clearance_v2 import Envelope
from argus_avoidance.rooms_v2 import ROOMS, Sensor
from argus_avoidance.score_v2 import _clearance
from argus_avoidance.v3.registration_study import MODES, PAIR_LIMIT, STATIONARY_LIMIT, relative_step, study
from argus_avoidance.v3.relative import compose
from argus_avoidance.v3.sweep_data import FORMAT, record


SEEDS = (11, 19, 29, 37, 47, 59, 71, 89)
NOISE_MM = (0, 3, 9)
PROFILE = (7.5, .08, 0.)
BODY = Envelope(.22, .18, .19, .04, .32)
STEPS = {  # axle-frame metres forward and left, degrees CCW
    'small_translation': (.020, 0., 0.),
    'small_turn': (0., 0., 1.5),
    'combined_left': (.035, .012, 3.),
    'combined_right': (.035, -.012, -3.),
    'near_limit_left': (.078, .025, 5.75),
    'near_limit_right': (.078, -.025, -5.75),
}


def make_sensor(room, seed, room_index, case_index, noise_mm, stationary):
    stream = np.random.SeedSequence((seed, room_index, case_index, noise_mm, int(stationary)))
    return Sensor(room, stream, noise_mm / 1000)


def scaled_distribution(distribution, scale):
    if distribution is None:
        return None
    return {key: round(value * scale, 6) for key, value in distribution.items()}


def summarize(room, room_index, case_index, end, noise_mm, *, stationary):
    rows, truth = [], []
    seeds = SEEDS if noise_mm else (SEEDS[0],)
    for pair_index, seed in enumerate(seeds):
        sensor = make_sensor(room, seed, room_index, case_index, noise_mm, stationary)
        if rows:
            # The metadata gap prevents a pair between independent starts.
            truth.append((0., 0., 0.))
        for offset, pose in enumerate((room.start, end)):
            now = 1. + len(rows) * .125
            sweep = sensor.sweep(pose, pair_index * 3 + offset + 1, now)
            rows.append(dict(now=now, sweep=record(sweep)))
        truth.append(relative_step(room.start, end))

    report = study(dict(format=FORMAT, pose=PROFILE, samples=len(rows), rows=rows), truth=truth)
    variants = {}
    for mode in MODES:
        fit = report['variants'][mode]
        variants[mode] = dict(matches=fit['truth_error_samples'],
                              translation_error_mm=scaled_distribution(fit['translation_error_m'], 1000),
                              yaw_error_deg=fit['yaw_error_deg'],
                              stationary_matches=fit['stationary_matches'],
                              false_stationary_movement=fit['false_stationary_movement'])
    return dict(requested_pairs=len(seeds), eligible_pairs=report['eligible_pairs'],
                truth_pairs=report['ground_truth_pairs'], stationary_truth_pairs=report['stationary_truth_pairs'],
                outcomes=report['outcomes'], rejections=report['rejections'], variants=variants,
                accepted_outside_truth_limit_by_outcome=report['truth_outside_pair_limit'],
                cross_fit_disagreements=report['cross_fit_disagreements'])


def clear_endpoint(room, pose):
    x, y, yaw = pose
    if _clearance(room, BODY, x, y, math.cos(yaw), math.sin(yaw)) <= BODY.margin:
        raise ValueError(f'Unusable synthetic endpoint in {room.name}')


def matrix():
    cases, zero_noise_stationary = [], {}
    for room_index, room in enumerate(ROOMS.values()):
        clear_endpoint(room, room.start)
        zero_noise_stationary[room.name] = summarize(room, room_index, 0, room.start, 0, stationary=True)
        for case_index, (name, (dx, dy, angle)) in enumerate(STEPS.items(), start=1):
            end = compose(room.start, (dx, dy, math.radians(angle)))
            clear_endpoint(room, end)
            for noise_mm in NOISE_MM:
                case = dict(room=room.name, scenario=name, noise_mm=noise_mm,
                            known_step_mm_deg=[round(1000 * dx, 6), round(1000 * dy, 6), angle],
                            motion=summarize(room, room_index, case_index, end, noise_mm, stationary=False))
                if noise_mm:
                    case['stationary_control'] = summarize(room, room_index, case_index, room.start,
                                                           noise_mm, stationary=True)
                else:
                    case['stationary_control'] = 'shared_room_zero_noise'
                cases.append(case)
    stationary = [case['stationary_control'] for case in cases if case['noise_mm'] != 0]
    stationary.extend(zero_noise_stationary.values())
    return dict(seeds=SEEDS, noise_mm=NOISE_MM,
                motion_pairs_requested=sum(case['motion']['requested_pairs'] for case in cases),
                stationary_pairs_requested=sum(case['requested_pairs'] for case in stationary),
                stationary_false_motion_limit_mm_deg=(1000 * STATIONARY_LIMIT[0], STATIONARY_LIMIT[1]),
                accepted_truth_error_limit_mm_deg=(1000 * PAIR_LIMIT[0], PAIR_LIMIT[1]),
                zero_noise_stationary=zero_noise_stationary, cases=cases)


if __name__ == '__main__':
    print(json.dumps(matrix(), sort_keys=True, allow_nan=False))
