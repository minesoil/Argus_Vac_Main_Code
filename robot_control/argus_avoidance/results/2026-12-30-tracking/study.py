"""Replay fake native frames through the production onboard tracker on a PC."""

import argparse
from hashlib import sha256
import json
from types import FunctionType, SimpleNamespace

import cv2
import numpy as np

from argus_avoidance.v33 import camera_motion, onboard_camera

from .scenes import DEFAULT_SEED, HEIGHT, RECIPE_VERSION, WIDTH, recipe


def _grid_features(image, max_corners, quality, min_distance):
    """Apply tile quotas to globally qualified and globally spaced corners."""
    pool = cv2.goodFeaturesToTrack(image, 0, quality, min_distance)
    tile_counts = [0] * 8
    kept = []
    if pool is not None:
        height, width = image.shape
        for point in pool:
            x, y = point[0]
            tile = int(y * 2 / height) * 4 + int(x * 4 / width)
            if tile_counts[tile] < 15 and len(kept) < max_corners:
                kept.append(point)
                tile_counts[tile] += 1
    points = np.asarray(kept, dtype=np.float32) if kept else None
    return points, 0 if pool is None else len(pool), tile_counts


class _FitDiagnostics:
    """A private OpenCV proxy, used by a local copy of the estimate function."""

    def __init__(self, grid):
        self.grid = grid
        self.details = {}

    def __getattr__(self, name):
        return getattr(cv2, name)

    def goodFeaturesToTrack(self, image, max_corners, quality, min_distance):
        if self.grid:
            points, pool_count, tile_counts = _grid_features(
                image, max_corners, quality, min_distance)
            self.details.update(pool_count=pool_count, tile_counts=tile_counts,
                                discarded_count=pool_count - sum(tile_counts))
        else:
            points = cv2.goodFeaturesToTrack(image, max_corners, quality, min_distance)
        self.details['selected_xy'] = points.reshape(-1, 2).tolist() if points is not None else []
        return points

    def estimateAffine2D(self, src, dst, **kwargs):
        matrix, mask = cv2.estimateAffine2D(src, dst, **kwargs)
        self.details.update(lk_src_xy=src.tolist(), lk_dst_xy=dst.tolist(),
                            affine_inlier_mask=mask.ravel().astype(bool).tolist()
                            if mask is not None else None)
        return matrix, mask


def _with_globals(function, **overrides):
    return FunctionType(function.__code__, dict(function.__globals__, **overrides),
                        name=function.__name__, argdefs=function.__defaults__,
                        closure=function.__closure__)


class _Replay:
    def __init__(self, grid):
        self.fit = _FitDiagnostics(grid)
        estimate = _with_globals(camera_motion.estimate, cv2=self.fit)
        motion = SimpleNamespace(estimate=estimate, Flow=camera_motion.Flow)
        self.tracker = onboard_camera._Tracker(lambda: self.now_ns / 1_000_000_000)
        # Bind the original update code to the original tracker instance. The only
        # dependency replaced there is its private call into the instrumented fit.
        update = _with_globals(onboard_camera._Tracker.update, camera_motion=motion)
        self.tracker.update = update.__get__(self.tracker)
        self.reference = None
        self.last_grab_ns = None

    def step(self, item, slot):
        self.fit.details = {}
        self.now_ns = item.now_ns
        before = self.reference
        flow = None
        # Model only the pre-fit capture boundary here, with decoded fake images.
        # A repeated poll is skipped; a fresh stamp with repeated pixels reaches _Tracker.
        if item.grab_ns is None:
            status = 'network_failure'
        elif item.grab_ns == self.last_grab_ns:
            status = 'duplicate_poll'
        elif (item.frame is None or item.frame.shape != (HEIGHT, WIDTH, 3)
              or item.frame.dtype != np.uint8):
            status = 'invalid_capture'
        else:
            status = 'observed'
            self.tracker.header = item.header
            flow = self.tracker.update(item.frame, item.grab_ns / 1_000_000_000)
            self.last_grab_ns = item.grab_ns
        if status not in ('observed', 'duplicate_poll'):
            self.tracker.reject()
        if status != 'duplicate_poll':
            self.reference = slot if self.tracker.previous is not None else None
        reason = flow.reason if flow is not None else status
        return dict(status=status, reason=reason, reference_before=before,
                    reference_after=self.reference,
                    reset=before is not None and (self.reference is None or reason == 'gap'),
                    fit_from=before if 'selected_xy' in self.fit.details else None,
                    grab_interval_s=self.tracker.interval if status == 'observed' else None,
                    measured_px=[flow.dx_px, flow.dy_px] if reason == 'tracked' else None,
                    dt_s=flow.dt_s if flow is not None else None,
                    inliers=flow.inliers if flow is not None else None,
                    residual_px=flow.residual_px if flow is not None else None,
                    features=self.fit.details)


def _delta(case, previous, slot):
    if previous is None or case.scene_ids[previous] != case.scene_ids[slot]:
        return None
    start, end = case.positions_px[previous], case.positions_px[slot]
    if start is None or end is None:
        return None
    return [end[0] - start[0], end[1] - start[1]]


def _trace_case(case):
    baseline, candidate = _Replay(False), _Replay(True)
    rows = []
    for slot, item in enumerate(case.inputs):
        baseline_row = baseline.step(item, slot)
        candidate_row = candidate.step(item, slot)
        expected = {}
        for name, result in (('baseline', baseline_row), ('candidate', candidate_row)):
            index = result['fit_from']
            expected[name] = _delta(case, index, slot)
            result['bridges_duplicate_poll'] = (
                result['reason'] == 'tracked' and index is not None and index < slot - 1
                and all(x['input']['kind'] == 'duplicate_poll' for x in rows[index + 1:slot]))
        frame = item.frame
        native = (frame is not None and frame.shape == (HEIGHT, WIDTH, 3)
                  and frame.dtype == np.uint8)
        rows.append(dict(
            slot=slot, opportunity=slot > 0,
            input=dict(kind=item.kind, grab_ns=item.grab_ns, now_ns=item.now_ns,
                       header=item.header, shape=list(frame.shape) if frame is not None else None,
                       sha256=sha256(frame.tobytes()).hexdigest() if frame is not None else None,
                       lower_strip_mean_luma=float(frame[320:].mean()) if native else None),
            known=dict(position_px=case.positions_px[slot],
                       adjacent_shift_px=_delta(case, slot - 1 if slot else None, slot),
                       fit_shift_px=expected),
            baseline=baseline_row, candidate=candidate_row))
    return dict(name=case.name, rows=rows)


def paired_trace(seed=DEFAULT_SEED, cases=None):
    """Return JSON-ready observations for paired synthetic inputs and separate truth."""
    return dict(source='synthetic_only', recipe_version=RECIPE_VERSION, seed=seed,
                opencv_version=cv2.__version__, numpy_version=np.__version__,
                width=WIDTH, height=HEIGHT,
                cases=[_trace_case(case) for case in (recipe(seed) if cases is None else cases)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED)
    args = parser.parse_args()
    print(json.dumps(paired_trace(args.seed), allow_nan=False))


if __name__ == '__main__':
    main()
