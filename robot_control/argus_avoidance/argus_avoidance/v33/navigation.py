"""Offline relative navigation supervisor. Its route is advisory only."""
from dataclasses import replace
import math
from sys import float_info

import cv2
import numpy as np

from ..v3.fusion import consistent
from ..v3.mapping import CELL, MID, Footprint, LocalMap, inside, pixel
from ..v3.planner import Route, plan
from ..v3.relative import align, binned, compose
from ..v3.sweep_data import Measurement, Sweep, reject


TERMINAL = {'FAULT_STOP', 'CANCELLED'}
MAX_SWEEP_COUNT = 2**63 - 1
MAP_HALF_EXTENT = MID * CELL
MAP_DIAGONAL = 2 * MAP_HALF_EXTENT * math.sqrt(2)
STILL = (0., 0., 0.)
STATIONARY_METRES = .005
STATIONARY_RADIANS = math.radians(.5)


def finite_number(value):
    return type(value) in (int, float) and -float_info.max <= value <= float_info.max


def valid_measurement(measurement):
    if not isinstance(measurement, Measurement):
        return False
    metres = getattr(measurement, 'metres', None)
    radians = getattr(measurement, 'radians', None)
    return (type(getattr(measurement, 'stopped', None)) is bool
            and finite_number(metres) and finite_number(radians)
            and abs(metres) <= .10 and abs(radians) <= math.radians(6))


def stationary_measurement(measurement):
    """Check the stopped indication and jitter limits on a validated interval."""
    return (measurement is not None and measurement.stopped
            and abs(measurement.metres) <= STATIONARY_METRES
            and abs(measurement.radians) <= STATIONARY_RADIANS)


class VerifiedMap(LocalMap):
    """Use the existing mapping raster with externally verified registration."""

    def register(self, scan, points):
        self.confidence = 1.

    def observe(self, now, sweep, pose):
        if not super().observe(now, sweep, pose):
            return False
        # A newly observed obstacle immediately vetoes historically free space.
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for x, y in binned(sweep, pose):
            u, v = pixel(self.x+c*x-s*y, self.y+s*x+c*y)
            if inside(u, v):
                self.evidence[v, u] = max(5, self.evidence[v, u])
        self.distance = cv2.distanceTransform((self.evidence < 2).astype(np.uint8),
                                              cv2.DIST_L2, 5)
        return True


class Navigation:
    """Consume fresh offline sweeps and independent axle increments.

    Measurements cover the interval since the preceding tick. Coverage needs
    an uninterrupted measurement track from a verified stationary reference.
    """

    def __init__(self, pose, width=16, radius=.331):
        if (type(pose) not in (list, tuple) or len(pose) != 3
                or not all(map(finite_number, pose)) or not -180 <= pose[0] <= 180
                or any(abs(offset) > MAP_HALF_EXTENT for offset in pose[1:])
                or not finite_number(radius) or not .331 <= radius <= MAP_DIAGONAL):
            raise ValueError('Invalid sensor pose or planning radius')
        self.sensor = tuple(pose)
        self.radius = radius
        self.grid = VerifiedMap(Footprint(width))
        self.pose = self.base = (0., 0., 0.)
        self.measured_pose = None
        self.stationary_reference = False
        self.recovery_gap = False
        self.key = self.previous = None
        self.state = 'STOPPED'
        self.route = Route('hold', ())
        self.last = 0
        self.finish = -math.inf
        self.last_tick = None
        self.hold_since = None
        self.hold_ticks = 0
        self.provisional = None
        self.reason = None

    def result(self, accepted=False):
        return dict(state=self.state, reason=self.reason, accepted=accepted,
                    pose=self.pose, route=self.route.cells, proposal=None,
                    covered_cells=int(np.count_nonzero(self.grid.covered)),
                    drive_enabled=False)

    def stop(self, state, reason):
        self.state, self.reason = state, reason
        self.route = Route('hold', ())
        self.provisional = None
        return self.result()

    def hold(self, now, reason):
        if self.hold_since is None:
            self.hold_since = now
        self.hold_ticks += 1
        if now-self.hold_since >= 1. or self.hold_ticks >= 5:
            return self.stop('FAULT_STOP', 'reacquisition_exhausted')
        self.state, self.reason = 'HOLD', reason
        self.route = Route('hold', ())
        self.provisional = None
        return self.result()

    def scan_issue(self, now, sweep):
        if not finite_number(now):
            return 'invalid_timestamp'
        if self.last_tick is not None and not 0 < now-self.last_tick <= .30:
            return 'poll_deadline'
        if sweep is None:
            return 'missing'
        if not isinstance(sweep, Sweep):
            return 'incomplete'
        started, finished = getattr(sweep, 'started', None), getattr(sweep, 'finished', None)
        if not finite_number(started) or not finite_number(finished):
            return 'invalid_timestamp'
        ranges = getattr(sweep, 'ranges', None)
        if type(ranges) not in (tuple, list) or len(ranges) != 72 or not all(map(finite_number, ranges)):
            return 'incomplete'
        sequence = getattr(sweep, 'sequence', None)
        if type(sequence) is not int or not 0 < sequence <= MAX_SWEEP_COUNT:
            return 'duplicate_or_reset'
        nodes = getattr(sweep, 'nodes', None)
        if type(nodes) is not int or nodes > MAX_SWEEP_COUNT:
            return 'incomplete'
        return reject(sweep, now, self.last, self.finish)

    def match(self, points):
        if self.key is None:
            # A first scan must itself contain observable, non-aliased geometry.
            match = align(points, points, recover_cycles=True)
            return self.pose, match.pose, match.reason
        anchor = align(self.key, points, recover_cycles=True)
        if anchor.pose is None:
            return None, None, anchor.reason
        step = anchor if self.key is self.previous else align(self.previous, points, recover_cycles=True)
        if step.pose is None:
            return None, None, 'pair_'+step.reason
        candidate = compose(self.base, anchor.pose)
        if not consistent(self.pose, step.pose, candidate):
            return None, None, 'pose_disagreement'
        return candidate, step.pose, 'matched'

    def mark_coverage(self, before, after):
        # Mark only the supported cleaning swath along this small verified step.
        # Sampling no farther apart than one half map cell joins successive swaths.
        length = math.dist(before[:2], after[:2])
        count = max(1, math.ceil(length/(CELL/2)))
        offset = self.grid.footprint.width_cm/200
        for i in range(count+1):
            t = i/count
            x, y, yaw = (a+(b-a)*t for a, b in zip(before, after))
            dx, dy = -offset*math.sin(yaw), offset*math.cos(yaw)
            cv2.line(self.grid.covered, pixel(x-dx, y-dy), pixel(x+dx, y+dy), 1)

    def tick(self, now, sweep, *, measurement=None, cancel=False, error=None):
        if self.state in TERMINAL:
            return self.result()
        if cancel is True:
            return self.stop('CANCELLED', 'cancelled')
        if type(cancel) is not bool:
            return self.stop('FAULT_STOP', 'invalid_cancel')
        if error is not None and type(error) is not str:
            return self.stop('FAULT_STOP', 'invalid_error')
        if error:
            return self.stop('FAULT_STOP', error)
        issue = self.scan_issue(now, sweep)
        if issue:
            return self.stop('FAULT_STOP', issue)
        if measurement is not None and not valid_measurement(measurement):
            return self.stop('FAULT_STOP', 'invalid_measurement')
        if type(sweep.ranges) is list:
            sweep = replace(sweep, ranges=tuple(sweep.ranges))
        consecutive = sweep.sequence == self.last + 1
        self.last, self.finish, self.last_tick = sweep.sequence, sweep.finished, now
        stationary = stationary_measurement(measurement)
        recovering = self.state == 'HOLD'
        expected = STILL
        if measurement is None:
            # An accepted unmeasured scan can end the track. A HOLD cannot
            # discard that track and re-anchor across an unknown interval.
            self.recovery_gap |= self.measured_pose is not None
            self.measured_pose = None
            self.stationary_reference = False
        else:
            if measurement.stopped and not stationary:
                self.recovery_gap = True
                return self.hold(now, 'motion_disagreement')
            angle = measurement.radians
            expected = (measurement.metres*math.cos(angle/2),
                        measurement.metres*math.sin(angle/2), angle)
            if self.measured_pose is None and self.previous is not None and not recovering:
                # A resumed stream can check this interval from the previous
                # localization. Coverage still needs an accepted stopped tick.
                self.measured_pose = self.pose
            if self.measured_pose is not None and not stationary:
                self.measured_pose = compose(self.measured_pose, expected)

        points = binned(sweep, self.sensor)
        candidate, step, issue = self.match(points)
        if step is None:
            return self.hold(now, issue)
        if recovering:
            if now-self.hold_since >= 1. or self.hold_ticks >= 5:
                return self.stop('FAULT_STOP', 'reacquisition_exhausted')
            if not stationary:
                return self.hold(now, 'reacquisition_requires_stationary')
            if self.recovery_gap:
                return self.hold(now, 'reacquisition_measurement_gap')
        elif self.key is None and measurement is not None and not stationary:
            return self.hold(now, 'initial_reference_requires_stationary')
        elif measurement is not None and not consistent(STILL, expected, step):
            # At ordinary ticks the LiDAR step spans one measured interval.
            return self.hold(now, 'motion_disagreement')

        if self.measured_pose is not None and not consistent(self.measured_pose, STILL, candidate):
            return self.hold(now, 'motion_disagreement')

        if recovering:
            if self.provisional is None:
                if self.measured_pose is None:
                    self.measured_pose = candidate
                self.hold_ticks += 1
                self.provisional = (points, candidate)
                return self.result()
            prior_points, prior_pose = self.provisional
            if not consistent(prior_pose, STILL, candidate):
                return self.hold(now, 'reacquisition_disagreement')
            check = align(prior_points, points, recover_cycles=True)
            if (check.pose is None or not consistent(STILL, STILL, check.pose)
                    or not consistent(prior_pose, check.pose, candidate)):
                return self.hold(now, 'reacquisition_disagreement')

        if not inside(*pixel(*candidate[:2])):
            return self.stop('FAULT_STOP', 'outside_map')
        self.grid.x, self.grid.y, self.grid.yaw = candidate
        if not self.grid.observe(now, sweep, self.sensor):
            return self.stop('FAULT_STOP', 'mapping_rejected')
        if (consecutive and self.previous is not None and not recovering and self.stationary_reference
                and measurement is not None
                and not measurement.stopped and abs(measurement.metres) > .012
                and math.dist(self.pose[:2], candidate[:2]) > .012):
            self.mark_coverage(self.pose, candidate)
        if stationary:
            self.stationary_reference = True
            if self.measured_pose is None:
                self.measured_pose = candidate
        self.recovery_gap = False
        self.pose = candidate
        if (self.key is None or math.dist(self.base[:2], candidate[:2]) >= .04
                or abs(math.remainder(candidate[2]-self.base[2], math.tau)) >= math.radians(2.5)):
            self.key, self.base = points, candidate
        self.previous = points
        self.hold_since, self.hold_ticks, self.provisional = None, 0, None
        self.state, self.reason = 'ASSESS', 'reacquired' if recovering else 'matched'
        # The existing planner searches connected, observed-free cells with
        # clearance and does not bridge unknown space.
        self.route = plan(self.grid, self.radius, revisit=True)
        return self.result(accepted=True)
