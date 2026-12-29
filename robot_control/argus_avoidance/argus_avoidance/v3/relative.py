"""Experimental local registration for offline comparisons only.

The estimate maps current axle-frame points into a nearby reference frame.
No global location, map update, motion estimate for control, or clearance grant.
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Match:
    reason: str
    pose: tuple | None = None  # forward metres, left metres, CCW radians
    support: int = 0
    median_m: float | None = None


def compose(origin, change):
    x, y, yaw = origin
    dx, dy, turn = change
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*dx-s*dy, y+s*dx+c*dy, yaw+turn


def cloud(ranges, degrees, pose):
    """Preserve the C1's clockwise angles and the calibrated sensor offset."""
    front, x, y = pose
    r = np.asarray(ranges, dtype=float)
    a = np.asarray(degrees, dtype=float)
    if (r.ndim != 1 or not 36 <= r.size <= 1024 or a.shape != r.shape
            or not np.isfinite(a).all() or not np.isfinite(pose).all()
            or not ((r >= .05) & (r <= 12.)).all()):
        raise ValueError('Invalid or incomplete scan')
    # Reject sparse arcs rather than bridging them with fictitious surfaces.
    order = np.argsort(a % 360)
    sorted_angles = (a % 360)[order]
    if np.diff(sorted_angles, append=sorted_angles[0]+360).max() > 2.5*360/r.size:
        raise ValueError('Missing arc')
    bearings = np.radians(front-a[order])
    points = r[order, None]*np.column_stack((np.cos(bearings), np.sin(bearings)))
    return points + [x, y]


def binned(sweep, pose):
    if len(sweep.ranges) != 72:
        raise ValueError('Expected 72 bins')
    return cloud(sweep.ranges, np.arange(72)*5.+2.5, pose)


def _segments(ref, gap=None):
    # Adjacent surface segments can come from furniture or walls. Break at
    # likely depth discontinuities. Reject weak geometry even with zero error.
    edge = np.roll(ref, -1, axis=0)-ref
    length = np.linalg.norm(edge, axis=1)
    step = math.tau/len(ref)
    keep = (length > .002) & (length < np.minimum(.48, .024+2.1*step*np.linalg.norm(ref, axis=1)))
    if gap is not None:
        if len(ref) != 71 or type(gap) is not int or not 0 <= gap < 72:
            raise ValueError('Invalid missing sector')
        # The filtered points retain sector order. Never connect across a hole.
        keep[(gap-1) % 71] = False
    start = ref[keep]
    tangent = edge[keep]/length[keep, None]
    normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
    mid = start + .5*edge[keep]
    return mid, tangent, normal, .5*length[keep]


def _dense_nearest(point, segments, limit, study_fit=False):
    """Only search bearings capable of reaching the inlier radius.

    A segment within limit of a query must have its midpoint within
    limit + half its length. Include the whole circle near the origin.
    Distances outside the gate need not be exact.
    """
    mid, tangent, normal, half = segments
    radius = limit + half.max() + 1e-10
    angle = np.arctan2(mid[:, 1], mid[:, 0])
    order = angle.argsort()
    angles = angle[order]
    angles = np.concatenate((angles-math.tau, angles, angles+math.tau))
    bearing = np.arctan2(point[:, 1], point[:, 0])
    distance = np.linalg.norm(point, axis=1)
    width = np.arcsin(radius / np.maximum(distance, radius))
    width[distance <= radius] = math.pi
    lo = np.searchsorted(angles, bearing-width)
    hi = np.searchsorted(angles, bearing+width, side='right')
    # Ragged candidate lists. A dummy candidate for empty intervals is
    # harmless because its exact distance must exceed the inlier gate.
    sizes = np.maximum(1, hi-lo)
    starts = np.cumsum(sizes)-sizes
    i = np.repeat(np.arange(len(point)), sizes)
    j = order[(lo[i]+np.arange(len(i))-starts[i]) % len(order)]
    delta = point[i]-mid[j]
    line = np.einsum('ij,ij->i', delta, normal[j])
    extra = np.maximum(0., abs(np.einsum('ij,ij->i', delta, tangent[j]))-half[j])
    squared = line**2 + extra**2
    best = np.minimum.reduceat(squared, starts)
    rank = _tie_rank(squared, best[i], line, limit, study_fit)
    preferred = np.minimum.reduceat(rank, starts)
    index = np.minimum.reduceat(np.where(rank == preferred[i], j, len(order)), starts)
    chosen = np.minimum.reduceat(np.where(j == index[i], squared, np.inf), starts)
    return normal[index], np.einsum('ij,ij->i', point-mid[index], normal[index]), chosen


def _tie_rank(squared, best, line, limit, study_fit):
    """Shared endpoint ties use segment order, with a study-only alternative.

    Never rank across the inlier boundary. Only the ranking key is rounded.
    """
    tied = ((squared <= best + 1e-12) & ((squared < limit**2) == (best < limit**2)))
    return np.where(tied, np.round(abs(line), 12) if study_fit else 0., np.inf)


def _nearest(point, segments, limit, study_fit=False):
    if len(point) >= 180:
        return _dense_nearest(point, segments, limit, study_fit)
    return _nearest_indexed(point, segments, limit, study_fit)[:3]


def _nearest_indexed(point, segments, limit, study_fit=False):
    """The ordinary small-scan search, retaining the selected edge indices."""
    mid, tangent, normal, half = segments
    delta = point[:, None, :]-mid
    line = np.einsum('ijk,jk->ij', delta, normal)
    excess = np.maximum(0., abs(np.einsum('ijk,jk->ij', delta, tangent))-half)
    dist2 = line**2 + excess**2
    rank = _tie_rank(dist2, dist2.min(axis=1, keepdims=True), line, limit, study_fit)
    j = rank.argmin(axis=1)
    i = np.arange(len(point))
    return normal[j], line[i, j], dist2[i, j], j


def _cycle_retry_seed(history, segments):
    """Require three repetitions of two distinct, connected edge assignments."""
    if len(history) != 6:
        return None
    poses, labels = map(np.asarray, zip(*history))
    a, b = labels[-2:]
    switched = a != b
    if (not switched.any() or not np.array_equal(a >= 0, b >= 0)
            or not np.array_equal(labels[:-2], labels[2:])):
        return None
    # Compare the same translation/yaw norm as the raw convergence test.
    # Require a return within 0.1% of a single step on all four checks.
    one = np.linalg.norm(poses[2:] - poses[1:-1], axis=1)
    two = np.linalg.norm(poses[2:] - poses[:-2], axis=1)
    if not np.all((one > 0.) & (two <= .001*one)):
        return None
    # Segment filtering can leave gaps, so check actual endpoints, not indices.
    mid, tangent, _, half = segments
    offset = tangent*half[:, None]
    ends = np.stack((mid-offset, mid+offset), axis=1)
    first, second = ends[a[switched]], ends[b[switched]]
    delta = first[:, :, None, :] - second[:, None, :, :]
    common = np.linalg.norm(delta, axis=-1) < 1e-8
    if not np.all(common.sum(axis=(1, 2)) == 1):
        return None
    row, i, j = np.nonzero(common)
    shared = np.zeros((len(a), 2))
    shared[switched] = .5*(first[row, i]+second[row, j])
    # Both yaws already lie in the same +/-6 degree window.
    return .5*(poses[-2]+poses[-1]), switched, labels[-2:], shared


def _finite_segment_terms(point, segments, index, switched, normal, residual,
                          edge_pairs, shared_vertices):
    """Use the endpoint gradient only beyond the pair's common vertex."""
    mid, tangent, _, half = segments
    samples = np.flatnonzero(switched & np.any(edge_pairs == index, axis=0))
    j = index[samples]
    along = np.einsum('ij,ij->i', point[samples]-mid[j], tangent[j])
    outside = abs(along) > half[j]
    if not outside.any():
        return normal, residual
    samples, j = samples[outside], j[outside]
    endpoint = mid[j] + np.copysign(half[j], along[outside])[:, None]*tangent[j]
    # Either edge can win a tie. Both use the same physical vertex.
    at_shared = np.linalg.norm(endpoint-shared_vertices[samples], axis=1) < 1e-8
    samples = samples[at_shared]
    if not len(samples):
        return normal, residual
    delta = point[samples]-shared_vertices[samples]
    distance = np.linalg.norm(delta, axis=1)
    if not np.all(np.isfinite(distance) & (distance > 0.)):
        return None
    normal, residual = normal.copy(), residual.copy()
    normal[samples] = delta/distance[:, None]
    residual[samples] = distance
    return normal, residual


def _solve(segments, src, study_fit=False, *, history=None, retry=None):
    pose = np.zeros(3) if retry is None else retry[0].copy()
    # A retry starts in the fine stage and gets at most six raw updates.
    iterations = range(25 if study_fit else 12) if retry is None else range(3, 9)
    for iteration in iterations:
        c, s = math.cos(pose[2]), math.sin(pose[2])
        rotated = src @ np.array([[c, s], [-s, c]])
        point = rotated + pose[:2]
        # Closest finite segment. A segment cannot explain hits far beyond its end.
        limit = .11 if iteration < 3 else .045
        record = history is not None and iteration >= 6
        if record or retry is not None:
            normal, residual, dist2, index = _nearest_indexed(point, segments, limit)
        else:
            normal, residual, dist2 = _nearest(point, segments, limit, study_fit)
        inliers = dist2 < limit**2
        count = int(inliers.sum())
        if count < max(18, .55*len(src)):
            return Match('low_overlap', support=count)
        if retry is not None:
            terms = _finite_segment_terms(point, segments, index, retry[1] & inliers,
                                          normal, residual, retry[2], retry[3])
            if terms is None:
                return Match('no_convergence')
            normal, residual = terms
        x, y = rotated[inliers].T
        nx, ny = normal[inliers].T
        jac = np.column_stack((nx, ny, x*ny-y*nx))
        err = residual[inliers]
        weight = 1./np.sqrt(1.+(err/.02)**2)
        # Compare yaw at the scene scale. Otherwise a distant circular wall
        # can appear to constrain yaw purely because of polygon discretization.
        scale = math.sqrt(np.mean(x*x+y*y))
        jac[:, 2] /= max(scale, .1)
        change, _, _, singular = np.linalg.lstsq(jac*weight[:, None], -err*weight, rcond=None)
        change[2] /= max(scale, .1)
        if singular[-1] < .12*singular[0]:
            return Match('ambiguous_geometry', support=count)
        if iteration >= 3 and np.linalg.norm(change) < .0003:
            # Support must span several viewing directions, not one object.
            bearings = np.arctan2(y, x)
            if len(np.unique(np.floor((bearings % math.tau)*8/math.tau))) < 5:
                return Match('narrow_view', support=count)
            median = float(np.median(abs(err)))
            if median > .018:
                return Match('large_residual', support=count)
            return Match('matched', tuple(map(float, pose)), count, median)
        # Dampen fine updates when nearby segments alternate. The convergence
        # test above still uses the full correction, before damping.
        if study_fit and iteration >= 3:
            change *= .55
        pose += change
        if math.hypot(*pose[:2]) > .10 or abs(pose[2]) > math.radians(6):
            return Match('outside_window', support=count)
        if record:
            history.append((pose.copy(), np.where(inliers, index, -1)))
    return Match('no_convergence')


def align(reference, current, *, reference_gap=None, current_gap=None, study_fit=False,
          recover_cycles=False):
    """Require agreement in both directions. Never integrate a rejected pose."""
    # A locally well-conditioned fit can still have repeated orientations.
    # Compare surfaces, not array indices, even if sampling shifted.
    ref_edges, cur_edges = _segments(reference, reference_gap), _segments(current, current_gap)
    for points, edges in ((reference, ref_edges), (current, cur_edges)):
        if len(edges[0]) < 16:
            return Match('fragmented')
        for angle in (math.pi, math.pi/2, math.tau/3):
            c, s = math.cos(angle), math.sin(angle)
            rotated = points @ np.array([[c, s], [-s, c]])
            _, _, dist2 = _nearest(rotated, edges, .035)
            if np.mean(dist2 < .035**2) > .85:
                return Match('rotational_alias')
    eligible = (recover_cycles is True and not study_fit
                and reference_gap is None and current_gap is None
                and reference.shape == current.shape == (72, 2)
                and np.isfinite(reference).all() and np.isfinite(current).all())
    # At most one retry across both directions. Any subsequent rejection
    # preserves the original failure, including its direction and reason.
    original = None
    fits = []
    for edges, source in ((ref_edges, current), (cur_edges, reference)):
        history = [] if eligible and original is None else None
        fit = _solve(edges, source, study_fit, history=history)
        if fit.pose is None:
            if original is not None:
                return original
            original = Match('reverse_'+fit.reason) if fits else fit
            if history is None or fit.reason != 'no_convergence':
                return original
            seed = _cycle_retry_seed(history, edges)
            if seed is None:
                return original
            fit = _solve(edges, source, retry=seed)
            if fit.pose is None:
                return original
        fits.append(fit)
    # Recovery is limited to near-stationary estimates in both directions.
    # A successful ordinary fit retains the full registration window.
    if original is not None and not all(
            math.hypot(*fit.pose[:2]) <= .005 and abs(fit.pose[2]) <= math.radians(.5)
            for fit in fits):
        return original
    a, b = fits
    x, y, yaw = a.pose
    u, v, angle = b.pose
    c, s = math.cos(yaw), math.sin(yaw)
    if (math.hypot(x+c*u-s*v, y+s*u+c*v) > .012 or
            abs(yaw+angle) > math.radians(.75)):
        return original or Match('inconsistent')
    return a
