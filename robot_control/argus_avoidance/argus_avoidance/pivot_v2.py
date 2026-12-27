"""Offline veto only: preserve an all-heading pivot along a forward stop."""
import math


# Keep unusual caller-supplied horizons from allocating an unbounded cache.
MAX_CACHED_MIDPOINTS = 1024


def pivot_gap(scan, envelope, travel):
    """Conservative gap (m) to every unknown sector, not proof of an exit.

    The body fits in an axle-centred disk at any yaw. Cover the straight
    centre segment with midpoint samples and charge half a step for the
    worst intervening displacement. A bin hides everything at and beyond
    its nearest return, including both angular edges.
    """
    if (type(travel) not in (int, float) or not 0 < travel <= envelope.horizon
            or not math.isfinite(travel)):
        raise ValueError('Invalid stopping travel')
    if (len(scan.ranges) != 72 or not all(type(v) in (int, float) and
            .05 <= v <= 12 for v in scan.ranges)
            or not all(math.isfinite(v) for v in (scan.angle_min, scan.sensor_yaw,
                scan.sensor_x, scan.sensor_y, scan.angle_increment))
            or not math.isclose(scan.angle_increment, -math.tau/72, rel_tol=1e-12)):
        raise ValueError('Expected complete clockwise C1 sweep')
    radius = math.hypot(max(envelope.front, envelope.rear), envelope.half_width)
    count = math.ceil(travel/.01)
    step = travel/count
    half = abs(scan.angle_increment)/2

    def midpoints():
        for j in range(count):
            x, y = (j+.5)*step - scan.sensor_x, -scan.sensor_y
            yield math.hypot(x, y), math.atan2(y, x)

    samples = None
    best = math.inf
    for i, depth in enumerate(scan.ranges):
        bearing = scan.angle_min + scan.sensor_yaw + i*scan.angle_increment
        if i == 0 and count <= MAX_CACHED_MIDPOINTS:
            # Midpoint geometry is independent of the sector bearing.
            samples = tuple(midpoints())
        for r, angle in (samples if samples is not None else midpoints()):
            if depth-r >= best:
                continue
            delta = abs(math.remainder(angle-bearing, math.tau))
            off = max(0., delta-half)
            # Nearest point on the closest sector ray, clipped to its depth.
            projection = r*math.cos(off)
            best = min(best, math.hypot(max(0., depth-projection), r*math.sin(off)))
    return best - radius - envelope.margin - step/2 - 1e-12
