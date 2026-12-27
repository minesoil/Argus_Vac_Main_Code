"""Stopped-sweep interchange and validation shared by offline consumers."""

from dataclasses import asdict, dataclass
import math

from ..c1 import Sweep


FORMAT = 'argus-stopped-1'


@dataclass(frozen=True)
class Measurement:
    """Optional independently measured axle increment for replay tests only."""

    metres: float
    radians: float
    stopped: bool


def reject(s, now, last, finish):
    if s is None:
        return 'missing'
    if type(s.sequence) is not int or s.sequence <= last:
        return 'duplicate_or_reset'
    if not (finish <= s.started < s.finished <= now and now-s.started <= .30):
        return 'stale_or_clock'
    if (type(s.nodes) is not int or s.nodes < 100 or len(s.ranges) != 72
            or not all(.05 <= r <= 12. for r in s.ranges)):
        return 'incomplete'
    return None


def record(sweep):
    if sweep is None:
        return None
    row = asdict(sweep)
    row['ranges'] = [v if math.isfinite(v) else None for v in sweep.ranges]
    return row


def unpack(row):
    if row is None:
        return None
    return Sweep(row['sequence'], row['started'], row['finished'],
                 tuple(math.nan if v is None else v for v in row['ranges']), row['nodes'])
