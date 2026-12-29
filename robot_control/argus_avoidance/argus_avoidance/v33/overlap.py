"""Compare software observation times from one stopped session."""

from collections import Counter
from collections.abc import Iterable
from dataclasses import dataclass
from math import isfinite


MAX_RAW_GAP_SECONDS = 0.060


@dataclass(frozen=True)
class Sweep:
    sequence: int
    started: float
    finished: float


@dataclass(frozen=True)
class Frame:
    grab: float
    earliest: float
    latest: float
    reason: str
    dx_px: float | None = None
    dy_px: float | None = None


def _finite_number(value: object) -> bool:
    if type(value) not in (int, float):
        return False
    try:
        return isfinite(value)
    except OverflowError:
        return False


def _validate_sweeps(sweeps: list[Sweep]) -> None:
    previous = None
    for sweep in sweeps:
        if (not isinstance(sweep, Sweep)
                or type(sweep.sequence) is not int or sweep.sequence < 0
                or not _finite_number(sweep.sequence)
                or not _finite_number(sweep.started)
                or not _finite_number(sweep.finished)
                or not 0 <= sweep.started < sweep.finished):
            raise ValueError('invalid sweep')
        if previous and (sweep.sequence <= previous.sequence
                         or sweep.started < previous.finished):
            raise ValueError('sweeps must be ordered and non-overlapping')
        previous = sweep


def _validate_frames(frames: list[Frame]) -> None:
    last_grab = last_earliest = last_latest = float('-inf')
    for frame in frames:
        if (not isinstance(frame, Frame)
                or not all(map(_finite_number, (frame.grab, frame.earliest, frame.latest)))
                or frame.grab < 0 or frame.earliest > frame.latest
                or not isinstance(frame.reason, str) or not frame.reason.strip()):
            raise ValueError('invalid camera frame')
        if (frame.grab <= last_grab or frame.earliest < last_earliest
                or frame.latest < last_latest or frame.latest <= last_earliest):
            raise ValueError('camera grabs must be strictly ordered on both clocks')
        if frame.reason == 'tracked':
            if not all(map(_finite_number, (frame.dx_px, frame.dy_px))):
                raise ValueError('tracked frame requires finite pixel changes')
        elif frame.dx_px is not None or frame.dy_px is not None:
            raise ValueError('only a tracked frame can report pixel changes')
        last_grab = frame.grab
        last_earliest, last_latest = frame.earliest, frame.latest


def _touches(sweep: Sweep, frame: Frame) -> bool:
    return frame.earliest < sweep.finished and frame.latest >= sweep.started


def _inside(sweep: Sweep, frame: Frame) -> bool:
    return sweep.started <= frame.earliest and frame.latest < sweep.finished


def compare(sweeps: Iterable[Sweep], frames: Iterable[Frame]) -> dict:
    """Report overlap between LiDAR decode windows and bounded camera grabs.

    Grabs are in the raw clock and their closed bounds are in the sweep clock.
    Sweep windows include their start and exclude their end.
    A failure reason breaks the pair chain. A reference starts it again.
    Call separately for each controller session. Pixel changes describe
    image endpoints and cannot establish physical movement or rest.
    """
    try:
        sweeps, frames = list(sweeps), list(frames)
    except TypeError as error:
        raise ValueError('expected sweep and camera streams') from error
    _validate_sweeps(sweeps)
    _validate_frames(frames)

    frame_reasons = Counter(frame.reason for frame in frames)
    sweep_reports = [
        dict(sequence=sweep.sequence, status='missing', proven_pairs=0,
             ambiguous_pairs=0, possible_frames=sum(_touches(sweep, frame) for frame in frames))
        for sweep in sweeps
    ]
    counts = dict(
        sweeps=len(sweeps), frames=len(frames),
        tracking_failures=len(frames) - frame_reasons['reference'] - frame_reasons['tracked'],
        raw_gap_breaks=0, pairs=0, proven_pairs=0, ambiguous_pairs=0, unmatched_pairs=0,
        proven_sweeps=0, ambiguous_sweeps=0, missing_sweeps=0,
    )
    pixel_changes = []
    previous = None
    for frame in frames:
        if frame.reason != 'tracked':
            previous = frame if frame.reason == 'reference' else None
            continue
        if previous is None:
            continue
        if frame.grab - previous.grab > MAX_RAW_GAP_SECONDS:
            counts['raw_gap_breaks'] += 1
            previous = None
            continue

        counts['pairs'] += 1
        pixel_changes.append(dict(dx_px=frame.dx_px, dy_px=frame.dy_px))
        possible = []
        for sweep, report in zip(sweeps, sweep_reports):
            if _inside(sweep, previous) and _inside(sweep, frame):
                report['proven_pairs'] += 1
                counts['proven_pairs'] += 1
                break
            if (_touches(sweep, previous) and _touches(sweep, frame)
                    and max(previous.earliest, sweep.started) < min(frame.latest, sweep.finished)):
                possible.append(report)
        else:
            if possible:
                counts['ambiguous_pairs'] += 1
                for report in possible:
                    report['ambiguous_pairs'] += 1
            else:
                counts['unmatched_pairs'] += 1
        previous = frame

    for report in sweep_reports:
        if report['proven_pairs']:
            report['status'] = 'proven'
        elif report['ambiguous_pairs']:
            report['status'] = 'ambiguous'
        counts[report['status'] + '_sweeps'] += 1
    return dict(status='HOLD', drive_enabled=False, rest_verified=False,
                counts=counts, frame_reasons=dict(frame_reasons),
                sweeps=sweep_reports, pixel_changes=pixel_changes)
