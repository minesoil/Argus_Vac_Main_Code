"""Compare software observation times from one stopped session."""

from collections import Counter
from collections.abc import Iterable
from dataclasses import dataclass
from math import isfinite


MAX_RAW_GAP_SECONDS = 0.060
_CAPTURE_CODES = {
    'duplicate_poll', 'invalid_capture', 'late_or_future', 'network_failure',
    'observed', 'unbracketed', 'window_closed',
}
_FLOW_CODES = {
    'clustered', 'disagreement', 'distortion', 'fit', 'gap', 'initial', 'late', 'lost',
    'opencv', 'possible_freeze', 'reference', 'residual', 'texture', 'tracked',
    'unpaired_after_capture_error',
}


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


def _pair_fit(sweep: Sweep, first: Frame, second: Frame) -> str | None:
    if _inside(sweep, first) and _inside(sweep, second):
        return 'certain'
    if (_touches(sweep, first) and _touches(sweep, second)
            and max(first.earliest, sweep.started) < min(second.latest, sweep.finished)):
        return 'possible'
    return None


def _pair_diagnostics(sweeps, frames, attempts, chain_breaks, relative_ms):
    scan_reports = [
        dict(scan=number, bounds_ms=[relative_ms(sweep.started), relative_ms(sweep.finished)])
        for number, sweep in enumerate(sweeps, 1)
    ]
    attempt_reports = []
    consecutive_pairs = []
    frame_number = 0
    previous = None
    for attempt, (status, flow, timed) in enumerate(attempts, 1):
        report = dict(attempt=attempt, status=status if status in _CAPTURE_CODES else 'unknown',
                      flow=flow if flow is None or flow in _FLOW_CODES else 'unknown')
        attempt_reports.append(report)
        if not timed:
            if status != 'duplicate_poll':
                previous = None
            continue

        if frame_number >= len(frames):
            raise ValueError('invalid camera attempt history')
        frame = frames[frame_number]
        frame_number += 1
        reason = frame.reason if frame.reason in _FLOW_CODES else 'unknown'
        if reason == 'reference' and flow in ('initial', 'gap'):
            reason = flow
        effective_reason = chain_breaks.get(frame_number, reason)
        report.update(frame=frame_number, effective_reason=effective_reason,
                      bounds_ms=[relative_ms(frame.earliest), relative_ms(frame.latest)])
        if previous is not None:
            possible_scans = []
            definite_scan = None
            for scan, sweep in enumerate(sweeps, 1):
                fit = _pair_fit(sweep, previous, frame)
                if fit is not None:
                    possible_scans.append(scan)
                if fit == 'certain':
                    definite_scan = scan
            consecutive_pairs.append(dict(
                frames=[frame_number - 1, frame_number], tracking_reason=effective_reason,
                possible_scans=possible_scans, definite_scan=definite_scan,
            ))
        previous = frame

    if frame_number != len(frames):
        raise ValueError('invalid camera attempt history')
    return dict(attempts=attempt_reports, scans=scan_reports, consecutive_pairs=consecutive_pairs)


def compare(sweeps: Iterable[Sweep], frames: Iterable[Frame], *, ready_at=None,
            attempts: Iterable[tuple[str, str | None, bool]] | None = None) -> dict:
    """Report overlap between LiDAR decode windows and bounded camera grabs.

    Grabs are in the raw clock and their closed bounds are in the sweep clock.
    Sweep windows include their start and exclude their end.
    A failure reason breaks the pair chain. A reference starts it again.
    Optional attempt entries contain capture code, flow code and whether each
    attempt supplied a bounded frame. Only bounded frames have timing.
    Call separately for each controller session. Pixel changes describe
    image endpoints and cannot establish physical movement or rest.
    """
    try:
        sweeps, frames = list(sweeps), list(frames)
    except TypeError as error:
        raise ValueError('expected sweep and camera streams') from error
    _validate_sweeps(sweeps)
    _validate_frames(frames)

    if ready_at is not None and (not _finite_number(ready_at) or ready_at < 0):
        raise ValueError('invalid camera ready time')

    frame_reasons = Counter(frame.reason for frame in frames)
    sweep_reports = []
    for sweep in sweeps:
        definite = Counter(frame.reason for frame in frames if _inside(sweep, frame))
        sweep_reports.append(dict(
            sequence=sweep.sequence, status='missing', proven_pairs=0, ambiguous_pairs=0,
            possible_frames=sum(_touches(sweep, frame) for frame in frames),
            definite_frames=sum(definite.values()), definite_frame_reasons=dict(definite),
        ))
    counts = dict(
        sweeps=len(sweeps), frames=len(frames),
        tracking_failures=len(frames) - frame_reasons['reference'] - frame_reasons['tracked'],
        raw_gap_breaks=0, pairs=0, proven_pairs=0, ambiguous_pairs=0, unmatched_pairs=0,
        proven_sweeps=0, ambiguous_sweeps=0, missing_sweeps=0,
    )
    pixel_changes = []
    first_reference = next((frame for frame in frames if frame.reason == 'reference'), None)
    first_completion = None
    chain_breaks = {} if attempts is not None and ready_at is not None else None
    previous = None
    for frame_number, frame in enumerate(frames, 1):
        if frame.reason != 'tracked':
            previous = frame if frame.reason == 'reference' else None
            continue
        if previous is None:
            if chain_breaks is not None:
                chain_breaks[frame_number] = 'without_reference'
            continue
        if frame.grab - previous.grab > MAX_RAW_GAP_SECONDS:
            counts['raw_gap_breaks'] += 1
            if chain_breaks is not None:
                chain_breaks[frame_number] = 'raw_gap'
            previous = None
            continue

        if first_completion is None:
            first_completion = frame
        counts['pairs'] += 1
        pixel_changes.append(dict(dx_px=frame.dx_px, dy_px=frame.dy_px))
        possible = []
        for sweep, report in zip(sweeps, sweep_reports):
            fit = _pair_fit(sweep, previous, frame)
            if fit == 'certain':
                report['proven_pairs'] += 1
                counts['proven_pairs'] += 1
                break
            if fit == 'possible':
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
    result = dict(status='HOLD', drive_enabled=False, rest_verified=False,
                  counts=counts, frame_reasons=dict(frame_reasons),
                  sweeps=sweep_reports, pixel_changes=pixel_changes)
    if ready_at is not None:
        def relative_ms(stamp):
            relative = 1000 * (stamp - ready_at)
            if not isfinite(relative):
                raise ValueError('invalid relative timing')
            return round(relative, 3)

        def bounds(frame):
            return [relative_ms(frame.earliest), relative_ms(frame.latest)] if frame else None

        result['startup_timing'] = dict(
            first_scan_start_ms=relative_ms(sweeps[0].started) if sweeps else None,
            first_reference_bounds_ms=bounds(first_reference),
            first_tracked_pair_completion_bounds_ms=bounds(first_completion),
        )
        if chain_breaks is not None:
            result['pair_diagnostics'] = _pair_diagnostics(
                sweeps, frames, attempts, chain_breaks, relative_ms)
    return result
