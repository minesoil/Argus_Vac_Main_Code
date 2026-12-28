"""Explain the current HOLD with three passive, separate sensor samples."""

import argparse
import json
from pathlib import Path
import time

from . import point_observer
from .passive_preflight import UNVERIFIED, fetch_camera


TOTAL_SECONDS = 5.
SAMPLES = (('geometry', 12, 1.4), ('registration', 12, 1.4), ('camera', 60, 1.7))


def camera_probe(sample):
    from . import camera_health

    cv = camera_health.cv2
    try:
        previous_threads = cv.getNumThreads()
    except cv.error:
        return {'termination': 'probe_unavailable'}

    restored = True
    try:
        if previous_threads != 1:
            cv.setNumThreads(1)
        result = sample(camera_health.observe, lambda end: fetch_camera(end, include_image=True))
    except cv.error:
        result = {'termination': 'probe_unavailable'}
    finally:
        if previous_threads != 1:
            try:
                cv.setNumThreads(previous_threads)
            except cv.error:
                restored = False
    if not restored and result['termination'] != 'cancelled':
        return {'termination': 'probe_unavailable'}
    return result


def probe(name, context, attempts, deadline, clock, wait, cancelled):
    def sample(observer, fetch, **options):
        def bounded_wait(delay):
            remaining = deadline - clock()
            if remaining > 0 and not cancelled():
                wait(min(delay, remaining))

        seconds = deadline - clock()
        if seconds <= 0:
            return {'termination': 'time_limit'}
        return observer(lambda end: fetch(min(end, deadline)), attempts=attempts, seconds=seconds,
                        clock=clock, wait=bounded_wait, cancelled=cancelled, **options)

    if name == 'camera':
        return camera_probe(sample)

    if context is None:
        return {'termination': 'trust_unavailable'}
    if name == 'registration':
        from . import relative_observer

        observe = relative_observer.observe
    else:
        observe = point_observer.observe
    with point_observer.PointsReader(context) as reader:
        return sample(observe, reader.read, discard=reader.close)


def run(cert, *, clock=time.monotonic, wait=time.sleep, cancelled=lambda: False):
    end = clock() + TOTAL_SECONDS
    results = {}
    termination = 'completed'
    try:
        context = None
        if cert is not None and not cancelled():
            try:
                context = point_observer.trust_context(cert)
            except (OSError, ValueError):
                pass

        for name, attempts, seconds in SAMPLES:
            if cancelled():
                termination = 'cancelled'
                break
            now = clock()
            if now >= end:
                termination = 'time_limit'
                break
            try:
                results[name] = probe(name, context, attempts, min(end, now + seconds),
                                      clock, wait, cancelled)
            except (ImportError, OSError, ValueError, RuntimeError):
                results[name] = {'termination': 'probe_unavailable'}
            if results[name]['termination'] == 'cancelled' or cancelled():
                termination = 'cancelled'
                break
            if clock() >= end:
                termination = 'time_limit'
                break
    except KeyboardInterrupt:
        termination = 'cancelled'

    for name, _, _ in SAMPLES:
        results.setdefault(name, {'termination': termination})
    return dict(status='HOLD', drive_enabled=False, termination=termination,
                sampling='separate_sequential_samples', timestamped_navigation_shadow='unavailable',
                unverified=list(UNVERIFIED), **results)


def counts_text(counts):
    return ', '.join(f'{name} {count}' for name, count in counts.items()) or 'no observations'


def sectors_text(continuity):
    complete = continuity.get('complete_sweeps', 0)
    incomplete = continuity.get('incomplete_sweeps', 0)
    if not (complete or incomplete):
        return 'No sector readings'
    missing = ', '.join(f"sector {sector} missing in {count} {'sweep' if count == 1 else 'sweeps'}"
                        for sector, count in continuity['missing_by_sector'].items())
    return (f"{complete} complete · {incomplete} incomplete · longest complete run "
            f"{continuity['longest_complete_run']} | {missing or 'no missing sectors'}")


def skipped(sample):
    return len(sample) == 1 and sample['termination'] in ('cancelled', 'time_limit')


def format_report(report):
    lines = [f"HOLD | {report['termination']} | separate passive samples"]
    for name in ('geometry', 'registration'):
        sample = report[name]
        if skipped(sample):
            lines.append(f"{name.capitalize()} skipped ({sample['termination']})")
            continue
        counts = counts_text(sample.get('counts', {}))
        lines.append(f"{name.capitalize()} ({sample['termination']}) | {counts}")
        lines.append('  ' + sectors_text(sample.get('sweep_continuity', {})))
        heading = sample.get('heading_sensitivity', {})
        patterns = heading.get('patterns', {})
        if patterns:
            changes = counts_text({
                'swept corridor': heading['changing_gates'].get('swept_gap', 0),
                'exit reserve': heading['changing_gates'].get('reserve_end', 0),
                'start reserve': heading['changing_gates'].get('reserve_start', 0),
            })
            lines.append(f"  Heading-sensitive {sum(patterns.values())}/{heading['compared']} | "
                         f"sampled headings differ {patterns.get('individual_headings', 0)}, "
                         f"interval alone differs {patterns.get('interval_only', 0)} | gate changes {changes}")

    camera = report['camera']
    captures = camera.get('captures', {})
    if skipped(camera):
        lines.append(f"Camera skipped ({camera['termination']})")
    else:
        camera_label = 'Camera' if captures.get('observed') else 'Camera unavailable'
        lines.append(f"{camera_label} ({camera['termination']}) | {counts_text(captures)}")
    luma = camera.get('lower_strip_luma_median_p05_p50_p95')
    contrast = camera.get('lower_strip_contrast_p95_minus_p05_p50_p95')
    if luma is not None and contrast is not None:
        tracks = counts_text(camera['image_space_tracking']['counts'])
        lines.append(f'  Lower-strip luma {luma[1]:g}/255, contrast {contrast[0]:g}/255 | pixel tracking {tracks}')
    lines.append('Unverified | ' + ', '.join(item.replace('_', ' ') for item in report['unverified']))
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cert', type=Path, help='Trust certificate for Argus HTTPS point samples')
    parser.add_argument('--json', action='store_true', help='Print the aggregate report as JSON')
    args = parser.parse_args()
    report = run(args.cert)
    print(json.dumps(report, allow_nan=False) if args.json else format_report(report))


if __name__ == '__main__':
    main()
