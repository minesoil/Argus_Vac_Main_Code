"""Render a silent, synchronized V3.5/V3.6 comparison from offline JSON traces."""

import argparse
import json
import math
from pathlib import Path
import subprocess

import cv2
import numpy as np

from ..closed_loop_v2 import DT, SUBSTEPS
from .compare import validate
from .metrics import poses, replay


WIDTH, HEIGHT, FPS = 1280, 720, 25
SAMPLE_SECONDS = DT / SUBSTEPS
CELL_METRES = .05


def bgr(rgb):
    return tuple(bytes.fromhex(rgb)[::-1])


BACKGROUND = bgr('132b31')
INK = bgr('e9f3e8')
MUTED = bgr('adc3c1')
PANEL = bgr('1a353c')
FLOOR = bgr('203e45')
SOLID = bgr('3c5559')
RULE = bgr('527176')
BLUE = bgr('82d3f7')
AMBER = bgr('ffc77c')

STATES = {
    'ASSESS': 'Assessing', 'EXPLORE': 'Forward requested', 'HOLD': 'Holding',
    'RECOVER': 'Reassessing', 'REORIENT': 'Turn requested', 'STOPPING': 'Braking',
    'INCOMPLETE': 'Stopped early', 'TIMEOUT': 'Time limit reached',
    'CANCELLED': 'Cancelled', 'COMPLETE': 'Complete', 'FAULT_STOP': 'Fault stop',
}
CONDITIONS = {'nominal': 'Nominal', 'slip': 'Wheel slip', 'lag': 'Command delay',
              'combined': 'Wheel slip + command delay'}


def turn_request(row):
    direction = row['direction']
    if row['state'] == 'REORIENT':
        return direction, row[f'{direction}_deg']
    return direction, None


def first_difference(before, after):
    """Return the first unequal motion request on the shared simulator clock."""
    for data in (before, after):
        if any(not math.isclose(row['t'], tick * DT, abs_tol=1e-8)
               for tick, row in enumerate(data['trace'])):
            raise ValueError('Trace clocks disagree with the simulator tick interval')
    for a, b in zip(before['trace'], after['trace']):
        original, candidate = turn_request(a), turn_request(b)
        if original != candidate:
            return a['t'], original, candidate
    return None


def describe_request(request):
    direction, angle = request
    if angle is not None:
        return f'{direction.title()} {angle:g} deg'
    return {'forward': 'Forward', None: 'Hold'}[direction]


def playback(start, end, speed, event=None, event_speed=None):
    """Yield display timestamps and playback speed, including the outcome hold."""
    if not all(math.isfinite(value) for value in (start, end, speed)) or speed <= 0:
        raise ValueError('Playback bounds and speed must be finite, with positive speed')
    if not 0 <= start < end or (event_speed is not None and
                               (not math.isfinite(event_speed) or event_speed <= 0)):
        raise ValueError('Invalid playback window')

    segments = [(end, speed)]
    if event is not None and event_speed is not None and start <= event < end:
        segments = [(max(start, event - 1.), speed), (event, event_speed),
                    (min(end, event + 3.), event_speed), (end, speed)]
    for stop, pace in segments:
        for frame in range(math.ceil((stop - start) * FPS / pace - 1e-9)):
            yield start + frame * pace / FPS, pace
        start = stop
    for _ in range(4 * FPS):
        yield end, 0.


def label(image, x, y, value, *, size=.62, color=INK, heavy=False, right=False):
    face = cv2.FONT_HERSHEY_DUPLEX if heavy else cv2.FONT_HERSHEY_SIMPLEX
    weight = 2 if heavy else 1
    if right:
        x -= cv2.getTextSize(value, face, size, weight)[0][0]
    cv2.putText(image, value, (x, y), face, size, color, weight, cv2.LINE_AA)


def paint_box(image, a, b, color, weight=-1):
    cv2.rectangle(image, a, b, color, weight, cv2.LINE_AA)


class Track:
    def __init__(self, data, color):
        self.data, self.color = data, color
        self.info = data['result']
        self.rows = data['trace']
        self.room = data['room']
        self.end = self.info['elapsed']
        self.samples = np.array(list(poses(data)))
        first, areas = replay(data)
        self.reference = areas['reference']
        self.first = first[0]
        self.total = int(self.reference.sum())
        final = int(self.covered(self.end).sum())
        if (not self.total or self.total != self.info['reachable_cells']
                or final != self.info['covered_cells']
                or not math.isclose(100. * final / self.total, self.info['coverage_pct'])
                or not math.isclose((len(self.samples) - 1) * SAMPLE_SECONDS, self.end)
                or self.rows[-1]['state'] != self.info['outcome']):
            raise ValueError('Coverage or terminal pose disagrees with the original score')

    def covered(self, seconds):
        return self.reference & (self.first <= min(seconds, self.end) + 1e-8)

    def at(self, seconds):
        t = min(seconds, self.end)
        sample = min(int(t / SAMPLE_SECONDS + 1e-8), len(self.samples) - 1)
        row = min(int(t / DT + 1e-8), len(self.rows) - 1)
        return t, sample, self.rows[row]

    def draw(self, frame, x, seconds):
        t, sample, row = self.at(seconds)
        covered = self.covered(t)
        width, height = self.room['width'], self.room['height']
        scale = min(484 / width, 355 / height)
        wide, tall = round(width * scale), round(height * scale)
        left, top = x + (576 - wide) // 2, 189 + (355 - tall) // 2

        def point(px, py):
            return round(left + px * scale), round(top + (height - py) * scale)

        paint_box(frame, (x, 128), (x + 575, 612), PANEL)
        paint_box(frame, (x + 21, 148), (x + 27, 173), self.color)
        label(frame, x + 40, 169, {'v35': 'V3.5', 'v36': 'V3.6'}[self.info['policy']],
              size=.89, heavy=True)
        label(frame, x + 554, 169, f'{100. * covered.sum() / self.total:.2f}% covered',
              size=.74, color=self.color, heavy=True, right=True)

        pixels = np.full((*covered.shape, 3), FLOOR, dtype=np.uint8)
        pixels[covered] = np.array(self.color) * .76
        frame[top:top + tall, left:left + wide] = cv2.resize(
            pixels[::-1], (wide, tall), interpolation=cv2.INTER_NEAREST)
        # Draw solids from world coordinates so the edges and round posts keep
        # the geometry of the simulator, independently of the 5 cm score grid.
        for x0, y0, x1, y1 in self.room['boxes']:
            paint_box(frame, point(x0, y1), point(x1, y0), SOLID)
            paint_box(frame, point(x0, y1), point(x1, y0), RULE, 1)
        for px, py, radius in self.room['posts']:
            origin, r = point(px, py), max(1, round(radius * scale))
            cv2.circle(frame, origin, r, SOLID, -1, cv2.LINE_AA)
            cv2.circle(frame, origin, r, RULE, 1, cv2.LINE_AA)
        paint_box(frame, (left, top), (left + wide, top + tall), RULE, 1)

        trail = self.samples[max(0, sample - 80):sample + 1]
        if len(trail) > 1:
            line = np.array([point(px, py) for px, py, _ in trail])
            cv2.polylines(frame, [line], False, INK, 1, cv2.LINE_AA)
        px, py, yaw = self.samples[sample]
        self.draw_robot(frame, point, px, py, yaw)

        cv2.line(frame, (x + 21, 563), (x + 554, 563), RULE, 1, cv2.LINE_AA)
        status = STATES.get(row['state'], row['state'].replace('_', ' ').title())
        label(frame, x + 21, 592, status, color=self.color if t == self.end else INK)
        label(frame, x + 554, 592, f'{t:.1f} s', right=True, color=MUTED)

    def draw_robot(self, frame, point, x, y, yaw):
        envelope = self.data['envelope']
        front, rear, half = (envelope[key] for key in ('front', 'rear', 'half_width'))
        c, s = math.cos(yaw), math.sin(yaw)

        def local(fwd, side):
            return point(x + fwd * c - side * s, y + fwd * s + side * c)

        hull = np.array([local(front, half), local(front, -half),
                         local(-rear, -half), local(-rear, half)])
        cv2.fillConvexPoly(frame, hull, BACKGROUND, cv2.LINE_AA)
        cv2.polylines(frame, [hull], True, self.color, 2, cv2.LINE_AA)
        arrow = np.array([local(front * .8, 0), local(-rear * .38, half * .53),
                          local(-rear * .38, -half * .53)])
        cv2.fillConvexPoly(frame, arrow, INK, cv2.LINE_AA)


def draw_frame(tracks, start, end, seconds, speed, event):
    before, after = tracks
    info = after.info
    image = np.full((HEIGHT, WIDTH, 3), BACKGROUND, dtype=np.uint8)
    label(image, 48, 45, 'ARGUS VAC  /  NAVIGATION SIMULATION', color=MUTED, heavy=True)
    label(image, 48, 99, info['room'].replace('-', ' ').title(), size=1.56, heavy=True)
    label(image, 1232, 45, f"{CONDITIONS[info['stress']]}  /  Seed {info['seed']}",
          color=MUTED, right=True)
    label(image, 1232, 96, f'{seconds:.1f} s simulated  /  {speed:g}x playback'
          if speed else f'{seconds:.1f} s simulated  /  Final results', size=.76, right=True)
    before.draw(image, 48, seconds)
    after.draw(image, 656, seconds)

    if not speed:
        gain = after.info['coverage_pct'] - before.info['coverage_pct']
        summary = f'Coverage difference   {gain:+.2f} percentage points for V3.6'
        label(image, 48, 651, summary, size=.78, heavy=True)
    elif event is not None and seconds >= event[0] - 1e-8:
        time, a, b = event
        label(image, 48, 651, f'First different request at {time:.1f} s', heavy=True)
        label(image, 432, 651, f'V3.5  {describe_request(a)}', color=BLUE, heavy=True)
        label(image, 710, 651, f'V3.6  {describe_request(b)}', color=AMBER, heavy=True)
    else:
        label(image, 48, 651, 'Matched trials before the turn choices diverge'
              if event is not None else 'Matched trial playback', heavy=True)

    def progress(t):
        return 48 + round(1184 * (t - start) / (end - start))

    label(image, 1232, 651, 'Shading = 16 cm coverage', color=MUTED, right=True)
    cv2.line(image, (48, 676), (1232, 676), RULE, 2, cv2.LINE_AA)
    cv2.line(image, (48, 676), (progress(seconds), 676), INK, 2, cv2.LINE_AA)
    if event is not None and start <= event[0] <= end:
        marker = progress(event[0])
        cv2.line(image, (marker, 670), (marker, 682), AMBER, 2, cv2.LINE_AA)
    cv2.circle(image, (progress(seconds), 676), 4, INK, -1, cv2.LINE_AA)
    label(image, 48, 703, f'{start:.1f} s', size=.44, color=MUTED)
    label(image, 1232, 703, f'{end:.1f} s', size=.44, color=MUTED, right=True)
    return image


def render(before, after, output, *, start=0., speed=12., event_speed=None, ffmpeg='ffmpeg'):
    if output.exists():
        raise FileExistsError(output)
    validate(after, before)
    if (before['result']['policy'], after['result']['policy']) != ('v35', 'v36'):
        raise ValueError('Expected V3.5 baseline and V3.6 candidate')
    event = first_difference(before, after)
    tracks = Track(before, BLUE), Track(after, AMBER)
    end = max(track.end for track in tracks)
    frames = iter(playback(start, end, speed, event[0] if event else None, event_speed))
    first_frame = next(frames)
    args = [ffmpeg, '-nostdin', '-v', 'error', '-n', '-f', 'rawvideo', '-pix_fmt',
            'bgr24', '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS), '-i', '-', '-an',
            '-c:v', 'libx264', '-crf', '18', '-preset', 'veryfast', '-pix_fmt',
            'yuv420p', '-movflags', '+faststart', str(output)]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as process:
        try:
            process.stdin.write(draw_frame(tracks, start, end, *first_frame, event).tobytes())
            for seconds, pace in frames:
                process.stdin.write(draw_frame(tracks, start, end, seconds, pace, event).tobytes())
        except BrokenPipeError as error:
            raise RuntimeError('FFmpeg stopped while encoding') from error
        process.stdin.close()
        if process.wait():
            raise RuntimeError('FFmpeg failed to encode the comparison')
    print(f"First different request: {event[0]:.1f} s" if event else 'Motion requests matched')
    for track in tracks:
        info = track.info
        print(f"{info['policy']}: {info['coverage_pct']:.2f}% at {track.end:.1f} s ({info['outcome']})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('before', type=Path)
    parser.add_argument('after', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--start', type=float, default=0., help='First simulated second')
    parser.add_argument('--speed', type=float, default=12., help='Playback multiplier')
    parser.add_argument('--event-speed', type=float, help='Multiplier near the first different request')
    parser.add_argument('--ffmpeg', default='ffmpeg', help='FFmpeg executable')
    args = parser.parse_args()
    before, after = (json.loads(path.read_text(encoding='utf8')) for path in (args.before, args.after))
    render(before, after, args.output, start=args.start, speed=args.speed,
           event_speed=args.event_speed, ffmpeg=args.ffmpeg)


if __name__ == '__main__':
    main()
