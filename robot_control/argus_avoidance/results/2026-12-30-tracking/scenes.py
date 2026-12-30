"""Deterministic native-size synthetic images and independent answer keys."""

from dataclasses import dataclass

import cv2
import numpy as np


WIDTH, HEIGHT = 640, 480
DEFAULT_SEED = 3012
RECIPE_VERSION = 2


@dataclass(frozen=True)
class FrameInput:
    frame: np.ndarray | None
    grab_ns: int | None
    now_ns: int
    header: str | None
    kind: str


@dataclass(frozen=True)
class Case:
    name: str
    inputs: tuple[FrameInput, ...]
    positions_px: tuple[tuple[float, float] | None, ...]
    scene_ids: tuple[int, ...]


def _texture(rng, style, *, patch_rng=None):
    image = np.full((HEIGHT, WIDTH), 115, dtype=np.uint8)
    # Add pattern above the tracking strip as a visible orientation cue.
    for y in range(24, 320, 42):
        cv2.line(image, (28, y), (611, y), 107, 1)
    if style not in ('clustered', 'tight_cluster'):
        for y in range(330, 472, 17):
            for x in range(14, 630, 24):
                if style == 'dominant_cluster' and 79 < x < 285 and 331 < y < 471:
                    continue
                ox, oy = map(int, rng.integers(-3, 4, 2))
                limits = {'uneven': (12, 18), 'dominant_cluster': (28, 37)}
                amplitude = int(rng.integers(*limits.get(style, (44, 91))))
                value = 115 + amplitude * int(rng.choice((-1, 1)))
                w, h = map(int, rng.integers(4, 10, 2))
                cv2.rectangle(image, (x + ox, y + oy), (x + ox + w, y + oy + h), value, -1)
    if style in ('clustered', 'uneven'):
        for y in range(333, 454, 12):
            for x in range(20, 220, 12):
                ox, oy = map(int, rng.integers(-1, 2, 2))
                value = int(rng.choice((8, 244)))
                cv2.rectangle(image, (x + ox, y + oy), (x + ox + 5, y + oy + 5), value, -1)
    if style in ('tight_cluster', 'dominant_cluster'):
        # Use a subset of the bigger patch for the tight-cluster control.
        values = patch_rng.choice((0, 7, 216, 234, 252, 255), size=(13, 20))
        if style == 'tight_cluster':
            values = values[:10, :15]
        for (row, column), value in np.ndenumerate(values):
            cv2.circle(image, (96 + 9 * column, 347 + 9 * row), 2, int(value), -1)
    return image


def _render(image, rng, position, *, noise=False, blur=0, dim=False):
    dx, dy = position
    transform = np.float32([[1, 0, dx], [0, 1, dy]])
    shifted = cv2.warpAffine(image, transform, (WIDTH, HEIGHT), borderMode=cv2.BORDER_REFLECT_101)
    if blur:
        shifted = cv2.GaussianBlur(shifted, (blur, blur), 0)
    if dim:
        shifted = (shifted // 6 + 5).astype(np.uint8)
    if noise:
        delta = rng.integers(-1, 2, size=shifted.shape, dtype=np.int16)
        shifted = np.clip(shifted.astype(np.int16) + delta, 0, 255).astype(np.uint8)
    frame = cv2.cvtColor(shifted, cv2.COLOR_GRAY2BGR)
    frame.setflags(write=False)
    return frame


def _case(seed, number, name, style, steps, *, noise=False, blur=0, dim=False):
    rng = np.random.default_rng(np.random.SeedSequence([seed, number]))
    patch_rng = (np.random.default_rng(np.random.SeedSequence([seed, 900]))
                 if style in ('tight_cluster', 'dominant_cluster') else None)
    image = _texture(rng, style, patch_rng=patch_rng)
    fallback = _texture(rng, 'uniform') if any(kind == 'recovery' for kind, *_ in steps) else None
    inputs = []
    truth = []
    base_ns = (20 + number) * 1_000_000_000
    last_grab = None
    for index, (kind, dx, dy) in enumerate(steps):
        scheduled = base_ns + index * 25_000_000
        if kind == 'gap':
            base_ns += 75_000_000
            scheduled += 75_000_000
        grab = scheduled
        now = scheduled + 8_000_000
        position = (dx, dy)
        if kind == 'missing':
            grab, frame, position = None, None, None
        elif kind == 'bad':
            frame = _render(image, rng, position)[:, : WIDTH // 2]
            position = None
        elif kind == 'duplicate_poll':
            grab, frame, position = last_grab, inputs[-1].frame, None
        elif kind == 'frozen':
            frame, position = inputs[-1].frame, None
        else:
            frame = _render(fallback if kind == 'recovery' else image, rng, position,
                            noise=noise, blur=blur, dim=dim)
        header = f'{grab // 1_000_000_000}.{grab % 1_000_000_000:09d}' if grab is not None else None
        inputs.append(FrameInput(frame, grab, now, header, kind))
        truth.append(position)
        last_grab = grab
    return Case(name, tuple(inputs), tuple(truth), tuple(int(kind == 'recovery') for kind, *_ in steps))


def recipe(seed=DEFAULT_SEED):
    """Yield independent cases. Integer clocks repeat exactly for every seed."""
    horizontal = tuple(('normal', 3 * i, 0) for i in range(5))
    vertical = tuple(('normal', 0, -2 * i) for i in range(5))
    yield _case(seed, 0, 'stationary_distinct_noise', 'uniform', [('normal', 0, 0)] * 5,
                noise=True)
    yield _case(seed, 1, 'horizontal_uniform', 'uniform', horizontal)
    yield _case(seed, 2, 'vertical_uniform', 'uniform', vertical)
    yield _case(seed, 3, 'horizontal_uneven', 'uneven', horizontal)
    yield _case(seed, 4, 'scene_change', 'clustered', [
        ('normal', 0, 0), ('normal', 2, 0), ('recovery', 0, 0),
        ('recovery', 2, 0), ('recovery', 4, 0),
    ])
    yield _case(seed, 5, 'blurred_vertical', 'uniform', vertical, blur=9)
    yield _case(seed, 6, 'dim_horizontal', 'uniform', horizontal, dim=True)
    yield _case(seed, 7, 'missing_bad_duplicate_and_gap', 'uniform', [
        ('normal', 0, 0), ('normal', 2, 0), ('duplicate_poll', 2, 0), ('normal', 4, 0),
        ('missing', 0, 0), ('normal', 8, 0), ('normal', 10, 0), ('bad', 0, 0),
        ('normal', 14, 0), ('normal', 16, 0), ('gap', 18, 0), ('normal', 20, 0),
    ])
    yield _case(seed, 8, 'frozen_then_recovery', 'uniform', [
        ('normal', 0, 0), ('normal', 2, 0), ('frozen', 2, 0), ('frozen', 2, 0),
        ('normal', 8, 0), ('normal', 10, 0),
    ])
    yield _case(seed, 9, 'tight_cluster_then_recovery', 'tight_cluster', [
        ('normal', 0, 0), ('normal', 2, 0), ('recovery', 0, 0),
        ('recovery', 2, 0), ('recovery', 4, 0),
    ])
    yield _case(seed, 10, 'dominant_cluster_with_weak_texture', 'dominant_cluster', horizontal)
