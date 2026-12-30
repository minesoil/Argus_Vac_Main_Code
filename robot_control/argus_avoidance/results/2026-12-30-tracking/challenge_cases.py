"""Lead's independent, generated image challenges. No input from the robot.

These eight-slot clips probe matching, not physical motion. The image transform
is defined in pixels before the observation is rendered. Relative truth stays
outside each FrameInput. Mixed planes have no single global shift.
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .scenes import Case, FrameInput


W, H = 640, 480
PERIOD = 16
TIMES_NS = tuple(t * 1_000_000 for t in (0, 24, 53, 78, 106, 129, 155, 184))


@dataclass(frozen=True)
class Clip:
    name: str
    step: tuple[float, float]
    kind: str
    noise: float = 0.
    jpeg: int = 0


CLIPS = (
    Clip("still_noise", (0., 0.), "balanced", noise=2.),
    Clip("still_dim_quantized", (0., 0.), "dim", noise=1.2, jpeg=65),
    Clip("right_subpixel", (1.25, 0.), "balanced", noise=.5),
    Clip("left_down", (-3., 2.), "balanced", noise=.8),
    Clip("up_blurred", (0., -3.), "blur", noise=.6, jpeg=80),
    Clip("edge_of_grid", (2., 1.), "grid", noise=.25),
    Clip("one_small_patch", (1., 0.), "island"),
    Clip("one_bright_patch", (2., -1.), "contrast", noise=.4),
    Clip("two_bright_patches", (-2., 1.), "dual", noise=.5),
    Clip("tile_repeat", (PERIOD + 1., 0.), "periodic"),
    Clip("tile_repeat_highlights", (PERIOD + 1., 0.), "periodic_highlights"),
    Clip("tile_small_step", (1., 0.), "periodic"),
    Clip("independent_foreground", (0., 0.), "foreground", noise=.25),
    Clip("fixed_occluder", (2., 0.), "occluder", noise=.25),
    Clip("drop_corrupt_recover", (2., -1.), "fault", noise=.25),
    Clip("outage_ends_clip", (2., -1.), "censored", noise=.25),
)


def _base(seed, item):
    # Paired periodic examples deliberately use the very same underlying tile.
    index = 9 if item.kind.startswith("periodic") else CLIPS.index(item)
    rng = np.random.default_rng(np.random.SeedSequence([seed, 316, index]))
    if item.kind.startswith("periodic"):
        tile = rng.integers(0, 256, (H, PERIOD), dtype=np.uint8)
        tile = cv2.GaussianBlur(tile, (3, 3), .6)
        texture = np.tile(tile, (1, W // PERIOD))
        if item.kind == "periodic_highlights":
            texture = np.clip(125. + (texture.astype(np.float32) - 125.) * .52, 0, 255).astype(np.uint8)
            patch = rng.integers(0, 2, (108, 165), dtype=np.uint8) * 255
            texture[345:453, 90:255] = patch
        return texture
    full = rng.integers(0, 256, (H, W), dtype=np.uint8)
    blurry = cv2.GaussianBlur(full, (7, 7), 1.35)
    pigment = (blurry.astype(np.float32)-127.5) * 2.6
    if item.kind == "dim":
        return np.clip(15 + pigment*.15, 2, 36).astype(np.uint8)
    gain = np.ones((H,W), np.float32)
    if item.kind in {"contrast","dual","grid","island","foreground"}:
        gain[:] = 0. if item.kind == "island" else .42
        if item.kind == "grid":
            gain[333:461, 157:316] = 2.2
        elif item.kind == "island":
            gain[353:416, 193:295] = 2.2
        elif item.kind != "foreground":
            gain[333:459, 49:210] = 2.3
            if item.kind == "dual":
                gain[390:452, 470:600] = 2.
    return np.clip(123 + gain*pigment, 0, 255).astype(np.uint8)


def _frame(texture, extra, item, p, t, rng):
    # The horizontal periodic case has an exact alias. A displacement of
    # 17 columns produces the very same observable image as 1 column.
    if item.kind.startswith("periodic"):
        frame = np.roll(texture, int(p[0]), axis=1)
    else:
        matrix = np.float32([[1,0,p[0]],[0,1,p[1]]])
        frame = cv2.warpAffine(texture, matrix, (W,H), flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_REFLECT_101)
    if item.kind in {"foreground","occluder"}:
        left = 102 + (4*t if item.kind == "foreground" else 0)
        frame[333:462, left:left+385] = extra
    if item.kind == "blur":
        frame = cv2.GaussianBlur(frame,(7,7),1.8)
    if item.noise:
        frame = np.clip(frame.astype(np.float32)+rng.normal(0,item.noise,frame.shape),0,255).astype(np.uint8)
    bgr = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    if item.jpeg:
        ok, encoded = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), item.jpeg])
        if not ok:
            raise ValueError("Could not generate test JPEG")
        bgr = cv2.imdecode(encoded, cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    bgr.setflags(write=False)
    return bgr


def challenges(seed):
    for index, item in enumerate(CLIPS):
        texture = _base(seed,item)
        rng = np.random.default_rng(np.random.SeedSequence([seed,317,index]))
        extra = rng.integers(0,256,(129,385),dtype=np.uint8)
        inputs, positions = [], []
        start_ns = (150 + index) * 1_000_000_000
        for ordinal, elapsed in enumerate(TIMES_NS):
            grab = start_ns + elapsed
            now = grab + 9_000_000
            p = tuple(v*ordinal for v in item.step)
            frame = _frame(texture,extra,item,p,ordinal,rng)
            kind = "normal"
            if item.kind in {"foreground", "occluder"}:
                p = None  # multiple image motions, no global answer
            if ((item.kind == "fault" and ordinal == 2)
                    or (item.kind == "censored" and ordinal >= 5)):
                kind, p, grab, frame = "missing", None, None, None
            elif item.kind == "fault" and ordinal == 4:
                kind, p, frame = "bad", None, frame[:200]
            header = f"{grab // 1_000_000_000}.{grab % 1_000_000_000:09d}" if grab is not None else None
            inputs.append(FrameInput(frame, grab, now, header, kind))
            positions.append(p)
        yield Case(item.name, tuple(inputs), tuple(positions), (0,)*len(inputs))
