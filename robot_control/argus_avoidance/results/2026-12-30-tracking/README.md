# V33 offline tracking comparison

Run from `robot_control/argus_avoidance` using the project Python environment with NumPy and OpenCV.

```bash
python -B -m results.2026-12-30-tracking.compare --seed 3012
python -B -m unittest tests.test_tracking_study tests.test_tracking_scores tests.test_tracking_challenges tests.test_tracking_batch
```

The comparison uses development seed 3012 by default and prints summaries and three repeated-pattern examples. It generates its own images in memory and needs no recordings. To inspect the simpler scene recipe and per-step JSON, run `python -B -m results.2026-12-30-tracking.study --seed 3012`. OpenCV and NumPy versions can affect numerical results.

Both methods see the same generated 640 × 480 pictures, capture headers and timing. The V33 onboard tracker uses the bottom 160 pixels. Positive x points right, and positive y points down. The experiment keeps the fitting and reference policy fixed. The grid candidate keeps up to 15 globally qualified corners in each of eight regions, up to 120 corners overall.

Each clip starts with a reference. Every subsequent scheduled slot counts as one opportunity, including missing, malformed, repeated or recovery slots. An immediate fit joins neighboring slots. A fit that bridges a duplicate poll has its own count. Two methods share a fit only when both endpoints match. The difference between the estimated and generated shifts is measured in pixels. Unknown shifts stay unknown. This applies to clips with independently moving layers or to pairs without a ground-truth match.

The study flags errors over 0.5 px and still-image estimates over 0.25 px. A loss is a fit accepted only by the current selector on the same endpoints. An affine fit can pass its internal checks and still be wrong. In the 16-pixel periodic pattern, generated shifts of 1 and 17 pixels produce identical picture pairs. For the brighter-patch clip, the command shows the earliest fit over the error flag threshold, preferring a fit accepted only by the grid. If no fit crosses the threshold, it shows the first pair. Estimates and errors are shown for the displayed endpoints.

## Reproduce aggregate scores

```bash
python -B -m results.2026-12-30-tracking.batch --family recipe --partition development
python -B -m results.2026-12-30-tracking.batch --family recipe --partition reserved
python -B -m results.2026-12-30-tracking.batch --family challenge --partition reserved
```

Choose either `recipe` or `challenge` and explicitly select `development` or `reserved`. Both development batches use seeds 3012–3015. The reserved recipe batch uses 48 fixed seeds and the reserved challenge batch uses 24. The command uses one OpenCV thread, generates all inputs locally, and checks the seed order, clips and slot counts before printing one JSON object. Each clip has its own reference and recovery timeline. Error statistics pool individual known pixel errors. Recovery medians use observed virtual milliseconds and report censored episodes separately.

## Held-out results on 30 December 2026

Current selector baseline `490eec5`. Python 3.12.4, NumPy 2.5.2 and OpenCV 4.14.0 with one thread.

| Reserved set | Seeds × clips | Scheduled transitions | Adjacent fits, current / grid | Fits gained / lost by grid | Known errors over 0.5 px, current / grid |
| --- | ---: | ---: | ---: | ---: | ---: |
| Recipe | 48 × 11 | 2,496 | 1,632 / 1,824 | 237 / 45 | 0 / 0 |
| Challenge | 24 × 16 | 2,688 | 1,836 / 2,230 | 394 / 0 | 162 / 214 |

Each selector also bridged 48 duplicate polls in the recipe set. Those fits are counted separately from adjacent fits. In the challenge set, 336 accepted fits per selector had no single known shift because the images contained mixed motion. Neither selector triggered the still-image flag in either set.

A separate scene-level recount found that all 45 recipe losses were accurate fits before a scene cut. Of the 394 extra challenge fits, 52 exceeded 0.5 px error. Six came from pure repeats and 46 from the repeating pattern with bright highlights. The grid stays offline because its extra coverage includes these wrong estimates and it loses accurate fits before a cut. The batch command reports aggregate scores. The scene-level breakdown comes from the separate recount.

The images and clocks are simulated. Pixel shifts do not establish wheel travel, clearance, reliable stopping or a safe autonomous run. Argus stays on **HOLD**.
