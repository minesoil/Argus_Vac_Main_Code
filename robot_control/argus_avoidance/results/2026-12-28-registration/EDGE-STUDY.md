# Why the mirrored LiDAR fits differ

**Keep the current fit.** With two changes together, the matcher made the same accept-or-reject decision on both sides of every reflected scene in this study. It also rejected 30 previously accepted pairs in the original experiment and 26 in the repeat.

[Original experiment](README.md) · [Driver](run_edge_study.py) · [Tests](../../tests/test_registration_edges.py) · [First run](edges-known.json) · [Repeat](edges-held.json)

## What changed

The matcher joins neighboring returns into short line segments. The current length limit depends on the distance to the first endpoint. Reflect the room and the other endpoint comes first. The **both endpoints** experiment keeps a segment only if it passes the length limit in both directions.

A second choice comes up near a corner. Two segments can be equally close to a point. **Residual ties** favors the segment whose extended line passes closer to the point. This changes the fit step only. The separate check for ambiguous rotations keeps its existing rule.

The [driver](run_edge_study.py) loads private copies of the matcher. All four runs use the same 12-iteration limit and no damping. The driver checks the order and content of the point clouds before comparing results. It also checks the original baseline against the saved matrix and mirror results.

## What we gained and lost

Each run has 306 moving pairs and 291 stationary pairs. A loss is a pair only the current fit accepted. A gain is a pair only the alternative accepted. The last column counts a different experiment, in which the matcher accepted a scene on one side and rejected its reflection on the other.

| Noise draws | Fit | Matches / 597 | Stationary / 291 | Lost | Gained | False motion | Mirror disagreements / 261 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Original | Current | 557 | 273 | 0 | 0 | 3 | 10 |
| Original | Both endpoints | 553 | 270 | 12 | 8 | 2 | 5 |
| Original | Residual ties | 547 | 265 | 17 | 7 | 3 | 17 |
| Original | Both changes | 540 | 259 | 30 | 13 | 2 | 0 |
| Repeat | Current | 551 | 265 | 0 | 0 | 3 | 8 |
| Repeat | Both endpoints | 551 | 265 | 9 | 9 | 3 | 5 |
| Repeat | Residual ties | 540 | 256 | 17 | 6 | 1 | 7 |
| Repeat | Both changes | 539 | 252 | 26 | 14 | 1 | 0 |

False motion counts accepted stationary fits that exceeded 5 mm or 0.5°. No accepted fit exceeded the broader 12 mm or 0.75° study limits in either experiment. Rejected pairs have no error measurement.

On the **527 original pairs** accepted by both the current and combined fits, the 95th percentile translation error went from 4.014 to 4.004 mm. Heading error went from 0.199° to 0.207°. On **525 repeat pairs**, those figures went from 3.812 to 3.799 mm and from 0.185° to 0.198°.

The repeat changes the random noise in the same three rooms. Noise-free cases recur. A [corner with an exact tie](../../tests/test_registration_edges.py) can still select different normals when the segment order reverses. The zeroes in the last column describe the tested scenes only.

## Run it offline

From `robot_control/argus_avoidance`, run the tests and then the two comparisons.

```sh
python -B -m unittest tests.test_registration_edges
python -B results/2026-12-28-registration/run_edge_study.py
python -B results/2026-12-28-registration/run_edge_study.py --held-out
```

The commands print JSON. The saved reports use sorted keys, two-space indentation and a final LF. Windows and the Orange Pi produced identical SHA-256 digests in that format.

| Report | SHA-256 |
| --- | --- |
| Original | `e126d39b08b388e889fde12751d03cfa42e75a810688fb87756ba432b07920c2` |
| Repeat | `3131d185489d77cf7589096347352c6e91df76aeb1707917ad975775459c36a7` |

All inputs were simulated. The robot’s navigation code and installed controller stayed unchanged.
