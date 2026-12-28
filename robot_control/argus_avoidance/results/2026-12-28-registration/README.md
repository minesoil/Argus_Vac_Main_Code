# When two LiDAR sweeps disagree

**Keep the current registration fit.** The experimental fit returned 11 more matches across 597 simulated pairs. It gained 12 when the simulated robot stayed still and lost one when it moved. Both fits sometimes reported motion at a standstill.

Registration estimates how far the scanner moved between sweeps. Each fit must find a solution in both directions and the two estimates must agree. An extra match helps only if it also places the robot correctly.

## Results with known positions

[All 93 groups in a spreadsheet](matrix.csv) · [Exact aggregate results](matrix.json) · [Experiment](run_matrix.py) · [Pair validation](../../argus_avoidance/v3/registration_study.py)

| Simulated input | Pairs | Current matches | Experimental matches | Both | Current only | Experimental only | Neither |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Moving | 306 | 284 | 283 | 282 | 2 | 1 | 21 |
| Stationary | 291 | 273 | 285 | 270 | 3 | 15 | 3 |
| Total | 597 | 557 | 568 | 552 | 5 | 16 | 24 |

For moving pairs, the largest accepted translation error was 6.282 mm with either fit. The largest accepted heading errors were 0.439° and 0.437° respectively. No accepted fit exceeded the study flags of 12 mm or 0.75°. Error summaries exclude rejected pairs. The CSV leaves missing error statistics blank.

The stationary test uses tighter flags of 5 mm or 0.5°. Each fit crossed one of those limits three times. All six flags came from the doorway with 9 mm simulated range noise. The largest translation errors there were 5.557 mm and 5.739 mm. These flags describe this experiment. They do not measure physical stopping.

### The hard right turn

Each of the six moving cases had 51 pairs. The more demanding combined moves shifted the axle 78 mm forward and 25 mm sideways while turning 5.75° toward that side.

| Simulated room | Right-turn pairs | Current matches | Experimental matches |
| --- | ---: | ---: | ---: |
| Lounge | 17 | 17 | 17 |
| Doorway | 17 | 16 | 17 |
| Dining | 17 | 0 | 0 |

For the opposite combined move, both fits matched 49 of 51 pairs. The room geometry and sideways translation also matter. This comparison alone cannot establish a bias against right turns.

### Reflect the room and repeat

The [mirror experiment](run_mirrors.py) flips the room, furniture, sensor rays, noise and known motion together. For every case it checks an independent raycast against the reflected original before matching. At the simulated 7.5° heading, ray `i` maps to `(14 − i) mod 360` and sector `j` to `(2 − j) mod 72`. Reversing the array without that offset would change the scene.

All 261 pairs of original and reflected trials passed this check. Each room contributed 29 steps at three noise levels. The two sides used the same noise reflected ray by ray. The table counts cases in which one orientation returned a match and its reflection did not.

| Room | Current fit | Experimental fit |
| --- | ---: | ---: |
| Lounge | 3/87 | 4/87 |
| Doorway | 0/87 | 0/87 |
| Dining | 7/87 | 7/87 |
| Total | 10/261 | 11/261 |

In seven of the ten current-fit differences, the reverse solver left its permitted search window. The other three reached the iteration limit. Neither fit accepted a result beyond the 12 mm or 0.75° error flags. These results identify a difference under reflection, without establishing that one turning direction always performs worse.

The [mirror results](mirrors.json) matched on Windows and the Orange Pi. Their canonical JSON digest is `66893155b94326226df9129fadcaf7f496f8096dacfd2b75e3c1eb42a0516ca6`.

## Repeat on a computer

From `robot_control/argus_avoidance`, run the focused tests, a short example and the full comparison.

```sh
python -B -m unittest tests.test_registration_study tests.test_registration_matrix tests.test_registration_mirrors
python -B -m argus_avoidance.v3.registration_study --synthetic
python -B results/2026-12-28-registration/run_matrix.py
python -B results/2026-12-28-registration/run_mirrors.py
```

The short example includes a circular room with no unique orientation. Both fits rejected all four ambiguous pairs. Those examples are separate from the table.

The full comparison uses three room layouts and six fixed moves. Each room gets one noise-free trial per move and eight seeds at each of two noise levels, 3 and 9 mm. The stationary controls use separate random draws and share one noise-free control per room. Repeating noise at the same pose measures sensitivity at that pose. It adds no new room layouts.

The [matcher](../../argus_avoidance/v3/relative.py) has an existing `study_fit` option. It changes how equally close surfaces are ranked, damps fine corrections and allows up to 25 iterations instead of 12. Both variants here receive the same points, sensor pose and reference. Neither changes keyframe spacing. The study rejects stale or overlapping sweeps, clears the reference after bad data and excludes nonconsecutive sequence numbers from the matched pairs.

The Windows and Orange Pi results matched byte for byte after serializing the JSON with sorted keys, compact separators and one trailing LF. The SHA-256 digest is `888e56038388f5170c45769202999d7f91e4e50a3a1e1f23a4e226ce1c525bf6`.

## What the real scanner showed

Three separate windows of 20 point-feed requests yielded 55 comparisons that met both timing checks. One comparison finished too late. A fresh reference followed the delay. Each comparison used the same 72 complete sector minima for both fits, alternating which ran first. The current fit returned 46 matches and the experimental fit returned 53. The 45 shared matches agreed within 12 mm and 0.75°. No independent measurement of chassis movement was available.

The [older recordings](../../V32-LIDAR.md) have 300 rows each. In each recording, 298 of 299 transitions skipped at least one scanner sequence number. The remaining transition had either expired or contained a missing sector. **Zero pairs qualified** for this consecutive-sweep comparison.

A separate trace of [V3.3 replay](../../argus_avoidance/v33/replay.py) explained the first problems. In move 03 the forward fit of rows 6 and 7 oscillated. In move 05 the reverse fit of rows 2 and 3 did the same. Both reversed their correction on all eight late steps and reached the 12-iteration limit. The experimental fit converged on those two examples. Move 04 stopped before matching because row 2 was incomplete. The original recordings stayed private on the Pi.

[Read the passive check](../../PASSIVE-CHECKS.md) · [Find previous builds](../../../INTEGRATION-HISTORY.md)
