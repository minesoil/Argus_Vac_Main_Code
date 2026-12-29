# When a scan keeps switching between two edges

## 29 December 2026 · Agreed plan

A scan point near a corner can be equally close to both adjoining edges. If the estimate keeps switching between them, the final correction never gets small enough. In [the first investigation](SHARED-C1.md), 16 of 17 failed fits repeated the same two sets of assignments for six steps. Many successful fits switched at least once, too. A tie alone is insufficient evidence for a retry.

Engineering, numerical methods and quality agreed to the following before implementation.

1. Keep the original 12 steps. Only consider a retry after a failed fit of two complete 72-sector scans. Leave successful results, dense scans, missing sectors and the study mode alone.
2. Confirm that the same points are still in range, the selected edges alternate A–B–A–B–A–B, each switching pair shares an endpoint, and the position estimate actually returns to its earlier value every two steps.
3. Start halfway between those estimates. When the closest spot lies past the end of a switching edge, measure to the endpoint. Give the fit at most six more steps. Require the original convergence, geometry, motion window and two-way checks.
4. Compare the exact same inputs, including moving and stationary examples with known answers. Reject changes to old successes, additional false motion, new errors above the existing limits or new disagreements in mirrored scenes.
5. Verify the read-only observer on the Pi with real scan timing. Compare against the original matcher on identical samples. Keep manual33 as the only C1 owner. Do not arm, drive or claim floor coverage.

## Review before field testing

The first implementation passed both sets of known positions. Independent review still found two cases that needed tighter checks. A single early drift could slip through if only the last three returns were inspected. A point might also pick a different edge after the retry starts. The final design checks **all four** returns in six estimates. The endpoint correction applies only to the original two edges at their shared end. The limit is one retry per call to `align`. A single scan can require more than one call.

The field comparison uses the read-only stationary launcher, with the previous build kept separately. The new observer processes real scans as they arrive. On the Pi, the original code then receives the same scan objects and recorded tick times in memory. This separates differences in alignment from changes in what the scanner sees. Only the live run measures processing time. The comparison also checks the exact old and new output on every non-self alignment requested by the new observer. Raw ranges stay out of the report.

We planned 16 consecutive short observation windows, retaining incomplete windows. If fewer than three new pair matches occurred, the plan allowed a second set of 16. One pass means 12 fresh scans and 11 consecutive matches. A window ending early cannot show what either matcher would have done on later scans.

## Keep a tiny correction from becoming a false movement

A wider test with noisy scans found two new estimates above 5 mm in a stationary dining room. These became repeatable [regression tests](tests/test_cycle_recovery.py), using seeds 716016 and 716332. A retry now counts only if **both directions** estimate at most 5 mm of translation and 0.5° of rotation. If any check fails, the caller gets the original rejection. This cap applies only to a recovered fit. A successful ordinary fit, including a 20 mm movement in the test, keeps its original result.

For a code walkthrough, open [relative.py](argus_avoidance/v3/relative.py). Follow `align` into `_solve`, then `_cycle_retry_seed` and `_finite_segment_terms`. Draw a dot 3 mm to the right and 4 mm above the end of a line. Its distance to that end is 5 mm by Pythagoras. Measuring to the infinite line instead would ignore part of that distance. Correcting toward the common endpoint gives either adjoining edge the same answer when the dot falls past that end. The midpoint only starts a retry. The solver must still settle by itself.

## Offline evidence

From `robot_control/argus_avoidance`, run these with the project Python environment.

```sh
python3 -B -m unittest tests.test_cycle_recovery
python3 -B results/2026-12-28-registration/run_cycle_check.py
```

Each row uses the same scenes and the same inputs for both algorithms. The second row uses different noise seeds. Each matrix has 291 stationary and 306 moving examples. The mirror check counts 261 pairs of reflected scenes, with two fits per pair. The ordinary result matched the previous [88b5ac6](https://github.com/minesoil/Argus_Vac_Main_Code/commit/88b5ac6) source on all 2,238 inputs.

| Noise seeds | Matrix matches before → after | Stationary matches before → after | Mirror matches before → after | Stationary errors over 5 mm or 0.5° before → after |
| --- | --- | --- | --- | --- |
| Original | 557 → 571 | 273 → 287 | 428 → 428 | 3 → 3 |
| Held out | 551 → 572 | 265 → 286 | 426 → 426 | 3 → 3 |

The 35 extra matches were all stationary. No previously accepted fit changed. No accepted result exceeded the study's general error limit of 12 mm or 0.75°. The **three existing stationary flags per set remain**, as do 10 and 8 existing mirror disagreements. The check fails if it adds any. When both sides were deliberately set to use the old rules, the check failed on both sets with `matrix.no_gains`, as intended.

A separate stress check of 2,850 synthetic pairs preserved 2,723 existing successes and 74 rejections. It gained 48 stationary and five small-motion matches with no new errors beyond the applicable limits. Both noisy counterexamples were rejected. These checks assess scan alignment with known answers. They cannot establish that the wheels actually moved or stopped.

The first focused Windows run had 174 tests, 11 platform skips and no failures. The isolated Orange Pi copy passed all 114 selected tests, including the Linux socket checks. The running controller, service configuration and verified backup were left intact.

## Real C1 results · 29 December, 17:17–17:19 Taipei

**The updated observer completed 13 of 16 windows. The previous code matched all 12 scans in 5 of those 16 windows on replay.** All five of those windows also passed live. Eight additional windows passed with the change. These are short observations in one scene, with no independent movement measurement.

| Windows | Live complete | Old code matched all 12 on replay | Scan requests | Live scans accepted | Non-self alignment calls | Extra matches |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1–7 | 6 | 1 | 81 | 80 | 139 | 9 |
| 8–9 | 1 | 0 | 24 | 23 | 40 | 4 |
| 10–16 | 6 | 4 | 83 | 78 | 145 | 5 |
| Total | 13 | 5 | 188 | 181 | 324 | 18 |

The same scan can be compared with both the first and previous scan. Of 324 calls on the updated observer's path, 14 forward and four reverse failures became matches. All other individual results were identical. The largest recovered translation was about 2.49 mm and the largest recovered rotation was about 0.122°. These numbers are estimates. No accepted live position crossed 5 mm or 0.5° from the initial reference. The longest navigation call took 70.738 ms. The oldest scan after processing was 242.471 ms, within the 300 ms limit.

### Account for the three incomplete windows

- **7 and 9** ended with `unavailable` after seven and ten consecutive registrations. The private socket gave no record. Its Stop checks can refuse a request for several reasons, so the precise cause is unknown. Each time we ended the batch, verified Stop and began a new window for the remaining count. We kept both failures.
- **12** reached five consecutive registrations. A reverse fit against the previous scan failed to settle. The observer could not confirm a stationary chassis independently and ended with `reacquisition_exhausted`. No substitute measurement was provided.

Replay used the same original timestamps and only the scans actually delivered to navigation. We counted a replay as complete only when it had 12 accepted `matched` ticks. We did not extrapolate missing scans or measure live timing for the older code. The 18 recovered calls exceeded the three-call threshold, so no second set of 16 was needed.

A separate run of the ordinary command without diagnostic hooks passed with 12 fresh scans, 11 consecutive registrations and 504–512 nodes per scan. Maximum age was 142.923 ms. This extra run is outside the 16-window comparison.

## Final checks · 17:21–17:22 Taipei

We added two end-to-end checks using the same pair of synthetic stationary scans. With no wheel measurement, [Navigation.tick](argus_avoidance/v33/navigation.py) matched the scans without a drive proposal or coverage credit. With a conflicting 40 mm measurement, it returned `HOLD` and `motion_disagreement`. The position stayed unchanged. A separate test checks a third edge that shares the same endpoint. Removing the edge-pair check in memory made that test fail.

The expanded Windows run passed 274 tests with 13 skips. All 116 selected tests passed on the Pi. The final Pi copy's navigation and sensor source files matched the live comparison copy byte for byte. A second ordinary command from that final copy also returned 12 accepted scans and 11 consecutive matches, with a maximum age of 207.693 ms. Both ordinary commands are separate from the paired results.

In a separate offline check, cancellation arrived while navigation was waiting for a second stationary reading. It cleared the tentative position, skipped alignment, left the map unchanged and stayed cancelled on the next tick. The [Mega protocol host test](../firmware/mega/ArgusMega33/tests/host_check.cpp) also passed its Stop, old-command rejection and command timeout checks on the computer. These tests cannot measure physical stopping time.

### What is installed

The read-only observer runs from a separate tested package on the Pi. The previous package is still available. No service restart or controller update was needed for this fix. Run the [shared C1 command](SHARED-C1.md) from the updated package directory. A pass still reports **HOLD** and `drive_enabled: false`.

Manual33 remained the sole scanner owner, with the bridge inactive. The controller reported Stop confirmed and zero wheel commands before and after sampling. No motion command, proposal or coverage credit was issued. Drive power was reported off. Physical heading, distance, obstacle response, loss-of-control cutoff and loaded stopping still require independent supervised evidence. **Autonomous Start remains on HOLD.**

The next engineering check requires an independent record of travel, turning and standstill for each scan. The [existing replay tool](V33.md#navigation-replay) can compare that evidence by sequence number. The live observer supplies `measurement=None`. A zero command tells us what the controller requested. We still need a measurement of how far the chassis rolled.
