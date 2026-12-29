# Why did camera tracking miss a LiDAR scan?

**30 December 2026 · Autonomous Start stays on HOLD.** The new report explains
which camera frames fit inside a scan. It does not measure wheel travel,
prove rest or unlock a motor. Manual33 kept the scanner throughout. The
installed software and website were left unchanged.

[Engineering decisions and test record](PAIR-REVIEW.md) ·
[Earlier timing study](ONBOARD-CHECK.md) ·
[Reviewed software](https://github.com/minesoil/Argus_Vac_Main_Code/commit/635cc2b05c2e67615566df0e262dd40b434ab4a8)

## One warning, two outcomes

In stopped window 2, scans 7 and 12 each contained four camera grabs.
Both had a `clustered` rejection. The tracker found details in too small
an area to trust the fit.

![The last two camera frames failed in scan 7 and succeeded in scan 12](ONBOARD-PAIRS.svg)

- **Scan 7 missed.** Frames 20–21 failed. Frame 22 became the new reference.
  Frames 22–23 failed too. The earlier good pair 19–20 crossed the boundary.
- **Scan 12 recovered.** Frames 39–40 failed. Frame 41 became the new
  reference and frames 41–42 tracked successfully. The scan counted once.

A clustered rejection entirely inside the scan appeared in **19 of 33
covered scans** and **7 of 15 uncovered scans**. Six covered scans had a
later successful pair after such a rejection. Counting warnings alone
would hide those recoveries.

## Why 15 scans lacked a confirmed pair

| Evidence in the candidate report | Scans |
| --- | ---: |
| No bounded camera frame could fit. All four were first scans. | 4 |
| Only one bounded frame could fit. | 3 |
| In-scan attempts showed clustered rejections and fresh references, with no tracked pair. | 6 |
| The only pair ended at a fresh reference, so there was no fit to count. | 1 |
| A tracked pair might fit, but the first grab straddled the start. | 1 |
| **Total without a confirmed pair** | **15** |

These are observations about software timing and tracking. They cannot
identify a physical cause such as lighting or wheel slip. The last row is
window 5, scan 3. The scan started at +3.770 ms relative to camera readiness.
Frame 1 could have arrived between +0.277 and +4.601 ms. Even with a good
track to frame 2, the first grab could have preceded the scan.

**Could more precise clocks recover the other scans?** With the same
frames, accepted fits and scan boundaries, exact grab times within the
recorded bounds could raise the count from 33 to **at most 34 of 48**.
Of 80 accepted fits, 56 definitely fit a scan and 22 could fit none.
The two uncertain pairs were frames 1–2 above and window 2 frames
15–16. The latter might fit scan 6, which already counted. This bound
does not predict what a different capture schedule would produce.

## Can two covered scans share one track?

Sometimes. The four candidate windows had 44 boundaries between adjacent
scans. At 25 of those boundaries, both scans contained a definite tracked
pair. Only **8 of 25** had a sequence of accepted fits connecting those
pairs without a restart.

![Window 5 has seven consecutive covered scans in groups of three, three and one. Scan 12 was also covered.](ONBOARD-CONTINUITY.svg)

In window 5, every scan from 4 to 10 counted. A sequence through frames
4–14 covered scans 4–6. The next sequence, frames 18–27, covered scans
7–9. Frames 29–30 covered scan 10. Counting seven consecutive covered
scans hides the two interruptions. Scan 12 brought the window total
to eight.

Each link requires consecutive accepted fits that share an endpoint
frame. A fit can cross a scan boundary and link two pairs without earning
either scan credit itself. The tracker selects features again for each
fit. A link cannot establish that the same physical feature stayed in
view or that Argus travelled a measured distance.

## Did reporting add delay?

Eight separate stopped windows ran in order A B B A B A A B. A used
[c872e23](https://github.com/minesoil/Argus_Vac_Main_Code/commit/c872e2383fdd23a5514ab34907f5ff2cd1ec8cae).
B used the new report. Both started immediately.

| Result | A · Previous | B · With pair detail |
| --- | ---: | ---: |
| Complete LiDAR windows | 3/4 | 4/4 |
| Covered / scheduled scans | 28/48 | 33/48 |
| Covered / scans in complete windows | 28/36 | 33/48 |
| Largest recorded scan age | 218.762 ms | 259.133 ms |
| Least time left at last accepted scan | 1,579.516 ms | 1,596.976 ms |
| Median whole command | 1,945.400 ms | 1,934.609 ms |

Window 1 stopped navigation after seven accepted scans and earned no
coverage. The comparison changes direction if we drop its 12 scheduled
slots. The builds saw different inputs. **This does not show better tracking
or a faster sensor reader.**

On identical **synthetic** inputs on the Pi, comparing and encoding the
extra detail cost a median **0.80 ms for 48 frames** and **1.61 ms for 100**.
That work happens after acquisition. All eight commands finished within
three seconds. The largest recorded scan age was 259.133 ms, below the
300 ms limit. The age of the last result in window 1 is unknown because
the summary can omit a discarded result.

## A short Python lesson

A pair needs two checks. Are both grab times definitely inside this scan?
Did the tracker actually accept the pair?

```python
covered = any(
    pair["tracking_reason"] == "tracked" and pair["definite_scan"] == scan
    for pair in details["consecutive_pairs"]
)
```

Here `details` is `report["overlap"]["pair_diagnostics"]` from a valid JSON
comparison, and `scan` is a local number from 1 to 12. Try 7 and 12 in
window 2. `any` gives one yes or no even if several pairs succeed. This
is a way to read the result. The existing [coverage calculation](argus_avoidance/v33/overlap.py)
still makes the decision. [Follow the tests](tests/test_pair_diagnostics.py).

## Before the first autonomous run

In the [joint Python and Mega test](PAIR-REVIEW.md#when-stop-has-no-reply),
losing the request and losing only its reply both left the host unable to
confirm Stop. Only the second case had already set both simulated step
rates to zero. The installed USB client still predates the tighter reply
deadline tested separately. A stopped status can also reflect a cached
acknowledgement.

An [overnight PC study](PAIR-REVIEW.md#five-hours-of-synthetic-camera-input)
preserved the previous fields in all 14,400 paired comparisons. It also
left 68 controls inconclusive. The separate manual request tests found
rounding differences at exactly 100 ms. Review that boundary before
reusing the check for autonomous operation.

An autonomous run still needs an independently checked distance and turn
estimate, reliable scan matching and heading, a reviewed control path that
stops on lost evidence, and supervised verification of obstacle clearance,
cutoff, control loss and loaded braking from the actual Stop request to rest.
The power switch position could not be verified in software.

**Next measurement.** Under supervision with drive power isolated, use the
fixed camera to estimate one independently known floor distance left out of
calibration. Use two clear endpoints inside the
[measured patch](FLOOR-CALIBRATION.md). Record the error in millimetres,
or mark it unknown if either point cannot be located. A correct length
tests that segment alone. Errors in two directions can cancel.
Physical Start stays with the operator.
