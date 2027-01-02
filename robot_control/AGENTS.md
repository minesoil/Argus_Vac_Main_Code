# What would let Argus take one short, controlled drive?

**HOLD · 2 January 2027.** The first missing measurement is the distance
between the ticks on the printed [100 mm bar](argus_avoidance/Argus-Floor-A4.pdf).
Only the PDF dimensions are verified. Check for newer evidence before asking again.

## One question per session

A [five-hour replay](argus_avoidance/PAIR-REVIEW.md#five-hours-of-synthetic-camera-input)
checked report consistency across 7,200 synthetic streams. Braking distance
remained unknown. Do not repeat work to fill an overnight session.

- **Lead** — Name one decision about the real robot. Tell everyone which
  measurement could change it and when to stop.
- **Executor** — Reuse existing evidence. Choose the smallest permitted check
  that can answer the question. Only run more simulations, tune tracking or
  planning, or update dashboards and docs when asked or when doing so
  directly answers that question.
- **Independent reviewer** — Try to disprove the result. Could the same
  readings hide motion, a turn or an old scan?

If no permitted step can change the answer, stop and flag the first missing
input. Report what changed, the evidence, what remains unknown and one next
check. Include failures and uncertainty. Label simulations, stationary
observations and powered tests separately. Keep private records, credentials
and raw sensor data out of Git.

## Evidence needed before reconsidering HOLD

1. **Floor length.** With drive power isolated, use the [measured grid and five agreeing views](argus_avoidance/FLOOR-CALIBRATION.md).
   Keep the camera setup fixed. Remove the temporary sheet. Set an error
   allowance from the required clearance in advance. Choose a separate
   segment with both endpoints clear and inside the calibrated patch.
   Record the estimate before revealing the measured length. Report estimate
   minus reference in mm. Compare absolute error plus uncertainty with the
   allowance. The result covers only that segment in that view. Errors along
   two axes can cancel out.
2. **Fresh scans and motion.** Verify each new acquisition at the sensor.
   A [new label can hide old data](argus_avoidance/results/2026-12-30-phase-1/README.md).
   Use one timeline per run. Independently track axle travel and heading
   throughout. Matching endpoints can hide a round trip. Mark gaps unknown.
3. **Physical Stop.** A separately authorized loaded test must account for
   outstanding commands and control loss. Bound time, travel and turn from
   the first Stop request through independently [observed rest](argus_avoidance/MOTION-AND-STOP.md).
   A zero command or acknowledgement cannot prove rest.

This guidance grants no permission to deploy, power the drive or begin a
new phase. An autonomous run needs a separate decision, verified clearance,
a physical cutoff and a human Start.
