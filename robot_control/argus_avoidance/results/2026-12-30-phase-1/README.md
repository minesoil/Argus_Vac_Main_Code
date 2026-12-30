# Can Stop interrupt a straight run?

**SIMULATED · HOLD** · PC-only Phase 1 study

Yes, Stop can arrive while the unchanged straight-run controller is preparing a request, and that request can still get through. A second question matters just as much. Did the receiver already have permission to act before Stop?

This folder runs the existing [StraightRun](../../argus_avoidance/v33/straight_run.py), [Control](../../argus_avoidance/v33/control.py) and [scan comparison](../../argus_avoidance/heading_replay.py) with generated inputs. A separate control uses the original private SimMotor. The instrumented version sends immutable records to a test receiver in memory. There is no transport, device selector, network endpoint, new launcher or change to robot code.

## See it on a PC

Use CPython 3.12 with assertions enabled. From the repository's `robot_control/argus_avoidance` directory, choose a new output folder for each run.

```bash
python -B -m unittest -v tests.test_straight_stop_study
python -B -m results.2026-12-30-phase-1.straight_stop_study --out phase1-output
```

Open `phase1-output/REPLAY.html` locally. No server is needed. The paired evidence is in `events.jsonl`. Each event has a case, variant, clock origin, simulated milliseconds and an order number to break ties. Start with **Ordinary Stop**, then compare the two late renewals. Expand a schedule to see the individual events. The tests include regressions that pass by reproducing an unsafe outcome in the unchanged path.

## Three scans and one contested handoff

The first two valid clear scans leave the target at zero. At the third, simulated time 270 ms, the target becomes 10/10. The ordinary control issues six forward updates and returns to zero at 770 ms. The existing watchdog gets that opportunity without a status poll or cleanup. Once stopped, this trial cannot restart.

During a handoff the host holds the same lock Stop needs. The original scan-processing cancellation test pauses earlier, outside this lock. In this experiment an **intent** is the target before sending. A **commitment** is the point where the sender can no longer take it back. The baseline commits at insertion of a frozen request in the fake channel. **Acceptance** is the later moment when the receiver validates the request. Logging a requested Stop before waiting for the host lock exposes their order.

| Time from the start | Unchanged handoff with two dropped Stops |
| ---: | --- |
| 270 ms | The first forward request is accepted. Its receiver permission ends at 620 ms. |
| 360 ms | The host prepares another forward request to renew permission. |
| 370 ms | Stop is invoked. The handler has to wait for the lock. |
| 619 ms | The sender commits the renewal. The receiver accepts it one millisecond before expiry. |
| 619 ms | The renewal reply and both resulting Stop requests are lost. The host reports a fault and zero requested output. |
| 968 ms | The simulated receiver still has a 10/10 target. |
| 969 ms | The receiver checks expiry and clears the target. No Stop reply arrived. |

The 599 ms from notice to observed zero is a deliberately constructed example. A second case transfers the renewal **before** Stop and holds delivery until the same 619 ms. A host-side cancellation rule cannot remove that earlier work.

## What the candidate changes

The [isolated candidate](straight_stop_candidate.py) puts Stop notices, simulated time changes and movement offers in a single ordered list. At insertion the preceding entries already determine the outcome. A prior Stop or an expired source deadline prevents commitment. A later Stop cannot change a commitment that already happened. The original intent remains visible even when withdrawn. The normal authorization, scan geometry, ownership, readiness and expiry logic still runs. This experiment depends on the CPython list append and the explicitly scheduled test clock. A real write could have a different last cancellable instant.

The [fake link](straight_stop_harness.py) distinguishes an undelivered request from a lost reply. It matches synthetic request identities, keeps session epochs, validates sequence and models a 350 ms permission from acceptance. Refusal is exposed to the experiment as an explicit synthetic result. The [reference protocol](../../../firmware/mega/ArgusMega33/Protocol.h) does not send a negative acknowledgement on refusal. The fake does not simulate byte framing, boot changes, counter rollover or measured transport latency. Missing replies are deliberate outcomes with no implied real timeout duration. A candidate withdrawal uses the existing exception path, so a command fault can appear even when cancellation was intentional.

The receiver's permission is independent of the 500 ms host run limit. It expires before processing a new arrival when serviced. An old drive that arrives after a received Stop or at the lease boundary cannot renew the old session. With one outstanding drive, remaining permission R and prompt service, a valid arrival must occur before R. It can add at most another 350 ms from acceptance. With one-millisecond steps, the latest such deadline is R − 1 + 350 ms. This reasoning excludes an outstanding arm, another writer, clock stalls or an unbounded gap before service.

## What remains unresolved

Freshly generated observations of a stationary scene can have the same visible inputs as frozen ranges with new timestamps and sequence numbers. Tiny edits can also pass. The synthetic truth is recorded separately and never provided to the controller. Refusing identical range vectors would also reject legitimate stationary observations and still miss edited copies.

The [schedules](straight_stop_cases.py) separate the time of admission, the original deadline, time spent waiting, commitment, receiver acceptance and host completion. Some edge probes move the host clock by one representable floating-point step while the independent receiver uses an integer tick. Read the labeled source seconds for these probes. The ordering between competing lock waiters after sender release may vary. The experiment does not depend on which one wins.

The replay cannot establish current installed versions, acquisition freshness, a transport bound, physical cutoff, wheel rest or braking distance. No result authorizes real output, powered testing, deployment or autonomous Start.

## What the paired checks showed on 30 December 2026

**SIMULATED · HOLD** · Each version ran the same 88 deliberately chosen schedules. Each row here is scored against one defined observation. They are examples, not independent samples from real use.

| Question | Unchanged | Isolated candidate |
| --- | ---: | ---: |
| Did cancellation stop new commitments in the interruption schedules? | 8 of 15 | 15 of 15 |
| Did a request held before commitment respect the original host deadline? | 4 of 12 | 12 of 12 |
| Did an unconfirmed Stop leave a visible lockout in the loss and reply schedules? | 5 of 6 | 6 of 6 |
| Did the controller refuse relabeled data? | 0 of 2 | 0 of 2 |

In the late-renewal example, the candidate kept the original 620 ms expiry, 250 ms after the Stop call. When the renewal was already committed, both versions reached 969 ms, 599 ms after Stop. One additional case shows that even a host which honors its limit can have a previously committed request accepted after that limit.

A missing Stop message leaves a different receiver state from a missing reply. The unchanged controller faults when the test adapter raises, but accepts a normal return even if that adapter hides a timeout. The candidate requires a new, matched Stop confirmation on every call. It blocks the direct rearm probe after a hidden timeout. StraightRun itself remained single use. This experiment makes no claim about which adapter a physical controller is running.

The handoff checks use the host's stored limits. A separate admission issue remains. Exactly 100 ms expressed as two floating-point timestamps can subtract to slightly less than 0.1 seconds at some clock origins. Values one microsecond either side behaved consistently in the checked cases. No production timing rule was changed.
