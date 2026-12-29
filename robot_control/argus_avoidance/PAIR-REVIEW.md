# Pair diagnostic review and evidence

30 December 2026, Taipei time · [Findings and example](ONBOARD-PAIRS.md) ·
[Source and tests](https://github.com/minesoil/Argus_Vac_Main_Code/commit/635cc2b05c2e67615566df0e262dd40b434ab4a8)

**HOLD throughout.** No motor commands, powered tests, firmware writes,
service restarts, installed code changes or website changes. The physical
power switch was outside the software's view.

## 00:38–00:41 · Recount and design debate

**Change the tracker or explain its decisions first?** Clustered features
looked like a likely cause because all 30 uncovered scans in the earlier
lead study included a clustered fit. The same indication appeared in 64 of
90 covered scans. The saved summaries lacked frame order. We kept the
immediate default, tracker, quality thresholds and all acquisition limits.

Recounted the [two older series](ONBOARD-CHECK.md) separately from 48 saved
summaries. An initial count of 12 complete C1-only windows missed the partial
record at window 17. Requiring 12 accepted scans and a complete stationary
result corrected it to 11. In any comparison with the camera, an incomplete
LiDAR window earns zero out of its 12 scheduled slots.

| Older build and condition | Complete windows | Accepted / attempted | Covered / scheduled | Uncertain / missing in complete windows |
| --- | ---: | ---: | ---: | ---: |
| 9c11ee2 · C1 only | 11/12 | 135/136 | No camera | — |
| 9c11ee2 · Combined | 11/12 | 138/143 | 86/144 | 1 / 45 |
| c872e23 · Immediate | 10/12 | 140/144 | 80/144 | 3 / 37 |
| c872e23 · 200 ms lead | 10/12 | 125/131 | 90/144 | 8 / 22 |

The first combined build found 152 definite pairs in 86 covered scans.
The immediate and lead arms covered 0/12 and 4/12 first scans, then 80/132
and 86/132 later scans. **Individual past pairs remain unknown.**

**Count failures or keep the order?** A rejected fit can be followed by a
new reference and a good fit in the same scan. A good fit split across
two scans covers neither. We kept a list of consecutive observations and
classified it with the same timing predicate as the existing counter.

## 00:41–00:50 · Code and independent review

The [combined check](argus_avoidance/v33/onboard_check.py) adds
`overlap.pair_diagnostics` only to verified comparisons with a ready time.
Its short report stays unchanged. If `overlap` is null, no pair explanation
or timing credit is available.
If a comparison error coincides with cancellation, the report says
`cancelled` and withholds the comparison.

| Field | Interpretation |
| --- | --- |
| `attempts` | Ordered capture status and original flow. Only bounded frames receive a local number, effective reason and relative millisecond bounds. |
| `scans` | Local scan numbers and decode bounds relative to receipt of the camera-ready signal. |
| `consecutive_pairs` | Adjacent local frame numbers and the second frame's effective tracking result. |
| `possible_scans` | Both grabs could fit in strict time order. Includes any definite scan. An empty list can mean the pair crosses a boundary or lies outside the window. |
| `definite_scan` | Both complete grab ranges are inside one scan. A rejected fit can have definite timing. Only a `tracked` pair can cover it. |

A duplicate poll supplies no frame and preserves adjacency. A failed or
unbracketed capture breaks adjacency. `possible_freeze` marks a repeated
crop with a new time. `initial` and `gap` start a new reference.
`unpaired_after_capture_error`, `without_reference` and `raw_gap` explain
why an apparent track cannot count. A tracked pair can be possible in two
scans and still count only once as ambiguous. Timing uses unrounded bounds
with the start included and finish excluded.

The initial field name collided with a certificate privacy assertion. We
adopted `definite_scan` and kept the assertion. The first Windows suite
loaded a draft test that expected a different fault message in two changed
identity cases. The corrected test expects `Arm unconfirmed`. Review also
called for a missing Stop reply and explicit capture of errors from the
Stop thread. Both checks now run in [the manual tests](tests/test_manual33.py).

**What does Stop prove?** [Protocol.h](../firmware/mega/ArgusMega33/Protocol.h)
disarms, clears the sequence and targets, and advances the epoch unless
exhausted. [The sketch](../firmware/mega/ArgusMega33/ArgusMega33.ino)
sets both stepper speeds to zero before sending the reply. The [host test](../firmware/mega/ArgusMega33/tests/sketch_check.cpp)
observed the order with fake motors and verified stale Drive rejection and
the 349/350 ms lease boundary. The lease depends on the loop running.
It is not a bound on physical stopping time.

[Manual33](argus_avoidance/v33/manual.py) checks a cached Stop and the USB
link for status. A board reset behind a still-present adapter can leave that
snapshot unchanged. Before arming, the separate identity check rejects a
changed boot or epoch. A Drive acknowledgement at lease expiry cannot
renew the session. In the Python-only test we replaced the motor's Stop
method with a stub that returned no confirmation and left the output
unchanged. The controller zeroed its target, withheld Stop confirmation
and refused both a stale Drive and a fresh arm. The
[joint test](PAIR-REVIEW.md#when-stop-has-no-reply) below separates a
lost request from a lost reply.

## Offline verification of 635cc2b

- Windows selected 1,085 Python tests. 1,070 passed and 15 platform-specific
  tests skipped. Two browser suites and five C++ host programs passed.
- In the Pi's separate test area, 260 diagnostic tests and 61 offline tests
  passed, including the 15 Windows skips. These counts overlap the PC suite.
  USB tests used pseudoterminals, motor tests used fakes and network profile
  tests used temporary files.
- Both computers matched all earlier comparator fields on 3,410 synthetic
  timing cases and 2,000 generated windows with 101,000 attempts. The timing
  check also enumerated strictly ordered grab times independently.
- Injecting eight control, interlock and timestamp faults at 17 virtual
  ticks gave 136 faults. All requested zero from that tick onward and
  withheld stop proof. Four in-memory test mutations also triggered the
  expected assertions. No firmware was flashed.
- A counterexample limits the claim. Identical synthetic point sets with
  advancing IDs and plausible ages can produce a forward proposal inside
  [StraightRun](argus_avoidance/v33/straight_run.py). It uses a simulated
  motor with physical drive disabled. Plausible metadata alone cannot prove
  that a scene was freshly measured.

## 00:50–00:58 · Cost and field comparison

**Time whole commands or identical inputs?** We measured both. Whole
commands include process creation and cleanup. To measure reporting cost
alone, we alternated the order on identical synthetic data and timed the
comparison plus JSON encoding for 100 paired repetitions per size after
four warm-ups. The median paired cost on the Pi was 0.795 ms for 48 frames
and 1.607 ms for 100. The comparator JSON grew from 3,912 to 15,301 bytes
and from 5,474 to 28,828 bytes. The first benchmark harness mixed frame
types from two imports. Rebuilding each frame in its own module fixed the
harness without changing any values or product code.

The temporary archive separated the two diagnostic copies from control
fixtures. An early packaging check caught a test importing the manual
server. A Windows loopback test also needed two static fixtures. Both
stayed in the offline folder. The Pi verified all 104 exported files before
the comparison and again after it. No controller module was part of either
sensor package.

Before collecting data we fixed the order below, with four windows per
arm, no replacements and no lead. Each command required trusted stopped
state on both sides. The surrounding checks compared the manual and camera
service identities, Stop epoch, inactive bridge, socket, profile and
certificate across the series. Lost timeout protection or any failed guard
would reject the comparison and end sampling. A second incomplete LiDAR
window with the same failure reason would end sampling. A partial camera
report in a complete LiDAR window is a valid measurement of missing pairs.

**00:58:10–00:58:29.** A is the earlier c872e23 diagnostic. B is 635cc2b.
`Y` means covered, `?` uncertain and `-` missing. All seven complete
windows reported partial camera observations. Each arm had one late or
future camera attempt. No failed window was replaced.

| Window | Arm | Accepted | Scan order | Oldest recorded result (ms) | Budget left at last accepted scan (ms) | Whole command (ms) |
| ---: | --- | ---: | --- | ---: | ---: | ---: |
| 1 | A | 7/12 | Navigation stopped | 148.562 | 2,096.760 | 1,943.058 |
| 2 | B | 12/12 | `-YYYYY-YYYYY` | 174.844 | 1,602.726 | 1,908.729 |
| 3 | B | 12/12 | `---YYYYY--YY` | 191.600 | 1,611.201 | 1,950.168 |
| 4 | A | 12/12 | `-YYYYYYYYYYY` | 175.297 | 1,595.593 | 1,917.501 |
| 5 | B | 12/12 | `--?YYYYYYY-Y` | 259.133 | 1,596.976 | 1,928.239 |
| 6 | A | 12/12 | `-Y-YY-YYY-YY` | 134.849 | 1,610.427 | 2,001.273 |
| 7 | A | 12/12 | `--YYYY-YYYYY` | 218.762 | 1,579.516 | 1,947.741 |
| 8 | B | 12/12 | `---YYY-YYYYY` | 186.668 | 1,610.934 | 1,940.979 |

The 300 ms check applies to each processed result. The largest **retained**
age does not bound discarded results. In an offline test of the
[observer](argus_avoidance/v33/sweep_shadow.py), a 299 ms terminal result
appeared in the maximum. A 301 ms result was discarded and the maximum
stayed at the prior 120 ms. Both reported `navigation_stopped`. Window 1's
terminal age and exact failure cause cannot be recovered from this record.
No timing violation was established.

## 01:00 · Handoff

The Windows Git export used CRLF. Every staged file matched that export
exactly. Converting the stored Git files from LF to CRLF reproduced all
104 files and all 102 Python syntax trees matched. The older Pi copy
matched all 28 canonical runtime files separately. The temporary files
were removed. Trusted Stop and identity checks still agreed.

The on-disk manual server, exporter and previous USB transport matched
their earlier field digests. The running service reported zero restarts.
The tighter [USB reply deadline](argus_avoidance/v33/mega.py) remains a
separately tested change. See [the limits of Stop evidence](MOTION-AND-STOP.md).
Autonomous Start remains on HOLD.

To repeat the focused software checks without connecting to Argus, run
the following from `robot_control/argus_avoidance` in the reviewed checkout.

```bash
python3 -B -m unittest -q tests.test_pair_diagnostics tests.test_manual33
```

The published evidence contains no raw camera images, scan ranges,
credentials or private connection settings.

## 01:23–01:45 · From pictures to reports

The first camera tests stopped at the collector. The report tests supplied
prepared rows. Two [new integration tests](tests/test_pair_pipeline.py)
feed generated native JPEGs through the actual decoder, tracker, collector
and report, with fake service inputs, scan times and clocks. A repeated
crop after a gap stayed suspect. A broken JPEG reset the reference while
a duplicate poll preserved it. A fixture initially touched a scan boundary.
The collector rounds its timing bounds outward. Moving the test boundary
10 ms earlier made this a definite case. No timing rule changed.

Four deliberate in-memory changes each failed a new assertion. They kept
a stale reference, dropped a reference on a duplicate, forgot a repeated
crop or erased the new reference label. A build comparison alone can miss
an error shared by both builds.

### When Stop has no reply

The [Python test](../firmware/mega/ArgusMega33/tests/check_stop_link.py)
now exchanges the actual protocol bytes with the
[host sketch fixture](../firmware/mega/ArgusMega33/tests/sketch_fixture.cpp).
Python and the host sketch exchange bytes through local pipes. The serial
adapter, stepper objects, memory and clock are simulated. This tests the
repository version of the client. It makes no prediction of hardware lag.

| Simulated case | Host confirmed Stop | Step rates at host return | 349 ms after Drive | 350 ms after Drive |
| --- | --- | --- | --- | --- |
| Request and reply delivered | Yes | Zero | Zero | Zero |
| Request lost | No | Nonzero | Nonzero | Zero |
| Request terminator lost | No | Nonzero | Nonzero | Zero |
| Reply alone lost | No | Zero | Zero | Zero |
| Request arrived after host timeout | No | Nonzero | Zero | Zero |
| Reply available 1 µs before deadline | Yes | Zero | Zero | Zero |
| Reply first available at deadline | No | Zero | Zero | Zero |
| Reply scheduled 1 µs after deadline | No | Zero | Zero | Zero |

Drive was accepted at virtual 10 ms. The host requested Stop at 50 ms
and waited at most 150 ms on the simulated link. The delayed request
arrived at 230 ms. The separate 350 ms lease starts at the last accepted
Drive, and the sketch must run its loop to enforce it. The rate columns
refer to software commands. None measures wheel speed.

**Did the missing reply ever exist?** Before dropping the reply, the test
checks its identity, sequence, zero targets and both rates at print time.
Suppressing the print first causes the test to fail as intended.

**Could the sketch just be rejecting a duplicate?** A first check replayed
a previously used Drive after expiry. An independent reviewer proposed
testing the next unused sequence sooner. In 16 matched controls, that next
frame was accepted without Stop and refused after acknowledged Stop,
before the old lease would have expired.

The [maintained suite](../check_offline.py) passed on a clean export of
[e0325f0](https://github.com/minesoil/Argus_Vac_Main_Code/commit/e0325f0ddd12f214bea807fb17e404bba7d2b082).
Windows ran 1,087 Python tests, with 1,072 passes and 15 platform skips.
Both browser suites, the five earlier C++ checks and the 64 joint Stop
cases passed. The 64 cases cross the eight rows, four signed wheel inputs
and two clock origins, one crossing the millisecond counter rollover.
The earlier Pi checks covered the 15 Windows skips. The additional tests
ran on the PC only.

### Which scans were connected?

This follow-up used only the four recorded candidate windows. Form a
sequence by joining accepted pairs that share an endpoint frame. Label
each sequence with the scans containing at least one of its definite
tracked pairs. Count an adjacent boundary only once even if several pairs
support it. An uncertain scan contributes no definite pair.

| Window | Both scans covered | Same sequence | Separate sequences |
| --- | ---: | ---: | ---: |
| 2 | 8 | 2 | 6 |
| 3 | 5 | 1 | 4 |
| 5 | 6 | 4 | 2 |
| 8 | 6 | 1 | 5 |
| **All** | **25** | **8** | **17** |

The other 19 boundaries lacked coverage on at least one side. In all
17 separate cases a clustered fit and a reference reset appeared between
the credited pairs. The longest run of covered scans was seven. A single
sequence of successful fits covered at most three in a row.
[See the four windows](ONBOARD-PAIRS.md#can-two-covered-scans-share-one-track).
The [image tracker](argus_avoidance/v33/camera_motion.py) selects features
again on each step. These data cannot establish continuous odometry.

## 01:46–01:52 · When the collector returns after its deadline

A PC stream took 3,007.654 ms to return during a synthetic test with a
three-second acquisition budget. Elapsed time alone cannot identify
which stage delayed that return. We tested the decisions separately
using virtual clocks, generated JPEGs and fake scan packets.

| Virtual input | Cases | Result |
| --- | ---: | --- |
| Second camera read, six delay locations | 30 | 13 observed, 17 rejected as late or future |
| Grab 1 µs before, at or 1 µs after the limit, arriving 3 ms later | 3 | All rejected |
| Receipt, navigation or callback on one scan | 15 | 3 early controls, 12 deadline terminations |
| Same three delays on scan 12, with a known pair in scan 1 | 15 | 3 early controls kept the pair, all 12 late or exact cases withheld comparison |

The [camera sampler](argus_avoidance/v33/camera_health.py) checks
timing at receipt, decode, fit and image statistics. An earlier capture
that passed those checks can still be delivered after the cutoff. No
grab at or after the cutoff earned a pair in these cases. There is no
guarantee that the whole process exits in three seconds.

**A count of 12 is insufficient.** Four delayed callbacks left the
[observer](argus_avoidance/v33/sweep_shadow.py) with all twelve scans
and a time-limit termination. The [stationary check](argus_avoidance/v33/stationary_shadow.py)
classified the window as partial. The combined check withheld overlap,
including the otherwise valid pair in scan 1. These PC tests do not
establish sensor or USB latency.

## 02:31–02:33 · Can an invalid capture identify a broken picture?

No. A valid 51 ms old JPEG and a malformed 3 ms old JPEG both produced
`invalid_capture`. Only the second reached the decoder. In both cases
the next frame became a fresh reference. Their outer grabs were 55 ms
apart. With a valid middle image at either 3 or 49 ms old, all three
frames joined and two pairs counted. The test used virtual clocks and
native generated pictures throughout.

The [header check](argus_avoidance/line_preview.py) can reject stale
metadata before the decoder runs. The [sampler](argus_avoidance/v33/camera_health.py)
maps both errors to the same status. This explains why the status
cannot identify a single cause in aggregate results.

## 03:34–03:36 · Which clock starts the manual request limit?

The [HTTP handler](argus_avoidance/v33/server.py) records when it
starts processing a request. The [manual controller](argus_avoidance/v33/manual.py)
checks the elapsed time before the identity lookup. In a fake test
with a 20 ms lookup, an input admitted at 99 ms returned at 119 ms.
An input already 101 ms old was refused before the lookup.
The controller checks a separate 350 ms limit after the operation.

We also tested four nominal ages at ten synthetic clock origins.
All ten 99.999 ms inputs were admitted. All inputs at 100.001 ms and
101 ms were refused. At exactly 100.000 ms, three floating-point
differences rounded below the strict limit. The original test at
time zero correctly rejected equality for its inputs.

This is a deterministic numerical boundary effect. The counts do
not estimate a field failure rate. These tests used only a fake motor
and no Drive requests. Exact equality should be reviewed before
reusing this gate for autonomous operation. No controller behavior
or timing policy changed.

## Five hours of synthetic camera input

From 01:29:21 to 06:32:47 Taipei the PC checked **7,200 distinct
streams** and **719,989 polls** with 324 generated 640 × 480 JPEGs.
Each stream gave two paired comparisons on adjacent 12-scan intervals.
They shared the same camera history. All **14,400 comparisons**
preserved every previous field, including HOLD and disabled drive.
The combined 24-scan check matched the individual scan statuses and
total credited pair count. In each 12-scan comparison both known
synthetic grab times of every definite pair fell within its scan.

| Control | Passed | Inconclusive |
| --- | ---: | ---: |
| Clear the reference after a malformed image | 7,178 | 22 |
| Keep the reference after a duplicate poll | 7,157 | 43 |
| Flag a repeated crop despite a new timestamp | 7,197 | 3 |
| **All** | **21,532** | **68** |

A missing input or unsuitable timing made a control inconclusive.
No stream was replaced. The first pilot stopped on a nonadvancing
Windows clock. A four-stream pilot passed with a higher-resolution
PC clock injected for the test. Production timing stayed unchanged.

The full design crossed six source rates, three scene types, four
interruption patterns, five nominal delivery ages, four synthetic
clock rates and five scan phases. The source was in memory. There
were no additional Pi or sensor observations.

| PC elapsed time | Median | 95th percentile | Maximum |
| --- | ---: | ---: | ---: |
| Collector return, ms | 2,518.790 | 2,552.352 | 3,007.654 |
| Added comparison and compact JSON time per 12 scans, ms | 0.5801 | 1.3072 | 13.0324 |

Three streams returned `time_limit` and 7,197 returned
`acquisition_limit`. Those labels cannot tell us the exact number
of calls that returned after three seconds. The second row compares
the two report calculations on identical inputs with alternating
order. Mean encoded size grew from about 3,324 to 17,340 bytes.
The timing excludes capture and transmission. These PC results
cannot replace field measurements or prove a tracking improvement.
