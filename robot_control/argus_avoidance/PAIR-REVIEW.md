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
renew the session. When a fake Stop reply was lost, the target became zero
even as the last fake motor output stayed nonzero. The controller withheld
Stop confirmation and refused both a stale Drive and a fresh arm.

## Offline verification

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
