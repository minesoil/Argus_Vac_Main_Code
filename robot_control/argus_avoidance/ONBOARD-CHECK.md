# Do the camera and LiDAR see the same time window?

**HOLD · Drive disabled.** This check asks how many accepted LiDAR scans
contain two camera frames that the software could track. Even complete overlap
cannot establish that a wheel moved, stopped or covered a particular distance.

**30 December follow-up.** [See why one scan recovered and another missed](ONBOARD-PAIRS.md).
The new JSON report shows consecutive frames, timing uncertainty and
tracking interruptions. The temporary test copies were removed after the
comparison. The earlier Pi command below still uses the older report.

**Startup comparison.** The [two startup settings](#does-a-200-ms-camera-lead-help)
covered 80 and 90 of 144 scheduled scans. The lead missed the agreed
targets. Keep the default immediate read.

Manual33 is the program that owns the scanner and handles the existing
manual controls. The new check reads copies of its completed scans from
the [private C1 socket](SHARED-C1.md). It also requests pictures from the
camera service already running on the Orange Pi. The [older sensor check](PASSIVE-CHECKS.md)
takes its camera sample after the LiDAR checks finish.

## Run one read-only check

The verified copy on Argus is separate from the installed controller.
This command runs one check from an SSH session on the project Pi.
It requires the existing controller to report Stop.

```sh
cd ~/argus/v3-test/onboard-c872e238/suite && ../../.venv/bin/python -EB -m argus_avoidance.v33.onboard_check --profile ~/argus/avoidance/.state/roam.json --manual-socket /run/argus-manual33/c1.sock --manual-cert ~/argus/manual33/private/server.crt --read-cache --brief
```

Omit `--brief` for JSON. All four source options are required. There is no
direct scanner option, service restart or motor command. The check prints
a summary and exits. Images, scan ranges, clock readings and service
identifiers stay out of the report. Ctrl+C cancels the comparison.

The normal check samples the C1 cache as soon as the camera worker is
ready. The optional `--camera-lead-ms 200` comparison gives the camera
200 ms before the first cache request. It waits for a fixed time even
when tracking is poor. It never searches for a good frame. The three
seconds include the camera process startup and any lead. Stop checks and
cleanup surround acquisition and add time to the command.

## Read the result

| Field in the short report | How to read it |
| --- | --- |
| LiDAR | A complete window needs 12 accepted scans, one reference and 11 consecutive matches. The existing [stationary checks](MOTION-AND-STOP.md) still apply. |
| Camera | A tracker follows small details in the lower part of a picture. Darkness or a plain floor can leave too few details. The first failed attempt is numbered from 1. |
| Scans with a tracked pair | Both grabs, including the time uncertainty of each, fit inside one scan. A scan with several good pairs still counts once. |
| Uncertain | A pair might fit, but no pair is certain to fit. |
| Missing | No tracked pair can fit. The first cached scan can end before camera sampling starts. It stays in the count. |
| Peak image shift | The largest displacement between tracked pictures, in pixels. A shoe crossing the picture can cause this. It has no direct conversion to robot travel. |

A failed controller or service check, incomplete LiDAR window, broken
clock, lost timeout protection or cancellation withholds the entire
comparison. The report preserves the sensor counts it obtained. A single
bad frame breaks the track. A later pair can count after a fresh reference.

JSON adds detail. `lidar.reason` explains the scan result. Check
`camera.capture_counts`, `camera.flow_counts` and `camera.failed_attempts`
to tell a missed image from a failed track. `overlap.sweeps` shows each
scan in order. A scan with a proven pair may also have ambiguous pairs.
`overlap.counts.ambiguous_pairs` counts each uncertain pair once, even if
it could belong to either of two adjacent scans. `overlap` is null when
the comparison is unavailable.

Use `overlap.startup_timing` to find a startup gap. Zero is when the main
program received the camera worker's ready signal. A negative
`first_scan_start_ms` means that the cached scan was already underway at
that point. The two bounds for the first reference and first tracked
pair describe grab timing, even if that pair spans a scan boundary.
`budget_remaining_after_last_scan_ms` shows the time left at the last
accepted scan.

Each scan includes a count of frames that could fit and a separate count
of frames that definitely fit. Only the latter contribute to
`definite_frame_reasons`. A `clustered` result means the tracker found
details in too small an area of the image to trust the fit. That can
happen in a scan that also has a good pair. It does not by itself explain
every missing pair.

An exit code of 0 means at least one pair was observed without a recorded
camera failure. One covered scan and eleven missing scans can still give
code 0. Check the coverage counts. Code 1 includes failed checks, no
confirmed pairs or a recorded failure alongside confirmed pairs. Code 2
means the arguments were invalid. No exit code authorizes a drive.

## Follow the code

1. [Check the stopped session](argus_avoidance/v33/onboard_check.py).
   The existing launcher checks the private profile, socket owner, manual
   service, inactive bridge and stopped controller. It checks the controller
   and service again after observation. A different Stop session, scanner
   generation or camera service invalidates the result. These checks are
   snapshots of controller state.
2. [Read the two clocks](argus_avoidance/v33/onboard_camera.py).
   The camera labels each grab using the Pi's RAW clock. The scanner uses
   the Pi's monotonic clock when its software decodes serial data. The
   program repeatedly reads one clock, the other, then the first again.
   It finds observations on both sides of the reported grab, allowing for
   how many digits the camera printed. This gives a time range on the
   scanner's clock without guessing a fixed offset.
3. [Compare time ranges](argus_avoidance/v33/overlap.py).
   Try a scan from 0 to 100 milliseconds and two grabs at 20 and 60 ms.
   With 2 ms of uncertainty on either side, the ranges are 18–22 and
   58–62 ms. Both fit. With the first range at −10 to 30 ms, the answer
   becomes uncertain. A grab exactly at 100 ms belongs to the next scan.
4. [Keep the readers independent](argus_avoidance/v33/camera_session.py).
   A separate camera process allows the scanner to finish even when a
   picture gets stuck. Only timing and quality records cross into the
   parent. No files of raw pictures or scans are created.

The scan budget remains 12 attempts in three seconds. The socket gets at
most 150 ms per request. A scan more than 300 ms old after processing is
rejected. Camera work has a separate limit of 100 attempts or three
seconds, with 100 ms per request and a 50 ms freshness limit. A gap over
60 ms breaks a track. Reading the same cached timestamp adds no evidence.
A repeated image crop with a new timestamp is marked as a possible freeze.
The controller and service checks have their own time limits.

### Trace one line of Python

Start with `_inside` in [overlap.py](argus_avoidance/v33/overlap.py).
Why does the left side use `<=` while the right side uses `<`?

```python
return sweep.started <= frame.earliest and frame.latest < sweep.finished
```

Try a grab exactly at the shared boundary between two scans. The first
scan excludes that instant and the second includes it. The same picture
cannot get credit on both sides. The [boundary test](tests/test_onboard_overlap.py)
uses three grabs to check this rule.

## First comparison on the Orange Pi

On 29 December 2026, [9c11ee2](https://github.com/minesoil/Argus_Vac_Main_Code/commit/9c11ee2f974b869868d1539615f5d4d6fb5dc710)
ran in a separate directory on the Pi. The existing manual service owned
the C1 throughout. These were 24 separate windows. We used the order
A B B A B A A B three times to alternate between conditions. A is the
LiDAR-only command and B also reads the camera.

| Result | LiDAR only | LiDAR and camera |
| --- | ---: | ---: |
| Complete LiDAR windows | 11 / 12 | 11 / 12 |
| Accepted scans across all attempts | 135 / 136 | 138 / 143 |
| Median of the maximum ages after processing | 183.326 ms | 184.737 ms |
| Worst age after navigation | 235.400 ms | 224.757 ms |

Window 16 in B ended with `navigation_stopped` after six accepted scans.
Its partial counts earned no overlap. Window 17 in A stopped on an
incomplete sweep after three accepted scans. The similar completion counts
in this small sample cannot establish identical performance.

Out of the 132 scans in the eleven complete B windows, **86 contained a
confirmed pair, one was uncertain and 45 were missing**. The first scan
had no confirmed pair in any window. The second had a pair in just two.
Of the 110 remaining scans, 84 had a confirmed pair. Counting multiple
pairs in the same scan, there were 152 confirmed pairs across all eleven
windows.

Across all twelve B windows there were 125 clustered fits. The largest
tracked image change in a complete window was 1.28 pixels. These are
camera observations. No drive trial occurred.

## Does a 200 ms camera lead help?

**Keep the immediate start.** On 30 December 2026 in Taipei the optional
lead improved the total count by ten scans. It missed both targets set
before the test. We wanted at least six first scans with a pair and at
least eleven complete LiDAR windows, with no loss of later coverage or
completed windows. These targets were for comparing software settings.
They do not authorize a drive.

[The tested build](https://github.com/minesoil/Argus_Vac_Main_Code/commit/c872e2383fdd23a5514ab34907f5ff2cd1ec8cae)
used the same three-second budget for both settings. We ran the order
immediate, lead, lead, immediate, lead, immediate, immediate, lead three
times. Each setting got twelve windows of twelve scheduled scans. An
incomplete window earned zero covered scans. The first comparison above
used a different build and is kept separate.

| Result | Immediate | 200 ms lead |
| --- | ---: | ---: |
| Complete LiDAR windows | 10 / 12 | 10 / 12 |
| First scans with a confirmed pair | 0 / 12 | 4 / 12 |
| Later scans with a confirmed pair | 80 / 132 | 86 / 132 |
| All scheduled scans with a confirmed pair | 80 / 144 (55.6%) | 90 / 144 (62.5%) |
| Uncertain scans in complete windows | 3 | 8 |
| Scans with no possible tracked pair in complete windows | 37 | 22 |
| Oldest result after processing | 220.129 ms | 247.552 ms |
| Least time left at the last accepted scan | 1,567.458 ms | 1,320.910 ms |

![Coverage for every scheduled scan, including four incomplete windows](ONBOARD-TIMING.svg)

In tests 14 and 20, the immediate reader accepted ten of twelve scans.
Test 16 with the lead received no usable reply after two accepted scans.
In test 19, navigation stopped after three accepted scans. These four
windows are the red rows. No camera pair from those rows received credit.

**What changed.** In the complete immediate windows, the first scan
started 103–187 ms before the camera worker's ready signal reached the
main program. With the lead, it started 22–93 ms after that signal.
Being ready does not guarantee a usable picture. In test 8 the first
tracked pair finished before the first scan started. A later pair fit.

**What still failed.** In the ten complete immediate windows, 13 scans
had fewer than two possible frames. Across the ten complete lead windows,
all 30 scans without a confirmed pair included a clustered fit. So did
64 of the 90 scans with a confirmed pair. A useful next question is
whether the only available consecutive frames lose tracking because
their details are concentrated in one small area. Keep the current
image-quality checks while investigating.

**Verification.** The final Windows run passed 1,057 Python tests with
15 platform skips. The browser and C++ host checks passed. The Pi passed
all 275 focused tests, including the six Linux-only cases in that package.
The 50 staged files matched the tested Git revision. The command refused
to start either reader with an absent trust certificate. The controller
reported the same stopped session throughout each comparison. All
observations left the diagnostic on HOLD. The installed manual controller,
firmware and motor commands were unchanged.

## Why Start is still on HOLD

Serial data can wait in a buffer before decoding. A camera grab can follow
the exposure. The test compares those two **software times**. Even two
identical views could hide a brief movement away and back. The next
engineering questions are whether the installed sensors can distinguish
a pivot from straight travel, how to measure real travel, and how far the
robot moves after the actual Stop request. A zero command from the Mega
alone cannot answer those questions. Physical Start and powered testing
remain under human supervision.
