# Do the camera and LiDAR see the same time window?

**HOLD · Drive disabled.** This check asks how many accepted LiDAR scans
contain two camera frames that the software could track. Even complete overlap
cannot establish that a wheel moved, stopped or covered a particular distance.

Manual33 is the program that owns the scanner and handles the existing
manual controls. The new check reads copies of its completed scans from
the [private C1 socket](SHARED-C1.md). It also requests pictures from the
camera service already running on the Orange Pi. The [older sensor check](PASSIVE-CHECKS.md)
takes its camera sample after the LiDAR checks finish.

## Run one read-only check

From the package directory on the Pi, with the existing controller stopped
and its local services available, use the project Python environment.

```sh
~/argus/v3-test/.venv/bin/python -EB -m argus_avoidance.v33.onboard_check --profile ~/argus/avoidance/.state/roam.json --manual-socket /run/argus-manual33/c1.sock --manual-cert ~/argus/manual33/private/server.crt --read-cache --brief
```

Omit `--brief` for JSON. All four source options are required. There is no
direct scanner option, service restart or motor command. The check prints
a summary and exits. Images, scan ranges, clock readings and service
identifiers stay out of the report. Ctrl+C cancels the comparison.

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
Setup, service checks and cleanup take additional time.

## Why Start is still on HOLD

Serial data can wait in a buffer before decoding. A camera grab can follow
the exposure. The test compares those two **software times**. Even two
identical views could hide a brief movement away and back. The next
engineering questions are whether the installed sensors can distinguish
a pivot from straight travel, how to measure real travel, and how far the
robot moves after the actual Stop request. A zero command from the Mega
alone cannot answer those questions. Physical Start and powered testing
remain under human supervision.
