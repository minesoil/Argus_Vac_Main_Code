# What the stationary check can prove

29 December 2026 · V3.3 · **HOLD**

The robot has three different sources of information. The LiDAR estimates
where the robot is by matching the room between scans. The Mega can confirm
that it set both speed commands to zero. An independent measurement would
tell us how far the robot actually moved or turned. The shared scanner gives
us the first, and a controller status check can give us the second. The
third is still missing on the live path.

## Plan and checks

1. Check the existing stopped scan cache at fixed times. Keep every failure.
2. Challenge the movement and Stop checks with known bad inputs offline.
3. Test the corrections in a separate directory on the Orange Pi. Leave
   manual33 in charge of the scanner and leave motor control unchanged.
4. Report a new set of short windows separately from the earlier ones.
   Never join scans across a gap or grant permission to drive.

## 1. Compare the whole window

Twelve good scans give one starting point and eleven comparisons. They can
all match while the estimated position drifts. Imagine going 4 mm to the
left of the starting point and then 4 mm to the right. Both positions are
within 5 mm of the start, yet the distance between them is 8 mm.

[The observer](argus_avoidance/v33/sweep_shadow.py) checks each new position
against all earlier positions and the origin. It uses the shortest turn
between two headings. In stationary mode it ends the check if any pair
exceeds 5 mm or 0.5°. These are software limits. Sensor noise or a poor scan
match can also cross them. The report gives the largest differences, without
saving a map or the individual positions. The estimate that trips the limit
appears in the maximum but earns no accepted scan.

| Read this field | What it means |
| --- | --- |
| `reason` | Only `stationary_observations` describes a complete window. |
| `counts` | Expect 12 accepted scans and 11 consecutive registrations for a complete window. |
| `stationary` | Check `count`, `max_translation_mm` and `max_rotation_deg`. |
| `same_stopped_session` | With the certificate option, the same stopped controller session answered on both sides of the window. This is a pair of snapshots. |
| `status` and `drive_enabled` | Every result stays `HOLD` with drive disabled. |

If the robot changes control sessions, a scan goes missing, the estimate
drifts too far or the controller cannot be verified, keep the failed window.
The [shared scanner guide](SHARED-C1.md) explains the individual reasons.

### Why compare both scan numbers and times?

Manual33 keeps just the newest completed scan in memory. Suppose the first
scan finished 98 ms before we asked for it. With one scan every 100 ms, the
second will appear in 2 ms and the third in 102 ms. Sleeping for another
100 ms and waking 3 ms late would skip the second scan entirely.

For the manual cache only, the [launcher](argus_avoidance/v33/stationary_shadow.py)
can shorten the next wait when the scan finished at least 60 ms before it
was served and took at most 105 ms to acquire. A poll it moves earlier
allows at least 40 ms after receipt for the exporter. The original schedule
still applies when it would already poll sooner. The 150 ms request budget
and 300 ms age limit stay unchanged. An actual skipped number still ends
the observation. An empty reply also ends it.

The [C1 reader](argus_avoidance/c1.py) assigns numbers only to revolutions
it publishes. A short or damaged revolution can disappear between scans 2
and 3 while their numbers still look fine. For two adjacent intact scans,
the same clock reading ends one and begins the next. Both stationary launch
paths now check that exact shared boundary, starting with the second scan.
The [reader test](tests/test_c1_continuity.py) shows a 65-point revolution
leaving a 125 ms hole after the data travels through the same encoding and
decoding as the real scanner. The observer reports `timestamp_gap` before
navigation processes the later scan. Older recordings and generic observer
tools can use different timing conventions and retain their previous behavior.

## 2. Compare two ways of measuring travel

In [Navigation.tick](argus_avoidance/v33/navigation.py), imagine the scanner
reports a 20 mm move five times, while a separate instrument measures 30 mm
each time. Each 10 mm difference fits inside a 12 mm tolerance. At the end
the two estimates are 50 mm apart. The code now checks both the latest step
and the total position, with limits of 12 mm and 0.75°. It keeps the separate
estimate when the scan reference changes or a match fails.

The [offline replay](argus_avoidance/v33/replay.py) expects one independent
reading per scan in increasing sequence order. A reading covers the interval
since the previous tick. A stopped reading must also fit the 5 mm and 0.5°
bands. While stopped, small measurement jitter does not accumulate as travel.
A gap breaks the evidence needed to count cleaned floor. A new accepted
stationary reference is required before later movement can earn credit.
Recovery uses two consistent stationary matches and cannot erase a conflict.
The shared observer supplies no independent movement data and earns no coverage.

## 3. Check what Stop means

[The USB client](argus_avoidance/v33/mega.py) starts its reply clock before
writing the command and checks it after reading and decoding. In the fake
20 ms test, the final byte at 19.9999 ms passed. At 20, 20.001 or 39 ms it
failed. A short read timeout limits waiting for one byte. Scheduling and a
blocked link can still delay the program. A late Drive reply cannot confirm
Stop. The [offline stopping study](STOP-STUDY.md) also rejects a confirmation
number going backward or a gap in the measurements.

The [sketch test](../firmware/mega/ArgusMega33/tests/sketch_check.cpp)
compiles the actual Arduino loop with fake motors, serial input and memory.
It starts with nonzero speed commands and records both speeds at the instant
the Mega prints its Stop acknowledgement. It then checks that rearming alone
keeps both commands at zero and an old Drive message cannot restart them.
In a separate session the simulated clock advances to 349 ms after a Drive,
then to 350 ms. On that last tick both commands must be zero before either
motor is serviced. This tests which command runs first at the deadline.
It cannot tell us how often the real board gets a chance to run that check.

The Mega can set the requested speeds to zero while the wheels still coast.
The actual distance to rest, response to loss of control, heading, independent
travel and available clearance remain unverified. This check never starts a
run or changes the live controller.

## Read the tests

From `robot_control/argus_avoidance` on a development computer, these tests
use stored examples, a fake clock and fake devices.

```sh
python3 -B -m unittest tests.test_mega33 tests.test_navigation33 tests.test_replay33 tests.test_protected_straight
python3 -B -m unittest tests.test_sweep_shadow tests.test_stationary_shadow tests.test_shared_stationary tests.test_stopped_state
```

Try tracing [the stationary test](tests/test_sweep_shadow.py) through
`check_stationary_pose`. Find the two positions that make the maximum grow
and the line that returns `stationary_pose_change` before the count increases.
