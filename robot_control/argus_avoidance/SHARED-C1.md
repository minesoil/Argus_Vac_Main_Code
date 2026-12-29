# Using the C1 while manual33 is running

**29 December 2026.** The [movement and Stop checks](MOTION-AND-STOP.md) add a limit on how much the estimated position can change during a stationary window. The earlier [alignment check](CYCLE-CHECK.md) completed 13 of 16 windows. The [final test](MOTION-AND-STOP.md#29-december-field-checks) completed 10 of 12 windows. Manual33 keeps control of the scanner. The separate observer needs no service restart.

## 29 December 2026 · Step 1 · Check ownership and timing

The code checkout and GitHub main both started at `1fb3883`. Manual main was `08eda37`. The last recorded field check found manual33 active and the bridge inactive. Drive isolation was unconfirmed. The direct launcher correctly stayed on HOLD.

The C1 is like a camera with one cable. Only manual33 should read that cable while it runs. Its phone view drops the original scan times and point count. The existing [private exporter](argus_avoidance/v33/sweep_export.py) can instead copy the latest revolution from memory into a local Unix socket, a connection between two programs on the Pi. The exporter is off by default. No internet or phone endpoint is needed.

Plan
1. Enable the existing exporter by explicit service configuration. Keep the installed USB path, camera, Stop logic and driving code unchanged.
2. Add a read-only choice to the [stationary launcher](argus_avoidance/v33/stationary_shadow.py). Check the service identity, private socket and saved mounting position. Never open a second scanner if anything fails.
3. Test the shared path and refusal cases offline, then independently review. Record installation and real observations separately.

Windows baseline for the stationary, observer and exporter tests ran 40 cases with five Linux skips. The local WSL disk was unavailable. No hardware was exercised.

## Step 2 · Connect navigation to the shared scan

The optional [service drop-in](systemd/argus-manual33-shared-c1.conf) sets `ARGUS_C1_SWEEP_SOCKET` without replacing the installed startup command. The explicit `--sweep-export-socket` argument takes precedence. It gives the service account a private directory under `/run`. This file has no effect until installed. The camera, motor controller, planner, calibration and default startup stay unchanged.

With `--manual-socket`, the launcher reads the saved profile and checks that manual33 is active with a valid process ID and the old bridge is inactive. Without `--read-cache` it checks the socket file and returns without connecting. The `--confirm-drive-isolated` flag applies only to direct serial acquisition and is rejected in shared mode. During sampling, the Linux kernel identifies the sending process. The reader checks the user, process ID and mounting details. It checks the service and socket again at the end. This branch cannot fall back to serial access.

A request that arrives early may see the same cached revolution twice. The reader waits within the original 150 ms request budget for a new one. Each scan still has to finish navigation within 300 ms of its start. The observer gets no wheel measurements. Its output stays HOLD with drive disabled.

## Step 3 · Compare the actual installation

The normal SSH command failed. The existing project helper then authenticated successfully. On the Pi, manual33 was running and the bridge was inactive. The installed copy lacked the optional export code and had two different HTTP buffering settings. The C1 reader, sensor, USB, control and server modules matched the repository. The installed command includes a legacy option and has its own restart settings. This is why the drop-in leaves the command and existing overrides alone.

Independent review identified two ways to misread a pass. Another configured port could have the same mounting position, and a leftover socket file can still have the right permissions. The shared reader must check the configured C1 port on the stream. Its default precheck inspects files and service state only. A successful precheck cannot establish a live connection.

## Step 4 · Verify the stopped session

The manual exporter checks the controller's cached Stop acknowledgement, both zero commands, no session, no fault, a connected USB link and no pending Stop. If a control lock is busy the reader leaves immediately. It never polls the Mega. It waits for a whole revolution that began **after** the Stop acknowledgement. A new arm and Stop changes the stream ID even if another local program reads first. Any change during a sample breaks the sequence.

The local manual format adds the configured C1 port. The private client checks that port and the saved mounting position. A matching port identifies the configured path, not the physical calibration. Only the same Pi user can connect. Socket permissions are 0600 in a 0700 directory. No raw data or controller session token enters the report.

Windows ran 93 focused cases with 11 Linux skips. The Orange Pi ran all 93 and passed, including real Unix sockets with fake scans. A separate 47 checks passed on the field copy retaining the installed HTTP settings. An earlier test of the direct reader with fake data timed out when the test stopped publishing fresh sweeps. A focused rerun and the final full set passed. The real scanner was never opened by these tests.

## Step 5 · Prepare the field copy

The existing controller reported Stop confirmed, both commanded speeds zero and USB connected. Justin reported drive power off. The original controller file, unit and override were backed up separately and compared byte for byte on the Pi. The two new files were absent. The combined service configuration passed `systemd-analyze verify`. Before activation, the shared request returned `invalid_endpoint` as expected. The controller remained active with no restarts.

The Pi needs administrator authentication to install its service setting and restart. Keep the password on the Pi. The drop-in enables only the private local socket. Loading it reconnects the controller and restarts the LiDAR. It sends no Arm or Drive command. The manual controller still accepts manual commands from authorized clients, so keep it stopped during observation.

## Step 6 · Activate once and read the result

Use the matching field release on the Pi. The installer verifies file checksums and the existing backup, requires a stopped controller and an inactive bridge, and checks Stop again after authentication. It adds only the exporter, updated manual module and an optional systemd drop-in. It verifies their contents and requests one service restart. It then checks Stop, performs the precheck and records the scan report locally. A failed scan leaves the controller on its ordinary manual path. It never commands a wheel test.

In the first installer rehearsal the temporary home path was set too late. Two files were briefly written in the installed code folder. The original manual module was restored byte for byte with its permissions, and the added export module was moved out. The running process and service settings stayed unchanged. The corrected rehearsal checked all destinations before writing. Installation, a deliberately interrupted installation and rollback then passed in a temporary folder. The first activation attempt stopped before any service change. The authenticated installation and results are recorded below.

For a separate observation **after** activation, use the matching package directory and the existing project interpreter. Keep drive power off and the robot stopped. Omit `--read-cache` for the file and service precheck alone.

```sh
~/argus/v3-test/.venv/bin/python -EB -m argus_avoidance.v33.stationary_shadow --profile ~/argus/avoidance/.state/roam.json --manual-socket /run/argus-manual33/c1.sock --read-cache
```

| Report | What it tells you |
| --- | --- |
| `precheck_only` | The files and service state look right. No connection was attempted. |
| `services_not_verified_manual_socket` | The expected controller and bridge states could not be confirmed. |
| `invalid_endpoint` | The socket is absent, changed, belongs to the wrong process or lacks private permissions. |
| `unavailable` | No usable scan was offered. This can happen during a manual session, a pending Stop or a stale scan. |
| `invalid_packet` or `profile_changed` | Check the installed exporter, configured C1 port and mounting values. |
| `generation_changed` or `manual_service_restarted` | The sample crossed a change in control or service identity. |
| `incomplete`, `sequence_gap`, `socket_timeout` or a stale scan | Save the reason, counts and timing. Do not combine separate attempts. |
| `timestamp_gap` | The next scan number was correct, but its start time did not join the previous finish. The C1 reader can discard a damaged revolution before numbering it. |
| `stationary_pose_change` | Two estimated positions in the window differ by more than 5 mm or 0.5°. Inspect the maxima in `stationary`. |
| `controller_stop_unverified` | At least one required controller status check failed. |
| `controller_session_changed` | The stopped controller session changed across the window. |
| `stationary_observations` | 12 fresh observations, one reference and 11 consecutive matches, all inside the stationary limits, with no drive proposal. |

In the updated observer, add `--manual-cert ~/argus/manual33/private/server.crt` to the `--manual-socket` and `--read-cache` command to check the controller. It reads the Pi's fixed HTTPS status endpoint before and after sampling. It requires Stop confirmed, both wheel commands zero, automatic limit zero, the guard latched, a connected Mega and a real manual-only controller in the same session. Without that option there is no extra status read or `same_stopped_session` field. If the last check fails, the scan counters and `termination` preserve what happened during sampling.

The result remains **HOLD**. Read `reason` before interpreting the exit code. Successful stationary observations show that the data flowed for one short window. They cannot verify heading, travel, wheel slip, obstacle protection, cutoff or braking under load. Keep physical Start with the operator.

### Follow the code

Start in [run](argus_avoidance/v33/stationary_shadow.py). Follow the branch for `manual_socket` through [read_record](argus_avoidance/v33/sweep_shadow.py). The first scan is the reference, so 12 scans give 11 comparisons. In the [offline tests](tests/test_shared_stationary.py), look for the case that supplies scan 3 immediately after scan 1. The observer stops at the gap because it cannot tell what happened in scan 2.

## Step 7 · Live activation on 29 December 2026

The Pi started the updated manual33 at 16:48:06 Taipei time. The installed manual and exporter files matched the tested field copy of [3c90ab1](https://github.com/minesoil/Argus_Vac_Main_Code/commit/3c90ab1f7954d2078cd26e46c3ceba21581dd9a4), which retains the previous camera buffering settings. The original service and override still matched their backups. The private directory and socket had modes 0700 and 0600. The old bridge remained inactive. The camera reported online.

The controller reported Stop confirmed, USB connected and both wheel commands zero before and after installation. The new process stayed active through all samples with zero automatic restarts. Drive power was reported off. No Arm, Drive or autonomous Start was sent.

## Step 8 · First real scans through manual33

Each row is a separate observation from the running C1. The original test counted 12 consecutive published scans. The first is the reference, which leaves 11 pairs to compare. The timestamp and drift checks came later.

| Taipei time | Accepted scans / attempts | Consecutive matches | Oldest scan after navigation | Result |
| --- | --- | --- | --- | --- |
| 16:48:10 | 0 / 1 | 0 | — | No usable scan at startup |
| 16:48:23 | 9 / 12 | 8 | 185.893 ms | Reverse comparison with the previous scan failed |
| 16:48:33 | 12 / 12 | 11 | 226.461 ms | Clean stationary sample, 508–512 nodes per scan |
| 16:48:37 | 6 / 11 | 5 | 202.320 ms | Reverse comparison with the previous scan failed, then recovery stopped |
| 16:48:40 | 8 / 12 | 7 | 222.060 ms | Reverse comparison with the reference scan failed |

**The shared connection works. Registration is intermittent.** One of the four samples that received scans met all criteria. The longest reported age was below the 300 ms limit. The other three started losing matches when the reverse alignment failed to settle. Why the startup request was unavailable is unknown.

The code compares scans in both directions. If one direction fails, it refuses to use the estimated position. Recovery needs an independent measurement that the chassis is stationary. The observer supplies no such measurement. The later recovery messages describe the response to the first problem. They tell us why the observer stayed on HOLD.

All observations remained on **HOLD**. The first clean sample matched 12 published scans with consecutive numbers. That version could miss a revolution discarded before numbering. Braking distance, independent wheel motion, heading and obstacle protection remain open.

## Step 9 · Why some real scans failed to match

At 16:50 Taipei time we took two separate diagnostic samples using the same reader. The first reached three consecutive matches before failing. The second reached one. Both eventually stopped the observer. These two samples were for diagnosis and are separate from the four standard windows above.

On the Pi, we ran the [unchanged alignment calculation](argus_avoidance/v3/relative.py) again on selected pairs from these samples. Only counters and solver results were saved. The scan points stayed in Pi memory.

| Comparison | Steps before settling or stopping | What the last corrections did |
| --- | --- | --- |
| First diagnostic, accepted pair | 4 forward, 5 reverse | Settled in both directions |
| First diagnostic, rejected forward fit | 12 forward | Switched between about +0.0155° and −0.0155° |
| Second diagnostic, accepted pair | 5 forward, 5 reverse | Settled in both directions |
| Second diagnostic, rejected reverse fit | 5 forward, 12 reverse | Switched between about +0.0277° and −0.0277° |
| Second diagnostic, another rejected forward fit | 12 forward | Switched between about +0.0219° and −0.0219° |

The matcher makes small corrections to line up two views of the room. A successful fit settles on one answer. Each rejected fit kept switching back and forth for all eight late comparisons and ran out of its 12 steps. Those angles are changes to the estimate inside the calculation. They do not measure wheel drift or chassis motion.

The communication problem is resolved for the installed service. These examples identify one reason a stationary sample can fail even when its timing is good. They cannot show why every earlier comparison failed. No threshold, planner, calibration or braking behavior changed. Keep autonomous Start on HOLD.

## Step 10 · Find what flips between corrections

On 29 December from 17:02 to 17:03 Taipei time, we observed real C1 scans through the private manual33 socket. The controller reported Stop confirmed, zero wheel commands and USB connected before and after each batch. No navigation settings changed. All runs stayed on HOLD.

**The strongest explanation is a repeating choice between adjoining edges.** Imagine two short lines meeting at the corner of a desk. A LiDAR dot just outside that corner can be equally close to both lines because the corner is the closest point on both. When the program picks one line, it corrects the estimate at right angles to that line. A small shift may make the other line win. Its correction can push the estimate back.

Follow this in [relative.py](argus_avoidance/v3/relative.py). In `_nearest`, `dist2` measures distance to a finite segment, including the distance beyond its end. The selected index `j` determines which normal and signed line distance the function returns. In `_solve`, `err` uses that line distance. Two segments may therefore tie for selection but suggest different corrections. These edges come from joining scan points. They need not be actual corners of furniture.

### Observe first, then inspect the calculation

The Pi ran the existing cache check in four batches. After each window, a separate diagnostic replayed its non-self alignment calls in memory with the same solver. Every replay returned the original reason. Only summaries were saved. An initial attempt to trace the solver stopped because it included a separate geometry check. We restricted the trace to calls from `_solve` and excluded the aborted attempt.

| Batch | Windows | Clean | Partial | Observer stopped | Matched comparisons | Failed comparisons |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Track chosen edges | 6 | 3 | 1 | 2 | 109 | 3 |
| Check repeatability | 8 | 4 | 0 | 4 | 132 | 5 |
| Inspect tied distances | 6 | 2 | 1 | 3 | 97 | 5 |
| Check the position estimate | 6 | 2 | 2 | 2 | 111 | 4 |
| Total | 26 | 11 | 4 | 11 | 449 | 17 |

A clean window needs 11 consecutive matches. One scan can be compared with both the reference and the previous accepted scan, so 277 scan attempts produced 466 non-self comparisons. These counts include comparisons during recovery. The 17 failed comparisons comprise seven forward and ten reverse fits. The largest scan age at completion was 246.267 ms, below the 300 ms limit. No timing or missing-sector rejection was recorded in these batches.

### Separate ordinary switching from a loop

1. **Which points counted?** For every failed fit, exactly the same points passed the 45 mm distance check in the last two steps. Across those steps, we counted 60 segment switches. All 60 switches were between segments with a common endpoint.
2. **Did the choice repeat?** In 16 of 17 failures, the complete pattern of selected segments and excluded points alternated A–B–A–B–A–B over the last six steps. None of the 32 successful comparisons that lasted at least six steps in either direction did this. Shorter successes could not show a six-step pattern.
3. **Did the position estimate also repeat?** In the final batch, all four failures landed almost back where they started every two steps. The net change over two steps was under 0.012% of the last single step for each of the last three checks. This compares the solver's own combined position and angle values. It is not a physical distance measurement.
4. **Were ties enough to predict failure?** No. Overall, 36 of the 60 switches involved a tie within the distance tolerance in at least one of the last two steps. In the two batches that directly checked where the projections landed, 19 of 30 switches in failed fits tied within the solver's tolerance. In all 19, both perpendicular projections fell beyond the segment ends. The two absolute line distances differed by as much as 5.75 mm. Yet 150 of 208 successful comparisons also had a tied switch in the final step of at least one direction.

The evidence supports a repeating alignment error in this scene. An ordinary edge switch or a tie alone is a poor reason to reject a scan. The study did not compare fixes, establish physical drift, test braking or measure reliability across different rooms. The existing 12-step limit and all Stop and recovery checks remain in force.

**Next engineering check.** For any future proposed change, compare the same corner cases with independent measurements of real travel and turning. Count false movement as well as missed matches. Keep autonomous Start on HOLD until movement, obstacle protection, cutoff and loaded stopping have been verified under supervision.

## Step 11 · Test a bounded correction

The [plan, implementation, counterexamples and real results](CYCLE-CHECK.md) describe how the observer now handles one specific repeating error. On the same available inputs, the previous code matched all 12 scans in five windows on replay. The updated observer completed those five and eight more live. Two windows ended without a record and one still lost alignment. The comparison covers a single stationary scene. Physical movement and stopping remain unverified.
