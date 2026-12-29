# Using the C1 while manual33 is running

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

In the first installer rehearsal the temporary home path was set too late. Two files were briefly written in the installed code folder. The original manual module was restored byte for byte with its permissions, and the added export module was moved out. The running process and service settings stayed unchanged. The corrected rehearsal checked all destinations before writing. Installation, a deliberately interrupted installation and rollback then passed in a temporary folder. The actual activation attempt stopped at administrator authentication before changing anything.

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
| `stationary_observations` | 12 fresh observations, one reference and 11 consecutive matches, with no drive proposal. |

The result remains **HOLD**. Read `reason` before interpreting the exit code. Successful stationary observations show that the data flowed for one short window. They cannot verify heading, travel, wheel slip, obstacle protection, cutoff or braking under load. Keep physical Start with the operator.

### Follow the code

Start in [run](argus_avoidance/v33/stationary_shadow.py). Follow the branch for `manual_socket` through [read_record](argus_avoidance/v33/sweep_shadow.py). The first scan is the reference, so 12 scans give 11 comparisons. In the [offline tests](tests/test_shared_stationary.py), look for the case that supplies scan 3 immediately after scan 1. The observer stops at the gap because it cannot tell what happened in scan 2.
