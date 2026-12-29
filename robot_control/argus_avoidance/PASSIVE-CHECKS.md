# What can Argus see?

For a simultaneous comparison, use the [onboard camera and C1 timing check](ONBOARD-CHECK.md). It needs manual33's private scan export. The older check below still samples each feed separately.

The sensor check runs on the Orange Pi while the existing manual service owns the scanner. It reads LiDAR points and camera snapshots, prints a summary and exits. **HOLD** means the diagnostic cannot drive. It says nothing about power to the wheels or the state of a separate controller.

## Run the check

The 28 December build with heading details can run from any SSH session on the project Pi.

```sh
cd ~/argus/v3-test && .venv/bin/python -IB check-beabfdd9.pyz --cert ../manual33/private/server.crt
```

The archive name includes the first eight digits of its SHA-256 digest. The earlier [check-5f64daa0.pyz build](https://github.com/minesoil/Argus_Vac_Main_Code/blob/9ca4726f355903b4997981197f5f77c5af740ac7/robot_control/argus_avoidance/PASSIVE-CHECKS.md) is still on the Pi. The installed manual controller lives separately.

From this package directory on the Pi, use the Python environment with NumPy and OpenCV.

```sh
python -B -m argus_avoidance.v33.sensor_check --cert "$HOME/argus/manual33/private/server.crt"
```

Add `--json` for the counters. Without a certificate, the two LiDAR checks report `trust_unavailable`. The camera check can still run. Ctrl+C ends the current check and skips the remaining samples.

The [command](argus_avoidance/v33/sensor_check.py) takes **three separate samples** in order. Its five-second observation budget covers all three. Interpreter startup and native calculations can add time. Keep the certificate on the Pi. No image or point list appears in the output.

| Sample | Read this first | What it means |
| --- | --- | --- |
| [Geometry](argus_avoidance/v33/point_observer.py) | Complete and incomplete sweeps | A complete sweep has a measured return in each of 72 sectors. A sweep with every return at the range limit still fails the geometry check. |
| [Registration](argus_avoidance/v33/relative_observer.py) | Reference frames and matched pairs | One fresh complete scan starts a reference. A second consecutive scan must match it in both directions while both remain fresh. |
| [Camera](argus_avoidance/v33/camera_health.py) | Observed images, brightness and lost tracks | The camera can deliver new frames even when the image is too dark to follow features. Displacements here are in pixels. |

The samples cover different times. A complete geometry sample can be followed by a registration sample with missing sectors. The command uses the existing HTTPS `/points` feed and the Pi’s local `/snapshot`. It never opens another serial reader, changes a service or sends a control request.

## Read a gap

If the report says **sector 48 missing in 7 sweeps**, the scanner returned no valid point in a five-degree slice on seven observations. Sectors start at 0 and run clockwise from sensor zero. Index 48 covers 240° up to 245°. Its position relative to the chassis still depends on the front calibration.

- `missing_by_sector` counts observations with a missing return. `longest_missing_run_by_sector` counts the longest consecutive streak for each sector.
- `sequence_gap` marks a jump between verified acquisitions. `unobserved_sequences` counts the skipped numbers. No conclusion can be drawn about the missing sweeps.
- `continuity_reset` means an intervening acquisition was unverifiable. Pairing starts over, and the program avoids guessing how many sweeps were missed.
- `historical_opportunities` counts past groups of three matching advisory classifications whose freshness windows overlapped. No result authorizes motion.

On 28 December, sector 48 was absent from 70 of 100 scans in one sample. Hours later, a second sample had 99 complete scans and one miss in sector 42. These two samples cannot identify the cause. The dark camera provided 67 fresh images in a separate check. Seven started references and all 60 attempts to track an image pair failed.

## Why a complete sweep can still disagree

The [heading comparison](argus_avoidance/heading_replay.py) asks whether the same points leave room for a 40 cm straight path with a 4 cm margin. It tests three possible forward directions (−5.74°, 0° and 7.5°) and a wider interval from −7.53° through 8.5°. Each return also covers its five-degree sector. The interval is a stress test. The scanner’s true forward direction still needs measurement.

The line **Heading-sensitive 2/12** means the classification changed in two of twelve completed comparisons. In the JSON report, look under `geometry.heading_sensitivity`.

| Counter | How to read it |
| --- | --- |
| `individual_headings` | At least two of the three individual headings gave different answers. |
| `interval_only` | The three sampled headings agreed. The wider interval gave a different answer. |
| `changing_gates` | Count how often clearance along the path (`swept_gap`), at the end (`reserve_end`) or at the start (`reserve_start`) crossed its threshold. Several can change in one comparison. |
| `labels` | For sensitive comparisons only, count each answer by heading. A body conflict takes priority over reserve checks. |

Three short checks on 28 December gave the following results. All 36 geometry sweeps were complete. Each registration sample and camera sample came later than its geometry sample.

| Taipei time | Sensitive / compared | Individual headings differed | Interval alone differed | Registration matches / attempts to match | Tracked image pairs |
| --- | ---: | ---: | ---: | ---: | ---: |
| 16:18 | 0/12 | 0 | 0 | 10/11 | 51 |
| 16:19 | 4/12 | 1 | 3 | 7/9 | 54 |
| 16:21 | 2/12 | 1 | 1 | 11/11 | 58 |

All six sensitive comparisons crossed the swept clearance threshold. Neither reserve threshold changed. This explains the change in classification, but cannot tell us which heading is correct. One comparison can change for more than one reason. The [two-obstacle test](tests/test_point_observer.py) shows that case and verifies that cancellation discards the pending result.

## Trace one stop on your computer

Open the repository in VS Code. Under **Run and Debug**, choose **Argus: Sector dropout test (offline)**. Or run the same [test](tests/test_sweep_shadow.py) from this directory.

```sh
python -B -m unittest tests.test_sweep_shadow.ObserverTests.test_seven_sweep_sector_dropout_latches_navigation_and_breaks_shadow_registration
```

Set a breakpoint at `result = nav.tick` in the test. Watch `sweep.sequence`, `result["reason"]` and `result["covered_cells"]`. The test uses the same twelve simulated sweeps twice. Only sector 48 on sweeps 4 through 10 changes.

| Synthetic case | [V3.3 navigation](argus_avoidance/v33/navigation.py) | [Passive observer](argus_avoidance/v33/sweep_shadow.py) |
| --- | --- | --- |
| All twelve complete | Accepts twelve | One reference and eleven matches |
| Seven incomplete | Accepts three. Sweep 4 latches `FAULT_STOP`. The map remains unchanged from that point. | Counts seven missing sectors. Sweep 11 starts a new reference. Only three pairs match in total. |

The observer can begin a fresh comparison after a gap. Navigation stays stopped. Both runs have zero verified coverage because neither supplies an independent axle measurement.

## Build a portable copy

Run [the builder](tools/build_sensor_check.py) from this directory. Choose a new destination outside the checkout. It refuses to overwrite an existing file.

```sh
python -B tools/build_sensor_check.py /tmp/argus-sensor-check.pyz
```

The builder prints the SHA-256 digest. Compare it with `sha256sum` on the Pi after copying. Run the archive with the same environment and certificate as the source command. It contains the diagnostic and its Python dependencies from this repository. NumPy and OpenCV come from the Pi. The archive excludes credentials, captured data, service definitions, motor transports and the manual server.

| Pi archive | Verified SHA-256 |
| --- | --- |
| `check-beabfdd9.pyz` | `beabfdd9c17c74cde99d1743742fc89e0cdb12ca9526428fa824af3186598b4e` |
| `check-5f64daa0.pyz` | `5f64daa0fdd900e9c03d1093decaf2609e2167675bb040b7137d497ac42efb5d` |

## What still needs evidence

The installed point feed provides a rounded age and a list of valid points. These cannot recover the original sweep start, finish or total node count. The [optional exporter](argus_avoidance/v33/sweep_export.py) can share already captured sweeps with a same-user client on a private Unix socket. It defaults to off. The standalone diagnostic works without that exporter. Its socket tests use generated data.

A good image match cannot establish wheel travel or braking distance. The [camera-to-floor study](FLOOR-CALIBRATION.md), independent wheel and yaw measurements, heading, cutoff, obstacle protection and loaded stopping still need physical verification. The operator controls physical Start.

[Original handoff](https://github.com/minesoil/Argus.vac-manual/blob/532cb7a04753c019237fc4c33837dc17ed95973d/robot_control/navigation-v31/HANDOFF-HOME-2026-12-24.md) · [Code and review history](../INTEGRATION-HISTORY.md) · [V3.7 simulation results](results/2026-12-27-v37/README.md)
