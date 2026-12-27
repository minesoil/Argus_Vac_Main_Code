# V3.7 · Should Argus turn again?

The [landing pilot](../../argus_avoidance/v3/landing.py) asks a narrow question after a failed departure. Once the next turn reaches its braking point and the robot has stopped, is the straight path already clear?

On that first fresh assessment, a ranked forward option still needs positive pivot space and straight swept clearance. The LiDAR adapter checks the proposal independently. If an observation was lost mid-turn, the next assessment uses V3.6 ranking. A later brake cannot renew the preference. The default planner and real controller are unchanged.

## Observed effect

Only one of 65 matched pairs changed its requests. In Galley B, seed 41 under nominal conditions, V3.6 requested a 155° left turn at 129.6 s. V3.7 requested forward travel. That removed a 9.6 s spin and increased traversal in that room from 20.67% to 21.49%. The minimum sampled gap in that pair stayed at 75.68 mm.

| [Standard set](standard.csv) | V3.6 | V3.7 |
| --- | ---: | ---: |
| Five-minute timer finishes | 48/48 | 48/48 |
| Mean reference floor traversed | 23.63% | 23.65% |
| Mean repeat entries | 49.68% | 49.65% |
| Turns | 1,262 | 1,261 |
| Prolonged spins | 4 | 3 |
| Total time in prolonged spins | 38.0 s | 28.4 s |
| Longest prolonged spin | 10.0 s | 10.0 s |
| Minimum sampled clearance | 63.31 mm | 63.31 mm |
| Runs with sampled contact | 0 | 0 |

A prolonged spin means three or more turns over at least eight seconds before 12 cm of net travel. All 16 extra five-minute pairs matched in [new rooms](new-rooms.csv), [zigzag and pillars](extra.csv) and [the development rooms](cross.csv). Both [one-hour trials](hour.csv) traversed 49.54% of the reachable floor. The study checks motion of a 16 cm reference strip. Dirt pickup, actual traction and physical braking remain unmeasured.

The simulator uses a conservative rectangular envelope. Its 220 mm forward extent is a study assumption. Do not substitute it for the measured 70 mm from the C1 centre to the nose, or confuse either with the estimated 80 mm axle-to-C1 offset.

## Fault injection

The [432 five-second trials](faults.csv) used three policies, three rooms, two seeds, two combinations of wheel slip and command delay, and 12 fault schedules. These fixtures exercise command handling and recovery. Most finish before the navigation versions have any reason to choose different routes.

| Expected terminal state | Observed | What the check required |
| --- | ---: | --- |
| TIMEOUT | 252 | The baseline moved. Short dropouts held, then recovered through a fresh stationary assessment. |
| CANCELLED | 72 | Stop prevented further requests while earlier requests drained. |
| FAULT_STOP | 108 | A missing first scan refused startup. Sustained loss stopped at the one-second deadline, including a returning scan at exactly that time. |

All 432 met the recorded expectations. The scorer reported zero sampled contacts, invalid requests, queue-shift errors or terminal queued requests. A negative test checks that a motionless baseline fails. [More tests](../../tests/test_fault_study.py) deliberately corrupt a trace to check the evaluator.

## Timing on the Orange Pi 5

Each row is a single low-priority run with synthetic Galley B data, seed 73, combined slip and delay. A separate uninstrumented run produced identical trace and result data. The interval starts at scan observation and ends when the adapter returns. It excludes sensor generation, actuator latency, plant integration and physical braking. These are **pre-optimization** measurements.

| Policy | Decisions | Median | 95th percentile | Maximum | Over 200 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| [V3.5](timing-v35.json) | 1,434 | 7.15 ms | 47.37 ms | 276.87 ms | 2 |
| [V3.6](timing-v36.json) | 1,506 | 7.12 ms | 47.13 ms | 363.70 ms | 1 |
| [V3.7](timing-v37.json) | 1,506 | 7.12 ms | 46.95 ms | 362.77 ms | 1 |

All the measured overruns occurred during stationary assessments after a failed exit. The 200 ms interval comes from the simulator. A fast typical tick cannot guarantee a timely response to a real obstacle.

## Rechecking the slow decision

At 274.2 s the planner compared several exits. It kept recalculating the same midpoint angles within each [pivot check](../../argus_avoidance/pivot_v2.py). The first change computes those angles once per call and skips the remaining separation tests for a sector when the first bound already rules it out. That brought the V3.7 peak down to 203.02 ms.

The second change uses the largest possible projection of the rectangular body to [exclude distant sectors](../../argus_avoidance/clearance_v2.py) before evaluating their angles. It preserves the order of the sectors and the independent adapter check. No map, scan or decision carries over to another call.

| [Same Pi and case](timing-geometry.csv) | Decisions | Median | 95th percentile | Maximum | Over 200 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| V3.5 | 1,434 | 5.35 ms | 20.34 ms | 137.68 ms | 0 |
| V3.6 | 1,506 | 5.46 ms | 20.88 ms | 191.05 ms | 0 |
| V3.7, first run | 1,506 | 5.43 ms | 20.77 ms | 190.45 ms | 0 |
| V3.7, second run | 1,506 | 5.47 ms | 20.87 ms | 190.93 ms | 0 |
| V3.7, third run | 1,506 | 5.50 ms | 20.96 ms | 191.81 ms | 0 |

The [comparison log](geometry-parity.csv) covers 65 saved simulations per policy. All 195 matched the original result and every field in 342,825 decision rows after both changes. The comparison reran each scene from its saved initial conditions and compared the full JSON after sorting object keys. All 432 short fault trials reproduced the saved rows too. The [focused tests](../../tests/test_geometry_parity.py) check floating-point boundaries, signed zero, extreme inputs and the fallback for long horizons.

The highest V3.7 time left 8.19 ms in this simulation interval. Real observations age before the calculation even starts. A late decision still has to be discarded. These measurements do not qualify autonomous control.

## Reproduce the study

Start in `robot_control/argus_avoidance`. Choose a fresh CSV path. The commands below use synthetic input with no motor or sensor connection.

```sh
python -B -m unittest tests.test_landing_v37 tests.test_fault_study tests.test_timing_study
python -B -m unittest tests.test_geometry_parity tests.test_clearance_v2 tests.test_pivot_v2
python -B -m argus_avoidance.v3.fault_study faults-local.csv --workers 2
python -B -m argus_avoidance.v3.timing_study galley-b --policy v37 --seconds 300 --seed 73 --stress combined
```

For the matched suite use the [V3.6 reproduction steps](../2026-12-26-v36/README.md) with `v36` and `v37` as the two policy and directory names. Use `--v36` and `--v37` for the comparison step. Keep raw traces outside the checkout.

## Rebuild the earlier films

With FFmpeg on the path, use matched V3.5 and V3.6 outputs from the previous study. The renderer verifies both clocks and the simulated motion, then holds the terminal panel while the other run finishes.

```sh
python -B -m argus_avoidance.v3.comparison_video v35/galley-b-73-combined.json v36/galley-b-73-combined.json galley-b.mp4 --start 268 --speed 1.25 --event-speed 1
python -B -m argus_avoidance.v3.comparison_video v35/office-a-73-combined.json v36/office-a-73-combined.json office-a.mp4 --speed 12 --event-speed 2
```
