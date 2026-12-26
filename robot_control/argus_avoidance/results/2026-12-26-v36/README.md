# V3.6 · Can a turn leave enough room to drive out?

**Simulation only · 26 December 2026.** After a failed departure, V3.6 checks headings every five degrees. For each heading it estimates the remaining pivot space one sensor bin to either side. This helps when a turn lands a little wide. The adapter still checks the turn and requires a fresh observation before driving forward.

Open [the 48 matched pairs](standard.csv) or compare the [V3.5 study](../2026-12-23-v35/README.md). Each row records one simulated run. The two rows in a pair use the same room, noise seed, slip and delay.

| Five-minute trials | V3.5 | V3.6 |
| --- | ---: | ---: |
| Reached the timer | 47/48 | 48/48 |
| Mean reference floor traversed | 23.20% | 23.63% |
| Mean repeat entries | 50.32% | 49.68% |
| Prolonged spins | 2 | 4 |
| Total time in those spins | 32.8 s | 38.0 s |
| Longest spin | 17.2 s | 10.0 s |
| Minimum sampled clearance | 64.34 mm | 63.31 mm |
| Runs with sampled contact | 0 | 0 |

A timer finish appears as `TIMEOUT`. The robot may keep braking briefly after 300 s. Coverage counts a 16 cm reference strip on reachable floor. It does not measure dirt pickup. A prolonged spin means at least three turns over eight seconds or more before the axle moves 12 cm from its starting point. The `escape_entries` column counts entries after two failed departures. V3.6 can probe more headings after just one failure, so that column omits some interventions.

### Where it helped

In Galley B with seed 73, slip and delay, the first differing command came at 274.2 s. V3.5 chose 176° left with 2.28 mm of projected pivot reserve. V3.6 chose 175° right with 13.28 mm. V3.5 stopped incomplete at 286.6 s. V3.6 reached the timer and finished braking at 301.0 s. Coverage increased from 21.00% to 21.98%.

### Where it struggled

Coverage rose in 10 pairs, fell in four and stayed the same in 34. Office A lost 6.64 percentage points with seed 73, slip and delay. On the nominal Galley B run with seed 73, the longest stay inside a 75 cm square rose from 28.0 s to 58.6 s. Positive space for a pivot alone cannot establish a clear straight path.

All 16 additional five-minute pairs reached the timer with the same coverage in each pair. See [three extra layouts](new-rooms.csv), [zigzag and pillars](extra.csv) and [the three development rooms](cross.csv). In a [one-hour Alcove A trial](hour.csv), coverage fell from 49.75% to 49.54%. Neither policy demonstrated reliable room completion. These comparisons describe the tested scenarios. They cannot establish physical stopping distance or safe motion.

## Try it locally

From `robot_control/argus_avoidance`, use a Python environment with NumPy and OpenCV. No robot connection is needed.

```sh
python -B -m unittest discover -s tests -p "test_*v36*.py" -v
python -B -m argus_avoidance.closed_loop_v2 lounge --policy v36 --delay-aware --seconds 15
```

To reproduce the full standard table, use fresh output folders outside the checkout. In Bash, set `OUT` to a new folder on your computer. In PowerShell, replace each `"$OUT/..."` argument with a new output path.

```sh
OUT="$(mktemp -d)"
python -B -m argus_avoidance.robustness_v2 "$OUT/v35" --policy v35 --delay-aware --workers 2
python -B -m argus_avoidance.robustness_v2 "$OUT/v36" --policy v36 --delay-aware --workers 2
python -B -m argus_avoidance.v3.compare "$OUT/comparison" --count 48 --v35 "$OUT/v35" --v36 "$OUT/v36"
```

Compare `comparison/trials.csv` with [standard.csv](standard.csv). Keep detailed traces outside Git. The [experiment runner](../../argus_avoidance/v3/experiments.py) also accepts `new-rooms`, `extra` and `hour` with `--policies v35 v36`. The development-room check uses seed 131 and the nominal and combined profiles for 300 s each.

## Read the decision in order

1. [The simulation](../../argus_avoidance/closed_loop_v2.py) tracks the queued request and braking separately from the next requested command.
2. [The V3.5 pilot](../../argus_avoidance/v3/escape.py) records a failed departure. [V3.6](../../argus_avoidance/v3/recovery.py) ranks alternatives on the current sweep and drops its projection cache after that decision.
3. [The base pilot](../../argus_avoidance/v3/pilot.py) checks swept clearance. [The adapter](../../argus_avoidance/lidar_v2.py) can still reject the choice. The planner cannot use the simulated room or true pose.
4. [Fault tests](../../tests/test_navigation_faults_v36.py) show what happens when scans drop out, a queue is still draining, or Stop arrives mid-turn. [Corner metrics](../../argus_avoidance/v3/corner_metrics.py) use true poses only after the run.
