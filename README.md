# Argus Vac · Master code

**2 January 2027 · HOLD** · [What should the next session prove?](robot_control/AGENTS.md) The first missing measurement is the actual length of the printed 100 mm reference bar.

[Find an earlier build and its pull request](robot_control/INTEGRATION-HISTORY.md) · [Read the 24 December home handoff](https://github.com/minesoil/Argus.vac-manual/blob/main/robot_control/navigation-v31/HANDOFF-HOME-2026-12-24.md)

## 30 December 2026 · Why a camera pair went missing

[Compare two real scans](robot_control/argus_avoidance/ONBOARD-PAIRS.md) · [Read the engineering decisions and test results](robot_control/argus_avoidance/PAIR-REVIEW.md)

The stopped diagnostic can now show a rejection, a fresh reference and a successful match in the same LiDAR scan. Autonomous Start stays on HOLD while wheel travel, physical stopping and braking distance remain unverified.

The offline camera comparison uses simulated images and clocks. Argus stays on HOLD. [Run the offline tracking study](robot_control/argus_avoidance/results/2026-12-30-tracking/README.md)

## 29 December 2026 · Connect the scanner to navigation

[Read the C1 through manual33](robot_control/argus_avoidance/SHARED-C1.md) to check native scan timing while the manual controller keeps exclusive scanner access. The private export is opt-in and is active on the project Pi. One real sample matched all 11 pairs. Three others lost alignment. Autonomous motion remains on HOLD. Older installations can still use the [passive sensor check](robot_control/argus_avoidance/PASSIVE-CHECKS.md). The [direct scanner check](robot_control/argus_avoidance/V33.md) requires both controller services to be inactive. All three checks leave navigation on HOLD.

## 28 December 2026 · What the sensors can see

[Compare two LiDAR fits on 597 pairs](robot_control/argus_avoidance/results/2026-12-28-registration/README.md) · [Check the mirrored rooms](robot_control/argus_avoidance/results/2026-12-28-registration/run_mirrors.py)

The experimental fit found more matches when the simulated robot stood still. It lost one match overall in the moving cases. Both fits sometimes reported movement at a standstill. The current navigation fit remains in place.

[Why the mirrored fits differ](robot_control/argus_avoidance/results/2026-12-28-registration/EDGE-STUDY.md) shows how two changes eliminated disagreements in the tested reflections while losing 17 matches overall. A second set of noise samples lost 12.

[Run the passive check and read the results](robot_control/argus_avoidance/PASSIVE-CHECKS.md) · [Trace the sector dropout test](robot_control/argus_avoidance/tests/test_sweep_shadow.py)

The Orange Pi check reports incomplete LiDAR sweeps, failed scan matches and camera tracking in separate samples. It cannot send a motor command. For an offline exercise, open **Run and Debug** in VS Code and choose **Argus: Sector dropout test (offline)**. Watch what happens to the map when sector 48 disappears on sweep 4.

## 27 December 2026 · Navigation reliability

[V3.7 results and timing](robot_control/argus_avoidance/results/2026-12-27-v37/README.md) · [What happens on a lost scan](robot_control/argus_avoidance/argus_avoidance/scan_lesson.py) · [Input fault study](robot_control/argus_avoidance/argus_avoidance/v3/fault_study.py)

The opt-in landing check removed one prolonged spin in 48 paired simulations. On the Orange Pi, a slow stationary decision initially took 362.77 ms. Three runs after the geometry changes peaked between 190.45 and 191.81 ms in that same case. Those times exclude acquisition and physical braking. The experimental planners remain offline.

## Start with a missing scan

In VS Code, open this repository and choose **Argus - Missing scan lesson (offline)** under **Run and Debug**. Or use the two commands below with a Python interpreter that has [NumPy and OpenCV](robot_control/argus_avoidance/requirements-v3.txt).

```sh
cd robot_control/argus_avoidance
python -B -m argus_avoidance.scan_lesson --miss 1
```

At 2.0 s the new direction is empty, but two older requests are still queued. Try `--miss 5` and see why a fresh scan at 3.0 s can arrive too late. Read [the example](robot_control/argus_avoidance/argus_avoidance/scan_lesson.py), [its two tests](robot_control/argus_avoidance/tests/test_scan_lesson.py) and [the supervisor](robot_control/argus_avoidance/argus_avoidance/mission_v2.py) in that order. The exercise runs without a robot.

## V3.6 navigation experiment · 26 December 2026

[Read the comparison and run a test](robot_control/argus_avoidance/results/2026-12-26-v36/README.md) · [V3.5 baseline](robot_control/argus_avoidance/results/2026-12-23-v35/README.md)

V3.6 reached the timer in all 48 simulations. It also produced four prolonged spins, up from two. The planner is opt-in and offline. The installed manual controller and default simulator policy are unchanged.

## V3.3 manual controller · 24 December 2026

[Orange Pi setup and checks](robot_control/argus_avoidance/V33.md) · [Field record](https://github.com/minesoil/Argus.vac-manual/blob/docs/v31-shadow/robot_control/progress/2026-12-24-argus-direct.md)

The Pi hosts the controller on Argus-Direct and sends manual commands to the Mega over USB. The latest handoff reports the camera and controller back online. Physical stopping and automatic obstacle protection remain unverified.

## V3.2 LiDAR validation · 20 December 2026

[Next-session handoff](https://github.com/minesoil/Argus.vac-manual/blob/docs/v31-shadow/robot_control/navigation-v31/HANDOFF-V32.md) · [Technical study and offline replay](robot_control/argus_avoidance/V32-LIDAR.md) · [Earlier stationary diagnostics](robot_control/argus_avoidance/V31-SHADOW.md)

The V3.2 study measured travel from saved LiDAR sweeps. The latest experimental move03 replay estimated 113 mm forward for a reported 150 mm roll. Both follow-ups lost strict tracking. A separate endpoint fit on a lifted placement cannot verify continuous motion. The older phone Roam controller was used during that study. Keep drive power off. No V3.2 floor run has been approved.

### Earlier ESP32 architecture

These links describe the system used before the V3.3 USB cutover.

| Component | Source | Tests |
| --- | --- | --- |
| Orange Pi | [Navigation and bridge](robot_control/argus_avoidance/argus_avoidance/) | [Python tests](robot_control/argus_avoidance/tests/) |
| ESP32 | [Phone interface and firmware](robot_control/firmware/esp32_wifi_controlcam_auto/) | [Browser and host checks](robot_control/firmware/esp32_wifi_controlcam_auto/tests/) |
| Arduino Mega | [Motor control](robot_control/firmware/mega/Arduino_Mega_Manual_Control/) | [Host checks](robot_control/firmware/mega/tests/) |

## Navigation V3.1 · simulation only

[Results, raw scores and VS Code instructions](robot_control/argus_avoidance/results/2026-12-19-v31/README.md). Wall registration reduced position error, but traversal, repeats and timer finishes regressed. Keep this policy offline.

## Navigation V3 alpha · offline only

[Open the simulation in VS Code, reproduce the comparison and see the limitations](robot_control/argus_avoidance/results/2026-12-19-v3/README.md). V3 adds a local map and guidance for edges, lanes and missed patches. The existing robot entry points are unchanged.

## Navigation V2 · offline only

[V2.2 loop recovery and videos](robot_control/argus_avoidance/results/2026-12-19-v22/README.md) · [One-hour traversal curve](robot_control/argus_avoidance/results/2026-12-19-v22/duration.svg)

The optional V2.2 policy finished 45 of 48 timed simulations and averaged 22.44% traversal. Repeat entries increased. In one continuous alcove trial it reached 55.90% after an hour. The current controller and simulator defaults remain unchanged.

[Try the optional V2.1 coverage policy](robot_control/argus_avoidance/results/2026-12-19-v21/README.md) · [Watch three paired simulations](robot_control/argus_avoidance/results/2026-12-19-v21/comparison.mp4)

V2.1 uses estimated visits to rank exits. Across 48 matched runs it averaged 22.05% traversal versus 20.65% for delay-aware V2, with more repeat entries. The simulator defaults are unchanged.

[Simulation and benchmark instructions](robot_control/argus_avoidance/CLOSED_LOOP_V2.md) · [Design discussion](https://github.com/minesoil/Argus_Vac_Main_Code/issues/3) · [Manual review](https://github.com/minesoil/Argus.vac-manual/pull/2)

The experimental controller is not wired to physical motor outputs. Start with the offline checks below. The [December 19 rerun](robot_control/argus_avoidance/results/2026-12-19/README.md) recorded 35/48 timer finishes with delay compensation and 27/48 with recovery alone. On December 18 the corresponding figures were 36/48 and 29/48. See [paired baseline](robot_control/argus_avoidance/robustness_v2_results.csv) and [candidate results](robot_control/argus_avoidance/delay_v2_results.csv). A timed finish does not demonstrate complete coverage or physical safety.

## Offline checks

From the repository root, use Python 3.12 with NumPy and OpenCV, Node.js and g++.

```sh
python robot_control/check_offline.py
```

Keep local Wi-Fi settings in an untracked `config.h` beside the [example](robot_control/firmware/esp32_wifi_controlcam_auto/config.h.example). Keep raw scans outside the repository.

## Powered trials on 16 December 2026

The Orange Pi ran [df71dbe](https://github.com/minesoil/Argus_Vac_Main_Code/commit/df71dbe4f49c735c41482fbb86fffb952edcf84b). The ESP32 and Mega retained their existing firmware. The first run lost the short front wall. The second stopped at the mapped clearance check before pivoting. Neither completed the turn.

The [field report and room coverage proposal](https://github.com/minesoil/Argus.vac-manual/blob/main/robot_control/progress/2026-12-16-navigation.md) compares the recorded motion with the simulation. V2 now explores alternate routes in simulation. The deployed controller is unchanged.

## December 17 prototype roadmap

[Canonical V1 build plan, bill of materials and acceptance tests](https://github.com/minesoil/Argus.vac-manual/blob/main/robot_control/V1-BUILD-PLAN.md). Navigation and physical obstacle-stop validation remain P0. V1 now prioritizes a small reactive coverage controller and verified local clearance over exact corner execution or global SLAM; preserve existing safeguards and rollback, and compare measured coverage. The separate V2 prototype is offline only. The [printable cleaning assembly plan](https://github.com/minesoil/Argus.vac-manual/blob/main/robot_control/V1-PRINTABLE-VACUUM.md) defers the roller and minimizes purchases. The proposed Pi-hosted website must preserve ESP32 command ownership, session/sequence validation, stop latch and watchdog semantics before a direct Mega cutover. Wi-Fi, camera and remote-access decisions are documented as planned, not implemented. This was the original ESP32 migration plan. The V3.3 manual path above supersedes it.

## Project records

[Manual and build history](https://github.com/minesoil/Argus.vac-manual) · [Corner demo](https://github.com/minesoil/Argus.vac-manual/blob/main/robot_control/argus_avoidance/CORNER-DEMO.md)

The initial import preserves the robot source paths and Git modes from [the December 16 workbench](https://github.com/minesoil/Argus.vac-manual/tree/3e3737ff1f87710c9392740f2371c2c659db305d/robot_control). The Pi runs a separately deployed copy. Passing offline checks does not verify a powered run.
