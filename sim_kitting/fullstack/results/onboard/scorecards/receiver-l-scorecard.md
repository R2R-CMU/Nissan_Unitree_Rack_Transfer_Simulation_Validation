# Nissan rack-to-rack simulation

Recorded on 2026-11-28 16:13 EST.
Experiment `receiver-l`, software `736861fbd3b970df`, seed blocks 240613.
32 of 32 planned runs have terminal scores.
The original head-camera recording is available for 32/32 scored runs. The full seven-view replay and the original head feed are available for 32/32 at the time of this report.

## Single-cell trials

Each cell starts from a freshly stocked 15-part scene. Each camera setup receives the same starting scene for each seed and cell.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 15 | 1/15 (6.7%) | 1/15 (6.7%) | 6/15 (40.0%) | 14/15 (93.3%) | 35.64 s | — |
| Head RGB + depth | 15 | 2/15 (13.3%) | 2/15 (13.3%) | 9/15 (60.0%) | 13/15 (86.7%) | 37.23 s | — |

## Continuous 15-part orders

The G1 starts once and carries on from its last placement. When it calls for help the order stops. Remaining parts count against shipment completion.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 1 | 1/15 (6.7%) | 1/15 (6.7%) | 0/2 (0.0%) | 1/2 (50.0%) | 35.34 s | 0/1 (0.0%) |
| Head RGB + depth | 1 | 0/15 (0.0%) | 0/15 (0.0%) | 0/1 (0.0%) | 1/1 (100.0%) | — | 0/1 (0.0%) |

Median simulated time until an unfinished order stopped was 159.88 s (Head RGB), 23.80 s (Head RGB + depth).

Full-order completion time is unmeasured because no 15-part order finished unaided.

## Which parts completed without help

Counts use all ordered parts, including any parts left on the rack when an order stopped.

| Part | Head RGB | Head RGB + depth |
| --- | ---: | ---: |
| B-pillar trim | 1/5 (20.0%) | 1/5 (20.0%) |
| Upper hatch finisher | 0/5 (0.0%) | 1/5 (20.0%) |
| Back-door finisher | 0/5 (0.0%) | 0/5 (0.0%) |

Every camera setup completed 1 identical cell starts unaided. Median cycle times on those starts were Head RGB 35.64 s, Head RGB + depth 40.94 s.

## What stopped the robot

- load observation missing — 7 runs
- placement unverified by camera — 6 runs
- head localization lost — 5 runs
- lift unverified by camera — 3 runs
- no pinch — 2 runs
- source observation missing — 2 runs
- sensor execution timeout — 2 runs
- camera timeout load observation missing — 1 runs
- orientation unobserved — 1 runs

## When parts dropped

The saved physics shows when each ordered part first reached the drop threshold. The robot used its own sensors during the run.

| Phase at first recorded drop | Parts | Example |
| --- | ---: | --- |
| Insert | 5 | [S05 at 62.1 s](http://100.122.29.80:8770/onboard?trial=receiver-l-2625981690-head-rgb-s05&camera=grip&time=62.11) |
| Carry | 4 | [S07 at 17.7 s](http://100.122.29.80:8770/onboard?trial=receiver-l-1737542600-head-rgbd-s07&camera=grip&time=17.66) |
| Open | 2 | [S03 at 33.6 s](http://100.122.29.80:8770/onboard?trial=receiver-l-1059548187-head-rgb-s03&camera=grip&time=33.60) |
| Close | 1 | [S04 at 15.2 s](http://100.122.29.80:8770/onboard?trial=receiver-l-2073922251-head-rgbd-s04&camera=grip&time=15.16) |
| Extract | 1 | [S12 at 13.2 s](http://100.122.29.80:8770/onboard?trial=receiver-l-1455995325-head-rgbd-s12&camera=grip&time=13.18) |
| Lift | 1 | [S13 at 10.1 s](http://100.122.29.80:8770/onboard?trial=receiver-l-1796533264-head-rgbd-s13&camera=grip&time=10.08) |
| Retry backout | 1 | [S15 at 11.6 s](http://100.122.29.80:8770/onboard?trial=receiver-l-3890115952-head-rgbd-s15&camera=grip&time=11.60) |

[Times and cells for all 15 drops](receiver-l-drop-phases.json).

## Sensors, compute and task timing

Head RGB and aligned depth come from one camera housing. All modes use motor encoders and the pelvis IMU. The workcell has a surveyed rack map and printed rack landmarks. The three proxy parts weigh 85–99 g and include a grasp feature and visible inspection marks. Production trim dimensions, masses and grasp features remain unverified.

MuJoCo Warp ran on NVIDIA GeForce RTX 5090. Robot-side perception and control ran on Intel(R) Core(TM) i9-14900K. Jetson inference and factory cycle times are still unmeasured.

Training episodes reported for the task policy were human video 0, teleoperation 0, simulation 0. Development trials and pretraining for the SONIC gait are counted separately.

The test varies robot starts up to 55 mm forward/back, 80 mm sideways and 12° in yaw. Parts start up to 8 mm forward/back, 12 mm sideways and 12° in yaw within each source cell.

Cycle times use the simulation clock. A physical placement requires right-hand contact, more than 20 mm of lift, release and support in the assigned pocket. The engineering scoring limits are less than 50 mm position error, at most 20° rotation error and at most 15° tilt. At inspection the part must move slower than 25 mm/s and 0.15 rad/s. The scorer checks again at the end of a shipment. Drops and help requests use attempted parts as their denominator. A drop means floor contact or at least 30 mm of unsupported descent before the order stopped. Short slips onto a shelf can require help without meeting that drop threshold.

A team equipment email identifies the G1 camera as a D435i and mentions a temporary change to its mount. The simulator uses nominal head-camera geometry and aligned depth. The installed camera pose, reflective trim, rack geometry and friction still need measurement. Nissan has yet to supply numeric acceptance thresholds.

Per-cell measurements are in [receiver-l-cells.csv](receiver-l-cells.csv).

[Open the recorded runs in the team station](http://100.122.29.80:8770/onboard#developer).
