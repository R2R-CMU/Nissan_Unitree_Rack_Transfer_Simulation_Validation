# Nissan rack-to-rack simulation

Recorded on 2026-11-28 16:03 EST.
Experiment `insertion-e`, software `d2dbb0498d2c1eda`, seed blocks 240613, 915047.
62 of 96 planned runs have terminal scores.
The original head-camera recording is available for 62/62 scored runs. The full seven-view replay and the original head feed are available for 26/62 at the time of this report.
The original wrist images are available for 18/18 wrist-equipped runs.

## Single-cell trials

Each cell starts from a freshly stocked 15-part scene. Each camera setup receives the same starting scene for each seed and cell.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 15 | 1/15 (6.7%) | 0/15 (0.0%) | 6/15 (40.0%) | 15/15 (100.0%) | — | — |
| Head RGB + depth | 25 | 1/25 (4.0%) | 1/25 (4.0%) | 16/25 (64.0%) | 24/25 (96.0%) | 41.46 s | — |
| Head + wrist RGB-D | 16 | 2/16 (12.5%) | 2/16 (12.5%) | 9/16 (56.2%) | 14/16 (87.5%) | 38.68 s | — |

## Continuous 15-part orders

The G1 starts once and carries on from its last placement. When it calls for help the order stops. Remaining parts count against shipment completion.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 2 | 2/30 (6.7%) | 2/30 (6.7%) | 1/4 (25.0%) | 2/4 (50.0%) | 42.82 s | 0/2 (0.0%) |
| Head RGB + depth | 2 | 2/30 (6.7%) | 2/30 (6.7%) | 1/4 (25.0%) | 2/4 (50.0%) | 35.57 s | 0/2 (0.0%) |
| Head + wrist RGB-D | 2 | 0/30 (0.0%) | 0/30 (0.0%) | 1/2 (50.0%) | 2/2 (100.0%) | — | 0/2 (0.0%) |

Median simulated time until an unfinished order stopped was 122.90 s (Head RGB), 75.66 s (Head RGB + depth), 32.79 s (Head + wrist RGB-D).

Full-order completion time is unmeasured because no 15-part order finished unaided.

## Which parts completed without help

Counts use all ordered parts, including any parts left on the rack when an order stopped.

| Part | Head RGB | Head RGB + depth | Head + wrist RGB-D |
| --- | ---: | ---: | ---: |
| B-pillar trim | 0/5 (0.0%) | 1/8 (12.5%) | 2/5 (40.0%) |
| Upper hatch finisher | 0/5 (0.0%) | 0/8 (0.0%) | 0/5 (0.0%) |
| Back-door finisher | 0/5 (0.0%) | 0/9 (0.0%) | 0/6 (0.0%) |

No cell trial finished unaided from the same starting scene across every camera setup. A direct speed ranking is still open.

## What stopped the robot

- load observation missing — 17 runs
- placement unverified by camera — 12 runs
- head localization lost — 11 runs
- orientation unobserved — 4 runs
- sensor execution timeout — 4 runs
- no pinch — 3 runs
- imu tilt limit — 3 runs
- camera timeout load observation missing — 2 runs
- orientation not reached — 1 runs
- source observation missing — 1 runs
- lift unverified by camera — 1 runs

## Sensors, compute and task timing

Head RGB and aligned depth come from one camera housing. The wrist setup adds a second RGB-D camera. All modes use motor encoders and the pelvis IMU. The workcell has a surveyed rack map and printed rack landmarks. The three proxy parts weigh 85–99 g and include a grasp feature and visible inspection marks. Production trim dimensions, masses and grasp features remain unverified.

MuJoCo Warp ran on NVIDIA GeForce RTX 5090. Robot-side perception and control ran on Intel(R) Core(TM) i9-14900K. Jetson inference and factory cycle times are still unmeasured.

Training episodes reported for the task policy were human video 0, teleoperation 0, simulation 0. Development trials and pretraining for the SONIC gait are counted separately.

The test varies robot starts up to 55 mm forward/back, 80 mm sideways and 12° in yaw. Parts start up to 8 mm forward/back, 12 mm sideways and 12° in yaw within each source cell.

Cycle times use the simulation clock. A physical placement requires right-hand contact, more than 20 mm of lift, release and support in the assigned pocket. The engineering scoring limits are less than 50 mm position error, at most 20° rotation error and at most 15° tilt. At inspection the part must move slower than 25 mm/s and 0.15 rad/s. The scorer checks again at the end of a shipment. Drops and help requests use attempted parts as their denominator. A drop means floor contact or at least 30 mm of unsupported descent before the order stopped. Short slips onto a shelf can require help without meeting that drop threshold.

A team equipment email identifies the G1 camera as a D435i and mentions a temporary change to its mount. The simulator uses nominal head-camera geometry and aligned depth. The installed camera pose, reflective trim, rack geometry and friction still need measurement. Nissan has yet to supply numeric acceptance thresholds.

Per-cell measurements are in [insertion-e-cells.csv](insertion-e-cells.csv).

[Open the recorded runs in the team station](http://100.122.29.80:8770/onboard#developer).
