# Nissan rack-to-rack simulation

Recorded on 2026-11-28 15:33 EST.
Experiment `exposure-c`, software `71138e1ff215fbab`, seed blocks 83017.
48 of 48 planned runs have terminal scores.
The original head-camera recording is available for 48/48 scored runs. The full seven-view replay and the original head feed are available for 23/48 at the time of this report.
The original wrist images are available for 16/16 wrist-equipped runs.

## Single-cell trials

Each cell starts from a freshly stocked 15-part scene. Each camera setup receives the same starting scene for each seed and cell.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 15 | 0/15 (0.0%) | 0/15 (0.0%) | 0/15 (0.0%) | 15/15 (100.0%) | — | — |
| Head RGB + depth | 15 | 0/15 (0.0%) | 0/15 (0.0%) | 3/15 (20.0%) | 15/15 (100.0%) | — | — |
| Head + wrist RGB-D | 15 | 1/15 (6.7%) | 1/15 (6.7%) | 1/15 (6.7%) | 14/15 (93.3%) | 35.16 s | — |

## Continuous 15-part orders

The G1 starts once and carries on from its last placement. When it calls for help the order stops. Remaining parts count against shipment completion.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 1 | 0/15 (0.0%) | 0/15 (0.0%) | 0/1 (0.0%) | 1/1 (100.0%) | — | 0/1 (0.0%) |
| Head RGB + depth | 1 | 0/15 (0.0%) | 0/15 (0.0%) | 0/1 (0.0%) | 1/1 (100.0%) | — | 0/1 (0.0%) |
| Head + wrist RGB-D | 1 | 1/15 (6.7%) | 1/15 (6.7%) | 0/2 (0.0%) | 1/2 (50.0%) | 35.08 s | 0/1 (0.0%) |

Median simulated time until an unfinished order stopped was 25.96 s (Head RGB), 31.52 s (Head RGB + depth), 56.29 s (Head + wrist RGB-D).

Full-order completion time is unmeasured because no 15-part order finished unaided.

## Which parts completed without help

| Part | Head RGB | Head RGB + depth | Head + wrist RGB-D |
| --- | ---: | ---: | ---: |
| B-pillar trim | 0/5 (0.0%) | 0/5 (0.0%) | 1/5 (20.0%) |
| Upper hatch finisher | 0/5 (0.0%) | 0/5 (0.0%) | 0/5 (0.0%) |
| Back-door finisher | 0/5 (0.0%) | 0/5 (0.0%) | 0/5 (0.0%) |

No cell trial finished unaided from the same starting scene across every camera setup. A direct speed ranking is still open.

## What stopped the robot

- source observation missing — 15 runs
- no pinch — 11 runs
- lift unverified by camera — 9 runs
- orientation unobserved — 6 runs
- load observation missing — 4 runs
- placement unverified by camera — 1 runs
- camera timeout load observation missing — 1 runs

## Sensors, compute and task timing

Head RGB and aligned depth come from one camera housing. The wrist setup adds a second RGB-D camera. All modes use motor encoders and the pelvis IMU. The workcell has a surveyed rack map and printed rack landmarks. The three proxy parts weigh 85–99 g and include a grasp feature and visible inspection marks. Production trim dimensions, masses and grasp features remain unverified.

MuJoCo Warp ran on NVIDIA GeForce RTX 5090. Robot-side perception and control ran on Intel(R) Core(TM) i9-14900K. Jetson inference and factory cycle times are still unmeasured.

The task policy used zero new human videos, teleoperation episodes or policy-training episodes. The development trials and the pretrained gait are separate from that count.

The test varies robot starts up to 55 mm forward/back, 80 mm sideways and 12° in yaw. Parts start up to 8 mm forward/back, 12 mm sideways and 12° in yaw within each source cell.

Cycle times use the simulation clock. A physical placement requires right-hand contact, more than 20 mm of lift, release and support in the assigned pocket. The engineering scoring limits are less than 50 mm position error, at most 20° rotation error and at most 15° tilt. At inspection the part must move slower than 25 mm/s and 0.15 rad/s. The scorer checks again at the end of a shipment. Drops and help requests use attempted parts as their denominator. Drops are observed through the stop.

A team equipment email identifies the G1 camera as a D435i and mentions a temporary change to its mount. The simulator uses nominal head-camera geometry and aligned depth. The installed camera pose, reflective trim, rack geometry and friction still need measurement. Nissan has yet to supply numeric acceptance thresholds.

Per-cell measurements are in [exposure-c-cells.csv](exposure-c-cells.csv).

[Open the recorded runs in the team station](http://100.122.29.80:8770/onboard#developer).
