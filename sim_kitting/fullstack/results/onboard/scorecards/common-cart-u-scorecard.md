# Nissan rack-to-rack simulation

Recorded on 2026-11-28 16:03 EST.
Experiment `common-cart-u`, software `7e7599b010565722`, seed blocks 901009688, 3039584005.
4 of 4 planned runs have terminal scores.
The original head-camera recording is available for 4/4 scored runs. The full seven-view replay and the original head feed are available for 4/4 at the time of this report.

## Continuous 15-part orders

The G1 starts once and carries on from its last placement. When it calls for help the order stops. Remaining parts count against shipment completion.

| Sensor setup | Recorded runs | Seated / requested | Placed without help / requested | Drops / attempted | Help needed / attempted | Median time per unaided placement | Full orders finished without help |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Head RGB | 2 | 1/30 (3.3%) | 1/30 (3.3%) | 1/3 (33.3%) | 2/3 (66.7%) | 34.72 s | 0/2 (0.0%) |
| Head RGB + depth | 2 | 2/30 (6.7%) | 1/30 (3.3%) | 1/3 (33.3%) | 2/3 (66.7%) | 37.38 s | 0/2 (0.0%) |

| Starting scene | Camera | Attempted / ordered | Unassisted placements | Outcome |
| --- | --- | ---: | ---: | --- |
| [901009688](http://100.122.29.80:8770/onboard?trial=common-cart-u-901009688-head-rgb-shipment&camera=policy-head) | Head RGB | 2/15 | 1 | head localization lost |
| [901009688](http://100.122.29.80:8770/onboard?trial=common-cart-u-901009688-head-rgbd-shipment&camera=policy-head) | Head RGB + depth | 1/15 | 0 | placement unverified by camera |
| [3039584005](http://100.122.29.80:8770/onboard?trial=common-cart-u-3039584005-head-rgb-shipment&camera=policy-head) | Head RGB | 1/15 | 0 | load observation missing |
| [3039584005](http://100.122.29.80:8770/onboard?trial=common-cart-u-3039584005-head-rgbd-shipment&camera=policy-head) | Head RGB + depth | 2/15 | 1 | placement unverified by camera |

Median simulated time until an unfinished order stopped was 51.02 s (Head RGB), 66.00 s (Head RGB + depth).

Full-order completion time is unmeasured because no 15-part order finished unaided.

## Which parts completed without help

Counts use all ordered parts, including any parts left on the rack when an order stopped.

| Part | Head RGB | Head RGB + depth |
| --- | ---: | ---: |
| B-pillar trim | 1/10 (10.0%) | 1/10 (10.0%) |
| Upper hatch finisher | 0/10 (0.0%) | 0/10 (0.0%) |
| Back-door finisher | 0/10 (0.0%) | 0/10 (0.0%) |

## What stopped the robot

- placement unverified by camera — 2 runs
- load observation missing — 1 runs
- head localization lost — 1 runs

## Sensors, compute and task timing

Head RGB and aligned depth come from one camera housing. All modes use motor encoders and the pelvis IMU. The workcell has a surveyed rack map and printed rack landmarks. The three proxy parts weigh 85–99 g and include a grasp feature and visible inspection marks. Production trim dimensions, masses and grasp features remain unverified.

MuJoCo Warp ran on NVIDIA GeForce RTX 5090. Robot-side perception and control ran on Intel(R) Core(TM) i9-14900K. Jetson inference and factory cycle times are still unmeasured.

Training episodes reported for the task policy were human video 0, teleoperation 0, simulation 0. Development trials and pretraining for the SONIC gait are counted separately.

The test varies robot starts up to 55 mm forward/back, 80 mm sideways and 12° in yaw. Parts start up to 8 mm forward/back, 12 mm sideways and 12° in yaw within each source cell.

Cycle times use the simulation clock. A physical placement requires right-hand contact, more than 20 mm of lift, release and support in the assigned pocket. The engineering scoring limits are less than 50 mm position error, at most 20° rotation error and at most 15° tilt. At inspection the part must move slower than 25 mm/s and 0.15 rad/s. The scorer checks again at the end of a shipment. Drops and help requests use attempted parts as their denominator. A drop means floor contact or at least 30 mm of unsupported descent before the order stopped. Short slips onto a shelf can require help without meeting that drop threshold.

A team equipment email identifies the G1 camera as a D435i and mentions a temporary change to its mount. The simulator uses nominal head-camera geometry and aligned depth. The installed camera pose, reflective trim, rack geometry and friction still need measurement. Nissan has yet to supply numeric acceptance thresholds.

Per-cell measurements are in [common-cart-u-cells.csv](common-cart-u-cells.csv).

[Open the recorded runs in the team station](http://100.122.29.80:8770/onboard#developer).
