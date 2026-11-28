# G1 head-camera measurements

A single head RGB camera localized the pelvis in all 101 sampled physical poses with printed marks on the rack shelves, chassis and aisle. With the chassis and aisle marks alone it recovered 66 of those poses. The added shelf patches stayed in view while the hand was inside the rack. These are perception replays of three earlier GPU trajectories. The closed-loop sensor trials measure whether the G1 can complete an order.

| Motion replay | Head localization, shelf marks present | Median position error | Largest position error |
|---|---:|---:|---:|
| Middle B-pillar, S08 | 37/37 | 0.48 mm | 6.79 mm |
| Top hatch, S03 | 24/24 | 0.47 mm | 13.41 mm |
| Bottom B-pillar, S11 | 40/40 | 0.53 mm | 11.20 mm |

Stock detection was more difficult. In the sampled top-hatch pickup the head RGB detector produced zero part estimates; head RGB-D returned one, and the wrist RGB-D detector returned eight. This comparison used a previously recorded wrist search. A source estimate does not certify a successful carry or a stable placement. Each JSON file contains the valid and missing observations and position errors for every sampled frame.

The replay reads 640 × 360 head images from the official G1 torso camera mount and joint angles to reconstruct camera extrinsics. Its localization starts with visible AprilTag corners in a surveyed map. The roll and pitch check in this optical replay uses ideal simulated IMU gravity. The closed-loop implementation instead integrates its accelerometer and gyro. No absolute yaw is required by the optical estimator. The replay harness compares the estimated and physical poses after each observation. The controller sees RGB with, optionally, aligned depth rounded to millimetres. Head depth outside 0.28–3 m and candidate wrist depth outside 0.07–0.50 m are discarded. The head frame rate is capped at 30 Hz.

The study assumes the existing coloured marks on the proxy parts, 30 printed 42 mm rack-shoulder tags, ten chassis tags and four floor marks in addition to the original surveyed labels. These marks must be physically installed and surveyed to reproduce the results. The Unitree URDF places the D435 57.6 mm forward, 17.5 mm left and 429.9 mm above the torso frame with a 47.6° down pitch. The physical unit's camera calibration, depth response to trim, timing and any added wrist hardware still need measurement. The wrist bracket in this workcell represents a prototype.

[Unitree G1 hardware](https://www.unitree.com/g1/) · [Unitree 29-DoF G1 URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/g1_29dof_rev_1_0.urdf) · [RealSense D435 optics and working range](https://www.realsenseai.com/products/stereo-depth-camera-d435/) · [Replay program](../../../onboard_vision_check.py)
