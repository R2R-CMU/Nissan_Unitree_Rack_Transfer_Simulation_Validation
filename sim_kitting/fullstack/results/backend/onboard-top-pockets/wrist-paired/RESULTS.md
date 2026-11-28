# Top-pocket camera verification

The G1 can confirm a correctly seated B-pillar trim in D02 with its existing head and optional right-wrist RGB-D cameras. The wrist reads the requested part’s printed serial and measures its position. The wrist also reads the receiving rack when it is close enough. As the wrist retreats beyond its 0.50 m depth range, the head measures the rack at the same instant. Measured arm angles connect the two views.

The acceptance thresholds are the existing 45 mm positional error, 20° angular error and more than 130 mm between the grasp center and the part. Three fresh positions must agree within 6 mm between successive observations.

| Original sensor sequence | Final physical position / angle | Paired measurements | Valid measurements | First confirmation during verification |
| --- | ---: | ---: | ---: | ---: |
| B-pillar S02 → D02 | 21.45 mm / 9.83° | 50 | 41 | 42.283 s |
| B-pillar S08 → D08 | 4.22 mm / 3.16° | 24 | 13 | 37.080 s |
| Misplaced B-pillar S05 → D06 | 71.59 mm / 87.23° | 36 | 0 | None |

With an incorrect requested serial, the checker rejected all three recordings. The camera images and registered depth were checked against the original capture hashes. The historical motor archive supplied only actuated joint angles to a robot-only kinematic model. Rack geometry, printed tag layouts and camera mounting calibration represent commissioned hardware.

Starting an independent MuJoCo Warp test after withdrawal from the original seated D02 state, the controller took three new exposures and accepted the part in 0.240 s. The physical evaluator measured 21.45 mm and 9.82° at the end of that test.

In the matched physical test starting at the misplaced D06, the controller requested help after 3.001 s. The physical evaluator measured 71.59 mm and 87.25°. The controller accepted zero pose samples.

## Full-source repeat on the RTX 5090

The independent run with seed 4187464910 lifted the part 269.7 mm and carried it to the destination. Its insertion failed. The G1 backed away while still holding the part. The head camera measured over 100 mm of reverse progress by 44.744 s. The G1 requested help at 52.207 s after losing localization. The release checker had not yet run. The scorer counted zero completed transfers, one intervention and zero floor drops. The seven Blender views and both original camera recordings cover the complete run. [Watch the run](http://100.122.29.80:8770/onboard?trial=wrist-paired-ab-4187464910-head-wrist-rgbd-s02&camera=policy-head&time=44.74).

The two-camera arrangement is an optional inspection method. The separate head-only D02 test uses a waist movement after the hand withdraws. These tests do not establish that adding a wrist camera increases overall transfer reliability.
