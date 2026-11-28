# What the G1 can see after a missed door-trim grasp

In the archived work order, the back-door finisher at S04 goes to D05 and the one at S13 goes to D04. The B-pillar at S05 goes to D06. The tests below use saved head-camera images, registered depth and finger/arm encoders from those work orders. Every number comes from an existing 5090 run. The archived controller, sensor captures and physics trajectories are unchanged.

## Detecting a moved part

The right hand disturbed the S04 trim on two independent starts. On both, the G1 could read the requested serial again after it backed out. Registering the moving serial and surveyed rack tags to the same head-depth image recovered the new part pose. The original controller compares candidate orientations to an upright prior and rejects a difference exceeding 1.45 radians (83.1°). On receiver-L, the shifted part was visible but lay outside that range.

| Archived run | Three consistent images available at | Estimated change from initial stock | Estimated tilt from horizontal | Independent pose error at that instant | Time remaining to original help request |
| --- | ---: | --- | ---: | --- | ---: |
| [Receiver L, S04 → D05](http://100.122.29.80:8770/onboard?trial=receiver-l-2073922251-head-rgbd-s04&camera=policy-head&time=22.22) | 22.219 s | 65.45 mm and 90.46° | 21.34° | 6.89 mm and 0.73° | 3.92 s |
| [Insertion E, S04 → D05](http://100.122.29.80:8770/onboard?trial=insertion-e-4044164444-head-rgbd-s04&camera=policy-head&time=14.72) | 14.720 s | 72.02 mm and 54.88° | 0.44° | 0.63 mm and 0.47° | 21.36 s |

The replay flags movement after a failed pinch when three timestamped images agree. Each must show the requested serial, at least two surveyed source tags and a depth fit for the part and rack. Successive poses must be within 10 mm and 6° over exposures at most 0.25 s apart. The tested trigger was 30 mm displacement and 25° rotation from the initial stock pose. These are diagnostic settings. The reported lead times describe the existing recordings. A physically faster or successful regrasp still requires a controlled trial.

Before the first reach, 31 additional readings of the stationary parts stayed within 1.62 mm and 2.32° of their reference poses. On a separate S13 retry with zero scored lift, the camera had no qualifying measurement and the check abstained. Two-image-plane rack tags alone gave a 24.95 mm error in one S04 case. Fitting the already available depth of both surveyed tag faces reduced that to 6.89 mm. Three distinct surveyed tags later yielded 0.39 mm error in the same case. A Cartesian regrasp needs its own position accuracy and collision checks.

## When the serial is hidden

- The original head recorded no requested serial in any of the 21 reach/close exposures on either receiver-L S04 or S13. Insertion-E reproduced that loss. A mandatory near-grasp serial check would also stop S05 B-pillar pickup, which physically carried the part despite 0/21 visible reach/close frames.
- After one missed pinch, use positive optical evidence to report that the part moved and measure its new pose. Keep the grasp/release checks in force. A badly tilted part warrants operator help. A level part that rotated needs a collision-checked approach based on its measured heading.
- S13 needs a separately validated view after backing away or a better grasp trajectory. This replay supplies no basis for declaring a grip or a drop from an empty image.

The per-frame receipt records the serial IDs, rack IDs, camera fit, timing and robot-bus fingerprints. The optical estimator reads robot-only calibration, camera pixels, depth and joint encoders. The separate evaluation program reads recorded free-body poses only after the optical decisions. No new physics job was executed. E and L are distinct original source trials and do not share an identical receiving fixture. The two supplementary successful S07 controls have a revised passive print layout.

## Original S03 hatch handoff

On two original-rack trials, the source grip looked similar. The head measured the flange 15–19 mm from the requested palm point on seed 1059548187 and 11–15 mm on 3031396671. On the first, the hand continued holding the part. Its serial was hidden in all 43 extraction exposures. Scoring reconstructed a palm offset of 8.9–14.2 mm at sampled instants from 14.8–18.3 seconds. On the second, the controller started carrying at 16.78 seconds. At 16.92 seconds one head image gave a 76.83 mm offset. The independent evaluator measured 77.0 mm then, up from 40.3 mm at the handoff. The part reached the floor by 17.7 seconds. The single reading identified slip after it had begun. These histories do not establish that stopping would have saved the part.
