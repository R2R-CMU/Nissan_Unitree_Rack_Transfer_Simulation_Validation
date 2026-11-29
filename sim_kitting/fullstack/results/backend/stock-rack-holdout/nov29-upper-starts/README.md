# Four new starts on the original top row

The G1 completed **0 of 4** full-source transfers without help. One back-door finisher dropped during pickup. The other three parts stayed off the floor. All four orders needed an operator. The same frozen controller previously completed 0 of 5 top-row orders, giving **0 of 9 unaided with 4 drops** across the two groups. The four new starts covered three part families. [First five top-row orders](../top-row.md) · [Predeclared orders](protocol.json)

| Route and part | What happened | Time to stop | Recording |
| --- | --- | ---: | --- |
| S01 → D01, back-door | Thumb and middle finger lost their opposing grip during extraction. The part hit the floor at 15.12 s. | 18.62 s | [Right hand at 13 s](http://100.122.29.80:8770/history?run=stock-pilot-am-351510092-head-rgbd-s01&camera=grip&time=13) |
| S13 → D04, back-door | The thumb and index finger briefly touched the part together. The hand never secured it for a transfer. | 23.98 s | [Pickup at 9 s](http://100.122.29.80:8770/history?run=stock-pilot-am-4086911384-head-rgbd-s13&camera=grip&time=9) |
| S03 → D03, upper hatch | The robot carried the part and stopped with it still in hand after the camera could no longer confirm its orientation. Its closest approach was 305 mm from the target. | 29.00 s | [Head camera during the turn](http://100.122.29.80:8770/history?run=stock-pilot-am-4195496235-head-rgbd-s03&camera=policy-head&time=24) |
| S02 → D02, B-pillar | The part touched its shelf at 37.26 s and came within 66.2 mm of the target at 40.50 s. During insertion it also touched both guides and a divider. The hand kept its grip. By the time the robot stopped, the head camera faced the floor and could no longer locate the rack. | 68.87 s | [Insertion at 36 s](http://100.122.29.80:8770/history?run=stock-pilot-am-3039155846-head-rgbd-s02&camera=grip&time=36) |

All four trials used MuJoCo Warp on the RTX 5090. The control program ran on the i9-14900K. Controller processing time at the 95th percentile ranged from 7.20 to 11.56 ms per update across the four runs. No new training episodes were used. Until a transfer completes, there is no successful cycle time or speed comparison to report. The tests used the existing proxy geometry. All 140 rack cell geometries matched the inspection-D reference.

## What happened during the D01 extraction

Both fingers still touched the part at 14.04 s. Twenty milliseconds later only the middle finger contacted it, with up to 5.77 mm overlap in the saved contact geometry. In the next 20 ms the loose part moved at 5.50 m/s. Its center reached 2.07 m above the floor. Most of its reported 0.957 m rise took place after it left the hand. The earlier D01 start also dropped its part, with 0.40 m/s immediately after it lost the opposing grip. The new run counts as a drop. The high speed warrants checking fingertip compliance and contact simulation before transferring this grip to hardware. The saved poses measure motion and contact overlap at 50 Hz. They do not provide substep contact forces. [Contact samples from both starts](source-extraction.json)

## Sensor and recording checks

Replaying the head RGB-D images, joint encoders and IMU reproduced all 7,027 motor updates from 1,112 head exposures exactly. Replacing the images with dark frames stopped the policy at initial localization in every run. The independent scorer used the recorded world poses after each run to measure fingertip contact, shelf contact and part motion. The four images below are the exposures nearest the last recorded opposing finger contact in each trial. D01 and D04 show the source rack. D03 shows the arm in front of the destination. D02 shows the floor when localization failed. [Per-order measurements and initial poses](results.json) · [Verified recordings](playback.json)

![Four actual G1 camera exposures at the last opposing fingertip contact](heldout-head.jpg)
