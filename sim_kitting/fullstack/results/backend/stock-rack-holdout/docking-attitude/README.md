# The G1 steps backward at D02

On the original B-pillar run, the G1 stepped 85 cm away from the rack between 55.0 and 60.7 seconds while its gait was asking it to walk forward. Every measured step landed farther back. The median speed of a foot contact point against the floor was 0.014 m/s. No part of the robot touched the receiving rack during those 285 samples. The foot placement explains much more of the retreat than sliding on the floor. [Forward commands and measured motion](../d02-approach/baseline-sensor-evidence.json) · [Foot contacts](sensor-and-footing-2946971498.json)

The stock controller estimates its tilt from the pelvis IMU. The head RGB-D camera can also measure tilt when it sees two or more surveyed rack or floor markers. We replayed the original camera images and compared both estimates to the physical pelvis orientation at the same instants. The original motor commands reproduced exactly. The optical estimate used the camera image, depth, joint encoders and the fixed marker map. The scoring pass used the simulated pelvis pose only after both estimates were saved.

| Original full-source B-pillar start | Head frames with a usable marker fit during insertion | Median tilt error from the stock estimator | Median tilt error from head markers |
| --- | ---: | ---: | ---: |
| [2946971498](sensor-and-footing-2946971498.json) | 232 | 4.47° | 0.09° |
| [3039155846](sensor-and-footing-3039155846.json) | 281 | 3.90° | 0.07° |

## Matched entries into the top pocket

We restarted each order just before insertion, after replaying the first 1,702 or 1,536 motor updates exactly. Each pair shared the same starting joint positions, velocities and motor commands. The Warp solver restarted without its hidden warm-start cache. The candidate corrected tilt by up to 1° per head exposure, using the same head camera throughout. Both conditions used the same original rack and active right hand.

| Start | Controller | Median tilt error during insertion | Closest part center to seat | Result |
| --- | --- | ---: | ---: | --- |
| 2946971498 | Stock | 4.31° | 53.2 mm | Still inserting at the 48 s cutoff |
| 2946971498 | Head-corrected | 0.29° | 35.5 mm | Still inserting at the 48 s cutoff |
| 3039155846 | Stock | 4.02° | 125.6 mm | Lost localization after 29.6 s |
| 3039155846 | Head-corrected | 0.29° | 33.1 mm | Still inserting at the 48 s cutoff |

All four parts contacted the assigned pocket. Three still had opposing finger contact at the end. The second corrected run lost that contact by the cutoff, and its part was 38.9° out of alignment at its closest point. Reducing the robot's tilt error helped it approach the rack, but the hand still had to align the part and release it onto the shelf. These four restarts did not produce a completed transfer or a cycle time. [Matched states and physical traces](matched-checkpoints.json)

Two fresh orders then tested the same correction from the source rack. Both needed help before they reached the phase where correction begins. On the first start the camera could not confirm the B-pillar's orientation. On the second the part dropped during pickup. Both recorded zero corrections, so an end-to-end benefit remains unmeasured. [Full-source scores](full-source/results.json) · [First recording](http://100.122.29.80:8770/history?run=stock-head-tilt-ax-2946971498-head-rgbd-s02&camera=policy-head) · [Second recording](http://100.122.29.80:8770/history?run=stock-head-tilt-ax-3039155846-head-rgbd-s02&camera=grip)
