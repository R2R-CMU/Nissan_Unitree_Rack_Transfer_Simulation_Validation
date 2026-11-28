# D02 B-pillar entry on the original rack

The initial run held onto the B-pillar but could not push it into the top receiver. At 35.72 s it started moving toward the opening with the part centre only 10 mm above the seated position. In an earlier physically seated D02 run it approached about 100 mm above that position.

The foot controller asked for +0.29 m/s toward the receiver between 41.0 and 42.68 s. The pelvis actually moved 0.037 m/s away. Later it backed away at 0.15 m/s under a +0.30 m/s command. The printed rack marks in the original head images show this retreat 22.45 s before the original controller stopped.

## What the head can measure

The head camera saw the fixed rack labels. The part label itself disappeared from view during insertion. The estimate uses the last optically measured grasp, the current arm and finger encoders, and a fresh rack pose. The observed height was within 12.1 mm of the physical height over 68 images from three D02 approaches, from 0.8 s before entry to 2.0 s after entry. The measured full rotation of the held part had a 23° mean error on the original unseen run, so the approach includes another look at the part in the aisle. The physical scoring data were compared only after generating the sensor estimates. On an older, physically seated D02 run, the stock head estimated 101.2 mm clearance and 3.53° at entry. The measured physical pose was 100.3 mm and 3.44°. The largest height error in that run’s 23 exposures was 1.8 mm. The estimate used only its head pixels and actuated joint angles. That older archive predates the raw robot-bus recorder, so the joint angles were reconstructed from its trajectory.

## Physical test

The candidate brings the arm back to its last observed configuration if it loses sight of the serial. It then aims the part 92 mm above its seated position while keeping the feet outside the receiver. Three fresh head observations must agree on clearance, lateral alignment and tilt before insertion. During insertion it stops driving forward if three consecutive head measurements show that it is moving back by more than 80 mm. The original rack, cameras and gripper are identical in both controller conditions.

The matched experiment restarts MuJoCo Warp one tick before the original pre-insertion motion, with the original position, velocity, motor state and recorded robot-sensor history. The replay omits the solver's internal warm-start cache. The two fresh physical trials run from pickup with the original seed 2946971498 and the previously unexamined seed 170171903. The controller never receives the scored part pose or contact status.

## Outcomes

| Full-source G1 run | Lift | Physical result | Time to request help |
|---|---:|---|---:|
| [Original seed 2946971498, head view](http://100.122.29.80:8770/onboard?trial=stock-bpillar-aq2-2946971498-head-rgbd-s02&camera=policy-head&time=45.82) | 119.2 mm | Carried to the receiver. The head could not reacquire the part. Kept the part in hand. | 47.825 s |
| [Unseen seed 170171903, head view](http://100.122.29.80:8770/onboard?trial=stock-bpillar-aq2-170171903-head-rgbd-s02&camera=policy-head&time=25.74) | 166.0 mm | Reacquired the part after 0.52 s. The measured clearance peaked at 26.5 mm while the part was 153 mm to the side and 34° off. Kept the part in hand. | 31.738 s |

Zero of two attempts completed, zero dropped, and both required help. A successful cycle time is unavailable. These code-as-policy trials used zero training episodes in each reported category. Physics and camera image generation ran on the RTX 5090, and control inference ran on the i9-14900K. The simulated Orin's performance has not been measured. Both full scenes match the stock reference in all 140 named rack-cell geometries.

All seven Blender camera angles and the original policy-head recording for both trials were checked through the team station. The 25 fps Blender recordings span 47.84 s and 31.72 s. Choose the grip view in the same player to see the physical payload.

The recorded 470 and 234 head exposures and the two motor buses reproduce the original commands and stop decisions exactly in a robot-only model, across 2,392 and 1,588 ticks. Both trials used one head RGB-D camera.

**Matched incoming state.** The baseline kept forcing entry and drifted 1.75 m out of the receiver after about 21 s. The corrected branch saw the serial again at 35.48 s, then stopped outside the receiver at 40.56 s. Its highest measured clearance was 56.9 mm, at which point it was 278 mm off sideways and 82° off orientation. The independent physical trace 80 ms later measured 297 mm and 87°. The same 1,702 original upstream commands reproduced exactly before each physical restart.

**Why the original full run could not see the part again.** In the last successfully decoded exposure, marker 406 was 31.2° right of centre, only 11 pixels from the image boundary. Across all 16 actual reinspection exposures there were zero decodes. The reconstructed physical centre projected from x=625 to x=1005 on a 640-pixel image. Even when a complete marker was in the image, it was edge-on or facing away. Simply returning to the last saved arm posture did not recover a useful viewpoint. A subsequent test could actively centre the visible serial while the feet hold station, and use a separate head-visible grasp and arm posture for the high approach. No successful stock D02 insertion is claimed here.
