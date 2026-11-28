# D02 B-pillar entry on the original rack

The initial run held onto the B-pillar but could not push it into the top receiver. At 35.72 s it started moving toward the opening with the part centre only 10 mm above the seated position. In an earlier physically seated D02 run it approached about 100 mm above that position.

The foot controller asked for +0.29 m/s toward the receiver between 41.0 and 42.68 s. The pelvis actually moved 0.037 m/s away. Later it backed away at 0.15 m/s under a +0.30 m/s command. The printed rack marks in the original head images show this retreat 22.45 s before the original controller stopped.

## What the head can measure

The head camera saw the fixed rack labels. The part label itself disappeared from view during insertion. The estimate uses the last optically measured grasp, the current arm and finger encoders, and a fresh rack pose. The observed height was within 12.1 mm of the physical height over 68 images from three D02 approaches, from 0.8 s before entry to 2.0 s after entry. The measured full rotation of the held part had a 23° mean error on the original unseen run, so the approach includes another look at the part in the aisle. The physical scoring data were compared only after generating the sensor estimates. On an older, physically seated D02 run, the stock head estimated 101.2 mm clearance and 3.53° at entry. The measured physical pose was 100.3 mm and 3.44°. The largest height error in that run’s 23 exposures was 1.8 mm. The estimate used only its head pixels and actuated joint angles. That older archive predates the raw robot-bus recorder, so the joint angles were reconstructed from its trajectory.

## Physical test

The candidate brings the arm back to its last observed configuration if it loses sight of the serial. It then aims the part 92 mm above its seated position while keeping the feet outside the receiver. Three fresh head observations must agree on clearance, lateral alignment and tilt before insertion. During insertion it stops driving forward if three consecutive head measurements show that it is moving back by more than 80 mm. The original rack, cameras and gripper are identical in both controller conditions.

The matched experiment restarts MuJoCo Warp one tick before the original pre-insertion motion, with the original position, velocity, motor state and recorded robot-sensor history. The replay omits the solver's internal warm-start cache. The two fresh physical trials run from pickup with the original seed 2946971498 and the previously unexamined seed 170171902. The controller never receives the scored part pose or contact status.

The physical scores and verified recordings are reported alongside the two individual trial links after each run closes.
