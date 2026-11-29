# Back-door finisher at D05

The G1 completed neither of two fresh transfers with slower arm commands. In the run that reached the receiving rack, the part struck the neighboring D04 shelf. Its closest recorded position was 138 mm from the D05 target, with a 63° orientation error. The other run lost the part at pickup.

## Why test the arm speed?

In the original S04 run, the commanded wrist-roll direction reversed 243 times in 266 consecutive insertion updates. Its median absolute speed was 7.99 rad/s. The preceding turn had no such reversals and peaked at 0.44 rad/s on that joint. The test kept the increased receiver grip stiffness and added a 1.5 rad/s limit on each of the seven right-arm joint targets, with acceleration capped at 8 rad/s² during approach, insertion and lowering. The finger torque limits, original rack, head RGB-D camera, joint encoders and IMU stayed the same. [Motor commands by phase](baseline-commands.json) · [Recorded command and encoder positions](wrist.csv) · [Original head-camera frames](source-head.jpg)

## Fresh work orders

| S04 start | Stock | Stronger grip | Stronger grip and slower arm |
| --- | --- | --- | --- |
| 2105861093 | Floor drop during insertion. Localization stop at 51.946 s. | Lift check failed at 32.779 s. | Part slipped at the receiver. The finger encoders triggered help at 43.843 s. |
| 3729651088 | Grasp check failed at 19.379 s. | Grasp check failed at 19.499 s. | Part dropped at pickup. Lift check failed at 13.300 s. |

The new controller required help on 2/2 orders. The official scorer recorded 1/2 floor drops before the stop. On the other order the part had already separated from the fingers at the stop. In a separate one-second Warp continuation holding the last recorded motor commands, it hit the floor 0.520 s later. Both starts therefore lost the part. Neither has an unaided cycle time. The CPU ran code-as-policy and OpenCV. The RTX 5090 ran MuJoCo Warp. The experiment used zero training episodes. Both full-source traces reproduced every command from recorded onboard sensors in a robot-only world. [Full trial scores and compute](full-orders.json) · [Post-stop continuation](post-stop-seed-2105861093.json)

## Matched receiver trials

All trials below restored the same recorded plant and controller state at 29.399 s. The first 1,471 motor updates replayed exactly. Gravity, contacts and motor commands drove subsequent motion. The original recording did not include the solver warm start.

| Controller | Closest approach | Outcome |
| --- | --- | --- |
| Stronger receiver grip | 285 mm | Dropped at 41.402 s. |
| Stronger grip and slower arm, 25-second observation | 125 mm | First touched D04. Contacted the D05 divider 124 mm off to the side and 53° out of alignment. The part was still in the hand when observation ended at 54.407 s. |
| Same slower-arm controller, independent repeat | 134 mm | Again touched D04 first. Requested help at 40.642 s. Dropped at 41.062 s. |

Both slower-arm restorations first touched the D04 shelf at 34.019 s. The first run reached the target depth and height while the part was still one divider away. All three receiver trials ended without a verified placement. Reacquiring the D05 marker and checking the part's orientation before inserting addresses the measured lateral and angular errors. [First restoration](geometry-restored-candidate.json) · [Repeat](geometry-terminal-candidate.json) · [Full-source approach](geometry-door-rate-bc-2105861093-head-rgbd-s04.json)

The complete recordings open at the point of interest. The camera selector includes the original G1 head-camera feed. [Receiver slip](http://100.122.29.80:8770/history?run=door-rate-bc-2105861093-head-rgbd-s04&camera=grip&time=39) · [Pickup failure](http://100.122.29.80:8770/history?run=door-rate-bc-3729651088-head-rgbd-s04&camera=grip&time=10)
