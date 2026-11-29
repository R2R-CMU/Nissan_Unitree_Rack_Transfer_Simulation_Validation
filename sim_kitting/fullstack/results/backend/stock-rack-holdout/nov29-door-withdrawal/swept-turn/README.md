# Turning with a back-door trim in the G1’s right hand

The previous G1 policy could clear the source opening, then swing the trim back against another pocket on its way to the assembly rack. This experiment adds a backward step and a turn in the aisle. It uses the two head images that certify a grasp, the part drawing, and the current hand and pelvis poses to calculate how far the farthest corner can swing. The G1 backs away, keeps the grasping arm in its measured posture, and starts the turn when the estimated clearance reaches 120 mm. It tracks that clearance while moving. The robot then hands control back to its normal destination approach.

## Full orders on the original rack

| Source → destination | Controller | Placed | Dropped | Help | End time | Stop reason |
|---|---|---:|---:|---:|---:|---|
| S04 → D05 | [Straight exit](http://100.122.29.80:8770/history?run=door-withdraw-edge-bj-2528961609-head-rgbd-s04&camera=grip) | 0 | 0 | 1 | 28.459 s | head localization lost |
| S04 → D05 | [Back away and turn](http://100.122.29.80:8770/history?run=door-swept-turn-bk-2528961609-head-rgbd-s04&camera=grip) | 0 | 1 | 1 | 12.580 s | lift unverified by camera |
| S07 → D07 | [Straight exit](http://100.122.29.80:8770/history?run=door-withdraw-edge-bj-2338871477-head-rgbd-s07&camera=grip) | 0 | 1 | 1 | 29.859 s | load observation missing |
| S07 → D07 | [Back away and turn](http://100.122.29.80:8770/history?run=door-swept-turn-bk-2338871477-head-rgbd-s07&camera=grip) | 0 | 0 | 1 | 49.926 s | no pinch |

Both pairs start with the same original rack geometry, part orientation, robot configuration and seed. We selected these two orders because of earlier failures. Elapsed time for a failed order measures time to stop.

S04 stopped before the new maneuver.

S07 stopped before the new maneuver.

## Continuing from the same held part

These two branches restore the first S07 source grasp. Both reproduce the original 742 motor commands before the checkpoint, then continue independently until a terminal decision or 45 additional seconds. These are mechanism tests, excluded from the full-order counts.

| Branch | Elapsed after restore | Placement | Floor contact | End state | Source contact samples from clearance to destination |
|---|---:|---:|---:|---|---:|
| Straight exit | 26.703 s | 1 | 0 | finished | 20 samples |
| Back away and turn | 33.245 s | 0 | 0 | placement unverified by camera | 0 samples |

The straight exit continuation ended 33.96 mm and 19.57° from the D07 target. The part came to rest in the requested pocket. 

![Four original head exposures from the accepted saved-grasp continuation](s07-control-placed.jpg)

The back away and turn continuation ended 113.42 mm and 30.68° from the D07 target. The part came to rest in the requested pocket. The G1 began the turn with 187.9 mm of estimated room and handed off to navigation at 73.1°.


All fresh full orders use one G1 head camera, joint encoders, gyroscope and accelerometer. The CPU ran the controller, and the RTX 5090 stepped MuJoCo Warp and rendered images. All training-episode counts are zero.

- S04 reproduced 630 motor commands exactly from 113 head exposures and proprioception. Eight full videos matched the physical trajectory and decoded at the end. [Station cameras](http://100.122.29.80:8770/history?run=door-swept-turn-bk-2528961609-head-rgbd-s04&camera=grip)
- S07 reproduced 2,497 motor commands exactly from 414 head exposures and proprioception. Eight full videos matched the physical trajectory and decoded at the end. [Station cameras](http://100.122.29.80:8770/history?run=door-swept-turn-bk-2338871477-head-rgbd-s07&camera=grip)

[Predeclared protocol](protocol.json) · [Run evidence](results.json) · [Experimental controller change](candidate.patch) · [Straight-exit continuation](restore-s07-control.json) · [Swept-turn continuation](restore-s07-candidate.json)
