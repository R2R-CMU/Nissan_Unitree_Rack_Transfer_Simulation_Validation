# Two full G1 transfers with rack-based tilt correction

Both B-pillar orders stopped before insertion. The software made **zero tilt corrections** in either full transfer. Both orders needed help and one part dropped. The earlier stock runs from the same two starts reached the receiver and held the part until stopping. Both stock runs also needed help. There were no completed cycles in either pair.

| Starting seed | Original stock controller | Controller with head tilt correction |
| --- | --- | --- |
| 2946971498 | Touched the rack, came within 94.1 mm of the target, then was still holding the part when it stopped at 66.15 s after losing rack localization. | Carried the part to the destination approach. It was still holding the part when it stopped at 39.06 s because the head camera could no longer verify its orientation. Closest approach was 417.9 mm. [Recording](http://100.122.29.80:8770/history?run=stock-head-tilt-ax-2946971498-head-rgbd-s02&camera=policy-head&time=32) |
| 3039155846 | Touched the rack, came within 66.2 mm of the target, then was still holding the part when it stopped at 68.87 s after losing rack localization. | The last opposing finger contact occurred at 14.62 s during pickup. The part reached the floor at 15.10 s. The controller requested help at 18.44 s after it lost sight of the load. [Recording](http://100.122.29.80:8770/history?run=stock-head-tilt-ax-3039155846-head-rgbd-s02&camera=grip&time=13) |

Each pair used identical initial robot and part poses and identical physical racks. The full-source runs diverged upstream during physical execution. Running the candidate on the *same archived sensor inputs* as each stock run reproduced the preceding 1,702 and 1,542 motor updates, including their gains and phases. Its first correction would have been at 34.04 s and 30.84 s, respectively. The full-source outcomes leave the effect of tilt correction during insertion unresolved. [Matched physical results](results.json) · [Experiment protocol](protocol.json)

The candidate uses the same correction function as the [restored-state experiment](../compare.py). It estimates roll and pitch from visible surveyed rack tags and head depth. The head RGB-D camera, joint encoders and IMU are the only sensors. The 5090 ran MuJoCo Warp and rendered the images. The Core i9-14900K ran the control program. No new training episodes were used.

Empty-world replay reproduced all 2,877 candidate motor commands from 464 head exposures. Each candidate run has the genuine head stream and seven other synchronized views. All 16 station video routes returned a byte range and decoded a frame near the terminal time. [Recording checks](playback.json) · [Frozen function fingerprint](freeze-receipt.json)
