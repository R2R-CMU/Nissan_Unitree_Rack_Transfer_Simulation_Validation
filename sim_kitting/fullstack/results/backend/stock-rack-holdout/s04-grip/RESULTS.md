# Tracking a back-door finisher with the G1 hand

The original S04 → D05 simulation kept the right hand commanded closed as the finisher slipped. At 36.42 s the thumb and middle finger were still touching the part. Both finger encoders then moved close to their fully closed angles. Three successive samples placed all seven joints within 0.025 rad of the closed grasp shape by 36.52 s. At that point the part had already left the pads. It reached the floor at 36.92 s.

The tested controller watches for that transition only after the robot has established an opposed grasp. At the receiving rack, it also raises finger position gain from 4.2 to 6.3 over 0.70 s. Motor torque limits and the grasp angles are the same as in the stock simulator. The interlock requests help after a sustained unloading signal. The archive includes objective kinematics and contact geometry for scoring. The active controller uses finger encoders for the alarm.

## Recorded sensor check

Nine existing work orders requested the same part family. Six reached the carrying phase. Three finished with a scored drop, and the encoder check triggered on each of those. The two S04 alarms came 0.40 and 0.42 s before floor contact. All three parts had already lost opposing finger contact when the alarm fired. The three other eligible trials remained clear, including two verified S07 placements. The remaining three trials stopped before the detector could run. [Per-trial sensor histories](sensor-replay.json)

## Complete work orders on the original rack

| Program | Seed 2105861093 | Seed 3729651088 |
| --- | --- | --- |
| Stock | The trim slipped during insertion. Operator intervention after 51.946 s. | Grasp confirmation failed at 19.379 s. |
| Additional grip monitoring and increased stiffness at the receiver | Lift confirmation failed at 32.779 s. | Grasp confirmation failed at 19.499 s. |

All four orders requested operator help. Neither full-route candidate reached the point where the receiver grip settings took effect. The stock trial at seed 2105861093 is the original archived failure. Both candidate trials and the stock trial at seed 3729651088 started anew with the robot in the aisle and stock in the source rack. The second seed was selected before testing. No automatic transfer was verified in these four orders.

## Paired physics from the same grasp

The two MuJoCo Warp continuations began at 29.399 s, immediately before the arm approached D05. They shared the same complete plant position, velocity and motor targets. Replaying the previous 1,471 sensor and motor updates reproduced the controller commands and gains exactly. The source recording had no solver warm-start snapshot. Each restart advanced its own contact physics on the original rack.

| Measurement | Stock | Increased stiffness and loss detection |
| --- | ---: | ---: |
| Last opposing finger contact | 36.820 s | 40.862 s |
| Distance from target at last contact | 329.7 mm | 387.1 mm |
| Operator request | 44.323 s, rack localization lost | 40.962 s, hand unloaded |
| Floor contact | 37.481 s | 41.402 s |
| Verified placements | 0 | 0 |

The stronger grip retained the trim for 4.04 s longer in this pair. The encoder alarm identified the loss 0.44 s before floor impact. A separate 0.80 s continuation after the request confirmed that the already falling trim still hit the floor. These restored runs are excluded from the complete-work-order figures.

[Matched baseline trajectory measurements](restored-stock.json) · [Matched stronger-grip trajectory measurements](restored-retention.json) · [Recorded encoder traces](finger-trace.png) · [Full-duration team recordings for all four orders](station-playback.json)
