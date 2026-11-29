# D09 hatch release

In the complete shipment, the G1 started opening while the hatch touched one of the two internal strips. Its center was 101.9 mm above the seat, 29.9 mm short in depth and 16.0 mm off to one side. The shelf surface is 0.873 m above the floor. The head camera had the hand in frame on 7/7 lowering exposures and could read the requested serial on 3/7.

We restored all robot and part positions and velocities, plus the motor commands, at 71.687 s. Both branches replayed all 3,585 prior sensor-driven control updates exactly. The original opened on its timer. The experiment kept the fingers closed until head images could show the part at the assigned seat while the hand lowered, or the system requested help.

| Restored branch | Open command | Drop | Part location at the end | Confirmed completion |
|---|---|---|---|---|
| Original | Yes | At 74.226 s | On the floor, 961.3 mm from the seat | No |
| Support check | No | None during this continuation | Resting on the shelf and one guide, 2.3 mm and 4.05° from the seat | No. Requested help |

The part left the grip while the experimental controller still commanded closed fingers. At the end the hand was clear, linear and angular speed were zero, and the hatch had stayed within seating tolerances for 0.44 s. The head camera returned six poses in 20 exposures during lowering. None met the on-board seat check. This branch produced a physically seated part and an operator intervention.

At the first release decision, the original and guarded branches had the hatch 108.5 and 107.8 mm from its seat, respectively. Both branches had started from the same physical checkpoint with a cold solver cache. The first fresh motor packets already differed at 71.707 s. One pair cannot separate the effect of the gate from variation in subsequent physical contacts.

The fresh branch replays reproduced every command from 400 and 142 motor packets and 57 and 20 head RGB-D exposures. The controller saw only the robot's sensors and the nominal rack and part geometry.

[Follow-up head-camera confirmation](inspection/routed/README.md) · [Complete shipment and its cameras](../README.md) · [Measured shelf contacts and camera visibility](receiver.json) · [Exact branch results](comparison.json) · [Test design](protocol.json)
