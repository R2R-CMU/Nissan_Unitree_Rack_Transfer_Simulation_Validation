# Can a nine-sign layout finish a mixed shipment?

Each order requests all 15 parts, starting with a B-pillar, a hatch trim and a back-door trim. The robot keeps its pose and the rack inventory between transfers. It stops when an operator is needed.

| Start | Setup | Placed / tried / ordered | Drops | Needed help | Last transfer attempted | Time to stop |
|---|---|---:|---:|---:|---|---:|
| 4196986951 | 13 rack signs | 0/1/15 | 0 | 1 | S08 → D08 | [37.82 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-4196986951-head-rgb-shipment&camera=grip) |
| 3420235617 | 13 rack signs | 0/1/15 | 1 | 1 | S08 → D08 | [44.98 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-3420235617-head-rgb-shipment&camera=grip) |
| 4196986951 | Nine rack signs | 1/2/15 | 0 | 1 | S09 → D09 | [65.67 s](http://100.122.29.80:8770/history?run=stock-face-nine-br-4196986951-head-rgb-shipment&camera=grip) |
| 3420235617 | Nine rack signs | 0/1/15 | 0 | 1 | S08 → D08 | [19.24 s](http://100.122.29.80:8770/history?run=stock-face-nine-br-3420235617-head-rgb-shipment&camera=grip) |

| Setup | Complete shipments | Unaided placements / attempts | Unattempted parts | Unaided parts per simulated minute |
|---|---:|---:|---:|---:|
| 13 rack signs | 0/2 | 0/2 | 28 of 30 | 0.000 |
| Nine rack signs | 0/2 | 1/3 | 27 of 30 | 0.707 |

Both layouts used fixed AprilTag 36h11 markers on the racks. Both controllers used one head color camera, joint encoders, an IMU and the same 15 physical parts with four colored pickup-face dots and side paint. Neither layout used printed signs on the parts. Each seed starts with identical robot and inventory states. All commands reproduced from the recorded sensor inputs, and all eight movies in each order reached its terminal frame.

These are proxy parts and racks. New task-specific training episodes were zero for human video, teleoperation and simulation. The i9-14900K ran the code policy and vision. The RTX 5090 ran the simulation and cameras.

[Compare the orders on the team station](http://100.122.29.80:8770/onboard?test=nine-orders#rack-tests)

## What stopped the nine-sign shipments

Both orders stopped when the head camera could no longer verify the load. We reconstructed contact over the final 0.30 seconds of each order. The part was still pinched between the thumb and an opposing finger, clear of the rack and floor, in both cases.

- S09: 0.20 mm of motion relative to the hand. [Original head view](http://100.122.29.80:8770/history?run=stock-face-nine-br-4196986951-head-rgb-shipment&camera=policy-head)
- S08: 0.27 mm of motion relative to the hand. [Original head view](http://100.122.29.80:8770/history?run=stock-face-nine-br-3420235617-head-rgb-shipment&camera=policy-head)

![Controller head camera and hand replay at the final exposure](head-and-hand-at-stop.jpg)
