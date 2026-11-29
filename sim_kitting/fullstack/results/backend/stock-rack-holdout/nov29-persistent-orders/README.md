# Can the G1 finish a continuous 15-part rack order?

The team station ran two newly drawn starts on each tag layout. Each order starts with all 15 physical parts in the source rack. The first move is S08 to D08, followed by S09 to D09. The robot keeps its position and each part stays where the robot leaves it. A request for help ends the order.

| Start | Tags | Placed unaided | Attempted | Left unattempted | Sim time to stop | Recordings |
|---|---:|---:|---:|---:|---:|---|
| 4196986951 | 94 | 1 | 2/15 | 13 | 157.24 s | [Robot view](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=policy-head) · [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=grip) |
| 4196986951 | 49 | 1 | 2/15 | 13 | 89.14 s | [Robot view](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4196986951-head-rgbd-shipment&camera=policy-head) · [Hand close-up](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4196986951-head-rgbd-shipment&camera=grip) |
| 3420235617 | 94 | 1 | 2/15 | 13 | 161.64 s | [Robot view](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=policy-head) · [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=grip) |
| 3420235617 | 49 | 0 | 1/15 | 14 | 24.14 s | [Robot view](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3420235617-head-rgbd-shipment&camera=policy-head) · [Hand close-up](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3420235617-head-rgbd-shipment&camera=grip) |

## Nissan measures

| Layout | Completed shipments | Unaided placements / attempted parts | Drops / attempted parts | Help / attempted parts | Failed attempt times |
|---|---:|---:|---:|---:|---|
| 94 tags | 0/2 | 2/4 | 0/4 | 2/4 | 120.02 s, 120.02 s |
| 49 tags | 0/2 | 1/3 | 1/3 | 2/3 | 45.80 s, 24.14 s |

## What happened at each cell

- Start 4196986951, 94 tags. S08 → D08 placed (34.84 s). S09 → D09 sensor execution timeout (120.02 s).
- Start 4196986951, 49 tags. S08 → D08 placed (41.14 s). S09 → D09 placement unverified by camera (45.80 s).
- Matched successful transfer to D08. 34.84 s with part tags and 41.14 s without them.
- Start 3420235617, 94 tags. S08 → D08 placed (39.42 s). S09 → D09 sensor execution timeout (120.02 s).
- Start 3420235617, 49 tags. S08 → D08 camera timeout load observation missing (24.14 s).

## Why the first tagged run stalled

The G1 placed the B-pillar in D08 and returned for the hatch trim in S09. In a post-run physics reconstruction, the right wrist housing touched the shelf above S09 in 741 of 1,095 source-entry samples. From 60 to 130 seconds the controller had a route in 140/140 estimates, and its last visual position fix was a median 0.08 s old. The wrist was hitting the shelf while the robot continued commanding forward motion. The 120-second timeout ended the attempt.

Across the wrist pitch and yaw housings, all 752 sampled contact frames had a normal pointing along the direction of entry. The collision was against the edge facing the robot.

[Watch the hand at 60 seconds](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=grip&time=60) · [Robot's position estimates](second-approach.json) · [Wrist and shelf contacts](second-contacts.json)

With the original approach, 0/85 tested wrist-pitch and starting-posture combinations cleared the rack and stock at all nine positions on a straight approach. The offline check held the shoulder, elbow and fingers at their recorded angles while sweeping wrist pitch within its limits. It does not determine whether a coordinated arm motion fits. [Pitch measurements](pitch-stock-tags94-ba.json)

With the lower approach, 0/61 tested wrist-pitch and starting-posture combinations cleared the rack and stock at all nine positions on a straight approach. The offline check held the shoulder, elbow and fingers at their recorded angles while sweeping wrist pitch within its limits. It does not determine whether a coordinated arm motion fits. [Pitch measurements](pitch-stock-hatch-approach-bh.json)

## Output before the request for help

- 94 tags. 2 verified placements in 318.88 simulated seconds across both orders (0.38 parts per simulated minute). Operator recovery and restart time are excluded.
- 49 tags. 1 verified placements in 113.28 simulated seconds across both orders (0.53 parts per simulated minute). Operator recovery and restart time are excluded.

One head RGB-D camera, joint encoders and an IMU fed the controller. Both layouts used 49 fixed AprilTag 36h11 markers. The 94-tag layout also had 45 part tags. Both kept painted part features. MuJoCo Warp and camera rendering ran on the RTX 5090. The i9-14900K ran the policy and vision, with per-run 95th-percentile policy-update times of 8.9–14.1 ms. Human-video, teleoperation and simulation training episodes were all zero.

Sensor-only replay reproduced 21,616 motor updates from 3,321 head exposures. All 32 recordings played to the end. Unattempted parts do not enter the drop or intervention rates. Two starts on proxy factory racks give limited evidence about repeatability. The team has no measured Nissan geometry or timed operator video for this test.

[Team station with all four shipments](http://100.122.29.80:8770/onboard?tags=94-49#shipments) · [Predeclared test](protocol.json) · [Measurements and recording hashes](results.json) · [Independent single-part results](../nov29-no-part-tags/all-cells/README.md)

![The G1 places the B-pillar, then approaches the hatch trim in the next source cell.](shipment-frames.jpg)
