# Entering the source rack with a level hand

The G1 approaches the hatch trim with its palm level and its fingers partly folded. During the last reach, the hand reopens and turns to the grasp angle measured from the head camera. The pickup height, rack, contact surfaces and sensors are the same as in the original shipments.

| Start | Approach | Placed / attempted / ordered | Dropped | Needed help | Elapsed | Playback |
|---|---|---|---:|---:|---:|---|
| 4196986951 | Original | 1 / 2 / 15 | 0 | 1 | 157.24 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=policy-head) |
| 4196986951 | Level palm | 1 / 2 / 15 | 0 | 1 | 60.07 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-4196986951-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-4196986951-head-rgbd-shipment&camera=policy-head) |
| 3420235617 | Original | 1 / 2 / 15 | 0 | 1 | 161.64 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=policy-head) |
| 3420235617 | Level palm | 1 / 2 / 15 | 0 | 1 | 76.33 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-3420235617-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-3420235617-head-rgbd-shipment&camera=policy-head) |

## What happened at the shelf

- Start 4196986951, original. S08 → D08 placed (34.84 s). S09 → D09 sensor execution timeout (120.02 s). The sampled contacts were 752/1095 wrist to upper front edge, 0/1095 index and 3/1095 middle finger to supporting shelf.
- Start 4196986951, level palm. S08 → D08 placed (36.38 s). S09 → D09 imu tilt limit (21.49 s). The sampled contacts were 0/30 wrist to upper front edge, 0/30 index and 0/30 middle finger to supporting shelf.
- During the final reach, the thumb and an opposing finger touched the hatch at the same time on 12/83 motor ticks. When the hand closed, opposing contact was present on 0/63 ticks.
- On the same recorded head images and motor/IMU inputs, the first 2,321 commands were identical. The first change was during S09 reach pre at 46.42 s.
- Start 3420235617, original. S08 → D08 placed (39.42 s). S09 → D09 sensor execution timeout (120.02 s). The sampled contacts were 289/1091 wrist to upper front edge, 0/1091 index and 390/1091 middle finger to supporting shelf.
- Start 3420235617, level palm. S08 → D08 placed (41.94 s). S09 → D09 no pinch (32.18 s). The sampled contacts were 0/79 wrist to upper front edge, 0/79 index and 0/79 middle finger to supporting shelf.
- During the final reach, the thumb and an opposing finger touched the hatch at the same time on 0/166 motor ticks. When the hand closed, opposing contact was present on 0/126 ticks.
- On the same recorded head images and motor/IMU inputs, the first 2,557 commands were identical. The first change was during S09 reach pre at 51.15 s.

## Experimental limits

The same two starts informed the posture choice. The offline clearance calculation moved the recorded hand envelope forward by 35 mm and compared the remaining space at the front of S09. It approximates arm geometry and does not account for balance or whether the motors can achieve the target. Only the full physical runs count toward the results above.

One head RGB-D camera, encoders and an IMU fed the unassisted controller. Offline sensor-only replays reproduced all 22,771 original commands. All 32 recorded views played through the final frames. Physics ran on the RTX 5090, inference on the i9-14900K. All four runs used zero new training episodes.

[Study design](protocol.json) · [Offline envelope estimates](entry-envelope.json) · [All scores, contacts and playback receipts](results.json)
