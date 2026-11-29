# Closing on the observed hatch pickup location

The G1 uses its last head-camera observation of the hatch and its encoded finger positions to bring the pads toward the pickup boss. It starts closing when the thumb and an opposing finger bracket the pickup area. The wrist holds its measured position and angle as the fingers close. If it cannot confirm that alignment, it requests help.

| Start | Approach | Placed / attempted / ordered | Dropped | Needed help | Elapsed | Playback |
|---|---|---|---:|---:|---:|---|
| 4196986951 | Level palm | 1 / 2 / 15 | 0 | 1 | 60.07 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-4196986951-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-4196986951-head-rgbd-shipment&camera=policy-head) |
| 4196986951 | Visual pinch | 1 / 2 / 15 | 0 | 1 | 56.23 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-4196986951-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-4196986951-head-rgbd-shipment&camera=policy-head) |
| 3420235617 | Level palm | 1 / 2 / 15 | 0 | 1 | 76.33 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-3420235617-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-hatch-level-bk-3420235617-head-rgbd-shipment&camera=policy-head) |
| 3420235617 | Visual pinch | 1 / 2 / 15 | 0 | 1 | 54.73 s | [Hand close-up](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-3420235617-head-rgbd-shipment&camera=grip) · [Head camera](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-3420235617-head-rgbd-shipment&camera=policy-head) |

## What happened at the shelf

- Start 4196986951, level palm. S08 → D08 placed (36.38 s). S09 → D09 imu tilt limit (21.49 s). The sampled contacts were 0/30 wrist to upper front edge, 0/30 index and 0/30 middle finger to supporting shelf.
- Start 4196986951, visual pinch. S08 → D08 placed (35.32 s). S09 → D09 hatch pad alignment unconfirmed (18.71 s). The sampled contacts were 0/30 wrist to upper front edge, 0/30 index and 0/30 middle finger to supporting shelf.
- The camera had seen the pickup feature within the previous second on 74/150 final-reach ticks. On those 74 ticks, the thumb and opposing pad were on opposite sides within the allowed distances on 74 ticks. Both pads overlapped the pickup window on 0 ticks and their midpoint was inside the allowed region on 59 ticks. All conditions held together on 0 ticks.
- On 74/74 fresh observations, the thumb was outside the fore/aft pickup window. In the physics record, the smallest gap between the thumb pad and the grasp face was 33.8 mm. The median gap was 52.4 mm.
- On the same recorded head images and motor/IMU inputs, the first 2,658 commands were identical. The first change was during S09 reach at 53.17 s.
- Start 3420235617, level palm. S08 → D08 placed (41.94 s). S09 → D09 no pinch (32.18 s). The sampled contacts were 0/79 wrist to upper front edge, 0/79 index and 0/79 middle finger to supporting shelf.
- Start 3420235617, visual pinch. S08 → D08 placed (34.82 s). S09 → D09 hatch pad alignment unconfirmed (15.17 s). The sampled contacts were 0/30 wrist to upper front edge, 0/30 index and 0/30 middle finger to supporting shelf.
- The camera had seen the pickup feature within the previous second on 146/150 final-reach ticks. On those 146 ticks, the thumb and opposing pad were on opposite sides within the allowed distances on 114 ticks. Both pads overlapped the pickup window on 0 ticks and their midpoint was inside the allowed region on 91 ticks. All conditions held together on 0 ticks.
- On 146/146 fresh observations, the thumb was outside the fore/aft pickup window. In the physics record, the smallest gap between the thumb pad and the grasp face was 21.7 mm. The median gap was 41.8 mm.
- On the same recorded head images and motor/IMU inputs, the first 2,937 commands were identical. The first change was during S09 reach at 58.75 s.

## Experimental limits

The same two starts informed the visual alignment rule. A part pose older than one second cannot start closure. Ground-truth contact was read only by the independent scorer after the run. Each 15-part order starts from its full original inventory.

One head RGB-D camera, encoders and an IMU fed the unassisted controller. Offline sensor-only replays reproduced all 12,370 original commands. All 32 recorded views played through the final frames. Physics ran on the RTX 5090, inference on the i9-14900K. All four runs used zero new training episodes.

With the wrist held at its recorded pose and an opposing finger already touching the trim, an offline scan of the three thumb joints found positions that reached the pickup boss in 5/5 and 9/15 snapshots. The scan varied each thumb joint up to 30 degrees. It omits collisions, contact forces and motor limits beyond the joint ranges. An actual pickup with independent thumb positioning still needs a physical trial.

[Study design](protocol.json) · [Prior level-hand control](../README.md) · [Per-run scores and recordings](results.json)
