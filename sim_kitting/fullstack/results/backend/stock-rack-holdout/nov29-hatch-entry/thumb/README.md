# Can the G1 position its thumb for the hatch pickup?

The G1 uses its head camera to find the hatch and joint encoders to locate its fingertips. During the final reach it bends the three thumb joints independently. The rack, the wrist approach and the conditions for closing the hand match the preceding test.

| Shipment start | Approach | Placed / attempted / ordered | Drops | Needed help | Time to stop | View |
|---|---|---:|---:|---:|---:|---|
| 4196986951 | Previous grasp | 1 / 2 / 15 | 0 | 1 | 56.23 s | [Hand](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-4196986951-head-rgbd-shipment&camera=grip) · [Head](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-4196986951-head-rgbd-shipment&camera=policy-head) |
| 4196986951 | Independent thumb | 1 / 2 / 15 | 0 | 1 | 69.27 s | [Hand](http://100.122.29.80:8770/history?run=stock-hatch-thumb-bn-4196986951-head-rgbd-shipment&camera=grip) · [Head](http://100.122.29.80:8770/history?run=stock-hatch-thumb-bn-4196986951-head-rgbd-shipment&camera=policy-head) |
| 3420235617 | Previous grasp | 1 / 2 / 15 | 0 | 1 | 54.73 s | [Hand](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-3420235617-head-rgbd-shipment&camera=grip) · [Head](http://100.122.29.80:8770/history?run=stock-hatch-pinch-bm-3420235617-head-rgbd-shipment&camera=policy-head) |
| 3420235617 | Independent thumb | 1 / 2 / 15 | 1 | 1 | 79.82 s | [Hand](http://100.122.29.80:8770/history?run=stock-hatch-thumb-bn-3420235617-head-rgbd-shipment&camera=grip) · [Head](http://100.122.29.80:8770/history?run=stock-hatch-thumb-bn-3420235617-head-rgbd-shipment&camera=policy-head) |

## What the hand actually did

- Start 4196986951. S08 → D08 placed in 40.32 s; S09 → D09 source observation missing in 24.64 s.
  - During enter, the thumb touched the hatch on 0/164 motor ticks. The thumb and an opposing digit both touched it on 0 ticks.
  - During reach, the thumb touched the hatch on 0/33 motor ticks. The thumb and an opposing digit both touched it on 0 ticks.
  - During close, the thumb touched the hatch on 0/63 motor ticks. The thumb and an opposing digit both touched it on 0 ticks.
  - Minimum thumb-pad gap to the hatch pickup face during the last reach was 41.8 mm (previously 33.8 mm). Median gap was 45.9 mm (previously 52.4 mm).
  - At the command to close, the head observation was 0.72 s old. Over that interval, the free part had shifted 34.0 mm and rotated 20.9°. The physical thumb pad was 46.3 mm from the pickup face.
  - On identical recorded head, encoder and IMU input, the first 2,662 commands matched the previous controller. Only the three thumb motors changed on the first differing command, during S09 final reach.
  - The fresh paired physics traces first differed at 0.02 s. The runs started with identical body states; only the fixed-input replay can isolate the first software difference from run-to-run physics variation.
- Start 3420235617. S08 → D08 placed in 35.72 s; S09 → D09 placement unverified by camera in 41.90 s.
  - During enter, the thumb touched the hatch on 0/150 motor ticks. The thumb and an opposing digit both touched it on 0 ticks.
  - During reach, the thumb touched the hatch on 0/7 motor ticks. The thumb and an opposing digit both touched it on 0 ticks.
  - During close, the thumb touched the hatch on 49/63 motor ticks. The thumb and an opposing digit both touched it on 45 ticks.
  - During lift, the thumb touched the hatch on 50/50 motor ticks. The thumb and an opposing digit both touched it on 50 ticks.
  - During extract, the thumb touched the hatch on 165/165 motor ticks. The thumb and an opposing digit both touched it on 165 ticks.
  - Minimum thumb-pad gap to the hatch pickup face during the last reach was 7.2 mm (previously 21.7 mm). Median gap was 14.4 mm (previously 41.8 mm).
  - At the command to close, the head observation was 0.16 s old. Over that interval, the free part had shifted 1.2 mm and rotated 0.9°. The physical thumb pad was 5.5 mm from the pickup face.
  - On identical recorded head, encoder and IMU input, the first 2,587 commands matched the previous controller. Only the three thumb motors changed on the first differing command, during S09 final reach.
  - The fresh paired physics traces first differed at 0.02 s. The runs started with identical body states; only the fixed-input replay can isolate the first software difference from run-to-run physics variation.

## Checks and limits

All 13,005 commands for these four shipments replayed exactly from the recorded robot sensors. The 32 full-length camera streams decoded at their terminal frames. The real-time controller ran on the i9-14900K; the RTX 5090 ran MuJoCo Warp. The study used zero new human-video, teleoperation or simulation training episodes. These two starts had been used during design.

[Frozen changes](waypoint.json) · [Study design](protocol.json) · [Per-order results and cameras](results.json) · [What happened at the D09 shelf](release/README.md) · [Full shipment with the support check and head inspection](integrated/README.md)
