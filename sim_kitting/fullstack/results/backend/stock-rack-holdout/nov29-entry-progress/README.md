# Detecting a blocked approach to the source rack

The G1 checks whether its base is advancing while it is trying to enter a source cell. It uses the position estimated from the head camera, the leg encoders and the IMU. If the robot repeatedly commands forward motion without making progress, it stops and asks for help.

| Start | Controller | Placed / tried | Drops / tried | Help / tried | Elapsed | Recording |
|---|---|---:|---:|---:|---:|---|
| 1 | Original | 1/2 | 0/2 | 1/2 | 157.24 s | [G1 head camera](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=grip) |
| 1 | Progress check | 0/1 | 0/1 | 1/1 | 37.70 s | [G1 head camera](http://100.122.29.80:8770/history?run=stock-entry-progress-bk-4196986951-head-rgbd-shipment&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-entry-progress-bk-4196986951-head-rgbd-shipment&camera=grip) |
| 2 | Original | 1/2 | 0/2 | 1/2 | 161.64 s | [G1 head camera](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=grip) |
| 2 | Progress check | 1/2 | 0/2 | 1/2 | 65.19 s | [G1 head camera](http://100.122.29.80:8770/history?run=stock-entry-progress-bk-3420235617-head-rgbd-shipment&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-entry-progress-bk-3420235617-head-rgbd-shipment&camera=grip) |

## Physical work orders

- Start 4196986951, control. S08→D08 placed at 34.84 s. S09→D09 sensor execution timeout at 120.02 s. 13 of 15 unattempted. The progress check fired 0 time(s).
- Start 4196986951, candidate. S08→D08 placement unverified by camera at 37.70 s. 14 of 15 unattempted. The progress check fired 0 time(s).
- The bodies started at identical positions. Recorded velocities first differed by more than 1e-8 at 0.020 s, before a progress check could act.
- Start 3420235617, control. S08→D08 placed at 39.42 s. S09→D09 sensor execution timeout at 120.02 s. 13 of 15 unattempted. The progress check fired 0 time(s).
- Start 3420235617, candidate. S08→D08 placed at 36.98 s. S09→D09 imu tilt limit at 26.01 s. 13 of 15 unattempted. The progress check fired 0 time(s).
- The bodies started at identical positions. Recorded velocities first differed by more than 1e-8 at 0.020 s, before a progress check could act.

## Sensor replay

The unchanged controller reproduced every motor command from the original camera, encoder and IMU streams. The progress check was observed silently on 15 individual rack cells, two other D08 starts, and the two original 15-part orders. It raised an alert on 0 of 17 individual orders, including 0 of 3 completed transfers.

- [Original stock-tags94-ba-4196986951-head-rgbd-shipment](http://100.122.29.80:8770/history?run=stock-tags94-ba-4196986951-head-rgbd-shipment&camera=grip&time=55.87). The first alert was at 55.87 s, with -12.2 mm advance in 6.0 s. The original recording continued to 157.24 s.
- [Original stock-tags94-ba-3420235617-head-rgbd-shipment](http://100.122.29.80:8770/history?run=stock-tags94-ba-3420235617-head-rgbd-shipment&camera=grip&time=61.09). The first alert was at 61.09 s, with 4.1 mm advance in 6.0 s. The original recording continued to 161.64 s.

All four physical runs used the original stock rack, one head RGB-D camera, joint encoders, IMU and the same 94 AprilTag 36h11 markers. No new training episodes of any type. Vision and the policy ran on the i9-14900K, with 95th-percentile update times of 8.8–10.9 ms. Physics and sensor rendering ran on the RTX 5090. All 32 camera files played to the final frame.

Earlier requests for help are reported as failures. A time difference on a transfer where the progress check never acted does not measure a benefit of the check. The two starts were selected from existing failure evidence.

[Protocol](protocol.json) · [Full results](results.json)
