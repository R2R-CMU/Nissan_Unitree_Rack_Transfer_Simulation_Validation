# Full shipment with a check for shelf support

The G1 placed the B-pillar in D08. It then requested help at the source rack because the head camera could not confirm that it had lifted the hatch. The robot never carried that hatch to D09. The other 13 parts remained unattempted.

| Matched shipment | Placed / attempted / ordered | Dropped / attempted | Needed help / attempted | D08 cycle | S09 time to stop | Whole shipment |
|---|---:|---:|---:|---:|---:|---:|
| Thumb controller | 1 / 2 / 15 | 1 / 2 | 1 / 2 | 35.72 s | 41.90 s | 79.82 s |
| With shelf check and head inspection | 1 / 2 / 15 | 0 / 2 | 1 / 2 | 41.96 s | 17.15 s | 61.31 s |

The hatch rose 32.4 mm in the new run. The thumb and an opposing finger touched it for 47/63 controller ticks during closure and 38/90 during lift. Its largest unsupported descent was 10.3 mm. Across 41 lift checks and 20 head exposures, the camera returned 0 in-hand poses and the encoder grip check confirmed opposing loads 0 times. The original controller carried the hatch to the middle row and dropped it during release.

Both shipments started with the same robot and 15 part poses, velocities and motor controls. Their fresh motor commands first differed at 0.020 s. When the new controller received the original run's exact sensor input, its first 3,636 decisions matched. It first chose to hold rather than open at 72.727 s. The matched full shipments do not establish a change in drop rate or cycle time.

Both runs used the original 94-tag racks, the G1 head camera, encoders and IMU. MuJoCo Warp ran on the RTX 5090, with inference on the i9-14900K. The candidate median/p95 policy update took 1.337/9.123 ms. Training episodes were zero for human video, teleoperation and simulation. Jetson inference remains untested.

All 7,058 combined motor decisions reproduced exactly from the recorded robot sensors. All 16 camera streams passed a near-end decode and duration check. The new run operated at 0.998 times real time for physics and control.

[Open both shipments and choose a camera](http://100.122.29.80:8770/onboard?test=hatch-seat#rack-tests) · [Every order and camera](results.json) · [Recorded lift checks](lift-observations.json) · [The isolated D09 inspection](../release/inspection/routed/README.md) · [Predeclared test](protocol.json)
