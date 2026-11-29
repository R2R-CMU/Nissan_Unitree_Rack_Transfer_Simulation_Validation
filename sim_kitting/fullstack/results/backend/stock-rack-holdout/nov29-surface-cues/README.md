# B-pillar transfer without raised optical markers

The original simulated trim carries three colored balls on stems. They are visible to the camera, add no mass and make no contact with the hand or rack. The candidate removes all 45 balls and all 45 stems across the 15 parts. It uses the four small colored dots on the pickup face to estimate the part pose. The original side paint remains. Both layouts use one head color camera, encoders, an IMU and 13 AprilTag 36h11 signs (seven source, six destination). There are zero printed tags on parts, floor or walls.

| Start | Part markings | Placed unaided | Dropped | Needed help | Time to stop | Head estimates of part pose |
|---|---|---:|---:|---:|---:|---:|
| Previously tested start 2554518947 | Raised + face markers | 1 | 0 | 0 | [40.94 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2554518947-head-rgb-s08&camera=grip) | 30 |
| Previously tested start 2554518947 | Face markers only | 1 | 0 | 0 | [34.68 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2554518947-head-rgb-s08&camera=grip) | 16 |
| Previously tested start 2071254244 | Raised + face markers | 0 | 1 | 1 | [84.96 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-2071254244-head-rgb-s08&camera=grip) | 3 |
| Previously tested start 2071254244 | Face markers only | 1 | 0 | 0 | [39.58 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-2071254244-head-rgb-s08&camera=grip) | 17 |
| New independent start 1337048517 | Raised + face markers | 1 | 0 | 0 | [33.90 s](http://100.122.29.80:8770/history?run=stock-route-sparse-bk-1337048517-head-rgb-s08&camera=grip) | 27 |
| New independent start 1337048517 | Face markers only | 1 | 0 | 0 | [37.02 s](http://100.122.29.80:8770/history?run=stock-surface-cues-bn-1337048517-head-rgb-s08&camera=grip) | 17 |

## Nissan measures

- **Raised + face markers.** 2/3 placed unaided, 1/3 dropped and 1/3 needed help. Completed cycles: 40.94 s, 33.90 s. Times to stop on failed runs: 84.96 s. Per-run 95th-percentile controller update: 7.6–11.4 ms.
- **Face markers only.** 3/3 placed unaided, 0/3 dropped and 0/3 needed help. Completed cycles: 34.68 s, 39.58 s, 37.02 s. Times to stop on failed runs: none. Per-run 95th-percentile controller update: 9.1–11.7 ms.

Both setups completed 2 of the three matched starts. On 2554518947, the original took 40.94 s and the face-only setup took 34.68 s. On 1337048517, the original took 33.90 s and the face-only setup took 37.02 s.

The first two starts informed the design. The third was registered after the first development outcome. These trials test one B-pillar route with visible workpiece features. Factory geometry, surface reflectivity, friction and marking permission remain unmeasured. The G1’s motor commands reproduced exactly from the head pixels, encoders and IMU. The i9-14900K ran vision and policy, and the RTX 5090 ran physics and camera rendering. All six runs had zero new training episodes of every type. All 48 recordings passed their duration and source checks.

[Compare the recorded pickups and releases](D08-raised-and-surface.jpg) · [Study protocol](protocol.json) · [Independent start](prospective.json) · [View all trials on the team station](http://100.122.29.80:8770/onboard?test=surface#rack-tests)

## Contact on the source approach

We examined each fifth motor frame during entry and final reach. A hit means the reconstructed hand or wrist touched a source-rack collider within 0.5 mm. The contact scorer runs after the trial.

| Start | Part markings | Frames touching the source rack / frames examined |
|---:|---|---:|
| 2554518947 | Raised + face markers | 1 / 47 |
| 2554518947 | Face markers only | 2 / 47 |
| 2071254244 | Raised + face markers | 0 / 47 |
| 2071254244 | Face markers only | 0 / 47 |
| 1337048517 | Raised + face markers | 2 / 47 |
| 1337048517 | Face markers only | 1 / 47 |

[Per-phase hand, part and rack contacts](contacts.json)
