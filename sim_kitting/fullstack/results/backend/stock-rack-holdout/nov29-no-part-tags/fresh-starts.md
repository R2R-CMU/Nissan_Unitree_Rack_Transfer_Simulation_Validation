# Two new B-pillar starts at D08

The G1 ran each of two new starting poses with and without the 45 serial tags on the parts. The racks, 49 stationary AprilTags, painted features, G1 head camera, encoders and IMU were identical. The order of the two conditions was reversed on the second start. D08 was chosen after its earlier success.

| Start | Tags on parts | Result | Sim time | Recording |
|---|---:|---|---:|---|
| 4219627971 | 45 | Seated unaided | 35.48 s | [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-4219627971-head-rgbd-s08&camera=grip) |
| 4219627971 | 0 | Seated unaided | 39.46 s | [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4219627971-head-rgbd-s08&camera=grip) |
| 589420883 | 45 | Seated unaided | 39.42 s | [Right hand](http://100.122.29.80:8770/history?run=stock-tags94-ba-589420883-head-rgbd-s08&camera=grip) |
| 589420883 | 0 | Seated unaided | 40.12 s | [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-589420883-head-rgbd-s08&camera=grip) |

## Nissan measures

- **With part tags.** 2/2 unaided, 0/2 dropped and 0/2 needed help. Successful cycle times: 35.48 s, 39.42 s. Elapsed time on failed attempts: none.
- **Without part tags.** 2/2 unaided, 0/2 dropped and 0/2 needed help. Successful cycle times: 39.46 s, 40.12 s. Elapsed time on failed attempts: none.

No new training episodes, human videos or teleoperation demonstrations. The CPU ran control and perception; the RTX 5090 produced physics and camera images. Two fresh starts in one cell give limited evidence about variation at D08. All four trials and 32 views are retained.

[Seed rule and protocol](fresh-protocol.json) · [First paired trial](fresh-1.json) · [Second paired trial](fresh-2.json) · [Earlier three-family comparison](README.md)
