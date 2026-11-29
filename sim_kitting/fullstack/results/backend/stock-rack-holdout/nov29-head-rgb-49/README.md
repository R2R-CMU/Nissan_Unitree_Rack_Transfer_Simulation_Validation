# One G1 head camera, with and without depth

We disabled range rendering at the sensor driver and repeated four full-source orders on the original rack. The fixture had 49 fixed AprilTags, no stickers on the parts, and the same painted features in both conditions. Each pair used the same frozen code, robot and part starting poses, SONIC gait, joint encoders and IMU. Both profiles use one head camera.

| Order | Profile | Physical result | Time to stop | Playback |
|---|---|---|---:|---|
| S08 → D08 · B-pillar · seed 4219627971 | Head color + depth | Placed unaided | 39.46 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4219627971-head-rgbd-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4219627971-head-rgbd-s08&camera=grip) |
| S08 → D08 · B-pillar · seed 4219627971 | Head color only | Placed unaided | 34.86 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4219627971-head-rgb-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4219627971-head-rgb-s08&camera=grip) |
| S08 → D08 · B-pillar · seed 589420883 | Head color + depth | Placed unaided | 40.12 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-589420883-head-rgbd-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-589420883-head-rgbd-s08&camera=grip) |
| S08 → D08 · B-pillar · seed 589420883 | Head color only | Placed unaided | 40.38 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-589420883-head-rgb-s08&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-589420883-head-rgb-s08&camera=grip) |
| S01 → D01 · Back-door · seed 351510092 | Head color + depth | Grasp failed | 24.78 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgbd-s01&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgbd-s01&camera=grip) |
| S01 → D01 · Back-door · seed 351510092 | Head color only | Could not verify lift | 12.24 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgb-s01&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgb-s01&camera=grip) |
| S03 → D03 · Upper hatch · seed 4195496235 | Head color + depth | Lost sight of the load · dropped | 18.38 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=grip) |
| S03 → D03 · Upper hatch · seed 4195496235 | Head color only | Lost sight of the load · dropped | 18.34 s | [What the controller saw](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgb-s03&camera=policy-head) · [Right hand](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgb-s03&camera=grip) |

## Nissan measures

| Profile | Unaided | Dropped | Needed help | Successful cycle times | Median successful cycle |
|---|---:|---:|---:|---|---:|
| Head color + depth | 2/4 | 1/4 | 2/4 | 39.46 s, 40.12 s | 39.79 s |
| Head color only | 2/4 | 1/4 | 2/4 | 34.86 s, 40.38 s | 37.62 s |

Failed attempts remain in the drop and intervention denominators. Cycle time counts only orders completed without help. Elapsed stop times are shown above for all runs.

- **Head color + depth.** The 95th-percentile policy update ranged from 8.38 to 20.96 ms across the four runs. Active wall-clock time for all four was 188.2 s, covering 122.7 simulated seconds. The exact simulation, physics and policy clocks for each run are in the score file.
- **Head color only.** The 95th-percentile policy update ranged from 8.77 to 22.76 ms across the four runs. Active wall-clock time for all four was 143.5 s, covering 105.8 simulated seconds. The exact simulation, physics and policy clocks for each run are in the score file.
- Every run used the i9-14900K CPU for inference and the RTX 5090 for MuJoCo Warp physics and camera rendering. There were zero new human-video, teleoperation or simulation training episodes. Jetson performance remains unmeasured.

## What depth changed on the same observations

Replaying the four RGB-D controllers' recorded color images and robot buses with depth removed reproduced all **6,141** motor outputs, gains and phase decisions exactly. Both successful D08 recordings still reached the same completion decision. The two top-row failures also repeated. Changes in fresh physics outcomes and cycle times therefore cannot establish a speed or reliability benefit from removing depth.

The four fresh RGB runs supplied 831 timestamped color exposures, **zero depth frames** and no wrist frames. The four RGB-D controls supplied 1,068 range exposures. The color-only controller estimates the part pose from painted features with known spacing. It estimates the robot pose from fixed AprilTags. In the frozen controller, one recovery routine uses three colored features with measured ranges to find a part after it goes out of sight. That routine is unavailable with color alone. These four runs do not settle whether it helps other orders.

All 11,436 recorded motor updates matched their original commands in an empty robot-only replay. All 64 camera movies matched their physics trajectory hashes, supported station playback and decoded through the final frames. Contacts, drops and placement were scored independently of the control process.

[Predeclared orders](protocol.json) · [Physical and sensor evidence](results.json) · [Same-observation replay with depth removed](control-replay-without-depth.json)
