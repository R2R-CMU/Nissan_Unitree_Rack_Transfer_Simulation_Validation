# Does the G1 need depth across the whole rack?

The robot used the same head camera on every order. We turned off its depth channel and repeated the same 15 starting poses, one order for each destination. The camera, joint encoders, IMU, SONIC locomotion and right-hand code were identical. Every part started at its source. The two previously recorded color-only runs at S01 and S03 count once each.

| Camera input | Placed unaided | Dropped | Needed help | Successful cycle time, median | Failed time to stop, median |
|---|---:|---:|---:|---|---|
| Color + depth | 1/15 | 7/15 | 14/15 | 40.00 s (range 40.00–40.00) | 30.95 s (range 18.38–89.36) |
| Color only | 1/15 | 8/15 | 14/15 | 40.88 s (range 40.88–40.88) | 30.46 s (range 12.24–63.31) |

Both setups placed S08 → D08. The cycle took 40.00 s with depth and 40.88 s with color alone.

## What changed when depth was withheld?

On the original RGB-D sensor recordings, removing depth reproduced all decisions and motor targets through the end on 14/15 starts. On D08 the first difference came at the release check. Both controllers issued identical joint commands and gains through the end of the original recording. Both controllers accepted 16 observations. With depth, successive position estimates moved at most 5.46 mm over the last three samples, within the 6 mm stability limit. Color alone gave 8.29 mm and the controller kept checking. The recording ends there, so the replay cannot tell us how much longer it would have needed. [Same-camera replay](control-replay-without-depth.json) · [D08 release evidence](D08-depth-at-release.json)

| Part family | Color + depth, placed / tried | Color only, placed / tried |
|---|---:|---:|
| Back-door | 0/5 | 0/5 |
| Upper hatch | 0/5 | 0/5 |
| B-pillar | 1/5 | 1/5 |

## How far each order got

| Camera input | Attempted insertion | Physically seated within tolerance | Seated and verified unaided | Top row placed unaided |
|---|---:|---:|---:|---:|
| Color + depth | 6/15 | 1/15 | 1/15 | 0/5 |
| Color only | 5/15 | 1/15 | 1/15 | 0/5 |

## All 15 starts

Each time runs from the start of the order to placement or the stop. Open either result to watch the original head images or switch to one of the seven observer cameras.

| Order | Part | Start | Color + depth | Color only |
|---|---|---:|---|---|
| S01 → D01 | Back-door | 351510092 | [No pinch · 24.78 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgbd-s01&camera=policy-head) | [Lift unverified by camera · 12.24 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgb-s01&camera=policy-head) |
| S02 → D02 | B-pillar | 3039155846 | [Head localization lost · dropped · 89.36 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3039155846-head-rgbd-s02&camera=policy-head) | [Load observation missing · dropped · 63.31 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3039155846-head-rgb-s02&camera=policy-head) |
| S03 → D03 | Upper hatch | 4195496235 | [Load observation missing · dropped · 18.38 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=policy-head) | [Load observation missing · dropped · 18.34 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgb-s03&camera=policy-head) |
| S13 → D04 | Back-door | 4086911384 | [Load observation missing · dropped · 32.16 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4086911384-head-rgbd-s13&camera=policy-head) | [Lift unverified by camera · 12.36 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4086911384-head-rgb-s13&camera=policy-head) |
| S04 → D05 | Back-door | 2528961609 | [Head localization lost · dropped · 51.83 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2528961609-head-rgbd-s04&camera=policy-head) | [Head localization lost · dropped · 48.19 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2528961609-head-rgb-s04&camera=policy-head) |
| S05 → D06 | B-pillar | 745151753 | [Placement unverified by camera · 46.78 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-745151753-head-rgbd-s05&camera=policy-head) | [Imu tilt limit · dropped · 41.14 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-745151753-head-rgb-s05&camera=policy-head) |
| S07 → D07 | Back-door | 2338871477 | [Load observation missing · 29.74 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2338871477-head-rgbd-s07&camera=policy-head) | [Imu tilt limit · 22.02 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2338871477-head-rgb-s07&camera=policy-head) |
| S08 → D08 | B-pillar | 2081721030 | [Placed · 40.00 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2081721030-head-rgbd-s08&camera=policy-head) | [Placed · 40.88 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2081721030-head-rgb-s08&camera=policy-head) |
| S09 → D09 | Upper hatch | 2427138255 | [Placement unverified by camera · dropped · 36.20 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgbd-s09&camera=policy-head) | [Placement unverified by camera · dropped · 36.32 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgb-s09&camera=policy-head) |
| S06 → D10 | Upper hatch | 4097399136 | [Orientation unobserved · 36.10 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4097399136-head-rgbd-s06&camera=policy-head) | [Orientation unobserved · 35.96 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4097399136-head-rgb-s06&camera=policy-head) |
| S11 → D11 | B-pillar | 2692072022 | [Load observation missing · 18.86 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2692072022-head-rgbd-s11&camera=policy-head) | [Load observation missing · dropped · 32.92 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2692072022-head-rgb-s11&camera=policy-head) |
| S12 → D12 | Upper hatch | 1455550702 | [Load observation missing · dropped · 19.32 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgbd-s12&camera=policy-head) | [Load observation missing · dropped · 19.32 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgb-s12&camera=policy-head) |
| S10 → D13 | Back-door | 2826597556 | [Placement unverified by camera · dropped · 39.10 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2826597556-head-rgbd-s10&camera=policy-head) | [Placement unverified by camera · dropped · 38.42 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2826597556-head-rgb-s10&camera=policy-head) |
| S14 → D14 | B-pillar | 3964273196 | [Source observation missing · 19.02 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3964273196-head-rgbd-s14&camera=policy-head) | [Load observation missing · 18.50 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3964273196-head-rgb-s14&camera=policy-head) |
| S15 → D15 | Upper hatch | 748496053 | [No pinch · 26.74 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-748496053-head-rgbd-s15&camera=policy-head) | [No pinch · 28.00 s](http://100.122.29.80:8770/history?run=stock-noparttag-bb-748496053-head-rgb-s15&camera=policy-head) |

## Sensor and compute budget

The layout used 22 AprilTag 36h11 signs on each rack, four on the floor, one on the wall and zero on the parts. The proxy parts carried four small colored pickup-face dots, face paint and three colored balls on raised stems. Nissan has supplied no exact factory part geometry or operator timing. The fixed poses cover one start per cell. Independently stepped physics can diverge even from the same starting state.

- Color + depth: 4,224 color images, 4,224 depth images and 26,433 matched motor updates. The 95th-percentile policy update took 8.9–21.0 ms across runs. Median run speed was 0.67 simulated seconds per active wall second.
- Color only: 3,694 color images, 0 depth images and 23,410 matched motor updates. The 95th-percentile policy update took 8.9–25.7 ms across runs. Median run speed was 0.65 simulated seconds per active wall second.

The i9-14900K ran vision and the motor policy. The RTX 5090 ran MuJoCo Warp physics and rendered the cameras. No Jetson measurement was taken. New training episodes were zero for human video, teleoperation and simulation in both conditions. All 240 full-length recordings matched their expected source hashes and played through their final frames.

[Protocol and exact seeds](protocol.json) · [Physical scores, verification and timings](results.json) · [Team station](http://100.122.29.80:8770/onboard?test=depth-all#rack-tests)
