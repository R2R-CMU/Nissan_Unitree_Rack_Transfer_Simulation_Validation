# Same starts with 136 and 94 printed tags

15 of 15 original-rack transfers have passed matched-start, sensor replay, and recording checks. This comparison uses the same 15 robot starts and part poses as seed block 911290101. Both layouts use one head RGB-D camera, joint encoders and the IMU. The 94-tag version removes two side stickers per part and 12 pocket labels. The contact model is identical for each pair.

The two reduced-layout orders for D08 and D14 were first selected because the original robot succeeded on those starts. This full-block comparison includes them once each. The other 13 starts were fixed before running the reduced layout. No repeat controls or alternate seeds enter this table.

| Group | Cases | Unaided (136 / 94) | Drops (136 / 94) | Intervention (136 / 94) | Both placed | 136 only | 94 only | Neither placed |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| All | 15 | 2 / 1 | 7 / 5 | 13 / 14 | 1 | 1 | 0 | 13 |
| Back-door finisher | 5 | 0 / 0 | 3 / 1 | 5 / 5 | 0 | 0 | 0 | 5 |
| B-pillar | 5 | 2 / 1 | 1 / 1 | 3 / 4 | 1 | 1 | 0 | 3 |
| Upper hatch finisher | 5 | 0 / 0 | 3 / 3 | 5 / 5 | 0 | 0 | 0 | 5 |
| Top | 5 | 0 / 0 | 2 / 1 | 5 / 5 | 0 | 0 | 0 | 5 |
| Middle | 5 | 1 / 1 | 2 / 1 | 4 / 4 | 1 | 0 | 0 | 4 |
| Bottom | 5 | 1 / 0 | 3 / 3 | 4 / 5 | 0 | 1 | 0 | 4 |

| Route | Part | 136 tags | 94 tags | Elapsed s (136 / 94) |
| --- | --- | --- | --- | ---: |
| S01 → D01 | Back-door finisher | [Lost sight of load (drop during extract)](http://100.122.29.80:8770/history?run=stock-pilot-am-351510092-head-rgbd-s01&camera=grip&time=13.3) | [Lost sight of load](http://100.122.29.80:8770/history?run=stock-tags94-ba-351510092-head-rgbd-s01&camera=grip) | 18.62 / 18.40 |
| S02 → D02 | B-pillar | [Lost rack localization](http://100.122.29.80:8770/history?run=stock-pilot-am-3039155846-head-rgbd-s02&camera=grip) | [Lost rack localization](http://100.122.29.80:8770/history?run=stock-tags94-ba-3039155846-head-rgbd-s02&camera=grip) | 68.87 / 60.09 |
| S03 → D03 | Upper hatch finisher | [Orientation unverified](http://100.122.29.80:8770/history?run=stock-pilot-am-4195496235-head-rgbd-s03&camera=grip) | [Source withdrawal incomplete (drop during extract)](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-rgbd-s03&camera=grip&time=14.3) | 29.00 / 17.40 |
| S13 → D04 | Back-door finisher | [Grasp failed](http://100.122.29.80:8770/history?run=stock-pilot-am-4086911384-head-rgbd-s13&camera=grip) | [Source observation missing](http://100.122.29.80:8770/history?run=stock-tags94-ba-4086911384-head-rgbd-s13&camera=grip) | 23.98 / 18.04 |
| S04 → D05 | Back-door finisher | [Tilt limit (drop during insert)](http://100.122.29.80:8770/history?run=stock-pilot-am-2528961609-head-rgbd-s04&camera=grip&time=35.2) | [Lost sight of load](http://100.122.29.80:8770/history?run=stock-tags94-ba-2528961609-head-rgbd-s04&camera=grip) | 40.24 / 50.11 |
| S05 → D06 | B-pillar | [Placement unverified](http://100.122.29.80:8770/history?run=stock-pilot-am-745151753-head-rgbd-s05&camera=grip) | [Orientation unverified](http://100.122.29.80:8770/history?run=stock-tags94-ba-745151753-head-rgbd-s05&camera=grip) | 42.04 / 31.94 |
| S07 → D07 | Back-door finisher | [Lost rack localization](http://100.122.29.80:8770/history?run=stock-pilot-am-2338871477-head-rgbd-s07&camera=grip) | [Lost sight of load](http://100.122.29.80:8770/history?run=stock-tags94-ba-2338871477-head-rgbd-s07&camera=grip) | 23.52 / 25.80 |
| S08 → D08 | B-pillar | [Placed](http://100.122.29.80:8770/history?run=stock-pilot-am-2081721030-head-rgbd-s08&camera=destination&time=32.9) | [Placed](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=destination&time=32.8) | 37.88 / 37.76 |
| S09 → D09 | Upper hatch finisher | [Placement unverified (drop during open)](http://100.122.29.80:8770/history?run=stock-pilot-am-2427138255-head-rgbd-s09&camera=grip&time=30.1) | [Grasp failed](http://100.122.29.80:8770/history?run=stock-tags94-ba-2427138255-head-rgbd-s09&camera=grip) | 37.98 / 28.68 |
| S06 → D10 | Upper hatch finisher | [Placement unverified (drop during open)](http://100.122.29.80:8770/history?run=stock-pilot-am-4097399136-head-rgbd-s06&camera=grip&time=41.9) | [Placement unverified (drop during open)](http://100.122.29.80:8770/history?run=stock-tags94-ba-4097399136-head-rgbd-s06&camera=grip&time=39.2) | 49.71 / 47.23 |
| S11 → D11 | B-pillar | [Lost sight of load (drop during extract)](http://100.122.29.80:8770/history?run=stock-pilot-am-2692072022-head-rgbd-s11&camera=grip&time=12.4) | [Lost sight of load (drop during carry)](http://100.122.29.80:8770/history?run=stock-tags94-ba-2692072022-head-rgbd-s11&camera=grip&time=16.8) | 18.86 / 34.46 |
| S12 → D12 | Upper hatch finisher | [Lost sight of load](http://100.122.29.80:8770/history?run=stock-pilot-am-1455550702-head-rgbd-s12&camera=grip) | [Grasp failed](http://100.122.29.80:8770/history?run=stock-tags94-ba-1455550702-head-rgbd-s12&camera=grip) | 19.28 / 30.72 |
| S10 → D13 | Back-door finisher | [Placement unverified (drop during lower)](http://100.122.29.80:8770/history?run=stock-pilot-am-2826597556-head-rgbd-s10&camera=grip&time=29.0) | [Sensor execution timeout (drop during insert)](http://100.122.29.80:8770/history?run=stock-tags94-ba-2826597556-head-rgbd-s10&camera=grip&time=27.0) | 37.64 / 120.00 |
| S14 → D14 | B-pillar | [Placed](http://100.122.29.80:8770/history?run=stock-pilot-am-3964273196-head-rgbd-s14&camera=destination&time=30.6) | [Grasp failed](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-rgbd-s14&camera=grip) | 35.58 / 26.34 |
| S15 → D15 | Upper hatch finisher | [Lost sight of load (drop during extract)](http://100.122.29.80:8770/history?run=stock-pilot-am-748496053-head-rgbd-s15&camera=grip&time=13.2) | [Lost sight of load (drop during extract)](http://100.122.29.80:8770/history?run=stock-tags94-ba-748496053-head-rgbd-s15&camera=grip&time=12.6) | 19.18 / 19.18 |

## Nissan measures

- 136 tags. Dropped 7/15 parts (46.7%). An operator was needed in 13/15 transfers (86.7%). Successful cycle times: 37.88 s, 35.58 s.
- 94 tags. Dropped 5/15 parts (33.3%). An operator was needed in 14/15 transfers (93.3%). Successful cycle times: 37.76 s.
- Matched successful cycles (136 then 94 tags): D08 37.881 / 37.761 s.
- Both layouts used the frozen program and pretrained SONIC gait, with zero new human, teleoperation, or simulation training episodes. The Intel i9-14900K ran inference. The RTX 5090 ran MuJoCo Warp physics and rendered sensor images. Jetson timing is unmeasured.
- Sensor-only replay reproduced all 53,455 motor commands with zero difference. The 240 recordings passed the station playback and terminal-frame checks.

## What changed on these starts

The 94-tag layout avoided the recorded drops in D01, D05, D09. All three still required help. In D09 it stopped before securing the part. A new drop occurred during extraction at D03. D14 was the only successful stock transfer that failed with fewer tags.
Only D08 completed on both layouts, 0.12 s faster with fewer tags. These runs cannot establish a general cycle-time improvement. Each layout got one trial per cell and both used the same head camera. The experiment tests the number of printed markers. It does not establish the minimum number of cameras for reliable transfer.

[Predeclared cases](protocol.json) · [Per-case scores, computer timings and replay checks](results.json) · [Independent contact and code checks](physics-checks.json) · [Baseline cohort](../nov29-full-rack/README.md)
