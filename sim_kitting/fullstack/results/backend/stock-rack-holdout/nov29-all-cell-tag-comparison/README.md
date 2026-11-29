# Same starts with 136 and 94 printed tags

2 of 15 original-rack transfers have passed matched-start, sensor replay, and recording checks. This comparison uses the same 15 robot starts and part poses as seed block 911290101. Both layouts use one head RGB-D camera, joint encoders and the IMU. The 94-tag version removes two side stickers per part and 12 pocket labels. The contact model is identical for each pair.

The two reduced-layout orders for D08 and D14 were first selected because the original robot succeeded on those starts. This full-block comparison includes them once each. The other 13 starts were fixed before running the reduced layout. No repeat controls or alternate seeds enter this table.

| Group | Cases | Unaided (136 / 94) | Drops (136 / 94) | Intervention (136 / 94) | Both placed | 136 only | 94 only | Neither placed |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| All | 2 | 2 / 1 | 0 / 0 | 0 / 1 | 1 | 1 | 0 | 0 |
| Back-door finisher | 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 | 0 | 0 | 0 |
| B-pillar | 2 | 2 / 1 | 0 / 0 | 0 / 1 | 1 | 1 | 0 | 0 |
| Upper hatch finisher | 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 | 0 | 0 | 0 |
| Top | 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 | 0 | 0 | 0 |
| Middle | 1 | 1 / 1 | 0 / 0 | 0 / 0 | 1 | 0 | 0 | 0 |
| Bottom | 1 | 1 / 0 | 0 / 0 | 0 / 1 | 0 | 1 | 0 | 0 |

| Route | Part | 136 tags | 94 tags | Elapsed s (136 / 94) |
| --- | --- | --- | --- | ---: |
| S08 → D08 | B-pillar | [Placed](http://100.122.29.80:8770/history?run=stock-pilot-am-2081721030-head-rgbd-s08&camera=grip) | [Placed](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=grip) | 37.88 / 37.76 |
| S14 → D14 | B-pillar | [Placed](http://100.122.29.80:8770/history?run=stock-pilot-am-3964273196-head-rgbd-s14&camera=grip) | [Grasp failed](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-rgbd-s14&camera=grip) | 35.58 / 26.34 |

## Nissan measures

- 136 tags. Dropped 0/2 parts (0.0%). An operator was needed in 0/2 transfers (0.0%). Successful cycle times: 37.88 s, 35.58 s.
- 94 tags. Dropped 0/2 parts (0.0%). An operator was needed in 1/2 transfers (50.0%). Successful cycle times: 37.76 s.
- Matched successful cycles (136 then 94 tags): D08 37.881 / 37.761 s.
- Both layouts used the frozen program and pretrained SONIC gait, with zero new human, teleoperation, or simulation training episodes. The Intel i9-14900K ran inference. The RTX 5090 ran MuJoCo Warp physics and rendered sensor images. Jetson timing is unmeasured.
- Sensor-only replay reproduced all 6,882 motor commands with zero difference. The 32 recordings passed the station playback and terminal-frame checks.

[Predeclared cases](protocol.json) · [Per-case scores, computer timings and replay checks](results.json) · [Baseline cohort](../nov29-full-rack/README.md)
