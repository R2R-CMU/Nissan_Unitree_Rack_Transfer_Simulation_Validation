# Can the G1 place parts with no printed tags on them?

15 of 15 matched original-rack orders have passed both sensor replay and all eight video checks. Both layouts retain the same 49 fixed tags, painted part features, head RGB-D camera, encoders and IMU. The 94-tag controls have three additional printed tags on each of the 15 parts. The 49-tag version removes those 45 part tags from the scene and pose reader.

The 15 robot and part starting poses are the original block 911290101. S01, S03 and S08 were already observed in the three-route diagnostic. The remaining twelve cases were fixed before this comparison ran. The fresh S08 repeats are outside this block.

| Group | Cases | Unaided (94 / 49) | Drops (94 / 49) | Help (94 / 49) | Both succeeded | 94 only | 49 only | Neither |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| All | 15 | 1 / 1 | 5 / 7 | 14 / 14 | 1 | 0 | 0 | 14 |
| Back-door finisher | 5 | 0 / 0 | 1 / 3 | 5 / 5 | 0 | 0 | 0 | 5 |
| B-pillar | 5 | 1 / 1 | 1 / 1 | 4 / 4 | 1 | 0 | 0 | 4 |
| Upper hatch finisher | 5 | 0 / 0 | 3 / 3 | 5 / 5 | 0 | 0 | 0 | 5 |
| Top | 5 | 0 / 0 | 1 / 4 | 5 / 5 | 0 | 0 | 0 | 5 |
| Middle | 5 | 1 / 1 | 1 / 1 | 4 / 4 | 1 | 0 | 0 | 4 |
| Bottom | 5 | 0 / 0 | 3 / 2 | 5 / 5 | 0 | 0 | 0 | 5 |

| Route | Part | 94 tags | 49 fixed tags | Elapsed s (94 / 49) |
| --- | --- | --- | --- | ---: |
| S01 → D01 | Back-door finisher | [Load observation missing](http://100.122.29.80:8770/history?run=stock-tags94-ba-351510092-head-rgbd-s01&camera=grip) | [No pinch](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgbd-s01&camera=grip&time=20.8) | 18.40 / 24.78 |
| S02 → D02 | B-pillar | [Head localization lost](http://100.122.29.80:8770/history?run=stock-tags94-ba-3039155846-head-rgbd-s02&camera=grip) | [Head localization lost (drop during insert)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3039155846-head-rgbd-s02&camera=grip&time=75.5) | 60.09 / 89.36 |
| S03 → D03 | Upper hatch finisher | [Source withdrawal incomplete (drop during extract)](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-rgbd-s03&camera=grip&time=14.3) | [Load observation missing (drop during extract)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=grip&time=11.7) | 17.40 / 18.38 |
| S13 → D04 | Back-door finisher | [Source observation missing](http://100.122.29.80:8770/history?run=stock-tags94-ba-4086911384-head-rgbd-s13&camera=grip) | [Load observation missing (drop during extract)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4086911384-head-rgbd-s13&camera=grip&time=26.2) | 18.04 / 32.16 |
| S04 → D05 | Back-door finisher | [Load observation missing](http://100.122.29.80:8770/history?run=stock-tags94-ba-2528961609-head-rgbd-s04&camera=grip) | [Head localization lost (drop during insert)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2528961609-head-rgbd-s04&camera=grip&time=31.9) | 50.11 / 51.83 |
| S05 → D06 | B-pillar | [Orientation unobserved](http://100.122.29.80:8770/history?run=stock-tags94-ba-745151753-head-rgbd-s05&camera=grip) | [Placement unverified by camera](http://100.122.29.80:8770/history?run=stock-noparttag-bb-745151753-head-rgbd-s05&camera=grip&time=42.8) | 31.94 / 46.78 |
| S07 → D07 | Back-door finisher | [Load observation missing](http://100.122.29.80:8770/history?run=stock-tags94-ba-2338871477-head-rgbd-s07&camera=grip) | [Load observation missing](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2338871477-head-rgbd-s07&camera=grip&time=25.7) | 25.80 / 29.74 |
| S08 → D08 | B-pillar | [Placed](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=destination&time=32.8) | [Placed](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2081721030-head-rgbd-s08&camera=destination&time=36.0) | 37.76 / 40.00 |
| S09 → D09 | Upper hatch finisher | [No pinch](http://100.122.29.80:8770/history?run=stock-tags94-ba-2427138255-head-rgbd-s09&camera=grip) | [Placement unverified by camera (drop during open)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2427138255-head-rgbd-s09&camera=grip&time=28.5) | 28.68 / 36.20 |
| S06 → D10 | Upper hatch finisher | [Placement unverified by camera (drop during open)](http://100.122.29.80:8770/history?run=stock-tags94-ba-4097399136-head-rgbd-s06&camera=grip&time=39.2) | [Orientation unobserved](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4097399136-head-rgbd-s06&camera=grip&time=32.1) | 47.23 / 36.10 |
| S11 → D11 | B-pillar | [Load observation missing (drop during carry)](http://100.122.29.80:8770/history?run=stock-tags94-ba-2692072022-head-rgbd-s11&camera=grip&time=16.8) | [Load observation missing](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2692072022-head-rgbd-s11&camera=grip&time=14.9) | 34.46 / 18.86 |
| S12 → D12 | Upper hatch finisher | [No pinch](http://100.122.29.80:8770/history?run=stock-tags94-ba-1455550702-head-rgbd-s12&camera=grip) | [Load observation missing (drop during extract)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-1455550702-head-rgbd-s12&camera=grip&time=11.3) | 30.72 / 19.32 |
| S10 → D13 | Back-door finisher | [Sensor execution timeout (drop during insert)](http://100.122.29.80:8770/history?run=stock-tags94-ba-2826597556-head-rgbd-s10&camera=grip&time=27.0) | [Placement unverified by camera (drop during insert)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2826597556-head-rgbd-s10&camera=grip&time=27.7) | 120.00 / 39.10 |
| S14 → D14 | B-pillar | [No pinch](http://100.122.29.80:8770/history?run=stock-tags94-ba-3964273196-head-rgbd-s14&camera=grip) | [Source observation missing](http://100.122.29.80:8770/history?run=stock-noparttag-bb-3964273196-head-rgbd-s14&camera=grip&time=15.0) | 26.34 / 19.02 |
| S15 → D15 | Upper hatch finisher | [Load observation missing (drop during extract)](http://100.122.29.80:8770/history?run=stock-tags94-ba-748496053-head-rgbd-s15&camera=grip&time=12.6) | [No pinch](http://100.122.29.80:8770/history?run=stock-noparttag-bb-748496053-head-rgbd-s15&camera=grip&time=22.7) | 19.18 / 26.74 |

## Nissan measures

- 94 tags. Dropped parts 5/15 (33.3%). Human interventions 14/15 (93.3%). Successful cycle times: 37.761 s.
- 49 fixed tags. Dropped parts 7/15 (46.7%). Human interventions 14/15 (93.3%). Successful cycle times: 40.002 s.
- No new human-video, teleoperation or simulation training episodes. CPU control and vision ran on the i9-14900K. The RTX 5090 ran MuJoCo Warp physics and rendered the simulated cameras. Jetson inference was not benchmarked.
- Replay of 8,711 original head exposures plus the encoder/IMU bus reproduced 54,755 motor commands with zero difference. The 240 recordings include the final state. The unrestricted decoder saw no part serial IDs in any of the 4,224 candidate head exposures. No markerless or mixed-part identification claim follows from these painted parts.

## What changed on the same starting poses

D08 completed in 37.761 s with printed part tags and 40.002 s without them, 2.241 s slower on this start. The fresh D08 seeds in the separate diagnostic are excluded here.

The 49-tag layout added recorded drops on D02, D04, D05, D09, D12 and avoided them on D10, D11, D15. Both layouts required help on these orders. Across all 15 starts, the candidate logged 209 part-pose estimates from painted features alone and 22 from painted features plus depth. A single paired block cannot establish industrial reliability or the optimum number of tags.

[Matched D08 frames](../D08-paired-views.jpg) · [Predeclared cases](protocol.json) · [Per-order KPIs](results.json) · [Trajectory and code checks](physics-checks.json) · [94-tag controls](../../nov29-all-cell-tag-comparison/README.md)
