# Can the G1 place parts with no printed tags on them?

3 of 15 matched original-rack orders have passed both sensor replay and all eight video checks. Both layouts retain the same 49 fixed tags, painted part features, head RGB-D camera, encoders and IMU. The 94-tag controls have three additional printed tags on each of the 15 parts. The 49-tag version removes those 45 part tags from the scene and pose reader.

The 15 robot and part starting poses are the original block 911290101. S01, S03 and S08 were already observed in the three-route diagnostic. The remaining twelve cases were fixed before this comparison ran. The fresh S08 repeats are outside this block.

| Group | Cases | Unaided (94 / 49) | Drops (94 / 49) | Help (94 / 49) | Both succeeded | 94 only | 49 only | Neither |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| All | 3 | 1 / 1 | 1 / 1 | 2 / 2 | 1 | 0 | 0 | 2 |
| Back-door finisher | 1 | 0 / 0 | 0 / 0 | 1 / 1 | 0 | 0 | 0 | 1 |
| B-pillar | 1 | 1 / 1 | 0 / 0 | 0 / 0 | 1 | 0 | 0 | 0 |
| Upper hatch finisher | 1 | 0 / 0 | 1 / 1 | 1 / 1 | 0 | 0 | 0 | 1 |
| Top | 2 | 0 / 0 | 1 / 1 | 2 / 2 | 0 | 0 | 0 | 2 |
| Middle | 1 | 1 / 1 | 0 / 0 | 0 / 0 | 1 | 0 | 0 | 0 |
| Bottom | 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 | 0 | 0 | 0 |

| Route | Part | 94 tags | 49 fixed tags | Elapsed s (94 / 49) |
| --- | --- | --- | --- | ---: |
| S01 → D01 | Back-door finisher | [Load observation missing](http://100.122.29.80:8770/history?run=stock-tags94-ba-351510092-head-rgbd-s01&camera=grip) | [No pinch](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgbd-s01&camera=grip) | 18.40 / 24.78 |
| S03 → D03 | Upper hatch finisher | [Source withdrawal incomplete (drop)](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-rgbd-s03&camera=grip&time=14.3) | [Load observation missing (drop)](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=grip) | 17.40 / 18.38 |
| S08 → D08 | B-pillar | [Placed](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=destination&time=32.8) | [Placed](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2081721030-head-rgbd-s08&camera=destination) | 37.76 / 40.00 |

## Nissan measures

- 94 tags. Dropped parts 1/3 (33.3%). Human interventions 2/3 (66.7%). Successful cycle times: 37.761 s.
- 49 fixed tags. Dropped parts 1/3 (33.3%). Human interventions 2/3 (66.7%). Successful cycle times: 40.002 s.
- No new human-video, teleoperation or simulation training episodes. CPU control and vision ran on the i9-14900K. The RTX 5090 ran MuJoCo Warp physics and rendered the simulated cameras. Jetson inference was not benchmarked.
- Replay of 1,250 original head exposures plus the encoder/IMU bus reproduced 7,842 motor commands with zero difference. The 48 recordings include the final state. The unrestricted decoder saw no part serial IDs in any of the 680 candidate head exposures. No markerless or mixed-part identification claim follows from these painted parts.

[Matched D08 frames](../D08-paired-views.jpg) · [Predeclared cases](protocol.json) · [Per-order KPIs](results.json) · [94-tag controls](../../nov29-all-cell-tag-comparison/README.md)
