# Moving parts without printed serial tags

These three full-source orders cover one B-pillar from the middle row and one top-row order each for the door and hatch trim. D08 was picked because the original program had seated it before. The 94-tag control has 45 tags on the parts and 49 fixed tags. The candidate keeps the 49 fixed tags and removes all 45 part tags. Both use the same painted part features, calibrated rack map, pose limits, G1 head RGB-D camera, encoders and IMU.

| Route | Layout | Outcome | Elapsed sim time | Part pose updates | Recording |
|---|---|---|---:|---|---|
| S08 → D08 | 94 tags | Placed | 37.76 s | 26 printed serial, 2 coloured marks | [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-2081721030-head-rgbd-s08&camera=grip) |
| S08 → D08 | 49 fixed tags | Placed | 40.00 s | 23 coloured marks, 1 coloured marks + depth | [Hand close-up](http://100.122.29.80:8770/history?run=stock-noparttag-bb-2081721030-head-rgbd-s08&camera=grip) |
| S01 → D01 | 94 tags | Needed help | 18.40 s | 1 printed serial | [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-351510092-head-rgbd-s01&camera=grip) |
| S01 → D01 | 49 fixed tags | Needed help | 24.78 s | 2 coloured marks | [Hand close-up](http://100.122.29.80:8770/history?run=stock-noparttag-bb-351510092-head-rgbd-s01&camera=grip) |
| S03 → D03 | 94 tags | Dropped, needed help | 17.40 s | 1 printed serial | [Hand close-up](http://100.122.29.80:8770/history?run=stock-tags94-ba-4195496235-head-rgbd-s03&camera=grip) |
| S03 → D03 | 49 fixed tags | Dropped, needed help | 18.38 s | 1 coloured marks | [Hand close-up](http://100.122.29.80:8770/history?run=stock-noparttag-bb-4195496235-head-rgbd-s03&camera=grip) |

## Nissan measures

- **94 tags.** 1/3 unaided placements, 1/3 dropped and 2/3 required intervention. Successful cycle times were 37.76 s. Elapsed times on failed attempts were 18.40 s, 17.40 s.
- **49 fixed tags.** 1/3 unaided placements, 1/3 dropped and 2/3 required intervention. Successful cycle times were 40.00 s. Elapsed times on failed attempts were 24.78 s, 18.38 s.

The S08 B-pillar seated in 40.00 s with no serial tag on any part. The physical scorer measured 17.74 mm and 1.26° error at rest. The same start took 37.76 s with printed part tags. The colored features still supplied part pose; serial-number identification of unmarked or mixed parts remains untested.

The unrestricted detector saw zero part serial IDs in 680 recorded candidate head exposures. The frozen controller ran on the i9-14900K CPU. The RTX 5090 produced sensor images and simulated forces and contact in MuJoCo Warp. No additional policy training, human demonstrations or teleoperation episodes were used. The three selected trials do not determine the fewest sensors or tags needed across the whole rack.

[Protocol](protocol.json) · [B-pillar output and contact checks](S08.json) · [Door trim](S01.json) · [Hatch trim](S03.json)

All eight views of each candidate reached the end of its recorded run. Sensor-only replay reproduced the commands in all six runs.

[All 15 rack orders](all-cells/README.md) · [Controller and observer images at D08](D08-paired-views.jpg)

[Two more starting poses at D08](fresh-starts.md)
