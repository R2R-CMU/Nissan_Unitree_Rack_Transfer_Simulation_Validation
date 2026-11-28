# Installed-pose check on the original simulated assembly rack

The test placed each part at its specified position and orientation and measured intersections with the solid rack. All 140 source and destination cell shapes matched between the historical reference and each of the 15 holdout scenes. Every part touched a support surface in a 0.25 mm downward probe. None of the 15 parts intersected a neighboring part when all were placed together.

| Part | Assigned destination cells | Solid overlap at the specified pose |
| --- | --- | --- |
| Upper hatch finisher | D03, D10, D12, D15 | 30.70 mm between the grasp feature and the guide |
| Upper hatch finisher | D09 | 0.00 mm. The grasp feature rests on the shelf |
| B-pillar | D02, D06, D08, D11, D14 | 3.33 mm between the clip and the guide |
| Back-door finisher | D01, D04, D05, D07, D13 | 2.65 mm between the return flange and the guide |

The D09 guide center sits 74 mm above its shelf. The other four hatch guides sit 32 mm above theirs. D07 and D08 are the only pockets with separate saddle supports in the saved model.

The G1 made a successful head RGB-D placement on the original D08 rack at an 8.25 mm position offset and 4.14° angular offset. This confirms that the part can settle near the specified pose in that pocket. A successful wrist-enabled D08 trial settled 4.22 mm and 3.16° from nominal, with only 0.028 mm peak contact overlap. Historical D02 and D06 B-pillars also seated within tolerance and required operator confirmation. The team still needs the Nissan rack and part measurements to interpret these model features physically.

[Head-camera D08 run](http://100.122.29.80:8770/history?run=inspection-d-1020416611-head-rgbd-s08&camera=policy-head&time=30) · [All 15 geometry checks and four physical controls](all-nominal-installations.json)
