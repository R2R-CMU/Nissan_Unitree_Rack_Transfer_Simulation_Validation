# Lowering the receiving cart by 80 mm

All three orders needed help on both racks. Moving the shelf assembly down did not improve any of the three full transfers. Each row compares the same starting poses for the robot and all 15 parts. Only the head camera supplied images and depth.

| Order | Original rack | Lower rack | Closest distance to intended seat, original → lower |
| --- | --- | --- | --- |
| B-pillar, S02 → D02 | Reached insertion and lost localization. No scored drop. | Dropped in transit. Floor contact at 42.14 s. | 94 → 418 mm |
| Upper hatch, S03 → D03 | Reached its pocket, dropped the part and stopped on excessive body tilt. | Lost localization while carrying. No scored drop. | 43 → 631 mm |
| Back door, S04 → D05 | Reached the insertion phase, lost its hold and dropped the part. | Lost localization while closing the hand at the source. | 224 → 1,980 mm |

The rack had 2 drops out of 3 attempts at the original height and 1 out of 3 when lowered. Two lowered orders stopped before the part reached its receiver. None of the six transfers completed, so these runs cannot establish a difference in cycle time. The trials measure full work orders, including effects of the lower rack on the head camera's view. They do not isolate insertion from a common carrying pose.

Shelf tops moved from 1,181, 873 and 565 mm to 1,101, 793 and 485 mm. Floor, wheels, chassis and source cart stayed fixed. Geometry and surveys are in [height-geometry.json](height-geometry.json). The preregistered bottom-row trial required an improvement in top-row reach, support or unaided placement. None qualified, so the effect on D14 is still open.

[Paired physical scores](pairs.json) · [Closest approach and contact times](approach-results.json) · [Exact sensor/command replay](sensor-checks.json) · [Browser-verified onboard recordings](head-playback.json).
