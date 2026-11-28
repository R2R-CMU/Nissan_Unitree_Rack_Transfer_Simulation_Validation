# Does a destination pocket need two long guide strips?

The upper hatch finisher can rest directly on the shelf. The other two proxy parts benefited from **two small supports under the molded part**. The back-door finisher in D05 tipped over on a bare shelf even when released from its exact intended pose. The same part in D07 rested upright on two existing support blocks. Putting that same pair of blocks in D05 allowed it to settle correctly in all 41 matched releases.

These results cover a free part settling into a stationary receiving rack in native MuJoCo 4.0.1. The operator, G1, hand and part approach are outside this test. For comparison, the separate full robot run at D03 lost its grasp on the way in and dropped the hatch onto the plain shelf. The shelf could support the hatch once seated, while the robot still had to get it there.

## Results across the 15 pockets

Each family had five destination pockets, with the same 41 prescribed poses per pocket. The numerator counts parts that came to rest on the **requested pocket's supports**, stayed inside position and orientation tolerances throughout the final 0.30 s, and never touched the floor. Parentheses count parts observed touching the floor.

| Proxy part | Original 144 mm guides | Shortened 83.3 mm guides | Guides removed | Guides removed, supports matched to part |
| --- | ---: | ---: | ---: | ---: |
| Upper hatch | 0/205 (16) | 202/205 (0) | 205/205 (0) | 205/205 (0) |
| B-pillar | 172/205 (4) | 171/205 (0) | 181/205 (5) | 205/205 (0) |
| Back door | 39/205 (13) | 36/205 (12) | 41/205 (30) | 205/205 (0) |

For the last column, the hatch rests on the plain shelf. The back-door pockets use copies of the original D07 pair of support blocks. The B-pillar pockets use copies of the original D08 pair. Each block measures 28 mm front to back and 24 mm across. The door supports stand about 33.4 mm high, the pillar supports about 18 mm. The centers of the two blocks are 50 mm apart. Each sits under the part near the shelf entrance. Every frame member, shelf, shelf edge, partition and back wall has the original shape and placement.

At the separately tested lower release heights of **10–35 mm**, the family-matched configuration also admitted **615 of 615** poses without initial interference. All settled within tolerance, with zero floor contacts.

The last column's 615 matched outcomes combine 410 separate support-block trials and the 205 existing plain-shelf hatch trials. The same 41 perturbations recur in each pocket. These counts describe the tested release envelope. Cart travel, vibration, impacts, the gripper’s insertion path and the actual Nissan rack dimensions require separate evaluation.

## Why static fit and approach clearance give different answers

At the exact intended resting pose, only one of the 15 original pockets cleared all collisions within 0.01 mm. Shortening both guides cleared 10 pockets. Removing them cleared all 15. Adding the family-matched supports preserved clearance in all 15.

- **Top hatch D03.** A long guide overlaps the hatch’s nominal seat by 30.7 mm. Its plain shelf passed every matched release. At a gentle release from exactly the target pose it supported the hatch at 0.02° from the intended orientation.
- **Middle hatch D09.** The elevated original guides clear the hatch once it is in its exact seat. The centered hatch stayed put, resting on the shelf at 0.02°. However, all 41 sampled release poses between 10 and 35 mm above the target intersected a long guide. For the three-way comparison, every fixture therefore received each part from the same first collision-free height of 104–110 mm. The long guides yielded zero acceptable placements and the plain shelf yielded 41. A frontal insertion trajectory through the original opening is a separate test.
- **B-pillar D02.** The long guide enters the nominal part by 3.33 mm. In the bare fixture, the exactly positioned part was able to balance on its shelf at 7.83°. Under perturbation the original, shortened and removed configurations yielded 34, 35 and 35 acceptable placements, with 1, 0 and 3 floor contacts. With D08-style blocks the perturbed parts all settled correctly.
- **Back door D05.** The exactly seated part on the bare shelf rotated to 35.72° error under its own weight. It rotated to 35.64° with shortened guides. The original strips intersected the intended pose by 2.65 mm. The matched trials put zero of 41 inside tolerance in each case. D07-style blocks supported 41 of 41, with zero floor contacts. The centered, gently released part came to rest on both blocks and the shelf.

## Results by pocket

Each cell shows **stable on the intended supports / stable and within tolerance / touched the floor**, out of 41. A part can land on a lower shelf and therefore miss both the intended pocket and the floor. Rows in different tiers need not register a floor contact at the same rate.

| Pocket | Part | Original | Shortened | Removed | Family-matched support |
| --- | --- | ---: | ---: | ---: | ---: |
| D01 | Back door | 34 / 0 / 4 | 20 / 0 / 4 | 22 / 0 / 10 | 41 / 41 / 0 |
| D02 | B-pillar | 35 / 34 / 1 | 38 / 35 / 0 | 35 / 35 / 3 | 41 / 41 / 0 |
| D03 | Upper hatch | 30 / 0 / 5 | 41 / 41 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |
| D04 | Back door | 34 / 0 / 4 | 20 / 0 / 4 | 22 / 0 / 10 | 41 / 41 / 0 |
| D05 | Back door | 34 / 0 / 4 | 20 / 0 / 4 | 22 / 0 / 10 | 41 / 41 / 0 |
| D06 | B-pillar | 35 / 34 / 1 | 38 / 35 / 0 | 35 / 35 / 2 | 41 / 41 / 0 |
| D07 | Back door | 39 / 39 / 1 | 38 / 36 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |
| D08 | B-pillar | 39 / 36 / 0 | 34 / 31 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |
| D09 | Upper hatch | 27 / 0 / 6 | 38 / 38 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |
| D10 | Upper hatch | 30 / 0 / 5 | 41 / 41 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |
| D11 | B-pillar | 35 / 34 / 1 | 38 / 35 / 0 | 35 / 35 / 0 | 41 / 41 / 0 |
| D12 | Upper hatch | 33 / 0 / 0 | 41 / 41 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |
| D13 | Back door | 37 / 0 / 0 | 15 / 0 / 0 | 25 / 0 / 0 | 41 / 41 / 0 |
| D14 | B-pillar | 35 / 34 / 1 | 38 / 35 / 0 | 35 / 35 / 0 | 41 / 41 / 0 |
| D15 | Upper hatch | 35 / 0 / 0 | 41 / 41 / 0 | 41 / 41 / 0 | 41 / 41 / 0 |

## Reproducing the test

The scripts load each corresponding original `stock-pilot-am` scene. They retain the frozen workpiece's geometry, mass and inertia, the whole cart's collision solids and material contact parameters, and the floor. The workpiece starts with a single free joint and zero velocity. There are no motors, welds or motion constraints. The test checks those invariants as it builds the model. In each main three-way comparison only two internal strip geometries in the assigned pocket are edited. Shortening cuts 60.7 mm from their front ends and keeps their rear ends in place.

One pose is centered 15 mm above the intended seat. Forty more use a fixed random seed, with offsets up to 14 mm in each horizontal direction, 5° in roll and pitch, and 8° in yaw. Their nominal release heights span 10–35 mm. If an original, shortened or bare pocket intersects that start, all three receive the exact same additional lift in 2 mm increments until all three starts clear collisions. D03 required 62–68 mm total release height. D09 needed 104–110 mm. The support-block intervention uses those same collision-free starts. A separate low-height test uses the requested 10–35 mm starts wherever geometrically possible, and reports any infeasible starts separately. A gentle-release control starts each part at its exact nominal seat only when collision free.

Each release gets 2.6 s of native MuJoCo dynamics at a 4 ms timestep. The test samples contact every 20 ms. A correct placement requires upward contact on this pocket’s shelf, blocks or guides, position error below 50 mm, full attitude error at most 20°, edge-on tilt at most 15°, linear speed below 25 mm/s and angular speed below 0.15 rad/s. Support, speed and pose all have to hold over the final 0.30 s. Floor contact at any sampled time rules out a pass.

The per-pocket [results](results.json) distinguish support, final pose tolerance, combined acceptance, nominal interference and floor contact. The [compressed trial records](trials.json.gz) retain every individual outcome, the actual release heights, static contact geometry and source-scene SHA-256. The scripts work from the project root with the workstation’s pinned environment.

```sh
base=sim_kitting/fullstack/results/backend/stock-rack-holdout/guide-retention
runs=sim_kitting/fullstack/results/onboard
export PYTHONPATH=.
python "$base/settling.py" "$runs" /tmp/guide-check 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15
python "$base/gentle.py" "$runs" /tmp/guide-check
python "$base/lower.py" "$runs" /tmp/guide-check
python "$base/saddles.py" "$runs" /tmp/guide-check
python "$base/saddles.py" "$runs" /tmp/guide-check --low
```
