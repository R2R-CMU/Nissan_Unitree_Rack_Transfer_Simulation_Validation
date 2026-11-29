# Rack transfer with no floor markers

The G1 used one head-mounted RGB camera, joint encoders and its inertial sensors. We removed all four floor AprilTags (118–121) from both the scene and the surveyed map. The 45 remaining markers sit on the racks and the wall. The parts have painted pose features of known spacing and no printed tags.

**The G1 seated the B-pillar trim with no floor tags on all three tested D08 starts.** Both layouts completed 3 of 5 attempted transfers and needed help on both other part types. The 45-tag layout dropped 2 parts and the 49-tag layout dropped 1. These trials do not establish the minimum number of rack or wall tags.


| Start | Work order | 49 fixed tags | 45 fixed tags | Head and hand recordings for 45 tags |
|---|---|---|---|---|
| Previous successful, 4219627971 | S08 → D08 | Seated · 34.86 s | Seated · 33.60 s | [Head](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-4219627971-head-rgb-s08&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-4219627971-head-rgb-s08&camera=grip) |
| Previous successful, 589420883 | S08 → D08 | Seated · 40.38 s | Seated · 35.94 s | [Head](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-589420883-head-rgb-s08&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-589420883-head-rgb-s08&camera=grip) |
| Cross-family stress, 351510092 | S01 → D01 | lift unverified by camera · 12.24 s | load observation missing · 18.40 s | [Head](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-351510092-head-rgb-s01&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-351510092-head-rgb-s01&camera=grip) |
| Cross-family stress, 4195496235 | S03 → D03 | load observation missing · 18.34 s | load observation missing · 18.34 s | [Head](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-4195496235-head-rgb-s03&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-4195496235-head-rgb-s03&camera=grip) |
| Fresh, 2554518947 | S08 → D08 | Seated · 35.68 s | Seated · 34.60 s | [Head](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-2554518947-head-rgb-s08&camera=policy-head) · [Hand](http://100.122.29.80:8770/history?run=stock-nofloor45-bj-2554518947-head-rgb-s08&camera=grip) |

## Nissan measures

| Layout / group | Unaided | Dropped | Needed help | Successful cycle times |
|---|---:|---:|---:|---|
| 49 tags / previous successful | 2/2 | 0/2 | 0/2 | 34.86 s, 40.38 s |
| 45 tags / previous successful | 2/2 | 0/2 | 0/2 | 33.60 s, 35.94 s |
| 49 tags / cross-family stress | 0/2 | 1/2 | 2/2 | No successful transfer |
| 45 tags / cross-family stress | 0/2 | 2/2 | 2/2 | No successful transfer |
| 49 tags / fresh | 1/1 | 0/1 | 0/1 | 35.68 s |
| 45 tags / fresh | 1/1 | 0/1 | 0/1 | 34.60 s |

The first two starts were selected because the 49-tag baseline had succeeded previously. The additional D08 start was specified before testing. D01 and D03 represent the other two part families. The pairings control starting pose, rack geometry and part orientation. Results from these groups should be read separately.

A CPU ran the vision and motor policy on the i9-14900K; the RTX 5090 ran MuJoCo Warp and sensor rendering. Each simulated order used zero new training episodes.

## What was visible to the controller?

| Seed | Floor mark visible in 49-tag color frames | Floor mark visible in 45-tag color frames | Replayed motor updates, 49 / 45 |
|---|---:|---:|---:|
| 4219627971 | 19/260 | 0/250 | 1744 / 1681 |
| 589420883 | 17/308 | 0/269 | 2020 / 1798 |
| 351510092 | 0/110 | 0/153 | 613 / 921 |
| 4195496235 | 0/153 | 0/153 | 918 / 918 |
| 2554518947 | 19/268 | 0/257 | 1785 / 1731 |

Each image was checked against its capture hash. Both profiles supplied zero depth and wrist exposures. Robot-only replay used recorded sensor pixels, joint encoders and inertial measurements. Scene and contact state were inspected separately for scoring. Physical reach, grasp and insertion can still fail regardless of the number of printed tags.

80 of 80 expected camera recordings have verified hashes, full duration, station playback and decoding at the end of the file.

[Predeclared cases](protocol.json) · [Measurements and camera verification](results.json)

[Same head-camera pose with and without the four floor prints](marker-views.jpg). At 18.70 seconds the 49-tag replay reproduces the recorded RGB frame pixel for pixel. The 45-tag layout removes the two visible floor marks. The other two floor marks lay outside that view.

## Did the four survey entries affect recorded commands?

We replayed each original 49-tag sensor stream through the 45-tag map. The image pixels, encoders and inertial readings stayed fixed at their recorded values. This isolates the control effect of ignoring the four floor IDs. It cannot predict the later physical trajectory.

| Seed | First difference from the previous command stream |
|---|---|
| 4219627971 | 16.740 s during carry. The preceding 837 updates matched. |
| 589420883 | 15.740 s during carry. The preceding 787 updates matched. |
| 351510092 | All 613 updates matched. |
| 4195496235 | All 918 updates matched. |
| 2554518947 | 15.620 s during carry. The preceding 781 updates matched. |

[Recorded-input test](same-input-survey-removal.json)

On the first two D08 starts the actual base paths differed by more than 1 mm at 3.74 and 3.44 seconds. These were already different physical trajectories before removing survey entries affected a motor command in the fixed-input replays. The faster cycles in these two pairs cannot establish a speed benefit from fewer tags. [Paired motion traces](paired-motion-timing.json)

## Runtime

- **49 tags.** Across 5 runs, the 95th-percentile policy update took 8.77–22.76 ms. The robot-only replays reproduced all 7,080 motor updates, with 1,099 original head RGB exposures.
- **45 tags.** Across 5 runs, the 95th-percentile policy update took 7.59–16.75 ms. The robot-only replays reproduced all 7,049 motor updates, with 1,082 original head RGB exposures.

## Which mounted signs did the head actually decode?

| D08 seed | Before the base moved 10 mm | During the entire transfer |
|---|---|---|
| 4219627971 | 6 signs at 0.24 s: 106, 107, 108, 305, 310, 312 | 22 unique signs |
| 589420883 | 6 signs at 0.26 s: 106, 107, 108, 305, 307, 312 | 22 unique signs |
| 2554518947 | 7 signs at 0.24 s: 106, 107, 108, 305, 307, 310, 312 | 21 unique signs |

Across the three D08 approaches the head decoded 22 of 45 installed signs: 106, 107, 108, 109, 110, 196, 197, 198, 199, 200, 302, 305, 307, 309, 310, 312, 314, 337, 339, 340, 342, 344. The same before-movement IDs appeared before the walking phase began. [Exact detector replay by run](45-tag-decoded-ids.json)

[Route-specific test with fewer rack markers](route-subset/README.md)
