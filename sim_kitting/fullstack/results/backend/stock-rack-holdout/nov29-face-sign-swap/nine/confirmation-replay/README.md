# Can repeated head images verify a released part?

The frozen estimator was screened on 106 distinct archived orders. It would have confirmed 3. Of these, 0 had a failed final physical placement, and 0 failed at least one support, release, pose or rest check between the proposed confirmation and the end of the recorded motion.

There were 0 physically seated parts the original controller had declined to certify that received a confirmation in replay. The new rule withheld confirmation on 18 formerly unaided orders. Neither figure changes the historical run scores.

| Coverage | Orders |
|---|---:|
| Original unaided completions | 21 |
| Independent final placements | 23 |
| At least one fresh release image evaluated | 42 |
| Physically supported through the archived remainder following a proposed confirmation | 3 |
| Positive decisions with under 0.50 s of subsequent observation | 3 |
| Missing replay inputs or frozen programs | 0 |

The replay leaves every original command and stop intact. The shadow rule evaluates a separate depth-free copy of each genuine head RGB exposure and builds its pose from the frozen vision algorithm, camera calibration, encoded hand position and inertial pose estimate. No wrist camera or physical scorer input reaches the rule. A candidate event requires nine distinct qualifying RGB exposures spread over at least 0.65 s, in three disjoint groups. Each group needs two positions within 6 mm of its median; every pair of group medians must differ by less than 6 mm. Every individual candidate observation meets the original target and hand-clearance tolerances.

Orders ending before withdrawal or the final verification were retained in the denominator. The shadow rule never gets the opportunity to confirm on those orders. For each positive, a separate scorer reread the archived physical trajectory from the sample bracketing the proposed confirmation until the terminal state. Tests included receiver support and hand separation, original physical position/angle limits, linear speed and angular speed.

## Release failures that motivated this test

| Historical run | Terminal score | Fresh release exposures evaluated | Qualifying exposures | Shadow result |
|---|---|---:|---:|---|
| stock-face-nine-br-2554518947-head-rgb-s08 | Seated | 49 | 18 | Withhold |
| stock-route-single-bn-2554518947-head-rgb-s08 | Seated | 51 | 17 | Withhold |

The nine-sign seated part produced 2 time-qualified windows with sufficient raw support. Even in the best window the largest distance between median positions was 7.11 mm, above the 6 mm motion limit.

The eight-sign seated part produced 1 time-qualified windows with sufficient raw support. Even in the best window the largest distance between median positions was 8.68 mm, above the 6 mm motion limit.

Physically false terminal confirmations: none.
Questionable confirmations in the actual motion: none.
Less than half a second of physical follow-up: pillar-center-stance-bn-2071254244-head-rgb-s08, pillar-center-stance-bn-4031608169-head-rgb-s08, stock-noparttag-bb-2081721030-head-rgbd-s08.

The 15-cell sweeps and all registered D08 runs were selected from the saved studies. The known D08 false refusals informed the design. Archived runs end when the original controller says to stop; this limits time available to test a longer-window verifier. The screen does not establish a live success rate or response time.

[Frozen rule](protocol.json) · [Every work order](all-orders.csv) · [Full diagnostics](results.json)
