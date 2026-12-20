# Off-support hold test for end grasps: pre-registration (development; gate pending)

Written before any trial of this test. Simulation only.

## Questions
- **B2 (part2, long trim):** can a library end grasp hold the part's cantilever once the shelf no longer supports it?
- **B3 (part3, pillar):** the static estimate says the needed squeeze (123–162 N) is more than the hand can give (about 78 N). Does a library end grasp hold the part off its support, even at full actuator squeeze?

## Why a bench, not the full robot
In the full-robot sim the longest pull that works is part2 at 0.16 m. At that pull the part's centre of mass is still about 0.24 m inside the shelf edge. The slot also leaves only about 25 mm of lift room for part2 and 8.7 mm for part3. Any lift of the gripped end that the planner allows therefore pivots the part about its far end, which stays on the shelf. The full robot cannot reach the unsupported condition. The bench can, using:
- `trimstack.grasp_bench.Bench` (imported, unedited): the released hand MJCF (`trial.xml`), the hand's own actuator force limits, a six-axis force-limited floating wrist (90 N, 5 N·m);
- the real part collision meshes, mass and inertia (`parts/<pid>`);
- the engine's contact parameters (part 0.65; pads 1.7 / 0.015 / 0.001; condim 4);
- `stick` (impratio 50).

Nothing is welded, no friction is changed, the part follows no prescribed trajectory, and nothing teleports. Arm reach and whole-body balance are out of scope.

## Fixture
- The part is seated in its source-slot pose, as in Bench.
- Rack geoms whose top surface lies within 4 mm of the part's lowest point are kept as the support. Every other rack geom (walls, ceiling, neighbours) has its contacts disabled before the trial, so the support is a free-standing shelf.
- The part is settled under gravity before the trial.

## Trial (one continuous simulation, 1 ms steps)
1. **Observation stand-in:** truth plus seeded uniform noise of ±3 mm and ±1° per axis (`numpy.random.default_rng([seed, candidate index, arm])`). This tests grip physics, not sensing.
2. **Approach**, 1.15 s: from pregrasp (grasp pose minus `approach_m` along the library approach direction) to the grasp pose, fingers open.
3. **Close**, 0.52 s: open to the target fingers.
   - **Arm L (library):** the library `close` joints.
   - **Arm S (saturated squeeze):** each joint that closes is commanded to its joint limit in the closing direction, so contact torque runs up to the actuator force limit.
4. **Confirm**, 0.22 s. The closure reference is taken at the end of this step.
5. **Lift:** the wrist rises 30 mm in 1.0 s, smoothstep, orientation held.
6. **Hold** 7.0 s.

## Candidates, seeds, n (all fixed now)
- **part2** at S01: all 14 library candidates × seeds 401, 402 × arms L and S. n = 56 (28 per arm).
- **part3** at S25: all 6 library candidates × seeds 401, 402 × arms L and S. n = 24 (12 per arm).
- **Positive control, part1** at S13: all 13 library candidates × seeds 401, 402, arm L. n = 26. Gate 1 shows the end grasp holds part1 in the full robot; the bench must show at least one holding candidate, or the bench is invalid and B2/B3 are not reported as results.
- Libraries are copies of the active run libraries. No candidate is excluded or selected.
- Seeds 401 and 402 are dev seeds, unused by any registered study.

## Per-trial pass ("holds off support"): all must hold
- **P1 grasp formed:** thumb plus (index or middle) touching the part at the end of confirm.
- **P2 no loss:** the part's wrist-relative pose (part origin, wrist frame), measured from the closure reference, never exceeds 20 mm or 0.2 rad from closure through the end of the hold.
- **P3 off support:** no part–support contact at any sample of the hold, and the part's lowest point is at least 20 mm above the support top at the end of the hold.
- **P4 hold screen:** the wrist-relative drift measured from the hold reference (first hold sample) is at most 5 mm and 3° at every hold sample.
- **P5 opposition:** thumb plus (index or middle) is in contact in at least 90% of hold samples.
- **P6 clean:** no hand–rack contact from close onward, no palm/wrist–part contact during the hold, a finite state, and 0 solver warnings.

## Reported per trial
- Pass/fail per item.
- Closure-referenced slip (mm) and rotation (°) at the end of lift and the maximum over the hold.
- Hold-referenced maxima.
- Time of loss.
- Peak and median summed digit normal force during the hold (N).
- Peak actuator load fraction and the fraction of time saturated.
- Lift achieved (mm).

## Analysis and decision rule
- Pass rate per part and arm, with Wilson 95% intervals.
- **B2 or B3 bound confirmed** (an end grasp cannot hold the part off support, so a regrasp is required) if the positive control is valid and arms L and S both have 0 passes for that part.
- **Bound refuted** for a part if at least one candidate passes on both seeds in arm L or arm S. The verdict then names the arm, and says a dynamic in-situ test is next.
- Any other pattern (passes on one seed only) is reported as inconclusive.
- For B3, the measured peak digit normal force in arm S is compared with the 78 N and 123–162 N static figures.

## Disclosed before the trials
One smoke trial per part (candidate index 0, seed 0, arm L) may be run to check the script. Smoke trials are reported separately and not counted.

## Amendment A1 (before any counted trial)
Smoke trials (candidate 0; seed 0 for all three parts, then seed 401 in a debug trace for part2 and part1) showed two problems with the protocol above:
- **Support selection.** Selecting support geoms by height left the part1 sling without support, and the part fell. The support is now the set of rack geoms touching the part after Bench settles it on the full rack. The part is then settled again on that support alone.
- **Lift height.** With a 30 mm lift, part2 pivoted about its far end, which stayed on the shelf, and rotated about 4–6° in the hand. The grip compliance alone can keep the far end down: a rotation of θ in the hand lowers the far end by about L·sin θ, where L ≈ 0.8 m. A 30 mm lift therefore cannot tell bounded rotation from slip. Part1 also kept light contact with the sling straps at 30 mm.

Changes:
- The lift is now 100 mm in 2.0 s.
- P3 now requires no part–support contact during the hold and the part's lowest point at least 50 mm above its settled rest height at the end of the hold.

Everything else is unchanged: candidates, seeds, arms, n, P1, P2, P4–P6 and the decision rule. The smoke and debug trials are not counted.

## Run 1 outcome and Amendment A2 (written after run 1, before run 2)
**Run 1** (seeds 401–402, script sha256 f9dd9eb3…, all 106 trials) is **invalid under the rule above**. The positive control scored 0/26, for two reasons:
- **A1 support rule.** It counted the vertical divider that a hung part1 leans on as "support". Part1 candidates 0, 1, 2 and 4 lifted 88–99 mm and passed every other item on both seeds, and failed only P3.
- **Lever arm.** P2 and P4 measured translation at the part origin, 0.2–0.4 m from the grip. Pure in-hand rotation of 3–5° then already exceeds 20 mm.

Run 1 is reported in full but not used for the B2/B3 verdict.

**Amendment A2** (run 2):
1. **Support.** Rack geoms touching the part after the first settle stay active. Only those with a weight-bearing contact (|normal z| > 0.7) count as support for P3. Side geoms, such as the part1 divider, are reported separately as `hold_side_contact_fraction`. The geoms are part1: slings 0 and 1 (support) and the divider (side); part2: shelf 1; part3: shelf 5.
2. **P2 and P4 translation.** Measured at the grasp point: the digit-contact centroid at closure, fixed in the part frame and expressed in the wrist frame. Rotation thresholds are unchanged. Part-origin values are still reported.
3. **Arm S.** Run 1 sent the fingers to their joint limits, which re-shaped the grasp before contact (part3 S formed opposition in 3/12). Arm S now closes to the library `close`, then ramps over 0.5 s to `close + sign·fmax/kp` (kp = 10, the Bench finger gain). A digit blocked at its library contact posture is then driven at its actuator force limit. Arm L holds `close` for the same 0.5 s, so both arms share one timeline.
4. **Seeds** are 403 and 404 (new dev seeds). Candidates, n (106), arms, the other P items and the decision rule are unchanged.

A2 smoke (seed 0, candidate 0: part1 L, part2 L and S, part3 S) is not counted.
