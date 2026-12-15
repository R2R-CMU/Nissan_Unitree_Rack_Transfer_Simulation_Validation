# Gate 2 library study: results (run1, pre-registered, simulation only)

Pre-registration: `PRE_REGISTRATION.md` (commit ea1ffa64, before any trial), with amendment A1 (replay with per-stage flags). Driver sha256 `9c1da696…` (private store, not committed). Replay with per-stage flags reproduced all 28 scalars of run1 (no differences), and stderr was empty. Per-trial scalars, gates and trace checksums (from the replay traces): `results_run1_summary.json`. Physics bound: `lp_bound_run1.json` and `bound_run1.json`. Raw traces stay in the private store.

Labels: "engaged" (thumb and at least one other digit carry normal force), the engaged-only correlations, the physics bound and the mechanism discussion are **post-hoc**. They were not pre-registered.

## Outcome (pre-registered rule)

- 28 trials (14 candidates × dev seeds 342 and 351). **0 of 28 passed.** The library marks all 14 candidates `validated: false` (scope "diagnostic short draw only"). The task brief called them validated; the file does not.
- Reachability check: N/A, since no candidate passed.
- Primary failure class per trial (post-hoc grouping of the A–E labels):
  - **No pinch formed (5):** 0/342, 3/342, 3/351, 5/342, 7/351. Thumb and middle peaks were 0 N in all five. Index peaked at 0.8–53 N. These are engagement failures, all three-digit, and candidate 3 was never tested for retention.
  - **Withdraw loss (23):** the grip was lost during withdraw. Nineteen losses occur at 0.80–0.83 m of part pull, and four at 0.55–0.80 m.
  - **Hold loss (0):** no trial lost the grip during hold.
  - Approach-stage contact (class A): 18 trials had hand-rack or palm contact before withdraw under the observation stand-in (±3 mm / ±1°), 13 of them engaged. These are clearance findings, not grip findings.
- Timing (observed, not a mechanism): the 19 losses at 0.80–0.83 m coincide with the trim's rear clearing the rack mouth (about 0.82 m).

## Candidate 13 (part2-123-36481, thumb and middle, two digits)

- Closest candidate. Both engaged draws pulled the part through the full 0.87 m, with hold drift 3.1 mm and 2.1 mm (inside the 5 mm / 3° hold screen). Opposition was 1.0 in withdraw and hold.
- The grip failed the 0.2 rad (11.5°) rotation criterion (G4), which was crossed during withdraw at 7.3 s (seed 342) and 8.2 s (seed 351). Closure-referenced drift then reached 22.8° and 26.2° in the worst samples. Its translational drift stayed under 20 mm (16.6 and 18.1 mm), so the 20 mm limit was not the failing criterion.
- About 96–99% of the rotation change over the 200 ms before loss was about the centroid pinch axis. That axis is the part's long axis, so this is roll about the long axis, not pitch.
- Seed 342 passes the hold-referenced screen, so a hold-only reading would pass it. The pre-registered rule does not use that reading. Seed 351 also has a `rack` flag and fails G6.

## Per-candidate table

Engaged means thumb and at least one other digit carry normal force at some step. Median loss pull uses engaged trials with a loss. Rotation fraction is the share of the 200 ms rotation change about the centroid axis. Grasp-to-CoM distance is the centroid-to-centroid distance along the part.

| idx | candidate | digits | engaged (of 2) | passes | median loss pull (m) | rot frac about pinch (median) | tau_g (N·m) | dist grasp–CoM (m) |
|---|---|---|---|---|---|---|---|---|
| 0 | part2-37-4782-c80 | 3 | 1 | 0 | 0.824 | 0.11 | 0.0068 | 0.3615 |
| 1 | part2-83-99741-c80 | 3 | 2 | 0 | 0.826 | 0.63 | 0.0902 | 0.3397 |
| 2 | part2-37-3252-c80 | 3 | 2 | 0 | 0.828 | 0.57 | 0.0248 | 0.3535 |
| 3 | part2-37-2033-c42 | 3 | 0 | 0 | — | — | 0.1559 | 0.3427 |
| 4 | part2-83-76005-c80 | 3 | 2 | 0 | 0.825 | 0.48 | 0.0515 | 0.3518 |
| 5 | part2-37-5107-c80 | 3 | 1 | 0 | 0.768 | 0.15 | 0.0852 | 0.3595 |
| 6 | part2-123-48126-c80 | 2 | 2 | 0 | 0.806 | 0.96 | 0.107 | 0.3739 |
| 7 | part2-83-7103-c80 | 3 | 1 | 0 | 0.826 | 0.38 | 0.304 | 0.3458 |
| 8 | part2-123-37306-c80 | 2 | 2 | 0 | 0.819 | 0.71 | 0.24 | 0.372 |
| 9 | part2-83-82102-c42 | 3 | 2 | 0 | 0.824 | 0.57 | 0.2651 | 0.3626 |
| 10 | part2-123-105329-c80 | 2 | 2 | 0 | 0.818 | 0.94 | 0.1303 | 0.368 |
| 11 | part2-83-85546-c80 | 2 | 2 | 0 | 0.825 | 0.65 | 0.2283 | 0.3672 |
| 12 | part2-83-36912-c80 | 3 | 2 | 0 | 0.825 | 0.48 | 0.2827 | 0.358 |
| 13 | part2-123-36481-c80 | 2 | 2 | 0 | 0.61 | 0.97 | 0.1543 | 0.3677 |

Grasp-site location along the part's long axis (part-frame x, leading end is negative): −0.337 to −0.371 m for all 14 candidates. All grasp sites lie near the leading end and 0.34–0.37 m from the CoM.

## Three-digit versus two-digit (post-hoc)

- Three-digit (9 candidates, 18 trials): 13 engaged, 0 passes, median loss pull 0.825 m, median rotation fraction 0.54.
- Two-digit (5 candidates, 10 trials): 10 engaged, 0 passes, median loss pull 0.818 m, median rotation fraction 0.95.
- Neither group passes, so this does not show that three digits do better. Three-digit grasps failed to engage in 5 of 18 trials. Two-digit grasps rotate more about the pinch axis.

## Pinch axis and gravity (post-hoc)

- The centroid axes lie 66–89° from vertical, the squeeze axes 36–63°, and the simulated end-of-confirm axes 60–89°. The range is narrow.
- Spearman against mean engaged loss pull (13 candidates): centroid rho 0.18 (p 0.57); squeeze rho 0.05 (p 0.87); simulated rho 0.32 (p 0.29).
- No relationship is detectable at this n and range. The axis-to-gravity variable neither predicts nor excludes retention here.

## Physics bound (post-hoc, computed, no simulation)

Model parameters, read from the bench model and not changed: the trim geoms are condim 4 with friction (0.65, torsional 0.002, rolling 0.0001). The thumb_2, index_1 and middle_1 pads are condim 4 with friction (1.7, 0.015, 0.001). Other pads are condim 3. Contact pairs take the max of each coefficient, so the bound uses sliding μ = 1.7 and torsional μ = 0.015 for all three digits.

Method: a linear program over the library contact points and normals. Each pad has a normal force ≥ 0, a box-approximated friction force (μ = 1.7), and a torsional moment about its normal (μ_t = 0.015). Force balance requires the pads to carry the part's weight (2.26 N). The LP minimises the unbalanced moment about the CoM. A zero residual means static equilibrium without shelf support.

Results (N·m, residual unbalanced moment about the CoM; gravity moment about the pinch point is about 0.85–0.91 N·m):

- With the real friction limits, the residual is **0.11 N·m for candidate 13** and **0.42–0.80 N·m for the other 13 candidates**. The two-digit candidate 6 has the largest residual (0.80).
- With friction set to infinity, the residual is 0 for all candidates except candidate 6 (0.28 N·m). So friction, not geometry, is what limits static equilibrium.

Interpretation. The bound says that, with the shelf reaction removed and the part at its seat orientation, friction-limited pads cannot balance the cantilever moment for 13 of 14 candidates. This predicts shelf-exit loss for the 12 engaged candidates other than candidate 13. That is consistent with the observed losses at 0.80–0.83 m, but it does not reproduce candidate 13, which holds beyond the shelf exit at 0.87 m. Candidate 13 rolls 11.5–12° at the loss threshold and up to 26° later, and the seat-orientation LP does not describe that rolled state. This is a hypothesis, not tested.

- The premise "pad torsional friction alone" does not hold. Torsional friction acts about the contact normal (torque ≤ 0.015 × N). The resource that matters is sliding friction at the pads, with a long-arm couple that the LP captures.
- Capacity is not a simple roll bound. A roll-only check (torque along the long axis) has ratios well below 1 for most three-digit candidates, which is why roll alone does not explain the losses.

## Step 2: grasp-site geometry

- Grasp-site distance from the CoM along the part: 0.34–0.37 m for all 14 candidates. None is near the CoM. The nearest is candidate 3 (0.343 m) and the farthest is candidate 6 (0.374 m).
- A grasp at the CoM would need the part pulled about 0.41 m to bring the CoM to the mouth. No library candidate is available for that.
- Reachability from the mouth at seat is not a constraint at the grasp sites themselves (they lie within about 0.07 m of the mouth). Reachability of a CoM grasp was not tested.

## Step 3: two-stage regrasp

- **Not run.** The coordinator's condition was that steps 1 and 2 support it. Step 1 supports shelf-exit loss for most candidates, but step 2 shows that the nearest library candidate is still 0.34 m from the CoM. A library regrasp would cut the lever arm by less than 10%, so it cannot fix the cantilever. No regrasp seeds were drawn, and no regrasp was pre-registered.
- A regrasp that could help would need a grasp near the CoM. That needs new grasps generated for the part, which is outside this study.

## Not claimed

- No candidate is validated.
- The observation stand-in reads the true part pose, as the bench does. This study tests grip physics, not sensing.
- The per-trial rotations and the LP bound are post-hoc. The reachability check is N/A.
- No planner reachability claim is made.
- No pushes were made. Commits are local to `dev/gate2-lib`.
