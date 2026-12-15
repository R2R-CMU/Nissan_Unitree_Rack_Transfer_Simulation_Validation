# Gate 2 library study: results (run1, pre-registered, simulation only)

Pre-registration: `PRE_REGISTRATION.md` (commit ea1ffa64, before any trial). Driver sha256 `9c1da696…` (private store, not committed). Replay with per-stage flags reproduced all 28 scalars of run1 (no differences). Per-trial scalars, gates and trace checksums: `results_run1_summary.json`. Physics bound: `bound_run1.json`. Raw traces stay in the private store.

## Outcome

- 28 trials (14 candidates × dev seeds 342 and 351). **0 of 28 passed** under the pre-registered rule.
- Reachability check: N/A, since no candidate passed.
- Failure classes (primary, one per trial):
  - **No pinch formed (5):** 0/342, 3/342, 3/351, 5/342, 7/351. Thumb peak 0 N and index and middle peak 0 N, all three-digit. The part was never grasped. These are engagement failures, and candidate 3 was never tested for retention.
  - **Withdraw loss (23):** the grip was lost during the withdraw. Nineteen of these 23 losses occur at 0.80–0.83 m of part pull. Five others are at 0.55–0.77 m.
  - **Hold loss (0):** no trial lost the grip during the hold.
- Pre-withdraw rack or palm contact (approach, close, confirm or lift, under the ±3 mm/±1° observation stand-in): 18 trials, 13 of them engaged. This is the approach clearance issue that is not a grip failure. It is logged per stage, so it is not hidden.
- Timing (as an observation, not a mechanism): the losses at 0.80–0.83 m coincide with the trim's rear clearing the rack mouth (about 0.82 m). This is timing only.

## Candidate 13 (part2-123-36481, thumb and middle, two digits)

- Closest candidate. Both engaged draws pulled the part through the full 0.87 m, and hold drift was 3.1 mm and 2.1 mm (inside the 5 mm / 3° hold screen).
- Opposition was 1.0 in withdraw and hold, so the grip never dropped.
- It rotated 16–26° in-grip, and 96–99% of that rotation was about the pinch axis.
- Closure-referenced drift reached 16.6 mm / 22.8° (seed 342) and 18.1 mm / 26.2° (seed 351). These exceed the 20 mm / 0.2 rad loss criterion (G4), so the rule fails it. Seed 342 fails G4 only. Seed 351 also has a `rack` flag, and it fails G6 too.
- Seed 342 passes the hold-referenced screen, so a hold-only reading would pass it. The pre-registered rule does not use that reading.

## Per-candidate table

Engaged means thumb and at least one other digit carry normal force at some step. Median loss pull uses engaged trials with a loss. Rotation fraction is the share of the 200 ms rotation change about the centroid axis.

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

## Three-digit versus two-digit

- Three-digit (9 candidates, 18 trials): 13 engaged, 0 passes, median loss pull 0.825 m, median rotation fraction 0.54.
- Two-digit (5 candidates, 10 trials): 10 engaged, 0 passes, median loss pull 0.818 m, median rotation fraction 0.95.
- Two-digit losses rotate more about the pinch axis. Three-digit grasps fail to engage more often (5 of 18 trials). Neither group passes, so the comparison does not show that three digits do better.

## Pinch axis and gravity

- All 14 centroid axes lie 66–89° from vertical. The squeeze axes span 36–63°, and the simulated end-of-confirm axis spans 60–89°. The range is narrow.
- Spearman against mean engaged loss pull (13 candidates): centroid rho 0.18 (p 0.57); squeeze rho 0.05 (p 0.87); simulated rho 0.32 (p 0.29).
- No relationship is detectable at this n and range, so the axis-gravity variable neither predicts nor excludes retention here.

## Physics bound (computed, no simulation)

Model parameters (read from the bench model, not changed): trim geoms have condim 4, friction (0.65, torsional 0.002, rolling 0.0001). Thumb, index and middle pads have condim 3 except one condim-4 pad each (thumb_2, index_1, middle_1), with sliding 1.7 and torsional 0.015. Contact pairs take the max of each coefficient, so the bound uses sliding μ = 1.7 and torsional μ = 0.015 (upper bound for the thumb, index and middle pads).

- Gravity demand about the pinch axis: τ_g = |u · ((r_CoM − p_thumb) × m g)|, with the CoM from the library. τ_g is 0.007–0.30 N·m across candidates.
- Capacity about the pinch axis: Σ μ_s N_k r_k (sliding friction at lever arm r_k) plus Σ μ_t N_k |n_k · u| (torsional friction projected on the axis). N_k is the mean digit normal force over the 20 samples before loss.
- Result: **capacity below demand does not predict the losses.** Several engaged trials that lost at 0.82 m have demand/capacity ratios below 1 (candidate 2: 0.06–0.07; candidate 4: 0.15; candidate 1: 0.35–0.43). Two-digit candidates have zero sliding lever arm for a pinch through both contacts, so their capacity is torsion only. Their ratios are 5–90, but two-digit candidate 13 holds the full pull with a ratio of 78–90. The bound does not reproduce the loss pattern in either direction.
- Torsional friction acts about the contact normal, not about the pinch axis. A pinch axis near horizontal is resisted mainly by sliding friction at lever arms, so "pad torsional friction alone" is the wrong resource. The coordinator's mechanism is not supported by this bound.

## Grasp-site geometry (step 2)

- Grasp-site centroid distance from the CoM along the part: 0.34–0.37 m for all 14 candidates. No candidate is near the CoM.
- The grasp sites lie at the leading end of the part, at about the rack mouth at seat (world x about 0.01–0.07 m, mouth about 0.0004 m). So they are reachable at seat without a partial pull. A grasp at the CoM would need the part pulled about 0.41 m (CoM at the mouth).

## Step 3 (two-stage regrasp)

- Not run. The pre-registered gate for step 3 required steps 1 and 2 to support a regrasp. They do not: the torque bound does not predict the losses, and no candidate is near the CoM. The regrasp study is not pre-registered and no regrasp seeds were drawn.

## Not claimed

- No candidate is validated. The library marks all 14 `validated: false` (scope "diagnostic short draw only"). The task brief called them validated; the file does not.
- The observation stand-in reads the true part pose, as the bench does. This study tests grip physics, not sensing.
- No planner reachability claim is made.
- No pushes were made. Commits are local to `dev/gate2-lib`.
