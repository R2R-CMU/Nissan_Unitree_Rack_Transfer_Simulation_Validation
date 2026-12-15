# Gate 2 library study: results (run1, pre-registered, simulation only)

Pre-registration: `PRE_REGISTRATION.md` (commit ea1ffa64, before any trial). Driver sha256 `9c1da696…` (private store, not committed). Per-trial scalars, gates and trace checksums: `results_run1_summary.json`. Raw traces stay in the private store.

## Outcome

- 28 trials (14 candidates × dev seeds 342, 351). **0 of 28 passed.** The reachability check is N/A, since no candidate passed.
- Gates failed (count of trials): G1 pull 6, G2 rear clear 5, G3 opposition 26, G4 no loss 28, G5 hold screen 11, G6 no palm/rack/floor 27.
- G3 and G6 failures are mostly downstream of the loss. Once the part falls, hold opposition is zero and floor or palm flags follow. Only candidate 13 reached the hold with opposition.
- 19 of the 28 losses occur at 0.80–0.83 m of part pull, and 5 occur below 0.1 m (the early failures below). The trim's rear clears the rack mouth at about 0.823 m, so many losses coincide with that point. This is an observed coincidence, not a tested mechanism.
- Five losses occur at pull below 0.1 m. Four of these (pull 0.00 m, 0.00 m, −0.008 m, 0.0006 m) carry a rack flag. These are early failures during withdraw start, with the hand separating from the part while the part stays in the rack. Approach-stage rack contact was not logged per stage, so failure class A cannot be separated from them with this run.

## Candidate 13 (part2-123-36481, thumb + middle, two digits)

- Closest candidate. Both draws pulled the part 0.870 m and 0.872 m (G1 met). The hold drift was 3.1 mm and 2.1 mm (G5 met), with opposition 1.0 in withdraw and hold.
- It failed G4: closure-referenced drift went past the 20 mm / 0.2 rad criterion during withdraw, at 16.6 mm / 22.8° and 18.1 mm / 26.2°. Loss time was 7.29 s and 8.21 s from the start (withdraw about 0.55 and 0.67 m). The rotation-vector change over the 200 ms before loss was about 96–99% along the centroid pinch axis.
- Draw 2 (seed 351) also had a palm/rack/floor flag, so it failed G6 as well. Draw 1 (seed 342) failed G4 only.

## Other notes

- Centroid pinch-axis tilt to gravity ranges only 66–89° across the 14 candidates. Spearman against mean pull across candidates: rho 0.04, p 0.90. Against median loss pull: rho 0.32. Squeeze-axis tilt: rho −0.23 (p 0.44) against mean pull. With n = 14 and a narrow range, this shows no predictive relationship.
- Three-digit candidates (9): 0/18 trials passed, mean pull 0.79 m. Two-digit candidates (5): 0/10 passed, mean pull 1.13 m. The mean pull includes post-loss motion, so it is not a withdraw-at-loss measure.
- Closure-referenced maximum drift is reported per trial. For most trials it reflects motion after the part fell, so it is not a grip measure.
- The observation stand-in (±3 mm, ±1°) was applied to the true part pose, as the bench does. This study tests grip physics only, not sensing.
- Candidate 9 (part2-83-82102) has its opening penetration checked in the static geometry pass only; the run was not gated by it.

## Not claimed

- No candidate is validated. The library file keeps `validated: false`.
- No trial is a grip-retention result beyond these 28 simulated draws.
- No planner reachability claim is made.
