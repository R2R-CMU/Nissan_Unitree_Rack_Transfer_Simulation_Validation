# Near-CoM study, A3 (run5): hand-rack contact-force gate (dev feasibility, pre-registration)

Simulation only. Floating right hand, `stick` (impratio 50), no physics or solver change, no part welding or teleport, no friction change. Written after the run3 results and the run4 kinematic screen, and before any run5 trial. "run5" here means this study's run. The diagnostic replay directory named `run5` in the private store is a different thing and is not used.

## Why a new protocol

- Run3 (A2, driver `5e9d3bc7`, seeds 101 and 928): 3 of 30 passed. Run4 (kinematic only): no grasp cleared a 10 mm hand clearance, because the Dex3 index and middle distal links extend about 5 cm past the pads (`RUN4_SCREEN.md`).
- The run3 rack forces (from the diagnostic replay, `diag_run3.json` and its per-trial arrays, 10-step sampling, floor included) exceed 5 N in 13 of 30 trials at the lip (up to 162 N). The three passes all had zero hand-rack force in stages c to e at that sampling.
- **Label correction.** The run3 pass list in `NEAR_COM_PRE_REGISTRATION.md` and in the run3 diagnosis addendum names base grasp 83-48076. The run3 result file (`near_com_run3_summary.json`, `results.json`) shows the three passes are **part2-123-114009-c80 (seed 101), part2-123-114009-c120 (seeds 101 and 928)**. The 83-48076 trials all failed (c120 failed no-loss and hold; base seed 101 failed hold; base seed 928 failed no-loss). The text of A2 and of the addendum is wrong on this point and is corrected here. No trial is re-scored.
- The planned digit contacts sit inside the mouth for every run3 candidate (table below). The gate below is therefore the test of whether the contact stays off the lip, not a re-test of geometry.

Planned digit-contact margin by base family (nominal d1 pose, mm; negative = planned contact inside the mouth plane; the margin is the same for every closure variant of a base, since the contacts do not change with closure). Clean = trials with hand-rack force ≤ 5 N through c to e in the run3 diagnostic (8 trials per family).

| family | planned margin (mm) | run3 clean trials | run3 passes |
|---|---:|---:|---:|
| 114009 (base, c42, c80, c120) | -8.03 | 5 of 8 | 3 |
| 28971 (base, c42, c80, c120) | -19.81 | 5 of 8 | 0 |
| 46610 (c42, c80, c120) | -37.99 | 0 of 6 | 0 |
| 28971-x160 (deep, not run3) | -19.81 | not run3 | not run3 |
| 114009-x160 (deep, not run3) | -8.03 | not run3 | not run3 |
| 83-48076-x160 (deep) | -43.80 | excluded by preflight | - |
| 83-48076 (base, c42, c80, c120) | -43.80 | 7 of 8 | 0 |

(46610 has 6 trials, since it has no base entry: 3 variants × 2 seeds.) Source: `preflight_run5.json` (scalars).

## Changes in A3 (stated before running)

1. **Gate (the only change to the pass rule).** A trial fails if, at any physics tick (1 ms, one `mj_step` per call) in stages c_transit_lat, c_transit_x, c_approach2, c_close, c_confirm, d_pull and e_hold, the **sum of the absolute normal contact forces** (`mj_contactForce` fr[0]) over all hand-world contacts, excluding the floor, exceeds 5 N. Hand groups are 1 to 4 (palm, thumb, index, middle) and world is group 0. The metric is the sum (stricter than the largest single contact). Reported per trial: peak sum, peak single contact, peak sum including the floor (for comparison with the diagnostic), number of ticks with any hand-rack contact in c to e (= duration in ms), the first stage that fails, and per-stage peaks. Trials where the sum exceeds 5 N but no single contact does are counted and listed.
2. **Pass rule.** Unchanged from run3 (A2 section 9): full pull ≥ 0.855 m; hold drift ≤ 5 mm and ≤ 3°; no loss in any stage (closure-referenced 20 mm or 0.2 rad, and the `lost` flag); no left-side contact. Added: the gate in item 1. Stage (b) is reported and not gated. Rack, palm and floor flags are reported as before.
3. **Candidates.** (a) The 15 run3 P1-clear variants, unchanged. (b) Deeper closures: for the three P1-clear bases that have a base entry in `near_com_candidates28.json` (28971, 114009, 83-48076), the base close command extended by **0.16 rad of overtravel** in each joint's closing direction, clipped to the RUN4 joint limits. Included only if the closed hand at the planned grasp pose, at the nominal d1 pose, has no hand-rack contact. Hand-trim contact is not tested: it is the intended grasp contact. Part2-123-46610 has no base entry in that file, so no deep variant is generated for it. Result of `preflight_run5.py` (second version; the first version also counted trim contact, which every grasp makes, and is superseded): 28971-x160 and 114009-x160 pass; **83-48076-x160 fails** (rack contact in the closed posture) and is excluded. The run5 candidate set is therefore **17**: 15 run3 variants and 2 deep variants. The preflight was fixed and rerun before any trial.
4. **Approach.** Unchanged from run3/A2 (P1 lateral transit, the same stage step counts, d1 = 0.36 m, the same observation stand-in). No approach change is made. Reason: the planned margin is negative for every candidate (table), so the approach would need to move the part, not just the hand. Moving d1 deeper would move the contacts outward at about 1 mm per mm, but run4 found no clearance up to d1 = 0.38 m with 10 mm clearance, and deeper d1 reduces the CoM margin on the shelf. That is a separate factor and is not tested here, so this run keeps one factor (the gate) against run3.
5. **Planned margin (reported, not a selection rule).** Planned margin = mouth x minus the largest x of the planned digit contact points (part frame, at the nominal d1 pose from the design screen). Positive means outside the mouth. Per trial, the same quantity is also computed from the observed d1 pose (`planned_margin_mm` in the results).
6. **Seeds.** 353, 344, 516, 106. None of these has been used. Each candidate runs with each seed: 17 × 4 = 68 trials.
7. **Smoke check before the run5 trials.** The run5 driver is run on the 15 run3 candidates with the run3 seeds 101 and 928 (30 trials), with the deep variants excluded. Pull end, pass, loss stage and hold drift must match `near_com_run3_summary.json` to the reported precision. A mismatch stops the study. This checks that the force-recording override leaves the dynamics unchanged. The smoke check is a regression check, not a result.

## Predictions (written before any run5 trial)

- **P1 (gate clean fraction).** In run3 sampling, the gate-clean trials per family were: 83-48076 7 of 8, 114009 5 of 8, 28971 5 of 8, 46610 0 of 6. Expect the run5 clean fraction to be similar (about 30–60% overall), with the 46610 family the least likely to be clean. The planned margin did not order the families in run3 (the most negative family, 83-48076, was the cleanest), so do not expect the margin to predict cleanliness.
- **P2 (passes).** Expect 0 to 4 passes out of 68. The most likely passes are in the 114009 c80 and c120 variants, where run3 had 3 passes in 4 trials (seeds 101 and 928). This is weak, because the seeds differ and run3 samples were small.
- **P3 (roll).** If roll losses fall with preload, roll losses (rotation about the pinch axis ≥ 70% of the window rotation, with the 0.2 rad criterion) should be fewer at c120 than at c42 within each family. Run3 shows roll losses at c42 in most families. This is a descriptive comparison.

## Outcomes to report

- Per-stage counts: A (reached d1), B (release undisturbed), C (grasp formed, thumb and index loaded at confirm), D (lost or short during d), E (hold), the gate, and the pass count. Each per candidate and per seed.
- Rack-force distributions, run5 against run3 (both at 10-step and 1-tick resolution where available), with the gate result.
- Whether roll losses fall with preload (closure depth within family).
- Per-trace sha256 for the run3 `.npz` traces (30 files) and for the run5 traces. The run3 directory hash (sorted per-file sha256 list, sha256 of that list) is `1c8604c656135a33...` (prefix shown).
- Any trial where the sum and single-contact gates disagree.

## Frozen code and data

| Item | sha256 |
|---|---|
| Run3 driver `twostage2.py` (private, original) | `5e9d3bc75ae534f033424e2ad77c8da5ff9a257fd1ee132de817c46fa3ae8232` |
| Run5 driver `twostage5.py` (private copy with the gate, read-only force record and frozen candidate list) | `1b1fe9e2e22e87d593fb9a6d7e96fea26ad39b3ef7651518ff77564528146b88` |
| `preflight_run5.py` (kinematic candidate screen, second version) | `20b39d04f567ca09015686d0cc8207341ad133187e7fbc2cd5d10e842709c0a7` |
| `candidates_run5.json` (private, geometry-bearing, not committed; 17 entries) | `d2e97ec1101ff7e4c5c624cce4089a6226cf71d234fcb28cc1e2a91c0011dd00` |
| `near_com_candidates28.json` (run3 input) | recorded in the run3 files |

## Data handling

Committed: this file, a sanitized run5 summary (scalars, stage fields and gates, trace checksums; no coordinates) and the run3 trace checksum list. Not committed: driver code, candidate geometry, raw traces, the run store. Runs go to a new store made with `mktemp -d /home/r2r/nissan-dev-XXXXXXXX`.
