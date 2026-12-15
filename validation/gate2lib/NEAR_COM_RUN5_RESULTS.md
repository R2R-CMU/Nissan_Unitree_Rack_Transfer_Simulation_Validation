# Near-CoM A3 (run5) results: hand-rack force gate (dev, descriptive)

Simulation only. Pre-registration: `NEAR_COM_RUN5_PRE_REGISTRATION.md` (commit 4eaa9fd2, before any run5 trial). Driver sha256 `1b1fe9e2…` (private). Seeds 353, 344, 516, 106 (new). 17 candidates × 4 seeds = 68 trials, all completed. Sanitized scalars and checksums: `near_com_run5_summary.json`.

## Smoke replay (pre-registered)
The run5 driver on the 15 run3 candidates with seeds 101 and 928 matched all 30 run3 trials exactly (pull end, pass, loss stage, hold drift). The two deep variants were also run on those seeds as a side check; they are not part of the study.

## Candidate set
- 15 run3 P1-clear variants (unchanged).
- Deep closures (base close + 0.16 rad overtravel, clipped to RUN4 limits; kinematic rack-contact test at the closed grasp): 114009-x160 and 28971-x160 pass the test and are included. 83-48076-x160 fails (rack contact) and is excluded. The 46610 family has no base entry and no deep variant.

## Per-stage counts (68 trials)
- A, reached d1 (≥ d1 − 10 mm): 55 of 68.
- B, release undisturbed (≤ 5 mm, ≤ 3°): 54 of 55 that reached d1.
- C, grasp formed (opposition ≥ 0.5 at confirm): 50 of 55 that reached d1.
- Losses by stage: d_pull 44, a_pull 5, e_hold 2, a_lift 1, none 16. No loss occurred during stage c.
- Hold screen failed (any trial): 22 of 68.
- Full pull ≥ 0.855 m: 34 of 68.
- Hand-rack gate (sum of hand-rack normal forces ≤ 5 N in stages c to e): **clean in 40 of 68**.
- **Pass (all gates): 6 of 68.** All six are from the 114009 family: base-353, c80-353, c120-344, c120-353, c120-516, and x160-344. Every pass is gate-clean. The passing trials carried hand-rack contact for 0 to 46 ticks at ≤ 1.3 N.

## Gate metric
- Gate uses the sum of normal forces over hand-world contacts, excluding the floor, per 1 ms tick. Largest single contact is recorded as well.
- Sum and single-contact decisions differ in one trial only: 83-48076-c42 seed 344 (sum 5.8 N, largest single 2.9 N).
- Sum including the floor: the floor adds force only in trials that already had a loss.

## Comparison with run3 (descriptive)
- Run3 diagnostic (10-step sampling, floor included): 17 of 30 trials clean through c to e. Run5 gate (1-tick, floor excluded): 40 of 68 clean.
- Peak hand-rack force across c to e, run5 (gate metric): median 0 N, 90th percentile 117 N, max 1708 N (a_pull losses with the part already displaced).
- Run5 gate-clean by family (trials): 114009 (base, c42, c80, c120, x160) 17 of 20; 28971 (base, c42, c80, c120, x160) 12 of 20; 83-48076 (base, c42, c80, c120) 11 of 16; 46610 (c42, c80, c120) 0 of 12.
- Predicted clean fraction 30 to 60%: observed 59%. Predicted 46610 least clean: confirmed (0 of 12).

## Passes against the prediction
- Predicted 0 to 4 passes out of 68: **observed 6.** Above the range.
- Predicted most passes in 114009 c80 and c120: all six passes are in the 114009 family (base, c80, c120, x160). The direction holds, though the family is broader than predicted.

## Roll losses and preload
- Roll-like loss = rotation at loss ≥ 11.5° (from the trace's cumulative rotation vector; the pinch-axis decomposition is not saved by this driver, so this is a proxy).
- Roll-like losses by closure depth (all families): c42 11 of 13 losses, c80 7 of 12, c120 7 of 10. Roll losses did not fall clearly with preload in this sample; the c120 fraction (70%) is similar to c42 (85%).

## Caveats
- Dev seeds, descriptive only. No candidate is validated.
- The observation is the stand-in (true pose ±3 mm, ±1°), as in earlier studies.
- Run3 pass labels: the pre-registration and addendum named base 83-48076 as the run3 pass source. The run3 result file shows the passes were 114009 c80 (seed 101) and c120 (seeds 101 and 928). This is corrected in the pre-registration. No trial is re-scored.
