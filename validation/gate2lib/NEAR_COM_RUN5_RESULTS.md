# Near-CoM A3 (run5) results: hand-rack force gate (dev, descriptive)

Simulation only. Pre-registration: `NEAR_COM_RUN5_PRE_REGISTRATION.md` (commit 4eaa9fd2, before any run5 trial). Driver sha256 `1b1fe9e2…` (private). Seeds 353, 344, 516, 106 (new). 17 candidates × 4 seeds = 68 trials, all completed. Sanitized scalars, per-trial stage rows and trace checksums: `near_com_run5_summary.json`.

## Headline
- **6 of 68 pass** (all gates). All six are 114009 family and gate-clean.
- Against the run3 rule (no gate), 7 trials pass. The gate removes exactly one: **46610-c120 seed 353** (peak hand-rack sum 27.2 N, 1254 ticks). So the gate changes 7 → 6.
- The run3 passes were 114009 (c80 seed 101; c120 seeds 101 and 928), not 83-48076. This is corrected from the pre-registration text (see Caveats).

## Smoke replay (pre-registered)
The run5 driver on the 15 run3 candidates with seeds 101 and 928 matched all 30 run3 trials exactly (pull end, pass, loss stage, hold drift). The smoke store also ran the two x160 variants on these seeds; that was not in the plan (see Deviations).

## Candidate set and deviations
- 15 run3 P1-clear variants (unchanged).
- Deep closures (base close + 0.16 rad overtravel, clipped to RUN4 limits): 114009-x160 and 28971-x160 pass the kinematic test and are included. **83-48076-x160 fails** the test (rack contact in the closed posture) and is excluded. The 46610 family has no base entry, so no deep variant.
- Deviations: (1) the smoke run executed the two included x160 variants on the run3 seeds, although the pre-registration only listed the 15 run3 candidates for that check. The 4 new seeds were not used for that check. (2) The exclusion of 83-48076-x160 used a kinematic test that counts rack contact in the closed posture. A closed grasp can make contact there, so the exclusion may be an artifact of the test. No unused seeds remain to revisit it, so the base is not reported as a result.

## Per-stage counts (68 trials; each candidate × 4 seeds in the table below)
- A, reached d1 (≥ d1 − 10 mm): 55.
- B, release undisturbed, of those that reached d1: 54 of 55.
- C, thumb and index both loaded at the last c_confirm sample: 55 of 55 that reached d1.
- D fail (loss in d_pull, or end pull < 0.855 m): 46.
- E fail (hold screen or e_hold loss, after C and D): 2.
- Hand-rack gate clean (≤ 5 N in stages c to e): 40.
- Pass: 6.
- Losses by stage: d_pull 44, a_pull 5, e_hold 2, a_lift 1, none 16. No loss occurred in stage c.

| candidate | A | B | C | D fail | E fail | gate clean | pass |
|---|---:|---:|---:|---:|---:|---:|---:|
| 114009 c42 | 3 | 2 | 3 | 2 | 1 | 3 | 0 |
| 114009 c80 | 3 | 3 | 2 | 0 | 1 | 3 | 1 |
| 114009 c120 | 4 | 4 | 3 | 0 | 0 | 4 | 3 |
| 114009 base | 3 | 3 | 3 | 2 | 0 | 3 | 1 |
| 114009 x160 | 4 | 4 | 3 | 2 | 0 | 4 | 1 |
| 28971 c42 | 3 | 3 | 3 | 3 | 0 | 2 | 0 |
| 28971 c80 | 3 | 3 | 4 | 4 | 0 | 2 | 0 |
| 28971 c120 | 4 | 4 | 4 | 4 | 0 | 2 | 0 |
| 28971 base | 4 | 4 | 4 | 4 | 0 | 3 | 0 |
| 28971 x160 | 4 | 4 | 4 | 4 | 0 | 3 | 0 |
| 46610 c42 | 3 | 3 | 3 | 3 | 0 | 0 | 0 |
| 46610 c80 | 2 | 2 | 3 | 3 | 0 | 0 | 0 |
| 46610 c120 | 3 | 3 | 3 | 2 | 0 | 0 | 0 |
| 83-48076 c42 | 4 | 4 | 4 | 4 | 0 | 3 | 0 |
| 83-48076 c80 | 2 | 2 | 2 | 2 | 0 | 2 | 0 |
| 83-48076 c120 | 2 | 2 | 3 | 3 | 0 | 2 | 0 |
| 83-48076 base | 4 | 4 | 4 | 4 | 0 | 4 | 0 |

The 46610-c120 seed 353 trial passes all run3 gates and fails only the gate.

## Hand-rack gate and comparison with run3
- Gate metric: sum of normal forces (fr[0]) over hand-world contacts, excluding the floor, per 1 ms tick in stages c to e. Largest single contact is also recorded.
- Sum and largest-single decisions disagree in one trial only: 83-48076-c42 seed 344 (sum 5.8 N, largest single 2.9 N).
- Floor: the peak with the floor included equals the peak without it in all 68 trials. Floor contacts do not contribute to any peak here.
- Like-for-like comparison, same instrument (smoke replay of run3 seeds 101 and 928), restricted to trials that reached d1:

| | n | gate clean | peak sum median / p90 / max (N) | trials with any contact | contact ticks median / max |
|---|---:|---:|---|---:|---:|
| run3 (seeds 101, 928) | 22 | 17 | 0 / 38 / 94 | 7 | 0 / 1568 |
| run5 (seeds 353, 344, 516, 106) | 55 | 40 | 0 / 39 / 95 | 20 | 0 / 1618 |

The clean fraction (77% run3, 73% run5) and the peak distributions are similar. The pre-registration predicted 30 to 60% clean overall (observed 59%).

## Family and depth on roll losses
Roll-like loss: loss in d_pull or e_hold with ≥ 0.7 of the 200 ms rotation about the centroid pinch axis (lib_trial convention). Roll fraction by depth, all families, losses in d or e only:

| depth | roll / d-or-e losses |
|---|---:|
| c42 | 12 / 13 |
| c80 | 7 / 9 |
| c120 | 6 / 8 |
| base | 9 / 10 |
| x160 | 6 / 6 |

Per family: 114009 c42 2/3, c80 0/1, c120 0/1, base 1/2, x160 2/2; 28971 c42 4/4, c80 3/4, c120 3/4, base 4/4, x160 4/4; 46610 c42 2/2, c80 1/1; 83-48076 c42 4/4, c80 3/3, c120 3/3, base 4/4.

**Roll losses did not fall clearly with preload.** Roll fraction is high at every depth (75 to 100%), and the drop from c42 (92%) to c80 and c120 (75 to 78%) is small against the counts. The pre-registered P3 comparison is therefore not supported. Non-roll losses are few.

## Predictions checked
- P1, gate clean fraction 30 to 60%: observed 59%. 46610 least clean: confirmed (0 of 12).
- P2, 0 to 4 passes out of 68: **observed 6, above the range.** The passes are all in the 114009 family, as predicted (broader than the c80 and c120 variants alone: base, c80, c120, x160).
- P3, roll fewer at c120 than c42 within family: not supported (see above).

## Caveats
- Dev seeds, descriptive. No candidate is validated.
- Observation is the stand-in (true pose ±3 mm, ±1°), as before.
- Run3 pass labels: the pre-registration (A2 section and run3 results) and the run3 diagnosis addendum named base 83-48076 as the source of the passes. The run3 result file (`near_com_run3_summary.json`) shows the passes were 114009 c80 (seed 101) and c120 (seeds 101 and 928). Corrected here; the A2 text remains as written, and no trial is re-scored.
- Stage C is measured at the last c_confirm sample, which is 10-step resolution (driver logs every 10 steps). Stage D and E use the trace and results.
