# Near-CoM replication (run6) of the run5 leader, with the run5 rules and gate unchanged (dev, pre-registration)

Simulation only. Floating right hand, `stick` (impratio 50). No physics, solver or threshold change. Written before any run6 trial.

## Question
Does 114009-c120, the run5 leader (3 passes in 4 trials, with the gate), hold on fresh seeds? Pass rate with a Wilson 95% CI, and per-stage failures.

## Arms
- **Primary:** part2-123-114009-c120 (run5 candidate, unchanged).
- **Secondary (pre-registered):** part2-123-114009-x160 (run5 deep closure, unchanged). Reported separately. It does not affect the primary claim.

## Rules (unchanged from run5 / A3)
- Stages, approach (P1 transit), d1 = 0.36 m, observation stand-in (true pose ±3 mm, ±1°), stage-(a) candidate 13.
- Pass rule: full pull ≥ 0.855 m; hold drift ≤ 5 mm and ≤ 3°; no loss (closure-referenced 20 mm or 0.2 rad, and `lost`) in any stage; no left-side contact; **and the hand-rack gate** (sum of hand-world normal forces, floor excluded, ≤ 5 N at every 1 ms tick in stages c to e).
- Driver: `twostage5.py`, sha256 `1b1fe9e2e22e87d593fb9a6d7e96fea26ad39b3ef7651518ff77564528146b88`, unchanged, copied into the run store. Only the candidate file differs (2 entries in a new `candidates_run6.json` next to the driver copy).

## Seeds
Drawn with `numpy.random.default_rng(20261218).choice` over `range(1000)` minus the used set {44, 113, 811, 932, 1205, 342, 351, 525, 538, 101, 928, 353, 344, 516, 106}. The 10 unlisted seeds of the earlier run4 exclusion are not known to this record; this is noted as a limitation.
Seeds (20): 95, 189, 191, 210, 217, 236, 270, 273, 313, 473, 480, 638, 677, 729, 794, 819, 844, 902, 964, 971.

## Analysis (fixed)
- Primary: passes / 20, Wilson 95% CI. Per-stage failure counts (A, B, C, D, E, gate), defined as in run5 (`NEAR_COM_RUN5_RESULTS.md`).
- Secondary: same counts, reported with its own Wilson CI.
- No stopping rule and no candidate re-selection after the run.

## Predictions (written before any run6 trial)
- Run5 gave 3 of 4 passes for 114009-c120 (seeds 101, 928, 353, 344 ... the 4 run5 trials for the family arm are 344, 353, 516 and 106; 3 passed). Expect the pass rate on fresh seeds to be lower than the run5 3/4. A plausible range is 25–60%. Expect a Wilson interval that includes values well below 3/4.

## Correction note (dated 2026-12-15, added after the run6 trials; the text above is unchanged)

The prediction paragraph above lists the run5 seeds for 114009-c120 with a garbled list ("seeds 101, 928, 353, 344 ... "). The correct record: the **run3** 114009-c120 trials were seeds 101 and 928 (both passed). The **run5** 114009-c120 trials were seeds 344, 353, 516 and 106 (three passed: 344, 353, 516). The "3 of 4" in the prediction refers to run5 only. The run6 result and the run6 stage counts are not affected.
