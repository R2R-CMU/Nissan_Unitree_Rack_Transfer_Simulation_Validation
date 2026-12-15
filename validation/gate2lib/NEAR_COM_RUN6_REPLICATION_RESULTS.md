# Near-CoM run6: replication of 114009-c120 on 20 fresh seeds (dev, descriptive)

Simulation only. Pre-registration: `NEAR_COM_RUN6_REPLICATION_PRE_REGISTRATION.md` (commit 54fc8c96, before the trials). Driver `twostage5.py` sha256 `1b1fe9e2…`, unchanged; the candidate file held only the two arms. Seeds: 95, 189, 191, 210, 217, 236, 270, 273, 313, 473, 480, 638, 677, 729, 794, 819, 844, 902, 964, 971. Summary: `near_com_run6_summary.json` (scalars, stage rows, no coordinates).

## Primary: 114009-c120
- **Pass: 11 of 20 = 55%, Wilson 95% CI 34% to 74%.** The pre-registered range was 25 to 60%, so this is inside it.
- Run5 gave 3 of 4 for the same candidate on other seeds. Pooled over the two studies: 14 of 24.
- Per-stage counts (n = 20): A (reached d1) 16; B (release undisturbed) 16; C (thumb and index loaded at last confirm) 17; D fail 5; E fail 1; hand-rack gate clean 16; pass 11.
- Losses: none 12, a_pull 3, d_pull 5. The full-pull shortfalls (8) are the d-stage losses and the three stage-a stops.
- Failures: 5 d-stage losses, 3 stage-a losses (before d1), 1 hold drift (236: 5.3 mm, above 5 mm), and the rest are full-pull shortfalls.

## Secondary (pre-registered): 114009-x160
- **Pass: 3 of 20 = 15%, Wilson 95% CI 5% to 36%.**
- Per-stage counts: A 17; B 16; C 18; D fail 15; E fail 0; gate clean 16; pass 3.
- Losses: d_pull 16, a_pull 1, none 3. The d-stage losses are the dominant failure here, which is the reverse of the primary arm.
- The deep closure does not improve the replication. Its run5 result (1 of 4) and this result (3 of 20) are both lower than the primary.

## Notes
- Run6 contains 1 hold-drift failure and 3 stage-a grip losses in the primary. The A and C counts differ by one trial because a stage-a stop at 0.344 to 0.350 m (within the gate edge) can continue into stage c and form a grasp.
- Descriptive only. The seeds are dev seeds. No candidate is validated.
