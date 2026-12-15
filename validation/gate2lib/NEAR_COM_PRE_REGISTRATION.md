# Near-centre-of-mass grasps through a two-stage pull (dev feasibility, pre-registration)

Simulation only. Floating right hand, `stick` (impratio 50), no physics or solver changes. Written before any trial in this study was run.

## Question

Can a grasp near the trim's centre of mass, placed on surface outside the pigeonhole mouth at a partial pull, carry the part through the full 0.865 m withdraw and a 7 s hold? The two-stage strategy: pull with library candidate 13 to d1, release, regrasp near the CoM, then pull the rest.

## Geometry and support (checked before trials)

- Part: part2 (0.807 m, 0.23 kg, CoM at part-frame (0.0027, 0.0066, −0.0036) m). Seat (settled) origin world x = 0.4096 m. Mouth at world x ≈ 0.
- **d1 = 0.36 m.** The CoM is then at world x = 0.4123 − 0.36 = **0.052 m**, which is 0.052 m inside the shelf front edge (≥ 0.05 m required).
- **Static support.** The part rests on the shelf over world x ∈ [0, ≈0.45] and is centred laterally (y ≈ 0.007 m; shelf half-width 0.0675 m). The CoM projection lies inside the support region with a 0.052 m margin along x. The part is stable when released (confirmed in stage b, not just assumed).
- **Surface outside the mouth.** The generator's sampling window is changed to bench-x ∈ (−0.028, 0.0) m at the pulled pose, so sampled surface points lie outside the mouth and within 0.08 m of the CoM. The window is the only change to the generator (see Frozen code). Post-hoc, the digit contact points at the grasp are checked against the mouth (reported).

## Candidates

Generator: `trimstack/grasps.py` at the library's own code (`/home/r2r/dec_grasp_dev/trimstack`), unchanged except the sampling window (`REGION`, default `None` keeps the library behaviour). Pulled pose: `Bench(setback_m = 0.006 − 0.36)`. Search programme: the library's `SEARCH` (seeds 37, 83, 123). Raw samples 8 accepted of 252,000 (fixture 207,233; open-contact 44,750; closing-on-rack 8; blocked-approach 1). `_geometry` then produced 28 closure variants of 8 base grasps (4 rejected for self-crossing).

Top 8 base grasps by the generator's `quality`, one variant each (the variant with the higher `quality`, then the larger digit clearance). All 8 are **two-digit thumb–index** grasps. The generator produced no three-digit grasp in this window.

| # | candidate | generator quality | digits | site–CoM (m) | LP residual, predicted (N·m) |
|---|---|---:|---|---:|---:|
| 1 | part2-123-46610-c42 | 2.609 | thumb, index | 0.056 | 0.1426 |
| 2 | part2-123-48660-c42 | 2.606 | index, thumb | 0.060 | 0.1293 |
| 3 | part2-123-133697-c42 | 2.576 | thumb, index | 0.065 | 0.1427 |
| 4 | part2-123-28971-c42 | 2.341 | thumb, index | 0.065 | 0.1420 |
| 5 | part2-123-49440-c42 | 2.336 | thumb, index | 0.065 | 0.1405 |
| 6 | part2-123-123262-c42 | 2.316 | thumb, index | 0.057 | 0.1246 |
| 7 | part2-123-114009-c42 | 2.245 | thumb, index | 0.067 | 0.1440 |
| 8 | part2-83-48076-c42 | 2.079 | thumb, index | 0.062 | 0.1451 |

The LP residual uses the same friction model as the bound (1.7 sliding, 0.015 torsional, condim 4), computed on the library-style contact points and normals. Prediction file: `near_com_prediction.json` (committed, scalars only).

## Prediction (written before any trial)

- For the 13 far library candidates, the LP residual was 0.42–0.80 N·m, and 12 of them lost at shelf exit. Candidate 13 had 0.11 N·m and held beyond shelf exit.
- The near-CoM candidates have residuals 0.125–0.145 N·m. That is near candidate 13 and far below the far-grasp range. **A pass is possible but not assured.** The residual is not zero. The prediction is that these grasps are closer to candidate 13's behaviour than to the 12 failing far grasps. This is a prediction only, and it is stated here before any trial.
- Two-digit pinch: the pinch line passes through both contacts, so the sliding-friction moment arm about it is zero (see the earlier bound). Stick-slip about that line is possible.

## Seeds

Fresh dev seeds: **525 and 538**. Drawn with `numpy.random.default_rng(20261216).choice` over `range(1000)` minus {44, 113, 811, 932, 1205, 342, 351} (the gate-2 seeds and the library-study seeds). Each candidate runs with both seeds.

## Stages (per trial; right hand only)

Observation stand-in: `regrasp_bench.observe` (±3 mm, ±1° per axis) applied to the true part pose, as in the previous study (stated limitation: it reads the true pose).

- **(a) Library candidate 13 pulls to d1.** Library candidate 13 (`part2-123-36481-c80`) grasp at the seat, closure, lift 5 mm, pull 0.36 m at 0.1 m/s.
- **(b) Release and check.** Open the hand (520 steps), retreat 0.10 m along world −x (1000 steps), and measure the part's pose change after opening. Undisturbed means ≤ 5 mm and ≤ 3°. This is reported as a stage failure and is not part of the pass rule.
- **(c) Near-CoM grasp.** Observe the part at d1 (stand-in), approach to the candidate's pregrasp (1150 steps), move to the grasp pose (600 steps), close (520 steps), confirm (220 steps). Grasp formed means thumb and index both carry normal force at the end of confirm.
- **(d) Pull to the full total.** Pull the remaining 0.505 m (total 0.865 m from seat) at 0.1 m/s, 5050 steps.
- **(e) Hold.** Hold 7.0 s at the end pose (7000 steps).

## Pass rule (all required)

- **Full pull:** part origin displacement from the seat at the end of (e) ≥ 0.855 m (0.865 m with 10 mm slack).
- **7 s hold:** hold-referenced wrist-relative drift ≤ 5 mm and ≤ 3° at every sample of (e).
- **No loss:** the `regrasp_bench` lost criterion (closure-referenced drift > 20 mm or > 0.2 rad) is never met in any stage (a)–(e) after its closure, and the `lost` flag is not set.
- **No left hand:** structurally absent (the model has no left-side body). Recorded, not measured.

Stage (b) is reported separately and does not change the pass rule.

## Per-stage failure counts (reported)

- A: stage (a) does not reach d1 − 10 mm, or loses the grip.
- B: stage (b) disturbed (drift > 5 mm or > 3°).
- C: stage (c) grasp not formed (thumb and index both 0 N at end of confirm), or lost during closure.
- D: lost during the pull (d), or pull short of 0.855 m.
- E: hold fails the screen or loses the grip.
- Hand-rack contact (the `rack` flag, which is a hand-to-rack contact) and palm contact are reported per stage. They do not change the pass rule.
- Post-hoc: the world x of every digit contact at the grasp, compared with the mouth.

## Metrics (per trial)

Stage-by-stage pull, part drift, loss time and pull at loss, digit forces (peak and at loss), opposition fraction per stage, rotation of the part about the centroid pinch axis, hold and closure drift.

## Frozen code and data

| Item | sha256 |
|---|---|
| `twostage.py` (driver, private store) | `9af5f1a8afc0e5426ed06150c6fd4e245e85b71af36f4002b2d5b090161cb9d5` |
| `lib_trial.py` (imported helpers, unchanged from run1) | `9c1da696a11026c1fdd485d818bb67edea9c1fc23935da8784815780e12bde72` |
| `gen2/trimstack/grasps.py` (generator copy, `REGION` added) | `9361ec4528942f50a8aa8be836d686d43cd410b041aefc3dbe7133b771bb7615` |
| Library generator original `/home/r2r/dec_grasp_dev/trimstack/grasps.py` | `7f8c558af450f73de1eb3541d8cbf952b7712cf7e6df68a0e21229bf586799a7` |
| Candidate file `near_com_candidates.json` (private, geometry-bearing, not committed) | recorded in the results file |

Only the sampling window differs between the generator copy and the original (the `REGION` parameter, default `None`).

## Amendments

- **A1 (after run2, no trial is re-scored or deleted).** Run2 (16 trials, seeds 525 and 538, driver `9af5f1a8…`) was executed under this pre-registration. Two problems were found afterwards.
  1. **Stale closure reference in stage (c).** The loss check during `c_close` used the stage-(a) closure reference, because the reference is reset only after `c_confirm`. This marks 14 of 16 trials as lost at `c_close` before a near-CoM grip exists. The stage-(c) loss labels in run2 are invalid. The fix would be to clear the reference at the start of stage (c). It is not applied, because the next problem prevents any valid stage-(c) result.
  2. **The approach collides with the part.** With the pre-registered approach (retreat 0.10 m along −x, then pregrasp, then grasp), the open middle finger strikes the part's leading end about a third of the way through the approach (diagnostic probe: hand x ≈ −0.49 m, part leading end ≈ −0.35 m, contact on `right_hand_middle_0_link`). The generator's approach screen only tests the last 0.068 m of approach, so it does not see this sweep.
- Results under A1, with the stage-(a) and (b) data valid and stage (c) not valid:
  - A (pull to d1 reached, ≥ d1 − 10 mm): 13 of 16. Failures: 3/525 and 5/525 lost during stage (a), and 1/538 stopped at 0.349 m (11 mm short).
  - B (release undisturbed, ≤ 5 mm and ≤ 3°): 12 of 13 trials that reached d1. The one failure was 6.06 mm / 7.2° (candidate 2, seed 525).
  - C (near-CoM grasp formed, thumb and index both loaded at confirm): **0 of 16.** The thumb touches during approach (up to 4.7 N), and the middle finger hits the leading end.
  - D and E (pull and hold after the grasp): not evaluable, since no grasp formed.
  - Pass rule: 0 of 16 (not evaluable beyond stage C).
- **Prediction status.** The static LP residual prediction (0.125–0.145 N·m) is **untested**, because no near-CoM grasp formed. The prediction is neither confirmed nor refuted.
- The approach and collision question needs a new protocol, not a patch to this run. A full-path approach screen in the generator (or an over-the-top approach) must be pre-registered and validated before any further trial. Run2 is kept as executed. Run2 summary: `near_com_run2_summary.json` (scalars and stage fields, no coordinates).

## Data handling

Committed: this file, `near_com_prediction.json`, and the sanitized results summary (scalars and trace checksums, no coordinates). Not committed: driver code, candidate geometry, raw traces, the run store.

## A2: rerun protocol (before run3, after the run2 review; supersedes the approach and stage details above where they differ)

Run2 is kept as executed. Its stage (c) failure was a transit collision. The released part was shoved back into the rack by the straight-line move from the retreat pose toward the pregrasp. Stage (c) never tried a grasp, and the stage-(c) loss labels were invalid (stale closure reference). Run2 is evidence for stages (a) and (b) only.

Changes in A2, all fixed before run3:

1. **Transit paths screened first (kinematic, no dynamics).** `screen.py` checks each closure variant at the nominal d1 pose (about 1 mm steps):
   - P1 (lateral): from the retreat pose, move laterally at the retreat x to the pregrasp y, z and orientation, then slide along +x to the pregrasp, then to the grasp pose. A hand–trim or hand–rack contact at any step blocks the path.
   - P2 (over the top): lift 0.15 m, slide, descend.
   - Result: all 28 variants have a clear static pregrasp. P1 is clear for **15** variants. P2 is clear for none of the variants P1 blocks. The **13 variants with no clear path are reported as such and not run.**
   - Run3 uses P1 only. Stage (c) is: lateral move (800 steps), slide (800 steps), pregrasp to grasp (600 steps), close (520 steps), confirm (220 steps).
2. **Candidate set.** The 15 P1-clear variants, all closure variants: part2-123-46610 (c42, c80, c120), part2-123-28971 (base, c42, c80, c120), part2-123-114009 (base, c42, c80, c120), part2-83-48076 (base, c42, c80, c120). Closure variants share contacts, so the variants of one base grasp differ only in commanded overtravel. The earlier single-variant selection is dropped.
3. **Seeds.** Fresh dev seeds **101 and 928**, drawn with `default_rng(20261217).choice` over `range(1000)` minus {44, 113, 811, 932, 1205, 342, 351, 525, 538}. Run2 seeds (525, 538) are not reused.
4. **Closure reference.** Cleared before stage (c). Set again after `c_confirm`.
5. **Stage (b) metrics.** Release motion (pose change while opening, Pa→Pb) is reported separately from released drift (Pb→Pc, the B gate, ≤ 5 mm and ≤ 3°).
6. **Stage (d) target.** Remaining distance = 0.865 m minus the **observed** stage-(a) pull, using the observation stand-in only (no truth). The segment step count is fixed (5050 steps), so travel is observed, not commanded.
7. **Traces.** Saved to the private store as `traces/<candidate>_<seed>.npz`. Only their sha256 is committed.
8. **Mouth check.** At the end of `c_confirm`, every digit contact (groups 2–4 with the trim) must lie at world x < the mouth x. Reported per trial (`c_contacts_outside_mouth`) and not gated.
9. **Gates (explicit).** The pass rule is: full pull ≥ 0.855 m (end of d), hold drift ≤ 5 mm and ≤ 3° (hold-referenced, max of log and Trace), no loss in any stage (the `lost` flag from any stage), and no left-side contact. **Not gated, reported only:** rack, palm and floor flags (listed per trial), finite state, full hold length, opposition fractions, release motion, released drift and the mouth check. A trial with a rack or palm flag can still pass, as the brief's rule does not include them. This is a deliberate choice, stated here before run3.
10. **Review.** `twostage2.py` was reviewed by the reviewer subagent. Its two bugs (hold-drift sampling and the sanitizer keys) and the stage-(d) target were fixed. Its style notes are accepted (the dry-run flag only trims the job list, and the seed stream follows the filtered candidate index).
11. **Driver hash (frozen).** `twostage2.py` sha256 `5e9d3bc75ae534f033424e2ad77c8da5ff9a257fd1ee132de817c46fa3ae8232`. Screen: `screen.py`, results in `path_screen.json` (committed).

### Prediction, sharpened before run3

For each of the 15 candidates the static LP residual R about the CoM and the gravity moment m·g·d (d = distance from the grasp site to the CoM) are both given. Two readings are pre-registered:

- **Absolute:** R is 0.125–0.152 N·m. This is close to candidate 13's 0.11 N·m, which held beyond shelf exit in the earlier study. Read this way, the pinch might hold.
- **Fraction:** R / (m·g·d) is about 0.95–1.12 for all 15. Every near-CoM grasp leaves essentially the whole gravity moment unbalanced. Read this way, the pinch is no better than the far grasps, and the expected failure is pitch about the pinch line after shelf exit.
- **Pre-registered expectation:** the fraction reading is the primary one. The expectation is that the grasps fail at or after shelf exit. The absolute reading is recorded as the counter-hypothesis. Table: `near_com_prediction28.json` (committed).

### Run3 outcomes to report

- Per-stage counts, for each stage: A (pull reached), B (release undisturbed), C (grasp formed, thumb and index both loaded at confirm), D (pull and loss during d), E (hold), plus the pass count.
- Mouth check, transit collisions if any, and the release motion.
- Comparison of observed loss timing with the predicted fraction ranking (Spearman, n = 15, descriptive).

## Run3 results (A2 protocol, driver sha256 5e9d3bc7, seeds 101 and 928)

Summary: `near_com_run3_summary.json` (scalars, stage fields and gates; no coordinates).

- **Trials:** 30 (15 candidates × 2 seeds). **Pass: 3** (83-48076 c80 seed 101; 83-48076 c120 seeds 101 and 928). Pass pulls 0.856–0.866 m, hold drift ≤ 2.1 mm / 1.65°.
- **Stage A (pull to d1):** 22 of 30 reached d1 (≥ d1 − 10 mm). The 8 failures: 4 losses during stage (a) with candidate 13 (the library grasp), and 4 stops or losses in the first 0.02–0.07 m of the pull.
- **Stage B (release undisturbed, ≤ 5 mm, ≤ 3°):** 21 of 22. The one failure: 7/928 (release drift).
- **Stage C (near-CoM grasp formed, thumb and index loaded at confirm):** **22 of 22** among trials that reached d1. This is the first valid stage-C result. The A2 transit fixed the run2 collision.
- **Losses after C:** 19 during the d-stage pull, 1 during the hold (11/101), none during transit.
- **Mouth check (post-hoc, not gated):** 1 of 30 trials had every digit contact below the mouth. In the rest, the largest digit-contact x was 0.008–0.017 m above the mouth plane (one at −0.050 m). The generator's window was on triangle centroids, not contact points, so the pads reach 1–2 cm inside the mouth plane. This is a deviation from the pre-registered mouth rule, which is not gated.
- **Flags:** 29 of 30 trials carry a rack, palm or floor flag at some stage (reported, not gated).

### Prediction check (descriptive, n = 15 candidates, mean pull per candidate)

- **Fraction reading (primary):** predicted failure at or after shelf exit (0.82 m). Most losses were at 0.47–0.65 m, earlier than predicted. The three passes at 0.86 m are cases the fraction reading called failures. **The fraction prediction is not supported.**
- **Absolute reading (counter-hypothesis):** rank correlations are in `near_com_run3_summary.json` (descriptive, n = 15).
- **Closure depth matters within a base grasp.** For 83-48076, c42 lost during the pull in both seeds, and c80 and c120 passed or nearly passed. The LP residual and static prediction are identical across closure variants, so the prediction does not see this.
- **Not claimed:** no candidate is validated, and seeds 101 and 928 are dev-only. The 0.855 m rule was missed by 0.6 mm in 12/928.
