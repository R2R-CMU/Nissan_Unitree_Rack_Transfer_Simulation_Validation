# Gate 2 library study: floating-hand withdrawal of library grasp candidates (pre-registration)

Simulation only. No hardware, no robot connection, no motor commands, no lab authorization. Written before any trial in this study was run.

## Question

Can the opposed-pinch candidates in the grasp library hold the long trim (part2, 0.807 m, 0.23 kg) through a full 0.865 m withdrawal and a 7 s hold, with the floating right hand (arm reach removed on purpose)? Secondary: which candidate geometry predicts retention (pinch-axis tilt to gravity, digit count), and which passing candidates are reachable from a docked stance by the existing planner.

## Inputs (hashes)

| Item | Value |
|---|---|
| Library | `/home/r2r/dec_grasp_dev/repro_01/part2.json`, sha256 `8a69435e6440f1fc0bb3a14ad0783a9debd320713e134288eca8d194b768e076` |
| Library mesh hash | `5d11c3ad…` (equals workcell `parts/part2/visual.stl`) |
| Bench model | `/home/r2r/nissan_workcell_2026-12-13/trial.xml`, sha256 `6af02df9…` matches the library's `physics_sha256`; the bench loads the same file |
| Physics and solver | `trimstack.regrasp_bench` at commit `05d942e9` (the commit that generated `dyn_results_v2.json`), extracted to a private store (`ref/`) |
| Solver profile | `stick`: impratio 50 (`rb.STICK_IMPRATIO`) |
| Driver | `lib_trial.py` (private store, not committed). sha256 recorded in the results file, see "Driver freeze" below |
| Run store | `/home/r2r/nissan-dev-nteNGQOc/` (raw traces in `traces/`, never committed) |

The library file marks all 14 candidates `validated: false` with scope "diagnostic short draw only" and `bench_full: false`. This study is the first full-withdrawal test of them. The task brief called them validated; the file does not. Nothing in this study changes that status.

## Candidates

All 14 candidates in library order (index, id, digits):

0 part2-37-4782-c80 (thumb, middle, index); 1 part2-83-99741-c80 (3); 2 part2-37-3252-c80 (3); 3 part2-37-2033-c42 (3); 4 part2-83-76005-c80 (3); 5 part2-37-5107-c80 (3); 6 part2-123-48126-c80 (thumb, middle); 7 part2-83-7103-c80 (3); 8 part2-123-37306-c80 (thumb, index); 9 part2-83-82102-c42 (3); 10 part2-123-105329-c80 (thumb, middle); 11 part2-83-85546-c80 (thumb, middle); 12 part2-83-36912-c80 (3); 13 part2-123-36481-c80 (thumb, middle).

Three-digit: indices 0,1,2,3,4,5,7,9,12 (nine). Two-digit: indices 6,8,10,11,13 (five).

## Contact-group mapping (verified before this study)

Checked in the bench model: `trimstack.regrasp_bench.Fixture` assigns group 1 to the wrist (`right_wrist_yaw_link`), group 2 to the thumb links (`right_hand_thumb_{0,1,2}_link`), group 3 to the index links, group 4 to the middle links, group 5 to the trim, and group 0 to the world/rack. The model has 10 bodies in total (world, wrist, 7 digit links, trim) and no left-side body. The earlier mislabelling is therefore not repeated here.

## Protocol (per trial)

1. Part seated at its settled rest pose, the bench's start state. Truth is used only for the observation stand-in and for scoring.
2. Observation stand-in: `regrasp_bench.observe(settled_pose, rng)`, which adds ±3 mm and ±1° per axis. This is the bench's standard convention (`run_trial` default `first_pose="observed"`). It reads the true part pose, which the policy may not, so this study tests grip physics, not sensing. It is stated as a limitation. RNG = `numpy.random.default_rng([dev_seed, candidate_index])`.
3. Hand target = estimate @ library `T_part_hand` (grasp) and estimate @ `T_part_pregrasp` (approach start). The hand is floating: a six-axis force-limited wrist (90 N, 5 N·m, as in the bench). Nothing is welded, no friction is changed, the part is not prescribed a trajectory, and no teleport is used.
4. Segments: approach 1.15 s (open fingers, pregrasp to grasp pose); close 0.52 s (open to library `close` joints); confirm 0.22 s; closure reference set; lift 5 mm in 0.30 s; withdraw 0.865 m along world -x in 8.65 s (0.1 m/s, smoothstep, same speed as the existing bench); hold 7.0 s at the end pose. Grip evaluation runs from closure onward.
5. The part is free under gravity throughout. Pull is measured from the settled seat pose (before approach), so approach push-in counts against the pull.

## Pass rule (all of G1–G9 must hold; a trial that fails any gate fails)

- **G1 pull_ok:** part-origin displacement from the settled seat at the last logged sample (end of hold) ≥ 0.855 m (0.865 m with 10 mm slack).
- **G2 rear_clear:** maximum world-x of the part's vertices at end of hold < mouth_x − 10 mm. mouth_x = seat leading-face x − 6 mm, so the rear must have cleared the rack front.
- **G3 opposition:** thumb plus (index or middle) carries nonzero normal force in ≥ 90% of logged samples in the withdraw stage and in ≥ 90% in the hold stage.
- **G4 no_loss:** the `regrasp_bench` lost criterion (closure-referenced wrist-relative drift > 20 mm or > 0.2 rad) is never met after closure.
- **G5 hold_screen:** hold-referenced wrist-relative drift ≤ 5 mm and ≤ 3° at every logged sample of the 7 s hold. Closure-referenced maxima are reported but not gating, so both references are reported.
- **G6 no_palm_rack_floor:** no hand-to-rack, palm-to-part or part-to-floor contact flag at any step from approach through hold. Part-to-shelf contact is expected and allowed. A hand-rack contact during approach fails G6, as the rule "reject a scored attempt if it touches a part or rack" requires.
- **G7 full_hold:** the full 7 s hold is logged.
- **G8 finite:** no non-finite state.
- **G9 no_left:** left-hand contacts are zero. The model has no left-side body, so this is structurally absent and is recorded as such, not as a measured zero.

Pass = G1 ∧ … ∧ G9.

## Metrics (per trial, reported)

- **Withdraw at loss:** part pull and hand travel at the first lost sample, from the withdraw start. Also the loss time (seconds from trial start and from withdraw start) and loss stage. Loss = G4 first violation. Losses are recorded even when they occur after G1 is met.
- **Rotation about pinch axis:** (a) the signed component of the part's rotation vector since seat, projected on the library centroid pinch axis, at loss (degrees); (b) fraction of the rotation-vector change over the 200 ms before loss that lies along that axis.
- **Pinch-axis angle to gravity** = arccos(|u·ẑ|), so 0° is parallel to gravity and 90° is horizontal. Three axes: (i) library centroid axis, the thumb contact point to the centroid of the other digit contacts (primary, matches the H analysis); (ii) library squeeze axis, thumb normal minus the mean of the other normals (secondary, from the opposing normals); (iii) simulated centroid axis measured at the end of confirm from the live contacts (group 2 to groups 3+4). The static range for (i) is only about 66° to 88° across the 14 candidates, because the centroid axis is nearly along the part's length (x). This range is stated up front and limits what the correlation can show.
- **Digit forces:** per-digit peak normal force over the trial and at loss.
- **Opposition fraction** per stage (G3), and hold and closure drift (G4, G5).
- **Hand travel minus part pull** at loss.

## Statistics (descriptive; n = 28 trials, 14 candidates, 2 draws)

- Per-candidate pass count out of 2 and per-candidate outcome class.
- Spearman rank correlation across the 14 candidates between the mean pinch-axis tilt (each of i, ii, iii) and the mean withdraw distance at loss (or full pulls when none lost). Reported as descriptive only, n = 14.
- Three-digit versus two-digit: pass counts, medians of withdraw at loss, and a Fisher exact test shown only as a descriptive number.
- No inferential claim, no tuning, no holdout promotion from these numbers.

## Failure classes (reported separately, not merged into pass)

- A: approach-stage contact with rack or palm (pre-closure clearance under the observation stand-in).
- B: grip loss during closure, confirm or lift.
- C: loss during withdraw.
- D: loss during hold.
- E: pass on G1–G5 but G6 fails (non-grip contact).

## Reachability (only for candidates that pass)

- If no candidate passes, this check is N/A and is stated as such.
- Otherwise, reuse the planner's `motion.Pick` (the same code path as `reach_check.py`, from the commit in the private store) on the passing candidates with the CAD seat pose as the work-order estimate. Pulls 0.10, 0.20, 0.30 and 0.54 m (the planner's single-pull cap). No planner change.
- Note: `reach_check.py` reads `/home/r2r/nissan-dec-runs`, which is forbidden for this study. It is not used as-is.
- The docked stance is not stored in the gate2 records. If the planner needs a live dock state that these records do not provide, the reachability result is reported as N/A for dock stance, not inferred.

## Driver freeze and amendments

- The driver is frozen before the first trial by recording its sha256 in `results.json` (`driver_sha256`) and in this file (below).
- Driver bug fixes after the freeze require a committed amendment to this file, stating the bug, the fix and the hash change, before any re-run. All earlier records are kept, including failed and aborted trials. Nothing is deleted or backdated.
- The reviewer subagent review of the driver precedes the freeze. Its findings and the changes they caused are listed in the amendments section below, before freeze.

## Data handling

- Committed: this file, the results summary JSON (per-trial scalars, outcome gates, pass flags, per-trace SHA256 checksums; no part, contact, axis or trajectory coordinates), and the results report.
- Not committed: driver code, raw traces (`traces/*.npz`), and the run store.

## Seeds

- Dev seeds: **342** (draw 0) and **351** (draw 1). They were drawn with `numpy.random.default_rng(20261215).choice` over `range(1000)` minus the seeds recorded in `validation/gate2` (44, 113, 811, 932, 1205). A search of `validation/gate2` (JSON and markdown) finds no seed use of 342 or 351. The only match for 351 is the value 0.351 in `diagnosis.json`, which is a pull, not a seed.
- Seeds are not reused for validation or for any other study.

## Driver freeze

- Driver sha256 (frozen): `9c1da696a11026c1fdd485d818bb67edea9c1fc23935da8784815780e12bde72` (`lib_trial.py`, private store).
- Reviewer review (Opus, read-only) was run before the freeze. Confirmed bugs and fixes applied before the freeze:
  1. The final stage was never flushed, so hold-stage rack, palm and floor flags never reached G6. Fixed: `tr.flush()` before scoring.
  2. The finite gate (G8) could not fail, since MuJoCo resets state on a bad step. Fixed: G8 now reads `mjWARN_BADQACC`, `BADQVEL` and `BADQPOS` after each segment.
  3. `hand_travel_end_m` was about zero by construction, and `hand_travel_m` had the wrong sign. Fixed: both now use the withdraw-start hand x. These are metrics only.
  4. G4 ignored the Trace 5-step `lost` flag. Fixed: `no_loss` also fails on `'lost'` in flags.
  5. Hold drift is now the max of the 10-step log and the Trace 5-step sample.
  6. Gravity tilt for the library axes is now computed in the world frame (`R_seat @ u`). The earlier version used part-frame z, which is off by about 2° because the seat is rolled.
- Reviewer findings accepted as study characteristics, not changed:
  - `hold_screen` checks hold-referenced drift only, as pre-registered. Closure-referenced drift is reported (G5 note). A grip that slips 15 mm during withdraw and then holds still passes G5 by this rule. Closure drift is reported so this can be seen per trial.
  - Noise RNG is `default_rng([seed, candidate_index])`, so candidates do not share noise for the same seed. This is stated, not paired.
  - The observation stand-in can produce approach-stage rack contact under the ±3 mm/±1° draw. That is counted under failure class A, and G6 fails it, as the rule requires.
  - `full_hold` and `no_left` are structurally satisfied in this model. They are recorded, not treated as evidence.
  - Opening penetration at the library open pose (up to -2 mm for three candidates) is recorded as `open_pose_min_hand_part_dist_mm`. It is not a gate.
- Reviewer findings deferred (noted): the pull and rear-clear gates can read True while the part is on the floor. The final pass still ANDs all gates, and those two gates are never reported alone.

## Amendments

- A0 (pre-freeze, before any trial): driver fixes listed under "Driver freeze". These are not amendments to a result, since no trial had run.
- Any driver change after this freeze requires a committed amendment here before a re-run, with the new sha256.

## A1: replay with per-stage flags (after run1, same driver)

- Reason: run1 stored only combined flags, so the failure classes A–E could not be assigned. The replay used the same driver (sha256 unchanged, `9c1da696…`) with a wrapper that saves `tr.history` per trial.
- Result: all 28 scalars (pull, passed, loss, flags, hold drift, digit peaks) matched run1 exactly, and stderr was empty. The replay traces replace run1's traces in the summary checksums.
- No pre-registered gate, rule or seed changed. The replay is the same trials, not new ones.
