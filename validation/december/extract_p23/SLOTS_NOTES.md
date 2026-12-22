# Part2 shelf extraction: coverage survey at the row-2 slots S08 to S12 (development; gate pending)

Pre-registered 2026-12-22 04:34 EST (heading from `date`), before any engine run for S09 to S12. Base code: 29567059 (frozen copy of the committed tree, trimstack identical to ac02a04e, checked by `git diff`). No code change in this section. Simulation only. Development evidence; the result is "development; gate pending".

## 1. Question

Does the S07 shelf extraction pipeline (NOTES 52 to 54), run unchanged apart from the slot, also work at the other openings of row 2: S09, S10, S11 and S12? S08 is the registered reference (4 of 5 counted, NOTES 54.7).

## 2. Method, unchanged from S08

- Command: the S08 engine command of NOTES 54.7 (`--stock --solver stick --shelf-regrasp <bank> --stroke1-set <set> --regrasp-recentre refused --release2-relax --regrasp-squeeze 0.04 --regrasp-recentre-again --lateral-walls`), with `--slot` changed. No `--contact-log` (its stage filter covers only the approach and grasp stages, not the shelf stroke, release or regrasp stages; per-link contact times are therefore not available for this path).
- Regrasp bank: `grasp_bank` with `part2 <SLOT> --d1 0.36 --region=-0.028,0.0`.
- Stroke-1 set: four `grasp_slot sample` calls with the recorded S08 programme strings (`--rack-min 0`), two parity shards of the pooled candidates (even pool index to shard 0, odd to shard 1; this split is a script step outside the CLI, checked by reproducing the S08 shard files byte for byte), `grasp_slot build` with seeds 500 and 501 (`--rack-min 0.003 --iters 1500 --restarts 2 --cap 40`), then `grasp_slot admit --source <part2 library> --source shard0 --source shard1 --rack-min 0.003 --grip --release`. The part2 library is the same file as the S08 record (sha256 a9e5215d...).
- Control: the whole chain was rerun at S08 first. The bank reproduces the registered S08 bank (8 of 8 candidates, IDs and transforms identical). The admitted set reproduces the registered S08 set (`part2-s139-108590-k-c80`, one candidate).
- Launch gate and rerun rule: as NOTES 54.6 (two `free -g` readings of at least 20 GB available 5 s apart; 1-minute load under 50; at most two `trimstack.engine`, `insert_bench` or `run_pinned` processes). Rerun only for `Sensor process timed out` in stderr (infrastructure): the folder is kept and the seed is rerun once as `<id>-r1`. No other rerun.
- Seeds: fresh only. Scan of all stores and job folders (read only) on 2026-12-22 04:33: seeds 570 to 610 and 616 to 640 do not appear in any config or record; 611 to 615 and 641 to 645 are reserved and excluded. Each launch is preceded by a re-scan.
- Run store: new, from `mktemp -d` under the dev-store prefix. Run ids `shelf-<slot-lower>-cov-<seed>`, with the slot in lower case.
- Mounting error: none. The runs record no sensor flags (`sensor_error`, `sensor_extrinsic`, `sensor_noise` unset); the head-camera mounting error exists only as an opt-in evaluator flag. Every result below carries this statement.

## 3. Counting rule and criteria (as S08, criteria unchanged)

- A run is counted only if it completed (an `audit.json` exists).
- Success (counted): `clear_and_held` true, `left_contact_steps` = 0 and `right_only_clean` true. The stop text of a successful run is the engine's "Grip and full clearance need independent confirmation"; failures carry their stage in the stop text.
- Failure stage and time: the stop text and `sim_seconds`.
- A left-arm contact rejects the trial (counted as not success, reported separately).
- Infrastructure reruns: as in section 2; the first folder is kept and reported.
- Seed 569 at S08 is the reference failure, not re-run.

## 4. Per-run fields (extraction script, numbers and labels only)

Outcome; stop text and stage; sim time; withdrawal distance (`withdraw_mm`); in-hand shift (`peak_lift_mm`, `grip_drift_mm`); load (`peak_control_nm`); first estimate error against truth (evaluation only: the vision estimate in `observation.json` against the truth phase row at the same frame, translation in mm and rotation in degrees); fixture hits and contact link names; left-arm steps; end state. Truth is used only for the estimate error column.

The extraction script was validated on the registered S08 store: it reproduces the S08 outcomes (563, 565 to 568 success; 569 `stroke 1: opposed finger load lost` at 7.332 s; 569 first estimate (-3.5, +2.3, +4.0) mm and 3.7 degrees, as in NOTES 54.7).

## 5. Preflight per slot (no physics; bench stages only)

Preflight go/no-go (registered before S09 was launched): PASS if the regrasp bank is non-empty AND at least one stroke-1 candidate is admitted.

| Slot | Bank candidates (ik pass / admitted) | Stroke-1 sample candidates | Build candidates (shard 0 / shard 1) | Admitted | Result |
|---|---|---|---|---|---|
| S08 (control) | 8 / 8 (28 variants) | 44 | 16 / 12 | 1 (`part2-s139-108590-k-c80`) | control, reproduces the record |
| S09 | 8 / 8 (28 variants) | 44 | 16 / 12 | 1 (`part2-s139-108590-k-c80`) | PASS |
| S10 | pending | | | | |
| S11 | pending | | | | |
| S12 | pending | | | | |

Notes on the preflight numbers:
- The bench output is identical at S08 and S09 (bank candidates and transforms, sample candidate lists, reasons, admitted set). This is by construction: the bench places the rack relative to the slot (NOTES 52a). The bench is therefore not evidence about slot geometry; the engine run is the test.
- The stroke-1 library is thin: one admitted grasp per slot. Every slot run uses that one candidate. A single-candidate stroke-1 set is a stated limit of the whole survey.
- Rejection reasons (draw-level counts, sample files A to D, same at S08 and S09): fixture contact dominates (about 9.3 x 10^4 to 1.9 x 10^5 draws per cell), then open-contact, self-crossing, closing-on-rack, blocked-approach, joint-limit, rack-below-admission, one-sided and oblique. Per-candidate reasons for the admitted set are in the build files.
- Geometry (scene file, slot-centred): row-2 dividers (z 1.154) are 0.0705 m from each slot centre. S08 to S11 have a divider on each side. S07 and S12 have a cheek on the outer side (cheek at y 1.023 or 0.177) with an end post beyond it (y 1.038 or 0.162). The dock base for each slot is at the slot centre plus 0.224 m in y (the same offset at every slot, from the layout), so the reach and the robot-to-rack relation are the same for all slots, and only the rack structure around the slot differs.
- Stance: the regrasp stance constants come from the S07 search and are not slot-parameterised. No planner-only stance check is claimed at S09 to S12 (the stance probe failed its S07 control, NOTES 50i). The engine run is the only test of the stance.

## 6. Runs

Plan: one run per slot first (S09, S10, S11, S12), then two more per slot that completed, at most 12 runs. Seeds are assigned in advance:

| Slot | Seed 1 | Seed 2 | Seed 3 |
|---|---|---|---|
| S09 | 570 | 571 | 572 |
| S10 | 573 | 574 | 575 |
| S11 | 576 | 577 | 578 |
| S12 | 579 | 580 | 581 |

"Completed" means an audit exists for the run (a scored outcome), not success.

Run log (filled as they finish; no result is read before its run):
- Setup attempt 1, S09 seed 570 (not a trial): launched 04:34 EST. Died before physics: the stroke-1 set path was relative and resolved against the frozen code folder (`FileNotFoundError`). No run folder was created beyond the error files, which are kept.
- Setup attempt 2, S09 seed 570 (not a trial): launched 04:35 EST with absolute paths. Died before physics: the run store had no `libraries/` folder (the engine reads the part libraries from the store, as the registered S08 store has them). Error files kept.
- Run S09 seed 570 (first counted run; launched 04:35:43 EST, finished 04:40:28 EST, rc 0, no infrastructure kill). Setup attempt 3 (the store and inputs of this run): new store with the three part libraries copied from the registered S08 store (sha256 checked: part1 9c81dcd3..., part2 a9e5215d..., part3 aea5952a...; the same as the S08 record), absolute input paths checked before launch, same command and flags. Result: counted success (clear and held; left-arm steps 0; right-only clean). Stop text: 'Grip and full clearance need independent confirmation'. Sim time 57.596 s; withdraw 867.7 mm; peak lift 4.46 mm; grip drift 1.50 mm; peak control 37.6 N m (as recorded); fixture hits 0; first estimate error (truth, evaluation only) (+0.8, +6.6, +0.1) mm, 6.6 mm norm and 0.46 degrees. Contact links recorded by the audit (any time in the run, not per step): right-hand fingers, right_shoulder_roll_link and right_wrist_yaw_link (robot body with the part; the per-step times are not available, see section 2). Per-slot digests for this run: bank 9c2e7fb9..., set bd7f6816... (the slot field is inside each file, so the S08 digests 249a00c5... and f23d5709... do not apply; the S08 record used the same convention). Setup attempts 1 and 2 do not count against the 12 runs and are reported here.

Preflight amendment (2026-12-22 04:37 EST, before any S10 to S12 engine run):
- Coordinator check: the regrasp bank and samples A to D are byte-identical for S08, S09 and S10 after the slot name is replaced.
- Build shard 0 is identical to S08 apart from the top-level `slot` and `bench_reports` fields (the 16 candidates equal).
- Build shard 1 has the same 12 candidate IDs in the same order, but two candidates differ in `sort_score` only (`part2-s139-28150-k-c80`: 6.568621 at S08 and 6.568721 at S09; `part2-s138-7275-k-c80`: 5.712491 and 5.713491). Neither is the admitted candidate.
- The admitted set and its measured values are identical (42 measured values, maximum absolute difference 0).
- Decision: the content is not byte-identical, so the chains are kept, as the rule says. The difference is in a ranking score of two non-admitted candidates and does not change the admission or the single admitted grasp. The S10 to S12 chains therefore continue.

Run S10 seed 573 (launched 04:41:02 EST, finished 04:44:41 EST, rc 0, no infrastructure kill): counted success (clear and held; left-arm steps 0; right-only clean). Stop text as S09. Sim time 54.001 s; withdraw 876.7 mm; peak lift 4.94 mm; grip drift 0.33 mm; fixture hits 0; first estimate error (+4.3, -2.8, +1.2) mm, 0.04 degrees (truth, evaluation only). Per-slot digests: bank c6138aca..., set 7e25690f.... Note: peak control is 37.638 in both S09 570 and S10 573 (the same joint, index 1, at the same sim step in the S09 bus; the value was not traced further). Audit contact links for this run do not include the right shoulder link.

Preflight S10 (chain finished): bank 8 candidates, admitted 1 (`part2-s139-108590-k-c80`), the same as S09. S10 passes the go/no-go.

Lead decision (recorded before the S11 and S12 runs; time from `date` at writing): the S12 preflight chain is NOT run. The S12 bank and stroke-1 set are the S09 files with only the slot field changed (`slot` "S09" to "S12"), checked against the S10 files (the S10 chain output, which equals S09 apart from the slot and its recorded command line: the bank provenance `argv` and `slot`, and identical measured values and order in the admitted file). The S12 engine digests are recorded per run, as in section 6. This derivation is a stated deviation from the chain rule and applies to S12 only. The S11 chain finishes and S11 uses its own outputs.

Reason: the only difference between S08, S09 and S10 preflight outputs is the ranking score of two non-admitted candidates in the fourth decimal, which does not affect the admitted set or the bank.

Scope of the S12 bench: the bench places the rack relative to the slot, so the bench results do not represent S12's real neighbour structure (outer cheek at y 0.177 and end post at y 0.162, against an interior divider on the other side). The engine run is the only test of S12 clearance.

Run S09 seed 571 (completed; counted failure; launched 04:56:41, finished 04:56:48 EST, rc 0): stop at 0.651 s, stage observation: "observability refused: half-surface fits disagree" (vision confidence 0.86). No grasp was attempted, so there is no withdrawal, lift or first-estimate value (vision produced no estimate). Part on the rack at the end. Left-arm steps 0. Digests matched (bank 9c2e7fb9..., set bd7f6816...). Cause: not shown; the refusal is the perception check itself. This is the first counted failure of the survey at S09 and is reported as such.

Run S12 seed 579 (completed; counted failure; launched 04:54:51, finished 04:56:36 EST, rc 0): stop at 22.804 s, stage observe 2 (the pulled-part estimate): "pulled-part estimate refused: lateral: walls disagree (re-looks used)". The lateral wall fit found 5 walls with a spread of 6.6 mm (limit 3 mm) at both re-looks; the margin was 38.8 mm, and the wall offset was 31.4 mm. Withdrawal 204.9 mm; peak lift 4.56 mm; peak control 37.94 (as recorded); fixture hits 0; left-arm steps 0; right-only clean; part on the rack at the end. The first estimate (before the stroke) was (+3.7, +1.5, +0.3) mm, 0.61 degrees, against truth. No pulled estimate was produced, so there is no estimate-to-truth value at observe 2 to compare. Shown: the walls disagree at spread 6.6 mm. Suspected (not shown): one of the five walls, probably the outer cheek on the end-post side, is inconsistent with the wall model that was calibrated on S07 and tested on S08 (NOTES 54.4 and 54.7); this was not checked wall by wall in this section.

Run S11 seed 576 (completed; counted failure; launched 04:55:51, finished 04:57:36 EST, rc 0): stop at 23.305 s, stage observe 2 (pulled-part estimate): "pulled-part estimate refused: lateral: walls disagree (re-looks used)". Lateral fit: 4 walls, spread 5.9 mm, period margin 12.0 mm (the limit is 30 mm, so this margin is thin), face term 0.0 (against -3 mm in the S12 run; the side term is not the same as at S12). Withdrawal 203.1 mm; peak lift 3.6 mm; peak control 37.95 (as recorded); fixture hits 0; left-arm steps 0; part on the rack at the end. First estimate error (+0.2, -0.5, +0.9) mm, 0.84 degrees. No pulled estimate was produced at observe 2. Shown: the walls disagree at a 5.9 mm spread with a 12 mm margin. Suspected, not shown: the lateral measurement's wall set and face term at row 2 differ from the S07 calibration; not examined wall by wall here.

Observation across S09 to S12 so far (counted runs only): the same stage refusal (lateral walls) occurred at S11 and S12; S09 and S10 have a success (S10) and a vision refusal (S09). The lateral walls step is the common point of the two failures; it was calibrated on S07 and tested on S08 (NOTES 54.4 and 54.7), so its transfer to S11 and S12 is not established.

Results added after the lead's 05:0x instruction (numbers in SLOTS_RESULTS.csv):
- S09 572: counted success (clear and held, left-arm 0, right-only clean). Sim 54.1 s, withdraw 859.3 mm, lift 3.7 mm, drift 1.8 mm, first estimate error (+1.4, +3.6, +1.3) mm, 0.88 deg.
- S10 574: counted success. Sim 54.1 s, withdraw 869.1 mm, lift 3.3 mm, drift 1.4 mm, first estimate error (+1.9, -1.3, +0.6) mm, 0.69 deg.
- S10 575: counted success (clear and held, left-arm 0, right-only clean). Sim 57.5 s, withdraw 870.2 mm, lift 4.6 mm, drift 1.5 mm, first estimate error (+4.9, +5.8, +0.7) mm, 1.02 deg.

Tally (8 counted runs, final for this pass): S09 3 runs (2 success; 1 failure at observation, 571); S10 3 runs (3 success); S11 1 failure (576, lateral walls at observe 2); S12 1 failure (579, lateral walls at observe 2). Seeds 577, 578, 580 and 581 are unused and paused, per the lead's instruction. Clopper-Pearson not computed: the slots are not pooled in the registration, and the count is too small to state a rate.

S09 571, from the image (vision, observation at 0.65 s): the observability check refused with split_mm 9.89 against OBS_SPLIT_MM = 8.0 (the refusal is 1.9 mm over the limit). The other checks passed: confidence 0.861 (threshold 0.45), side and top errors 0, support error 0.04 mm, sigma_y 0.35 mm (threshold in the code). The successful S09 570 run has split 1.07 mm and S10 573 has 6.31 mm, so 571 is clearly above the other successes but not by a large margin. No pose was published (the refused fit writes no estimated pose), so there is no estimate-to-truth error for 571. The check was not changed.

Wall-by-wall diagnosis of S11 576 and S12 579, and the control replays (S08, S09, S10): NOT DONE. Reason: the recapture files hold only RGB and depth. To replay the wall fit the policy's camera pose at each observe-2 frame must be rebuilt from its joint estimates (encoder layout in the bus file) and nominal state after the stance and IMU integration. That reconstruction is not written, and no fix was implemented or replayed. The per-wall offsets are not logged by the engine (only the median w, spread, walls, margin).

## 7. Scope and limits

- Development; gate pending. No rate claim beyond the counts. Clopper-Pearson intervals only for pooled counts, and only if slots are pooled, which is stated when it is done.
- A single admitted grasp per slot; the result is for this one grasp.
- No head-camera mounting error in any run.
- Store names are not written in this file; runs are referred to by role.

## 55. Wall-fit diagnosis at S11 and S12 (576, 579) and the visible-face fit: pre-registration of the replay and the runs (development; gate pending; not held-out)

Heading time from `date` at writing: 2026-12-22 05:21 EST. Base commit 56ee8f2c. Simulation only. Development evidence: the S11 576 and S12 579 runs are development data for this fix and are not counted as tests.

**55.0 Prior sight (before this heading, offline).** The lead's diagnosis was taken as the starting point (see the brief of this task). The lead's offline patch (scratch script, not committed) was read, not used. Before this heading the agent (i) rebuilt the observe-2 wall fit of 576 and 579 from the recorded frames with the committed fit (56ee8f2c, loaded from its git blob), to check the control; (ii) ran the new option on synthetic renders (unit tests and a probe of false surfaces). Result of (i): 579 frames match the recorded fit to 0.04 mm in w (5 walls, spread 6.6 mm, margin 38.8 mm, w 31.4 mm), 576 frames 2 and 3 match exactly (4 walls in the record, 5.9 mm), and 576 frame 1 (23.302 s) differs (replay: 5 walls, 6.5 mm, w 63.0 mm; record: 4 walls, 5.9 mm, w 58.6 mm). The frame-1 difference is not explained and is reported here; it does not change any refusal (both refuse). The true base errors at observe 2 are +15.25 mm (576) and -11.4 mm (579), as the lead stated.

**55.1 Method as implemented (dev flag `lateral_visible_face`, default off, needs `lateral_walls`).** The predicted visible face of each wall is wall + offset + s * (t/2 + RESID_M), with s = +1 when the camera is on the +y side of that face, else -1, and t the model plate thickness of that wall (per wall, not the median). The offset search, the per-wall peak window and the per-wall face term use this face. The separate RESID_M subtraction is not applied: e = median of the per-wall residuals. With the option off the function is the legacy computation (unchanged code path; the 56ee8f2c result is reproduced by the control). The recorded `lateral walls` event carries `fit` ('legacy' or 'visible_face'); the run's shelf info carries `lateral_visible_face`. Limits (60 and 30 mm, 3 mm spread, 2 walls) are unchanged.

**55.2 Pre-registered acceptance of the replay (fixed before the replay of the new code).**
- Population: every recapture image of S07 to S12 whose state label is `observe 2` or `observe 3` (859 images: S07 820, S08 21, S09 5, S10 7, S11 3, S12 3). Excluded and reported: 12 images with no state label and 5 images in runs with no stage record (their policy nominal cannot be rebuilt).
- Clean replay of every image with both fits (legacy, and visible-face). Depth-noise draws: 20 per image for S11 and S12 (nominal sensor model: floor 0.6 mm, disparity 0.08 px, baseline 0.07 m, seeds 1 to 20); 5 per image for S07 to S10.
- Truth (scoring only): e_true = nominal y minus the truth base y at the image (the same quantity the fit estimates; guessed minus true).
- An accepted image is CORRECT if |e - e_true| <= 2.0 mm. An accepted image outside 2.0 mm is ACCEPTED-WRONG. Any accepted-wrong draw of the visible-face fit is a FAIL of the replay, and blocks all engine runs of this section until diagnosed.
- Old estimates: for every image the legacy fit accepts, the visible-face estimate must not move by more than 1.0 mm (|e_new - e_old| <= 1.0 mm). A larger move is reported with its explanation; it is a FAIL unless explained in this section.
- Refusals are counted and reported by reason. A refusal is not a fail by itself. For S11 and S12 the pass criterion is: at least 18 of 20 draws accepted per image, and no accepted-wrong draw.
- PASS: no accepted-wrong draw (any slot) and no unexplained move over 1 mm, and the S11/S12 acceptance criterion above. FAIL otherwise. A FAIL blocks the six engine runs of 55.4.
- Reporting: accepted/refused counts per slot and per state; error against truth per image (clean), median and maximum over the noise draws; the legacy numbers beside them.

**55.3 Questions the diagnosis must answer (after the replay, labelled as such).**
- The 43 mm surface: back-projected points of the false peak at S11 576 and S12 579 (their y, x, z extents), compared with the part at the neighbouring slot centres; and why it does not bite at S09 and S10 (both accepted in the record).
- The 1.91 mm residual: the fit's bias on a noise-free synthetic render at the real viewing geometry, to separate processing from geometry; and the rack model (the plates `rack_walls` reads) against the simulator geometry, without reading any simulator truth into the policy. If the 1.91 mm has no derivation from the model or the depth processing, it stays an empirical signed stand-off, and this is said.

**55.4 Engine runs (registered before any launch; the code commit is frozen first).** Command as S10/S11 (`--stock --solver stick --shelf-regrasp <bank> --stroke1-set <set> --regrasp-recentre refused --release2-relax --regrasp-squeeze 0.04 --regrasp-recentre-again --lateral-walls`) plus `--lateral-visible-face`, slot as the run. Banks and admitted grasp as the survey (S11: the S11 preflight files; S12: the S12x files, the derivation of NOTES-section 6). Seeds: S11 577 and 578; S12 580 and 581; regression S09 582 and S10 583. Order: S11 577, S11 578, S12 580, S12 581, S09 582, S10 583, with a stop after each slot's first run if it fails for a new reason (then the second run is still run, and the work stops to diagnose). Seeds 576 and 579 are development data and are not counted as tests. Store: new `mktemp -d` per run with the three part libraries copied; no pre-created run folder. Launch gate as before (two free readings of at least 20 GB, 5 s apart; at most 2 sim processes; 1-minute load under 50). Rerun only for `Sensor process timed out`, as before.

**55.0a Amendment before the replay results (heading time 2026-12-22 05:30 EST, from `date` at writing).**
1. A first replay of the same registered code was started and stopped by the agent after about 100 of about 330 runs had been written, before any result was read (only line counts were checked). Its partial output is kept in scratch and not used. The replay was started again from the start, on the same code, under 55.2.
2. Review (read-only reviewer, Opus) found a possible false lock in the visible-face mode: when walls drop out of the window on one side, the fit can skip them and pass the spread check at a wrong offset. The agent tried a rule that refuses when a model wall has no peak. That rule was wrong and was reverted before any result: in a clean synthetic between-walls frame only 4 of 7 model walls are visible, so requiring all walls refuses good fits. The reviewer's exact scenario (more +y false planes than true faces) was not reproduced; a symmetric false surface at 43 mm at a -11.4 mm error is accepted at the correct error (-11.4 mm). The lock case therefore stays OPEN. It is measured by 55.2 (accepted-wrong on real frames is a FAIL), not assumed closed.
3. The one-sided limit (a constant stand-off is not separable from a lateral error, and a 43 mm false surface is refused only by the period margin) stays as stated in 55.1 and in the unit tests. The first correction has no size limit (as the legacy fit); this is a stated limit, not a change of limit.
4. The control note in 55.0: the 576 frame at 23.302 s is not explained; the S11 and S12 refusals do not depend on it.

**55.5 Regression found by the lead's replay read, cause, change, and the registered replay that replaces 55.2 (heading about 05:40 EST, 2026-12-22, written before the replacement replay was read).**
1. Finding (partial replay of the 55.2 code, read by the lead and checked by the agent): the visible-face mode newly refuses S10 573 and S10 574 at 36.037 s (observe 3), which the legacy fit accepts (4 walls, 0.8 mm spread, error -0.43 and -0.51 mm against truth -0.40 and -0.49 mm). The cause is the wall model: `rack_walls` merges plates of one wall that differ in thickness and height. The outer cheeks are 7.5 mm thick only in the lower shelf bands (z 0.52 to 0.69 m, and 0.60 to 0.69 m); the group maximum (7.5 mm) and centre are taken from plates at other heights, so the predicted face is off by 1 to 2 mm.
2. Change (code, the commit under review): (a) the search and peak window use the median plate thickness of the rack, symmetric, plus RESID_M (median gives spreads of 1.9 to 2.5 mm on the four frames checked); (b) the final per-wall face is taken from the plates of that wall whose height range contains the median height of its observed points (`_visible_face`), outer face on the side of the camera plus RESID_M; plates are kept per wall in `rack_walls` (`plates`). When no plate band is available the symmetric median is used. No wall is dropped; the limit (3 mm spread) is unchanged.
3. Check on the four frames (S10 573, S10 574, S11 576, S12 579): accepted, spread 2.3, 2.3, 2.0, 1.7 mm, error -0.43, -0.51, +15.21, -11.43 mm against truth -0.40, -0.49, +15.25, -11.40 mm. This is a check on frames the agent chose after seeing the regression, so it is labelled as such; the replay below is the test.
4. Replacement registered replay (the 55.2 criteria apply, with these changes): population as in 55.2; clean replay of every image of S07 to S12 with the legacy fit and the visible-face fit; depth-noise draws, 20 per image, for S09, S10, S11 and S12, observe 2 and observe 3 (S07 and S08 clean only). Two added criteria: (i) NO NEW REFUSAL: any image the legacy fit accepts that the visible-face fit refuses is a FAIL, whatever the slot; (ii) no accepted-wrong draw (2.0 mm) anywhere. The 1.0 mm old-estimate rule and the S11/S12 18-of-20 rule stay. FAIL blocks the engine runs.
5. The partial 55.2 replay is aborted (its output is kept in scratch and is not used for the result). The lock case from 55.0a remains open and is measured by criterion (ii).

**55.6 Replay result under 55.5 (registered replay on the committed code; development; no gate claim).** Replay output in scratch (not committed): 854 images replayed (859 labelled observe 2/3 images less 5 image-level errors: 3 runs without a complete file set, 3 smoke runs without a stance record; 12 unlabelled images skipped). Old fit = legacy computation (option off); new = visible-face.
- Criteria: NEW REFUSALS (old accepts, visible refuses), clean and noise draws: 0. ACCEPTED-WRONG (more than 2 mm from truth), clean and noise draws: 0. OLD-ESTIMATE MOVES above 1 mm, both accepted: 0. S11 and S12 noise draws accepted: 60 of 60 each (20 per image, 3 images each). S09 and S10 noise draws: 100 of 100 each (5 images per slot, 20 draws per image). Result: PASS on the registered criteria.
- Per slot, visible-face error against truth (clean, accepted images): S07 n 811, mean -0.08 mm, max 1.08 mm; S08 n 21, max 0.06 mm; S09 n 5, max 0.04 mm; S10 n 5, max 0.03 mm; S11 n 3, max 0.04 mm; S12 n 3, max 0.03 mm. Legacy on the same images: S07 max 0.99 mm; S08 0.05; S09 0.07; S10 0.04; S11 and S12 refused (all 6 observe-2 images, as recorded).
- S11 576 (23.302 to 23.304 s, observe 2): truth +15.25 mm, visible-face fit +15.21 mm, noise median error -0.06 mm (max 0.07 mm); spread 2.0 mm, 6 walls. S12 579 (22.802 to 22.804 s): truth -11.40 mm, visible-face fit -11.43 mm, noise median error +0.16 mm (max 0.17 mm); spread 1.7 mm, 7 walls. Both were refused by the legacy fit.
- S10 573 and 574 at 36.037 s (observe 3): accepted, spread 2.3 mm (legacy 0.8 mm; the spread is a different residual: the new per-wall faces are not the merged-maximum faces), errors -0.43 and -0.51 mm against truth -0.40 and -0.49 mm. The spread margin is therefore smaller at these frames (2.3 against 3 mm); this is reported, not hidden.

**55.7 Open items, stated as open (not closed by this section).**
1. The missing-wall false lock (55.0a): a wall outside the view is skipped, so a lock on a subset of walls can pass. A synthetic case was reproduced by the reviewer (camera y 0.81, false planes 20 mm from the -y walls: both modes accept a 15.1 mm error with 2 walls and zero spread). The replay found no such accepted-wrong frame in the recorded population (criterion ii). A per-side visibility rule was proposed by the reviewer (ray assignment to the nearest predicted face on each side; test the nearest wall per side). Not implemented here: it would be a new rule that has to be replayed, and it is not part of the registered change.
2. Per-point plate choice: the plate is chosen from the median height of a wall's points, not per point. The reviewer's mixed-height case (a cheek seen across z 0.69 m) gives about 1.5 mm error, within the spread limit. Gap fallback: between shelf bands the thickest plate is used (about 1.5 mm off). Both are known, not corrected.
3. The 1.91 mm stand-off (task 1): not derived. The plates of the dividers are 6.00 mm full thickness (the model), so the half thickness is 3.00 mm; the remaining 1.91 mm is the empirical stand-off that makes the visible-face errors unbiased on the recorded frames (mean -0.03 to -0.08 mm per slot, 55.6). Its origin (visual mesh against the collision plate, or depth processing) was not checked in this pass. It stays an empirical signed stand-off, as calibrated in NOTES 54.
4. The 43 mm false surface: not back-projected in this pass. Its identity is NOT confirmed here. The synthetic case (a constant false plane at 43 mm) is refused by the period guard on one side, and rejected by the sign on both sides; the real S11/S12 surface is not identified.
5. The one-sided view: a constant stand-off cannot be separated from a lateral error (unit test); the first correction has no size limit (as the legacy fit).

**55.8 Engine runs with the visible-face option (commit b25e9aae, frozen export; registered in 55.4; development; gate pending; no change between runs).** Command as 55.4 (run_slot with `--lateral-visible-face`), run ids `shelf-<slot>-v3-cov-<seed>`, fresh store per run with the three part libraries (sha256 checked: part1 9c81dcd3, part2 a9e5215d, part3 aea5952a). Seeds 577, 578, 580, 581, 582, 583 were unused before the runs (scan of all stores and configs). Launch gate checked by the runner (two free readings of at least 20 GB, load under 50, at most two sim processes). Two runs at a time, as the lead directed inside the gate. Infrastructure reruns: none.
- S11 577 (counted success): clear and held, left-arm steps 0, right-only clean; stop 'Grip and full clearance need independent confirmation'; sim 57.496 s; withdraw 869.05 mm; lift 4.51 mm; drift 1.35 mm; peak control 37.754; no fixture hits. Observe-2 fit accepted (7 walls, spread 2.05 mm, correction +5.89 mm). First estimate error (+1.44, +6.59, +0.05) mm, 0.55 deg.
- S12 580 (counted success): clear and held, left-arm 0, right-only clean; sim 58.096 s; withdraw 871.89 mm; lift 4.57; drift 1.50; no fixture hits. Observe 2 accepted (correction +6.72 mm). First estimate (+5.05, +5.67, +0.07) mm, 0.36 deg.
- S11 578 (counted success): sim 57.596 s; withdraw 871.51 mm; lift 4.60; drift 1.63; left-arm 0; right-only clean. First estimate (+3.15, +5.29, +0.48) mm, 0.36 deg.
- S12 581 (counted success): sim 58.003 s; withdraw 878.75 mm; lift 4.58; drift 0.40; left-arm 0; right-only clean. First estimate (+1.91, +6.86, +0.09) mm, 0.66 deg.
- S09 582 (regression, counted success): sim 58.003 s; withdraw 875.24 mm; lift 4.93; drift 0.23; left-arm 0; right-only clean. First estimate (+3.86, +2.04, +1.06) mm, 0.07 deg.
- S10 583 (regression, counted success): sim 57.496 s; withdraw 869.83 mm; lift 4.76; drift 1.41; left-arm 0; right-only clean. First estimate (+4.79, +0.52, +0.72) mm, 0.07 deg.
- Tally of the six registered runs: 6 counted, 6 successes, 0 failures. Development result; gate pending. The six runs are the only runs of this option; the seeds are not pooled with the survey (the survey's S11 and S12 seeds 576 and 579 are development data for this fix and are not counted). Wilson or Clopper-Pearson rates are not stated (6 runs, development).
- Open items of 55.7 apply to these runs unchanged (the missing-wall lock was not observed in these six runs; the replay criteria were met on the recorded frames).
- Not done in this pass: the 43 mm surface identification and the 1.91 mm origin (55.7, items 3 and 4).
