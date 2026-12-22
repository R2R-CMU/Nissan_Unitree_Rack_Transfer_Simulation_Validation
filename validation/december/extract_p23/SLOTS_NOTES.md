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
