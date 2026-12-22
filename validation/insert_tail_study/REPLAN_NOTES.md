# Settle-and-replan and left-arm offset: pre-registration

Written 2026-12-22 06:30 EST (`date`), before any code change, unit test, offline computation or simulation run of this file. Development; diagnostic; bench, not a full mission; gate pending; no pass claimed. Follows NOTES 39bz (amendment 1) and 39by; it does not edit NOTES.md (owned by another agent). Scratch: the job scratch area (replan subfolder, created for this work).

## Reference (the record every comparison uses)

- Record: the reference store (role: 39bw run iii store), file planted-v3-bounds80-guard-lag037-b110-14-hold10-9312.json (seed 9312, 10 s hold, the 39bw run (iii) configuration; hand 4.3 s change median/p95 1.36/2.65 mm over starts 0 to 5.7 s; part 1.57/3.16 mm; no freeze; no clip; no cap).
- Command (copied from the 39bw run (iii) launch script, label and store changed):
  `TRIM_HOLD_RUN=<HOLD_RUN> TRIM_CANDIDATE_LIB=<HOLD_RUN>/library.json (HOLD_RUN = the seed 9312 hold-run library, role: hold library 9312) python -B -m trimstack.insert_bench --milestone --milestone-tilt --milestone-slow-raise --milestone-dense-assoc --mode insert --stand gate --warm-json validation/insert_tail_study/warm_start_settled_stand.json --base-comp --base-comp-bound-mm 110 --base-comp-bound-deg 14 --base-comp-guard --base-comp-every 10 --base-comp-lead-tau 0.037 --planted-base V3 --log-rack --policy-log --trace-part --trace-from "raise trim" --no-truth-plan --no-truth-source estimate --sonic-ref live --exec-base-dr 0.0054 --exec-base-ey 0.0176 --exec-base-yaw-deg -12.44 --raise-plan-ref --raise-hold-s 10 --seed 9312 --hold-run <HOLD_RUN> --label <label> --out <fresh run store>`
- Scorer: the lead's hold scorer (score_hold.py in the job sa folder; truth, evaluation only) plus the 39by window definition (hand 4.3 s change over starts 0 to 5.7 s in 50 ms steps). The same scorer is run on the reference and on every new run.
- Reference base table to be recomputed with the same scorer: base (pelvis) excursion at 1, 2, 4.3 and 10 s, and the 4.3 s base change from hold +0, +4 and +5 s.
- Planner wall time measured offline in 39bz: 14 to 28 s per full insertion plan call (plan39bzL logs). The bench is synchronous: during a planner call no physics step runs (the simulation is paused in wall-clock time, not in simulated time). This is stated in every record as `plan_wall_s` and `sim_paused_during_plan` (true).

## Labels and the stand-in

- Truth is used only for scoring and for the labelled stand-in for the absolute part pose (the in-hand wrist-to-part transform from the simulator, labelled `part_pose_standin` in the record). It never reaches a policy path, the planner input except through that labelled stand-in, the guard or the correction.
- The plan base at a replan is the raise plan reference (RAISE_PLAN_BASE_REF, the planner's own nominal base) PLUS the planted-foot change since the raise reference capture (policy side only: the planted pose now minus the planted pose at capture). It is labelled `plan_base_policy` and the truth base at the same instant is recorded only as evaluation.

## Item A: left-arm posture offset (flag --left-shoulder-pitch-offset RAD, default 0 = HEAD)

- Joint: left_shoulder_pitch_joint, resolved by name to its actuator index in the bench order (not by qpos index).
- Value for run 1 and run 2: +0.15 rad (the 39bz amendment 1 candidate; smallest total offset with the largest worst-case clearance among the 511 candidates that clear 15 mm at +4, +5 and +6 s).
- Timing (chosen before run): a ramp from 0 to the value over 2.0 s, starting at the first planned tick of the run (the stand segment, before the raise trim). Justification, stated before the run: the stand is the quietest stage (no raised mass, base change under 1 mm in the reference record before raise), so a slow joint motion there has the smallest balance disturbance; a ramp starting during or after the raise would add to the 45 mm base motion the raise already causes. The justification is checked after run 1 from the base table, not assumed.
- The offset is added to the planned command (and to the SONIC reference, as the planned posture is) for the whole run, through the same path as the correction offset.
- Left-arm record (new, per 10 ms tick): left arm joint positions (commanded and sensed) and the contact count of left-arm geoms against: the part, the rack, the right arm, and the robot body (pelvis, torso, hips, legs). Also the minimum geometric distance from the left hand and elbow to the part and to the rack when computed at the stage start. Any left-arm contact with the part, rack, right arm or body is a violation.
- Clearance check before run 1 (offline, reported before the run): the left-arm clearance over the reference posture from 0 to 10 s, with the offset, to the body, the right arm, the part and the rack (collision-compatible pairs, 15 mm criterion, as in 39bz amendment 1). A failure here stops run 1.

## Item B: settle-and-replan (flag --settle-replan HOLD_S, default off)

- Hold: HOLD_S = 4.5 s after the raise trim, with the correction on (the same hold command and the same reference as the raise hold), recorded as stage `settle hold`.
- Replan at the end of the settle hold (one reference capture): the planner is called (InsertPlanner, the bench's planner settings) with: the plan base = plan base policy (above); the encoder posture q_now (policy encoders for legs, waist and both arms, with the left arm at its measured offset posture); and the in-hand transform T from the labelled stand-in. The planned segments are: align at mouth, insert (and, in run 2, the stages allowed by item C).
- The base-comp reference is captured once at the replan (capture_pose at the replan instant, with the planted pose); the comp ramp is not reset (the factor stays at its value to keep the command continuous).
- Continuity at the switch: the first commanded posture of the new plan is the measured posture (planner start), so the switch step is bounded by the measured tracking error. Recorded: max joint change of the first command against the last hold command. Pass limit for this check: 0.05 rad, recorded, not used to refuse.
- Refusal: if the planner refuses (any Unreachable or ValueError), the bench keeps holding at the settle posture (refused_hold), the refusal reason is recorded, and no motion is added. A refusal is a result, not a crash.
- Guard: --base-comp-rehearsal (guard re-referenced to the planned hand, default off; from NOTES 39by) is ON for both runs in this file, so the guard measures departure from the PLANNED hand target and not from the hold-start pose.

## Item C: rehearsal without contact (run 2 only; decided offline after item A and B are coded)

- Choice rule, decided offline before run 2 (not after seeing run results): (a) the stand-off path is used if the planner accepts the settled plan with the insertion target shifted 40 mm away from the rack (plan frame, -x) with no joint-limit hit and no 0.15 rad cap hit over the planned insert stage, AND the planned hand-to-rack clearance is at least 40 mm for every planned waypoint up to end of insert. The stand-off path ends at the end of the insert stage and is held there: no set-down, no release, no retract, no part placement. (b) Otherwise the diagnostic path: the real planned path up to the END OF INSERT with the rack geoms made non-colliding in the simulator model (contype and conaffinity set to zero for rack geoms, in the run's model only), labelled `DIAGNOSTIC rack non-colliding: can never count as a placement`. In (b) the record forces placed = false and `rack_contact_counters_invalid = true` (contact counters are zero by construction), and the clearance to the real rack is computed offline afterwards from the recorded hand and part poses.
- Never set down or release without a shelf: neither path reaches set-down or release.
- Record per step (planned and actual hand pose): the planned hand pose per tick from forward kinematics of the planned posture, the actual wrist pose per tick, and the per-stage error split into depth (x, toward the rack), lateral (y) and height (z) with median, p95 and max.

## Run 1 (hold with the left-arm offset; the settling check)

- Label: planted-v3-lag037-b110-14-hold10-9312-leftoff015. Store: a new store made by mktemp in the dev store root (role: fresh run store; no pre-created run folder). Command = reference command with `--left-shoulder-pitch-offset 0.15` and the same label change. No settle replan, no rehearsal flags.
- Scored: hand and base at 1, 2, 4.3 and 10 s (excursion from the first tick); base change over 4.3 s from +0, +4 and +5 s; hand 4.3 s change median and p95 over starts 0 to 5.7 s; left-arm joint state and left-arm contacts; freeze, clip and cap counts; exit code.
- Stop rule (fixed now): run 1 FAILS and run 2 is NOT run if any of these hold: exit code not 0; any left-arm contact (part, rack, right arm or body); a guard freeze; any cap hit; a fall (pelvis height below 0.6 m for more than 0.1 s, or tilt over 20 deg); hand 4.3 s change p95 above 5.3 mm (twice the reference 2.65 mm); hand excursion at 10 s above 7.0 mm (twice the reference 3.5 mm); base excursion at 4.3 s from +4 s above 1.5 times the reference value from the same scorer.
- Run 1 is reported whatever its result; a failure is kept and not overwritten.

## Run 2 (settle-and-replan with the rehearsal path; seed 9312)

- Only if run 1 passes the stop rule and the offline checks of item C are written.
- Flags: run 1's flags + `--settle-replan 4.5 --base-comp-rehearsal --base-comp-standoff-mm 40` (if path (a)) or without the stand-off flag and with the DIAGNOSTIC flag (if path (b)); `--base-comp-bound-mm 110 --base-comp-bound-deg 14` (the bound margin of 39by is kept for a 40 mm stand-off: bound 110 mm covers 50 mm plus base drift).
- Label: replan-settle4p5-<a|b>-leftoff015-9312. Store: a new mktemp store (role: fresh run store).
- Scored per stage (align at mouth, insert): hand against the planned hand (median, p95, max; per axis depth x, lateral y, height z); clearance to the real rack per stage (offline, from the recorded poses); part slip; guard counts; cap hits; falls; left-arm contacts; planning wall time and continuity at the switch.
- Pass for run 2 (rehearsal, not a placement): exit 0; no fall; no guard freeze; no cap hit; no left-arm contact; hand p95 deviation from plan at insert at or below 5 mm on each axis; refusal reason recorded if any. A result that does not meet these is reported as not met. A placement is not claimed in any case.

## Tests and review (before any run)

- Flags off: the default path is bit-identical to HEAD (the same tick outputs over a fixed number of ticks, in the configurations already tested in 39by).
- Offset: ramp shape, target continuity at ramp end, the joint resolved by name, the offset present in the planned command and in the SONIC reference.
- Settle replan: the planner refusal leaves the hold running with no motion; the replan does not read truth except in the labelled stand-in; the first commanded posture equals the planned start; the capture happens once.
- Rehearsal: placed is never true in diagnostic mode; no set-down or release stage is planned in run 2.
- The reviewer subagent reviews the diff before commit; findings are fixed or recorded.

## Rules

No truth in any policy path; no seed 569; no head-camera calibration batch; no push; no welding, friction change or prescribed part motion; right arm only for the part; no hard-coded winning grasp; no rm; no git stash, amend, rebase; commits by BillyChern with the GIT_AUTHOR and GIT_COMMITTER variables set to BillyChern, no Co-Authored-By or Generated-with lines; path grep before each commit; launch gate before each run (two `free -g` readings 5 s apart with at least 20 GB available, at most 2 engine or insert_bench processes already running, 1-minute load below 50).

## Amendment 1 (written 2026-12-22 06:34 EST, after the offline clearance scan and before any run of this file)

Clearance scan window and time base. The item A check was written as "0 to 10 s". The reference record runs 18.6 s in total: the stand and the raise come first and the 10 s hold is the last 10 s (hold start at run time 8.6 s). The check was therefore run over the WHOLE reference record, run time 0 to 18.6 s, every 0.5 s (a stricter window). The ramp is keyed to run time (0 at the stand start, 1 after 2.0 s). Collision-compatible pairs only (the MuJoCo contype and conaffinity rule, as in 39bz amendment 1). Left arm = the hold template posture (labelled stand-in); legs, waist and right arm = the reference record's policy encoders; base = the record's truth (labelled proxy); pairs beyond 100 mm are reported as 100.

Result (scan script kept in the job scratch area, log clear_scan2.log):
- Offset ON (+0.15 rad, ramped): worst body clearance 27.0 mm, at run time 18.5 s (hold +9.9 s). Right arm, part and rack: above 100 mm (no pair within the cutoff). Criterion 15 mm: MET.
- Offset OFF: worst body clearance -17.9 mm, at run time 17.5 s (the left arm into the body with the reference waist and arm posture, consistent with 39bz amendment 1, which gave -16.5 mm at +6 s). The offset is therefore needed for the body clearance.
- At +4, +5 and +6 s (hold) the values agree with 39bz amendment 1 (ON 31.2 to 31.8 mm; OFF -14.7 to -16.5 mm).
- Limit of this check: it is geometric only (no balance response, no planner call). The planner acceptance of the left-arm posture in the run is tested by the run itself (the 39bz acceptance was for +4 to +6 s).

Decision: run 1 may start (item A clearance gate met). The timing and the balance justification are checked in run 1 by the base table, as already registered. No other item of this file is changed.

## Amendment 2 (written 2026-12-22 06:35 EST, after the code of items A to C and before any run of this file; from the lead)

1. New flag --settle-replan-dy METRES (default 0.0, |value| <= 0.03 m, needs --settle-replan). It shifts the replanned insertion target: the planner's opening centre line y_c (insert_plan.InsertPlanner, used for the insert target) is set to nominal plus dy. The opening bounds used by the clearance checks are not shifted. The record keeps y_c_nominal_m and y_c_used_m. In insert mode the existing plan_variant dy has no effect (it is used only in push mode), so the flag does not use it. Run 1 does not use this flag (run 1 is unaffected, as the lead instructed).
2. Run 2 value of dy: if the result of NOTES 39bz amendment 2 (the lateral analysis, offline) is recorded in NOTES.md before run 2 is launched, run 2 uses that value and this file is amended with the value before launch. If it is not there, run 2 uses dy = 0 and does not wait.
3. A cap hit in run 1 is reported with the guard and hand figures (guard freeze, hand 4.3 s change, hand excursion, base table), and is not judged alone.
4. The part-to-rack clearance of run 2 (the offline clearance to the real rack, per stage) is computed with the part pose RECORDED in the hand at each stage (the in-hand pose from the run record), not with the planner's assumed in-hand pose. The planner's assumed pose and the recorded pose differ by 8 to 11 mm in the 39bz analysis; that difference is unexplained and is reported, not resolved here.

## Amendment 3 (written 2026-12-22 06:38 EST, after the independent review of the items A to C diff and before any run of this file)

Review. The reviewer (Opus) reported no blocking finding for run 1 or for the default path (read review, no tick-by-tick comparison with HEAD was run). It reported blocking findings for run 2 (the settle replan). Fixed before this commit: CLI conflicts (--settle-replan now accepted with --planted-base and --raise-plan-ref); the grip stays closed in the settle hold; the refusal hold is a corrected stage; no free settle after the settle replan; the left offset is not added twice after the replan (the planner input keeps it, the returned postures do not); the planned-hand log cannot read a missing plan base on refusal; the replan plan base uses the planted pose at the RAISE start (not the settle start).

Open (run 2 NOT launched; run 2 needs these fixed and reviewed again): (3) continuity at the switch: the correction is zeroed by the new capture and align at mouth is not a correction stage, so the switch is discontinuous (reviewer estimate about 0.096 rad for the waist at the settled pose); (7) the rack diagnostic (non-colliding rack geoms) drops the other parts, which are free bodies on the rack; it must disable only the pairs with the held part and robot. Also open: the lateral offset (--settle-replan-dy) is implemented as the planner opening centre line y_c; it is untested in a run.

Run 2 therefore is not launched by this file. Run 1 is registered as before (the item A path has no open reviewer finding).

## Amendment 4 (written 2026-12-22 06:46 EST, after run 1 and before any code change or run of this amendment; development; diagnostic; gate not met; no pass claimed)

Trigger: the lead verified run 1 and stopped run 2 (correct). The coordinator's base metric is the maximum excursion from the window start over the 4.3 s window (run 1: 28.0 mm at +4 s; references 5.9 / 14.7 / 6.3 mm for seeds 9312 / 7 / 9001). The endpoint change used in amendment 0 (run 1: 10.8 mm, references 4.0 / 11.3 / 3.8) is reported too, but the decision uses the window maximum.

**1. Diagnostic runs (no settle replan, no rehearsal). Flags exactly as run 1, with seed and hold run changed only.** Seeds 7 and 9001 (hold runs and reference records as in the 39by registration; one run per seed; run one after the other, one lane). Labels: planted-v3-lag037-b110-14-hold10-<seed>-leftoff015. Store: a fresh mktemp store per run.
- Reading per seed: worse if the window maximum of the base excursion from +4 s is more than 1.5 times that seed's reference value (thresholds: 9312 8.9 mm, seed 7 22.0 mm, seed 9001 9.5 mm). The hand p95 and the excursions at 1, 2, 4.3 and 10 s are reported beside it.
- Registered decision: if the offset run is worse in 3 of 3 seeds, the early left-arm move is taken to be the cause and variant V1 is run on seed 9312 (item 2). If it is worse in fewer than 3 seeds, V1 is NOT run, and the result is reported as the seed-dependence of the settling.

**2. Variant V1 (seed 9312 only, run only if item 1 gives 3 of 3).** The left arm moves by a smaller joint combination from the 39bz scan table: left shoulder pitch +0.05, left shoulder roll +0.05, left elbow +0.05 rad (worst body clearance 18.1 mm in that table, above 15 mm; the table is pose-based and is re-checked here over the run record, 0 to 18.6 s, with the same method as amendment 1 before the run). The flag --left-offset-joints NAME=RAD,... is added (the pitch-only flag keeps its meaning). The late-ramp variant (offset starting at +2.5 s, slow) is NOT run in this amendment; it is reported as not done.

**3. Left-arm state, recorded (not a stand-in).** Run 1 recorded the sensed left arm every 0.1 s (7 motor joints). The sensed shoulder pitch goes from 0.352 rad at run start to 0.498 rad at +4 s (the commanded +0.15 offset on a hold posture of 0.352 rad); the largest command-minus-sensed gap on the left arm over the run is 0.011 rad (shoulder pitch). So the left arm really is at the commanded posture; the stand-in is replaced by this record for the diagnostic reading, and the offline clearance scan of amendment 1 is not revisited.

**4. Fix (3): no jump at the switch.** The planner starts from the COMMANDED posture of the last tick (the policy's own command: planned posture + left offset + correction + integral offset), minus the integral offset, so that the first command of the new plan equals the last command. The base-comp reference is captured at the replan with zero remaining correction (the correction offset is inside the start). The left offset stays in the planner input and is removed from the returned postures (run() adds it back), as in the item 4 fix. Limit: the switch step (first commanded target minus last commanded target) is at most 0.005 rad per joint. A unit test checks the sequence; the run record reports the measured switch step.

**5. Fix (3b): planning time is simulated.** Planning is run with the simulator paused; afterwards the robot holds its LAST COMMAND for the measured planning wall time in simulated seconds (a 'planning hold' stage, correction on, grip closed), then the new plan runs. Wall seconds are used as simulated seconds (a conservative mapping, stated). The record keeps plan_wall_s, the hold length and the switch step.

**6. Fix (7): rack diagnostic.** The rack is NOT made non-colliding for all bodies. Contact-exclude pairs are added in the model string for this run only: every robot body and the held part body against every rack body. Other parts keep colliding with the rack, so they stay on it. A unit test runs a 1 s unheld check of the other parts (each must stay within 5 mm vertically). The diagnostic keeps its label, and placed stays false.

**7. Fix (4): in-hand pose input.** The replan takes its in-hand transform from an explicit flag --settle-inhand {standin, library}; there is no default. standin = the simulator's wrist-to-part pose (labelled stand-in, with the record key); library = the planner's assumed pose (inverse of the candidate's T_part_hand). Both are recorded with their difference (mm, deg). The run must name one of them.

**8. Default path check.** A tick-level comparison of the default path (no new flag) against the commit 11c1b4ab, over the first 2000 ticks of the reference command (the same flags, with --stop-after to stop the run), must give identical rack_log arrays. Required before the diagnostic runs.

**9. Run 2** (not launched in this amendment). It needs items 4 to 7 reviewed (second reviewer pass), the tick check of item 8, and a registration update for the stand-off/diagnostic choice and for the dy value in NOTES (the NOTES value is in 17661db1: the lateral analysis, to be read there, not guessed).

Rules unchanged (no truth in the policy path other than the labelled stand-in, no seed 569, no calibration batch, no push, BillyChern identity, no trailers, one lane for runs).
