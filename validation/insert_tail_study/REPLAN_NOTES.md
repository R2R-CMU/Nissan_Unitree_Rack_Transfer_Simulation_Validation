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

## Amendment 5 (written 2026-12-22 07:20 EST, `date`; before any code change of this amendment, before any test of it and before any run of it; development; diagnostic; gate not met; no pass claimed)

Context. Amendment 4 items 1 to 3 were run by the lead (not in this file's record). Item 1 (diagnostic offset runs, no settle replan): window-maximum base excursion from +4 s is 28.0 mm (seed 9312, threshold 8.9 mm, worse), 21.0 mm (seed 7, threshold 22.0 mm, not worse), 10.0 mm (seed 9001, threshold 9.5 mm, worse). Worse in 2 of 3 seeds, so by the registered rule (3 of 3 needed) V1 (item 2) is NOT run. Reported as the seed dependence of the settling. The left shoulder pitch +0.15 rad offset is kept (lead decision), with the cause not proven.

**1. Scope of this amendment.** (a) One command composer in `Bench.run` with four terms, each added in one place: planned trajectory, left-arm offset, grip-command offset, correction (base-comp term plus wrist integral offset). The addition order of the default path is kept, so the default path stays tick-identical to 11c1b4ab. (b) The settle-replan hook is rewritten (not patched): the freeze holds q_last (composed, all terms inside), the correction restarts from zero against one new reference capture taken from one base sample, the switch goes through a smoothstep bridge (two rows, the bench's own law, peak factor 1.5 in the duration), the bridge is checked for clearance on the composed postures (left offset and grip included) at 2 ms stride, and the new plan follows. (c) Refusal (planner, bridge clearance, bridge duration above 2 s, or no align stage) keeps holding q_last with the correction on and the closed grip; nothing is re-added. (d) Retract clearance: stage-level measurement and a test that reproduces the planner's finger input; a planner change, if any, is behind a default-off switch (the default plan is not changed).

**2. Bridge rule.** Duration D = clip(1.5 * max_j |dq_j| / R, 1.0, 2.0) s with R = 0.5 rad/s per motor joint (declared joint speed reference for the bridge; not taken from a measurement). If the required D exceeds 2.0 s the bridge is refused (hold continues). Clearance of the bridge: at least 10 mm for hand-to-rack and part-to-rack, measured on the composed postures at 2 ms stride along the whole bridge; any sample below 10 mm refuses the bridge (hold continues). Body clearance is recorded (the planner's own body check) and is not a bridge gate in this amendment.

**3. Diagnostic rehearsal path (decided now; the item C rule was applied as written).** Rule (a) of amendment 2 (stand-off path) needs the planner to accept the settled plan with the insertion target 40 mm away from the rack AND a planned hand-to-rack clearance of at least 40 mm at every waypoint up to the end of insert. Before run 2 the lead's brief fixes the path: the real planned path up to END OF INSERT, with robot-to-rack and held-part-to-rack contacts excluded in this run's model only (labelled DIAGNOSTIC, placed forced false, rack_contact_counters_invalid true). Rule (a) is checked by one planner call in the scratch area before the first run; its result is written into this file (a line under this amendment) before the launch. If rule (a) is met, the path changes to (a) and this file is amended first; if not met (expected: the insert itself brings the hand to the rack), path (b) is used.

**4. Run 2 (rehearsal, seed 9312; then seeds 7 and 9001 only if 9312 meets the criteria, with unchanged code).** Flags: the run 1 flags (left shoulder pitch +0.15 rad, ramp 2.0 s, same hold run and reference command) plus `--settle-replan 4.5`, `--settle-replan-dy -0.010` (the lead's value; TOLERANCE_NOTES.md has no Results section yet, so its y_c result is not used; the check is repeated before launch and recorded), `--settle-inhand standin` (labelled stand-in: the simulator's wrist-to-part pose; the record stores the library pose and the difference), `--base-comp-rehearsal`, `--base-comp-bound-mm 110 --base-comp-bound-deg 14`, and the rehearsal flags of path (b). Label: replan-settle4p5-b-leftoff015-dy-10-<seed>. Store: fresh mktemp store per run (no pre-created run folder), one lane at a time, launch gate before each run.

**5. Measured per run (recorded in the run record and in the scratch scorer).**
- Exit code; falls (pelvis height below 0.6 m for more than 0.1 s, or tilt over 20 deg); guard freezes; cap hits; left-arm contacts with the part, rack, right arm or body (must be 0).
- Hand against plan per stage and per axis (depth x toward the rack, lateral y, height z): median, p95, max, on every planned tick with the planned hand from forward kinematics of the planned posture.
- Part against planned part (per stage), and slip of the part in the hand.
- Base motion during the planning hold, the bridge and insertion (pelvis excursion from the hold start at 1, 2, 4.3 and 10 s, window maximum, the scorer of amendment 4).
- Bridge duration, its switch step (first commanded target minus last commanded target, per joint, max), the bridge clearance minimum, planner wall time (plan_wall_s), and sim_paused_during_plan.
- Actual clearance, computed OFFLINE by signed mj_geomDistance on the recorded per-tick joint positions (every recorded tick) against the real rack geometry of the unmodified model: hand and wrist separately, part against rack by normal class (shelf within 45 deg of vertical; side walls and dividers within 45 deg of horizontal; neighbours), per stage (align at mouth, insert). Part pose used is the recorded actual pose, not the planner's assumed pose.

**6. Pass criteria for run 2 (rehearsal; not a placement; a pass is still not a claim).** Exit 0; no fall; no guard freeze; no cap hit; no left-arm contact; hand p95 deviation from plan at insert at or below 5 mm on each axis (x, y, z); actual clearance above 0 mm for every unintended contact (hand, wrist and robot to rack; part to rack, neighbours, dividers, side walls at insert); a refusal reason recorded if any. A result that does not meet these is reported as not met, with the numbers. The run is reported whatever its result; a failure is kept and not overwritten.

**7. Tests before any run (all call the real hook).** Default path tick-identical to 11c1b4ab over 2000 ticks (rack_log arrays equal). Hook: a 30 mm base drift with a non-zero correction and the grip and left offsets active; the command is continuous per tick within the rate limit; hand motion under 1 mm at the switch; a refusal (planner raises, monkeypatched) keeps q_last with no motion and no re-added term; bridge clearance refusal (monkeypatched check below 10 mm) gives no motion; every term is counted once (first hold tick equals q_last; bridge end equals plan-first plus left plus grip exactly); no set-down or release stage is planned in path (b); placed is never true in the diagnostic. The reviewer subagent reviews the diff (at most two rounds); blocking findings are fixed before the commit.

**8. Retract clearance (stage-level, item 4 of the lead).** The planner's retract row is measured at stage level: which finger posture reaches the clearance function for release and for retract, against the insertion-end fingers and the released fingers, on the same postures. Result to be written here before the rehearsal runs. A default-off fix is allowed; the default plan is not changed.

Rules unchanged (no truth in any policy path except the labelled stand-in, no seed 569, no calibration batch, no push, no rm, no stash, no amend, no rebase, BillyChern identity, no Co-Authored-By or Generated-with line, only own paths staged, never MUJOCO_LOG.TXT, one run at a time, launch gate).

**Amendment 5, addendum before any run (written with the code commit, before the default-path check and before run 2; `date` above).** Deviations from the text above, stated now so they are not found later:
- Item 3 (rule (a) check): NOT evaluated. The stand-off planner call needs a planner harness that the bench flow does not expose outside a run. The lead's brief fixes path (b) (real path to the end of insert, contacts excluded, DIAGNOSTIC). Path (b) is used. A stand-off run is not part of this amendment.
- Item 8 (retract): the finger check is evaluation only and is written by the settle hook into the run record (`finger_check_evaluation_only`: the planner's own hand-to-rack minimum of the set-down, release and retract postures with their own finger command, and with the last released finger command; `planner_stage_hand_rack_mm`: the planner's stage rows). It is therefore measured in the run itself, after the planner call and before the rehearsal truncation, not in a separate pre-run harness. The run record is the measurement; the fix (if any) is a later, separately registered change.
- Run flags: `--raise-hold-s` is not combined with `--settle-replan` (the code refuses the pair). The settle hold (4.5 s) replaces the 10 s raise hold; the 10 s hold is not in run 2.
- Default-path check: a full-run comparison (flags off, same command, 11c1b4ab export against the working commit, the rack_log arrays compared tick by tick), not a 2000-tick stop (no stop option exists for this path). Run A is the 11c1b4ab export run already on disk (scratch store, same command as in the 39bw reference; the stored record is reused only if its command matches).
- Freeze: the SONIC reference (stand.ref_tq) is built from the planned posture without the wrist offset. Freezing the trajectory with the offset inside moves that reference by the offset at the freeze (measured and recorded as freeze_off_max_rad). This is the price of command continuity; it is reported, not hidden.
- Recorded per tick in settle runs only: actual posture (qpos50) and part pose (part7) in rack_log, for the offline clearance (scratch script, real unmodified rack geometry, signed mj_geomDistance, part-rack split by contact normal at 45 deg).

## Amendment 5 results (run 2, seed 9312; written 2026-12-22 07:40 EST after the run; development; diagnostic; gate NOT met; no pass claimed)

- Default-path check (commit 19bc8c64, flags off, same command as the 11c1b4ab export run): all 18600 rack_log ticks identical (full record, policy and truth keys included). Only new base-comp record fields differ (rehearsal flag, stand-off vector).
- Run 2 (label replan-settle4p5-b-leftoff015-dy-10-9312a; flags: run 1 flags without --raise-hold-s, plus --base-comp-rehearsal, --settle-replan 4.5, --settle-inhand standin, --settle-replan-dy -0.010, --rehearsal-end-insert, --rehearsal-rack-noncollide): exit 0; placed false; diagnostic label kept.
- The planner REFUSED at the replan: "wrist IK", after a planner wall time of 1.33 s. The hold continued with no motion: freeze wrist offset 0.0 rad (max), left term 0.15 rad, grip term 0.059 rad, one capture at 14.7 s; refused hold 1.0 s, then the free settle (kept closed grip and correction). Actual wrist drift during the refused hold: 2.7 mm max; truth base drift 25.3 mm in the same second (evaluation only). Hand to real rack during the hold: above 50 mm (cap of the query). Part to robot: 16.7 mm minimum. The refusal reason is not diagnosed here (not investigated; the in-hand stand-in differs from the library pose by 34 mm in y and 12.3 deg, and the y_c shift was -10 mm); no insert ran.
- Stop rule: criteria not met (no plan, no insert, so no insert result); seeds 7 and 9001 are NOT run (the brief allows them only if seed 9312 meets its criteria).
- Measured: switch step at the freeze 0.0 rad by construction; first step of the refused hold 0.00039 rad; max tick step 0.0024 rad. Planner call wall 1.33 s.
- Hand against plan (recorded metric): NOT valid as implemented. The planned wrist is in the plan frame and the actual wrist in the world frame; the difference (about 110 mm in x) is a frame mismatch, not a hand error. Not used. Fix needed before any hand-to-plan figure is reported.
- Retract finger check (planner's own hand function, evaluation only): not reached (no plan was returned to the record beyond the refusal).
- Offline clearance: scratch script run on the record; only the refused hold stage exists.
- Reviewer round 1 (commit 19bc8c64 pre-state): no blocking code defect; blocking test gaps fixed (tests tightened: planner input, first posture, bridge rate, hand gate, latched guard refusal); non-blocking items 1, 2, 3, 5, 7, 10 fixed; items 4 (ref-planned flag with settle replan), 6 (body clearance not recorded in the bridge), 8 (FREE_SETTLE_S forced 0) open and recorded here.

## Amendment 6 (written before any code change of this amendment; development; diagnostic; gate not met; no pass claimed)

Trigger. Run 2 (commit 4d8e0301) was refused by the planner ("wrist IK") at the replan. The lead's check of the record: the in-hand stand-in is right (0.4 mm, 0.2 deg from the offline value for seed 9312). The base is the cause candidate: at the replan the planning base (policy_base, built from the nominal constant RAISE_PLAN_BASE_REF plus the planted-foot change) differs from the truth base by +96.7 / -30.4 / +1.9 mm and 7.9 deg yaw (the nominal constant is not the settled base; the accepted offline plans of NOTES 39bz amendment 3 and TOLERANCE_NOTES task 1 used the true settled base).

Item 1, offline check (done before this amendment's code; one planner call each; `base_check.py` in the job scratch area; posture = the refused-hold posture recorded at the replan instant, sensed; in-hand = recorded stand-in; dy = -0.010 m on y_c; candidate part1-83-66784-c80; the same plan settings as the hook).
- Policy base (the run 2 planning base): REFUSED, "wrist IK", at the raise trim, 1.06 s.
- True base (the record's truth base at the replan, evaluation only): ACCEPTED, 7 stages (raise trim, align at mouth, insert, set-down, release, retract, walk posture), failure none, 13.1 s planner wall time.
So the planning base explains the refusal for this posture. The planner's own stage minima are in the results below.

Item 2, the change (default off; the nominal behaviour is kept as an option).
- New flag --settle-base {standin, nominal}, REQUIRED with --settle-replan, no default. standin: the plan base is the simulator's base truth at the ONE capture instant (LABELLED STAND-IN for the head camera estimate), plus an additive error --settle-base-err X Y Z ROLL PITCH YAW (mm, mm, mm, deg, deg, deg; default 0). nominal: the policy base as in run 2 (kept for comparison; labelled policy).
- New flag --settle-inhand-err X Y Z ROLL PITCH YAW (mm, deg; default 0), additive error of the in-hand transform in the part frame (T_std times the error transform), so that camera errors can be tested later.
- The correction after the replan uses only the planted-foot change (unchanged): the base-comp reference is captured at the same instant from the same base sample as the plan base, as before. In standin mode the policy base is still computed and recorded (for the base error), not used for planning.
- Hand against plan, frame fixed: the planned wrist is the forward kinematics of the planned posture with the plan base used for planning; the actual wrist is the forward kinematics of the recorded actual posture with the actual (truth) base; both are in the world frame, and the plan base equals the truth base in standin mode with zero error, so the comparison is in one frame. The old record (plan base policy against world) is not used.
- Record: settle_base_source, settle_base_error, settle_inhand_error, plan base used, and the policy base, all recorded.

Item 3, runs (unchanged criteria of amendment 5; the planner is called once per run).
- Run 3: seed 9312, the diagnostic rehearsal (path (b), labelled DIAGNOSTIC, placed forced false), flags as run 2 plus --settle-base standin, --settle-inhand standin, dy -0.010 m (TOLERANCE_NOTES has a result for -10 mm: partner width 36.9 mm meets 29.9 mm; at 0 mm it fails at 26.9 mm; part to side walls 16.9 mm at set-down).
- Seeds 7 and 9001: only if seed 9312 completes the insert without a fall and without a guard freeze. Same flags, the hold run for each seed as in the diagnostic runs of amendment 4.
- Criteria as amendment 5 section 6 (exit 0; no fall; no guard freeze; no cap hit; no left-arm contact; hand p95 at insert at or below 5 mm per axis; actual clearance above 0 mm for every unintended contact; a refusal reason recorded if any). Not a placement in any case.
- Retract finger check (amendment 5 item 8) is read from the run record of seed 9312 (the plan exists now).

Tests before any run: through the real hook (fake planner and bench state): standin uses the truth base at the capture plus the error (exact), nominal uses the policy base (exact), the error arguments shift the base and the in-hand transform in the stated frames, the planner input base equals the plan base, the hand-log frame is the plan base (planned wrist from FK with the plan base), the settle-base flag is required (no default), the planner refusal and bridge refusal still hold without motion, the default path is unchanged (tick comparison repeated after the commit).

Rules unchanged (truth only as labelled stand-in and in the scoring; no seed 569; no head-camera calibration batch; no push; no rm, stash, amend or rebase; BillyChern identity; no trailers; one run at a time; launch gate).

## Amendment 7 (registered 2026-12-22 before any code of this amendment and before the run-3 table is written; development; diagnostic; gate NOT met; no pass claimed)

Run 3 (seed 9312, `--settle-base standin`, commit 3ac7b0b0; label replan-settle4p5-b-leftoff015-dy-10-9312b6; store in the scratch replan2 folder) FAILED the amendment 5 criteria: the planner accepted the plan (26.4 s planner wall time, bridge 1.0 s, clearance 50 mm hand, 39.5 mm part at the bridge start); the guard froze at 43.508 s ("predicted hand departure 17.0 mm above 15 mm") during the insert; the part was lost (part_lost, t 45.39 s); the hand error was far above 5 mm. Seeds 7 and 9001 were NOT run.

Readings verified from the record (not from the lead's note), for the registration:
- (A) The truth base moved during the 26.4 s planning hold: x -531 mm (14.2 s) to -635 mm (28.2 s), yaw 0.8 deg to 29.7 deg at 41 s; the policy-side IMU yaw moved 13 to 42 deg. The planted-foot estimator logged 4541 step rows and 366 slip rows in the run. The per-foot step positions are not tabulated here (the leg joint record is not split by foot in this table).
- The base correction was REQUIRED at 14 to 27 deg during 26.5 to 31.5 s and CLIPPED at the 14 deg bound (17 clipped rows). The clip is recorded and does not stop the run.
- (B) Confirmed in code: base_comp.guard_update latches `freeze` and holds the correction (delta_now), and nothing in Bench.run or run_variant checks the freeze for the trajectory. The insert trajectory kept running after 43.5 s: hand x moved from -588 mm (42.2 s) to -210 mm (45.2 s); part from -230 to +110 mm.
- (C) The part-to-hand relation changes during the hold (the in-hand stand-in is taken at the capture and not re-measured; the change is recorded in the table).

Item 1 (record, this amendment): run 3 is a FAILED run and is kept. The table to be written from the record: truth base (x, y, z, yaw), policy-side odometry and IMU yaw, the part and hand world positions, the planted-foot change against truth over the whole hold, plan-minus-actual wrist per stage (FK of the planned posture at the plan base used, against the actual wrist, world frame), and the signed part and hand clearance to the real rack (offline, unmodified scene, signed mj_geomDistance, up to the freeze at 43.508 s and to the end of the record). The offline script is `offline_clear.py` (scratch).

Item 2 (code, after item 1 is committed): a guard freeze latched in any trajectory stage (align at mouth, insert, bridge, planning hold, the planned segments) STOPS the trajectory clock at that tick in settle runs (the rest of the segment is not run); the bench holds the last composed command (trajectory of that tick, left and grip terms, correction and wrist offset latched) with the closed grip, records a refusal ("guard freeze: no further advance"), and runs no further planned segment. Default path (no settle flags): unchanged (the check is inside the settle branch only; tick identity checked again). Test through the real Bench.run loop (not a mirrored composer), with a stubbed guard trip. The 110 mm / 14 deg bounds: they check the REQUIRED correction (the solved joint offset relative to the reference capture, clipped to the bound); they do not check base motion as such and do not stop the run. In run 3 they clipped at 14 to 27 deg of base yaw; the 25 deg yaw did trip the clip (17 rows), not a refusal. This is recorded as the answer to the lead's question.

Item 3 (pre-bridge gate, policy data only; limits proposed here with reasons, registered before any code of the gate):
- Inputs: the planted-foot pose change since the capture (estimator output), the IMU attitude (policy), the odometry skill_p (policy), and the age of the in-hand measurement (time since the stand-in was taken; the stand-in is a capture of the simulator and is labelled as stale when older than the limit).
- Settled test: over the last 2.0 s, the planted-foot pose changes by at most 3 mm and 0.5 deg (the hold must be quiet before the plan is made). Reason: the run-3 base drifted 74 mm in 25 s, so a quiet window is required, not a single sample.
- Plan-validity test at the replan: planted-foot change since the capture at most 15 mm in position and 3 deg in yaw; the in-hand age at most 2.0 s. Reasons: the freeze depart limit is 15 mm; the clip bound is 14 deg; 3 deg keeps the planned base within the 10 mm bridge clearance margin at the rack for the 0.25 m reach (a 3 deg yaw moves the hand about 13 mm at 0.25 m).
- On failure: hold (correction on, closed grip), wait 1.0 s, re-capture the reference and re-measure; at most N = 3 re-measures; after N, refuse (hold, no plan, no motion).
These limits are proposals; they are checked against run 3's policy data before any run (table in the results of this amendment).

Item 4 (diagnostic only, registered before code): a flag --settle-hold-override-s S (default: absent = the measured planning wall time, as now). With it, the simulated planning hold is S seconds instead of the measured time. The record and the label state "DIAGNOSTIC: assumes a planner time not yet reached; cannot count toward any criterion". Run: seed 9312, S = 3.0, all other flags as run 3 (standin base, standin in-hand, dy -0.010, rehearsal path (b)). The purpose: to separate the waiting time (the base drift during the planning hold) from the rest. After one reviewer round (the reviewer checks the freeze change and the gate), one run. Seeds 7 and 9001 are not run in this amendment.

Rules unchanged: no contact insertion; no solver or friction change (the contact profile is an owner decision); no truth in the policy path except the labelled stand-ins and the scoring; one run at a time; launch gate; BillyChern identity; no trailers; only own paths staged.

### Amendment 7, addendum to item 3 (registered 2026-12-22, before the gate code; corrections from the lead applied)

Instants at which the checks run (the lead's correction, adopted):
1. SETTLED TEST: before the capture. The planted-foot pose change is measured over the trailing window; the capture is taken only when the test passes.
2. VALIDITY TEST: after the planning hold, immediately before the bridge starts. Inputs: planted-foot pose change since the capture (limit 15 mm position, 3 deg yaw; the freeze depart limit and the 3 deg are stated in amendment 7 item 3), any detected foot step since the capture (refuse on any detected step), and the age of the in-hand measurement at the START of the bridge (limit 5.0 s, not 2.0 s: the earlier 2.0 s limit would refuse every run because the planner needs about 3 s to 26 s; the in-hand part creeps about 0.4 to 0.6 mm/s in the reference holds, so 5 s is about 2 to 3 mm against the 7.95 mm part clearance at insert).
3. DETECTION CONTINUES during the bridge and insert: the freeze (hand departure, speed) and the foot-step detection keep running; a latched freeze stops the trajectory (item 2). The in-hand age is also recorded at the START and END of insert (record only; no gate in insert).

Limits, with the reason for each:
- Settled test: planted-foot change at most 3 mm / 0.5 deg over the last 2.0 s is PROVISIONAL. The lead notes the base change from +4 s in a previous hold was 6 to 15 mm in 4.3 s, so 3 mm / 0.5 deg in 2 s may refuse quiet holds wrongly. The replay on the three earlier 10 s holds decides the value: if it refuses those holds, the limit is taken from the correction's capability (POS_BOUND_M 15 mm, ROT_BOUND 2 deg, WIDE 30 mm / 6 deg in base_comp.py) and not from run 3. Reported as the false-refusal count on the earlier holds.
- Validity test (before bridge): planted change 15 mm / 3 deg since the capture; no detected foot step; in-hand age at most 5.0 s at bridge start.
- Re-measure: on a validity failure, hold (correction on, closed grip), wait 1.0 s, re-capture and re-measure; at most N = 3 re-measures; then refuse (hold, no plan, no motion).

Replay (offline, before any run, on the recorded policy-side data only; no truth in the gate): run 3 (seed 9312) must REFUSE at the validity test before the bridge. The three earlier 10 s holds: count the refusals of the settled test and the validity test. The planted-foot pose is not logged per tick in the existing records; the replay uses the logged policy-side odometry (skill_p) and IMU yaw as the proxy, and this proxy is labelled as such. The gate code logs the planted-foot pose per tick so the next replay uses it directly.

### Amendment 7, addendum 2 (replay on the policy-side data, before the gate code; the settled limit is revised)

Replay method (job scratch replay script and output, not in the repo): inputs are the policy-side logs only (skill_p odometry xy, imu_q yaw); no truth. Records: run 3 (seed 9312, the failed run) and the three reference 10 s holds of the 39bw configuration with the 110 mm / 14 deg bounds: seed 9312 (store named in the job scratch record list, ref 39bw hold10 9312), seed 7 (store in scratch list, hold10 seed 7), seed 9001 (store in scratch list, hold10 seed 9001). Caveat: skill_p is the policy's own odometry, not the planted-foot pose (not logged per tick); the gate code will log the planted-foot pose.

Results of the PROVISIONAL settled test (3 mm / 0.5 deg over 2.0 s, sampled every 1 s):
- Run 3: 26 of 29 instants fail. The test refuses; the run is not an argument for the limit.
- Reference holds (8 instants each): 8 of 8 fail on 9312, 8 of 8 on seed 7, 8 of 8 on seed 9001. The provisional limit would refuse every reference hold, so it is withdrawn.

Window maxima over the 2.0 s windows (position mm, yaw deg): run 3 34.6 / 7.4; reference 9312 25.6 / 3.5; seed 7 27.4 / 4.7; seed 9001 31.3 / 4.7. The reference holds drift by 4 to 5 mm/s on the odometry and contain some steps; a rate limit does not fit them.

REVISED settled test (the correction's wide bound, base_comp.py WIDE_POS_BOUND_M 30 mm and WIDE_ROT_BOUND_RAD 6 deg): the planted-foot change over the trailing 2.0 s must be at most 30 mm and 6 deg. Replay with this value: reference holds refuse 1 instant of 24 (seed 9001 at 31.3 mm, 9.4 to 12.4 s); run 3 refuses 5 of 29 instants (34.6 mm at 18.2 s and 33.7 mm at 22.2 s, and the 6 deg yaw at 22.2 s with 3.65 deg below it). The settled test therefore does not separate run 3; the VALIDITY test does.

Validity test, replay on run 3 at the bridge start (41.1 s): displacement since the capture 87.6 mm and 34.6 deg (limits 15 mm / 3 deg: REFUSE), age 30.9 s (limit 5.0 s: REFUSE). The gate refuses run 3 before the bridge, as required. The 10 s reference holds never reach a bridge, so their validity result is not a refusal count; their displacement at 10 s is 32 to 45 mm and 9 to 10 deg, which shows why the validity limit cannot be applied to a hold that is not a planned replan.

The replay confirms: the settled test is a timing gate (it may delay a capture, with at most N re-measures, not refuse a run); the validity test before the bridge is the refusal gate. The revised settled values are registered here before the gate code. The provisional 3 mm / 0.5 deg is withdrawn.

### Amendment 7 results (development, diagnostic; no pass claimed; sign convention: clearance negative = penetration)

Run 3 (seed 9312, commit 3ac7b0b0 code, 26.4 s planner wall, FAILED amendment 5): record kept. Offline clearance (scratch script, signed, all rows to 45.4 s; the freeze was at 43.5 s and the trajectory was NOT stopped in this run, the stop is item 2 code):
| stage | t (s) | part shelf min mm | part side min mm | part other min mm | hand-rack min mm | hand-vs-plan median / p95 mm (x, y, z) |
| planning hold | 14.7-41.1 | none | none | none | 50 (cap) | not computed (planned posture) |
| bridge | 41.1-42.1 | none | 29.7 | none | 50 | 4.7/10.6, 1.8/3.5, 1.9/2.8 |
| align at mouth | 42.1-42.7 | none | 31.3 | none | 50 | 5.9/13.7, 3.1/6.0, 0.9/2.4 |
| insert | 42.7-45.4 | 12.9 | -32.8 | 22.7 | 50 | 49.2/116.6, 110.5/252.8, 7.5/11.7 |
Part-to-robot minimum 15.0 mm (insert). Hand-to-rack minimum at the 50 mm query cap in all stages. Insert numbers are after the freeze at 43.5 s and reflect the uncontrolled trajectory, not a stopped run.
Base (truth, evaluation only): x -531 to -635 mm, yaw 0.8 to 29.7 deg over the hold; the required correction clipped at the 14 deg bound (17 rows).
Planted-foot step rows 4541 over the 26 s hold (per-tick count, not per foot).

Run 4 (DIAGNOSTIC, seed 9312, flag --settle-hold-override-s 3.0, label DIAG-hold3s-..., commit 599e4c3d code; the freeze stop is in this code): the planner ran for real and took 15.37 s of wall time (the simulated hold was 3.0 s; the measured time is kept in the record). Stages: capture (standin in-hand and base) at 14.70 s; planning hold 14.70-17.70 s; bridge 17.70-18.70 s; align at mouth 18.70-19.00 s; freeze latched at 19.00 s during align ("predicted hand departure 22.0 mm above 15 mm"); the trajectory STOPPED at 19.00 s (freeze_stop recorded); the held command (closed grip, correction latched) ran 19.00-20.00 s. No insert ran: insert metrics are not applicable; in-hand age at bridge start 3.0 s (capture 14.70 s, bridge 17.70 s); at the stop 4.3 s.
Base during the 3 s wait and the bridge (policy odometry, the track of truth in the same second): odometry y rises from 0.003 m at 17.4 s to 0.015 m at 17.7 s and 0.056 m at 18.4 s; truth y 0.2 mm at 17.2 s, 32.8 mm at 18.2 s, 97.1 mm at 19.2 s. The base steps during the end of the hold and the bridge. The planted-foot step rows: 2001 over the run.
Offline clearance (signed, scratch script, same convention):
| stage | t (s) | part shelf min mm | part side min mm | hand-rack min mm | hand-vs-plan median / p95 mm (x, y, z) |
| planning hold | 14.7-17.7 | none | none | 50 (cap) | 0.5/1.3, 2.8/4.0, 2.1/2.6 |
| bridge | 17.7-18.7 | 42.1 | 34.5 | 50 | 2.4/5.1, 2.9/4.6, 2.3/4.1 |
| align at mouth | 18.7-19.0 | 37.1 | 27.5 | 50 | 6.6/8.1, 9.6/17.6, 0.9/4.3 |
| replan refused hold | 19.0-20.0 | -13.2 | -12.3 | 50 | 61.0/76.3, 20.6/35.7, 3.2/6.7 |
Whether the freeze stopped the motion: the TRAJECTORY stopped as coded (the planned segments after align did not run). The MOTION did not stop: the base kept stepping in the refused hold, the hand left its plan by 61 mm median in x, and the part reached -13 mm signed to the shelf in that second. The stop holds the command, but the held command does not hold the hand when the base moves. This is a failure of the hold rule, not a pass.
Retract finger check (planner stage rows, run 3 record, recorded with the plan): hand-rack own fingers 1.573 mm at retract; release-finger reference 1.573 mm; set-down own fingers 3.63 mm. The planner value (2.42 mm in the earlier note) was not re-checked here.

Gate status (item 3): proposed and replayed (addenda 1 and 2). The gate is NOT implemented in code. On run 3 the validity displacement (87.6 mm, 34.6 deg) and age (30.9 s) refuse before the bridge. On run 4 the validity test before the bridge would be borderline: odometry displacement since the 14.70 s capture was near the 15 mm limit at 17.7 s, and the base step was mostly after it.
Open: the held command must also hold the base's effect on the hand (the hand left the plan by 61 mm with a closed grip); the stop rule needs a base-aware hold or a gate before any motion; neither is in the code. Seeds 7 and 9001 not run.
Plan frames for the table use the plan base used (standin = truth at capture, error zero, so plan-base minus truth 0.0 mm).

### Amendment 7 correction (from the lead, after the results section above)

Run 4 is NOT a stepping event. Forward kinematics of the truth record: both feet stay within a few mm from 17.7 to 18.9 s; the right foot lifts only at 19.2 s, after the stop. The PELVIS moved y 6 to 87 mm in that time. The odometry y in the results above misled the report: it is not the foot step. Waist roll went -0.13 to +0.16 rad in that time: about half is the held value (-0.13 against a plan of 0) and half is the correction (the 0.15 rad joint cap binds at 18.62 s). Run 3 did the same bridge at 41 s with little pelvis motion (stance and yaw differed; waist roll ended at -0.08). The stored plan also swings the waist by (1.05, 0.3, 0.4) rad during the 2.7 s insert.

### Amendment 8 (registered 2026-12-22 before its code; all runs DIAGNOSTIC; seed 9312; rack non-colliding; 3 s hold override; one run at a time)

Order: (D0) default-path tick comparison on the head commit (run in progress at registration; reported when done); (A) waist held through bridge and align; (D) pre-bridge gate with per-tick planted-foot pose logging; (B) only if A holds; (C) text only.

A. Waist held. A1: from the freeze, the waist joint targets of the 'bridge' and 'align at mouth' segments are held at their values at the freeze (T_hold waist), constant; correction stays on all joints as now. The planner's waist for insert is unchanged (the switch to it is recorded). A2 (only if A1 pelvis fails): the same, with the correction on the arm joints only in these two stages (the per-stage equivalent of --base-comp-no-waist). If the arm alone cannot reach the align posture within limits, that is reported, and the smallest waist change that reaches it is used and labelled.
Criteria through align (truth, scoring only): pelvis displacement from the freeze instant below 20 mm at every tick; hand-vs-plan p95 below 5 mm per axis in bridge and align (the plan-frame measure of amendment 5); foot lift: truth foot z above the stand height by no more than 5 mm (FK of the truth record, not policy); no freeze. A passing A is a diagnostic result only; it counts toward no criterion of insert.

B. Only if A holds: insert with the planned segment duration stretched by 2, then 4 (same plan, waist speed the variable). Same criteria, plus insert hand-vs-plan p95 below 5 mm per axis and insert foot lift.

C. Retreat rule: design text only, no code. Stated in the next report.

D. Gate (addenda 1 and 2, unchanged): settled test at 30 mm / 6 deg over 2.0 s (before the capture, may delay it, at most N = 3 re-measures); validity test immediately before the bridge: planted-foot change from the capture at most 15 mm and 3 deg, no detected foot step, in-hand age at most 5.0 s at bridge start; detection continues during bridge and insert (freeze). Planted-foot pose logged per tick. Test through the real loop; one reviewer round.

Not in scope: contact insertion, seeds 7 and 9001, solver or friction change, the owner-decided contact profile.

### Amendment 8 results (all DIAGNOSTIC; seed 9312; rack non-colliding; 3 s hold override; no claim counts toward any criterion)

D0 (default-path comparison on the head commit 226cf231, flags off, same command as the 11c1b4ab reference): all 18600 rack_log ticks identical; only the label and the base_comp record keys differ. Code after 226cf231 (waist hold, A1) is under flags that default off; the default check was not repeated after d8cc7d97.

A1 (waist held at its freeze value through bridge and align; arm postures from the planner, NOT re-solved; commit d8cc7d97; store recorded as label DIAG-A1waist-hold3s-...-9312a1): the run ran; the freeze latched at 19.3 s at the first insert tick ("predicted hand departure 56.6 mm"), so align completed (18.70-19.30 s) and the insert did not run.
- Held waist (actuators 12-14): [-0.277, -0.058, -0.083] rad; the planner's waist at the bridge end was 0.083 rad from it; the switch to the planner's waist at insert is a one-tick command step of 0.083 rad (recorded; not a ramp).
- Wrist deviation: the held-waist align posture is 54.6 mm (max, and at the end) from the planner's own align posture (FK of the modified rows against the planner rows, plan base). The arm alone cannot reach the planner's align posture with the waist held. The smallest waist change that reaches it is the planner's own waist (0.083 rad); A1 is already that change, so there is no smaller one to use.
- Hand tracking against the MODIFIED plan (offline, the planned-hand log uses the modified rows): bridge p95 1.7 / 2.7 / 2.6 mm (x/y/z); align p95 3.0 / 2.1 / 0.8 mm. This is tracking, not the criterion: the criterion is against the planner's plan, which is off by 54.6 mm.
- Pelvis (truth, from the freeze instant 14.70 s): max displacement 25.3 mm, reached at 15.6 s in the planning hold (criterion below 20 mm: FAIL). Within bridge and align the pelvis part was not separated out; the maximum is the planning hold.
- Foot lift (truth FK, from the freeze instant): left max 1.0 mm, right max 0.1 mm (criterion 5 mm: PASS).
- Signed clearances (offline, scene unmodified): bridge and align, part to robot minimum 16.6 mm, no part-rack pairs within 100 mm; hand-rack at the 50 mm cap throughout; refused hold (after the stop, 19.3-20.3 s) part shelf +32.6 mm, side +25.9 mm (no overlap, unlike run 4).
- In-hand age: 3.0 s at bridge start (capture 14.70 s), 4.6 s at the stop.

Result: A FAILS on two criteria: the pelvis is 25.3 mm (above 20 mm) and the hand is 54.6 mm off the planner's align posture (the criterion is 5 mm p95). The foot criterion passes.
Decision: B is NOT run (A did not hold). A2 (correction arm-only through bridge and align) is NOT run: the 54.6 mm wrist deviation is structural (the planner's arm posture needs the planner's waist), not from the correction, so A2 cannot close it; the stop is not a pass.

C (retreat rule): design text, requested as the next report; not written here.
D (gate): implemented in a later commit if reached; not part of this result.
Not in scope and not run: contact insertion, seeds 7 and 9001, solver or friction changes.

### Amendment 8 reading (from the lead, recorded)
A1: waist hypothesis supported (one seed): pelvis y 6 to 19 mm through bridge and align, hand p95 at most 3 mm (against the modified plan), both feet planted; the 56.6 mm freeze at 19.3 s is at the start of insert, where the plan returns to its own waist: expected. Insert not tested. B not run: stretching a 1.05 rad waist swing is no longer the preferred path.

### Amendment 9 (registered 2026-12-22 before its code; DIAGNOSTIC until W is known; seed 9312; rack non-colliding; one run at a time)

Preset waist. One constant waist posture W (yaw, roll, pitch in rad; value from the stance agent; a parameter until then) is used for the whole replan from the settle hold to release:
1. The raise ends at W: the waist moves slowly from its raise value to W over a duration S (argument --preset-waist-s, seconds). This ramp is part of the raise, before the settle. (Not implemented in this amendment's first code; the hook checks the posture at the freeze instead, see 3.)
2. The settle hold, bridge and insert stages keep the waist trajectory constant at W. The planner computes the plan FOR W: torso_align = W and torso_end = W (the planner's own align and insert-end waist triples), not a frozen waist inside an old plan. The A1 finding (54.6 mm wrist deviation from a held old waist) is why the plan itself must carry W.
3. The hook checks at the freeze that the waist is at W (tolerance 0.02 rad per joint). If not, the settle is refused with the hold and no motion (the stance preset has not been reached).
4. Correction: default keeps the correction on all joints (the measured waist motion from the correction is recorded separately: max and end of the waist command minus W during settle to release). Option --preset-arm-only-correction: the correction is arm-only (the base-comp no-waist behaviour) through settle to release.

Measurements (record only; all DIAGNOSTIC): the waist command minus W per stage (max abs); the part of it from the correction (the base-comp waist term) versus the planner; pelvis displacement (truth, scoring only) from the freeze; hand-vs-planner-plan per axis (p95) through align and insert; foot lift (truth FK); freeze and its reason; signed clearances (offline, scene unmodified).

Criteria (unchanged from amendment 5 and 7): no fall, no freeze, hand p95 at most 5 mm per axis at insert, pelvis displacement below 20 mm, foot lift at most 5 mm, part clearance above zero for unintended contact, placed never true. A result is diagnostic only.

Gaps stated now: the raise ramp (item 1) and the planner's waist-lock check on W are not yet verified on a planner run; the first code only uses the planner's align and insert triples and the posture check. Until W is known, W is a parameter; tests use fake planner data.

Not in scope: contact insertion, seeds 7 and 9001, solver or friction change, the owner-decided contact profile.

### Retreat rule (C) with the lead's additions (design text; no code)
Before the mouth: the hand retreats along the recorded approach path (reverse of the align approach, in the plan frame) to the stand-off posture, at a limited speed (a fixed fraction of the approach speed, so the balance is not disturbed again: the speed limit is a per-tick joint-rate cap, and the waist is held; the correction stays on). The policy knows the approach path it planned and its own sensed joints; it does not know the true rack pose.
Inside the opening (the part has entered the mouth): the plain hold failed in run 4 (the hand moved 61 mm and the part reached -13 mm signed to the rack). The safe action is a slow retreat along the recorded insertion path with the correction active, so the part comes back out of the opening. The measured condition that chooses hold or retreat: retreat if the policy-side guard departure is above 15 mm AND the part-in-hand estimate is within the mouth band; hold only if the departure is below 15 mm (the body is steady). A retreat that cannot be followed (the planned path gives no reverse posture) falls back to hold and is recorded.
Stated uncertainty: the policy knows the insertion path and the guard reading; it does not know the true clearance to the rack, so a retreat is judged by the guard reading, not by contact. This text is not a pre-registered criterion until it is coded and tested.

### Gate (amendment 7 item 3) as implemented: registered deviations and expected effects
Deviations (stated before any run with the gate):
- D1 slips: the estimator's slip counter counts per-sphere anchor residuals above 3 mm, not foot steps (17 counts before bridge start in the 3 s runs; a synthetic vertical lift gave 0). The "no detected foot step" check is therefore NOT a refusal; slip counts are logged since the capture. A foot-step detector is not implemented (a policy-side foot-lift signal is needed; the truth FK may not be used by the policy).
- D2 retries: the registered wait of 1.0 s, re-capture and re-measure (at most N = 3) is NOT implemented; the first failure of the settled test or the validity test is final (refusal, hold, no motion).
- The settled test uses the first sample of the 2.0 s window as reference (not peak-to-peak); the attitude change is the full geodesic angle (stricter than yaw alone).
Expected effects (replay of the reviewer on the 3 s runs): the validity displacement limit (15 mm / 3 deg since the capture) refuses the 3 s diagnostic runs at 3.0 s (18.2 mm / 4.0 deg). The in-hand age limit (5.0 s from capture to bridge start) refuses every run with the measured planner time (15 to 26 s); only the 3 s override is inside it. Both are the registered limits, not tuned.

### Amendment 9 (revised before any code; supersedes the preset-W option above, which stays unimplemented)
Reason: the stance study found no constant waist posture near the present stance that works (0 of 27 x 160 in the screen; direct planner calls agree). The preset W is therefore not available now. The registered alternative is a WAIST SPEED LIMIT.

Mechanism (--settle-waist-speed-limit V, rad/s, default OFF, requires --settle-replan): the bridge and every later planned segment are stretched in time so that no waist joint exceeds V. For a segment with n waypoints and duration T, Bench.run applies a smoothstep over T across the waypoints, so the peak waist speed is 1.5 (n-1) max|waypoint step| / T over the waist joints. The stretch factor is k = max(1, peak/V) and the segment duration becomes k T (smooth start and end kept). The bridge duration is stretched by the same rule before its clearance check. The correction stays active; its waist size is measured against its 0.15 rad cap and is not bounded by this rule.

Runs (DIAGNOSTIC; seed 9312; 3 s hold override; rack non-colliding; one at a time; after one reviewer round):
- R1: V = 0.10 rad/s; bridge and align, then insert to its end if there is no freeze.
- R2: V = 0.05 or 0.20 rad/s, chosen after R1 (slower if R1 fails, faster if it passes).
Criteria (amendment 5): hand p95 at most 5 mm per axis per stage against the planner's own plan; no freeze; no fall; both feet down (truth FK lift at most 5 mm); no part loss; signed clearances to the real rack reported (part creep: 0.4 to 0.6 mm/s expected, so 12 s costs about 6 mm against the 7.95 mm clearance at insert).
Reported in addition: pelvis path (truth), correction size per joint against its 0.15 rad cap, the joint that binds, and the value that would be needed if the cap is what fails.
Not in scope: preset W (not available), contact insertion, seeds 7 and 9001, solver or friction change.

### Amendment 9 addendum: validity limit revised (registered BEFORE R1; disclosed: chosen after seeing that the 3 s runs measure 18.2 mm / 4.0 deg since the capture)
Previous validity limit: 15 mm / 3 deg since the capture. New limits, both required to pass at the first bridge tick:
- displacement since the capture at most 30 mm and 6 deg (the WIDE constants in base_comp.py, the same as the settled test);
- the correction in use at bridge start at most 0.08 rad on EVERY joint of its 0.15 rad cap (reserve at least 0.07 rad left for the motion).
Reason (lead): the plan stays fixed in the rack frame and the correction carries the base change; what counts is the reserve that remains, not the displacement alone.
The in-hand age limit stays at 5.0 s (it refuses runs at the present planner time, which is intended).
Reported: the reserve per joint at bridge start and its minimum per stage.
Replay before R1: runs 3, 4 and A1 with the new limits. Run 3 must still refuse (by age, 30.9 s). Replay gaps stated in the replay result.

### Amendment 9 result: R1 (waist speed limit 0.10 rad/s; DIAGNOSTIC; seed 9312; 3 s hold; rack non-colliding; commit e120334a; store label DIAG-R-wv0.10-hold3s-...-9312r1)
Gate (validity, revised limits): PASS at bridge start (3.0 s age; 18.2 mm / 4.0 deg since the capture; correction on the worst joint 0.055 rad, reserve 0.095 rad). Reserve minimum per stage: bridge 0.023 rad; align at mouth 0.000; insert 0.000 (the correction cap binds).
Stages: bridge 17.70-18.94 s (k = 1.24, peak waist 0.124 rad/s before the stretch); align 18.94-19.54 s (k = 5.83, planned waist peak 0.58 rad/s); insert 19.54-22.94 s; FREEZE at 22.94 s during insert ("predicted hand departure 15.6 mm above 15 mm").
Hand against the planner's own plan, offline (median / p95, mm; x, y, z):
- bridge: 1.7 / 3.5, 2.2 / 3.9, 2.1 / 3.2 (within 5 mm)
- align at mouth: 3.3 / 9.4, 2.5 / 12.7, 1.7 / 5.8 (FAIL)
- insert: 1.9 / 4.7, 1.9 / 11.1, 2.8 / 5.8 (FAIL)
Pelvis (truth, from 14.70 s): 74.8 mm at the freeze (reported; the registered limit is the pelvis path in amendment 8 A and the criteria here do not set one).
Foot lift (truth FK, from 14.70 s): left 3.0 mm, right 5.4 mm (at the 5 mm criterion; right is above it).
Clearances (offline, signed, scene unmodified): bridge part-side 38.4 mm; align part-shelf 39.0 mm, side 29.4 mm; insert part-shelf -11.0 mm, side -7.0 mm (the part overlaps the rack geometry in insert, unlike the non-freeze reference); refused hold after the stop part-shelf -12.0 mm, side -8.9 mm.
Correction cap: the 0.15 rad cap binds at 19.05 s (align), 21.35 s and 22.35 s (insert). The joint is NOT recorded per binding; the correction on the worst joint reached 0.15 rad in align and insert. Per-joint size: not logged (gap; the reserve per joint is in the gate record only as the maximum).
Result: R1 FAILS (freeze in insert; hand p95 above 5 mm in align and insert; right foot 5.4 mm; part overlaps the rack geometry by up to 11 mm in insert). The correction cap is the element that runs out: reserve zero from align on.
R2 not run in this step: the rule says slower if R1 fails, that is 0.05 rad/s, but then the bridge waist stretch gives D = 2.49 s, which the 2.0 s bridge cap refuses (the planned hold is kept, no motion). The lead decides whether to change the cap or the rule before R2.

### Corrections to the amendment 9 result (from the lead; recorded)
- Align was NOT stretched 5.8x: segment_k = [1.0, 5.83]; align k 1.0 (0.60 s), insert k 5.83.
- R1 passed the gate only under the revised limits (18.2 mm / 4.0 deg fails the old 15 mm / 3 deg).

### Amendment 10 (registered 2026-12-22 before its code; DIAGNOSTIC; seed 9312; 3 s hold override; rack non-colliding; no speed limit; one run at a time)
Hypothesis (from the lead's records, correlation only, not a proof of direction): over the arm motion the pelvis y and the MEASURED waist roll correlate at 0.99 with no visible delay in runs 4, A1 and R1 (269, 336, 251 mm/rad). The shift is quasi-static, so a speed limit cannot remove it. In R1 the measured roll went -0.12 to +0.15 rad while the plan asked about -0.13 to 0; the excess is the correction. Suspected loop: the pelvis shifts, the correction rolls the waist, the pelvis shifts more.

R3 (arm-only correction, switched on at the capture): the correction is the base-comp correction with the waist entries set to zero from the capture on (the hold before the capture is identical to the default run). Logged per joint: the binding joint of the 0.15 rad cap and the requested value beyond the cap.
Prediction (written before the run): the measured roll goes only from -0.13 to about 0; the pelvis y shifts about 30 to 45 mm by the end of align, instead of about 80 mm. If the pelvis still reaches about 80 mm, the loop idea is wrong.

R4 (remove the bridge waist motion at its source): during the settle hold the hand need not stay fixed in the rack frame (stand-off, clearance large). After the raise, the correction is unloaded slowly to zero, the waist settles at the plan's own start posture; then the capture and the plan are made from there. The clearances of the unload are checked offline first (no R4 run before that check).
Prediction: the pelvis shift over bridge plus align is below 20 mm.

Settled test, tightened (proposal, to be justified on the four reference holds before it is used): a drift-rate limit from the planted base, computed over the settled window (the mean speed of the planted-foot pose over 2.0 s). The value is to be set from the four reference holds (three 10 s holds plus run 3's settle hold) and reported with them; not yet set.

Offline body-response fit (no run): pelvis x, y, yaw against the measured waist roll, pitch and yaw, from all stored runs with waist motion; fit error reported on a run left out. If it holds, the planner may plan with the predicted pelvis motion instead of a fixed base (next amendment). The policy may use such a model only if it is fitted from development runs and driven by the encoder values.

Criteria (amendment 5 unchanged): hand p95 at most 5 mm per axis per stage against the planner's own plan; no freeze; no fall; both feet down; no part loss; signed clearances to the real rack; pelvis path (truth) and correction size per joint reported.
Not in scope: contact insertion, seeds 7 and 9001, solver or friction change.

### Amendment 10 result: R3 (arm-only correction, zeroed at the capture; DIAGNOSTIC; seed 9312; 3 s hold; commit 9e71e8cd)
FAILED, and NOT a test of the prediction: guard freeze at 15.30 s in the planning hold (predicted hand departure 16.0 mm), 0.6 s after the capture; no bridge, no align, no insert. The gate was not checked (no bridge tick).
Cause analysis (code and record, not a per-joint log):
- The record has no per-joint waist value of the correction (the cap log is empty: no cap was hit). The measured waist roll did not step at the switch: -0.063 at 14.7 s and -0.062 to -0.063 through 15.3 s.
- In the settle hook the capture resets the correction to zero (capture_pose sets delta_now to zero), so the correction in use at the capture is zero, not about -0.1 rad. A latch at the capture and a zeroing at the capture therefore give the same numbers. The working hypothesis of a waist step at the switch is NOT supported by the record.
- The pre-capture correction is held inside the hold trajectory (last_cmd includes comp_applied, so T_hold carries it). The bridge then moves from T_hold to the new plan, which is how today's correction is absorbed. This is the existing mechanism, not a change of R3.
- Remaining explanation (not tested): with the waist fixed, the arm must carry the whole base correction from the capture on, which gave a hand departure of 16 mm in 0.6 s.

Amendment 10a (registered before its code): at the switch the waist entries of the correction are LATCHED at their value at the switch (constant from then on); only the arm entries stay active. Because the capture resets the correction to zero, the latch at the settle capture is zero; the record logs the latched value (arm_only_latch_rad) so R3b shows it. The old correction is absorbed in the bridge exactly as today (through T_hold). Unit test: no step in any waist command at the switch (the first post-switch waist command equals the last pre-switch one, and stays equal through the freeze hold).
Prediction (unchanged from amendment 10): the measured roll goes only from -0.13 to about 0; the pelvis y shifts 30 to 45 mm by the end of align, instead of about 80 mm; if the pelvis still reaches about 80 mm the loop idea is wrong.
R3b: amendment 10a, seed 9312, 3 s hold, no speed limit, DIAGNOSTIC.

### Amendment 10b (applied after the 10a review; registered as part of R3b before its run)
- The latch at the settle capture is ZERO by construction: capture_pose starts the new reference with zero correction. Latching the pre-reset value instead would count the waist correction twice (it is already inside the hold trajectory T_hold), so it is not used. The latch therefore states the correction in use since the capture, which is zero.
- The waist stays at that latch through an ARM-ONLY SOLVE: the waist Jacobian columns are masked when frozen (base_comp.solve), so the arm takes up the whole base error. The earlier solve shared the error between waist and arm and the waist part was then overwritten, so the arm did not take up the remainder (reviewer FK check: a 1 deg yaw base error leaves 1.94 mm at the hand when the waist is latched and the arm solve does not compensate).
- Test: the base moves after the switch; the waist must stay at the latch (no step) through the arm-only solve and the freeze hold, and the arm must move.
- R3 (zeroed waist, shared solve) is therefore NOT repeated; R3b is the first run of the arm-only solve. Prediction (unchanged): roll only -0.13 to about 0; pelvis y 30 to 45 mm by the end of align, instead of about 80 mm.

### R3b result (amendment 10b, seed 9312, 3 s hold, DIAGNOSTIC, commit c0496a7b)
- Gate REFUSED at 17.70 s (worst correction joint 0.0813 rad against the 0.08 rad limit); no bridge, no align, no insert. The prediction (roll -0.13 to about 0; pelvis y 30 to 45 mm by the end of align) is NOT tested.
- Hold data (coordinator reading of the record): with the waist latched, pelvis range 14.7 to 17.7 s is 13.1 mm (x) / 12.4 mm (y), against 21.8 / 24.7 mm in A1 and R1; hand p95 at most 2.9 mm; after the refusal pelvis y stays within about 2 mm. Supports the loop idea for the hold (one seed).
- The 0.08 rad limit is NOT changed after the fact.

### Amendment 10c (registered before its run)
- The validity gate is evaluated and logged, NOT enforced, in a diagnostic run (`--settle-gate-log-only`, default off, needs --settle-replan). A refusal is recorded as "gate would have refused" (gate.would_refuse) and the run continues. The guard freeze stays active.
- The per-stage worst correction joint is logged (gate.worst_abs_rad: value and joint name at the worst tick).
- Proposal, NOT applied to R3b: the reserve rule should count ACTIVE joints only (a latched waist joint carries no further correction and needs no reserve). Registered as a proposal for the lead.
- Prediction unchanged: roll only -0.13 to about 0; pelvis y 30 to 45 mm at the end of align.
- Test: the flag is plumbed and the default is enforced (structural test only; the log-only branch is exercised by the run itself).
- R3c: amendment 10c, seed 9312, 3 s hold, DIAGNOSTIC label "gate would have refused".

### R3c result (amendment 10c, seed 9312, 3 s hold, log-only gate, DIAGNOSTIC, commit 9a050721)
- Gate evaluated and logged, not enforced: "would refuse" at 17.70 s (correction 0.081 rad on a joint above 0.08; pos 9.6 mm, rot 3.0 deg, slips 0). The run continued through bridge, align and insert.
- Worst correction joint at that check: an ARM joint, right_shoulder_roll_joint (not a waist joint). The waist latch is zero (capture resets the correction), so waist_yaw/roll/pitch carry no latched value here; the latched-waist reserve rule would not change the decision in this run.
- The arm joint right_shoulder_roll_joint was at the 0.15 rad cap from 18.70 s (base_comp_cap_joint_log: -0.150 requested, -0.150 applied at 18.70; -0.170 requested and capped from 18.81 s). The arm-only correction must carry the whole base error, so the cap binds on the arm during the bridge.
- Freeze in insert at 19.30 s: predicted hand departure 17.7 mm above 15 mm (guard freeze, not enforced by the gate). The insert did not run; no contact.
- Prediction check (truth pelvis y from the evaluator; measured roll = torso_qpos index 1):
  - Pelvis y: 13.3 mm at the settle capture (14.70 s), 6.5 mm at the planning-hold end (17.70 s), 54.8 mm at 19.30 s (align end). Shift from the capture 41.5 mm; from the planning-hold end 48.3 mm. CORRECTION (coordinator reading, supersedes any 'inside the band' wording): the 30 to 45 mm band assumed 0.13 rad of roll; this run had 0.06 rad, for which 250 to 340 mm/rad gives 15 to 20 mm. The pelvis moved 49 mm. The prediction is NOT confirmed; the band claim is withdrawn. The 80 mm case was not reached.
- Across runs (truth, evaluation only; change from bridge start to end of align; roll rad / hand forward of pelvis mm / pelvis y mm): run 4 +0.26 / +70 / +65; R1 +0.26 / +59 / +68; A1 +0.02 / +7 / +4 (peak +12); R3c +0.06 / +56 / +49. Waist roll does not fit all four; the forward reach of the arm does. Four points, one seed: a hypothesis only. Within-run correlations prove nothing (everything ramps together). The pelvis-against-waist fit and R4 are DROPPED.
  - Measured roll: -0.063 at the capture, -0.062 at 17.70 s, 0.000 at 19.30 s. The prediction said -0.13 to about 0; this run's roll started at -0.06, not -0.13, so the start value differs from the registration. The end value is about 0 as predicted.
  - Waist yaw (index 0): -0.277 to -0.20 at align end (bridge moves the waist to the align posture).
- Not done: offline clearance and foot lift (no insert, no contact stage).
- Interpretation (one seed): the waist latch removes the waist share of the correction, so the arm cap binds on the arm during the bridge. The R3b hold result (pelvis 13 / 12 mm) and the pelvis shift in align (41.5 mm) are both consistent with the loop idea, but the arm cap, not the waist, now limits the run. Arm-only is not sufficient as is.
- Destination option (D07, stance agent check): not yet parameterised; the slot is not a parameter in the current code. Keep general when the destination is chosen.

### Amendment 11 (registered before R5 and R6; DIAGNOSTIC; seed 9312, 3 s hold, waist latched arm-only, gate log-only as R3c, one change per run, STOP at the end of align)
Background (coordinator): the rehearsals use --sonic-ref live, so SONIC's arm and waist reference follows the commanded posture and the legs policy may itself move the body in answer to the new reference. Known: with the reference fixed at the carry hold, a full placement swing of about 100 deg fell 40 of 40. So this is about the short bridge and align only.
- R5 (`--settle-sonic-ref-frozen`): SONIC arm/waist reference frozen at the value it has at the settle capture (arm commands move as in R3c). Prediction: if the pelvis shift from bridge start to end of align falls below half of R3c's 49 mm (below 24.5 mm), the shift is mainly a response to the reference; if it stays about 49 mm, it is mechanical.
- R6 (`--settle-legs-hold`): legs switched to the static joint hold of the measured posture at the capture (StandLegs.switch_to_hold); arm as in R3c. Watch attitude, foot lift and fall. Older static-hold falls were confounded by the NaN bug; one warm hold fell about 2.2 s after the switch. Prediction: the legs hold keeps the pelvis within the planted-base bound through align; a fall or attitude trip is a result, not a bug to hide.
- Both: `--settle-stop-after-align` (the run stops at the end of align; the rest of the plan is held through the existing freeze-stop hold, no insert). The record gets sonic_ref_tq_at_capture and sonic_ref_tq_at_stop (R5: they must be equal).
- Starting stance (coordinator, from the records): the stance at capture is the same in all runs and lopsided: centre of mass about 60 to 70 mm to the right of the foot midpoint, right foot about 90 mm behind the left. The next variable after R5 and R6 is the starting stance; check whether the hold records of seeds 7 and 9001 differ.
- Code: `--settle-sonic-ref-frozen` needs --sonic-ref live; `--settle-legs-hold` and `--settle-stop-after-align` need --settle-replan. Structural tests only; the run itself is the test.
- Commit note: the code for amendment 11 is commit 3f5ef877; this registration and the R3c correction are in the following commit (3f5ef877 did not include the notes).

### R5 result (amendment 11, SONIC reference frozen at the capture; seed 9312, 3 s hold, waist latched, gate log-only; commit a7bb2afc code 3f5ef877)
- Guard freeze in align at 18.90 s (predicted hand departure 18.6 mm); the run stopped BEFORE the end of align (align spanned 18.70 to 18.90 s; the stop-after-align branch did not fire because the guard froze first). The reference-equality check (sonic_ref_tq_at_stop) is therefore not recorded.
- Truth pelvis y: 1.0 mm at 17.70 s (bridge start); 51.7 mm at 18.90 s (freeze). Shift 50.7 mm by 18.90 s.
- Arm cap: right_shoulder_roll_joint at the 0.15 rad cap from 18.53 s (-0.151 requested, -0.150 applied).
- Criterion (registered): shift below 24.5 mm (half of R3c's 49 mm) would mean a reference-driven shift. The shift is 50.7 mm by the freeze, so by the registered criterion the shift is mechanical, not a response to the reference. Caveat: measured at 18.90 s, not at the end of align.

### R6 result (amendment 11, legs static hold of the measured posture from 14.70 s; seed 9312; otherwise as R3c and R5)
- Switch to hold at 14.709 s (sim clock; stand trace mode change).
- The robot FELL. Stand fall_t = 15.429 s (truth tilt or height trip). Guard freeze in the planning hold at 15.00 s (predicted hand departure 24.3 mm); the arm bridge never started, so R6 says nothing about the arm-driven shift.
- Recording gap (found here, fixed in code): the fall was in stand.fall_t, but the result-level `failed` list did not include it (the top-level 'fell' key does not exist; the only failure in that list was from the 'failed' key). Fixed so a recorded fall is added to `failed` (code change in the same commit as these notes).
- Stand trace (truth, sim clock; mode switch 14.709 s), z mm / pitch deg / roll deg / x mm / y mm:
  - 14.699 (sonic): 775.4 / 4.83 / 0.42 / -525.1 / 13.3
  - 14.749 (hold): 773.6 / 4.39 / 0.10 / -523.3 / 11.0
  - 14.849: 767.5 / 2.80 / -0.06 / -512.0 / -2.1
  - 14.949: 760.8 / 2.72 / 0.67 / -497.5 / -25.7
  - 15.049: 752.0 / 3.63 / 2.03 / -479.0 / -55.9
  - 15.199: 729.1 / 6.94 / 6.18 / -436.7 / -117.6
  - 15.349: 680.1 / 11.85 / 13.94 / -368.5 / -205.2
  - 15.499: 581.6 / 16.88 / 28.97 / -268.3 / -322.3
- Base velocity before the switch (truth, 14.6 to 14.7 s): about -12 mm/s in y and about +5 mm/s in x. After the switch: about -131 mm/s in y and +113 mm/s in x over 14.75 to 14.85 s. This is a step-like transient at the switch, not a slow drift.
- Not in the record (needs a replay, not done): leg torques before and after the switch, foot contact loads, centre of mass against the right sole. The record has no foot positions and no leg torques (only encoder and IMU policy values and the stand trace).
- Candidate causes, not yet separated: (a) the switch from SONIC to the static PD (zero feed-forward; the hold targets are the measured angles at a 4.8 deg pitch and +0.4 deg roll lean); (b) the lopsided stance (below) with the body already moving at the switch (about -12 mm/s in y); (c) base velocity at the switch (above). Separation needs an offline replay of the switch state (torque and COM against the right sole), which is the next step before any further legs-hold run.

### Starting stance (offline, from the records; no run)
- Hold records (planted-base): all three lean right (-Y) (9312, 7, 9001). Partner free width 74, 85, 87 mm. Orientation error 12.0, 11.2, 12.2 deg. Final half-second span 2.2, 1.9, 1.3 mm. The stance is the same across seeds, so it is not a seed artefact.
- Where it comes from (truth, R6 run of 9312, stage starts): stand start y +90 mm, yaw -12.4 deg; settle start y +106 mm, yaw -7.5 deg; raise trim start y +107 mm, yaw -7.3 deg; settle hold start (10.2 s) y +46 mm, yaw -4.8 deg, waist yaw -0.20 rad; planning hold (14.7 s) y +13 mm, yaw +0.6 deg, roll +0.4 deg, pitch +4.8 deg. The lateral and yaw change happens in the RAISE TRIM (6.9 to 10.2 s) and the settle; the stand itself leaves the pelvis at y +90 mm.
- The centre of mass 63 mm right of the foot midpoint quoted by the coordinator is not in these records (no foot or COM fields); it cannot be checked offline here.
- Ways to an even stance from permitted signals (proposal, no run): (1) hold the waist yaw at the stand-start value through the raise (the yaw change of -0.20 rad is the largest single change of the raise); (2) a short step in place before the settle; (3) the turn to the constant-waist candidate (agent aacc98: 15 to 40 deg). Option 1 is the cheapest to test; prediction: pelvis y at the planning hold within 20 mm of the stand-start value.

### Proposed next run (not started; the coordinator asked for no run yet)
- R7 (proposal): R3c configuration (waist latched, arm-only, gate log-only, stop after align) with the raise-trim waist yaw held at its stand-start value (the lateral and yaw drift removed at its source). Prediction: pelvis y at the planning hold within 20 mm of the stand start, and the arm cap no longer binding in align. Not implemented yet (needs a flag and a unit test).

### Amendment 12 (registered before its first run; loaded stand test; DIAGNOSTIC; seed 9312; rack non-colliding; NO insertion)
Purpose: test whether the robot can stand with a constant waist W and the start-of-insertion arm posture, before any insertion with W constant.
- Start: the raised hold (settle capture, as in R3c/R5). Then a slow ramp of the waist and the arm to W and the posture P (ramp limit 0.10 rad/s per joint, peak = 1.5 * step / duration), then a 10 s hold with SONIC reference live. Implemented as `--settle-stand-test JSON` (stand_test_segments; closed grip; no wrist or base correction; no planner, no bridge, no insert). The JSON is {waist: [yaw, roll, pitch], arm: {joint: rad}, source: str}.
- Candidates for W (coordinator, arm geometry only so far): (0.30, -0.20, 0.45) and (0.41, -0.35, 0.40). The matching arm posture P is NOT yet available: the stance-study agent (aacc98) has not computed postures for these W; its own candidates are (0.31, -0.35, 0.47) and (0.1, -0.2, 0.47), reported separately, and it will send joint values only after its collision check passes. No run until P is checked, and no posture that collides with the robot itself.
- Report items: fall, pelvis drift and attitude over the 10 s, foot steps, COM relative to both feet (truth, evaluation only, from evaluator_truth_qpos50 with FK), grip slip, arm error.
- PREDICTION (written before the run): the robot stands 10 s without a step, and the pelvis drift is below 20 mm in the last 5 s.
- If it stands: second run (amendment 12b), same start, the arm follows the new insertion path in free space with W constant; compare the pelvis shift with the 49 to 68 mm of the old plan (R3c 49, R1 68, run 4 65).
- Reviewer check of 21e46068 (failure list now includes a recorded stand fall) and of the stand-test code before the first run.

### Amendment 12 review (one reviewer round; no blocking findings)
- Fixed before commit: JSON validated when read (waist three finite values, arm finite, right-arm names only, empty path refused); the stand test refuses the other amend. 8 to 11 settle diagnostics (sonic-ref-frozen, arm-only, legs-hold, stop-after-align, waist-hold, hold override).
- Deferred, stated here (not fixed; they do not change the stand-test result format):
  - Joint names are checked inside the settle hook, at capture (mid-run on a typo). A typo gives a traceback at the capture, not at launch.
  - The feed-forward stays at the raise-end value through the ramp and hold. With a large waist change the gravity term is stale, so the posture may sag off target: report the measured joint error and the posture error at the hold.
  - The arm entries are absolute targets for the right arm; the composer adds the left offset. Left-arm entries are refused.
  - The first-tick step of the ramp is not written to the step record (early return skips _prev_cmd).
- Default path: the failure-list change (21e46068) applies only where a fall is recorded; the stand test is behind its flag.

### Amendment 12 status: NOT RUN
- Blocked on the arm posture P. The stance-study agent (aacc98) has not computed postures for the coordinator's W candidates; it will send joint values only after its collision check. No run until P passes the check; the code is ready (`--settle-stand-test JSON`).

### Amendment 12 change (coordinator): W values
- The two W candidates in the amendment 12 registration above, (0.30, -0.20, 0.45) and (0.41, -0.35, 0.40), are DROPPED (text kept, not used).
- New main candidate from the stance study: W (yaw, roll, pitch) = (0.20, -0.10, 0.20), full coverage, arm margin 0.125 rad. Second: (0.20, -0.10, 0.30).

### Amendment 12a (registered before its run; waist only; DIAGNOSTIC; seed 9312; rack non-colliding; NO insertion)
- Waist ramps from the raised hold to W = (0.20, -0.10, 0.20) (slow ramp, 0.10 rad/s peak per joint); the ARM stays at the raised posture relative to the torso (no arm entries in the spec). Then a 10 s hold with SONIC reference live. Closed grip; no correction; no planner, no bridge, no insert.
- Before the launch: offline self-collision check of robot and part along the ramp (arm and part turn with the torso; towards the legs and the left arm). A collision means no run and a report to the coordinator.
- Prediction (written before the run): the robot stands 10 s without a step, and the pelvis drift is below 20 mm in the last 5 s.
- Report: fall, pelvis drift and attitude over 10 s, foot steps, COM relative to both feet at the start, after the ramp and at the end (truth, evaluation only, FK of evaluator_truth_qpos50), compared with R5 (63 to 75 mm to the right during the hold): more even or less even; grip slip; arm error (stale feed-forward effect visible here).
- Feed-forward fix (recompute the arm gravity feed-forward along the ramp) is NOT in 12a; it is required before the full amendment 12 run (the coordinator's item 3).
- The full amendment 12 run (with the arm posture from aacc98 as JSON) comes after 12a.

### Correction (coordinator): the constant-waist candidates are not valid for the insertion
- The constant-waist candidates, including W = (0.20, -0.10, 0.20) used in 12a, come from a calculation with a 44 mm frame error (torso offset added twice). They do NOT cover the insertion on the real robot.
- Amendment 12a is therefore reported as what it is: a loaded stand test with a changed waist, NOT a test of an insertion posture.
- No arm posture from the stance-study agent (aacc98) is used before the corrected study is confirmed by the coordinator. The full amendment 12 and 12b are NOT started.

### Amendment 12a RESULT (waist-only loaded stand test; seed 9312; 3 s hold; DIAGNOSTIC; NOT a test of an insertion posture, see the correction above)
- Run: raised hold to 14.70 s; ramp (waist only, 0.10 rad/s peak, 7.16 s) to W = (0.20, -0.10, 0.20) from (-0.277, -0.058, -0.083); hold 10 s from 21.86 s to 31.86 s. No bridge, no insert. Arm unchanged.
- Fall: none recorded (stand fall_t None; stand_fail None). Pelvis z 774 to 792 mm through the run (stood, not down).
- Prediction (written before the run): stands 10 s without a step; drift below 20 mm in the last 5 s.
  - Stood 10 s: yes, no fall recorded.
  - Drift in the last 5 s (26.86 to 31.86 s): truth xy range 58.7 by 59.1 mm; pelvis yaw range 24.3 deg; roll range 3.9 deg; pitch range 3.1 deg. The 20 mm criterion FAILS.
  - Over the whole hold: xy drift (-88.7, -56.7) mm, yaw change +45.1 deg (yaw 0.6 deg at 14.7 s, 63.7 deg at 31.86 s). The body turned on the spot while the waist changed; the heading was not held.
  - Foot steps: not in the record (no foot contact or foot position logged). The yaw turn suggests stepping or a turn; not established.
- Attitude in the hold: max |roll| 3.1 deg, max |pitch| 4.8 deg (last 5 s roll max 3.1, pitch max 4.8).
- Arm error (err_arm_max): max 0.0081 rad in the hold, 0.0046 at 19.99 s in the ramp. The stale-feed-forward effect on the arm is small here (well below the 0.15 rad cap); the stale term is not the cause of the drift.
- Legs error (err_legs_max): up to 0.39 rad in the hold. Large; the legs track the SONIC reference with a large error while the waist moves.
- Grip: part-to-hand distance 329.7 mm at 14.7 s, 333.5 mm at 31.86 s (max change 3.9 mm). No slip beyond 4 mm.
- COM relative to both feet (start, after ramp, end): NOT computable here. The record has no evaluator_truth_qpos50 (rack_log at 14.69 s lacks it, in R3c, R5, R6 and 12a alike), so FK of the centre of mass is not possible from these records. The coordinator's R5 figures came from a log that is not in these records; it needs the source file named.
- Stance comparison against R5 (63 to 75 mm to the right during the hold): not available for 12a from these records.
- Reading: the waist change alone turns the whole body (yaw +45 deg, drift 59 mm in the last 5 s). The constant-waist candidate in 12a does not hold the heading or the position; this is a loaded stand result for a waist-only change, not an insertion posture.

### Correction of the 12a result (coordinator reading, checked by me with st.py-based FK on the 12a record)
- evaluator_truth_qpos50 IS in rack_log per tick from 14.70 s (in R3c, R5, R6, 12a; earlier ticks lack the key). My earlier statement that it is absent was wrong. COM relative to the foot midpoint (truth FK, left positive): -63 mm at 14.7 s; -73 mm at 15.7; -3 to -19 mm across the ramp (17.7 to 21.7 s); -13 to -36 mm in the hold (22.7 to 31.7 s). Last 5 s pelvis range 58.7 x 59.1 mm.
- The prediction FAILED on both parts. The robot did NOT stand without a step: the left foot moved up to 372 mm (x range) and the right foot 46 mm over the run, i.e. it stepped and pivoted around the right foot. First foot displacement (truth ankle links, from the 14.7 s start): left foot more than 10 mm at 18.16 s, right foot more than 10 mm at 21.51 s, right foot more than 20 mm at 24.27 s. The yaw turn began before the feet moved far: 0.6 deg at 14.7 s, 4.4 deg at 18.7 s, 18.9 deg at 21.7 s (end of the ramp), 64.6 deg at 31.7 s (about 4 to 5 deg/s in the hold, not slowing).
- Grip: the distance between part and hand is frame-invariant (329.7 mm at 14.7 s, 333.5 mm at 31.9 s, change 3.9 mm) but it is not the grip measure. The part-in-hand vector (hand frame, from part_pos, hand_pos and hand_quat) moved 9.89 mm over the run, steadily (coordinator reading reproduced). The part's rotation relative to the hand creeps steadily as well (0.04 deg at 15 s, 0.3 at 17 s, 2.1 at 25 s, 3.1 at 31 s). Retention issue: the part creeps in the hand in position and in rotation during the 12a hold; the creep is not explained yet.
- Steps from truth FK. An encoder-based foot-step detector is NOT built; the encoder-based step report is still open (D1).
- Correct statement: 12a is a loaded stand test with a changed waist that failed the 20 mm criterion, the robot stepped and turned (yaw), and the part crept in the hand.

### Amendment 12c (registered before the runs; DIAGNOSTIC; seed 9312; same ramp and W as 12a; same arm; 10 s hold)
Hypothesis (coordinator): with --sonic-ref live the changed waist is given to the policy as the reference, and the policy answers with a turn; the hold before that (old waist) was quiet.
- 12c-3 (CONTROL, run first): no waist change at all, hold 17.156 s after the capture (the same total as 12a's ramp plus hold). Waist held at its capture value (-0.27703, -0.05804, -0.08289), JSON hold_s 17.156. Prediction: the present hold is quiet for that long (yaw change below 5 deg over the 17 s).
- 12c-1 (changed waist, reference frozen): --settle-sonic-ref-frozen with the same W ramp (12a JSON) and 10 s hold. Prediction: yaw change over the 10 s hold below 5 deg (12a: about 45 deg in its 10 s hold).
- 12c-2 (only if 12c-1 does not stop the turning): live reference plus the existing yaw hold (--yaw-hold, environment TRIM_STAND_YAW_HOLD=1), not yet registered as a run.
- Code (this commit): the stand test now runs with --settle-sonic-ref-frozen; the JSON takes an optional hold_s (positive seconds, validated). Unit tests: 62 OK.
- The held waist for the control is taken from the R5 record at the capture (same seed, same posture); 12c-3 is therefore a control with a waist equal to the R5 held waist, not the 12a value, to within a few 1e-4 rad.
- W is only an example of a changed waist, not an insertion posture.

### 12c-3 RESULT (control: no waist change; hold 17.16 s after the capture; seed 9312; reference live; the only change is the hold length)
- Yaw change over the 17 s: 0.6 to 6.3 deg = 5.7 deg. Prediction (below 5 deg) MISSED by 0.7 deg; reported as missed.
- Pelvis range in the last 5 s: 6 x 5 mm; feet at most 8 mm. The control stood quietly.
- Reading (coordinator): the waist change causes the stepping and the turn seen in 12a (yaw 45 deg and feet stepping), not the hold itself.
- Part creep in the control (hand frame, rack_log part and hand poses, hand_quat): translation 7.5 mm over 17 s, components (+3.0, +3.5, +5.8) mm, rate 0.39 mm/s at 14.7 to 18 s, 0.42 at 18 to 22, 0.44 at 22 to 26, 0.47 at 26 to 31.9 (speeding up slightly, NOT slowing). Rotation of the part relative to the hand: 2.6 deg over the run, rate about 0.1 deg/s, steady.
- Finger error (7 finger joints): the mean at the start and the end differs by less than 0.005 rad, no yielding trend. Arm forces are small (max 2.6 N at the first joint).
- Solver: the bench sets opt.impratio = 50 and stick (the gate profile), per insert_bench Bench.__init__. Not changed.
- Which pads carry load, and per-contact forces: NOT in these records (no per-contact force log). Contact slip versus finger yielding: the finger error does not move, so yielding is not visible; the creep is in the part's pose relative to the hand, which needs per-contact data to attribute.
- Time from the settle capture to release in the present plan: no record reaches release. Run 3 (the only full plan record): insert from 42.71 to 45.41 s, after a 41.11 s planning hold; release comes after insert. So capture to insert end is about 31 s and release is later. At 0.4 to 0.5 mm/s the creep is about 13 to 14 mm by insert end, a rough extrapolation, not measured.

### 12c-1 RESULT (changed waist W = (0.20, -0.10, 0.20), SONIC reference frozen at the capture, 10 s hold; seed 9312)
- Yaw change over the 10 s hold: 55.3 deg. Prediction (below 5 deg) FAILED by a wide margin. The yaw range in the last 5 s is 24.8 deg.
- Pelvis: xy change over the hold (-347, -181) mm; last 5 s xy range 236 x 170 mm (12a: 59 x 59 mm). The body walked and turned.
- Attitude: max roll 3.5 deg, max pitch 4.2 deg. No fall recorded (fall_t None). Legs error up to 0.42 rad, arm error up to 0.009 rad.
- Reading: freezing the reference at the capture does NOT stop the turn. The turn is not only the policy answering the live reference; the changed waist itself drives it, with the reference fixed. The hypothesis that the reference is the cause is not supported by 12c-1.

### Amendment 12c-2 (registered before its run; DIAGNOSTIC; seed 9312; same ramp, W, and 10 s hold as 12a)
- The live reference (no frozen reference) plus the existing yaw hold (--yaw-hold: the policy-side heading held at the stand-start IMU yaw, environment TRIM_STAND_YAW_HOLD=1, read by StandLegs at construction).
- Prediction (written before the run): yaw change over the 10 s hold below 5 deg; pelvis last-5 s range below 20 mm.
- Reading rule: if the yaw hold keeps the heading, the turn is a heading error the policy corrects only with a hold; if not, the waist change itself makes the body unstable, and the next step is a different posture form (not a yaw hold).

### 12c-2 STOPPED (not analysed)
- Launched and stopped by me before its end (the yaw hold is only to be used after the cause is found; coordinator instruction). Its store holds an incomplete record; it is not a result and is not used.

### Amendment 12d (registered before the runs; DIAGNOSTIC; seed 9312; live reference; same ramp speed (0.10 rad/s peak); 10 s hold; one axis at a time from the held waist (-0.277, -0.058, -0.083))
- 12d-1: only yaw to +0.20 (roll and pitch held).
- 12d-2: only pitch to +0.20 (yaw and roll held).
- PREDICTION (written before the runs): one of the two turns by more than 20 deg in the 10 s hold; the other turns by less than 6 deg.
- Then 12c-2 (yaw hold) only on the case that turns.
- Offline alongside (no run): the time and the waist yaw value at which the first steps start in 12a and 12c-1 (about 17.5 to 18.7 s, waist yaw about -0.1 to 0), for the quiet-stance range asked by aacc98.

### 12d-1 RESULT (yaw only to +0.20; live reference; 10 s hold; seed 9312)
- Heading change over the 10 s hold: 1.5 deg (coordinator reading: 0.6 to 6.3 deg over the 17 s, 5.7 deg including the ramp, the same as the control 12c-3). Last-5 s yaw range 0.8 deg. Pelvis xy change (-1.3, 1.8) mm; last-5 s range 4 x 4 mm; feet at most 1.2 mm. Quiet.
- Pelvis y moved 5 to 51 mm during the ramp and stayed. COM relative to the foot midpoint -73 to -44 mm, so the stance became more even.
- Part in hand: 7.3 mm, same creep as the control.

### 12d-2 (pitch only to +0.20) : running. 12d-3 (roll only to -0.35; one ramp step, 0.10 rad/s; the insertion posture would need roll) : registered, prepared, to run after 12d-2.
- Prediction (12d): one of pitch and yaw turns by more than 20 deg in the hold, the other by less than 6 deg. Yaw alone (12d-1): 1.5 deg, quiet. So the prediction holds if pitch alone turns by more than 20 deg.
- If pitch is the trigger: 12d-4 (pitch only to +0.05) to find the limit.
- Pad log (--pad-log with --trace-part) is on for each further diagnostic run.

- Plan (coordinator): drop 12d-4 and 12c-2 for now. The insertion plan of aacc98b12cdf00d1b keeps roll and pitch at the hold and only turns the waist (yaw from -0.28 to +0.15 rad over about 5 to 8 s). 12e (that yaw motion together with the arm path in free space) is to be PREPARED after 12d-3, NOT started, and it needs the posture data from aacc98 after the coordinator confirms its clearances.

### 12d-3 RESULT (roll only to -0.35; live reference; 10 s hold; seed 9312; snapshot at 14.70 s; pad log on)
- Heading change over the 10 s hold: 2.3 deg (last-5 s yaw range 1.6 deg). Pelvis xy change (-6.8, 0.3) mm; last-5 s range 2.7 x 1.8 mm. Attitude max roll 3.6 deg, pitch 0.8 deg. No fall recorded. Arm error max 0.005 rad, legs error max 0.48 rad.
- Roll alone does not turn the robot. Yaw alone (12d-1) is quiet, roll alone (12d-3) is quiet, pitch alone (12d-2) turns about 11 deg with steps. The full changed waist (12a, 12c-1) turns 45 to 57 deg.
- Snapshot: the snapshot in the store of the 12d-3 run (sent to the snapshot agent). Check: the 14699 ticks before 14.70 s match the 12c-3 control exactly (zero difference in pelvis, torso, part, hand, arm_ctrl and finger fields).
- Snapshot agent (report): restored into the replay model (state size 1453, t = 14.70 s); all four contacts present with forces close to the pitch-only reference. With non-finger joints pinned, the part loses grip support within 0.3 s, so the pinned fixture is not validated; no factors run. Result in TOLERANCE_NOTES.md (commit 06e7629f).

### 12e (PREPARED, NOT RUN)
- Yaw motion (waist yaw from -0.28 to +0.15 rad over about 5 to 8 s; roll and pitch at the hold) together with the arm path in free space. Needs the posture data from aacc98 after the coordinator confirms its clearances. Template JSON prepared (not a run): waist [0.15, -0.058, -0.083], arm entries pending.

### Corrections to the 12d-3 and 12d-1 notes (coordinator reading, checked)
- 12d-3 (roll only): no turning, one foot adjustment. The left ankle moved 41 mm between about 16 and 19.5 s, during the roll ramp, and then stayed (last 5 s: 1.4 mm at most; right ankle 0.8 mm over the run). The 40.6 mm figure is the whole-run range, not the last 5 s. Heading change over the 10 s hold 2.3 deg; over the full 17 s after the capture 5 deg (the control's figure).
- The sentence "the quiet waist yaw range is at or below about -0.11" in the step-timing paragraph does NOT follow. 12d-1 held yaw +0.20 quietly for 10 s with yaw alone. The first foot movements at waist yaw -0.06 (12a) and -0.11 (12c-1) happened while pitch was changing at the same time, so they do not give a yaw limit.

### Amendment 12e (released by the coordinator; registered before any run; NOT RUN: the arm posture data is not yet received)
- Posture (coordinator): pelvis x -0.45, y 0, yaw 30 deg, z 0.775; waist yaw -0.28 to +0.15 rad during the insertion; roll and pitch at the hold values. The arm joint values per knot come from the stance study (agent aacc98) as JSON; NOT yet received, so nothing is built or run.
- Coordinator's offline clearances: hand 12.1 mm, wrist 12.7 mm, part 6.8 mm during the insertion; no self contact.
- Sequence: raised hold; slow approach to knot 0; insertion; set-down; release point WITHOUT opening the hand; the path backwards; 3 s hold. Planned times about 4.9 s. Seed 9312; --pad-log on.
- Free space: the rack is non-colliding, as in the earlier diagnostic, but the motion is kept at the planned pose for evaluation.
- PREDICTION (registered before the run): heading change below 5 deg; no step (feet below 10 mm); pelvis motion below 15 mm during the insertion.
- Measurements (truth, evaluation only): pelvis and heading in each stage; wrist error in the RACK frame against the plan, split into arm tracking, pelvis motion and part rotation in the hand; the smallest clearances the actual motion would have against the real rack, by replaying the recorded states with the rack collision geoms. That last number decides whether the run uses the colliding rack.
- Launch gate as always: two readings of at least 20 GB free, at most 2 engine or bench processes, load below 50.

### 12e: posture file v2 approach clearance check (NOT met; 12e NOT started)
- posture_12e_v2.json: 472 samples at 0.04 s, approach 3.0 s, pause 1.0 s, path 7.45 s, total 18.9 s; max joint speed 0.97 rad/s, max waist yaw rate 0.074 rad/s. No clearance field in the file.
- Coordinator condition: approach clearance to the body above 20 mm before the run. Measured by me (robot geoms, planned pelvis pose x -0.45, y 0, z 0.775, yaw 30 deg; approach samples 0 to 3.0 s; legs taken from a candidate-1 row): right shoulder roll link against the torso link, -2.6 mm at the start of the approach and -13.2 mm at 2.96 s (signed; negative = penetration). The condition is NOT met.
- Caveat: the legs are approximate (candidate-1 row); the shoulder and torso geometry is the arm's own. The shoulder-torso overlap is the limit for the approach as written.
- Decision: 12e is not started. The approach must be re-planned (or the shoulder roll kept away from the torso) and re-checked before a run.
- Builder for posture sequences (approach, pauses, knots, return on the same path): sequence_spec and sequence_segments, flag --settle-sequence JSON (steps of stand ramp or stand hold, right arm and waist, speed limit 1 rad/s). 66 unit tests OK.
