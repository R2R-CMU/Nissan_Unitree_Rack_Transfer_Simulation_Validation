# Docking controller notes (append-only)

## 2026-12-22, item 1 diagnosis (no code change, no simulation run)

Base commit e79ed9dad, branch dev/dock-one-controller.

Forward command on the destination approach (navigation.py DestApproach._walk, about lines 928-936):
- Creep branch: when range + goal[0] < CREEP_ZONE_M (0.25 m), vx = CREEP_VX = 0.20. Exactly at the threshold, not under it.
- Profile branch (range + goal[0] >= 0.25 m): vx = min(0.32, 0.15 + 0.45 * (ex - 0.065)). At ex = 0.25 this is 0.233, so the profile is never under 0.20 in its own branch.
- So the 0.20 command comes from the creep value, and the profile does not dip under 0.20 (the brief's "profile" hypothesis is not the cause).
- Body frame: twist = [vx cos(yaw) + vy sin(yaw), vy cos(yaw) - vx sin(yaw), wz]. At yaw 15 deg, vx = 0.20 projects to 0.193 body-forward. The projection is small at the yaw seen in the fold-on run (dest log yaw about -0.5 deg), so it does not explain that run.
- Carry overrides (carry.py 250-252) apply only when TRIM_DEST_BRAKE_LEAD or TRIM_DEST_CREEP_VX is set. Neither is set in the fold-on run configuration.

Fold-on run ctl-s9001-fold-on (the fold-on store of the item 1 traces), from dest_log.json rows:
- Range falls 0.77 to 0.64 m in 2 s, then hovers 0.615 to 0.655 m for 3 s while the lateral error swings 0.08 to 0.15 m. The "Approach timeout" comes at 5.6 s.
- The stall is in the lateral error and the stop, not in a forward command below 0.20.

Open point: the old ctrl_log.json and dest_log.json do not record the commanded vx (vx and vy were added to the controller log only in e79ed9dad). The claim "forward commands under 0.20" in the brief cannot be checked against these traces. The body-frame command at the creep value is 0.20 with a lateral command on top, so the realised forward motion may be lost to the combined command rather than to a lower vx. Needs a logged run with vx to settle.

Consequence for item 1: no profile fix is supported by the traces. Candidate: a creep value a little above the threshold (0.22 to 0.25), which is a parameter to measure, not a fix to assume.

Seeds: the insert_tail_study notes use 9201 to 9245, 9301 to 9342, 9351 to 9405, 9501 to 9530, 9981, 503 to 788 and 1000 to 1600 in places. Fresh seeds need a check against every store and JSON before the registration, not only NOTES.md.

## 2026-12-22, item 7: registration text (for main approval, NO run started)

Scope: docking controller TRIM_ONE_NEW, development seeds only (no held-out seeds).

Arms (paired, same seeds):
- Baseline: TRIM_ONE_CONTROLLER=1 (TRIM_ONE_NEW unset).
- New: TRIM_ONE_CONTROLLER=1 TRIM_ONE_NEW=1.
Seen seeds: 7, 9001, 9202, 9312 (used before; development).
Fresh seeds: 9621, 9622, 9623, 9624, 9625, 9626. Checked: seed-context grep over validation/, trimstack/ and the job notes shows no use. 9601 to 9620 are NOT fresh (reserved by the 39al pre-registration), so they are excluded. Held-out seeds (569, 611 to 615, 641 to 645, 701 to 759, 763) are excluded.

Primary measure: window accepted at rest AND a placement plan found from the fresh base estimate (item 3).
Pass limit: at least 5 of the 6 fresh seeds meet the primary measure, and lost parts (carry.lost_part) no more than baseline on the same seeds.
Secondary (reported, not gated): approach timeouts, final lateral and yaw at dock-ready (evaluation truth only).

NOT READY TO RUN. Blocking gaps in the build:
1. Item 3 is a gate only (fresh_fit). It is not wired into the placement stand, so "a placement plan found from the fresh base estimate" cannot be measured yet.
2. Item 1: the creep speed 0.28 and walk clock are in, but brake lead at 0.28 m/s is not measured (needs the a50 stopping data).
3. Item 2: spec loader exists, not wired into carry.py.
4. Item 4: yaw planner exists, not wired. Lateral and range steps are not built (a50 table not delivered).
5. Item 5 (offline path check of the 0 to 20 deg heading goal) is not built.

Recommendation: approve the registration text now, but run only after items 3 and 2 are wired and item 1 brake data is in. Up to three unloaded debug runs are allowed after items 1 to 3 are built, as the coordinator stated.

## 2026-12-22, item 7: registration text v2 (responds to the coordinator's six changes; NO run started)

Arms (paired, same seeds, same goal file in both arms):
- Baseline: TRIM_ONE_CONTROLLER=1, TRIM_ONE_SPEC=<goal file>, TRIM_LEFT_FOLD=1, TRIM_ONE_NEW unset.
- New: the same plus TRIM_ONE_NEW=1.
- Goal file: one file, named and hashed in the registration before the run; the same file in both arms (TRIM_ONE_SPEC).
- Left arm: TRIM_LEFT_FOLD=1 in both arms until the rest posture is chosen (a2c20b584b4d66584 is working on a posture with no self-overlap). A later posture change means repeating this test.

Seeds: seen 7, 9001, 9202, 9312 (development). Fresh, in order: 9621, 9622, 9623, 9624, 9625, 9626. Replacements, in this order, for runs that lose the part before the approach: 9627, 9628, 9629, 9630. 9601 to 9620 are reserved (39al). Held-out seeds (569, 611 to 615, 641 to 645, 701 to 759, 763) are excluded.

Admission: the part is in the right hand at the start of the approach, in both arms. A run that does not have the part there is not admitted and is replaced by the next seed in the replacement list.

Primary measure (per fresh seed, both arms):
(a) the window is accepted at rest in the placement stand: hold_judge, a hold of at least 10 s after dock-ready, window scored at the END of the hold, base motion over the hold reported (the kick after dock-ready was never measured with the continuous controller);
(b) a placement plan is found from the fresh base estimate, checked OFFLINE from the recorded fresh base fit with ONE fixed in-hand pose: the nominal in-hand pose of the grasp named in the registration (grasp id to be named by main before the run; the same in both arms). In-hand refusals (the in-hand estimate refused, 43 of 78 docks in earlier runs) are counted separately and do not enter (b).
Pass: at least 5 of the 6 fresh seeds meet (a) and (b), and lost parts (carry.lost_part) no more than the baseline on the same seeds.
Secondary (reported, not gated): approach timeouts, final lateral and yaw (evaluation truth only), base motion in the hold.

Planner check (point 2): (b) uses the policy's own placement planner (tplace.plan_insert). That planner's reach table spans only +-8 deg of heading, and its insertions touched the rack in earlier runs. BEFORE the run, test whether it can plan at the target heading at all. The new insertion paths belong to the stance study (far stance x -0.54), and the target (heading 0 to 20 deg, tolerance box) is still to come from a new agent. Until then the target is a parameter, not a value.

NOT READY TO RUN. Status of the build:
- Item 1: creep 0.28, walk clock, lateral dead band (commit 629165af1). Brake lead at 0.28 m/s is NOT measured; it stays at 0.06 until the stopping data (a50) arrives.
- Item 2: TRIM_ONE_SPEC wired into carry.py, both arms (commits 356b564d3, 298dee67d). Not run.
- Item 3: hold_judge implemented (pure). NOT wired into the placement stand, so (a) cannot be measured yet.
- Item 4: yaw planner implemented, not wired. Lateral and range steps: NOT built (a50 table not delivered).
- Item 5 (0 to 20 deg heading path check): NOT built, waits for the stance-study target.
- Item 6 (reviewer on the delta): running; findings will be addressed before the next commit.

## 2026-12-22, item 7: registration text v3 (coordinator decisions; NO counted run)

Grasp (point 1): the in-hand pose for check (b) is the nominal pose of grasp part1-83-66784-c80. Checked from the run files: the walks of seeds 7, 9001 and 9202 (the first trace store, ctl-s7-on, ctl-s9001-on, ctl-s9202-on) and the fold runs (ctl-s7-fold-on, ctl-s9001-fold-on) all hold candidate part1-83-66784-c80. No other grasp is substituted.
Limit of (b): (b) says "the docking pose is plannable with a nominal grip". It does NOT show that the part can be inserted, because the real part rotates 7 to 13 deg in the hand on the way.

Admission and replacement (point 2): admission is per PAIR. If one arm loses the part before the approach, that seed is dropped from both arms and replaced by the next seed in the list (9627, 9628, 9629, 9630, in this order). The lost run is reported anyway, with its arm. If the replacements run out, the test ends as INCOMPLETE, not as passed.

Lost parts (point 3): report parts lost BEFORE the approach per arm, next to the parts lost AFTER it, so that admission cannot hide a difference between the arms.

Planner check (point 4): before anything that costs simulation time, check offline whether tplace.plan_insert can plan at the TARGET heading (0 to 20 deg, tolerance box). The target is not in yet (agent a790c60ca9060e078 sends the table from the stance study). If plan_insert cannot plan at that target, check (b) has no meaning and is replaced by a tolerance box from the stance study. Until the target arrives, the target is a parameter.

Changes from v2 that stand: one goal file in both arms (TRIM_ONE_SPEC); TRIM_LEFT_FOLD=1 in both arms (repeat if the left posture changes); rest judged in the placement stand (hold_judge, 10 s, window at the end, base motion reported); the in-hand pose for (b) is the one above.

Status at commit 8d95d246a: item 1 (629165af1); item 2 (356b564d3, 298dee67d); item 3 stand wiring (8d95d246a, not yet run); item 4 yaw planner (not wired); item 5 not built; lateral and range steps not built (the a50 table is not delivered); brake lead at 0.28 not measured (debug runs queued).

Debug runs (coordinator approval; seeds 7 and 9001 only, no fresh seeds): three debug runs from a frozen snapshot of 8d95d246a (git archive, not a worktree), through the simgate gate: dbg-s9001-new, dbg-s7-new, dbg-s7-base. Stores are fresh mktemp directories; the list is in the job scratch folder. These are debug runs: no pass claim, and they do not count toward the registered test.

Repository hygiene (found while writing this): MUJOCO_LOG.TXT and NEXT_AGENT.md are tracked in the repository since commit 2993fd2fc (not added here). The brief says MUJOCO_LOG.TXT must never be committed; flagged to main, not removed. Earlier notes in this file (commit b86546b04) contained one store name; reworded in this commit, history not rewritten.

## 2026-12-22, debug status (after b4b39cb3a; no counted run)

- ONE_STOP_DIST_M = 0.11 is an UNVALIDATED start value from one walking-mode settle (brake first logged at range 0.543, rest plateau at 0.46). It is not a zero-twist stop. Several zero-twist stops at 0.28 m/s are needed before any counted run (log the range at the halt tick and at rest).
- Open: with a 0.11 lead, a base resting with ex between the window tolerance and 0.11 m gets no forward command: the retry servo caps vx at 0.15 and the sanitizer zeroes it, and the walk brakes again at once. Retries are unavailable for range errors until the walk-back exists.
- Open: the retry servo sends almost nothing under the flag (lateral dropped, yaw only above 0.25 rad). Pure lateral or yaw misses use up their retries without correction.
- Open: the walk-level test for the zero settle twist and the lead selection is not written; test_dock_new checks the constant only.
- Open: run_record.py reports brake_hold and BRAKE_HOLD_VX under the flag although the hold is bypassed. The DOCK_NOTES line saying the lead stays at 0.06 is out of date.
- Open: twist_raw is not saved in any log (Mission.step drops info); _hold_command in approach.py sends zeros without updating twist_raw.
- Open: the sanitizer uses abs(vx), so a backward request of 0.20 or more is admitted. The brief said forward; confirm whether backward is intended.
- Refused under the flag (commit with this note): creep below 0.22 m/s (a 0.20 command is zeroed after yaw rotation), TRIM_DEST_LAT_FLOOR and TRIM_DEST_BRAKE_LAT_FLOOR above 0, TRIM_DEST_TWF and TRIM_DOCK_REAPPROACH. The creep check reads only the env variable, so a plain Mission at its class default of 0.20 is not caught.

## 2026-12-22, closed-loop test of the flagged walk (kinematic plant; NOT robot evidence; no counted run)

- Harness: trimstack/test_dock_loop.py runs the real DestApproach._walk against a stub network and a first-order plant (stopping distance from the commanded speed, yaw realisation 0.6, optional standing drift, gait swing on the lateral measurement, optional lateral bias per metre and start shift). Truth is used only in the outcome record.
- Flag off: command sequences pinned to hashes recorded before the flag-on walk (test_flag_off_sequences_are_pinned). Flag-off output identical to 8e62e0507 on the nine scenarios.
- Flag on, nominal plant (9 scenarios, y0 -0.15/0/0.15, yaw0 -5/0/5 deg): 6/9 in window and transitioned; yaw gain 0.3: 2/9; yaw gain 0.8: 7/9; standing drift 0.026 rad/s: 0/9 (the rest rule cannot be met without the heading hold).
- Start shift (recording: -77 mm seed 7, -96 mm seed 9001, both in the first steps): flag on, -0.08 and -0.10 m: 3/9; with an aim offset of 0.09 m (acts only in the first 0.5 s): still 3/9. Steering authority in the model is too low to remove a 0.08 m start shift, so the aim value does not fix it here. Its value (from the a50 table) is not in yet: ONE_AIM_OFFSET_M = 0.
- Walk-back and retries: the walk-back runs, re-approaches, and stops at the cap (60 s total, 3 attempts). Retries cannot fix a range miss, since each attempt reuses the same unvalidated lead.
- Open, from review: a retry has only about 0.33 m of run and the heading blend reaches 0 only at the brake, so y0 -0.15 cases fail after three retries; stop lead 0.11 is not measured at zero command for other speeds (linear in speed is an assumption); heading hold from the brake is not built (item 4 yaw reference not wired); the approach has no lateral authority beyond the heading.
- Seeds: none used. No counted run.

## 2026-12-22, debug runs of the flagged walk (frozen 2fa77794c; seeds 7 and 9001; debug, no pass claim)

- dock2-s7-new-r1: carry failed, "Dock window not reached after retries". Three walk backs, each re-approached (walk back done at range 0.95 to 0.97). Base at rest x -0.47, y 0.002 (goal 0.0725: lateral 70 mm short), yaw 5.5 to 5.9 deg. No reference shift fired (the lateral miss blocks it). Part lost (fault part_floor 211912 frames).
- dock2-s9001-new-r1: carry failed, "Dock window not reached after retries"; the same three walk backs. Part lost (part_floor 121035 frames). Base at rest near y 0.04 to 0.10 across the attempts.
- Model against recording (seed 7): coast after the brake about 0.11 m, rest at about 0.47 m range: the model's lead matches. Lateral: a start shift of about -0.10 m within 1 s of the walk start, then no lateral correction (the model also gives little lateral correction). Yaw at rest 5.7 deg, not in the model's drift range (the hold was active).
- Part loss before or during the approach was not diagnosed. It must be checked before any further run counts.
- The unloaded a50 table (unreviewed): start shift about +20 mm at 0.5 s, then -70 to -90 mm at 1 s, right foot first in all runs; the two recordings agree (right knee moved about four times the left in the first 0.5 s).
- Lateral command: TRIM_ONE_LAT (default off) allows 0.25 m/s and above; not in the frozen runs (commit 87a70a6af is after 2fa77794c).

## 2026-12-22, build status for the carry agent (flag TRIM_ONE_NEW; development seeds; single runs; NO counted run; registration v3 NOT updated)

Brake lead (measured, coordinator request). Seven held stops at 0.28 m/s from the dbg-* runs and the two dock2 runs, cut at the part loss (stops2.py in the job scratch):
- True base displacement from the brake tick to rest (along the approach): seed 7, n=3, mean 0.064 m (sd 0.016); seed 9001, n=4, mean 0.052 m (sd 0.015). Pooled mean 0.057 m, sd 0.015.
- Logged range drop from the brake tick to rest: seed 7 mean 0.114 m (sd 0.023); seed 9001 mean 0.082 m (sd 0.012). Pooled 0.096 m.
- The logged drop is larger than the true displacement by about 0.03 to 0.05 m, which fits a range latency of about 0.2 s at 0.28 m/s (stale range at the brake). The lead acts on the logged range, so ONE_STOP_DIST_M is set to 0.096 (was 0.11), flag-gated. Test updated.

Leg-2 stand (item 1a). The stand before the approach walks to goal_dest[1] + ONE_LEG2_SHIFT_M. Default 0.10 under the flag (coordinator: six 0.28 m/s starts give a sideways change of -0.106 m mean, sd 0.03, before the brake), 0 with the flag off. The shift is a parameter (TRIM_ONE_LEG2_SHIFT). Not yet tested in a run.
- Turn commands in the first 1 s add up to 0 to 4 deg (coordinator, six starts), so steering cannot remove about 0.1 m. The shift must come from the start point.
- The second approach of dock2-s9001 started from a walk back had no shift (+2 mm after 1 s, +42 mm at the end). The shift looks like a start-from-standing effect. The gentle retry (below) restarts from rest, so the shift will apply to the retry too; the retry aim is not yet corrected for it.
- Turn point at 1.2 to 1.4 m (item 1b): NOT decided. Geometry from the layout: slot rows at x = 0 (rack front), y 0.2475 to 0.9525 in six columns, pitch 0.1416 m, part length 0.824 m. A turn at 1.2 to 1.4 m is 0.25 to 0.45 m beyond the walk-back end (0.95 m). Clearance of the held part and the left arm while turning, and the head camera view of the rack at that range, are NOT checked (no contact model run). No parameter added for the turn point.

Gentle retry (item 2). After a walk back (done at range 0.95 m), the forward command waits: rest_gate holds zero until the policy-side quiet check (rates under 0.2 and gyro under 0.1) has held for 2 s, at most 6 s (ONE_BACK_REST_S, ONE_BACK_REST_MAX_S). This is NOT the full rest rule of _rest_done; it is a quiet check on the policy side. Retries under the flag capped at ONE (ONE_MAX_RETRIES = 1). Unit tests pass (63 tests, flag-off pins included).

Loss runs (item 3): grip analysis by a separate read-only agent, pending. The loss is sudden in the data at 0.24 s sampling: seed 7 part-to-pelvis distance 0.493 to 0.580 m within 0.24 s at the turn command (0.28 forward, wz 0.16); seed 9001 part z drops from -0.127 to -0.346 m within 0.24 s, about 0.6 s after the brake at 56.4 s. Finer analysis is with the agent.

Loco reference (offline, not the loaded gain): validation/insert_tail_study/yaw_step_curve_20261220.json in the dock-steps worktree (frozen harness 61ddb948, seeds 9401 and 9402, n=2, proxy 1.32 N wrist load and unloaded): realised yaw fraction 0.64 to 0.70 at wz 0.1, 0.55 to 0.59 at 0.2, 0.54 at 0.3, 0.77 at 0.4 rad/s. Not the part-loaded gain. The aa0f2643a8036e43f rough gain of +0.5 (blocks at 0.01 to 0.03 m/s) is NOT used.

Yaw gain for the model: still the 0.3, 0.5 and 0.8 cases until aa0f2643a8036e43f sends a valid 0.28 m/s loaded gain (its control run was invalid, INVALID by the 1.5 m clearance rule).

Open: the launcher copy (run_dock3.sh, frozen path dock3/frozen3) is prepared but no run has started. The reviewer on the uncommitted diff and the grip analysis are running; results to be applied before any commit or run.

## 2026-12-22, part-loss monitor wiring (TRIM_PART_MONITOR, default off; development runs only)

- Merged dev/loss-monitor (1ec81a6fe) into this branch as a merge commit (no rewrite).
- navigation.py: Mission.step is now a flag-gated wrapper around _step_core. With the flag off the wrapper returns the core result unchanged (the walk and command pins still pass, 84 tests with the monitor tests). With the flag on: the reference is the first 1.0 s of the mission (only walk stages count: approach_s13, leg2_skill, dest_approach); the monitor acts only in those stages; on alarm the mission fails with the stop reason 'part lost at <t> s (part monitor: ...)' and an event 'part lost (monitor alarm)'. The whole-body action is NOT zeroed (zero torque would drop the arms); the failed stage ends the run, so the walk stops with the run.
- Not done: the station does not show the alarm yet (the alarm is in the mission events and in part_alarm; the run record does not read it). No re-reference after the raise; the monitor is silent during the insertion by design.
- Offline scorer (validation/insert_tail_study/loss_monitor_score.py, the same frozen rule) on the existing runs: loss dock2-s7-new-r1 alarm at 58.24 s, 0.20 s before the 15 cm drop (drop at 58.44 s); loss dock2-s9001-new-r1 alarm at 56.90 s, 0.22 s before the drop (57.12 s). Kept dbg-s7-new-r1, dbg-s9001-new-r1, dbg-s7-new-r2, dbg-s9001-new-r2: no alarm.
- Caveat: these are development seeds (7 and 9001), the seeds the rule was picked on (LOSS_NOTES section 3 and 4). They do not test the rule. The unseen-run figures in the monitor notes are the independent part.

## 2026-12-22, grip analysis of the two loss runs (read-only, single runs, development)

- The loss is one event: about 0.3 to 0.4 s from the first part rotation to the 15 cm drop; the part pose before the collapse matches the four kept runs within about 1 deg and 1 cm; the walk-stop shifts are 1 to 11 mm.
- Finger command sum (right hand, 7 motors): the declines start 0.5 to 0.7 s (seed 7) and about 1.6 s (seed 9001) before the collapse; the kept runs stay at 1.25 to 1.30 N m. These are COMMANDED torques (the actuator gain is 1, force equals the clipped command, no clipping in the windows), not measured grip force.
- Both loss runs had one back walk (-0.25 m/s), with the forward command following after one zero sample (0.04 s). The kept runs had no back walk. The back walk is a difference between the loss and kept runs, one case each, so not a cause.
- Keeper stops: "Rest not reached within 10 s" (two) and "Dock window not reached after retries" (two). The keeper end drifts were 11 to 12 deg and 33 to 36 mm, above the 3 deg and 5 mm dev gate; "kept" means the part was held, not within gate.

## 2026-12-22, part-monitor wiring fix (review of d86902a78)

- Blocking bug in d86902a78: the monitor read navigation's own hand torques, but carry.tick overwrites the hand slots after nav.step, so the monitor did not see the command that is sent. Fixed: Mission.part_watch is called by carry.tick on the FINAL tau (after the placement or pick law). The reference starts at the first carry tick and is taken in every stage.
- On alarm the navigation stage becomes 'failed' and the stop reason is 'carry failed: part lost at <t> s (part monitor: ...)' (carry._place_reason reads nav.part_reason).
- Offline alarm times above were computed from the sent command in the bus file (the policy-side torques that were sent), not from the wiring; the wiring itself has not been run in a simulation.
- Test: trimstack/test_part_watch.py (synthetic reference and collapse; flag-off no-op; no action outside the walk stages).
- Re-review (c0f5e230c): the failed walk stage now reports nav.part_reason (carry.py stop line). Gap, stated not fixed: the carry posture phase (about 1.5 s) returns before nav.step, so the monitor's reference starts at the first walk-tick call, not at the carry posture sample used by the offline scorer; about 2.5 s of the carry is not monitored. The run record gets the stop reason only (no separate event in carry.events).

## 2026-12-22, walk-back retry off for loaded docking; first-approach runs; rest-heading check

- ONE_MAX_RETRIES = 0 under the flag (coordinator decision). After one approach outside the window the run stops with 'Dock window not reached after retries'. The walk-back code stays and is tested with the cap set to 1 in the loop tests.
- Development run dock3-s7-new-r1 (single run): part lost at 60.8 s, 1.5 s into the retry's forward walk, after the gentle return and 5 s rest. Three of three retries lost the part; the first approaches lost none. The retry did not improve the rest pose (range 0.476 to 0.492, lateral 0.065 to 0.063, heading 0.070 to 0.067 as logged).
- Rest heading against truth (trajectory pelvis yaw, single runs): the heading value in dest_log does not change while the base stands (it is the last fit; 0.064 in dock2-s7, 0.112 in dock3-s7, -0.043 in dock2-s9001), so it is NOT a live estimate at rest. Truth yaw at +1 to +5 s after the brake: dock2-s7 +0.02 to +0.11 rad (four approaches), dock3-s7 +0.02 to +0.07 rad, dock2-s9001 about -0.01 rad after an arrival of -0.16 rad. The seed 7 rest drift is real in truth but swings about 0.03 rad between samples; seed 9001 does not show it. No unloaded standing run exists to say whether it is load or the hold; no aim offset is set.
- TRIM_ONE_PRE_STAND_S (default 0, flag-gated): standing time before the first approach, for the grip test (for example 12 s). The monitor acts while standing (the stage is still leg2_skill).

## 2026-12-22, grip test run A and first-approach table (written before the run starts)

- Run A: dock4-s7-stand12-r1, frozen ace50c3b8, seed 7, TRIM_ONE_NEW=1, TRIM_PART_MONITOR=1, TRIM_ONE_PRE_STAND_S=12, default grip. Run B is done by the grip-test agent (dock3 configuration, TRIM_CARRY_GRIP_EFFORT=1 floor); run A is NOT run by that agent.
- PREDICTION (written before the start): if weakening grip over time is the cause, the part is lost in this first approach; if the part is kept, the retry itself matters. Start pose and commands are reported next to dock3-s7 (standing 12 s also changes the start heading).
- Dock run dock4-s9001-first-r1: first approach only (retry off), monitor on, default parameters.
- First-approach table, truth yaw from the trajectory (rad), at the first brake and +1, +3, +5 s:
  - dock2-s7-new-r1 (first approach, brake 48.82 s): arrival 0.039, +1 0.078, +3 0.108, +5 0.074.
  - dock3-s7-new-r1 (first approach, brake 46.92 s): arrival -0.002, +1 0.037, +3 0.065, +5 0.048.
  - dock2-s9001-new-r1 (first approach, brake 46.02 s): arrival -0.163, +1 -0.089, +3 -0.009, +5 -0.017.
- The estimate heading in dest_log does not update at rest (0.064, 0.112 and -0.043 are the last fits): NOT used.
- Candidate heading aim from these three first approaches: mean of the +1 to +5 s truth yaw is about +0.033 rad with a large spread (sd about 0.06 rad; the seed 9001 sign is opposite). Candidate aim -0.033 rad, available as TRIM_ONE_GOAL_HEADING_RAD (default 0, NOT set in any run here). Not repeatable enough to freeze.

## 2026-12-22, offline answers on the end of leg 2 (no new run; single runs; development seeds)

1. Source of the leg-2 end error. At the start of the final approach, truth y and the rack-fit lateral agree (within about 10 mm). The leg-2 stop, however, is judged on odometry (walk_to_y): odometry minus truth in y at the approach start is -0.33 m (dock4-s9001), -0.09 m (dock2-s9001), +0.11 m (dock3-s7) and -0.04 m (dock2-s7). So the planned end point is reached in odometry, not in truth; the sideways walk and the turns make the odometry drift. The leg-2 end error is therefore odometry drift, not the planned end point or the start shift alone. The pre-shift of 0.10 m moved dock4-s9001 further off (lateral 0.348 at the start, against 0.204 and 0.106 in the other runs); the sign of the drift differs between runs, so no constant pre-shift is correct.
2. Kinematic steering check (trimstack constants: pure pursuit, look-ahead 0.40 m, PP_KP 1.2, PP_WMAX 0.32, brake lead 0.096 m, heading blend over the last 0.3 m; yaw gain 0.65, 0.80, 0.95; no gait, delay or contact; not fitted to recorded walks). Start cases: lateral -0.35 to +0.35 m, heading -10 to +10 deg. In window at the brake (3 cm, 3 deg): walking distance 0.36 m, 3 to 7 of 75; 0.80 m, 11 to 19 of 75; 0.90 m, 15 to 23 of 75; 1.30 m, 31 to 63 of 75. The largest start lateral error that ends in window with zero heading (gain 0.80): 0.04 m at 0.36 m, 0.07 m at 0.80 m, 0.09 m at 0.90 m, 0.26 m at 1.30 m. A 0.35 m start error is beyond the steering authority at any distance tested. Conclusion: decide the lateral before the forward approach, from the rack-fit lateral (not odometry), and back out with steering when the error is above about 0.1 m; a 1.3 to 1.4 m end would help only with errors up to about 0.25 m.
3. Time budget (phase labels of the runs): Settle at source 0 to 0.6 s, close 5.3 to 5.8 s (grasp), hold for visual check 11 to 18 s, carry posture 18 to 19.5 s, carry walk 19.5 s to the first approach start (43.4 s in dock4-s9001, 45.3 s in dock3-s7), first approach about 6 s to the brake. Grasp to brake of the first approach: about 37 to 40 s. The losses in earlier runs came after 56 s of run time (about 36 s into the carry walk). Candidates to cut: the 7 s visual-check hold (before the carry, not measured here), the leg-2 stop and turns (their duration is not separated in the phase labels). Not decided.
4. Sideways (vy) command: not decided; waits for aa0f2643a8036e43f's measurement.
- Preliminary loaded yaw gain (aa0f2643a8036e43f, one seed, seed 7): 0.79 to 0.96 by two methods (band 0.65 to 0.95). Used only as the band of the kinematic check above.
- No new contact run; the steering change above is NOT implemented (it needs the decision of the coordinator: closed-loop leg-2 stop on the rack-fit lateral, and a back-out threshold near 0.1 m).

## 2026-12-22, correction and answers to the tag, gate and time items (no new run; flags default off)

CORRECTION of the earlier line "Three of three retries lost the part". The three retry losses are real (dock3-s7), but they came late in the run: their slip (truth, in-hand displacement and rotation against the 19 s reference, tmp/lead/drift.py, truth only, not reviewed) grows with run time in EVERY run, with or without retries. dock3-s7 was at about 26 mm / 9.5 deg at its first brake (47 s) and at about 30 mm / 10.8 deg when the retry lost it (60.8 s). The slip curves of the other runs follow the same time course: dock2-s7 29 mm / 10.5 deg at 57.6 s then lost; dock2-s9001 about 28 mm / 10.3 deg at 55.7 s then lost. The stand-12 run (dock4-s7-stand12-r1) carried 31 mm / 11.2 deg at 62 s and KEPT the part, so the losses are not a fixed threshold at 30 mm / 11 deg. The retry losses are confounded with run time; the earlier finding that the retry itself causes the loss is withdrawn.

Slip table (mm / deg, truth): 24 s 8 to 9 / 3.0 to 3.4 in all runs; 44 s 22 to 24 / 8.3 to 8.7; 49 s 24 to 26 / 9.1 to 9.5; 54 s 26 to 28 / 9.6 to 10.1; 58 to 60 s 29 to 31 / 10.4 to 10.9; loss at 57 to 61 s when the 15 cm drop starts (displacement above 0.45 m).

1. Tags. The only tag code is trimstack/start_tag.py: a start-check board on the SOURCE rack base panel (front face x = 0, y 0.174 to 1.026, z 0.400 to 0.514 m, pair160 layout, 36h11). The nominal workcell files have no tag on any rack (the tags appear only in the scene variant that start_tag builds). So the destination rack has NO tags in this configuration. No recorded per-tick head RGB exists for leg 2 (frames.npz stores tick times only; sensors.npz rgb only at the end), so the detection range and the lateral and heading error at detection cannot be measured offline. Proposal: a board on the destination rack base panel, same design as start_tag (flush on the front face, z 0.40 to 0.51 m, below the head camera view), with its y band set from the destination slot layout (dest slots y 0.2475 to 0.9525 in the layout data). Tags on racks only, never on parts. A recorded-frame run is needed to settle detection range with the folded arm.

2 and 3. Leg-2 gate and goal (kinematic model, pure pursuit with the flag constants, gain 0.65 to 0.95, walk 0.69 m from the leg-2 end at range 1.30 m to the brake at 0.606 m). Largest start lateral error that ends in window (3 cm, 3 deg): with start heading 0 deg 0.055 to 0.070 m; with 3 deg 0.050 to 0.060 m; with 6 deg 0.035 to 0.055 m (worst at gain 0.65). The proposed gate of 0.08 m and 6 deg is NOT correctable at gain 0.65 or 0.80 (0.035 to 0.055 m reachable). Proposed gate: |lateral| at most 0.035 m and |heading| at most 3 deg, checked before the final forward walk; outside the gate, back out with steering once before the approach. This is the model's number, not a run.
Code finding: the rack-fit lateral (y_vis_last) is set only during a vis_back target-range back-walk (navigation.py 1476 to 1490). There is NO lateral observation during the leg-2 walk or turns, so the observation-based leg-2 stop and gate cannot be built by changing a parameter; they need a new depth-fit hook during leg 2. Not implemented in this pass. walk_to_y still stops on odometry (margin 0 in the carry plan).

4. Time from 11 s on (durations from the constants and the phase labels of dock4-s9001 and dock3-s7):
- 11 to 18 s hold for visual check (7 s). The retention gate uses it: a flag for 2 s (default unchanged) is a candidate, NOT changed here.
- 18 to 19.5 s carry posture (POSTURE_S 1.5 s, ramp of arm and waist).
- 19.5 to about 43 to 45 s carry walk: plan = stand (STAND_S 1.0 s), step back 0.35 m (leg 1), turn, walk_to_y (leg 2, odometry stop), turn, then the first approach. About 24 s, of which the walk speed is 0.28 m/s (a 1.3 m walk is about 4 s at that speed, so the rest is stands, turns and the 0.35 m step back). The per-segment split is not measured in the logs.
- First approach 6 s (to the brake); rest after brake 1 to 3 s.
Target before 40 s run time: the turns and the stand after the leg-1 step back are the candidates, not yet measured; the 7 s visual check is the largest single block before the walk.

## 2026-12-22, leg-2 vision: S-curve steering, gate band, interface (model and pure code; NOT wired; no run)

- Steering model (kinematic, re-planned at each delayed observation, latency 0.2 s, observation noise 1 cm and 0.5 deg, yaw gain 0.65 to 0.95, usable yaw rate g x 0.32, walk 0.69 m from range 1.30 m to the brake): the symmetric heading triangle reaches a zero-start correction of about 0.08 m at 0.28 m/s (formula w d^2 / 4v gives 0.11 m; the 0.02 m window and the control lag take about 0.02 m off), about 0.10 m at 0.22 m/s and 0.11 to 0.12 m at 0.20 m/s. Pure pursuit gave 0.055 to 0.07 m.
- Gate, Monte Carlo (60 draws per point, start shift 0.06 to 0.12 m right in the first second): the PRE-SHIFT lateral error band that lands in window (2 cm, 3 deg) in at least 95 % of draws is e0 in [-0.16, -0.14] m at 0.28 m/s for start heading 0 to 3 deg (width 0.02 m; at 6 deg the band is 0.00 m). At 0.20 m/s the band is -0.16 to -0.13 m (0 deg) and -0.16 to -0.11 m (3 to 6 deg), i.e. 3 to 5 cm wide.
- Consequence: the leg-2 end must be aimed about 0.15 m LEFT of the goal line (target y = goal + 0.15, not 0.10), and must be measured to about 1 cm before the approach. Odometry drift (-0.33 to +0.11 m) cannot do that; a depth or tag observation can, if its accuracy is about 1 cm. The gate band is narrow; a slower walk (0.20 m/s, the lowest reliable speed) widens it only to 3 to 5 cm.
- Working window for the goal pose (per the coordinator): +-20 mm and +-3 deg until the new stance's tolerance is known. Goal pose remains a parameter.
- trimstack/leg2_vis.py (new, pure, default off, TRIM_ONE_LEG2_VIS): triangle reference, observation object with odometry carry (0.3 s limit), gate band from the model above (env overridable). Tests: trimstack/test_leg2_vis.py (10 pass). NOT wired into navigation: leg 2 has no observation source yet (the depth rack fit runs only during a vis_back walk).
- Still open: the recording run (A) needs a per-tick head RGB and depth recorder (none in the engine: frames are passed to the policy, only the end frame is saved) and a destination tag overlay. The destination base panel from the workcell scene (target_base: centre y -0.60, z 0.425, front face x 0, half sizes 0.412 x 0.426 x 0.025) is only 5 cm tall, too short for the 8 cm start-tag plate, so the overlay tag must be smaller or sited on another face.

## 2026-12-22, re-render check of the head camera (A, partial), variant 2 of the steering (C), B not wired

- Camera check (dock4-s9001-first-r1, final pose re-rendered with the engine's head camera, 540 x 960): RGB and depth equal the stored end frame exactly (mean RGB difference 0.0, depth median difference 0.0, valid share 1.0). So the re-render reproduces the engine's camera and clock; no motion blur model exists in the engine (none is applied in capture()).
- Depth rack fit (the policy's own rack_front_gap) on the re-rendered leg-2 frames of dock4-s9001 (camera frames at 10 Hz from 19.5 to 49.5 s, engine depth noise 0.6 mm sigma and 5 % dropout; range seed from the truth only for the first frame, then from the previous fit): NO fit in 301 of 301 frames. The head camera is pitched down 45 to 48 deg in this phase. The gates that stop the fit are the point count (no points in band), the heading vote (votes below 90) and the edge stage. So the rack fit ALONE does not reach 1 cm / 1 deg from 1.4 m inwards here, and cannot be the source in this configuration.
- Tag placements (1) 4 cm tags on the 5 cm destination base panel, (2) 8 to 10 cm board on the uprights or above the top row, (3) both sides: NOT rendered yet. The overlay and detection pipeline (start_tag scene build for the destination panel, detection and pose on the rendered RGB) is still to be written. The destination base panel itself is 5 cm tall (target_base, z 0.40 to 0.45).
- Variant 2 (continuous walk from leg 2 into the final approach, no stop, no start shift; model as before, 60 draws per point, gain 0.65 to 0.95, latency 0.2 s, noise 1 cm / 0.5 deg, start residual +-5 mm): the pre-shift lateral band that lands in window (2 cm, 3 deg) in at least 95 % of draws is e0 in [-0.08, -0.01] m at 0.28 m/s for start heading 0 to 3 deg (width 0.07 m; [-0.06, 0.00] m at 6 deg) and [-0.10, 0.00] m at 0.20 m/s (width 0.10 m; [-0.08, +0.01] at 6 deg). The centre is about -0.04 m (leg-2 end about 4 cm LEFT of the goal line, i.e. the observation aim is the goal + 0.04 m). Compared with variant 1 (2 cm band at -0.15 m), the band is about 3.5 times wider, which is what a continuous walk buys.
- Yaw gain for any turn while walking: 0.65 to 0.95 band (aa0f2643a8036e43f's measured value with load not yet available).
- Not done in this pass: B is not wired to a winner (neither source has passed yet), no reviewer (no contact code), no contact run.

## 2026-12-22, correction of the rack-fit entry above (appended, not a rewrite)

- The statement "no fit in 301 of 301 frames" in the entry above is WITHDRAWN. It came from a harness error: the fit was given the world pose, while the policy fits in its pelvis-origin frame (navigation self.vd, pelvis at origin; rack_front uses only depth points and the camera pose). With the pelvis-origin frame, the re-rendered depth fed to the policy's own rack_front_gap reproduces the policy's logged range: dock4-s9001 at 43.4 s, fit 0.873 m vs logged 0.8736 m; 66 of 66 approach frames (43.0 to 49.5 s) fit.
- Full leg 2 without tags (dock4-s9001, 19.5 to 49.5 s, 10 Hz camera frames, engine depth noise, policy frame): fit in 218 of 301 frames (72 %). Longest gap 4.3 s, starting near 31.7 s, when the yaw is about -90 deg (the turn). Fit range error 0.4 mm median where it fits. By yaw: -100 to -60 deg 45 of 102 frames; -60 to -20 deg 46 of 49; -20 to -5 deg 31 of 31; -5 to +10 deg 96 of 119. So the gaps are in the turn with the rack out of the field, not on the straight approach.
- Open: two other runs (dock4-s7-stand12-r1, dock2-s9001-new-r1) not yet run through the same harness; lateral and heading error against truth not yet scored; reviewer check of the harness inputs against the engine pending; tag placements not rendered.

## 2026-12-22, lateral check after the turn (NOT VALID YET)

- Harness fit rows for three runs (19.5 to 49.5 s, policy pelvis frame): dock4-s9001-first-r1 218 of 301 fits; dock4-s7-stand12-r1 247 of 301; dock2-s9001-new-r1 202 of 301.
- Lateral truth used: the outer edge of target_post1_0 (world y -0.150), rotated into the pelvis frame. This reference is WRONG or incomplete: the fitted gap edge vs this truth has slope -0.25 to -0.39 (should be about +1), and more than half of the fits are more than 3 cm off. No bias or spread is reported from this, because it would be meaningless.
- Heading: fit heading vs 0 bias about 0.00 deg in all bins; the policy heading is therefore not yet compared with the recorded yaw.
- Open: find the feature the policy's gap edge measures (the lateral end of the rack front plane in the pelvis frame, not necessarily the post outer edge) and score against it. Until then the lateral criterion (1 cm at 95 % from 1.2 m) is not met and not measured.

## 2026-12-22, correction of the lateral entry above (coordinator scoring; appended, not a rewrite)

- The lateral reference used in the entry above was wrong; the post reference is now confirmed. Policy feature: the outer +y edge of the last post, edge = y_post - y_pelvis (sign -1). World y of the fitted edge = pelvis y + hit[2].
- Yaw about -90 to -75 deg near the destination: the fit gives -0.33 to -0.41 m (wrong inner front, post not in view) or no fit.
- From yaw about -70 deg on: -0.150 m world y (target_post1_0), bias 0 to 1 mm and spread at most 1 to 3 mm in all three runs, to the end, at ranges 0.89 to 0.52 m. One 0.16 m outlier group in dock4-s7-stand12 at 39.5 to 41 s (yaw -70 deg).
- Source-rack edge (1.050 m world y) and inner source fronts (0.3 to 0.7 m) appear before the walk along the racks.
- Therefore the "218 of 301 frames" in the earlier entry is NOT coverage of the destination rack; it counts any fit, including wrong ones. Coverage of the destination post is only from yaw -70 deg on.
- Open caveats: the harness sets the vd attitude from truth including yaw; repeat with IMU roll/pitch and gyro-integrated yaw, camera calibration error, and policy seeds instead of truth.

## 2026-12-22, close-out item 1: age compensation and one brake basis

- Fits are brought to the current time from the sent command history (navigation co_record_command / co_apply_fit; closeout.compensate). The travel is the integral of sent vx and vy with the heading, over (frame time, now]. Tested with known poses (forward, lateral, yawed, samples before the frame).
- Brake lead on ONE basis, the age-compensated logged range: stop drop re-derived from the dest and control logs for the seven recorded stops (scratch: tmp/dock3/redrive_drop.py): uncompensated mean 0.0965 m (sd 0.027); compensated mean 0.0912 m (sd 0.027). The control-log age field reads 0.020 s on every stop, so the compensation moves the mean by 5 mm only. Truth stop displacement for the same stops: 0.084 m (sd 0.031).
- Flag-on lead: 0.111 m = 0.091 m (compensated logged drop) + 0.02 m aim offset, i.e. a direct stop centred at 0.40 m with the spec goal 0.38 m. Flag off: 0.096 m, unchanged.
- The 0.084 m used in the closed-loop study is the true displacement basis (simulation), and is kept there; the navigation brake uses the logged basis.

## 2026-12-22, close-out item 2: residual gate (replaces the raw-spread gate)

- Lock: 3 consecutive fits agree after dead reckoning to the newest time (5 mm lateral, 20 mm range), within 0.35 m of the goal lateral (policy-side plausibility; the 0.15 m band of the first try excluded the real approach lateral of dock4-s9001, which ends at about 0.29 m), and only at gyro yaw above -70 deg (coordinator's rule). Gap over 0.6 s drops the lock.
- Residual: each fit against the prediction from the last accepted fit (range 20 mm; lateral 5 mm standing, 10 mm walking).
- Check on the recorded harness frames (policy attitude; scratch tmp/dock3/render/check_resgate.py; truth only labels wrong fits, |pelvis y + edge + 0.150| >= 0.03 m):
  - dock4-s9001, 19.5 to 49.5 s: 240 fits (138 of them wrong by truth); accepted 51; wrong accepted 0. Walking: 3 of 24 fits accepted (12 %). Standing (no forward command): 48 of 216 (22 %).
  - dock4-s7 stand, 52 to 63.3 s: 114 fits; accepted 94 (96 % of the 98 standing fits); wrong accepted 0; walking 0 of 16.
- Coverage while walking is LOW. The walking residual limit (10 mm) and the yaw guard together leave too few frames for the one-stop arm during the approach. Not solved here.

## 2026-12-22, close-out items 2 and 4 (correction of the coverage reading)

- Coordinator check on fit_imu_s9001: of 200 post-turn fits, 84 are the source rack at the start of the leg (edge at 1.05 m), 96 the right destination edge, 20 truly wrong (17 at 36 to 41 s in the turn, 6 at 41 to 46 s). In 46 to 49.5 s (range 0.52 to 0.54 m, yaw -4 to 0 deg) all 36 fits are the right edge, range error at most 7 mm. The earlier 52 % wrong figure counted the source-rack fits as wrong; that figure is withdrawn.
- Residual gate, braking yaw guard -30 deg (YAW_GATE_DEG). Window 46 to 49.5 s: 36 of 36 fits accepted, 0 wrong accepted. Whole-run coverage numbers in the previous entry stand, with the same target-aware reading.
- Item 4: the approach under the close-out starts on the spec lateral 0.02 m after the mean measured start shift -0.106 m: target 0.126 m absolute, which is INSERT_Y (0.0725) + 0.0535 (navigation CLOSEOUT_LEG2_SHIFT_M). Flag off: ONE_LEG2_SHIFT_M stays 0.10. Open: the leg-2 stand target is INSERT_Y + shift, while the approach lateral goal is goal[1]; whether these two frames coincide was not checked.

## 2026-12-22, close-out item 5: speed error, jittered delay, stale-measurement rule

- Loop (tmp/dock3/closeout_loop5.py, 400 stops, run-out 84 +- 31 mm true displacement): speed +10 % (true speed above the commanded speed), delay 50 to 250 ms per frame (age known from the timestamp; compensated with the commanded speed), bias 10 mm, noise 5 mm, 50 % dropout: one-stop 89.0 %, in window with step-ins 89.0 %. Without dropout: 89.2 %. Speed 0 %, same delay and dropout: 95.2 %. Clean: 94.2 %.
- Stale-measurement rule: a gap longer than 0.6 s with the last accepted range within 0.60 m of the rack holds (no_fit_near), not walks. A gap farther away walks, then holds with no_fit after 2 s. Tests added.
- The speed error costs about 5 points of one-stop; it is the dominant term after the run-out.
