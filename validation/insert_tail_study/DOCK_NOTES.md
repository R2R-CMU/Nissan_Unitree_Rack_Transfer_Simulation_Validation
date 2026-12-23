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
