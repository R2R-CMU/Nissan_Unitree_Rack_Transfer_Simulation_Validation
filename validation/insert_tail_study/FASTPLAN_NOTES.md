# FASTPLAN_NOTES: fixed-path insertion replan, wall-time target below 3 s

## Pre-registration, written 2026-12-22T13:30Z (`date -u`), before any code for this file

Status: development; gate not met; no pass claimed. Scope: offline MuJoCo analysis and one new module. No full bench or engine run. No hardware. Seeds 569, 611-615, 641-645 and 701-763 are not used. No edit to trimstack/insert_bench.py, trimstack/test_replan.py or REPLAN_NOTES.md (owned by another session). Builds on TOLERANCE_NOTES (commit 594dc838) for the exact replay rules and the profile.

## Method (fixed now)

1. Prepare, before the raise (slow, allowed): run the full planner once at the pre-raise values (hold start, t = 0 s, per seed: truth base as labelled stand-in for the pre-raise estimate, recorded in-hand at t = 0 s, the same hold posture, y_c -10 mm, left shoulder pitch offset 0.15 rad). Capture from that call: the planner instance; the bank_stages stage tuples (name, seconds, qpos rows, profile); the released pose list of each stage (from _stage_row); the planned part and hand world poses per sample (FK at the plan base times the plan in-hand). The capture is valid only if the identity test (below) passes.
2. Rack fixed in the world: the rack does not move, so the planned part path is fixed in the rack frame. In-hand samples: part target = planned part world pose; hand target = part target times inv(INH_meas). Released samples (part not in hand): hand target = planned hand world pose, released part pose = planned pose.
3. Replan at settle with the measured base, the measured in-hand and the current posture (legs, waist and left arm from the current posture; the waist track from the stored plan, as the planner does; the right arm solved). IK: the planner's own arm.solve (motion._Arm.solve), warm-started from the stored arm posture, one solve per sample (decision before the timing run: if the median replan exceeds 3 s, the fallback variant solves every 10th sample with linear interpolation of the joint correction; reported as a separate row). No random-seed restart search.
4. Gates (the planner's own, copied by reference to the planner's code, not re-typed): see the table below. Then the planner's bank_stages for feed-forward and torque. Any failure returns a named reason and the caller falls back to the full planner. The fast path never searches.
5. Pruning for speed: pairs whose axis-aligned bounding boxes are further apart than the query cap are skipped (the boxes enclose the geoms, so the skipped distance is above the cap). The rack boxes are computed once. Equality with planner._stage_row is tested on the planned postures before any perturbed case.
6. Timed span: from the measured inputs in to segments out (IK, clearance rows, gates, banking). Prepare is excluded. Wall time (time.time), CPU time (time.process_time), 1-minute load before each call.

## Limits copied from the planner (line numbers at commit 594dc838)

| # | Limit | Where | Value |
|---|---|---|---|
| L1 | IK convergence | motion.py _Arm._solve_once | position error < 0.18 mm and rotation vector < 0.002; 55 iterations; damping 0.00018; arm joint bounds inset by 0.012 rad |
| L2 | Branch rule | insert_plan.py _solve_near | a solve whose largest arm step from the previous posture is > 0.12 rad triggers a search: the fast path refuses (fallback) instead |
| L3 | Track discontinuity | insert_plan.py _ik_track | consecutive samples with max joint step > 0.28 rad: refused |
| L4 | Stage rows | insert_plan.py _stage_row | per stage: part-rack min, hand-rack min (planner's hand value = wrist + hand geoms), hand-part min (released samples only), margin_min_rad |
| L5 | Hand-part gate | insert_plan.py _plan_tail (~1296-1300) | hand-part min < 0 refused, except the push variant and a reversed retract |
| L6 | Part-rack gate | insert_plan.py _plan_tail (~1303-1312) | part-rack min < 0 refused; at set-down and release with the reversed retract the limit is -(press + 0.1 mm) (press read at run time from the planner's constants) |
| L7 | Hand-rack gate | insert_plan.py _plan_tail (~1316-1317) | hand-rack min < 0 refused |
| L8 | Banking | insert_plan.py bank_stages and motion.py _Arm.bank | the planner's own conversion; any Unreachable refused |
| L9 | Insert stop | insert_plan.py stop_m | the stop rule is not implemented; a prepared plan that stopped early (stop_insert or place) is refused at prepare time |

The per-body margins of _margin_mm are used by the planner's search choices only, not by its final acceptance (checked in _plan_tail). They are reported as information, not gated.

## Test cases

- Identity test (first, no perturbation): replay the prepared plan with the prepared base and in-hand; stage rows must equal the planner's report rows to 0.01 mm, and the postures must return to 1e-6 rad.
- Pruning test: pruned hand-rack and clearance rows equal planner._stage_row on the same postures to 0.01 mm.
- Criteria (b): seeds 9312, 7, 9001; the settled base and recorded in-hand at +4 s (truth proxy labelled), the current posture at +4 s with the 0.15 rad left shoulder offset, the full planner at y_c -10 mm as the comparison (each seed has a full-planner run at these inputs).
- Criteria (c), sweep (one-axis, both signs; base and in-hand are changed relative to the settled values, each seed; the prepared plan is unchanged):
  - base x and y: -30, -20, -10, +10, +20, +30 mm (6 each; 12 cases);
  - base yaw: -6, -4, -2, +2, +4, +6 deg (6 cases);
  - in-hand translation along part x, y, z: -6, -3, +3, +6 mm (12 cases);
  - in-hand rotation about part roll, pitch, yaw: -4, -2, +2, +4 deg (12 cases);
  - plus the nominal (0), so 43 cases per seed. Factorial combinations are not run (cost); the limit is stated in the result.

## Criteria (fixed now)

(a) Timing: wall time median and max over at least 10 replans of the seed 9312 case, below 3 s; CPU time (process_time) and load reported alongside.
(b) On seeds 9312, 7 and 9001: acceptance equal to the full planner; per stage the minima of part-rack, hand-rack and hand-part, and the per-stage part-shelf and part-side, within 0.5 mm of the full planner or better (fast minimum >= planner minimum - 0.5 mm). Every fast-accepted path is re-checked by the exact replay at every sample (stride 1, tol_core, rules (i) to (iv) of TOLERANCE_NOTES task 2, shelf allowance -1.0 mm outside insert as in that notes).
(c) Sweep: share accepted per axis and sign; zero accepted paths that the exact check rejects. Each rejection is reported with its reason.

Rules the exact check applies (from TOLERANCE_NOTES task 2): (i) hand, wrist or robot geom to rack < 0 at any stage; (ii) part to rack < 0 at insert; (iii) part to side walls, dividers, posts or other parts < 0 at any stage; (iv) part to shelf (normal within 45 deg of vertical) below -1.0 mm at any stage, excluding intended set-down contact as in that notes.

Class mapping: hand value of the planner equals the wrist column in tol_core (the planner's hand includes the wrist geoms; TOLERANCE_NOTES task 1 validation).

## Not in this pre-registration

No change to any default path; no change to clearance, joint, step or friction or solver settings; no parallel workers in this pass (second step, only if the timing needs it); no store names, workstation paths or user details in this file.

## Results

(to be filled after the runs; failures and what was not done are reported in full)

## Addendum 1, written 2026-12-22T13:37Z (`date -u`), before any fixed-path result is used

Trigger: coordinator diagnostic (3 s hold, seed 9312): both feet planted, pelvis moved about 80 mm sideways in the 1.3 s of bridge and align. The plan starts with waist (yaw, roll, pitch) = (-0.2, 0, 0) (the planner's configured torso_align), while the held posture is about (-0.28, -0.13, -0.02); the bridge swings the trunk and the correction reaches the 0.15 rad cap. The stored plan also moves the waist during insert from (-0.2, 0, 0) to (0.85, 0.3, 0.4) rad in 2.7 s.

Changes to the method (fixed now; they supersede item 3 of Method where they differ):
1. The first sample of the path is warm-started from the MEASURED held posture (all joints of the current posture, the measured base), not from the stored sequence. The path starts from the held hand pose (FK of the held posture with the measured in-hand), and the stored sequence is followed from there by the IK.
2. Each call reports: (a) the joint change from the held posture to the path start, waist separately (max abs, rad); (b) per stage, the waist excursion (max minus min of waist yaw, roll, pitch over the stage) and the peak waist speed (max sample-to-sample waist change divided by the stage sample spacing, rad/s). A waist change above 0.05 rad between the held posture and the path start is a failure reason, "held waist change" (provisional threshold; not from a standard).
3. Waist as an explicit choice: the waist is part of the IK only through a cost term on waist motion (weight as a parameter). The weight is reported with every result. The curve of waist excursion against minimum clearance over the insertion, at the present base pose, is reported for a set of weights; a result that drops clearance below the planner gates is not admitted.

Not decided here: the waist cost is implemented only if it is in the code at the time of the run; otherwise it is listed under "not done" in the results.

Run status: a development run of the earlier code (first sample warm-started from the stored sequence) was stopped after its first identity test; no result from it is reported.

### Development results, seed 9312 only (gate not met; no pass claimed)

Harness: prepared plan, identity test, one full planner call at the settled values as reference, fixed-path replan timed over 10 repeats at the same inputs, exact replay (tol_core, stride 1, rules (i) to (iv)) of each accepted path. Load 1-min about 26 (shared machine).

1. Pre-registered configuration (prepared at pre-raise values t = 0 s, gate on): identity exact (0.00 mm, 0.00 rad). Settled replan refused at the path start: "held waist change 0.091 rad" (provisional gate of addendum 1). Refusal time about 1 ms. Base change between the pre-raise and settled values: 29.7 mm x, -39.8 mm y, -9.8 mm z, 5.7 deg yaw; in-hand change 1.2, 0.1, 1.8 mm and 0.95 deg. This is outside the sweep range (up to 30 mm and 6 deg in base) in y and yaw, and makes the arm change at the first sample large.
2. Diagnostic only, labelled as not pre-registered: prepared at the settled values (oracle preparation, which the pre-raise procedure cannot have) with the held-waist gate disabled (FP_NOWAISTGATE). Identity exact. Accepted. Stage minima equal the planner's report (raise trim 39.46 / 50.0; insert 7.96 / 11.83; set-down -0.27 / 3.6; release -0.27 / 1.55; retract 0.02 / 1.55, hand-part -0.17; walk posture 8.01). Exact replay: no rule (i) to (iv) violation. Time per call (10 repeats): wall 0.95 to 1.8 s, CPU equal to wall within 0.01 s, all 376 samples solved by IK (no interpolation). Waist excursion: raise trim 0.086 rad, insert 1.05 rad, retract 1.05 rad; peak waist speed 0.39 rad/s in insert. This shows that the IK, the planner's stage rows and the replay agree when the start is right; it does not show that the pre-raise plan is usable.
3. Pre-registered sweep, seeds 7 and 9001, criteria (b) and (c): not run.

Earlier failures found and fixed during development (kept for the record): (a) a stage-boundary branch check against the stored posture refused the planner's own accepted walk track (0.195 rad step inside the track; the planner's _solve_near only triggers a seed search above 0.12 rad). Addendum 2 below supersedes L2. (b) the first sample of the stored plan is at the configured waist (-0.2, 0, 0) and not at the held waist; the first identity runs show the 0.09 rad start difference. (c) The planner's segments are motor-order angles (arm.order is not the identity), so any replay must use the planner's qpos rows; the fast path and the reference replay here use qpos rows (see the caveat below).

### Addendum 2, written 2026-12-22T14:04Z (`date -u`), before any further result is used

Change to L2 (branch rule). The planner's _solve_near compares the solution with the previous posture and, above 0.12 rad, runs a seed search and keeps the closest converged solution; it does not refuse. The fast path does not search. It warm-starts each sample from the stored posture of that sample (which carries the planner's branch), counts the samples above 0.12 rad (n_branch_over_012, max_branch_step_rad) and reports them. The refusal is now only the planner's discontinuity rule L3 (0.28 rad within a track). The pre-registered "refused" for L2 is withdrawn for this reason.

Caveat on the ordering: motor-order angles from the planner (arm.order) are not qpos order on this model. The reference replay in the harness uses the planner's captured qpos rows. Whether the earlier TOLERANCE_NOTES replays used motor-order angles as qpos has not been checked here (listed under not done).

### Not done

- The waist cost in the IK (addendum 1, item 3): not implemented. The waist follows the stored plan. The waist excursion curve against minimum clearance was not produced; it is the main open item, since the held-waist gate refuses the pre-registered configuration.
- Seeds 7 and 9001 (criteria (b)); the sweep (criteria (c)); the 10-call timing on the pre-registered configuration (criterion (a)).
- Parallel workers: not needed for the single-call timing seen (about 1 s); not tried.
- The rotation part of the start offset is not applied (only the position offset is ramped to zero before insert).
- The planner's insert stop rule (L9) is not implemented; a stopped plan is refused at prepare time.

## Addendum 3, written 2026-12-22T14:10Z (`date -u`), before any sweep run

Coordinator decisions (mine to decide, as stated by the coordinator). Each item below is fixed before the sweep.

1. Waist start: the held-waist refusal (0.05 rad, provisional) is replaced by a bridge. The waist moves from the held posture to the path start over a duration D = max over waist joints of |dw_j| / v_w, with v_w = 0.10 rad/s (parameter; same name and meaning as the bench's bridge speed limit in REPLAN_NOTES amendment 9). The bridge is one stage named 'bridge' (free profile, 20 ms sampling, linear interpolation of all joints from the held posture to the first path sample, legs and left arm held at the current posture). The bridge is checked by the planner's own stage rows and gates like any other stage. The bridge time D is reported. Refused only if the waist change exceeds 0.35 rad. Refusal reasons remain: IK, track (0.28 rad), branch (counted, not refused), bank, gates L5 to L7.
2. Realistic order: prepare() at pre-raise values. The base used there is the hold-start truth plus a stated error, labelled a stand-in as in the bench's settle-base standin (no policy base estimate is recorded; checked: the policy record holds encoder and IMU fields only). Truth is used here only as this labelled stand-in; the coordinator's rule "never truth" is noted as a limit, because no measured pre-raise base exists in the records. The in-hand pre-raise value is the recorded in-hand at t = 0 (same labelling). replan() at settle uses the measured base and in-hand at t = 4 s.
3. Sweep (base only, random draws, 200 per seed, generator seed 20261222): x and y uniform in +/-50 mm, z uniform in +/-15 mm, yaw uniform in +/-8 deg (about the base origin, applied to the settled base). Reported: pass rate with an exact (Clopper-Pearson) 95 % interval, refusal reasons, replan wall time median and 95th percentile, and exact replay violations (must be 0). In-hand draws are not part of this sweep (not in the coordinator's list).
4. Rescue: when the first refusal is an IK or joint-limit failure, retry with the stored waist track offset by a fixed grid of (roll, pitch, yaw) offsets of 0.05 and 0.10 rad (single-axis, both signs; the grid is fixed, not base-dependent: the base-dependent form is not done). The number of cases rescued is reported. Every rescue is replayed exactly.
5. Joint order: actuator to qpos is a shift by 7 except actuators 39 to 42, which map to qpos 48, 49, 46, 47 (coordinator statement). Asserted in a unit test against the model at run time; the test is skipped if the model is not set. The test result is reported, not assumed.
6. Review: one reviewer round (in progress on the untracked module), then commit with the default path unchanged. Connecting the module to the bench (behind a default-off flag, with the rehearsal agent) is not done in this step.

Not in this addendum: the waist cost term (the next item after the sweep: curve of waist path length and peak speed against minimum clearance).

### Status after addendum 3 (development; gate not met)

- The bridge (addendum 3 item 1) and the fixed waist-offset rescue grid (item 4) were added to trimstack/fast_replan.py. The pre-registered run on seed 9312 with the bridge did not complete (a harness alignment error, now fixed; rerun was started and stopped before any result was read). No sweep was run. No result from addendum 3 is reported.
- Reviewer round (independent read-only review of the module): four blocking findings, not yet fixed: (1) release marks the part not in hand, so the hand jumps to the planned hand pose at release (3 mm in-hand error gives a 3 mm jump; false refusals at -3 mm part y); (2) reversed-retract checks of the planner (_reversed_retract: per-body depth, self-collision, end margins) are not rerun, and the planner's retract exemption depends on them; (3) bridge duration uses the waist only, and the bridge is not step-checked, so arm corrections can happen in one 20 ms step; (4) T_wp and the model's part body pose are not restored, so a later prepare() can record a wrong in-hand. Minor: the start offset is a hand offset applied to the part target; pairing of captured rows with segments is by name only; the L9 stop refusal is not enforced; the planner's 0.28 rad check on finger-only stages and the hand_part_override are not applied; rescue offsets are not checked against waist limits; an invalid in-hand matrix raises ValueError, not FastReject.
- The module is not committed: it contains blocking defects. The default planner path is unchanged (the module imports nothing from insert_bench and only wraps two planner methods while Capture is active).
- Not done: the joint-order test was written and passes with the model set (actuator to qpos: shift by 7 except 39 to 42 mapping to 48, 49, 46, 47); seeds 7 and 9001; the 200-draw sweep; the waist cost term and the waist excursion curve; the 10-call timing on the pre-registered configuration; the reviewer fixes.

### Status, written 2026-12-22T14:40Z (`date -u`): module committed as work in progress; sweep not run

- Module and tests committed as WORK IN PROGRESS (not validated). Tests: 13 of 13 pass with the planner environment set (identity, bridge, release with +/-3 mm in-hand error, restoration, joint order, gates, prepare).
- Fixed in this round: release hold (the in-hand part path is now flagged per sample, and the release is continuous for an in-hand error); finger and waist values carried from the stored plan on every solved sample (this was the cause of the 1.87 mm identity difference at release); post-release offset is a hand-frame offset (right-multiplied); bridge duration from the per-joint speeds (waist 0.10 rad/s, arm 0.5 rad/s, peak factor 1.5) with a step check; restoration of planner state in finally; identity matching of captured rows by name and feed-forward; invalid in-hand transform refused as FastReject; waist limits checked; retry count fixed (4 offsets) with a time budget.
- OPEN blocking findings from the review (not fixed): (1) the planner's per-sample, per-body start-depth rule for the reversed retract is not rerun; the retract hand-part guard is not applied (RETRACT_HANDPART_TOL_MM is unused), so an accepted plan can break the planner's rule (reviewer: 4.07 mm at part y -2 deg, 3.95 mm at z +2 deg); (2) arm steps across stage boundaries are not checked: later stages are seeded from the stored posture, not the previous solution (reviewer: 0.106, 0.162 and 0.268 rad steps at the settled case, raise to align, insert to set-down, retract to walk).
- Minor open: rescue offsets are four (addendum 3 says 0.05 and 0.10 rad in both signs; the rule is not met); the 0.05 rad waist margin of the planner is not applied; the budget is checked only between rescue attempts; a stop_insert plan without push is not refused; matching ignores angles and durations; tests cover x translation only.
- Sweep (addendum 3 item 3): NOT run. Running it before findings (1) and (2) are fixed would count unsafe accepts. Timing on the registered configuration: not run (the one-seed diagnostic above is the only timing; it is not the registered configuration).
- Stand-in: prepare() uses the hold-start truth plus stated error 0, labelled as a diagnostic stand-in only. Not usable in any gate or held-out run.
