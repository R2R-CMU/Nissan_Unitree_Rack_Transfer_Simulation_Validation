# TOLERANCE_NOTES: y_c plan, tolerance, planning time, and the six rack-hit runs

Pre-registration, written 2026-12-22T12:10Z (`date -u`), before any computation for this file. Analysis only; development; diagnostic; gate not met; no pass claimed; no engine, bench, calibration or rendering run; seed 569 not used. Builds on NOTES.md 39bz amendments 1 to 3 (commit fd45e22a). Scratch scripts live outside the repository; they copy and extend the earlier hold scripts, which are not modified. No trimstack/*.py edits.

## Conventions (fixed now)

- Recorded in-hand pose `INH_rec = inv(T_hand) T_part` at +4 s (wrist frame), passed to the planner as `policy_T`. It is a labelled stand-in for a measurement, not a policy input.
- Settled base: truth base of the run at +4 s (labelled proxy). Left shoulder pitch +0.15 rad (LEFT_OFF); the other left joints at the hold template. Legs, waist and right arm from policy encoders at +4 s.
- y_c: the planner's opening centre-line parameter. Sign: y_c negative = rack +y (39bz amendment 3). The wrapper must realise exactly DY per candidate (checked in the first step of task 1: the part shift in the slot frame is read back and compared with DY; the wrapper is made idempotent, one call per planner instance).
- Clearances: signed `mj_geomDistance`, all path samples (stride 1) for every decision about contact (tasks 1, 2 and 3b). Pair prefilter: pairs within 60 mm at nominal over the whole path; any draw with a rack perturbation above 25 mm uses the full pair set for that draw.
- Stages: the planner's own segment names (7 stages as reported by the planner; the names are printed in the results).
- Released fingers: the finger joints stored in the planner's segments are used as they are. Before any figure, the finger joints in release and retract are printed against insert-end and checked (fingers must be open in release and retract).
- Geometry classes: `rack` (opening shelf, cheeks, dividers, posts, by body name), `part` (the placed part), `other_part` (neighbouring parts, bodies `part_S...`), `hand` (`right_hand_*`), `wrist` (`right_wrist_*` links and the right forearm link, checked by name at run time), `robot` (all other bodies). Hand and wrist are reported in separate columns.
- Part-rack split (task 1): normal = unit vector from the closest-point pair (`fromto` output of `mj_geomDistance`). (a) shelf/vertical: normal within 45 deg of vertical; (b) side walls, dividers, posts: rack geoms with normal within 45 deg of horizontal; (c) neighbours: `other_part`. One threshold, no unclassified band. Nearest geom name per class is reported. The split is valid if min(a, b, c) equals the stage minimum at every stage.
- Acceptance: planner `failure` field is None. Stable and released are not evaluable offline (no settle), so they are reported as "not evaluable without a settle". `correct_opening`, `inside` and `partner_free_width_mm` are evaluated on the planned final pose with the part pose = hand pose times `INH_rec` (labelled offline evaluation, not a simulated settle).
- Scene opening: taken from `dest_slots` of the bench at run time. The opening centre c is the centre of the opening box in world coordinates (slot position plus half of its size in the slot frame), checked to lie inside the box.

## Task 1: y_c candidates, three seeds, recorded in-hand pose

1. Planner at candidates y_c in {0, -3.5, -5, -7, -10, -13.5} mm for seeds 9312, 7, 9001 (18 runs; one planner process at a time; the -10 mm run for 9312 already exists and is re-used only after its clearance is recomputed at stride 1).
2. Per stage, on every path sample: hand and wrist to rack minimum (separate); part to rack minimum; part-rack split (a), (b), (c); hand to other_part minimum.
3. Part side room: at the end of set-down and release, the lean side, partner_free_width_mm and `inside`/`correct_opening` (as in `place_eval.score`, offline).
4. Best-value rule (fixed now). For each candidate: M = min over seeds and stages of min(hand-rack, wrist-rack, part side walls and dividers (b), part neighbours (c)). Candidates accepted by the planner for all three seeds and meeting the constraints (part-rack at insert >= 0 mm; `correct_opening` and `inside` true at the final pose; partner_free_width_mm >= 29.9 mm) are ranked by M. Any candidate within 0.1 mm of the top M is a tie; the tie goes to the smaller |y_c|. If -10 mm is not the winner, the winner is used in task 2 and task 3 (task 3 uses the winner too).
5. The part's own side-room figure is reported for every candidate, even if it is not the winner.

## Task 2: tolerance of the best value (all three seeds)

1. Rack rigid against the planned path (fixed trajectory; no replan). Pivot for rack rotations: the opening centre c. Per axis: x, y, z in 0.5 mm steps and roll, pitch, yaw in 0.1 deg steps, each direction, until the first unintended contact. Bound: translations 30 mm, rotations 5 deg; a case with no contact to the bound is reported as "> bound". Hand (hand and wrist) and part separately, per stage, on every sample.
2. Unintended contact (fixed now): (i) any hand, wrist or robot geom to rack < 0 mm at any stage; (ii) part to rack < 0 mm at insert; (iii) part to side walls, dividers, posts or other parts < 0 mm at any stage; (iv) part to shelf (normal within 45 deg of vertical) below -1.0 mm at any stage. The -1.0 mm threshold is ASSUMED, not from a standard: the shelf contact in the nominal is -0.27 mm and is intended. The first unintended contact is reported with stage, geom class, geom names and normal.
3. Set-down height: two shares per case, (a) shelf-z contact counted as unintended (fixed height), (b) shelf-z contact excluded (contact search). For z, report the displacement as a number per direction: interference depth if the rack is moved up (against the part), or drop gap if moved down.
4. Sensor cases (from FUSION_NOTES, commit 67f64b4c, section "Part-point error", averaged look 4.0 to 4.95 s, accepted keys): encoder zeros (`encn`): x 1.64, y 2.17, z 2.59 mm (per-axis p95 of the part-point error); rotation p95 0.43 deg (total angle). `mount01n` (0.1 deg / 1 mm mount): x 2.24, y 2.75, z 3.04 mm; rotation p95 0.49 deg. `mount05n` (0.5 deg / 3 mm mount): x 4.93, y 4.91, z 5.75 mm; rotation p95 0.78 deg.
5. Error model (ASSUMED, stated): translation per axis normal with sigma = p95 / 1.96 (p95 of |error| per axis). Rotation: the quoted rotation p95 is a total angle (the notes give per-axis p95 separately only for the start), so the 3-D rotation vector is isotropic normal with per-axis sigma = p95 / 2.80 (p95 of the norm of a 3-D normal is 2.80 sigma). Rotations are about the opening centre c. Insertion change: an additional per-axis rack displacement, normal with sigma = 2 / 1.96 mm, ramped linearly from 0 at the start of insert to full at the end of insert (ASSUMED; the 2 mm p95 is taken from the coordinator).
6. Random combined draws: 500 per sensor case, generator seed 20261222 (fixed now); each draw is all the rack errors together. Reported: share without unintended contact, stage and geom class of the first unintended contact in the failing draws, and the worst axis.
7. Deterministic cases: for each axis and sign, the rack at +1 sigma and -1 sigma of each sensor case (per-axis, no other error), with the same contact rule.
8. In-hand error: 1, 2, 3 mm and 0.5, 1, 2 deg, each as a per-axis p95 (sigma = p95 / 1.96 for mm, and p95 / 2.80 for the rotation vector, the same conversion as 5). Pivot: the part origin. The perturbed in-hand transform is `INH' = INH_rec Delta`, Delta expressed in the part frame (translation in mm along the part axes, rotation about the part origin). 500 draws per magnitude, plus deterministic plus and minus cases per axis. Share without unintended contact.
9. Nominal: if the nominal (no error) already has an unintended contact, this is stated plainly and the tolerance is then measured from zero as before.

## Task 3: planning time

1. cProfile of one planner call (seed 9312, the best-value candidate, recorded pose). The largest items by cumulative and self time are named, and then a timing without cProfile, repeated three times (the machine is loaded).
2. (a) Cheaper settings with the same acceptance: only the planner's own options (no repository code change). Acceptance and stage minima compared with the default on the three seeds. Target below 3 s.
3. (b) Plan before the raise: plan at the mean settled base (mean of the three seeds' +4 s truth bases, labelled) and the nominal in-hand pose (the planner's default). Then, for each seed, at its measured base (truth, labelled) and recorded in-hand pose: IK target for each planned sample is `T_hand = T_part_plan inv(INH_rec)`, with `T_part_plan = base_mean FK(q_plan) INH_nom`. IK (`reach39bv.ik`) on every 10th sample with the previous solution as start; linear interpolation of the joint correction between solves; one full clearance check at stride 1 (all stages). Acceptance: the planner's own checks on the moved path (joint limits, clearances as in task 1, self-collision as the planner's check). Max joint change is reported; it is not gated on the 0.15 rad cap. Time of the re-solve plus check, repeated three times, without cProfile. Target below 3 s.

## Task 4: the six rack-hit insertions before 39bk

From the stored records and NOTES (the entry 39bk table, around line 4081 of NOTES.md, and the entries before it). For each run: the planner's assumed in-hand pose (stored `policy_T` or the planned in-hand), the recorded in-hand pose at the same time, the difference per axis and rotation, and whether the planned joint path is stored. If the path is stored, the planned path is replayed with the recorded pose and the contact is compared with the recorded one. If not stored, the entry says so; no guess.

## Not in this pre-registration

No code change; no bench run; no truth in any policy path; no push; commit by BillyChern without trailer; no store names or workstation paths in this file.

---

## Results

### Task 1 (2026-12-22T12:36Z `date -u`; development; diagnostic; gate not met; no pass claimed)

Replay of each planned path (planner segments, released fingers as stored), recorded in-hand pose, settled base at +4 s (truth proxy), left shoulder pitch +0.15 rad. Stride 1 (every sample, 376 per path), pairs within 60 mm. Target opening D01 (the planner's default `--dest`). Distances in mm, signed.

Validation: at y_c = 0 the replay reproduces the planner's stage values (planner hand-to-rack 2.75, 1.96, 2.08 for seeds 9312, 7, 9001 equals our wrist-to-rack minimum; part-shelf at insert 7.95 to 7.96; part-shelf at release and retract -0.27 to -0.29). The planner's hand value appears to include the wrist geoms, so the wrist column is the matching one.

Planner acceptance: all six candidates accepted for all three seeds (failure None).

Realised shift: the part centre in the D01 frame equals y_c at set-down (0, -5, -10, -13.5 mm give 0.0, -5.0, -10.0, -13.5 mm); the wrapper is idempotent (one planner call per instance; no accumulation).

Stage minima, seed 9312 (other seeds in the file `task1_result.pkl`, same pattern):

| y_c (mm) | insert hand / wrist | set-down hand | release hand / wrist | retract hand / wrist | part-side insert / set-down | part-shelf insert / set-down | partner free width, set-down (mm) |
|---|---|---|---|---|---|---|---|
| 0 | 3.77 / 2.75 | 3.77 | 1.56 / 2.82 | 1.54 / 2.75 | 14.31 / 26.89 | 7.96 / -0.28 | 26.92 (fail, < 29.9) |
| -3.5 | 7.27 / 6.25 | 5.03 | 1.56 / 6.32 | 1.56 / 6.25 | 14.31 / 23.42 | 7.96 / -0.27 | 30.42 |
| -5 | 8.77 / 7.74 | 5.03 | 1.56 / 7.82 | 1.56 / 7.74 | 14.31 / 21.92 | 7.96 / -0.27 | 31.92 |
| -7 | 10.76 / 9.74 | 5.03 | 1.56 / 9.82 | 1.56 / 9.74 | 14.31 / 19.92 | 7.96 / -0.27 | 33.92 |
| -10 | 13.26 / 12.74 | 5.03 | 1.56 / 12.82 | 1.56 / 12.74 | 14.32 / 16.92 | 7.96 / -0.27 | 36.92 |
| -13.5 | 13.26 / 16.23 | 5.03 | 1.56 / 16.32 | 1.56 / 16.23 | 13.41 / 13.42 | 7.96 / -0.27 | 40.42 |

Other seeds (hand minimum at release and retract, which does not depend on y_c): seed 7, 2.88 (hand) at release and retract; seed 9001, 2.56. The insert wrist values for seeds 7 and 9001 at -10 mm are 11.96 and 12.08 mm (at -13.5: 15.45 and 15.58).

Opening and side room (scene opening D01 frame, set-down pose, offline): correct opening and inside are true for all candidates and all seeds; no lean (no wall within 1 mm). Partner free width (the wider free side) is 26.9 (0), 30.4 (-3.5), 31.9 (-5), 33.9 (-7), 36.9 (-10), 40.4 (-13.5) mm; the 29.9 mm requirement is met from -3.5 mm. Stable and released are not evaluable without a settle and are not claimed.

Registered best-value rule: M = min over seeds and stages of min(hand, wrist, part side). The release and retract hand minimum (1.5 to 2.9 mm) does not depend on y_c, so M is 1.54 to 1.56 mm for every candidate. Every candidate that meets the constraints ties, and the tie rule selects -3.5 mm (0 mm fails the partner constraint). So the registered rule as written does not discriminate; it is reported, not used as a basis for a claim.

Post hoc (not registered; labelled): over the stages whose clearances depend on y_c (insert and set-down, hand, wrist and part side), the largest minimum is at -13.5 mm (13.26 mm insert hand, 13.41 part side) and -10 mm gives 12.74 mm (wrist) and 16.9 mm (part side). So -10 mm is within about 0.5 mm of the best hand value and gives 3.5 mm less partner room than -13.5 mm. The hand insert value saturates at 13.26 mm for -10 and -13.5 mm, so the wider shift does not improve the hand further.

The worst hand clearance (1.5 to 2.9 mm, at release and retract) is set by the grasp and shelf geometry and is not changed by y_c. The shift therefore only helps the insert.

### Task 4 (2026-12-22T12:39Z `date -u`; development; diagnostic; gate not met; no pass claimed; records read, no replay)

Six insertion runs with first part-rack contact at insert (NOTES 39bk table: slowraise-policy-9312, milestone-reestimate-9312, slowraise-oracle-9312, milestone-4l-9312, milestone-fuse-9312, oracle-replan-9312). The raise-contact run (milestone-liveref-9312) is not counted. The six run records were found by label in the scratch index (store names are not written here).

- Planner's assumed in-hand pose (stored as `grasp_estimate.truth_evaluation_only`, error of the policy estimate against the hold truth): stored for two runs, slowraise-policy-9312 and milestone-4l-9312. Both show 3.06 mm and 0.43 deg (same hold, same estimate). The other four do not store it: `grasp_estimate` is absent or empty. For milestone-reestimate-9312 and milestone-fuse-9312 the estimate is replaced mid-hold by a re-estimate whose error is not recorded. For slowraise-oracle-9312 and oracle-replan-9312 the in-hand is the hold truth by design (oracle), which is not recorded as an error figure.
- Planned joint path: not stored. The `executed_plan` field holds the stage names, the failure field and two flags, with no joint trajectories. So replaying the planned path with the recorded pose, and checking whether it predicts the contact that occurred, cannot be done from the records. Not done; no re-plan was run.
- Recorded in-hand motion (not the planner's assumption): the NOTES 39bk table gives the in-hand maximum shift (85.5, 59.3, 44.2, 346.5, 356.9 mm for the five insert runs with a number; the sixth is the same as the fused run). These are motions after the raise reference, not an error of the assumed pose, so they do not answer the question.
- Reading: for the two runs with a stored estimate the planner's in-hand was 3.1 mm and 0.4 deg off the hold truth. This is a different quantity from the 39bz amendment 2 comparison (planner in-hand against the recorded pose during the settled hold, seed 9312 at +4 s: dx +5.9, dy -3.8, dz +3.5 mm, yaw -4.4 deg), so the two figures are not compared directly. Whether the 3.1 mm error explains the contact is not tested here.

### Task 2 (partial; 2026-12-22T13:25Z, `date -u`; development; diagnostic; seed 9312 at y_c -10 mm only)

Unit fix: the step search in the exact script printed translations in metres times 1e-3 (so 0.5 mm read as about 0.0). Fixed: translations are reported in mm and rotations in deg, with assertions that 0.5 mm prints 0.5 and 0.5 deg prints 0.5. Earlier logs from the buggy run are kept as superseded. The other scripts (task2.py, task2b.py, task2v.py, task2_core.py, tol_core.py) convert correctly; only the exact step search had the bug. Contact decisions in the buggy run were not affected by the unit error.

Method: exact replay with sampling stride 1. Coarse steps of 2 mm / 0.5 deg up to 30 mm / 5 deg, then refinement in 0.5 mm / 0.1 deg inside the first bracket. A non-monotonic contact between coarse steps could be missed. Variant a counts the shelf at all stages (with a -1.0 mm allowance outside insert); variant b excludes the shelf outside insert. Margin is in mm, negative means violated.

First unintended contact, rack move (seed 9312, y_c -10 mm):

| Move | Variant a | Variant b |
|---|---|---|
| x +/- 1 | > 30 mm (no contact) | > 30 mm |
| y +1 | 17.0 mm, insert, part-side | 17.0 mm, insert, part-side |
| y -1 | 12.0 mm, retract, hand-rack | 12.0 mm, retract, hand-rack |
| z +1 | 1.0 mm, set-down, part-shelf | 2.0 mm, release, hand-rack |
| z -1 | > 30 mm | > 30 mm |
| roll +1 | > 5 deg | > 5 deg |
| roll -1 | 3.8 deg, set-down, part-shelf | > 5 deg |
| pitch +1 | 0.2 deg, set-down, part-shelf | 0.3 deg, release, hand-rack |
| pitch -1 | 3.8 deg, set-down, part-shelf | > 5 deg |
| yaw +1 | 1.7 deg, retract, hand-rack | 1.7 deg, retract, hand-rack |
| yaw -1 | 2.4 deg, insert, part-side | 2.4 deg, insert, part-side |

Deterministic sensor cases (+/- 1 sigma per axis, variant a; first violation):

| Sensor case | z +1 | pitch +1 | other axes |
|---|---|---|---|
| encn | -0.60 mm part-shelf | -0.27 deg part-shelf | none |
| mount01n | -0.82 mm part-shelf | -0.41 deg part-shelf | none |
| mount05n | -2.21 mm part-shelf (variant b: -1.37 mm release, hand-rack) | -1.07 deg part-shelf (variant b: -0.06 deg release, hand-rack) | none |

Deterministic in-hand cases (variant a): 1 mm y- gives -0.27 mm (part-shelf); 2 mm y- gives -1.27 mm; 3 mm y- gives -2.27 mm; 0.5 deg yaw gives -0.93 (+) and -0.15 (-); 1 deg yaw gives -2.59 (+) and -1.97 (-); 2 deg yaw gives -5.01 (+) and -5.60 (-). Roll and pitch in-hand cases at 0.5 to 2 deg are clear. The in-hand y- and yaw cases are the set-down shelf margin, not hand contact.

Reading: the binding rack directions at y_c -10 mm are z up (1.0 mm for the part on the shelf, 2.0 mm for the hand at release), pitch +0.2 to +0.3 deg, and the y and yaw directions at 12 to 17 mm and 1.7 to 2.4 deg. Rack x and rack z down are not limiting within 30 mm. A camera height error of about 2.6 to 3.0 mm p95 (lead's figure) is larger than the 1.0 mm z-up limit, so height decides this case.

Not done: the 500-draw combined random cases (not run; the earlier linear screening is not reported as a result because the linear model differed from the exact replay by up to 9.9 mm); seed 7 and seed 9001 at -10 mm (seed 7 was stopped partway, its log is kept, no result); -3.5 mm; the set-down height margin study (task 2 follow-on); the release and retract study.

### Task 3 (planning time; partial; 2026-12-22T13:25Z, `date -u`; development; target below 3 s NOT met)

Scope: one accepted planner call at y_c -10 mm, seed 9312, recorded in-hand pose. Machine load about 37 to 48 on 32 cores; the runner process at nice 10 to 15. CPU time (time.process_time) was not recorded in the timing runs, so only wall time is reported.

Profile (cProfile, one call, wall 40.7 s under profiling, 39.8 s profiler total; load about 37):

| Function (own time) | Own s | Cumulative s | Calls |
|---|---|---|---|
| mujoco mj_geomDistance | 12.45 | 12.45 | 5.22 M |
| motion.py _solve_once (IK) | 4.20 | 10.71 | 1048 |
| insert_plan genexpr (hand geom loop) | 2.78 | 13.99 | 3.87 M |
| insert_plan _pieces_dist | 2.70 | 8.89 | 17340 |
| numpy zeros | 2.67 | 2.67 | 4.32 M |
| numpy einsum | 1.38 | 1.45 | 86286 |
| insert_plan _aabb | 1.08 | 1.73 | 34681 |
| numpy linalg solve | 1.01 | 2.09 | 75547 |
| insert_plan _ik_track | 0.00 | 10.73 | 8 |
| insert_plan _stage_row | 0.00 | 3.43 | 7 |
| insert_plan _hand_rack | 0.01 | 2.55 | 496 |
| MuJoCo model build (xml) | 0.71 | 0.71 | 1 |

Reading: about half the time is clearance queries (mj_geomDistance called 5.2 M times through _pieces_dist and _hand_rack); about a quarter is the IK solve (1048 calls, most of the rest of the time). Model build is 0.5 s and is not the cost. Grid sampling density is not the driver: the 376 clearance samples per call account for about 1.4 s of cumulative time in _clearance.

Timing variants (10 calls each, same acceptance: all accepted, failure None):

| Variant | Median wall s | Max wall s | Load (1 min) |
|---|---|---|---|
| base (current defaults) | 25.1 | 28.4 | about 40 |
| waist screen seeds 2 | 23.3 | 29.4 | about 45 |
| approach spacing 6 mm | 27.4 | 30.6 | about 39 |

None of these reaches the 3 s target. Results are noisy under the shared load, and the variants do not change the cost structure.

Not done: the fixed-path variant (path computed in the rack frame before the raise, IK re-solved for the measured base and in-hand pose, one full collision and joint-limit check, fallback to the full planner); the base perturbation sweep (0, 10, 20, 30 mm; 0, 2, 4, 6 deg); CPU time; parallel workers; the other two seeds; and the plan-before-raise timing. Because of the time spent, these were not run, so no acceleration claim is made.

### Correction to the task 2 partial entry (2026-12-22T13:26Z, `date -u`)

Seed 7 at -10 mm was not lost by the process; the coordinator's note named processes 1445655 and 1445656 as superseded old runs, which was wrong. They were the fixed-unit runs. Seed 9312 completed (committed above). The seed 7 run was stopped by the agent to free the machine, so the seed 7 table has no result. This is recorded as an operating decision, not as a tolerance result.

### Pre-registration: height margin h and release/retract (registered 2026-12-22T13:26Z, before computing)

(1) Set-down height margin. Quantity: insert and hold h above the planned set-down height, h in {0, 2, 4, 6, 8, 10} mm, then lower until the shelf carries the part (contact detected by hand/arm load, not by truth). For each h: the largest rack z error (up and down) and pitch error tolerable for part AND hand, using the exact replay on the set-down segment; the upper limit set by the opening above (the upper rack/ceiling geoms of the destination opening); the drop and tilt if the detection is 1, 2 and 3 mm late. Honest limit registered now: the exact replay uses the planner's fixed set-down segment; changing h requires re-planning the lowering, which is not run here. If the lowering cannot be replayed, the result will say so and give only the first-contact geometry at the planned height.

(2) Release and retract. Quantity: the geom pair and rack box limiting the 1.55 mm release/retract hand clearance at seed 9312 y_c -10 mm (and y_c 0 for comparison), and whether a first lift or slide of 2, 3, 4 and 5 mm, or a different opening order, raises it. The planner limits are unchanged; no relaxation.

(3) Seeds 7 and 9001: the -10 mm rack-axis table with the same method as seed 9312.

(4) 500 combined draws by exact replay if the time per draw allows; otherwise the number stated with an exact binomial interval.

### Correction: finger joint mapping in the replay (2026-12-22T14:11Z, `date -u`)

The planner stores segment angles in motor order: the arm bank returns poses[:, 7:][:, order] with order = jnt_qposadr[actuator] - 7. The replay in tol_core.sample_minima wrote them as qpos[7:50] = q43, which is only correct where order is the identity. For actuators 39 to 42 the qpos addresses are 48, 49, 46, 47, so the index and middle finger values are swapped in the replay. The corrected write is qpos[7 + order] = q43.

Effect at seed 9312, y_c -10 mm, nominal rack (hand_rack minimum over each stage, mm; part values unchanged):

| Stage | Hand, replay as before | Hand, corrected | Part shelf | Part side |
|---|---|---|---|---|
| insert | 13.26 | 11.83 | 7.96 both | 14.32 both |
| set-down | 5.03 | 3.60 | -0.27 both | 16.92 both |
| release | 1.56 | 1.55 | -0.27 both | 16.92 both |
| retract | 1.56 | 1.55 | -0.27 both | 14.32 both |

Reading: the release and retract hand values now equal the planner's 1.55 mm, which supports the correction. The insert and set-down hand values in the earlier task 1 table are about 1.4 mm too high, so the planner-side figures in task 1 for hand at insert and set-down need recomputing; the part values and the release and retract hand values do not change.

Consequences: the task 2 first-contact table (seed 9312, 7, 9001) is affected only where a hand limit at insert or set-down could have been the first contact; the listed binding hand contacts are at release and retract (unchanged). The seven-seed task 2 table therefore stands for the listed entries, but hand-at-insert and set-down contacts were not searched under the corrected mapping. The random exact draw run (encn, 20 draws, pass counts 14 and 17) used the uncorrected mapping, is invalid, and was stopped. Task 1 hand rows for other y_c and seeds, and the height-margin study, are not recomputed.

### Regression against the planner report, and the hand limit (2026-12-22T14:24Z, `date -u`)

Start check for every table (scratch script regress_check.py): replay stage minima against the planner's own stage report (stages[].hand_rack_min_mm and clear_rack_min_mm in the planner output).

- Hand: the planner's hand_rack includes the palm geom on the wrist link (insert_plan.py about line 437: WRIST_PARENT is appended to hand_geoms). The replay must therefore use min(hand, wrist). With the corrected finger mapping and min(hand, wrist), all 72 non-capped hand rows match within 0.02 mm (seeds 9312, 7, 9001; all y_c; insert, set-down, release, retract). The 54 capped rows (50 mm) are not compared.
- Earlier validation compared the planner's hand value with our wrist-only value at y_c 0. That hid the palm and finger-mapping errors. It is wrong and is retired.
- Nominal hand-or-wrist minimum at insert, seed 9312, by y_c (planner, mm): 0 -> 2.75; -3.5 -> 6.25; -5 -> 7.74; -7 -> 9.74; -10 -> 11.83; -13.5 -> 11.83. From -10 mm on the limit is the hand, not the wrist.
- Part-rack, retract and walk posture: the replay does not match the planner there, and the cause is the part pose, not the hand. insert_plan.py _stage_row (about lines 2436 to 2440) passes the released part pose (rel) to _clearance once the part has left the hand; the planner then keeps the part in its settled pose in the opening. The replay keeps the part at the in-hand pose computed from the moving wrist, so at retract the part still sits 0.27 mm into the shelf in the replay (planner 0.00 to 0.02) and at walk posture it is 30.7 mm away (planner 8.0). This is an inference from the code, not yet verified by a replay with the settled pose. Until it is, the replay's part-rack values after release are not used for any claim. Insert, set-down and release part-rack values match the planner.

### Corrected 9312 single-axis table, y_c -10 mm (2026-12-22T14:39Z, `date -u`)

Old (uncorrected mapping) and new (corrected mapping), seed 9312, variant a unless marked b. The table was run with the corrected finger mapping and the old table is kept.

| Axis | Old (a) | New (a) | New (b) |
|---|---|---|---|
| x +/-1 | beyond 30 mm | beyond 30 mm | beyond 30 mm |
| y +1 | 17.0 insert part-side | 17.0 insert part-side | same |
| y -1 | 12.0 retract hand-rack | 13.0 insert wrist-rack (-0.26) | same |
| z +1 | 1.0 set-down part-shelf | 1.0 set-down part-shelf | 2.0 release hand-rack (-0.45) |
| z -1 | beyond 30 mm | beyond 30 mm | beyond 30 mm |
| roll +1 | beyond 5 deg | beyond 5 deg | beyond 5 deg |
| roll -1 | 3.8 set-down part-shelf | 3.8 set-down part-shelf | beyond 5 deg |
| pitch +1 | 0.2 set-down part-shelf | 0.2 set-down part-shelf | 0.3 release hand-rack (-0.20) |
| pitch -1 | 3.8 set-down part-shelf | 3.8 set-down part-shelf | beyond 5 deg |
| yaw +1 | 1.7 retract hand-rack | 1.8 insert wrist-rack (-0.17) | same |
| yaw -1 | 2.4 insert part-side | 2.4 insert part-side | same |

The y -1 and yaw +1 limits move from the hand at retract to the wrist at insert under the corrected mapping. Part-side and part-shelf limits are unchanged. The planner's hand_rack is min(hand, wrist), so at the planner level these two limits are the wrist at insert. Files: task2exact_9312_-10.0_uncorrected.json and task2exact_9312_-10.0_corrected.json (scratch).

### Height-margin study, approximate model (2026-12-22T14:44Z, `date -u`; seed 9312, y_c -10 mm, corrected mapping; scratch h_study.py)

Model (registered before running): rack height error e applied to every stage. Hand held h above the planned set-down during insert (rack offset e-h for insert only). After release the part is at its settled pose: the in-hand pose at the release-end posture, shifted by e. Metric: min(hand, wrist) to rack and part to shelf/side, mm. Not a re-plan: the lowering and set-down path are the planned ones, so late detection and the true lowering motion are not modelled. Upper limit from the opening above is not identified (the hand/wrist insert minimum saturates at 12.74 mm for h of 2 mm and more, from a geom not identified here).

| e (mm) | h (mm) | Insert hand/wrist | Insert part-shelf | Insert part-side | Release hand/wrist | Release part-shelf | Retract hand/wrist |
|---|---|---|---|---|---|---|---|
| -3 | 0 | 12.74 | 10.96 | 16.27 | 4.55 | -0.27 | 4.55 |
| -3 | 2 | 12.74 | 12.96 | 16.91 | 4.55 | -0.27 | 4.55 |
| -3 | 4 | 12.74 | 14.96 | 16.91 | 4.55 | -0.27 | 4.55 |
| -3 | 6 | 12.74 | 16.96 | 16.91 | 4.55 | -0.27 | 4.55 |
| -3 | 8 | 12.74 | 18.96 | 16.91 | 4.55 | -0.27 | 4.55 |
| -3 | 10 | 12.74 | 20.96 | 16.91 | 4.55 | -0.27 | 4.55 |
| 0 | 0 | 11.83 | 7.96 | 14.32 | 1.55 | -0.27 | 1.55 |
| 0 | 2 | 12.74 | 9.96 | 15.58 | 1.55 | -0.27 | 1.55 |
| 0 | 4 | 12.74 | 11.96 | 16.91 | 1.55 | -0.27 | 1.55 |
| 0 | 6 | 12.74 | 13.96 | 16.91 | 1.55 | -0.27 | 1.55 |
| 0 | 8 | 12.74 | 15.96 | 16.91 | 1.55 | -0.27 | 1.55 |
| 0 | 10 | 12.74 | 17.96 | 16.91 | 1.55 | -0.27 | 1.55 |
| +3 | 0 | 8.83 | 4.96 | 9.24 | -1.45 | -0.27 | -1.45 |
| +3 | 2 | 10.83 | 6.96 | 10.72 | -1.45 | -0.27 | -1.45 |
| +3 | 4 | 12.74 | 8.96 | 14.93 | -1.45 | -0.27 | -1.45 |
| +3 | 6 | 12.74 | 10.96 | 16.27 | -1.45 | -0.27 | -1.45 |
| +3 | 8 | 12.74 | 12.96 | 16.91 | -1.45 | -0.27 | -1.45 |
| +3 | 10 | 12.74 | 14.96 | 16.91 | -1.45 | -0.27 | -1.45 |

Reading: h adds 1 mm of part-shelf clearance at insert per mm of h, and the hand/wrist insert minimum rises to 12.74 mm for h of 2 mm or more. The release and retract hand/wrist clearance does not depend on h (the release is at the planned height in this model). Rack height +3 mm gives a hand collision at release (-1.45 mm) regardless of h, so h cannot fix a +3 mm rack error in this model. Rack height -3 mm gives 4.55 mm at release. The part-shelf value stays at -0.27 mm because the settled part follows the shelf in the model; the real drop and tilt on late detection are not computed. Rack +1 mm is the part-shelf limit at set-down from the axis table.

### Correction to the height-margin table of ce350c65 (2026-12-22T14:45Z, `date -u`)

The release and retract rows of the height table (the e -3, 0, +3 rows at release and retract, hand/wrist 4.55, 1.55, -1.45) are INVALID. The script kept the hand at its planned height and placed the part on the shifted shelf, so the hand clearance equals 1.55 - e by construction. That is a modelling error, not a result. The statement "h cannot fix the release collision at e +3" is also withdrawn: when the hand lowers the part until it touches, hand and part stop at the real shelf and the hand-shelf clearance is about 1.55 mm for every e (see the lower-to-contact cases below). The insert rows (part-shelf rising 1 mm per mm of h; hand/wrist 12.74 mm for h of 2 or more) are not affected by this error.

### Lower-to-contact, overtravel, release above contact, raised pull-back (2026-12-22T14:46Z, `date -u`; seed 9312, y_c -10 mm, corrected mapping; scratch h2_study.py)

Rack frame: hand joints fixed at the planned posture; rack offset R moves the shelf. Hand-shelf clearance D = 1.55 - R at release and retract (nominal 1.55 mm). Model: insert R = e - h; lower to contact with overtravel o gives R = o, with the part held in the hand (rigid), so overtravel shows as part-shelf penetration; release above contact by s gives R = -s before the drop; the raised pull-back gives R = -r for the retract stage. Hand-part (finger) clearance is not computed in this replay. Rigid in-hand pose is assumed throughout.

Insert, travel = h - e (hand descent from insert height to contact):

| e (mm) | h (mm) | Travel (mm) | Hand/wrist (mm) | Part-shelf (mm) |
|---|---|---|---|---|
| -3 | 0 / 4 / 10 | 3 / 7 / 13 | 12.74 | 10.96 / 14.96 / 20.96 |
| 0 | 0 / 4 / 10 | 0 / 4 / 10 | 11.83 / 12.74 / 12.74 | 7.96 / 11.96 / 17.96 |
| +3 | 0 / 2 / 4 / 10 | -3 / -1 / 1 / 7 | 8.83 / 10.83 / 12.74 / 12.74 | 4.96 / 6.96 / 8.96 / 14.96 |

Reading: travel is negative (the hand would have to rise) for e = +3 when h is 0 or 2, so h must be at least 3 mm for a +3 mm rack error. Insert clearance is not the limit for any h shown. Travel reaches 13 mm at e = -3, h = 10.

Lower to contact, release and retract, with overtravel o (hand-shelf and part-shelf, mm; the same for every e because the hand stops on the real shelf):

| Overtravel o (mm) | Hand/wrist to shelf | Part-shelf |
|---|---|---|
| 0 | 1.55 | -0.27 (touching) |
| 0.5 | 1.05 | -0.77 |
| 1 | 0.55 | -1.27 |
| 2 | -0.45 (hand contact) | -2.27 |

Overtravel above about 1.5 mm brings the hand into the shelf, and the part penetrates the shelf by o + 0.27 mm.

Release 1, 2, 3 mm above contact, hand-shelf clearance during and after release (before the drop of s; the drop is for simulation to judge, not computed here):

| Release height above contact s (mm) | Hand/wrist to shelf (mm) |
|---|---|
| 1 | 2.55 |
| 2 | 3.55 |
| 3 | 4.55 |

The part-shelf values for these rows are the floating part before the drop and are not meaningful after the drop; after the drop the part sits on the shelf (-0.27 mm by construction). The drop height is s.

Hand raised before the pull-back, after release at contact (retract stage):

| Raise r (mm) | Hand/wrist to shelf (mm) |
|---|---|
| 0 | 1.55 |
| 2 | 3.55 |
| 4 | 5.55 |

Hand-to-part clearance for the raised pull-back (fingers still open, part on shelf) is not computed here; it needs the finger path and is open.

### Registration before computing: hand-to-part after pull-back and contact detection (2026-12-22T14:47Z, `date -u`)

(A) Hand-to-part clearance, part resting on the shelf (settled pose), hand raised 0, 2, 4 mm and pulled back, with the corrected finger order and the planner's opened finger posture (the release-end posture); also a wider opening if joint limits allow. Method: replay hand geoms (hand and wrist) against the part pieces at the settled pose; report the minimum per raise. Limits unchanged.

(B) Contact detection from permitted signals only: arm joint encoders, commanded positions, and motor torque estimates as the robot reports them. No contact arrays and no simulated forces from the plant. Use only existing records in which the part really touched the shelf or a side during set-down; truth contact is used only for scoring. Report detection delay (ms and mm) at 5, 10 and 20 mm/s lowering speed, and false alarms on hold records. Requirement: overtravel at most 1 mm. If no record has a clean set-down contact, say so and propose the smallest bench run (not started).

Order: finish the seed 7 axis run if it is already running (it is), then stop the seed 9001 table and the draws, since the insertion path may move to another opening (D07).

### Hand-to-part after the raised pull-back (2026-12-22T15:06Z, `date -u`; registered item A; seed 9312, y_c -10 mm, corrected mapping; scratch hp_study.py)

Part on the shelf at its settled pose; hand and wrist geoms against the part geoms over the planned retract postures. The raise of r is represented by moving the part down by r relative to the hand (the hand-shelf effect of the raise is in the earlier table). Minimum over the retract samples, mm:

| Raise r (mm) | Hand/wrist to part (mm) |
|---|---|
| 0 | -0.11 |
| 2 | -1.23 |
| 4 | -2.87 |

Reading: at the planned retract the fingers and palm already overlap the part by about 0.1 mm (the planner's own retract hand-part value for seed 9312 is -0.17 mm, the same sign and close, not identical; the two use different sample sets). A raise inside the opened grip makes the overlap larger by about the raise amount, so with the fingers still around the part the raise is not free. The raise helps only once the fingers have cleared the part sideways. A wider opening was not run. Hand-to-part for other seeds and y_c is not computed.

### Contact detection from permitted signals (registered item B): not done

No record was read in this step. The survey of which records contain a real set-down contact, and the detection delay at 5, 10 and 20 mm/s, is open. Proposed smallest bench run if no record has a clean contact: a single set-down at 5 mm/s with the rack raised by 1 mm, logging joint encoders, commands and motor torque estimates only, with truth contact logged for scoring. Not started.

### Seed 7 single-axis table, y_c -10 mm, corrected mapping (2026-12-22T15:06Z, `date -u`; seed 9001 not run, stopped as instructed)

Old (uncorrected) and new (corrected), variant a unless marked b:

| Axis | Old (a) | New (a) | New (b) |
|---|---|---|---|
| x +/-1 | beyond 30 mm | beyond 30 mm | beyond 30 mm |
| y +1 | 17.0 insert part-side | same | same |
| y -1 | 12.0 insert (wrist side) | same | same |
| z +1 | 1.0 set-down part-shelf | same | 3.0 release hand-rack (-0.45) |
| z -1 | beyond 30 mm | same | same |
| roll +1 | beyond 5 deg | same | same |
| roll -1 | 3.6 set-down part-shelf | same | beyond 5 deg |
| pitch +1 | 0.2 set-down part-shelf | same | 0.5 release hand-rack (-0.39) |
| pitch -1 | 3.8 set-down part-shelf | same | beyond 5 deg |
| yaw +1 | 1.7 insert | same | same |
| yaw -1 | 2.4 insert | same | same |

The corrected mapping leaves variant a unchanged for seed 7 and changes variant b at release for z +1 and pitch +1, where the hand-shelf limit becomes the binding entry.

### Lift with the part, then open and pull back (2026-12-22T15:08Z, `date -u`; seed 9312, y_c -10 mm, corrected mapping; scratch lift_study.py)

Lower to contact, lift hand and part together by b (closed grip), open there (part drops b), pull back at that height. Hand to shelf follows the rack-frame rule (1.55 + b). Hand to part with the part dropped by b (same relative motion as a raise by b), minimum over the retract samples, mm:

| b (mm) | Hand/wrist to shelf (expected) | Hand/wrist to part |
|---|---|---|
| 1 | 2.55 | -0.39 |
| 2 | 3.55 | -1.23 |
| 3 | 4.55 | -2.07 |

Every variant ends with hand-to-part below 0. The opening movement itself is not separately resolved in this replay: the replay starts from the planned open posture and does not model the finger closing-to-opening sweep.

Wider opening (finger joints shifted together, clipped to joint range, retract postures; hand-to-part, mm): +0.1 rad gives -8.74; +0.2 rad gives -16.01; -0.1 rad gives -2.91; -0.2 rad gives -8.01. The planned posture (-0.11 at zero shift) is the best of these uniform shifts. A per-joint opening direction was not searched.

Conclusion for this grasp: lifting after the opening does not give hand-to-part clearance in this model. A release at contact with about 1.5 mm to the shelf, or another opening order or grasp, is needed.

### Contact detection: record survey (registered item B, now with priority; result: no clean record)

Stores searched: held-out dev store (60 held-out runs with evaluation.npz) and run directory (one destination log, cell-20261220T015408-a80ddf).

- Held-out runs cover pick, align, close and lift. The truth flag in evaluation.npz column 1 (part on any fixture) is true from align onward, so it marks the source rack, not a set-down. No run has a set-down or insert stage.
- The one destination log has only dest_approach rows (162) and one failed row. No insertion into the trim rack is recorded.
- Conclusion: no existing record has a clean rack contact at set-down or insert, so offline detection delay and false alarms cannot be measured from these records.

Proposed bench run (design only, approved; not started; to be run with the new constant-waist stance, agent aacc98): lower at 5 mm/s from 5 mm above contact, with rack height error -3, 0 and +3 mm. Log joint encoders, commands and motor torque estimates only. Truth contact (evaluation contact flags, part-rack) is for scoring only. Report detection delay in ms and mm at 5, 10 and 20 mm/s, false alarms on hold records, and overtravel. Requirement: overtravel at most 1 mm (hand touches at about 1.5 mm).

### Registration: contact detection on the bench insert records (2026-12-22T15:10Z, `date -u`)

Scope: the bench JSON runs with rack_log part-rack ticks (14 files, 12 run ids; standoff store has three runs). These are collisions at insert speed, not gentle set-downs, so the result answers only whether the permitted signals show the first contact at all and how fast. Not set-down speeds.

Signal classes (from insert_bench.py rack_log, around lines 1703 to 1714): permitted are arm_qerr (commanded minus measured joint), arm_qd (measured joint rate), arm_ctrl (commanded control), arm_pd (kp times the tracking error, computed from commands and encoders) and arm_ff (feedforward). Not permitted: arm_force (d.actuator_force, a plant value). The real torque estimate is not logged; arm_pd is used as the closest permitted torque proxy, and the model-based residual is the feedforward minus the PD output.

Method (fixed before running): statistic s(t) = max over arm joints of |arm_qerr(t) - median of the same joint over no-contact ticks of that run|. Threshold = the maximum of s over the no-contact ticks of the same run (raise, hold, bridge stages before the first part-rack tick), with a 2 mm/rad-free margin of zero. Detection = first tick with s above the threshold after the first truth contact is measured, not before; delay = detection time minus first truth contact (ms); travel = commanded hand travel between those ticks (mm); direction = sign of the qerr deviation on the joint with the largest deviation. False alarms per minute are measured on the no-contact ticks of each run. Truth contact (part_rack) is used for scoring only.

Distinct motions: identical part-trace file sizes or identical first-contact times are counted once.

### Contact detection on the bench insert records: results (2026-12-22T15:11Z, `date -u`)

NOT set-down speeds. These are collisions at insert or step-in speed (travel about 40 to 90 mm after contact in the detected runs), so they answer only whether the permitted signals show the first contact and how fast.

Method as run (scratch detect_bench2.py; deviations from the registration noted): window [t0 - 1.0 s, t0 + 1.0 s] around the truth first part-rack tick. Statistic: max over the 7 arm joints of |arm_qerr - causal median of the previous 0.2 s|, which removes the motion-induced tracking error. Threshold T = 0.0188 rad, the maximum of the statistic over the pre-contact 1 s of all contact runs (pooled). Detection = first tick after t0 with the statistic above T. False alarms: three hold runs of about 0.24 min each, 0 alarms. The first version (whole-run median, threshold 0.166 rad) was discarded: its detections were seconds late. Its output is in detect_bench.json. Not used for detection: arm_force (plant actuator force) and normal_force_N (truth only). Signals used: arm_qerr and hand_pos_mm.

Distinct motions. Same first-contact time and part-trace size: bench store 1 and bench store 2 (one motion). bench store 4 and bench store 5 (one motion). bench store 6 is at 9.582 s against 9.581 s, but its part-trace size differs, so it is counted as separate. Total distinct insert or step-in motions: 12 (bench store 9 is a raise-stage contact, counted once).

| Run (distinct) | Truth first contact (s), stage | Detected | Delay (ms) | Travel (mm) | Direction (joint, sign) |
|---|---|---|---|---|---|
| harness-slowraise-9312 / slowraise-policy-9312 | 13.05 insert | no | - | - | - |
| slowraise-oracle-9312 | 11.90 insert | yes | 600 | 41 | joint 5 - |
| oracle-replan-9312 / milestone-fuse-9312 | 9.58 insert | yes | 911 | 78 | joint 5 - |
| milestone-4l-9312 | 9.58 insert | yes | 918 | 71 | joint 5 - |
| milestone-reestimate-9312 | 10.16 insert | no | - | - | - |
| diag-rigid-9312 | 9.44 insert | yes | 598 | 92 | joint 1 - |
| ae4-static-9312 | 14.46 insert | yes | 593 | 59 | joint 1 - |
| ae4-base-9312 | 8.54 insert | no | - | - | - |
| milestone-liveref-9312 | 7.35 raise trim | no | - | - | - |
| standoff2-live-7 | 9.12 step-in | no | - | - | - |
| standoff2-live-9001 | 8.98 step-in | yes | 55 | 18 | joint 4 + |
| standoff2-live-9312 | 9.55 step-in | no | - | - | - |

Summary: 6 of 12 distinct motions detected, 6 missed. The first-contact detections are 55 to 918 ms after truth, and the detections that fire occur after 40 to 90 mm of travel. Joint index is the arm index (0 to 6) in the record. The hold-run false-alarm count is based on 0.73 min in total, so it is a weak estimate.

Reading: at this speed the qerr statistic fires within 1 s of the first contact in only 6 of 12 motions, so the permitted signals do not yet show the first contact in a useful time. The torque-residual and the real motor torque estimate are not in these logs; a residual model needs them. Not set-down speeds; no claim about gentle contact.

### Registration: compliant set-down (grip holds; 2026-12-22T15:12Z, `date -u`)

Offline, seed 9312, set-down pose, no bench run. Steps: (1) vertical hand stiffness from the joint gains used in the bench, K = inv(J diag(1/Kp) J^T), arm joints only; then legs and waist added separately; force per mm of commanded overtravel and joint error per mm. Gains from motion.py (shoulder and elbow 255, wrist 120, waist 600, ankle 650). (2) Slip or tilt force in the grip: only if a retention record holds the friction and pad forces; any truth value labelled as evaluator data, moment included. (3) Usable commanded-overtravel window against rack height error -3 to +3 mm and hand height error. (4) Quiet-hold joint noise projected on the step-1 pattern, detectability at 5 mm/s, false alarms per minute, from the hold records. (5) Release remedy: move the command back to the measured posture plus the part-free gravity term before opening, from encoders and the model. Also check whether the bench can log a motor torque estimate as the real G1 reports it; no plant actuator force unlabelled.

Addenda to the contact-detection entry (4598b100): (a) the threshold was taken from the same contact runs it is scored on, so 6 of 12 is optimistic. (b) bench store 6 shares its first-contact time (9.58 s) with bench store 4; the hand paths up to contact are compared below and the count is corrected to 11 if they are the same motion.

### Compliant set-down: results (2026-12-22T15:13Z, `date -u`; seed 9312, set-down pose, corrected mapping; scratch stiffness.py; no bench run)

(a) Detection addendum. The threshold was taken from the same contact runs it is scored on, so 6 of 12 is optimistic. (b) bench store 6 and bench store 4 share the first-contact time (9.58 s), but their hand paths differ up to contact: hand position differs by up to 2.05 mm (mean 0.38 mm), and arm control by up to 0.26. They are not the same motion, so the count stays at 12 distinct runs (11 if the two are merged as near-duplicates).

(1) Vertical hand stiffness, K = inv(J diag(1/Kp) J^T), joint gains from motion.py (shoulder and elbow 255, wrist 120, waist 600):
- Arm only (7 joints): Kz = 6.40 N/mm (diagonal 15.8, 11.7, 6.4 N/mm). Force per mm of commanded overtravel: 6.4 N. Joint error per mm of hand displacement (rad): shoulder 0.0012, 0.0060, -0.0023, 0.0040, -0.0003, 0.0021, wrist 0.
- Arm plus waist (10 actuators): Kz = 6.18 N/mm; waist adds three joint errors (about -0.005 rad in the second waist joint per mm, -0.0009 in the third). Waist is in series with the arm, so the stiffness falls slightly.
- Legs: 12 leg actuators were included and changed nothing at four digits, so the Jacobian gives no leg contribution to the hand here. The floor coupling through the pelvis is not represented by this calculation, so this is a bound, not a measurement.

(4) Quiet-hold noise (three standoff2 hold records, 9000 ticks, qerr projected on the arm pattern): projected standard deviation 0.00057 rad. A 3-sigma detection of the vertical force is 1.4 N, which is 0.22 mm of commanded overtravel. This is for a quiet hold only. At 5 mm/s the motion tracking error is not removed by this noise estimate, so the 5 mm/s detectability is not established. False alarms per minute: not measured. A 3-sigma one-sided test gives 0.27 percent of ticks under Gaussian noise; the per-minute count depends on the sample correlation, which is not measured here (the hold records are 0.7 min in total).

(2) Slip or tilt force in the grip: NOT DONE. The stored records hold no pad normal or tangential forces: the pad detail (normal, tangential, friction) exists only in the in-process bench logger and is not saved in the JSON records. The slip force therefore needs a bench log of pad forces, which is evaluator data and must be labelled as such.

(3) Usable commanded-overtravel window: NOT DONE in full. With Kz = 6.4 N/mm the overtravel force is 6.4 N per mm, so the window is set by the slip force (step 2), which is missing. Against rack height error -3 to +3 mm and the hand height error, the window cannot be given yet.

(5) Release remedy (design, not run): before opening, set the command back to the measured posture plus the part-free gravity term, from encoders and the model. A stored overtravel of 1 mm would otherwise push the hand down by the joint errors above (about 0.006 rad on the second shoulder joint) when the fingers open. The remedy removes that stored error. It is not verified on the bench.

Motor torque estimate: the bench has no torque estimate of the real G1 (the only torque field, actuator_force, is the plant's actuator force and may not be used). No logging addition was made; the real estimate needs the robot's SDK field name, which is not in the repository. Not done.

### Correction: pad forces exist in the stored records (2026-12-22T15:14Z, `date -u`)

The statement in the compliant set-down results that the stored records hold no pad forces is WRONG. The part-trace files of two runs hold per-contact pad data under the keys "pads" and "pads_fields": ae4-static-9312 (static-hold store, 2075 ticks) and ae4-base-9312 (baseline store, 1475 ticks). Fields: geom, class, normal_N, tangential_N, mu, pos_part_m, normal_world_into_part. These are simulator contact values (truth, evaluator data); they may be used for slip analysis labelled as evaluator data, not as a detection signal. First tick (5.201 s, hold): thumb 8.60 N normal, 1.19 N tangential, mu 1.0; middle 4.89 / 1.66, mu 1.7; index 3.86 / 1.59, mu 1.7. The slip margin is computed below.

### Slip margin from logged pad forces, and detection noise in slow phases (2026-12-22T15:16Z, `date -u`; EVALUATOR DATA for pad forces; scratch slip_lp.py, slip_run.py, slow_noise.py)

Slip margin (static friction cones, square inner approximation; normal forces as logged; part weight 1.32 N at the inertial centre; external vertical force applied at one pad position at a time; positive = upward on the part):
- Hold tick (5.201 s, static-hold store): largest upward force before slip 5.95 N (applied at the thumb position), 7.72 N (middle), 6.73 N (index). Largest downward force 4.3 to 5.0 N.
- Raised pose: in both stored runs the pads report no contact at the walk posture (zero pads), so no raised-pose slip limit exists in the records.
- Index unloading (static hold 90 deg, 9.09 s; the two-pad tick of the static-hold store): only thumb and middle pads have contact. The friction-cone problem is infeasible even with zero external force, so two pads with the logged normals cannot hold the part statically.

Detection noise in slow phases (no rack contact; stages raise trim, settle, free settle, reestimate hold, hold; 0.98 min over 19 records): residual = projection of arm qerr on the vertical pattern minus its causal 0.5 s median. Gravity of arm and part is not subtracted explicitly (no projection of the gravity model onto these logs); the causal median removes the slow offset instead. Noise standard deviation 6.9 N (0.0085 rad). False alarms per minute at 4, 5, 6 N: about 19000, 16000, 13000 per minute (threshold 0.0050, 0.0062, 0.0074 rad).

Conclusion: a stop force of 4 to 6 N is not detectable with this residual during slow motion (noise 6.9 N against 4 to 6 N thresholds), and the false-alarm rate is unusable. With the hold-state slip limit of about 6 N upward (thumb point), a stop force of 4 N leaves a margin of about 2 N and 6 N leaves none. The grasp does not support a force-based stop at this resolution: the stop must come from geometry or from a pre-planned travel, not from a 4 to 6 N detection. The two-pad state (index unloaded) cannot hold the part statically under the logged normals, so set-down after index unloading is not supported by this grasp.

### Limits on the slip and noise results, and registration of the drop-release check (2026-12-22T15:17Z, `date -u`)

Limits (a): the statement "a force-based stop does not work with this grasp" is NOT shown. The 6.9 N noise comes from phases with fast arm motion (the raise turns the hand about 165 deg) and is counted per tick at 1 kHz (about 19000 of 60000 ticks). It shows only that this residual is unusable in those phases, without a tracking-lag model. A steady 5 mm/s lowering is untested.

Limits (b): the forces in the slip LP act at the pad positions. The shelf pushes at the lower edge of the part, with a longer lever, so the real limit may be lower. The two-pad state was judged infeasible from one tick's logged normals; the part stayed in the hand at 92 deg with 0.65 mm in the last second, so that judgement is not yet supported. Not yet done: the near edge, middle and far edge loads, and a 1 s mean over several ticks at the two-pad state.

Registration (drop-release, no contact sensing): release above the shelf and let the part drop. With a nominal height of 3 mm and rack error -3 to +3 mm, the drop is 0 to 6 mm and the hand stays at least 1.55 mm above the shelf. The limit is the dropped part lying against a finger (hand to part -0.39, -1.23, -2.07 mm at b = 1, 2, 3 mm). Checks, offline, seed 9312, y_c -10 mm, corrected mapping: (1) which finger link touches the part at b = 0, 1, 2, 3, 6 mm and where; (2) per-joint search of the opened posture (7 finger joints within limits) for the maximum of the smallest of hand-to-part, hand-to-shelf and hand-to-side, at b = 0, 3, 6 mm over the pull-back path, then the opening motion from the closed grip; (3) if no posture gives at least 1 mm, vary the pull-back direction with arm limits ignored at first. Report the best smallest clearance per b.

### Drop-release results, slip at the lower face, and the two-pad window (2026-12-22T15:26Z, `date -u`)

Setup: seed 9312, y_c -10 mm, corrected mapping. The part is held at its settled release pose (no part dynamics; the real fall pose is not simulated). Rack nominal, so the hand-to-shelf clearance at release equals the drop b plus 1.55 mm. Clearance = smallest of hand-to-part, hand-to-side-walls and hand-to-shelf over the retract path.

1. Limiting link, planned posture (retract path, stride 12): the index finger distal link (right_hand_index_1_link) against the index pad geometry on the part, at a mid-pull-back sample (k=24), for every drop height: b=0 0.46 mm, b=1 -0.39 mm, b=2 -1.23 mm, b=3 -2.07 mm, b=6 -4.34 mm. Side walls 12.7 mm and shelf clear at that sample.

2. Opened-posture search, all 7 finger joints free within limits (coordinate search, 5 grid values per joint, 2 passes, path stride 8, then verified at stride 2; arm at the planned path):
- b = 0: best smallest clearance -0.11 mm (index distal link against the part, path sample k=28). Below 1 mm.
- b = 3: best 2.32 mm (thumb distal link against the part, at the release start, k=0). Opening motion from the closed grip (fingers interpolated, arm at release pose): minimum 2.32 mm.
- b = 6: best 2.43 mm (thumb distal link against the part, k=0). Opening motion minimum 2.34 mm.
The b = 3 and b = 6 postures are different from the b = 0 posture (per-joint values are per drop height).

3. Pull-back direction (only run because b = 0 is below 1 mm). Palm offset of 10 mm along a world axis, linear over the path, arm re-solved by damped least squares on palm position (arm joint limits ignored), fingers at the b = 0 posture, stride 6 then stride 2 for the best case:
- b = 0: +x 0.31 mm, -x 0.83 mm, -y -1.36 mm, +y 1.56 mm (stride 2; limited by the release shelf clearance, not a finger). +y reaches 1 mm at b = 0.
- b = 3 with +y: 0.06 mm (index against the part). b = 6 with +y: -2.03 mm. So +y is not a general answer; the posture and direction must be chosen per drop height, and the b = 3 and 6 results above are from the planned direction.
Caveat: the arm solution ignores joint limits and the 10 mm lateral offset has not been checked against the rack side walls on the real arm path.

Slip at the lower face (evaluator data, static hold tick 5.201 s and the two-pad window 9.09 to 10.09 s; friction-cone LP as in the earlier notes):
- Hold tick: the lowest lower-face vertices of the part lie within 1.5 mm of each other, so the near, middle and far points are essentially one point. Upward limit from the shelf at that point 1.8 N, downward limit -2.1 N. Against 5.95 N upward at the thumb pad in the same LP. The shelf lever is therefore much weaker than the pad-based value for this face, but the three-point spread was not captured; a wider lower band was not run.
- Two-pad window: 100 ticks with two pads (thumb and middle), in every tick infeasible at all three edge points, under both the inner square cone (0 of 100) and an outer 16-sided polygon that contains the friction disc (0 of 100). At 9.091 s the thumb carries 5.04 N normal and 5.04 N tangential (= mu N, at the cone edge) and the middle 7.43 N normal and 3.17 N tangential. The outer test is a proof: with only these two pads and these logged normals, weight cannot be balanced by any external load at the lower face. The 1 s mean therefore has no feasible tick to average.
- Reading: the claim that the part cannot be held in this state is not supported as a physical result. The logged pad list does not carry the full support (the part stayed in the hand at 92 deg with 0.65 mm in the last second), so there is contact or dynamics outside this static model. The two-pad state is not established as holdable or not holdable here.

### One posture for drop heights 1 to 7 mm, independent check, and a registered component test (2026-12-22T15:36Z, `date -u`)

Correction first: the replay part set (146 part geoms) omitted the part skin geometry (part_S15_skin). The closest hand-part pair at b = 1 is the middle pad against that skin (3.39 mm, not 5.36 mm). Earlier part values in these notes, including the 2.32 and 2.43 mm at b = 3 and 6 (sections above), were computed without it and are too high. Corrected: the b = 3 posture gives 1.75 mm (index pad vs skin), not 2.32 mm.

1. One opened posture for b = 1 to 7 mm (nominal 4 mm, rack error +-3 mm). Coordinate search over the 7 finger joints, objective = min over b of the retract-path minimum of min(part, side, shelf), skin included, verified at stride 1. Best posture (motor order 36 to 42): -0.107, -0.468, -0.94, 0.0, 0.242, 0.174, 0.069 rad. Result: 0.32 mm, limited by b = 1 (index distal link vs the shelf at the release pose). Per height (stride 1): b = 1 0.32, b = 2 1.32, b = 3 1.75, b = 4 1.45, b = 5 1.15, b = 6 0.85, b = 7 0.55 mm; from b = 3 on, the index pad against the part skin is the limit. No posture reached 1 mm at every height in this local search (start from the planned retract posture); a wider search was not run.
   Cross-check of the earlier posture for b = 3 (without skin): b = 1 0.32, 2 1.32, 3 1.74, 4 1.44, 5 1.14, 6 0.84, 7 0.54 mm. The b = 6 posture (without skin): b = 1 -2.57, 2 -1.57, 3 -0.57, 4 0.43, 5 1.43, 6 2.43, 7 3.43 mm. So the b = 3 and b = 6 postures do not work for each other's heights; the b = 6 posture needs b of at least 5 mm.
2. Independent check of the one posture at the release arm pose: full state written once, plain mj_geomDistance over all 25 hand geoms against all 147 part geoms and all 42 rack geoms, b = 1 to 7. Rack (hand-to-shelf/side) values agree with the replay to 0.00 mm. Part: at b = 1 the independent minimum is 3.39 mm (middle pad vs skin) and the replay with skin is 3.36 mm; agreement within 0.1 mm at this pose. The independent check covers only the release pose (stride 1 on the whole path was not repeated independently).
3. Component test (registered before the run; scripts in the scratch folder): rack fixed at the drop height (rack moved down by b, the hand is b above the shelf); whole robot base pinned to its start pose each step; arm, finger, waist and leg joints held by PD on their own targets with the bench gains (fingers 10/0.12, wrist 120/2.5, shoulder and elbow 255/9, waist 600/25, others 800/27), torque clamped at the joint force range. Part free with gravity, friction from the model, no weld. Grip: closed-grip finger targets from the planned retract start, part at its settled pose in the grip. Sequence: 1 s closed-grip hold; opening (fingers ramped to the step 2 posture over 0.5 s, an assumed speed since no planned finger speed is given); 1 s rest; pull-back along the planned arm rows at 1 ms per row (144 ms, the planned row timing). Reported per b: part pose relative to the planned settled pose and to the rest pose; tilt from the up axis; contact force between the hand and the part during opening and pull-back; part-rack contacts; displacement during pull-back.
   Pass rule: part inside the opening (no part-side-wall contact), tilt below 3 deg from the rest pose, part dragged less than 5 mm during pull-back. A hold that fails before opening makes the case invalid, not a pass.
   Limits of this component test: the finger PD is weak (kp 10), so grip force is low; the posture is held by PD, not by the real hand base; the planned speed of the opening is assumed.

Result of the component test (2026-12-22T15:37Z, `date -u`): INVALID, not a pass. The closed-grip hold itself failed in all three heights (b = 1, 4, 7 mm), so the opening, drop and pull-back were not valid tests. During the 1 s hold the part moved 16 to 18 mm and tilted 12 deg from its settled pose; it then rested 3.7, 6.8 and 9.7 mm below the settled pose (b = 1, 4, 7), about 15 mm off in x-y, with side-wall contact throughout. The finger PD used here (kp 10, kd 0.12, the motion.py default for hand joints) does not hold the part in the closed grip; the recorded bench hold uses the bench's own finger control, which this test did not reproduce. Per the registered rule, these cases are not passes. Opening, drop and drag numbers from this run (hand-part peak 5.5 to 6.6 N, drag 0.1 mm) describe a part that was already off the grip and are not evidence. Next step needs a re-registration with the bench finger control (or the recorded finger commands) and a hold check before any opening is run.

### Skin geometry withdrawn; single posture by nominal height; registered component test, second set-up (2026-12-22T15:46Z, `date -u`)

Withdrawn: the skin correction in the previous commit (78def1e3) is invalid and is withdrawn. The part skin geometry is display-only (contype 0, conaffinity 0, group 1), and mj_geomDistance measures a mesh as its convex hull (hull volume 3364 cm3 against 137 cm3 real volume), so distances to it are distances to a block that does not exist. The replay set of 146 part_S15_h* collision geoms is the right set, and the 2.32 and 2.43 mm values stand; there was no omission in the planner or the replay. Rule: only geoms with contype or conaffinity non-zero count for clearances.

1. Single posture by nominal height, no skin (objective: smallest of hand-to-part, hand-to-shelf and hand-to-side over the whole retract path; coordinate search from the planned retract start, 5 grid values per finger joint, 2 passes, stride 8, verified at stride 1; the same posture came out for all three heights):
- Posture (motor order 36 to 42): -0.107, -0.468, -0.94, 0.0, 0.242, 0.174, 0.069 rad.
- Nominal 4 mm (b = 1 to 7): smallest 0.32 mm, at b = 1 (index distal link vs shelf at release). Per b: 0.32, 1.32, 2.16, 2.05, 1.99, 1.55, 1.01.
- Nominal 5 mm (b = 2 to 8): smallest 0.51 mm, at b = 8 (index pad vs part). Per b: 1.32 (b = 2), 2.16, 2.05, 1.99, 1.55, 1.01, 0.51 (b = 8).
- Nominal 6 mm (b = 3 to 9): smallest 0.06 mm, at b = 9 (index pad vs part). Per b: 2.16, 2.05, 1.99, 1.55, 1.01, 0.51, 0.06 (b = 3 to 9).
Reading: no single posture reaches 1 mm at any nominal height in this local search. For the higher nominal heights the index pad against the part limits as the part sits lower under the hand. A global search was not run.

2. Component test, second registration (replaces the invalid first set-up). Closed grip as the bench commands it: the finger command in the closed stages is the recorded command (measured posture plus recorded finger error, which is the commanded overclosure), not the measured angles. Values from the static-hold store, seed 9312 static record, first 1 s of the static-hold-start stage (1000 ticks): measured [-0.138, -0.517, -1.050, 0.134, 0.269, 0.255, 0.130]; recorded error [0.018, -0.057, -0.021, 0.014, 0.008, 0.028, 0.014]; command [-0.120, -0.575, -1.071, 0.148, 0.276, 0.283, 0.145] rad (motor order, the last seven entries of the record). The finger PD follows the bench form (kp times error plus damping, clamped to the joint force range) with the bench gains (finger 10 and 0.12, the motion.py hand default). Arm, waist and legs held by PD on the planned release posture with the bench gains; root pinned to its start pose each step; rack moved down by b; part free with gravity, friction from the model, no weld. Initial fingers at the measured hold posture; the bench-style gravity feedforward is not included (noted as a difference).
   Acceptance before any opening: 1 s closed hold with the part moving less than 1 mm and tilting less than 1 deg. Only if accepted, the opening (fingers ramp from the command to the step-1 posture over 0.5 s, an assumed speed), 1 s rest, and pull-back along the planned rows at 1 ms per row. Cases b = 1, 4, 7 (or 2, 5, 8 for nominal 5 mm). Pass rule unchanged: inside the opening (no part-side-wall contact), tilt below 3 deg from the rest pose, drag below 5 mm.

Result of the second component test (2026-12-22T15:46Z, `date -u`): acceptance FAILED at all three heights, so no opening, drop or drag was run. 1 s closed hold: b = 1, part moved 2.10 mm, tilt 1.13 deg, palm moved 5.6 mm; b = 4, part moved 9.23 mm (fell 4.6 mm, tilt 3.8 deg); b = 7, part moved 10.43 mm (fell 7.4 mm, tilt 2.4 deg). The part falls onto the shelf during the hold, and the palm sags 2 to 6 mm, so the closed set-up does not hold the part. A diagnostic with gravity feedforward on all actuated joints (not a registered case) made the palm move 17 to 18 mm, so it was not used. Not reproduced yet: the bench's arm feedforward and the grip force that holds the part in the recorded record. The hold acceptance must pass before any opening is tested.

### Requirement on the shelf height, and third registration of the component test (2026-12-22T15:48Z, `date -u`)

Requirement: from the single-posture table (nominal 4 mm, rack error +-2 mm gives 1.32 mm or more; +-3 mm gives 0.32 mm), the measured shelf height relative to the hand must be within +-2 mm in total. This sums the rack estimate, the hand height and body motion. Limit: the single-posture result is a local search, not a global optimum.

Third registration (component fixture, labelled as such; not a trial):
- Scene and solver as the bench: the engine's stocked scene (scene_for S15 standard, as Bench.__init__), impratio 50 (stick profile), timestep 1 ms, cone and iteration settings as in the replay model (checked: impratio 50, elliptic cone, Newton, 50 iterations).
- Fixture: every joint except the 7 right finger joints is set to its prescribed value at each step, with zero velocity (root at the dock base, arm and waist and legs prescribed). The arm's give is excluded on purpose.
- Finger control: the bench's own law: raw = f + kp (target - sensed) + pd_damping(kd, qd, qd_ref) (pd_damping imported from transfer_place; gains from the same arm gains as the bench: finger 10 and 0.12). The finger feedforward f is a stand-in (the gravity and Coriolis bias on the finger dofs, qfrc_bias), since the planner's feedforward for the hold is not available here. Torque clamped to the joint force range.
- Command: the recorded closed-grip command (static-hold store, seed 9312 static record, first second of the hold: [-0.120, -0.575, -1.071, 0.148, 0.276, 0.283, 0.145] rad).
- Step 1 (reproduce a known state): hand pose and part pose from the record at the hold tick (t = 5.201 s); arm joints by inverse kinematics to the recorded hand pose (damped least squares on the wrist pose, the in-hand relation of the record agrees with the model within about 8 mm and a few degrees). Hold 1 s. Expected creep about 0.4 mm/s; pass: part moves less than 1 mm and tilts less than 1 deg.
- Step 2 (only if step 1 passes): the same hand-to-part relation, hand at the planned release posture (planned arm row at release start), hold 1 s. Pass: same thresholds.
- If step 1 fails, one correction is allowed (the finger feedforward), then stop and hand back with the contact-force difference against the recorded pads (thumb, middle, index normal forces at the hold tick: 8.60, 4.89, 3.86 N).
- If step 1 passes and step 2 fails: a finding about the grip in the release orientation; report, do not tune.
- If both pass: opening (fingers ramp from the command to the planned posture over 0.5 s, assumed speed), 1 s rest, pull-back along the planned arm rows at 1 ms per row (arm prescribed), for b = 2, 4, 6 mm (rack moved down by b). Pass rule unchanged: inside the opening (no part-side-wall contact), tilt below 3 deg from the rest pose, drag below 5 mm.

Result of the third registration, step 1 (2026-12-22T15:49Z, `date -u`): FAILED after the one correction; stopped and handed back, no step 2, no opening.
- Arm set by inverse kinematics to the recorded hand pose: position error 0.02 mm, rotation error 0. Part set to the recorded part pose.
- With the feedforward stand-in (gravity and Coriolis bias on the finger dofs): the fingers swung far from the recorded posture (index joint to 1.6 rad within 0.3 s) and the part rose and left the grip (part moved 317 mm, tilt 109 deg, pads not in contact after 0.03 s).
- Correction (no feedforward, PD only, bench gains): the part still left the grip (317 mm, 109 deg).
- Contact difference at the start of the hold (first step): simulated thumb pad 0 N (no thumb contact), middle pad 237 N, index pad 1433 N (both pads in penetration of 0.1 and 0.05 mm); recorded at the hold tick: thumb 8.60 N, middle 4.89 N, index 3.86 N. The thumb is not in contact in the reconstructed state, so the record's hand-part relation is not reproduced to the millimetre level: the in-hand relation of the record differs from the model's by about 8 mm in translation (earlier check), so the pads do not sit on the recorded contacts.
- Reading: the fixture does not yet reproduce the recorded grip. Not a finding about the release orientation (step 2 not run). The next step needs the in-hand relation taken from the model's own in-hand pose (not from the record) and the bench's feedforward; re-registration needed.

Caveat on the +-2 mm requirement (2026-12-22T15:54Z, `date -u`): the requirement assumes the part is fixed in the hand. The part creeps 0.40 to 0.47 mm/s in the raised hold, so over a 1 s hold the in-hand offset changes by about 0.4 to 0.5 mm, which uses part of the +-2 mm budget. The requirement is therefore not yet a design basis.

Snapshot option (2026-12-22T15:54Z, `date -u`): evaluator-only, default off. trimstack/bench_snapshot.py (new) and two lines in trimstack/insert_bench.py (import; hook after 'd = self.d' in Bench.run). Enabled by TRIM_SNAPSHOT_AT (seconds) and TRIM_SNAPSHOT_PATH (npz file); writes once when the simulator time reaches the value.
- Stored: full integration state from mj_getState (mjSTATE_INTEGRATION: time, qpos, qvel, act, ctrl, qacc_warmstart, plugin, mocap, userdata), and the Bench attributes that are numbers or arrays (off, last_cmd, last_off, last_ff, last_grip, grip_off, comp_applied, left_vec, last_left, corr_on, comp_on, limp_seen, replan_stopped, pin_base, base, freeze_stop).
- Not stored: planted-base estimator, stand IMU and SONIC leg policy with its history, base_comp filters, guard buffers, the replan and reference history (ref, live_ref), records (rec, rack_log, tilt_trace, gate), and the planner (rebuild from the same inputs).
- Restore: restore_into_bench(bench, path) loads the simulator state and attributes, then the Bench's own run() continues the segment. The stored-only part can match the source; the not-stored pieces keep construction values.
- Proof (no Bench, no bench run): snap_proof on the pinned-joint fixture (non-finger joints pinned, finger PD on the recorded command, part free). Continuous 1.5 s against snapshot at 1.0 s, restored into a fresh data and continued 0.5 s: part position difference 0.000 mm, pad normal forces identical (thumb 17.74 N, middle 5.50 N, index 0.00 N). This proves the MuJoCo round trip only. A Bench-level continuation proof was not run (no bench run of my own); it needs a snapshot from the agent's own run at the settle capture (14.70 s) with --pad-log and a comparison of 1 s of continuation in hand and pads.

### Registration: controlled creep experiments (fixture; not gate results) (2026-12-22T15:58Z, `date -u`)

Status: registered before any run; waiting for the snapshot at the settle capture (14.70 s) with a pad log from the same run. No run has been made under this registration.

Question: does the in-hand slide rate (0.40 to 0.47 mm/s in the raised hold; 45 mm / 15 deg during the 9312 carry is the history, see the history agent's CREEP_NOTES.md) go to zero with a finer time step or a stiffer friction treatment while the pads are clearly below the friction limit (then mainly soft-contact creep of the simulator), or does it stay (then the grip is too weak)? The gate profile stays unchanged whatever comes out; any change needs its own registered decision.

Step 1, validation (fixture: non-finger joints pinned, the bench's finger command and gains from the snapshot, continue 3 s): compare with the source run after 14.70 s. Pass for use: slide rate within 25 % of the source, same direction; pad forces similar. If not, state which part comes from body motion (excluded by the fixture).

Step 2, one factor at a time, 3 s each, labelled component diagnostics:
(a) time step: half and quarter of the bench step;
(b) impratio 50 against 100 and 200; solver iterations and tolerance; noslip iterations 0 and 10;
(c) tangential to normal force ratio per pad against the friction limit;
(d) finger command closure +5, +10, +20 % within motor limits.
Decision rule: slide rate goes to about zero (below 0.05 mm/s) with the pads below the friction limit (ratio below 0.7) in (a) or (b) => soft-contact creep of the simulator. Slide rate unchanged with pads below the limit => the grip is too weak (test (d)). Gate profile unchanged in all cases.

Addendum to the creep registration (2026-12-22T15:58Z, `date -u`; before any run). The rule "slide unchanged with pads below the limit means the grip is too weak" is withdrawn. Outcomes:
(1) Slide drops below 0.05 mm/s with a finer time step or stiffer friction, pads below 0.7 of the limit: soft-contact creep of the simulator.
(2) At least one pad at 0.95 or more of its limit and the slide unchanged by the numerics: real friction sliding, grip too weak; more closure should then reduce it.
(3) Pads below the limit and the slide unchanged by the numerics: NOT explained; check rolling or pivoting about a pad (torsion and rolling friction, condim), finger joints giving way, and moving contact points.
(4) Slide between 0.05 mm/s and unchanged: mixed; report the shares.
The friction limit is the combined-pair limit as MuJoCo applies it (condim, both tangential directions, and torsion), not only |t|/n.

Friction check (2026-12-22T16:04Z, `date -u`): the scene friction on the three pad geoms (pad_thumb, pad_middle, pad_index) is 1.7 (sliding), condim 4, in the model used by the replay. The pad log's mu for the thumb is 1.0 in the earlier slip LP entries, which is not the scene value. The part's friction is 0.65. MuJoCo takes the pair friction as the larger of the two geoms, so the thumb pair is 1.7, not 1.0. The thumb slip limits in the earlier slip LP (5.95 N upward at the thumb pad in the hold tick) used 1.0 and are therefore too low; the other pads (mu 1.7 in the log) are consistent. Use 1.7 for all pads in the creep friction-limit check; the four-outcome rule is unchanged.

Correction to the friction note above (2026-12-22T16:06Z, `date -u`): the 0ee22130 note is only half right. The three PADS have friction 1.7. The bare links right_hand_thumb_2_link and right_hand_index_1_link have contact friction 1.0 and carry the part (pitch-only stand run: thumb link 6.6 to 3.1 N; index link 1.9 to 2.9 N; index pad not touching after about 10 s). The thumb value of 1.0 in the pad log is therefore the link, not an error. The earlier thumb slip limit (5.95 N upward in the hold tick) was computed with the link's 1.0 and is right; the 0ee22130 statement that it is too low is withdrawn. Rule for every creep check: use the friction logged per contact (per geom pair, per contact), never one value per finger; the friction limit includes torsion, and the links as well as the pads.

Addendum to the creep registration, before any run (2026-12-22T16:06Z, `date -u`): the motion of the raised hold is mainly a rotation about the grip, not a slide. Record 9312: at 18 s the origin moved 17.9 mm but the grip point 1.0 mm (5.8 deg); at 39.5 s the origin moved 44.4 mm against 6.1 mm at the grip point (15.4 deg). Measured quantities are therefore: the rotation rate (deg/s, with axis) and the grip-point motion (mm/s). Origin motion is reported for reference only. The 0.05 mm/s threshold of the four-outcome rule is replaced: a rotation threshold of about 0.012 deg/s (the rotation proportion matching 0.4 to 0.47 mm/s, about 0.1 deg/s) plus 0.05 mm/s at the grip point. The four outcomes apply to these measures. Script for the record values: lead's pivot.py.
Fixture validation: must reproduce all four contacts of the source run (the links and the pads), not only the pads.

Creep fixture, step 1 validation on the settle-capture snapshot (2026-12-22T16:08Z, `date -u`): NOT validated; no factor runs.
- Restore: the snapshot (read only) loads into the replay model exactly in state size (1453), at t = 14.70 s.
- Contacts at the restored instant (forces, pitch-only reference in brackets): thumb link 5.65 N (5.6); pad_thumb 2.41 N (2.6); pad_middle 7.51 N (7.5); index link three contacts 0.90, 0.74, 0.70 N, sum 2.34 N (2.4). All four bodies are present. Friction per contact: pads 1.7 (condim 4), links 1.0 (condim 3).
- Fixture continuation (non-finger joints pinned to snapshot values; finger command last_cmd and feedforward last_ff from the snapshot, bench finger gains, bench pd_damping, joint clamp): the part does not stay. Within 6 steps the part's vertical velocity is -0.02 m/s and z falls about 7 mm in 0.3 s, then it leaves (1 m by 2 s). At 6 steps the part-contact normal forces sum to about 18 N, but the upward component supports only about 0.9 N against the 1.3 N weight, so the pads push mostly sideways. The part also rotates. This is a grip-support failure in the fixture, not a creep rate: the source holds still at this instant.
- Source comparison and the 12c-3 control comparison: not possible yet; the source trace is not in the snapshot folder.
- Reading (no retuning): the fixture as registered does not reproduce the source's support. Likely cause: the source supports the part through arm and body dynamics (the arm PD with feedforward and the base compensation ramp, not pinned); the pinned fixture removes that. Next step needs the source trace or an arm-included fixture, re-registered.

Addendum before any factor run: the working fixture replaces the pinned fixture (2026-12-22T16:11Z, `date -u`). Reason, as found by the coordinator: (1) resetting qpos after each step does not pin anything inside the step; with the control at zero the robot is in free fall in the solver, the hand accelerates down with the part and gives no support. This very probably also explains the three failed component drop tests of the earlier registrations, which were not re-checked (not verified here). (2) An armature of 1e7 breaks the solver; 1e2 to 1e4 chatters and the rate depends on the value; not used.
Fixture (scratch script lead/fixture_pd.py, second case): native masses; every non-finger joint raw = stored ctrl + Kp (q0 - q) - Kd v; fingers as in the Bench (last_cmd, last_ff, the bench finger gains, bench pd_damping, joint clamp); pelvis held by a wrench on the free joint (translation 2e4 N/m with 1.5e3 damping; rotation 3e3 with 150); all velocities zeroed at the start. The case with stored velocities kept is invalid (pelvis thrown 13 mm).
Validation (registered, 25 %): compare with control 12c-3 over 14.7 to 17.7 s, evaluated in the window 0.5 to 3 s: rotation rate and axis (part frame), origin rate, and pad normal forces. Pass if each within 25 % of the control; otherwise report which quantity differs.
Factors (one at a time, after validation): time step 0.5 and 0.25 ms; impratio 100 and 200 (500 diagnostic); solver iterations and tolerance; noslip 10; finger closure +5, +10, +20 %. Finger PD evaluated at the 1 ms control rate when the step is smaller (and once per step, as a check). Baseline repeated last as drift check. 20 s baseline (evaluation only) to see whether the rate is constant and whether a contact reaches its limit.
Outcomes as before (1 to 4). The gate profile is unchanged.

Formal validation of the working creep fixture against control 12c-3 (2026-12-22T16:16Z, `date -u`; stated before the factor conclusion). Window 0.5 to 3 s (15.2 to 17.7 s), 25 % criterion. Measures are relative to the hand (the body moves in the control record, the pelvis is held in the fixture).
- Rotation of the part relative to the hand: record 0.1375 deg/s, axis (part frame) (0.609, -0.461, -0.646); fixture 0.1377 deg/s, axis (0.585, -0.452, -0.674). Difference 0.2 % in rate and about 2.6 deg in axis. PASS.
- Translation of the part relative to the hand: record 0.382 mm/s; fixture 0.386 mm/s (origin; pelvis moved 0.11 mm). PASS.
- Hand-on-part force per body at 3 s (world, N): record thumb link (4.61, 6.08, -3.67), middle link (-4.76, -3.11, 5.58), index link (0.23, -2.95, -0.63); fixture thumb (4.36, 6.00, -3.85), middle (-5.03, -3.13, 5.51), index (0.67, -2.87, -0.34). Differences 4 %, 4 %, 18 % of the body force magnitude. PASS (all four contacts present, the index link the largest difference).
- Note: the control record's world-frame origin rate is 7.2 mm/s (body motion, excluded by the fixture); it is not compared.
Result: validated under the registered 25 % criterion for rotation rate and axis, relative translation and forces. The factor conclusions below rely on this.

Factor table, repeated with options reset before every case (2026-12-22T16:20Z, `date -u`; file creep_factors_v2, the earlier file creep_factors_invalid_shared_opt is labelled invalid: options were not reset between cases, so iterations, tolerance, noslip and closure ran on top of impratio 500). Results are in the next section after the repeat; the fixture validation above is the basis.

Addendum, registered before its run: one more case, index_0 closure. The index_0 joint (motor index 39) target is raised by +0.05 rad over 0.5 s, all other finger targets unchanged, impratio 50 and all other options at default, joint force limit 1.4 Nm unchanged. Reason: the finger targets are fixed at the close; index_0 has a target of 0.149 rad against a position of 0.10 to 0.14, so its force fades as the finger closes (a72218 commit d41d0f70). Measured: rotation rate and axis, grip-point rate, contact forces and cone ratios per body, whether the index pad (pad_index) comes back into contact, and the part shift during the 0.5 s ramp. Window 0.5 to 3 s after the start of the window; the rate is contact creep, so only a moderate effect is expected.

Factor table on the validated fixture (2026-12-22T16:21Z, `date -u`; options reset before every case; each case 3 s from the 14.70 s snapshot, window 0.5 to 3 s unless stated; component diagnostics, not gate results; the gate profile is unchanged).
Rows: rotation rate of the part relative to the hand (deg/s), grip-point rate (mm/s), largest cone ratio per body (tangential over mu times normal, the link and the pads at 3 s).
- baseline (dt 1 ms, impratio 50, iterations 50, tolerance 1e-8, noslip 0): 0.1377 deg/s; grip 0.020 mm/s; cones thumb link 0.26, middle 0.28, index link 0.68.
- dt 0.5 ms (control 1 ms): 0.1377; grip 0.020. dt 0.25 ms (control 1 ms): 0.1378; grip 0.020. dt 0.5 and 0.25 ms with control each step: 0.1377; grip 0.020. Unchanged by the step.
- impratio 100: 0.0654; grip 0.016. impratio 200: 0.0322; grip 0.018. impratio 500 (diagnostic): 0.0152; grip 0.016. Rate scales close to 1/impratio over a factor of 10.
- iterations 200: 0.1377 (unchanged). tolerance 1e-12: 0.1377 (unchanged).
- noslip 10: 0.0208; grip 0.006; origin 0.04 mm/s; axis changes markedly.
- closure +5 %: 0.1371; +10 %: 0.1365; +20 %: 0.1352. Closure hardly changes the rate; the thumb cone falls from 0.26 to 0.21 at +20 %.
- 20 s baseline (evaluation only, window 0.5 to 20 s): 0.145 deg/s (against 0.138 over 0.5 to 3 s), grip 0.023 mm/s, origin 0.44 mm/s; largest cone 0.21 (thumb link). The rate stays roughly constant; no contact reaches its limit over 20 s.
- index_0 closure +0.05 rad over 0.5 s (registered addendum): rotation 0.163 deg/s (+18 %), axis changed to (-0.76, -0.05, -0.64); grip 0.055 mm/s (above the 0.05 threshold; baseline 0.020); index link force (-0.21, -4.17, 2.04) N against baseline (0.67, -2.87, -0.34) N; index link cone 0.26 (baseline 0.68); index pad not in contact at 3 s in either case (0 contacts). Shift in the first 0.5 s from the window start: index case origin 0.57 mm, rotation 0.94 deg, grip 1.62 mm; baseline over the same 0.5 s: origin 0.86 mm, rotation 0.13 deg, grip 0.69 mm (a start-up transient in the fixture). The change therefore adds about 0.8 deg and about 0.9 mm at the grip; the origin shift is not raised.

Outcomes (rules of the registration): (1) soft-contact creep requires the rotation rate below 0.012 deg/s with a finer step or stiffer friction and pads below 0.7 of the limit. The step does not change the rate (outcome 1 part a fails), and the rate falls with impratio (1/impratio); at impratio 500 it is 0.0152 deg/s, so the 0.012 threshold is NOT reached (about 27 % above it) but the factor of 10 in impratio gives a factor of 9 in rate. The pads are below 0.7 (max 0.33 at impratio 500). (2) not met: no pad is at 0.95 or more of its limit (max 0.68). (3) not met: the rate depends on the numerics (impratio, noslip). (4) mixed: the grip-point rate is 0.020 mm/s (below 0.05), the rotation is above its threshold at impratio 50 and falls with impratio. Reading: creep set by the regularised contact (impratio, reference time) rather than the step; the closure does not reduce it; the index_0 closure raises the rotation and the grip-point rate by a moderate amount (+18 %, 2.7 times the grip rate).

Walk-phase comparison (registered, NOT run): the walk part turns about three times faster (0.41 deg/s for 9312) and the pinned-pelvis fixture does not cover walking. The same comparison in the walk needs either (a) a snapshot taken inside the engine at about 20 s during the walk (a full run to 20 s, with the snapshot hook and a pad log), then the same fixture with the walking base left free (the pelvis wrench then not valid), or (b) one repeated carry at impratio 200 as a labelled diagnostic. Cost: not measured; a run to 20 s costs about as much wall time as the recorded run to that point, to be measured before scheduling.

Registration: drop-release component test on the working fixture (2026-12-22T16:22Z, `date -u`; before any run). Label: component test, not a gate result; the rack is moved (static geometry of the test), not the part or the hand.

Step 1 (the old failure was the fixture): the three earlier failed tests (drop_dyn, drop_dyn2, drop_hold3 in the scratch folder) reset the pinned joints by qpos. drop_dyn and drop_dyn2 reset the root and the non-finger joints AFTER each mj_step only; drop_hold3 reset them BEFORE each step only. In both cases the joints were free inside the solver step, so the robot fell and gave no support. Reproduction: the validated fixture with the part held at the snapshot (no opening, 1 s) must keep the part (rate as validated, within the 0.5 to 3 s window); the old reset-based set-up is not reused.

Step 2 (scenario): the arm is moved from the snapshot posture to the planned release arm posture (the first row of the planned retract path) by PD over 3 s with the grip held, then held 1 s; the part must stay in the grip (in-hand drift below 1 mm over the hold). The part is not moved; the in-hand relation is the one the grip keeps. The D01 shelf and side walls (rack collision geoms, friction unchanged) are placed by moving the rack so that the lower-face clearance of the part to the shelf is b mm: b = 2, 3, 4, 5, 6, 8 mm (the clearance measured as the minimum distance between the part's collision geoms and the shelf geom).

Step 3 (opening): finger targets ramp from the closed grip command to the posture (motor 36 to 42) (-0.107, -0.468, -0.94, 0.0, 0.242, 0.174, 0.069) rad over 0.5 s, then 1.5 s rest. Then the planned pull-back (the retract rows, 1 ms per row, fingers at the posture) and 0.5 s more.

Step 4 (measures per b): whether the part comes free of all hand contacts; final position and rotation against the pose before opening; impact (peak vertical speed on the shelf); part-to-wall contacts; hand contact during opening and pull-back (force, displacement of the part).

Criterion. KPI.md (lab workcell copy) gives no millimetre placement tolerance: its placement check asks whether the part ends at the opening, is easy to remove and not sticking out, stays in place when the kit rack moves, and states that exact alignment is unnecessary. No millimetre value is quoted here; the criterion registered is the coordinator's: part at rest (speed below 1 mm/s and rotation rate below 0.1 deg/s over the last 0.5 s of the rest), no hand contact at the end, and no wall contact at the end (the part inside the opening). The threshold values 1 mm/s and 0.1 deg/s are this registration's, not from KPI.md.

Step 5 (only if 2 to 4 work): the part rotated in the hand by the known creep (+2 and +4 deg about the measured axis). Not registered as a result until 2 to 4 are reported.

Result of the drop-release scenario, steps 1 and 2 (2026-12-22T16:24Z, `date -u`). Steps 3 to 5 NOT run.
- Step 1 (old failure was the fixture): the three earlier failed tests reset the pinned joints by qpos (drop_dyn and drop_dyn2 after each mj_step; drop_hold3 before each step only), so the joints were free inside the solver step and the robot fell. In the working fixture the held part stays for 3 s from the snapshot (validated: rotation 0.138 deg/s, origin 0.39 mm/s relative, no drop).
- Step 2 (arm to the planned release posture, grip held): the right arm must move by up to 0.89 rad (elbow and wrist), from a hand position of (-640, -245, 1198) mm. With PD on the arm (fixed grip command and feedforward of the snapshot), the part is lost during the move: in-hand offset grows steadily (1.3, 2.9, 5.2, 7.5, 10.7 mm at 17 % to 83 % of a 3 s move) and the part falls out (in-hand offset 397 mm at the end). A 10 s move loses the part at about 5 s. With gravity feedforward on the right arm (qfrc_bias, arm tracking error about 0.01 rad), the part is still lost at about 0.6 of the move (in-hand offset 786 mm at 67 %). So the grip with the fixed closed command does not carry the part through the arm motion to the release posture, in either variant.
- Consequence: the rack placement, the opening and the pull-back cannot be run from this state. Per the registration, the part must be held at the release posture before opening; it is not. The result is a finding about the grip in the fixture under this arm motion, not a pass or fail of the opening criterion. Not tuned (no change of gains, friction or solver).
- Not run: rack placement at b = 2 to 8 mm, the opening, the pull-back, and the rotated-in-hand cases.

Addendum before the runs of the redone step 2 (2026-12-22T16:25Z, `date -u`). Withdrawn: the conclusion of 1ef0e038 that the grip does not carry the part from the raised posture to the release posture. The scenario error: the release arm posture (the first row of the old plan's retract path) carries the old plan's waist (0.85, 0.30, 0.40), and the earlier move changed only the arm, leaving the waist at the hold (-0.28, -0.06, -0.08). Gravity in the hand therefore changed by about 45 deg in that move (26 deg at 60 % of the move, where the part was lost), whereas in the plan with its own waist the change is a constant 14.3 deg from the hold. Kept as a side result, labelled: this grip loses the part at a hand tilt of about 26 deg in this direction (one path, two speeds, fixture).

Redone step 2 (registered now):
- Target: the planned world orientation of the hand at the release knot (the old plan's posture including its waist, forward kinematics from the same base), reached from the snapshot hand orientation by slerp over 2 s (rate about 0.12 rad/s, below the 0.3 rad/s limit). The hand POSITION is held at the snapshot wrist position; waist, legs and pelvis stay at the snapshot values (pelvis by the wrench, as validated). The arm moves by inverse kinematics (damped least squares on the 6-D wrist pose) with the right arm PD and gravity feedforward (tracking about 0.01 rad, validated in the probe). Check: gravity tilt in the hand against the hold at most 15 deg over the whole way; arm solution continuous (no joint jump above 0.02 rad per 1 ms step).
- Hold 1 s. State the in-hand change (position and rotation of the part relative to the hand) against the start of the hold.
- Step 3 (rack placed relative to the part, the rack moved as static geometry, not the part or the hand): lower-face clearance of the part to the D01 shelf b = 2, 3, 4, 5, 6, 8 mm (minimum distance between the part's collision geoms and the shelf geom). Rest 1 s, check the part is held. Opening: the finger targets ramp from the grip command to the posture (-0.107, -0.468, -0.94, 0.0, 0.242, 0.174, 0.069) rad over 0.5 s, then 1.5 s rest.
- Step 4 (retreat): the wrist follows the old plan's retract path as a rigid relative motion from the release pose (plan rows, 1 ms per row, IK on the arm, fingers at the posture), then 0.5 s hold. Limitation: the waist stays at the snapshot value, not the plan's, so the retreat is not the plan's own path.
- Measures per b: part free of all hand contacts at the end; final position error = displacement of the part from its pose before opening (the planned slot is not defined here, so this is the only position error measured); rotation change; peak vertical speed on the shelf (impact); part-wall contacts; hand contact force and part displacement during opening and retreat.
- Criterion (KPI.md, lab workcell copy): no millimetre placement figure is given there; its placement check asks whether the part ends at the opening, is easy to remove and not sticking out, stays in place when the kit rack moves, and exact alignment is unnecessary. Criterion used: part at rest (speed below 1 mm/s and rotation rate below 0.1 deg/s over the last 0.5 s of the rest), no hand contact at the end, and no wall contact at the end. The 1 mm/s and 0.1 deg/s thresholds are this registration's.

Addendum before the re-run of steps 3 and 4 (2026-12-22T16:38Z). The first rows of c384c1c3 are invalid and are not reported as results:
- Cause: after the step-2 move the arm was held at its measured posture (a zero-error PD target). The arm carries the hand load through a PD error of about 0.004 rad (feed-forward at the present posture does not supply it), so removing that error let the part sag at about 66 mm/s within 60 ms, with 3 hand bodies still in contact. Corrected: all holds (rest, opening) and the retreat start use the arm's commanded IK target at the end of the step-2 move (saved with the state), not the measured posture.
- Also fixed: the rest-speed value was multiplied by 1000 twice; the hand-contact count is now counted per body (hand bodies) as well as per contact.
- Hard abort (coordinator rule): before the opening, if fewer than 3 hand bodies touch the part, or the in-hand drift (part relative to the hand, against the start of the hold) exceeds 2 mm, the case is "not started" and gives no result.
- Step 2 as corrected (coordinator checks, 10 % steps): tilt against the hold rises to 11.41 deg at the end of the move; in-hand rotation 0.33 deg; grip-point shift 1.25 mm; 3 hand bodies (index_1, middle_1, thumb_2) carry 17.9 to 18.8 N throughout; arm tracking error about 0.004 rad; largest joint change per 1 ms step 0.00044 rad (continuous). In-hand drift after the 1 s hold 1.98 mm (under the 2 mm abort rule, close to it).
- Rack placement: the plan-relative shift of the rack (rack moved by the difference between the planned release part pose and the current pose, then lowered for the clearance b) is checked with the corrected hold; results follow.

Addendum before the full re-run of steps 3 and 4 (2026-12-22T16:41Z). Cause of the placement failure found: the rack group in the replay model (the set used for the rack pivot) includes the source cart, so the rack placement moved the source cart with the destination rack. The moved source cart then penetrated the other kit parts by up to 129 mm in the first step, and the held part was thrown up 26 mm within 50 ms. Corrected: only the destination rack bodies (the target* bodies, one body, target_cart) are moved for the clearance b; the source cart and the kit parts stay at their model positions. Checked on the corrected hold: with the destination rack moved (b = 2 mm), the part keeps 3 hand bodies at about 18.4 N and the in-hand drift over 0.3 s is 0.2 mm, the same as with no rack move. The first full run (rows not reported) is invalid for this reason and for the hold target in the previous addendum.

Result of the drop-release steps 2 to 4 (run 2026-12-22T16:50Z, destination rack moved; scripts in the scratch folder, not committed).
- Step 2 (orientation to the planned release orientation by slerp over 2 s, wrist position held, IK holds the arm at its commanded target): max gravity tilt against the hold 11.41 deg (limit 15 deg); arm solution continuous (largest joint change per 1 ms step 0.00044 rad); grip kept by 3 hand bodies (index_1, middle_1, thumb_2) at 17.9 to 18.8 N throughout; in-hand rotation 0.33 deg and grip-point shift 1.25 mm at the end of the move. Restored snapshot: 3 hand bodies, 18.1 N (the coordinator's expected 4 bodies is not reached; the hand touches the part with 3 bodies).
- Hold 1 s: in-hand change 0.80 mm (grip point), rotation under 0.1 deg; in-hand drift over move plus hold 1.98 mm against the snapshot (below the 2 mm abort rule).
- Steps 3 and 4, per clearance b (mm, lower-face clearance above the D01 shelf). No case aborted (3 hand bodies, drift 0.80 mm before the opening). Before the opening the part touches no shelf and no wall.

| b (mm) | rest speed after opening | hand contacts at end | wall contacts at end | peak vertical speed in opening (mm/s) | max hand force in retreat (N) | final displacement vs pre-opening pose (mm) | final rotation vs pre-opening pose (deg) | criterion |
|---|---|---|---|---|---|---|---|---|
| 2 | 0.001 mm/s, 0.001 deg/s | 0 | 1 (0.005 mm penetration) | 105 | 40 | 28.2 | 14.8 | fail (wall) |
| 3 | 0.001 mm/s, 0.001 deg/s | 0 | 1 (0.005 mm) | 128 | 47 | 26.9 | 14.5 | fail (wall) |
| 4 | 0.001 mm/s, 0.001 deg/s | 0 | 1 (0.002 mm) | 154 | 47 | 40.6 | 14.7 | fail (wall) |
| 5 | 0.001 mm/s, 0.001 deg/s | 0 | 1 (0.004 mm) | 179 | 49 | 54.8 | 31.0 | fail (wall) |
| 6 | 0.001 mm/s, 0.001 deg/s | 0 | 1 (0.004 mm) | 195 | 83 | 56.4 | 29.2 | fail (wall) |
| 8 | 0.001 mm/s, 0.001 deg/s | 0 | 0 | 222 | 85 | 31.2 | 25.9 | pass |

- Wall contacts during the retreat: 15 to 31 contacts at 2.0 to 5.6 mm penetration (the retreat is not the plan's own path, see the limitation in the addendum). The hand contacts the part during the retreat with 40 to 85 N, so the hand drags the part; this is the reason for the large final displacement, not the opening.
- Shelf: the part lands on the shelf during the opening and rests there (3 shelf contacts before the retreat, 2 at the end).
- Criterion as registered: pass only at b = 8 mm; b = 2 to 6 mm fail on a wall contact of 0.002 to 0.005 mm at the end (marginal). None of the cases gives a placement in the planned slot; the final displacement is 27 to 56 mm and the rotation 15 to 31 deg, which the KPI placement check does not set a figure for.
- Step 5 (+2 and +4 deg in hand) not run: steps 2 to 4 do not all pass the registered criterion.
- Earlier rows (before the two addenda above) are not results.

Drop-release: what the 14 deg is, and whether the rest pose is a D01 placement (2026-12-22T17:01Z). Scratch scripts, not committed (lean_state.py, lean_state.json in the scratch folder).
- Wording correction (coordinator): at the END OF REST, before the retreat, the part has already turned 13.6 to 14.0 deg and moved 12.3 to 16.0 mm (b = 2 to 8). The retreat is not the first cause of the displacement; it adds the hand drag (40 to 85 N) and the later displacement reported above.
- Axis and side: the rotation axis is world +X (rack frame = world, the rack is only translated), a roll about the part's long direction. The part leans on the -Y side, onto target_divider_D01 (contact at -5 micrometres); it rests on target_row1_shelf (3 contacts).
- Time course (1 ms, b = 2, 5, 8 same pattern): the thumb_2 link and the thumb pad touch the part until about 0.15 s (tilt 0.1 to 1.8 deg); the middle pad is the last finger in contact, to about 0.25 s (tilt 2 to 3 deg); no hand contact from 0.25 to 0.35 s; the part then falls over (tilt 11 to 13 deg by 0.35 to 0.45 s) and settles at 13.6 to 14.0 deg by 0.75 s, with no further motion. So the 14 deg is a fall-over after the last finger has left, not a push by a finger.
- place_eval.score (trimstack/place_eval.py, evaluator only) on the end-of-rest state, with the D01 opening and all openings shifted by the rack translation: placed = True for b = 2, 3, 4, 5, 6, 8; correct opening D01; inside (every vertex inside, mouth setback 5.7 to 6.6 mm, no overhang); lean right (-Y); partner-side clear 33.9 to 34.3 mm (need 29.9); stable (span under 0.001 mm over the last 0.5 s); released; no warnings. orientation_error_deg 14.4 to 14.9 (reported only: right_orientation is a human-review item, KPI.md).
- 0b: the lean is the specified one for this evaluator (the lean-side check has no angle limit; the rest pose is placed). So the rest pose is a valid end state for this release, and the plan does not need to change the release orientation. Two caveats: right_orientation remains a human review item (the 14.5 deg from the roll-90 nominal is not a pass), and the escape path must start from this leaned state, which it does (the escape search below uses the end-of-rest states).

Placement evaluator on the FINAL state, after the registered retreat and the 0.5 s hold (2026-12-22T17:05Z; trimstack/place_eval.score, D01, openings shifted with the rack; evaluator only, not a retreat criterion). It states how far the way out must improve.

| b (mm) | final disp. vs pre-opening (mm) | final rot. (deg) | hand contacts at end | placed | inside | no overhang (mouth setback mm) | stable (span mm / angle deg, last 0.5 s) | partner side clear (mm, need 29.9) | failed items |
|---|---|---|---|---|---|---|---|---|---|
| 2 | 28.2 | 14.8 | 0 | no | no | no (-20.2) | yes (1.6 / 0.6) | no (1.1) | inside, partner side |
| 3 | 26.9 | 14.5 | 0 | no | no | no (-18.8) | no (7.8 / 4.6) | no (4.4) | inside, stable, partner side |
| 4 | 40.6 | 14.7 | 0 | no | no | no (-20.4) | no (19.4 / 16.6) | no (8.8) | inside, stable, partner side |
| 5 | 54.8 | 31.0 | 0 | no | no | no (-32.5) | no (20.5 / 19.6) | no (15.4) | inside, stable, partner side |
| 6 | 56.4 | 29.2 | 0 | no | no | no (-34.2) | no (19.0 / 16.1) | no (19.2) | inside, stable, partner side |
| 8 | 31.2 | 25.9 | 0 | no | no | no (-3.0) | no (49.5 / 20.4) | yes (29.9) | inside, stable |

Reading: no case is a usable release. The part leaves the opening in the retreat (it sticks out by 3 to 34 mm), and it is still moving in the last 0.5 s in b = 3 to 8. Only b = 2 is stable at the end, and it is still outside the opening. The way out has to bring the part back inside the mouth (no overhang) and stop the motion before the hand leaves.

Escape search from the end-of-rest state (leaned part), geometry only (2026-12-22T17:37Z). Scratch scripts, not committed. Counts reported before this note are superseded as follows.
- Earlier counts (escape2 and escape3, published as "5 to 6 complete paths" for one thumb posture, later "4 and 1", starting 0.25 to 0.5 mm): these used a growth rule with a per-step tolerance and no floor. A clearance already above 3 mm at the start counted as "reached" at s = 0, and a harmless dip (for example 5.0 to 3.6 mm) was rejected. The counts are therefore not comparable and must not be quoted. The starting values were the thumb pad at the nominal posture (0.25 to 0.5 mm).
- Corrected rule (escape4): the distance may not fall below min(start, 3 mm) - 0.05 mm within the first 10 mm, and must reach 3 mm within 10 mm; rotations 0 and +-5 deg about the wrist axes; 200 directions. Exit when the hand is 30 mm clear of the rack and kit, with no penetration on the way.
- Result for the posture with the thumb_0 lower limit and the other thumb joints lower: 18 complete straight-or-rotated paths, the best with a minimum of 3.83 mm to the part. But the finger sweep from POST to this posture (hand fixed, part at rest) penetrates the part by 6.3 mm, so the posture is not reachable by joint interpolation. No posture has been shown reachable with 3 mm margin and a clear sweep. Not done: the piecewise path (10 to 30 mm off the part, then out along the reversed insertion axis), the RRT, the 2, 3 and 5 mm heights, the 2 mm / 2 deg part offsets, arm IK, and the contact run.
- Start clearances (end-of-rest, b = 2): index_1 link to the rack 6.0 mm (the closest hand body); right_wrist_yaw_link 12.8 mm (not within 3 mm, so the release pose does not need to change for the wrist at the start); middle_0 14.6 mm; thumb_2 17.8 mm. The wrist yaw link becomes the blocker on straight exits (the earlier blocking records), so the narrowest place on the way out is the wrist against the destination cart, not the fingers.
- Reviewer (ae61fc351107c6b91) found the growth-rule fault above, that the finger sweep was not checked, that the 100 directions were too coarse for negative results, and that the growth prefilter ignored rotation; the corrected run applies the first, second (sweep check added), fourth fixes. The third (denser directions) is not done for the negative result.

Opening route and contact simulation for the leaned release, b = 3 mm (2026-12-22T18:00Z). Scripts and outputs in validation/insert_tail_study/release_scripts (they run from that folder with the helper modules of the replay fixture, which are not moved yet; the helper chain is drop_scn2 -> drop_scn3 -> escape2 -> escape_free).

Opening routes, geometry only (hand fixed, closed grip to the thumb posture with thumb_0, thumb_1, thumb_2 at lower limits; other fingers to POST):
- Upright part (held, pre-opening pose): route with thumb_1/2 first -15.1 mm (thumb_2 link through the part); thumb_0 first -0.29 mm; grid search over the three thumb joints +0.21 mm (node check only, edges not checked).
- Leaned part (fallen pose, from the closed grip): all routes penetrate by 3 to 14 mm. The closed grip sits inside the fallen part, so this pose is not reached with the grip closed; the leaned case is only meaningful after the thumb is out of the way.

Contact simulation, route b (thumb_0 first over 0.15 s, thumb_1 and thumb_2 over the next 0.15 s), then the exit (best of the 18: direction [-0.846, 0.136, 0.515], rotation 5 deg about world X over the path; the full path until the hand is 30 mm clear of rack and kit, 168 mm, at 50 mm/s), 0.5 s hold after the exit. Two variants: V1 (exit at 0.3 s), V2 (1.0 s rest after the route). Logged every step (per-step sampling replaces the 20 ms sampling of the first run; the reviewer found that the first run under-read the route forces, 3.36 N against 6.17 N per step).
- Route: the thumb is NOT out of the way before the part falls. The thumb pad touches the part at the start (up to 6.2 N per step) and pushes it over: the part tilts 12.3 deg during 0.06 to 0.14 s while the thumb moves; the rack divider takes up to 5.8 N during the route (route rack max). So route b is simulated, and the thumb pushes the part. The route is not a clean opening.
- Exit (both variants): hand force on the part 0 N; hand-rack and hand-kit contacts 0 N; rack contact with the part at most 0.73 N (V1) and 0.63 N (V2); part displacement against the exit start 0.005 mm and rotation 0.004 deg; peak arm joint speed 0.43 rad/s (below 1 rad/s, measured qvel); wrist tracking error at most 1.85 mm; clearance from hand to rack and kit at the end 38.8 mm. Criterion (1 N, 5 mm, 2 deg) passes for both.
- Placement after the 0.5 s final hold (evaluator, hand outside): placed, inside (mouth setback 4.6 mm), stable, partner side clear, lean right (-Y). Displacement against the pre-opening pose 13.8 mm, tilt 12.35 deg. The opening itself still moves the part: the 12 deg comes from the thumb push, not from the release.
- Reviewer (script review, the findings above) and fixes applied: per-step force sampling, hand-rack and hand-kit contacts logged, wrist tracking measured, final clearance measured, variant flag fixed (an earlier V2 label was V1).

Not done (the coordinator's list): b = 2 and 5, the 1 s-rest variant at those heights, the 2 mm / 2 deg part offsets, the arm-to-body clearance of 5 mm along the path (only the wrist is measured), the general release_plan function, and a second grasp. The route still needs a version where the thumb leaves before the part falls: the thumb push is the open issue of this route.

Correction to the route paragraph above (2026-12-22T18:02Z; the earlier text is kept unchanged). The statement that the 12 deg comes from the thumb push is not supported by the V1 log. From the per-step log: the last hand contact of any kind is at 0.043 s (thumb pad, 1.2 N), the middle pad's last contact is at 0.040 s, and the tilt at 0.043 s is 3.1 deg. About 3 deg arise while the fingers are still in contact; the tilt then grows to 12.35 deg (12.45 deg at 0.12 s) with zero hand force, i.e. a free fall against the divider. The earlier openings without this finger order also ended at 13.6 to 14.0 deg. The 6.17 N peak is at 0.001 s and involves the grip contacts (pad_thumb, pad_middle and one further hand geom), i.e. the existing grip force at the start, not a thumb push. Consequence: the thumb is out of the way before the part falls at b = 3; the open issue listed above is not a defect at b = 3. The full raw logs are kept outside the repository; only summaries are committed.

Case matrix for the release exit, predeclared before any run (2026-12-22T18:03Z). Same procedure as the opening and exit above (route b, best of the 18 exits, criterion, placement evaluator after the 0.5 s final hold). Variant V1 = exit at 0.3 s after the route; V2 = 1.0 s rest after the route before the exit. Criterion unchanged: hand force on the part at most 1 N, part displacement at most 5 mm, rotation at most 2 deg, during the exit against the exit start; then the placement evaluator.
Cases (15): b = 2, 3, 5 mm x V1, V2 (6 cases); and at b = 3 mm, V1, the part offset in the hand, one at a time, in the hand frame: y +2 and -2 mm, z +2 and -2 mm, yaw +2 and -2 deg, pitch +2 and -2 deg (8 cases); and the nominal b = 3 mm, V1, as the reference of the offset cases (1 case, same code path).
Offsets are applied to the part pose after the registered hold, then the part is held again for 1.0 s before the route; the rack is not moved. Logged per step: hand contacts by hand body (maximum normal force per body), rack and kit contacts (maximum), wrist tracking, peak arm joint speed (measured), final clearance to rack and kit, placement evaluator. Full logs are kept outside the repository; summaries are committed.

Case matrix for the release exit: status NOT VALID (2026-12-22T18:24Z). The 14 runs were made (opening_exit_matrix.py, run_matrix.sh in release_scripts; summaries in a local folder, not committed). They are withheld from the results because a review found these defects:
1. Planned exit not realised: the right wrist yaw reaches its joint limit after 60 to 72 mm of the 168 mm path, with torque saturated, and the orientation error reaches about 34 deg (nominal b = 3 V1 and b = 2 V2). The IK ignores joint limits and the position error (1.9 mm) does not show the rotation error. So the exits are not the planned path; the "no hand force" result holds only for the realised part of the motion. Next: joint-limit-aware IK (or another exit), and a logged rotation error.
2. Force criterion window: the criterion field in the first summaries used the maximum over all steps, including the route. Rescored from the logs: exit-only hand force on the part is 0 N at every 20 ms sample (per-step exit maximum not separately recorded); part-rack contact during the exit 0.63 to 0.77 N.
3. Offsets are in the part frame, not the hand frame (the composition used is part pose times offset). Labels y, z, yaw, pitch in the summaries refer to the part frame. The offset cases also start with hand penetration (1.0 to 6.1 mm; yaw cases also with the rack) and six of eight touch the shelf after the hold, so the realised offsets differ from the registered ones. Next: apply the offsets at the hand-frame pivot, record the realised offset, and rerun all offset cases.
4. Holds are not equal: the nominal holds 1 s, the offset cases 2 s (a second nominal hold drifts 0.84 mm). Next: equal holds.
5. Minor: hand-rack and hand-kit forces were not saved (zero in reruns); the placement check hard-codes warnings = 0; the route holds the measured finger posture rather than the target; the script fails if no exit length is found.
What the matrix does show (route forces, not criterion results): the route pushes the part against the rack with 5 to 19 N in the part-rack contact during the upright route; the thumb pad touches the part until 0.04 s (0.02 s to 0.06 s across cases); the part then falls to 10.8 to 12.7 deg with no hand force.

Stance B gate (release pose reachable, joint margins) (2026-12-22T18:25Z). Scripts: release_scripts/stanceB_ik.py, stanceB_ik.json.
- Matrix summaries from the earlier 14-case set are renamed INVALID and kept in a separate folder, not in the results folder.
- Inverse kinematics of the release hand pose (wrist yaw body) with the waist yaw and pitch and the right arm free; waist roll fixed at -0.20 rad; joint margin 0.03 rad; damped least squares.
- Current stance (pelvis x -0.525): reached (0.04 mm, 0.01 deg), minimum joint margin 0.23 rad.
- Stance B, pelvis x -0.40, y 0, yaw 20 deg: reached (0.0 mm, 0.05 deg), but right_wrist_yaw sits at its margin (-1.584 rad; limit -1.614 rad), i.e. the release orientation needs more wrist yaw than the 0.03 rad margin allows. The release itself is at a joint margin from stance B.
- Stance B, pelvis x -0.38: reached (0.10 mm, 0.02 deg) after 127 iterations; the same wrist yaw margin.
- Consequence: an exit from stance B cannot start from the registered release orientation without using the wrist yaw margin. The exit search (next step) must either accept a smaller margin on that joint, change the release orientation (the hand orientation is free as long as the part is at the planned pose in the rack frame), or use another stance. Not decided here; the exit search itself is not yet run.

## Stance B release-knot branch table (knot 83, saved sets)

Source: stance sets from the arc.py runs (49 starts per knot, deduplicated). Script: release_scripts/release_branches.py, output release_branches.json. A sampled solution counts as passing only if arm-to-body distance >= 5 mm, joint margin >= 0.03 rad and smallest Jacobian singular value >= 0.045. Wrist yaw limit is +/-1.614 rad.

- Waist yaw at knot 83 is +0.15 rad (inside the +/-0.20 rule). Waist roll -0.20. Waist pitch -0.08 in the sets, against the held -0.082 (not yet regenerated; difference disclosed).
- Best wrist yaw margin among passing sampled solutions, per stance: x -0.36 y -0.03 gives 1.611 rad (wrist yaw -0.003); x -0.38 y -0.03 gives 1.524; x -0.34 y 0 gives 1.491; x -0.40 y -0.03 gives 1.470. Stance x -0.42 y +0.03 has no passing solution at release.
- The current single-solution gate (margin -1.584 rad) is therefore not the best available: a sampled branch at x -0.36 y -0.03 has about 1.6 rad margin.
- Not yet shown: these sets cover the release knot only. Waist yaw at earlier knots runs from -0.27 to -0.20 rad, outside the +/-0.20 rule for knots 0-11; the path from start to release is not yet valid under the stance rule.
- The 5 mm distance filter rejected no branch at release; the closest pair is shoulder-pitch link to torso at 7.4 mm. Distance to rack and part is not covered by this filter.
- Exit search from release at stance B: not run in this pass.

## Release contact bench: addendum before any counted run (2026-12-22T22:58Z, `date -u`)

Bench: validation/insert_tail_study/release_scripts/release_bench.py (repaired version of the 14-run matrix). Registration: the registered plan (orders, draws, controls, decision rule) stays in force. Where it conflicts with the old bench (defects 1 to 5 above), or where it is silent, the following is decided here before any run.

1. Opening orders (registration A, B, C are 1.0 s; old order is D).
   - A thumb first: thumb_0..2 over 0 to 0.33 s, then middle_0..1 over 0.33 to 0.67 s, then index_0..1 over 0.67 to 1.0 s (linear within each group).
   - B middle+index first: middle_0..1 and index_0..1 over 0 to 0.5 s, thumb_0..2 over 0.5 to 1.0 s.
   - C all together: all seven finger joints over 0 to 1.0 s.
   - D old order (added by the coordinator): thumb_0 over 0 to 0.15 s, thumb_1 and thumb_2 over 0.15 to 0.3 s, index and middle over 0 to 0.3 s; duration 0.3 s.
   - Finger target for A to C (registration silent): the open posture TGT_F (POST with thumb_0..2 at their lower joint limits), the same as D.
2. Exit path length and completion: registration values (160 mm, hand-rack 50 mm to count as out) are used, not the old 168 mm and 30 mm. A path that does not reach 50 mm within 160 mm is reported as no exit.
3. Exit search (task step 3, before the registered ring): 200 directions (straight and 0, +5, -5 deg about the wrist axes over the path), each checked with limit-aware IK; the best coarse direction is refined with a ring of +-3 deg (registered); the best two are simulated. Ranking: largest minimum clearance over the path, then shorter path.
4. Gates during the opening and the exit: arm-body 5 mm is the minimum distance between the right arm links (shoulder pitch to wrist yaw, hand excluded) and every robot geom outside the right arm; hand-rack 5 mm primary (3 mm labelled fallback); hand-part 3 mm for hand geoms that are not in contact with the part at the start (the grip contacts are exempt from the clearance gate, they are checked for penetration only). Reason: the grip pads touch the part by design, so a clearance gate on them is undefined during the opening. Penetration above 1 mm for any geom pair is INVALID.
5. Start control (registered): after the 1.0 s settle, slip under 2 mm, thumb and at least one finger in contact; otherwise "not started".
6. Two start states. Test case 1 (route release row, stance x -0.40, yaw 20 deg, waist 0.15 / -0.20 / -0.08): the part at wrist times in-hand transform, rack shifted vertically so that the part-shelf minimum clearance is b, no planned offset. The legacy start (drop-release state, the old bench) is used only to reproduce the old nominal run. Test case 2: the frozen-waist release row, to be supplied by the owning agent.
7. Perturbation draws (registered list, seeds 101 to 110): applied to the release wrist pose in the world frame (translation per axis, rotation per axis about the wrist origin), part rigid in the hand. The realised offset (part-to-hand relative pose) is recorded; the start penetration must be 1 mm or less.
8. Hand-frame offsets (old 8 offset cases kept as a separate set): applied at the hand origin in the hand frame; realised offset recorded; start penetration above 1 mm makes the case INVALID.
9. Equal holds: 1.0 s after the opening, 0.5 s after the exit, for every case.
10. Controls: hand not opened (no opening; exit and retreat; part must come along); no shelf (the shelf geom contact is switched off for the opening and exit; part must fall). The no-shelf control removes only the shelf contact, nothing else.
11. Truth: the start state of a run (after the settle) and the evaluation (trimstack/place_eval) use the simulator state. Finger commands and the wrist path are planned from CAD, the nominal release pose and joint limits. The oracle exit (searched from the true end state) is labelled as oracle.
12. Other-order check (registered): the two orders not chosen are run on draws 0 to 2 after the choice.
13. Order of work: reproduction of the old nominal b = 3 V1 first (legacy start, old unconstrained IK); then the repaired run; the first interim message goes to main with that result.

## Release contact bench: second addendum, before counted runs (2026-12-23T00:31Z, `date -u`)

Changes to the first addendum, made before any counted run. Smoke and reproduction runs are not counted.

1. Main case: the release row of the current entry route (route_E4_timed_v3, last row, base x -0.40, y 0, yaw 20 deg, waist yaw 0.15 and roll -0.20, pitch -0.08). Checked: this row equals the release row of route_s4_v3 exactly (max difference 0). The legacy start (old drop-release state) stays as the control.
2. Route start in-hand relation: the part is placed at the settled in-hand relation of the old grip, transplanted to the route wrist pose (option --inh settled, default). The planner in-hand transform differs from the settled one by 2.6 mm and 0.68 deg; with the planner value the start penetration is 0.87 mm, with the settled one 0.33 mm (the legacy value). The offset is recorded in the summary.
3. Route start, finger command: the stored grip command and grip feedforward of the old state are used (as the legacy start). A gravity-only finger feedforward gave no squeeze and the part slid.
4. Route start, non-arm joints (legs, waist): the diagnostic stage (gated) shows both ankles penetrating the floor at the start (4.1 and 10.4 mm, 27 to 75 N, on the transplanted leg posture of a pelvis at a different pitch) and the body sagging 14 mm at the wrist within 100 ms; the part then reaches the shelf at 19 ms. This is a start artefact of the stance, not a gain or grip effect. Two options are being tested, and the choice is written here before it is used in a counted run: (a) kinematic prescription of legs and waist (drop_hold3 style); (b) a leg posture for this stance from the route owner. The floor penetration of the feet remains in both options and is reported; it is not tuned away.
5. Exit search: the waist is held at the route value in the search (not free within the route limits). The coordinator asked for the waist to move within the route limits; this is not yet implemented and is reported as a limitation of the search.
6. Hand geom at 0.41 mm from the part during the opening (rest run): the geom identification is pending; the rule for a non-contact geom that comes within 0.41 mm is set below. A geom that the true mesh would touch counts as contact and the opening order is changed; otherwise it is reported.
7. Registration proposal, realistic in-hand errors (to the coordinator first, not counted before its answer): part in hand shifted and turned by realistic errors: translation up to 3 mm per axis, rotation up to 3 deg per axis, applied in the hand frame at the hand origin, b = 2, 3, 5 and 8 mm (rack shift to the registered b), order D and the best order from the first set. Pass rule: the part stands in the slot within the placement rule after the hand is out (evaluator on the final 0.5 s), rack push force at most 5 N (the rack force on the part during the exit), and part shift at most 5 mm against the pre-exit pose. Every invalid run is reported.
