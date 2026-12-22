# STANCE_NOTES: standing position and small-waist insertion, D01 part1 (offline kinematic study)

Pre-registration, written 2026-12-22T13:39Z (`date -u`), before any stance computation of this study. Development; diagnostic; gate NOT met; no pass claimed. Offline planner and kinematic replay only: no engine, bench or full simulation run, no hardware, no truth in any policy path. Seeds used: 9312 (grid and controls), then 7 and 9001 for the best stances only. Seeds 569, 611-615, 641-645 and 701-763 are not used. No edits to trimstack/*.py, REPLAN_NOTES.md, TOLERANCE_NOTES.md, FASTPLAN_NOTES.md or any other file of other agents. Scratch code: a job scratch folder outside the repository.

## Question

Is there a standing position of the robot at the destination rack (D01, part1, grasp candidate part1-83-66784-c80, y_c -10 mm) from which the right arm can run the planned part path (raise, align, insert, set-down, release, retract) with a SMALL waist excursion, and what stance tolerance does that position have?

## Already answered (not repeated here)

- Insert reach with the planner's default-off waist search (FINDINGS.md, entry 2026-12-20 18:40): 31 to 66 of 325 base offsets plannable at pitch -1.9 deg; lateral reach to +125 mm; lateral +-150 mm and range -100 mm unreachable with any waist setting. That entry is about the HOLD start arm (joints at limits), which FINDINGS.md's 19:05 correction withdrew as evidence about the transfer. This study therefore starts from the dock-ready arm used by the present plan, not from the hold pose.
- Destination stance and stand-off notes on origin/dev/dest-stance (39bj/39bk): raise clearance and stand-off, no waist-limited stance map.
- TOLERANCE_NOTES task 1: the present waist swing gives insert minima hand 13.26 mm, wrist 12.74 mm at y_c -10 mm (seed 9312).

## Frame and stance definition (fixed now)

- Planner frame = rack frame: the frame of the destination slot poses (`dest_slots`, scene.json) and of the rack bodies the planner checks. Stance = planner base 7-vector (x, y, z, qw, qx, qy, qz) in this frame. Yaw = 2 atan2(qz, qw).
- Reference stance (present plan, control): the settled truth base of seed 9312 at +4 s, as used by tol/plan_9312.pkl: x -0.5129, y 0.0038, z 0.7721, yaw 1.48 deg (labelled truth proxy). The quoted stance (x -0.525, y +0.013, yaw 0.5 deg) differs by 12 mm, 9 mm and 1.0 deg; the reference used here is the one that was replayed, and the quoted values are not used as the control.
- Pelvis height: fixed at the settled height of the record, z = 0.772 (no crouch search: FINDINGS 2026-12 notes that the walk-to-stance transition cannot reach a crouch). A height sensitivity at +-10 mm is reported only if time allows.
- Stance grid (coarse): x in {-0.75, -0.65, -0.55, -0.45, -0.35} m; y in {-0.30, -0.15, 0.00, +0.15, +0.30} m; yaw in {-40, -20, 0, +20, +40} deg. Fine grid: 0.025 m / 0.05 m / 5 deg steps around the best coarse stances, decided after the coarse map.

## Waist limits and excursion (fixed now)

- Limits to test: L in {0.1, 0.2, 0.3, 0.5} rad per axis (yaw, roll, pitch).
- Anchor: the waist at the raised hold, w0 = (-0.2, 0, 0) rad, equal to the present plan's torso_align. torso_align is set to w0 (no waist change at the raise), so the waist at the start of the path is w0.
- Excursion (PRIMARY, fixed now): per waist axis, max over every sample of the whole path (raise trim through walk posture) of |w(t) - w0|. The path is the planner's own segment list.
- Excursion (SECONDARY, reported only): per axis, max minus min of w(t) over the whole path.
- torso_end: chosen so that every waist value on the path is inside the box |w - w0| <= L per axis. Candidate torso_end values: w0 + {-L, 0, +L} per axis (27 triples), clipped to the model's waist limits minus the planner's WAIST_MARGIN_RAD.
- The actual excursion is measured from the planner's returned segments and is what is reported (not assumed to equal end minus align).

## Filter and full check (fixed now)

1. Screen (static, cheap, necessary condition only): for each stance and each torso_end candidate, the right-arm IK (`planner.arm.solve`, planner's own solver, waist at the schedule w(t) linearly interpolated from w0 to torso_end) at about 20 knots of the present plan's world wrist path from the insert start through retract. A stance passes the screen only if every knot solves with the planner's own joint-step limit (0.28 rad per knot, the `_ik_track` bound). Screen failures are reported with the knot and reason. The screen may reject a stance that the full plan would accept (its schedule is an approximation); every rejected stance is listed.
2. Full check: planner `plan()` (the same call that `plan_variant` makes, with the present in-hand pose policy_T = inv(T_hand) T_part recorded at +4 s, y_c = -10 mm, the planner's default options, torso_align = w0, torso_end = the candidate) at each screened stance and each torso_end that passes the screen. Acceptance is the planner's own: `failure` is None. The planner's limits are used as they are (clearances, joint limits, joint step, finger limits).
3. Replay of every accepted plan at stride 1 (every sample): the clearance classes of TOLERANCE_NOTES (hand, wrist, robot body and left arm, part to rack, part to shelf and side walls, part to other parts) with signed distances (`mj_geomDistance`, negative = penetration). Limit for the study: hand and wrist to rack at least 0 mm at every stage (no penetration), part to rack at least 0 mm at insert, as in TOLERANCE_NOTES task 2. The planner's own hand clearance (PUSH_CLEAR_MM = 10 mm on approach and retract) is also reported.
4. Joint limits and joint step: planner limits; additionally the largest per-sample right-arm joint change and the largest waist change are reported.

## Balance indicator (fixed now)

- Whole-body centre of mass of the robot bodies plus the part (masses from the model), horizontal components, relative to the midpoint of the two ankle-roll link origins (feet and pelvis fixed as the planner has them; no whole-body dynamics). Reported: the COM offset in the stance frame along the path, its travel (max minus min) in x and y, and the margin to a foot rectangle of +-0.10 m (x) and +-0.05 m (y) about the ankle midpoint (an approximation of the support polygon, labelled as such).

## Controls (fixed now)

- The present stance with the present waist (w0 -> (0.85, 0.30, 0.40)) must reproduce the TOLERANCE_NOTES task 1 insert minima for y_c -10 mm on seed 9312 (hand 13.26 mm, wrist 12.74 mm, part-shelf 7.96 mm at insert). If the replay does not reproduce them, the study stops and the pipeline is reported as wrong.
- The planner base used for the present stance must give the same segments as tol/plan_9312.pkl (already computed, not re-run).

## Other grasps

Not run unless no stance is feasible for part1-83-66784-c80 with the waist limits tested. Then up to five library grasps that are admitted for this part (admission by the library's own code). No grasp IDs are hard-coded in policy code.

## Outputs

- A table of feasible stances per waist limit L, best stance with margins, the stance tolerance (x, y, yaw) of the best stance on a fine grid, and the COM travel.
- A sanitized CSV beside this file: validation/insert_tail_study/stance_map_20261222.csv (numeric results only; no paths).
- Commits: only STANCE_NOTES.md and the CSV, by BillyChern, no trailers.

---

## Results

(to be written after the computations, with the `date -u` of each block)

## Addendum 1 (written 2026-12-22T13:50Z, before any screen or full-plan result of this study; development; diagnostic; gate NOT met)

Deviations from the text above, found while building the screen and stated now:

1. Knots: every second sample of the reference path (176 knots from raise through retract), not about 20. Solves are cheap (about 0.02 s per screen); coarse knots (about 10 samples apart) give consecutive joint steps of 0.17 to 0.33 rad on the reference path itself, so they cannot be tested against the 0.28 rad bound.
2. Waist schedule of the screen follows the planner's own waist profile in the reference plan (checked from its segments): raise and align use the reference waist; insert moves linearly W0 to te; set-down and release at te; retract moves linearly te to W0 (the retract also returns the waist, so the retract counts toward the excursion). Walk posture is excluded from the screen: it is a joint-space segment of the planner, not an IK track (the reference's own walk knots exceed 0.28 rad). The control (reference base, reference waist) passes the screen with a largest knot step of 0.070 rad.
3. Excursion anchor: the reference raise starts at waist (-0.284, -0.083, -0.086), not at W0 = (-0.2, 0, 0). The primary excursion is anchored at W0 as pre-registered; a secondary excursion anchored at the raise start is also reported.
4. Full checks per stance: at most 4 torso_end candidates per stance and waist limit (the four with the smallest screen step), so the full-plan count is bounded. Stances and torso_end values not run are listed.
5. Stance tilt: roll and pitch of the base are held at the reference values (the reference base is tilted by 1.2 and 2.4 deg); only x, y and yaw vary. Base height 0.7721 m fixed.

## Addendum 2 (written 2026-12-22T13:53Z, after the coarse map for L = 0.5 and before the replays, the ranking and the fine map; development; diagnostic; gate NOT met)

1. Best stance rule (fixed now): among stances with planner acceptance (failure None) for seed 9312 and a replay that passes the limits of item 3 of the Method (stride 1, every sample), rank by the smallest waist excursion (primary, anchored at W0, max over the axes), then by the largest minimum hand and wrist to rack clearance over the path, then by the largest stance margin in the fine map. A stance is "feasible" for a waist limit L when it passes these checks at that L.
2. Replay limits (fixed now): hand, wrist and robot body and left arm to rack at least 0 mm at every sample (penetration not allowed); part to rack at least 0 mm at insert; part to shelf and side walls and to other parts at least 0 mm at every stage. Clearance values are reported with their stage.
3. Stance tolerance (fixed now): around the best stance, a fine map at x in +-0.05 m (step 0.025), y in +-0.05 m (step 0.025) and yaw in +-5 deg (step 5 deg), run with the same screen and full plan. The tolerance per axis is the largest offset from the best stance, along that axis alone, for which the full plan is accepted and the replay passes item 2. Not one-sided extrapolation: each direction is reported separately.
4. Centre of mass (fixed now): horizontal centre of mass of the robot bodies and the part (model masses; the rack and other parts excluded), relative to the midpoint of the two ankle-roll link origins, along the path at stride 1. Reported: its travel (max minus min) in x and y, and the margin to a rectangle of +-0.10 m (x) and +-0.05 m (y) about the ankle midpoint (labelled approximate support polygon).
5. The full map is sent to a sanitized CSV in validation/insert_tail_study with numeric values only; no paths.

## Addendum 3 (written 2026-12-22T13:55Z, on the coordinator's instruction, before any constant-waist screen or plan; development; diagnostic; gate NOT met)

Question changed. The waist limit is no longer an excursion box around W0. The coordinator's diagnostic (waist held through bridge and align keeps the pelvis within about 13 mm, against about 90 mm when it swings) makes the waist motion after the settle the quantity that matters. The earlier L = 0.1, 0.2 and 0.3 box grids are CANCELLED: their jobs were killed by me before they produced results (grid_L0p1.jsonl holds a partial, unused run). The L = 0.5 coarse map stands as recorded in Addendum 2 (2 of 125 stances accepted, with the waist box of that run).

1. Constant waist model: W = (yaw, roll, pitch) is one value from the raise onward; torso_align = torso_end = W. The waist therefore does not move after the raise (excursion after the settle = 0 by construction). Before the settle, the raise moves the waist from the hold waist (-0.284, -0.083, -0.086) to W in the planner's own raise; that raise motion is reported.
2. W grid (coarse, within joint limits of the planner): yaw in {-0.4, -0.2, 0, 0.2, 0.4, 0.6, 0.8, 1.0}, roll in {-0.4, -0.2, 0, 0.2, 0.4}, pitch in {0, 0.15, 0.30, 0.45} rad (160 values), clipped to the planner's waist limits minus its margin.
3. Stance grid, near the present stance, coarse first: x in {-0.55, -0.50, -0.45} m, y in {-0.05, 0, +0.05} m, yaw in {0, 5, 10} deg (27 stances), base height and tilt as Addendum 1. Stances beyond this box are not run until the near map is known.
4. Screen: the same static IK screen as Addendum 1 with the waist held at W (the screen schedule is W from the raise onward, the reference raise waist before the align). Full plan (planner plan() with torso_align = torso_end = W, y_c -10 mm, policy_T as before) for each screen pass.
5. Replay limits for accepted plans: hand, wrist, robot body and left arm to rack at least 0 mm; part to rack at least 0 mm at insert; part to shelf and side walls and to other parts at least -1.0 mm at any stage (TOLERANCE_NOTES rule; the reference plan has -0.27 mm at set-down, which is intended contact). This supersedes item 2 of Addendum 2 for the shelf and other-part contacts.
6. Item 2 of this question (smallest motion around W if no constant W works): allowed motions 0.05, 0.10, 0.20 rad per axis about W, reported as the smallest that works. Not computed yet.
7. Balance (static, pelvis fixed): horizontal COM relative to the ankle midpoint at the raised and settled hold at W, and along the path, with the margin of Addendum 2 item 4. A large constant forward pitch is reported with its COM shift.

Erratum to Addendum 3 (written 2026-12-22T13:58Z, before any constant-W result is kept): the first constant-W screen returned no pass at all, including at stances that pass the box screen. Cause: the screen held the reference waist through the raise and align, so with W held from the insert the waist jumped at the insert start. Fix in the screen only: the raise and align waist ramps linearly from the hold waist to W0 (the value of W in the constant model) over the raise and align knots. Box-model results in Addendum 2 used the reference raise waist, which ends at W0; the change is not applied to them. The first constant-W output (const_near.jsonl, 0 passes) is superseded and is kept, not deleted. The constant-W map is rerun into const_near_v2.jsonl.

## Results (written 2026-12-22T14:03Z; development; diagnostic; gate NOT met; no pass claimed)

1. Control: the present stance (seed 9312 settled base, x -0.5129, y 0.0038, yaw 1.48 deg, y_c -10 mm, waist -0.2,0,0 to 0.85,0.30,0.40) reproduces the stored plan segment for segment (planner failure None). The screen passes this control with a largest knot step of 0.070 rad.
2. Box model, waist anchored at W0 with excursion limit L = 0.5 (coarse 125 stances, Addendum 2): 3 of 125 stances pass the screen; 2 are accepted by the planner: x -0.55, y 0.00, yaw +40 deg (waist excursion 0.50, 0.47, 0.47 rad) and x -0.45, y 0.00, yaw 0 deg (0.50, 0.47, 0.47 rad, with te (0.3, -0.47, 0.47)). Both are far from the present excursion of 1.05 rad. The one planner exception ("support limit") at x -0.45, yaw -20 is recorded as a failure. The L = 0.1, 0.2 and 0.3 box maps were cancelled (Addendum 3). Their partial output is kept.
3. Constant waist (Addendum 3, with the screen erratum): no constant W passes at the present stance or its neighbours. Screen: 0 of 27 stances x 160 W. Direct planner calls at (-0.45, -0.50, -0.55; y 0; yaw 0) for 10 values of W, including the present waist (-0.2, 0, 0): all fail in the planner with "wrist IK". Coordinator's first question is answered on this basis (sent to main).
4. Not done: the small-motion test (0.05 to 0.2 rad about a constant W) because no constant W exists in the tested set; the constant-W map beyond the near box; the fine stance tolerance; the replay with stride-1 clearances and the centre-of-mass travel for any accepted plan; the reach of yaw 40 (not assessed as a docking option); other grasps.
5. Caveat: the screen follows the reference wrist path, which was planned for the present waist. The direct planner calls do not use that path, and they agree.

Output: validation/insert_tail_study/stance_map_20261222.csv (box L 0.5 coarse and constant-W near map, numeric only).

## Addendum 4 (written 2026-12-22T14:04Z, on the coordinator's instruction, before any torso-reach result; development; diagnostic; gate NOT met)

Question 1 (general reach, independent of feet and waist): can the right arm ALONE follow the reference wrist path from align at mouth through insert, set-down, release and retract, for a torso pose?
- Torso pose T = 7-vector (x, y, z, yaw, roll, pitch in the rack frame) of the shoulder base. The waist is locked at zero relative to T (the waist is folded into T), so only the 7 right-arm joints move. Mapping to stance + W: base = T composed with the waist transform for W, checked with the planner afterwards.
- Path: the reference wrist poses (world, rack frame) at every second sample from align at mouth through retract (176 knots as in Addendum 1, minus raise and walk; the raise is excluded here, so this is the align-to-hand-clear path). The part path is the reference part path with the recorded in-hand pose (unchanged).
- Solver: planner.arm.solve, joint-step bound 0.28 rad per knot, planner joint limits, no random-restart fallback.
- Measure: coverage = fraction of the path length of the PART origin (reference part poses) covered contiguously from align, i.e. up to the first failing knot. The first failing knot is reported with its failure reason (unreachable or step) and the right-arm joint nearest its limit.
- Search: coarse, x in {-0.75,-0.65,-0.55,-0.45,-0.35}, y in {-0.30,-0.15,0,0.15,0.30}, z in {0.70,0.77,0.85}, yaw in {-40,-20,0,20,40} deg, roll in {-0.2,0,0.2}, pitch in {-0.2,0,0.2,0.4}. Then a fine grid (0.025 m, 5 deg, 0.1 rad) around the best coarse torso.
- If a full-coverage torso exists, it is mapped to stance and W and checked with the planner.
- Other grasps: up to 5, same measure, only if time allows.

### Addendum 4 results (written 2026-12-22T14:08Z; development; diagnostic; gate NOT met; no pass claimed)

- Coarse torso grid, 4500 poses (x, y, z, yaw, roll, pitch as in Addendum 4): maximum arm-alone coverage 22.4 percent of the path part travel (987.5 mm total from align to hand clear). Only 1 of 4500 poses covers 20 percent or more. Almost all poses fail at the first align knots (unreachable), so the align pose itself is the first barrier.
- Fine grid around the best coarse pose (2025 poses): maximum coverage 25.7 percent, at x -0.675 y -0.025 z 0.77 yaw 0 roll -0.1 pitch 0.5 (and equal-coverage neighbours). The failure is at the insert, with right-arm joint index 2 (the third right-arm joint in the planner's ranges) at its limit, margin 0.012 rad.
- Conclusion for this grasp (part1-83-66784-c80) and this path, with the waist locked to the torso: no torso pose lets the right arm alone follow the path from align to hand clear. The best arm-alone coverage is about one quarter of the path travel, limited by a right-arm joint limit at the insert.
- Not done: the other-grasp test (up to 5 admitted grasps) and the part-yaw/pitch variants; the mapping of a full-coverage torso to stance and W (none exists).

## Addendum 5 (written 2026-12-22T14:10Z, on the coordinator's instruction, before any result of this addendum; development; diagnostic; gate NOT met)

Status of Addendum 4: the result is "no solution found with this solver and this start posture". It is NOT yet a kinematic limit. The claim is tested here.

1. Redundancy. Torso poses: the best 20 of the Addendum 4 fine map and 20 spread over the coarse map (fixed by the sort order in the output files). Starts: 30 random right-arm postures within the planner's joint limits (seed 20261222) plus an elbow sweep (9 values of the right elbow joint across its range, other joints from the reference posture). Tracking as in Addendum 4 (planner solver, step bound 0.28 rad per knot, waist locked to the torso). Coverage per branch (each start). The stop joint is named by qpos index and joint name. The null-space motion is not separately controlled: the start choice is the only branch control, and the report says so.
2. Per-sample reachability, independent of path order: for each torso pose of item 1 and each path knot, is the knot reached by any of the 31 starts alone (no tracking)? A knot unreachable from every torso pose tested is reported as an unreachable sample; a knot reachable from some torso pose but not from the best one is a different case. A tracking failure alone is not a proof.
3. Decomposition of the path travel (part origin, stage by stage): before the mouth (align), inside the rack (insert), set-down, release, retract (hand retreat). Coverage for the inside part alone, and the longest contiguous covered piece anywhere on the path, found by starting the track at each knot from the reference posture and from the 31 starts.
4. Orientation: the part pose at each knot is rotated about the part origin by a yaw or pitch offset of +-1 and +-2 deg (the in-hand range of TOLERANCE_NOTES items 8 and 9, up to 2 deg). Wrist targets from the planner's own conversion. Coverage per offset.
5. Other admitted grasps: up to 5 admitted library grasps for part1, chosen in library order from those whose planner reference plan at the present stance is accepted (a grasp whose reference plan fails is reported as such and not counted). The in-hand pose used for each grasp is the planner's own (see the code note in the results). Same measure as Item 1.
6. Multi-piece insertion: the path is split into pieces; each piece is covered by the arm alone with a torso pose from the Item 1 set; between pieces the part stands still (the wrist world pose at the boundary is fixed) and the torso changes. Greedy: the piece covers the longest contiguous run from the current boundary. The number of pieces and the largest torso change (waist-equivalent, pelvis fixed) are reported.
7. Item 3 of the earlier list: waist path length per axis of the reference and the two accepted plans from their stored segments. Minimum-peak waist speed for a rest-to-rest move over the insert: linear at constant speed (peak = delta/T, lower bound) and smoothstep (peak = 1.5 delta/T). Peak waist speed at insert durations 5, 8 and 12 s. Stride-1 clearances (the Addendum 2 limits with the -1.0 mm shelf rule) and COM travel (Addendum 2 item 4) for the reference and the two accepted plans.
8. Box maps (old Items 2): only after Item 5, only at L 0.2 and 0.3, around the best torso, at most 30 minutes in total.

## Addendum 6 (written 2026-12-22T14:25Z, on the coordinator's instruction, before the ranking below; development; diagnostic; gate NOT met)

WITHDRAWN (Addendum 9): the roll-first ranking below is withdrawn. A later run with 0.06 rad roll still moved the pelvis 49 mm, and across four runs the forward reach of the hand relative to the pelvis fits better. Hypothesis only. The record is kept. Current reporting: waist change per axis, change of the hand position relative to the pelvis, and centre-of-mass change with the part included; no preferred order.

[Record of the withdrawn text] Ranking rule for items 5 to 7 (replaces the yaw-first order of Addendum 2 for these items): stances, grasps and piecewise solutions are ranked first by the roll change from settle to release, then by pitch change, then by yaw change. Waist change is reported per axis separately everywhere. Basis: three runs show pelvis sideways motion with measured waist roll at about 250 to 340 mm/rad (correlation 0.99, quasi-static); yaw and pitch responses are not yet known (being fitted). So roll is the costly axis by the current evidence.

Box map (old item 2, now with separate limits, roll first): roll limited to 0.05 or 0.10 rad; yaw free up to 1.0 rad and pitch free up to 0.4 rad (torso_align = torso_end = W centre as before, with the per-axis box). Priority over the equal-limit maps (L 0.2 and 0.3). Time cap 30 minutes in total. Not started until item 5 is reported.

Note on Addendum 4 (for correctness): the earlier coverage used the reference posture at align without solving knot 0, so its numbers differ from the solved-knot measure of Addendum 5 by about 30 mm. Addendum 5 supersedes the coverage figures.

## Addendum 7 (written 2026-12-22T14:34Z, on the coordinator's instruction, before the torso optimisation below; development; diagnostic; gate NOT met)

Corrections first. (a) Item 5 of the previous report (other grasps) is INVALID: the run wrapper overwrote the grasp in-hand pose with the recorded pose, so all five rows are the present grasp. Those rows are kept in run5d.json and marked invalid, not used. The fix is a policy_T argument to the run wrapper, and an assertion that the planner's in-hand equals the intended grasp. (b) Grasps c42, c80 and c120 of one id share one hand pose (the closure differs), so distinct hand poses are needed: 83-35696, 83-28098, 123-137929, 37-8290, 123-100632 (library order).

Torso optimisation for the present grasp (item C), registered before any run:
- Start: the best five torso poses of the Addendum 5 set (40 poses, multi-start, 40 starts per pose: reference, 9 elbow, 30 random, fixed seed 20261222).
- Local search (hill climbing on the objective below): steps 25 mm in x, y, z; 5 deg (0.087 rad) in yaw; 0.1 rad in roll and pitch; then a finer pass of 12.5 mm, 2.5 deg and 0.05 rad. Stop when no neighbour improves.
- Objective: covered insert + set-down + release travel (contiguous from the align knot), in mm; tie-break: the largest minimum joint-limit margin over the covered samples.
- Sub-case (i): torso pose fully free (x, y, z, yaw, roll, pitch).
- Sub-case (ii): roll and pitch fixed to the best (i) pose, yaw and x, y, z free (the waist yaw is the only free torso rotation).
- Standing check, for the best pose of each sub-case: map to pelvis plus waist (pelvis roll and pitch 0, pelvis height 0.772, pelvis x, y and yaw free, waist yaw, roll, pitch by least squares on the torso pose). Report the pelvis stance, the waist angles, the residual, and whether the waist is within the planner's limits. A residual above 5 mm or 0.02 rad means the pose is not reachable for the standing robot with a level pelvis, and is reported as not reachable.
- Retreat (hand clear): reported separately; the retreat may use the waist, the clearance checks apply.
- Other grasps (item D): the same search for 3 to 5 distinct hand poses, only after C.

## Addendum 8 (written 2026-12-22T15:33Z; development; diagnostic; gate NOT met; no pass claimed)

Validity of the runs (as the coordinator asked; each file in the job scratch folder, not in the repository):
- INVALID (frame error, found 2026-12-22): every run that passed the torso frame as the solver's pelvis base with waist zero, i.e. the pelvis-form search (opt11 and its clipped repeat), the pitch sweep (opt12, pitch_*), the candidate check (chk13) and the candidate track (track_c1), and the split of its replay (split1, resid1). The solver then added the pelvis-to-torso offset (-4, 0, +44 mm) a second time, so the wrist was off the target by about 44 mm in z. These results are withdrawn; no posture from them is to be used.
- RELABEL ONLY (torso frame, waist locked to zero): torso_reach, reach5, run5a, run5b, run5d (the run5d rows are invalid for the grasp comparison, see Addendum 7), opt7, opt8 (the torso-form height sweep), with the torso z label meaning torso_link height, not pelvis height. Their arm tracks are consistent with that frame (the base is the torso frame). A torso z of 0.84 corresponds to a pelvis of about 0.80 with a waist pitch at its 0.52 rad limit (map8 fit, which used the correct FK).
- VALID, corrected (Addendum 9): reach6 and opt13 (pelvis form, real pelvis and real waist passed to the solver, FK assertion on every track), and replay9 and retract9 on that corrected track.

## Addendum 9 (written 2026-12-22T15:33Z; development; diagnostic; gate NOT met; no pass claimed)

Correction and corrected pelvis-form results at pelvis z 0.785 (D01, constant waist, insert + set-down + release to 495.8 mm):
- Full coverage (495.8 mm) with arm margin 0.038 rad: x -0.5375, y -0.14, yaw 22.5 deg, waist (yaw, roll, pitch) (0.31, -0.35, 0.47). FK residual at most 0.13 mm / 0.013 deg. Stride-1 clearances (tol_core, knots plus midpoints): hand to rack +1.86 mm at release (reference plan +1.56); wrist to rack at least +12.5 mm; part to shelf -0.26 mm at release (intended contact); part to walls at least +14.3 mm; robot body and left arm to rack beyond 60 mm; robot self-contact none within margin.
- Also full: x -0.525, y -0.0875, yaw 22.5, waist (0.2, -0.2, 0.3), margin 0.012 rad.
- Small-lean poses reach 467.1 mm only (x -0.525, y 0.0, yaw 22.5, waist (0.3, -0.1, 0.2), margin 0.020; x -0.5375, y -0.025, yaw 27.5, waist (0.2, -0.1, 0.3), margin 0.012): about 29 mm short of the 495.8 mm to release.
- Pull-back, arm alone, waist held: 8.3 of 491.7 mm, failing at a joint step above 0.28 rad at knot 97 of the retract. This is a branch change on the retract track, not yet a reach limit.
- Planner check (chk13 on the uncorrected frame) is INVALID and not repeated until the planner is given the start branch.

Withdrawn: the roll-first ranking in Addendum 6 (see its note).

## Addendum 10 (written 2026-12-22; development; diagnostic; gate NOT met; no pass claimed)

Convention, corrected. The library in-hand (inverse of the candidate's hand-to-part transform, as the extraction and carry code use it) is correct. The 37.2 mm / 12.2 deg gap between the library pose and the recorded in-hand for candidate 83-66784-c80 is a ROTATION of the part about the grip during the carry (about 15 deg; about 6 mm at the grip and about 44 mm at the part origin, per the engine run), not a slide. The recorded in-hand is therefore the slid pose, and the library pose is the pose of a part that did not slide. The earlier statement that the gap is a fixed frame offset is withdrawn; so is the word 'sliding' in the first version of this paragraph. The hint from the wrist-camera prior (34 to 35 mm vs truth at the raised hold) is a different quantity and is not compared here.

Planner failure for the library pose (candidate 83-66784-c80). The planner's insert track check (insert_plan.py, joint step above 0.28 rad between consecutive knots) raises 'discontinuous insert track'. The present plan with the slid pose succeeds. A check on the library pose at which knot and joint is still to be recorded.

Validity of earlier grasp-comparison runs (the same in-hand and part-path bug applies; see the correction below):
- INVALID (grasp comparison, library poses): grasp_gen results (grasp_hold.json), grasp1 results (grasp1_137929.json), and the yaw ramp with library and 137929 poses from before the fix (yaw9_LIB.json, yaw9_137929.json). The bug: the part path was built after the grasp's in-hand was set, so the in-hand cancelled out of the wrist targets; all grasps then gave the same 495.8 mm, and the in-hand comparison was not real.
- VALID (fixed): yaw9_LIB_fix.json and yaw9_137929_fix.json, with the part path built once from the recorded in-hand, then the grasp's in-hand applied; per-run assertions print the part path difference (0.000 mm) and the wrist target difference from the recorded in-hand (34.2 mm for the library pose, 54.2 mm for 137929).
- VALID (recorded in-hand): yaw9_INH.json (coarse grid), yaw9r_INH.json (refinement), fk9 (FK check at the central point), and all runs of Addendum 9 on the recorded in-hand.

Waist yaw moving during insertion, recorded in-hand (INH). Roll and pitch held at (-0.06, -0.08); waist yaw linear in time from the hold value -0.28 to -0.28 + d over the 4.9 s from align start to release end (align 0.6, insert 2.7, set-down 1.0, release 0.6), so the peak rate is |d| / 4.9 s; d = 0.43 gives 0.088 rad/s and d = 0.48 gives 0.098 rad/s, both within the 0.1 rad/s limit. Twelve starts, multi-start arm.
- Coarse grid (270 points): 2 reach full coverage (495.8 mm), margin 0.012 rad.
- Refinement (432 points; x -0.46 to -0.44, y -0.01 to 0.01, yaw 27.5 to 32.5 deg, pelvis z 0.770 to 0.785, d 0.30 to 0.48): 129 reach full coverage. Every full-coverage point has margin 0.012 rad; the best non-full point has 0.036 rad.
- Binding joint: the align-at-mouth knot (knot 0), right wrist yaw (joint index 6, limit +-1.614 rad), at -1.602 rad, 0.012 rad from its limit (checked for starts 0 and 1 at knot 0; other starts at knot 0 gave -1.596 and -1.595 rad, unreachable or with more slack). The grid's margin floor is this knot, not the stance. The margin of 0.03 rad is not reached at full coverage in this grid; correction: a start with more slack at knot 0 (start 7, 0.085 rad) also reaches full coverage at the central point, with the same 0.012 rad margin, so its knot-0 slack does not raise the margin there; the margin-binding location for start 7 has not been identified. Knots within 0.02 rad of a limit: 25 of 84.
- FK check, central point (x -0.45, y 0.0, yaw 30, z 0.775, d 0.43), real pelvis and moving waist at every knot: wrist error at most 0.17 mm and 0.09 deg; part error follows.
- Stance window at full coverage (refinement grid): x about -0.46 to -0.44 (20 mm width), y -0.01 to 0.01 (20 mm), yaw 27.5 to 32.5 deg (5 deg), pelvis z 0.770 to 0.785 (all sampled values), d 0.30 to 0.48.

Not done in this addendum: clearances over the ramped path (rack, self, legs, left arm, part to walls and shelf); the reversed pull-back with the waist turning back; the library-pose and 137929 ramp with the fix refined to the same grid; the planner failure knot for the library pose; the opened-finger posture of the other agent. The arm margin target (0.03 rad) is not met by any run in this addendum.

## Addendum 11 (written 2026-12-22; development; diagnostic; gate NOT met; no pass claimed)

Central point, recorded in-hand (INH), pelvis x -0.45, y 0.00, yaw 30 deg, z 0.775; waist yaw -0.28 to +0.15 linear in time over the 4.9 s align-to-release window; roll -0.06 and pitch -0.08 at the hold. Start-waist grid (item 1, w0 -0.40 to +0.05, w1 at most +0.20, rate at most 0.1 rad/s, pelvis yaw 30 and 35): no full-coverage point reaches margin 0.03 rad; the margin stays 0.012 rad (align knot, right wrist yaw). Result table:

| item | value |
|---|---|
| coverage to release | 495.8 mm of 495.8 mm |
| arm margin | 0.012 rad (binding: knot 0, right wrist yaw, 0.012 rad from its limit) |
| insertion, hand to rack (min) | +12.1 mm (target_row1_shelf) |
| insertion, wrist to rack | +12.7 mm |
| insertion, part to shelf | +6.8 mm |
| insertion, part to side walls | +14.3 mm |
| set-down, hand to rack | +5.4 mm |
| release, hand to rack / part on shelf | +1.9 mm / -0.24 mm (intended contact) |
| robot body to rack (all stages) | at least 60 mm |
| robot self-contact (MuJoCo contacts) | WITHDRAWN: the model does not collide robot links with each other (contype and conaffinity bits do not match), so an empty contact list says nothing; see the distance check below |
| pull-back (reversed path, waist turning back, opened fingers -0.107, -0.468, -0.94, 0.0, 0.242, 0.174, 0.069) | hand to rack +1.57 mm; part to shelf -0.24 mm at release; hand to part -1.36 mm (index pad vs part_S15_h3, row 40): NOT collision-free |
| standing window at full coverage | x -0.46 to -0.44 (20 mm); y -0.01 to +0.01; yaw 27.5 to 32.5 deg; z 0.770 to 0.785; waist-yaw rate 0.088 rad/s |

Posture file for amendment 12e (posture_12e.json in the job's stance folder, not in the repository): right arm 7 joints by name, waist yaw/roll/pitch per knot, times, stage names. Its finite-difference arm speed reaches 5.5 rad/s at a stage transition with short knot spacing; this is NOT an acceptable motion as it stands. The file is for the planner check, not for a run.

NOT covered:
- the approach from the hold posture to knot 0 (joint speed at most 0.5 rad/s, hand-space interpolation, gravity tilt at most 15 deg; not computed; the hold arm and knot-0 arm branch check is not done);
- the return (retract) with the waist (only the reversed path, with the hand-to-part contact above);
- real pelvis motion, tracking error, part rotation in the hand, openings D02 to D06;
- forearm and upper arm (lumped as robot in the clearance classes; legs and left arm are inside that class too).

Planner options (item 3 of the coordinator's list) and the D02 to D06 coverage are not done.

## Addendum 12 (written 2026-12-22; development; diagnostic; gate NOT met; no pass claimed)

Hard constraint from the coordinator, applied to every reach result from here on: the collision geoms of the right shoulder roll, shoulder yaw, elbow, forearm, wrist and hand must stay at least 5 mm from the torso, pelvis, legs and left arm at every knot, including approach and return. The shoulder pitch link is excluded (its +7.4 mm is constant, the joint itself).

Distances (mj_geomDistance, collision geoms): right shoulder roll to torso, raised hold (roll -0.53) +24 mm; roll 0 +1.3 mm; knot 0 (roll +0.23) -8.3 mm; at 5 s (roll +0.26) -10.1 mm; shoulder yaw link -1.7 mm; arms-down neutral +9 mm. Visual meshes give -13 mm. Knots 0 to 18 of the central track violate the constraint (-8.3, -13.4, -9.4, -1.3 mm); from knot 24 the closest pair is the shoulder pitch link at +7.4 mm.

Results with the constraint (INH, roll and pitch -0.06 and -0.08, waist yaw ramp from the start value w0 to w1 over the 4.9 s, 40 starts):
- The 129 full-coverage points of the coarse-refinement grid (addendum 10): 0 of 129 reach full coverage under the constraint; every start fails at knot 0 with the shoulder roll 8 to 12 mm inside the torso.
- Knot-0 scan (300 stances, base x -0.46 to -0.44, y -0.10 to +0.10, yaw 20 to 40, start waist -0.40 to +0.05): 87 pass the 5 mm test at knot 0 (best 7.5 mm at x -0.45, y +0.10, yaw 20, w0 -0.40).
- Full track under the constraint for the 24 stances (x -0.46 to -0.44, y +0.05 and +0.10, yaw 20 and 25, w0 -0.40 and -0.28): best 458.9 mm of 495.8 mm (x -0.45, y +0.05, yaw 25, w0 -0.28, w1 +0.15), minimum distance 7.4 mm where the track runs; binding: knot 63 unreachable under the constraint. No stance covers the full path under the constraint in this search.
- Not done: the elbow-swivel and waist-timing redundancy search for knots 55 to 68; the 10 mm pelvis error at those knots (the test was started; no result recorded); a wider search over base y beyond 0.10.

Validity of earlier results under the constraint:
- INVALID for reach claims: the 129 full points (addendum 10 refinement, yaw9r_INH), the central-point track and its clearance table (addendum 11), the pull-back table (addendum 11), the posture file posture_12e.json and its v2 retiming (approach minimum distance -13 mm), the start-waist grid (addendum 11), the coarse grid (yaw9_INH) and the strong, medium and small lean results of addenda 9 and 10 (all include the knot-0 shoulder-roll overlap; recheck pending).
- INVALID for grasp comparison: grasp_gen (grasp_hold.json), grasp1 (grasp1_137929.json), and yaw9 LIB and 137929 runs before the part-path fix (addendum 10 list).
- VALID as geometry for the constraint-free statement only: the in-hand convention (library inverse) and the slide/rotation note of addendum 10.

Posture file: posture_12e_v2.json (retimed to a 1 rad/s joint speed, 1.25 time stretch, 7.45 s path, 3 s approach, 1 s pause, return reversed) has peak joint speed 0.97 rad/s and peak acceleration 10.3 rad/s2 on the spline. It is NOT valid under the 5 mm rule (approach and path show shoulder roll to torso overlap of -2.6 to -17.8 mm). Do not run from it.

Pelvis error at knots 55 to 68 (wrist target shifted 10 mm, one-step IK from the posture, no constraint): +10 mm in x makes knots 65 to 68 unreachable and gives a step of 0.32 rad at knot 62; -10 mm in x gives steps up to 0.18 rad; +10 and -10 mm in y give steps of 0.06 to 0.09 rad. The smallest singular value of the arm Jacobian in knots 55 to 68 is 0.030 to 0.058 (per m and rad), so the arm is near a singular region and joint speed is amplified about 30 times there.

## Addendum 13 (written 2026-12-22; development; diagnostic; gate NOT met; no pass claimed; geometric; no statement on balance)

Usable wrist corridor for the D01 insertion line (offline). Per knot, every distinct arm solution from 49 starts (40 random, 9 elbow sweep), each with the 5 mm distance to torso, pelvis, legs and left arm (collision geoms), the joint margin and the smallest singular value of the 6x7 Jacobian. Graph: a chain steps from one knot to the next when some pair of solutions differs by at most 0.15 rad in max joint. Grid: 54 bases (x -0.50, -0.45, -0.42; y 0.00, 0.10, 0.25; yaw 20, 30, 40 deg; roll ramp end -0.06 or -0.20; waist yaw -0.28 to +0.15). Extension: x -0.40, -0.38, -0.36 (y 0, yaw 20, roll -0.20) and x -0.45 y +0.05 yaw 25 roll -0.06 (the 458.9 mm base).

Results (5 mm, margin >= 0.03 rad, singular value >= 0.045):
- Full 495.8 mm: none in the grid.
- From knot 0 (align): best 377.0 mm (x -0.50, y 0.00, yaw 20). Robust (targets shifted 10 mm in x and y, minimum over the four shifts): 360.6 mm; deficit 135.2 mm (x -0.50, y 0.00, yaw 20, roll -0.06).
- Longest connected stretch anywhere: 409.7 mm (knots 9 to 59, x -0.45, y 0, yaw 20, roll -0.20); 417.9 mm at a shifted target (the nominal grid value is 409.7). Robust minimum over shifts for x -0.42, y 0, yaw 20: 401.5 mm, but its stretch from knot 0 is 0 mm.
- Near end (knot 0 to 13): binding is the margin rule. Knot 0 has no solution with margin >= 0.03 rad for most bases (joint 6 limit, 0.012 rad); with the margin rule removed the align knot is reachable at 5 mm.
- Far end: binding is near knot 52 to 65 for most bases; the x -0.40, -0.38, -0.36 bases reach knot 83 from knot 16 to 21 (longest 413.8, 397.4, 372.8 mm).
- Consistency: the 458.9 mm base (x -0.45, y +0.05, yaw 25, roll -0.06) was evaluated with the tracker in cons10 with no margin rule (margin 0.012). With the grid's sampler and the margin rule removed it gives 450.7 mm from knot 0, so the grid misses about 8 mm of solutions (sampling) and the difference from 458.9 is the tracker's own multi-start. With the margin rule (0.03 rad) the same base gives 0 mm from knot 0 and 426.1 mm longest (sv floor 0.03).

Two stances (hand-over at the same knot, wrist pose fixed in the rack frame):
- 37 knots (16 to 52) where a valid solution exists in both bases x -0.50 and x -0.40 at the same wrist pose.
- The arm solutions at those knots differ by 0.53 to 0.77 rad (minimum over solution pairs). No hand-over with a joint step of at most 0.15 rad exists in any of the 3,300 base pairs tested. So the arm would have to reconfigure by more than 0.5 rad at the hand-over; a hold of the part through a base step is not possible in this grid.
- Smallest base shift covering all 495.8 mm with a joint-continuous hand-over: none found (no pair). If the joint step is not limited (not a valid hold), the pair x -0.50 to x -0.40 gives coverage from knot 0 to 83.

Not done in this addendum: the 10-step base interpolation at constant wrist pose (the joint difference of 0.5 rad or more at the hand-over suggests it fails, not computed); part support at the hand-over (clearance to shelf and dividers at the hand-over knot; not computed for this track); robot-rack distance check for the x -0.40 to -0.36 bases (not computed; their 30 mm robot-rack limit is not verified); the 12d-1 pelvis motion of +45 mm sideways applied as a relative base shift (not run).

### Addendum 13, correction (2026-12-22; geometric; no statement on balance)
The sentence "a two-stance hold does not exist" is WITHDRAWN. It applied the 0.15 rad step between arm solutions of different bases. Across a 10 cm base shift the arm joints at the same wrist pose must differ by 0.5 to 0.8 rad (compensation), so the step rule belongs only to motion along one base.

Base interpolation at constant rack wrist pose (A: x -0.50, y 0, yaw 20, roll -0.06; B: x -0.40, y 0, yaw 20, roll -0.20; 19 intermediate base and waist steps; every distinct arm solution per step; 5 mm, margin 0.03, sv 0.045; graph step <= 0.15 rad):
- Chain exists at knots 20, 24, 28, 32, 36, 40, 44, 48, 52 and at knot 16 (one solution per step). Start from A's forward-connected set (knots 0 to 52) and end at B's backward-connected set (knots 16 to 83 = REL).
- Full path: A from knot 0 to hand-over knot 52, interpolation at knot 52, B from knot 52 to REL (knot 83). Connected: yes. Length 495.8 mm (full), under the three rules above, geometric.
- Smallest base shift tested that connects: x -0.40 (0.10 m from A). B at x -0.42: the backward chain reaches down only to knot 37, and the interpolation fails at the last step into B's own solutions at knots 40 to 52 (step above 0.15 rad). B at x -0.45 does not reach REL.
- Not computed: the robot-rack distance along B (at least 30 mm), the part clearance to shelf and dividers at the hand-over knot, the 10 mm base error at A and at B (the robust version), the joint speed for a 1.5 s step (a 0.15 rad per-step change over 1.5 s gives about 2 rad/s per joint at most; to be confirmed).

Second row (D07 to D12): NOT started. The reference part path and the corridor work are for row 1 (D01) only; a row-2 part path needs the insertion target of that slot (the rack-frame goal pose), which this study does not contain.

## Addendum 14 (pre-registration, written 2026-12-22 before the evaluation; development; diagnostic; gate NOT met; geometric; no statement on balance)

Primary track: one pair of stances (A to B) with the base interpolated at a constant rack wrist pose, hand-over knot free in 16 to 52.

Criteria (fixed before evaluation):
1. Arm solutions: every distinct solution from 49 starts per step; body clearance at least 5 mm (torso, pelvis, legs, left arm; collision geoms); joint margin at least 0.03 rad; smallest singular value at least 0.045; graph step at most 0.15 rad along a continuous motion.
2. Near limit of B: whole robot (legs, pelvis, torso, elbow, forearm) at least 30 mm from the rack at every knot from the hand-over to REL and on the way out. Wrist, hand and forearm inside the opening: actual clearance reported separately, no 30 mm rule.
3. Far limit of B: still connected to REL.
4. Grid for B: x -0.42, -0.40, -0.38, -0.36; y -0.03, 0.00, +0.03; yaw 15, 20, 25 deg (coarse; 14 bases). A: x -0.50, y 0, yaw 20, with and without the +-10 mm base error in x and y.
5. Hand-over knot: any knot 16 to 52, with the part clearance to shelf and dividers, the leading end position relative to the mouth, and the wrist error tolerance in y, z and yaw against the measured step error (z 6 to 10 mm, y 7 to 10 mm, yaw 1.1 to 1.35 deg from the step study).
6. Real pelvis motion (recorded SONIC step trajectories, sway, bob, yaw) and the feet-planted base shift in 12d-1: to be requested; not part of this addendum's first evaluation.
7. Joint speed lists for the best hand-over knots, from the retimed chain (not the 2 rad/s bound).

Decision rule: the window is the set of B bases that keep criteria 1 to 3 true. The track counts as feasible only if the window contains a base whose near-limit rack distance is at least 30 mm (criterion 2) and whose hand-over tolerance covers the step error (criterion 5).

### Addendum 14 results, items 1 and 2 (geometric; no statement on balance)
Window of B (coarse, 14 bases; B backward connected to REL under the criteria of addendum 14):
- Connected to REL: x -0.34 (y 0, yaw 20; from knot 24), x -0.36 (y -0.03, 0, +0.03; from 20 to 24), x -0.38 (y -0.03, 0, +0.03; from 17 to 22), x -0.40 (y -0.03, 0, +0.03; from 19 to 35 for +0.03), x -0.40 yaw 15 (from knot 45), x -0.40 yaw 25 (from 19), x -0.42 (y -0.03 from 41; y 0 from 37).
- Not connected: x -0.42 y +0.03 (no backward chain).
- Far limit: not reached inside the grid (x -0.34 still connects).
- Near limit: x -0.42 (y 0 and -0.03), and y +0.03 at x -0.42 fails.
- The 30 mm whole-robot rule at the near limit was NOT evaluated; the near limit above is the connectivity limit only.
Step interpolation check (interp_run, 20 steps, hand-over knot k):
- x -0.34, y 0, yaw 20: chain at knots 36 and 52 (not checked at 20: B backward empty there).
- x -0.38, y +0.03, yaw 20: chain at knots 20 and 36.
- x -0.42, y -0.03, yaw 20: chain fails at knot 52 (last step into B's own solutions); knots 20 and 36 empty.
Part clearance at the hand-over knot (A forward posture, A base x -0.50, y 0, yaw 20; tol_core sample_minima with the recorded in-hand): part to shelf 8.9 to 9.1 mm and part to dividers (side walls) 16.8 to 17.4 mm, essentially constant for knots 16 to 52 (every 4th). The part's leading end relative to the mouth was not defined and is not reported.
Not done: the wrist error tolerance per knot against the measured step error (z 6 to 10 mm, y 7 to 10 mm, yaw 1.1 to 1.35 deg); item 3 (real pelvis motion, SONIC step trajectories, 12d-1 relative shift); item 4 (joint speed lists for the best hand-over knots; the 2 rad/s bound applies).

## Addendum 15 (pre-registration, written 2026-12-22 before evaluation; development; diagnostic; gate NOT met; geometric; no statement on balance)

Criteria, fixed before evaluation:
1. Hand-over tolerance at knots 17, 18, 20, 24 (and 6 to 16 if a solution exists): wrist target perturbed one axis at a time by y, z, yaw, pitch, roll in steps of 2, 4, 6, 8, 10, 12 mm or deg; arm re-solved from the knot's A-forward solution; tolerance = largest step where the part and the hand keep at least 0 mm clearance (touch = fail) to the rack (shelf, dividers, header; all rack geoms). Comparison values: y 10 mm, z 10 mm, yaw 1.35 deg (step study) and the fused estimate of agent a72218aeede025943 (to be read from its report).
2. Raised part: part path raised by 5, 10, 20, 30 mm at the hand-over, z tolerance both ways from item 1; only the knot-level test is run in this pass.
3. Earlier hand-over: B with the waist free per knot within yaw -0.20 to +0.20, roll -0.06 to -0.20, no pitch change; earliest connected knot of B. Only a bounded test is run in this pass (fixed-ramp connectivity and the waist-free test at knots 6 to 16).
4. Whole-robot rack rule: legs, pelvis, torso, elbow, forearm at least 30 mm from the rack at every knot from hand-over to REL and on the way out, for B at x -0.38 and -0.40 (y 0, yaw 20) and for A. Wrist, hand and forearm inside the opening: reported separately.
Decision rule: item 3 is the preferred solution only if an earlier connected knot (6 or lower) exists with criteria of addendum 14; item 4 can end the plan if a configuration fails the 30 mm rule everywhere from hand-over to REL.

### Addendum 15 results (geometric; no statement on balance)
Item 1, hand-over tolerance (A posture; single-axis wrist target steps in the rack frame; touch = any clearance below 0 mm for hand, wrist or part to rack; combined errors not run):
- Knots 0 to 8: nominal clearance 39 to 27 mm; no touch within the tested range (12 mm or 12 deg).
- Knot 10: nominal 15 mm; yaw+ touches at 12 deg (tol 10).
- Knots 12 to 24: nominal 8.8 to 9.0 mm; z- touches at 10 mm (tol 8); yaw+ touches at 6 to 8 deg (tol 4 to 6); yaw- touches at 2 deg (tol 1.35); pitch+ touches at 1.0 deg (tol 0.5); y and z+ and pitch- and roll tolerances at least 12 mm or deg.
- Pitch+ at 0.5 deg is the narrowest single limit in knots 12 to 24. Step-study values (y 10, z 10, yaw 1.35) are inside the limits for yaw; z- (tol 8) is inside the step study only up to 8 mm.
- Touching pair for the pitch and yaw limits was not named in this pass (only the clearance value).

Item 3, earlier hand-over with the waist free per knot (B = x -0.40, y 0, yaw 20; waist yaw in -0.20 to +0.20 on a 0.10 grid, roll -0.06 or -0.20, pitch -0.08 fixed; backward graph from REL with waist steps of at most 0.10 rad yaw and 0.14 rad roll per knot; arm step 0.15 rad; 5 mm, margin 0.03, sv 0.045):
- Earliest connected knot of B: 14 (fixed-ramp B connects from 16 or 17 depending on the base). Not 10 or lower.

Not done in this pass: item 3 option (c) (a collision-free pre-insertion pose for B alone at x -0.36 to -0.42, continuous to knot 14); item 2 raised part (5 to 30 mm) and the pairs touching at each limit; the combined-error test; the 30 mm whole-robot rule for B at x -0.38 and -0.40 (open, can end the plan); pelvis trajectories, base error 10 mm, joint speeds.

## Addendum 16 (pre-registration, written 2026-12-22 before evaluation; development; diagnostic; gate NOT met; geometric; no statement on balance)

Item B (30 mm whole-robot rack rule), evaluated first:
- Bases: x -0.34, -0.36, -0.38, -0.40, -0.42 (y 0, yaw 20, roll ramp to -0.20, waist yaw ramp -0.28 to +0.15).
- Knots: from the first connected knot of the base's backward chain (hand-over) to REL, every second knot; one arm solution per knot (the first valid one in the backward chain).
- Criterion: distance from each robot category to all rack geoms (collision geoms) at least 30 mm. Categories reported separately: legs (hip, knee, ankle pitch), feet (ankle roll), pelvis, torso, head, left arm, right upper arm (shoulder links), right elbow, right wrist and hand (reported separately; the 30 mm rule is not applied to hand, wrist or forearm inside the opening).
- Pass: all categories (other than hand and wrist inside the opening) at least 30 mm at every evaluated knot.

Item A (part out of the rack by B alone): NOT evaluated in this pass; no sampling planner exists in this study for free part poses. Not reported as impossible; reported as not started.

### Addendum 16 results (geometric; no statement on balance)
Item B, 30 mm whole-robot rule (every second knot from the first connected knot to REL; one valid arm solution per knot; y 0, yaw 20; roll ramp to -0.20):
- x -0.34 (from knot 24), x -0.36 (from 21), x -0.38 (from 18), x -0.40 (from 16), x -0.42 (from 37): legs, pelvis, torso, left arm, right upper arm and right elbow at least 50 mm from the rack at every evaluated knot (50 mm is the query cutoff: each pair is at least 50 mm apart).
- Right wrist and hand: minimum 1.9 mm, the hand inside the opening (expected; excluded from the 30 mm rule by criterion).
- So the 30 mm whole-robot rule does not bind for x -0.34 to -0.42 along these chains.
- Not verified: feet and head as separate lines (categories with no matched geoms are absent; feet may be inside the legs category), the other arm solutions per knot, the exit path after release.

Item A (part out of the rack by B alone, with free part pose): NOT evaluated; no sampling planner exists for free part poses in this study. Not reported as impossible; reported as not started.

### Addendum 16 correction (replaces the 50 mm statement above)
The earlier "at least 50 mm" readings were the query cutoff (0.05 m), not distances. Corrected check: collision geoms per group (rack 168 geoms; feet 10; legs 8; pelvis 1; torso 3; left arm 15; right upper arm 3; right elbow (forearm) 1; right wrist and hand 14; no collision geoms for the head in this model, so no head line); query cutoff 0.6 m; every 4th knot from each base's first connected knot to REL, first valid arm solution per knot.
Minimum distance per group (mm; base x; connected from knot):
- x -0.34 (from 24): feet 262.5, legs 221.3, pelvis 294.6, torso 290.7, left arm 360.3, right upper arm 129.7, right elbow (forearm) 88.4, right wrist and hand 1.9.
- x -0.36 (from 21): feet 282.5, legs 241.1, pelvis 313.2, torso 309.5, left arm 378.4, upper arm 142.3, elbow 95.8, wrist and hand 1.9.
- x -0.38 (from 18): feet 302.5, legs 260.8, pelvis 332.0, torso 328.4, left arm 396.4, upper arm 154.9, elbow 103.6, wrist and hand 1.9.
- x -0.40 (from 16): feet 322.5, legs 280.6, pelvis 350.9, torso 347.4, left arm 415.2, upper arm 167.3, elbow 111.9, wrist and hand 1.9.
- x -0.42 (from 37): feet 342.5, legs 300.4, pelvis 370.0, torso 366.4, left arm 448.9, upper arm 181.6, elbow 122.4, wrist and hand 1.9.
- The 1.9 mm wrist and hand minimum is at REL (knot 83): right_hand_index_1_link to the rack (release contact on the shelf); expected, not tracking error.
- Control (x -0.40, knot 40, same arm): x -0.25, -0.15, -0.05 give legs 133, 42, -35 mm; torso 209, 125, 48 mm; right elbow 100, 4, -40 mm, so the distance falls and becomes negative, and the geometry check is not blind.
- Result: the 30 mm whole-robot rule does not bind for x -0.34 to -0.42 on these chains (elbow and forearm the closest, 88 mm).

## Addendum 17 (geometric; no statement on balance; results of the tasks of 2026-12-22)

Item 1, raised part at the hand-over (A posture, the wrist target raised in the rack frame by dz; arm re-solved from the A-forward solution):
- Reach: all raised poses (dz 5, 10, 20, 30 mm) at knots 12, 16, 20, 24 are reachable (no unreachable result).
- Clearance (minimum over hand, wrist and part to the rack): unraised 8.9 mm at knots 12 to 24 (pair part_S15_h5 to target_row1_shelf, i.e. the shelf); dz 5 mm 14.0 mm (same pair); dz 10 mm and above about 17.0 mm (pair part_S15_h141 to target_divider_D01, i.e. the divider). The raise moves the limit from the shelf to the divider.
- Tolerances on the raised baseline (dz 10 and 20 mm, knots 16 and 20; limit = last step with clearance >= 0):
  - z- and z+: at least 12 mm (no touch within 12 mm).
  - y- and y+: at least 12 mm.
  - pitch-: at least 12 deg. pitch+: 2 deg (touch at 3 deg, part_S15_h5 to target_row1_shelf); unraised it was 0.5 deg.
  - yaw-: 1.35 deg (touch at 2 deg, part_S15_h141 to target_divider_D01); unraised 1.35 deg (same).
  - yaw+: 4 deg (touch at 6 deg, part_S15_h12 to target_post1_0 at knot 16; part_S15_h35 to target_cheek0_1 at knot 20).
- Against the coordinator's threshold (pitch 1.5 deg, yaw 2 deg, z 12 mm): pitch 2 deg passes, z 12 mm passes, yaw- 1.35 deg does NOT reach 2 deg.
- Not checked in this pass: whether the raised poses connect to the straight path before REL (requires the graph with raised targets).

Item 2, combined hand-over error at knot 20 (1000 samples): y uniform +-7.4 mm; z uniform +-8.3 mm; yaw uniform +-0.1 deg; pitch and roll 0 (not given by the estimator figures); arm tracking uniform +-5.6 mrad on each of the 7 right-arm joints added to the solved posture.
- Share without contact: 0.93 (930 of 1000). Unreachable: 0.
- Touching pair in the 70 failures: part_rack to target_row1_shelf (the shelf).
- The estimator's test on other recordings (commit 65e7eaa7) is pending; the figures above are the input distributions as given by the coordinator, not measured errors.

Not done in this pass: item 3 (clearance of hand or wrist to the rack along knots 24 to 82 without REL, with the branch check); item 4 (10 mm and 1.4 deg base error for the whole chain at A and B).

## Addendum 18 (2026-12-22): raised path connection (item 1) and arrival boundary (new item)

Criteria note: the raise criteria (steps <= 0.15 rad, joint margin 0.03, sv 0.045, body clearance >= 5 mm, hand-over raised
at knots 16/20/24) were taken from the coordinator message. The raised corridor sampling (arc_raise.py, DZ 10/15/20 mm) was
launched BEFORE these criteria were written into these notes; this addendum is therefore a late registration for item 1.

Item 1 result (raised path, geometric, no statement on balance). Raise profile: 0 mm up to knot 8, linear to DZ at knot 16,
held to knot 48, linear back to 0 at knot 64. A chain 0..h, interpolation A to B at h (19 steps, rack wrist target raised by
DZ), B chain h..83 (REL), common pose at h with part fixed (in-hand INH).
- DZ 10 mm: connected at h = 16, 20, 24. Min clearance knots 0-58: 12.75 mm (part vs rack, knot 58).
- DZ 15 mm: connected at h = 16, 20, 24. Min clearance knots 0-58: 14.08 mm (part vs rack, knot 58).
- DZ 20 mm: connected at h = 16, 20, 24. Min clearance knots 0-58: 14.08 mm (part vs rack, knot 58).
- Knots 59-83 (reviewer request; minima from the saved per-knot values, DZ 10 mm, h 16): hand vs rack 1.85 mm at knot 83
  (REL; hand_rack 4.99 mm at knot 78); wrist vs rack 12.71 mm at knot 66; part vs rack -0.31 mm at knot 78 (part seated in
  the rack from insert to release, by design; not a hand-over result). Item 3 (hand or wrist >= 5 mm, knots 24-82 without REL)
  is not met at knots 78-83 for these paths.
- Latent issue (reviewer): raise_chain.py uses DZ, not dz_of(H), in the interpolation. All tested h (16, 20, 24) lie on the
  raise plateau (knots 16-48), so the result is unchanged; it would be wrong for h outside 16-48.
- Reviewer finding: the interpolation poses at h are not measured for rack clearance; a separate continuation check gave at
  least 16.6 mm at DZ 10/20 (reviewer run, not in the saved results). Interpolation clearance at DZ 15 not checked.
- Scratch outputs (per-knot values) are in the stance job scratch folder raise/chain_*.json, not in the repository.

Arrival (new item, reg-9312-on record, end-of-record joints t = 58.32 s; in-hand taken from the record, stable at
about 325 mm part-wrist over the record). Grid: base x -0.55..-0.20 (2 cm), y -0.05..+0.17 (2 cm), yaw 0..25 (5 deg).
Distances via tol_core sample_minima with body-named pairs; values of 60.0 mm mean "no pair within 60 mm".
- Direction: clearance falls as x increases (toward the rack). The constraint is an upper bound on arrival x.
  The whole grid x -0.55..-0.33 is clear (>= 60 mm); no lower limit inside the grid.
- Base pose keeps the record's z (0.780) and tilt (roll -1.49, pitch 4.48 deg); x, y, yaw replaced (reviewer fix; the
  earlier run dropped the tilt and gave -0.31 at yaw 0 instead).
- Largest arrival x (2 cm grid) with min distance >= 30 mm, over y -0.05..0.17:
  yaw 0: -0.29; yaw 5: -0.29 (y 0.09 onwards -0.27); yaw 10: -0.33; yaw 15: -0.37; yaw 20: -0.41; yaw 25: -0.45.
  The limits are almost independent of y (within one grid step).
- Binding pairs: part_S15 vs target_row5_shelf / target_divider_D17 (yaw >= 5); at yaw 0 the left hand
  (left_hand_index_0/1_link) against source_cart row4 shelf (note: source_cart is in the rack group but is the source cart,
  not the destination rack).
- Goal implication with the observed stop spread (goal -0.51 stopped at -0.37 to -0.40, i.e. +0.11 to +0.14): goal x must
  be <= boundary - 0.14 for the worst case. At yaw 0: goal <= -0.43. At yaw 10: goal <= -0.47. At yaw 15: goal <= -0.51.
  At yaw 20: goal <= -0.55. At yaw 25: goal <= -0.59. With the 0.11 spread the goals are 0.03 further out. No statement that B is usable as a dock goal: this is geometric only, and the record's in-hand is used.
- Reviewer (agent a8cca9eb28cefee32): no bug changes the connection result. Arrival limits corrected as above.
- Not done: carry-phase (t = 18.5 s) cross-check of the arrival; item 2 (requirement map); item 3 branch check (knots 24-82);
  item 4 (10 mm / 1.4 deg base error across the chain).

## Addendum 17 (pre-registration, written 2026-12-22T19:32Z before any stance B evaluation; development; diagnostic; gate NOT met; geometric; no statement on balance)

Question: with base B fixed (x -0.34 to -0.42, y -0.03 to +0.03, yaw 20), can the right arm plus waist yaw move the held part from the reference insertion postures (knots 14 to 24) to a part pose completely in front of the mouth, with the part pose in front free? Sampling two-tree planner (RRT-Connect style) over 8 joint variables: 7 right-arm joints and waist yaw in [-0.20, 0.20]. Waist roll and pitch are fixed for the whole search (pitch -0.08; roll -0.20 for B, -0.06 for stance A, which is the roll of the saved A chain).

Validity (fixed before evaluation):
- Arm joints at least 0.03 rad inside their limits; waist yaw inside [-0.20, 0.20].
- Clearance thresholds by pair class: part to rack 3 mm; hand, wrist, elbow (forearm) and right shoulder to rack 3 mm; torso, pelvis, legs and left arm to rack 3 mm; part to torso, pelvis, legs, left arm and right shoulder 5 mm; hand, wrist, elbow and right shoulder to torso, pelvis, legs and left arm 5 mm. Part to hand, wrist and elbow is the held region and is not checked; arm self-collision and body-to-body pairs are not checked (not in the rule list).
- Only collision geoms of the original model (contype or conaffinity nonzero) are checked. Visual-only geoms are never checked.
- Clearance is mj_geomDistance on pairs that pass a bounding-sphere prefilter (centre distance minus radii below 12 mm). Engine contacts (mj_collision) are NOT used: they missed a -4 mm penetration between right_shoulder_roll_link and torso_link (mesh-mesh) on the first attempt.
- Edges: joint step at most 0.02 rad (waist included); part tip step at most 2 mm (origin displacement plus rotation times the largest part radius); every sub-state is checked.
- Part pose: from the wrist yaw link and the in-hand pose INH, as in the helper model; the part origin matched the helper model to 0.000 mm.

Goal: whole part in front of the mouth plane by at least 10 mm (every part vertex at x at most mouth minus 10 mm). Inside: leading edge depth at x above the mouth plane.

Search (fixed): tree 0 rooted at valid postures at reference knots 14 to 24 (IK from the saved arm solutions and random seeds, waist yaw from the reference ramp clipped to [-0.20, 0.20]); tree 1 rooted at valid postures with the part in front (reference knots 0 to 5 in front, plus IK from random front part poses: x -0.10 to +0.05 m, y +-0.05 m, z +-0.15 m, yaw +-60, pitch +-45, roll +-60 deg). Extensions: 20 percent retraction steps (6-D task step: part pulled 2 mm along -x with orientation held, two spare degrees randomised), 20 percent goal bias toward the other tree, the rest uniform in the box. Stop at success or 20,000 valid nodes in total or 900 s. Every negative is reported as "not found in N valid nodes" with the most frequent blocking pair classes and the smallest leading-edge depth inside the mouth reached.

Tests before B (not B results): (a) stance A (x -0.50, y 0, yaw 20, roll -0.06, roots from its saved chain at knots 14 to 24) must find a path; (b) the same with a planted mouth barrier (valid iff the leading edge is outside the band x in (mouth minus 5 mm, mouth plus 5 mm)) must NOT report success. Validation: fast checker against the helper reference (TC.sample_minima and dist5, both mj_geomDistance), 500 near-threshold states: 0 disagreements (171 valid both); planted search: 67 states with slow part-to-robot clearance below 5 mm, all 67 rejected by the fast check. The two checks share the mj_geomDistance primitive, so this validates the pair selection and thresholds, not the distance function.

B order after the tests: x -0.40, -0.38, -0.36 (y 0), then the other bases, 3 seeds each, same budget. Any found path: slow re-check of every sub-state (helper model), shortcut, base offset +-10 mm and +-1.4 deg check. Not part of this addendum: carry-hold connection, joint speeds, pelvis motion.

## Addendum 19 (2026-12-22): raised chain for the two reference releases (x -0.40/y -0.03 and x -0.38/y 0, yaw 20, roll -0.20)

Criteria as in addendum 18 (steps <= 0.15 rad, joint margin 0.03, sv 0.045, body clearance >= 5 mm). Late registration:
corridors for these two bases were sampled before this addendum was written.
Same stance at both ends is not possible: knot 0 has no valid solution at either base (roll -0.06 at knot 0), so the
insertion side stays at the A base x -0.50/y 0 (roll -0.06). The release side B uses the reference base; release branch end
chosen by a forward walk from each hand-over node, keeping the start with the largest minimum wrist-yaw (joint 6) margin.
- x -0.38/y 0 (Q): connected at h = 20 and 24 for DZ 10, 15, 20 mm. Wrist-yaw margin at REL 1.357 rad (large, not at limit);
  minimum over knots 24-82 of 0.64-0.72 rad. Clearance knots 0-58: 12.62 mm (DZ10), 14.1 mm (DZ15/20).
  Hand vs rack minimum over knots 24-82: 2.47 mm at knot 82 (below 5 mm; item 3 not met). Wrist minimum 12.73 mm (knot 66).
  Part vs rack: -0.29 mm at knots 78-83 (seated, by design).
- x -0.40/y -0.03 (P): NOT connected at h = 24 or 28 for DZ 10, 15 (DZ 20 at h 24/28 not finished). Forward chain from A
  reaches h; the release side reaches h but the final interpolation match fails. Not found in the h values tested
  (24, 28). Earlier unraised connection at knot 20 is not reproduced at DZ 10 or 15 for h 24/28; h = 20 not tested for P.
- Base tolerance for these two: not run.
- Reviewer finding carried over: interpolation clearance is not measured in these runs (see addendum 18).

## Addendum 20 (results of the sampling planner, written 2026-12-22T20:04Z; development; diagnostic; gate NOT met; geometric; no statement on balance)

Numbering note: the pre-registration of the planner is the block headed "Addendum 17 (pre-registration ...)" further up. Its number clashes with an earlier Addendum 17 (results of the tasks); the pre-registration text was swept into commit db6d338f by a shared-worktree commit, not by this study's commit. Results are in this addendum, which does not replace anything.

Scripts (committed): insert_tree_plan.py (checker, edge check, two-tree search), insert_tree_drive.py (validate | test | run), insert_tree_verify.py (dense slow re-check). Paths come from environment variables (STANCE_TMP, TOL_TMP, HOLD2_TMP, REPO_DIR, WORK_DIR); no logs or npz are committed.

Checker validation (500 near-threshold states, one base): 0 disagreements against the helper reference (171 valid by both). Engine contacts (mj_collision) were NOT used: they missed a -4 mm mesh-mesh penetration (right_shoulder_roll_link vs torso_link). Two earlier faults were fixed and are recorded here: the compile-time broadphase left out zero-bit part pieces; visual-only geoms had been given collision bits. Both checks use mj_geomDistance, so validation covers pair selection and thresholds, not the distance function. Speed about 260 states/s, about 6 ms per check.
Planted control: 600 random states gave 67 with slow part-to-robot clearance below 5 mm (torso, left shoulder yaw link, pelvis, hips, knee); the fast check rejected all 67.
Sentinel: the value 1e12 mm for part-to-robot means no candidate pair within the 60 mm prefilter; the value 60.0 means a pair beyond 60 mm. Both are above any threshold. Real values (e.g. -39.4 mm) are reported where contact exists (control above).

Stance A (x -0.50, y 0, yaw 20, roll -0.06; roots at reference knots 14 to 24): free test FOUND in 2.2 s, 143 inside and 62 front nodes. Slow dense re-check (134 points at 0.005 rad): 0 invalid; lead from +76.5 mm (inside) to -30.1 mm (in front, goal met); minimum part-to-rack 8.9 mm, minimum arm-to-body 5.33 mm.
Stance A, planted mouth barrier (valid iff leading edge outside band of +-5 mm around the mouth plane): NOT FOUND in 2422 valid nodes (926 inside, 1496 front), stopped by the 900 s time limit, not by exhaustion. Barrier hits 3694; leading edge stopped at 5.8 mm inside.

Base x -0.40, y 0, yaw 20, roll -0.20, seed 1: FOUND in 0.9 s (43 inside, 20 front nodes, 533 calls); 10 path points; dense slow re-check 170 points: 0 invalid; start lead +84.7 mm inside, end -30.1 mm in front (goal met); minimum part-to-rack 8.9 mm (first point), minimum arm-to-body 7.45 mm; part-to-robot at least 60 mm at every point. Start state (arm7, waist yaw): [1.8943, -0.2533, -1.4781, -0.7782, -1.7048, -0.2217, -1.0041, -0.1681]; end state: [2.2333, -0.1686, -0.8557, -0.3446, -1.6887, 0.5502, -1.5692, -0.2000] (waist yaw at its limit).

Not done for this result: link from the start pose (84.7 mm inside) to the reference chain (needs the same base and roll -0.20); tilt of the part from the hold over the path; wrist-yaw margin per point; reachability of the end pose from the carry posture with the stance; base offsets and replanning; seeds beyond 1; the 20,000-node budget (runs stopped by time, at about 2,000 to 3,000 nodes per 900 s). Known coverage gaps (reviewer): part to wrist-roll, wrist-pitch and elbow links, hand and wrist to right upper arm, other scene parts and the floor are not checked; the verifier's 0.005 rad steps do not bound part-tip motion (the planner's 2 mm cap does); "not found" means the time limit was reached, not that no path exists.

## Addendum 21 (correction of addenda 18 and 19, 2026-12-22): the waist roll is a ramp, not a fixed value

Correction. Addenda 18 and 19 describe the release bases as 'roll -0.20' and the hand-over chains as at 'fixed roll'. That
is wrong for the corridors. In arc.py and arc_raise.py the waist roll is a ramp in time: roll(k) = -0.06 + (ROLL_END + 0.06)
* fa(k), with fa(k) = min(t_of[k] / T_RAMP, 1); ROLL_END = -0.20 is reached only at the end of the ramp (knot 83). Yaw is
-0.28 + 0.43 * fa, pitch -0.08 (fixed). The base (x, y, yaw 20, z 0.775) is fixed.
Check (fk24.py, R40_20 node 144, knot 24, DZ 20 mm, base x -0.40 y 0): with the ramp roll -0.1016 the wrist target is
reproduced to 0.01 mm; with roll -0.200 the error is 42.6 mm. An independent recomputation (entry agent ad5ce5820e43267d6)
gives 0.19 mm at -0.102 and 42 to 44 mm at -0.200.
Consequences: the arm joints in the corridors, the chains of addenda 18 and 19 and the goal sets (raise/gs_x40_dz20.npz and
the other gs_* files) were all solved with the ramp and are internally consistent. Results that say 'fixed roll -0.20' must
be read as 'ramp to -0.20 at knot 83'. hand82.py had the same mistake (waist written as the REL value); it is fixed to the
ramp (knot 82 waist yaw 0.141, roll -0.197, pitch -0.08). No constant-roll corridor has been computed.
Not changed here: the stance B tree notes (commit 7ed008e0d, addendum 20 of another agent) use 'roll -0.20' for B; check
them against the ramp.

## Addendum 21 (correction to Addendum 20, written 2026-12-22T20:41Z; development; diagnostic; gate NOT met; geometric; no statement on balance)

Correction (append only; Addendum 20 text is not edited):
1. Roll. Addendum 20 used one constant roll per search. Stance A (roll -0.06) matches its saved chain, whose roll is constant (-0.06): its result stands. Base B (x -0.40 y 0 and x -0.38 y 0, roll -0.20 in Addendum 20) used a CONSTANT -0.20, which the reference chain does not use: its waist roll ramps from about -0.06 to -0.20 over the insertion (roll -0.094 at knot 18, -0.096 at knot 20, -0.102 at knot 24, -0.112 at knot 32, -0.20 only at knot 83; formula roll = -0.06 - 0.14 f, f = min(t/T_RAMP, 1)).
2. Entry path B x -0.40 y 0 seed 1 (Addendum 20, "found", start 84.7 mm inside): WITHDRAWN as a route. Its inside end matches a chain node of knot 24 exactly in the arm, but at roll -0.20 the part origin is 59.2 mm from the reference knot-24 part pose raised by 20 mm (44.1 mm in z) and rotated 5.6 deg. At roll -0.102 (the chain's own roll at knot 24) the same arm gives 0.19 mm and 0.02 deg (forward kinematics; slot check in tmp/entry/slot_check.py). The collision verdict of Addendum 20 remains true as a collision check of that path, but the path is not at the reference slot and is not a route to REL.
3. Raised-chain join (x -0.40 y 0 from R40_20, inside end at knot 24): WITHDRAWN for the same reason (constant roll -0.20 applied to a ramp-roll chain).
4. Planner change: the search takes one roll per run and is run per hand-over knot at that knot's chain roll (knots 18, 20, 22, 24, 28, 32; seeds 1 to 3). A route is accepted only if its inside end matches the chain node and the part pose matches the reference at that knot within 0.5 mm, and the joined route is verified with the waist roll as a column per point.
5. Not changed by this addendum: the Addendum 20 Stance A test and the blocked-mouth test (both at constant roll -0.06, which matches the stance A chain).

## Addendum 22 (2026-12-22): dense check of the x -0.40, y 0, yaw 20, DZ 20 mm chain from knot 18 to REL (item 3, part)

Array layout (goal sets raise/gs_*.npz): row i of path_arm is finite from knot[i] to REL (83) and NaN before knot[i]. Not empty.
Criteria as in addenda 18 and 19; roll is the ramp (addendum 21); steps 0.005 rad in joint space (verify.py convention),
arm and waist interpolated between knots (waist = ramp at each knot).
- Dense points 770 (knot 18 to REL). Joint-margin minimum 0.069 rad (criterion 0.03, met).
- Per-section minimum clearance (mm): knots 18-40: hand 60+ (no pair within 60), part vs rack 16.3; knots 41-58: hand 13.9,
  wrist 31.7, part 15.2; knots 59-65 (insert): hand 13.2, wrist 12.7, part 7.9; knots 66-77 (set-down): hand 5.06, wrist 12.7,
  part -0.25 (seated in the rack by design); knots 78-83 (release): hand 2.45, wrist 12.8, part -0.31 (seated by design).
- Dense points with hand below 5 mm: 121, all between knots 70 and 83 (first at knot 70.12, 4.98 mm).
- Largest clearance threshold for which a chain to REL exists (raw corridor, w6 >= 0.2): 5 mm (earliest knot 15). 8 mm and 10 mm: no chain.
- Not done: the wrist FK error of the interpolated points against the interpolated target; the hand-down variant (3 and 4 mm
  higher); the base tolerance map.

## Addendum 23 (2026-12-22): limits defined separately; FK deviation; release-end offset 3 and 4 mm (x -0.40, y 0, yaw 20, DZ 20 mm)

1. Which distance the 5 mm threshold uses. The corridor filter 'dist >= 5' is dist5.min_dist: the right arm (hand, wrist,
forearm, upper arm, shoulder) against the OTHER robot bodies (torso, pelvis, legs, left arm). The rack and the part are NOT in
it. So the 5 mm chain threshold is arm-to-body only. Hand or wrist to rack is NOT in the chain filter; it is only in the dense
check (densify.py). Two limits, stated separately:
   (a) arm-to-body >= 5 mm: chain to REL exists (largest threshold 5 mm; no chain at 8 or 10 mm).
   (b) hand to rack >= 5 mm: NO chain so far. Dense minimum on the reference chain 2.45 mm (knots 78-83).
2. FK deviation of the dense points (fkdev.py, 769 points, arm and waist interpolated in joint space, step 0.005 rad): wrist
position up to 0.43 mm, rotation up to 0.09 deg; part (FK wrist times INH) up to 0.48 mm and 0.09 deg, against the linear
interpolation of the knot poses (worst at knot 49.5). The part-to-rack distances in the dense check are from the actual FK pose
at each dense point (tol_core.sample_minima places the part from the FK of the same joints), not from the reference.
3. Hand-down variants. The 3 mm raise of the whole profile (DZ 23 mm, raise to knot 63 only) does not change the release,
because the raise profile is zero from knot 64; the release clearances are identical to DZ 20 (hand 2.45 mm). The release-end
variant is the one that matters: target z + E from knot 66 (ramp 64-66), corridors E3 and E4 (arc_end.py, END_M = 0.003/0.004),
same base, roll ramp and DZ 20 raise. Results (dense check, hand = hand to rack):
   reference (E0): release hand 2.45 mm; set-down hand 5.06 mm.
   E3: release hand 5.45 mm; set-down hand 8.05 mm; release part-to-rack 2.63 mm.
   E4: release hand 6.45 mm; set-down hand 9.05 mm; release part-to-rack 3.63 mm.
   Free fall of the part from the release pose to the seat, estimated as the part-to-rack distance at release (the closest
   pair, not a dynamic simulation): E3 2.6 mm, E4 3.6 mm. The insertion part (knots 59-65) is unchanged (hand 13.1 mm).
   Chains: E3 and E4 are connected from knot 15 (goal sets gs_end3.npz, gs_end4.npz). The dense checks count any class below
   5 mm (part pairs included): E3 77 points, E4 66 points; hand-only minima are above.
4. Base tolerance map: not run in this pass.
Scratch: raise/dense_end3.json, raise/dense_end4.json, raise/fk_dz20.json, raise/dense_dz23.json; gs_end3.npz, gs_end4.npz.

## Addendum 24 (2026-12-22): finger vector correction for the release hand clearance (corrects addendum 22 and 23)

Finger joints are qpos 43 to 49 (right_hand_thumb_0..2, middle_0..1, index_0..1 in qpos order). My sample_minima calls
(densify.py, cell_check.py, earlier notes) set them to the planner's command KN[k]['qa'][36:43], not to a measured grip.
Loaded vector (a62531692, measured joint angles in drop_scn2_state.npy, the release state of the step-2 hold, under load),
by joint name, qpos order: [-0.1352, -0.5175, -1.0495, 0.2412, 0.1225, 0.1333, 0.2724]. Names confirmed by that agent
(index_0 0.1333, index_1 0.2724, middle_0 0.2412, middle_1 0.1225).
Hand-to-rack minima at knot level (hand = min of hand_rack, target_row1_shelf is the binding pair), knots 66-83, base x -0.40
y 0 yaw 20, waist ramp:
   E0 (reference): planner fingers: knot 78 4.99, knot 82 2.45, knot 83 1.85; loaded: knot 78 3.49, knot 82 3.52, knot 83 3.52.
   E4 (release +4 mm): planner: knot 78 8.99, knot 82 6.45, knot 83 5.85; loaded: knot 78 7.49, knot 82 7.51, knot 83 7.52.
   Open (zero) fingers: knot 83 E4 hits target_divider_D01 at -0.25 mm (not a grip state).
Explanation of the earlier numbers: 2.45 mm is E0 at knot 82 (planner fingers); 5.85 mm is E4 at knot 83 (planner fingers).
They are not the same state. The loaded vector gives 3.5 mm (E0) and 7.5 mm (E4) at release.
Consequence: the E4 release clearance with the loaded grip is 7.5 mm, not 6.45 mm; the E0 value is 3.5 mm, not 2.45 mm.
The hand minimum in the 66-83 range with the loaded grip: E0 3.49 mm (knot 78), E4 7.49 mm (knot 78).
Open point: the real fingers lie between command and measured angles; both vectors are given above.
The release posture is not a rest pose; the free fall with 3.6 mm and the turning belongs to the bench test (open).

## Addendum 25 (2026-12-22): finger order correction (corrects addenda 22, 23 and the planner row of addendum 24)

Model check (names, this session): actuator order and qpos order agree for all 43 entries of the planner vector EXCEPT the
four right-hand finger joints. Actuators: thumb_0, thumb_1, thumb_2, index_0, index_1, middle_0, middle_1 (actuators 36-42).
qpos (joints 43-49): thumb_0, thumb_1, thumb_2, middle_0, middle_1, index_0, index_1. The planner vector KN[k]['qa'] is in
actuator order, and q[7:50] = qa writes the index command into the middle joints (and the middle command into the index).
Legs, waist and arms: identical in both orders (0 other mismatches).
One mapping now used in densify.py and cell_check.py: fingermap.qa_to_qpos (finger block reordered by name, PERM = [0,1,2,5,6,3,4]).
The measured grip under load (a62531692, drop_scn2_state.npy) is already in qpos order and is used unchanged (loaded rows stand).
Pad test (part vs hand geoms, E4 state at knot 83): the part is 30 mm or more from every finger geom in both readings, so the
test does not decide which reading touches; not conclusive. The decision rests on the name check.

Corrected planner rows (dense check, mapped fingers; loaded rows unchanged):
- E0 (reference), release hand minimum (78-83): 2.45 -> 2.08 mm (planner, mapped). Set-down (66-77): 5.06 -> 3.62 mm.
  Insert (59-65): 13.2 -> 11.8 mm. Knots 41-58: 13.9 -> 17.4 mm.
- E4 (release +4 mm), release hand minimum (78-83): 6.45 -> 6.07 mm (planner, mapped). Set-down (66-77): 9.05 -> 7.61 mm.
  Insert (59-65): 13.2 -> 11.7 mm. Knots 41-58: 13.9 -> 17.4 mm.
- Knot level, E4 knot 83: planner 5.85 -> 5.72 mm (mapped).
Loaded vector (qpos order [-0.1352, -0.5175, -1.0495, 0.2412, 0.1225, 0.1333, 0.2724]) rows stand: E0 release 3.5 mm
(knot 78 3.49 min), E4 release 7.5 mm (knot 78 7.49 min).
The corrected planner rows are not the grip values; the grip under load is the loaded row. Both are kept.
Open: the bench test (release posture, free fall with turning) remains open.

## Addendum 26 (2026-12-22): withdrawal of the pad sentence; part-to-finger control fails in the planner model

Withdrawn: the sentence in addendum 25 that 'the part is 30 mm or more from every finger geom in both readings'. That test
(pads.py) is not valid evidence. The distance returned was the search cut-off (30 mm, then 300 mm with a wider cut-off), so
no pair was found inside the cut-off; the test did not measure contact.
Control (fixed): the loaded vector must give thumb_2, middle_1 and index_1 between -1.5 and +0.5 mm against the part (scene
check tmp/lead/plan_grip_gap.py, same INH). In the planner model (tol_core, the model of the stance study) the control does
NOT pass in this process: all part-to-finger distances are 300 mm or more, not -0.9, -0.2 and -0.1 mm. Status: FAILED.
What is known: the planner model has 7 right-hand bodies with collision geoms (thumb_0 1, thumb_1 1, thumb_2 2, ...), and
tol_core IDX['hand'] has 10 of them; IDX['part'] holds the held part (146 geoms of part_S15, the correct body); the part is
placed at the INH target (checked: origin after set = target). The source of the difference (finger or pad geoms of the
planner model against the scene model) is not identified. The hand-to-rack values (rack geoms) agree with the other scripts
(3.5 and 7.5 mm with the loaded vector, verify2 3.51 and 7.46 mm).
Consequence: no axis-cell result is accepted under the control rule until the part-to-finger control passes in the same process.
The axis-cell run was stopped (PIDs of cells2.sh and cell_check.py/arc_end.py); cells already written are not accepted.
Open: resolve the model difference (planner vs scene finger geoms), then rerun the control and the cells.

## Addendum 27 (2026-12-22): the part-to-finger control passes; the fault was in pads.py (addendum 26 control FAILED withdrawn)

Withdrawn: the addendum 26 statement that the control fails in the planner model. The model is fine (checked: tol_core M, D, IDX,
PART_ADR and stance_core INH are the same as the coordinator's control).
Fault: pads.py compared a distance in metres (mj_geomDistance) with a stored value in millimetres (round(d*1e3, 2)): a
search cut-off of 0.3 m (a 'no pair' return) overwrote the real minima. The 30 mm and 300 mm values were the cut-off, so the
pad test was wrong; not the model.
Check of the part pose (before the distance loop, as the coordinator asked): part body relative to the wrist = (303.9, 90.7,
-89.4) mm, identical to tol/tolcore_dbg.py.
Control (shared function pads_ctrl.control, called inside cell_check.py before every cell; a FAIL stops the run): loaded
grip vector (qpos order -0.1352, -0.5175, -1.0495, 0.2412, 0.1225, 0.1333, 0.2724), knot-83 arm of the E4 goal set, waist
+0.15/-0.20/-0.08, base x -0.40 y 0 yaw 20: thumb_2 -0.87 mm, middle_1 -0.19 mm, index_1 -0.12 mm. PASS (window -1.5..+0.5).
Same state with the planner command mapped by name: thumb_2 4.42, middle_1 5.32, index_1 3.51 mm (not in contact).
cell_check.py did not copy the fault: its hand-rack values come from tol_core.sample_minima (no unit comparison).
Caveat, not yet resolved: the corridor arrays (arc.py, arc_raise.py, arc_end.py) build q = zeros(50) with q[7:50] = KN[k]['qa'],
so the arm-to-body distances in those corridors used the planner finger command in actuator order (index and middle swapped).
Effect on the arm-to-body threshold not measured; corridors to be recomputed with fingermap if it matters.

## Addendum 27 (2026-12-22T21:41Z; x -0.40, y 0, yaw 20, DZ 20 mm; geometry only; no balance, no part motion in the hand; NOT verified)

Scope: tree planner (validation/insert_tail_study/tree_planner/) and the joined route from the knot-18 root to REL 83 with the E4 release goal set. Corrections and findings, all stated as reviewed:

1. Waist roll is a planner variable (9 states: 7 arm, waist yaw, waist roll in [-0.20, -0.06]); the chain uses roll_ramp(k) = -0.06 - 0.14 min(t/T_RAMP, 1). The constant -0.20 of Addendum 20 is withdrawn (see Addendum 21).
2. Right-hand fingers: qpos order thumb0, thumb1, thumb2, middle0, middle1, index0, index1 (by joint name). The actuator order (thumb, index, middle) was copied into qpos before; fixed by GRIP_QPOS in plan_tree.py and drive.py. Knot 78 hand to shelf: 3.51 mm (E0, ref 3.49) and 7.51 mm (E4, ref 7.49).
3. Why E0 and E4 differ in the release: E0 touches the shelf before release (part vs target_row1_shelf, -0.31 mm at knot 78 and later), which is the intended set-down contact, but it is NOT permitted under the release rule used here (threshold 0, penetration not allowed). The earlier "86 invalid points" counted the full checker's first failure per point; the repaired verifier (verify2.py) gives 40 invalid points on E0 and 0 on E4.
4. E4 is E0 raised by 4.0 mm at the release: the part origin is 3.99 mm higher at REL 83 and at knots 66 to 83 by FK; at knots 40 to 64 the absolute heights of E0 and E4 agree. E4 never reaches the shelf: the part is 3.63 mm above target_row1_shelf at its lowest point (release minimum +3.63 mm, mj_geomDistance; independent vertex-to-box check by reviewer 3.71 mm). The route therefore does not set the part on the shelf.
5. The largest joint step in E4 is 0.1485 rad (right_shoulder_pitch, knot 49 to 50); the largest E0 to E4 difference is 0.144 rad on right_shoulder_yaw (knot 64 to 65). Chain steps are not planner edges; they are validated by the dense check only.
6. Reviewer (independent, Opus) findings on verify2.py and the route, recorded as open: (a) the planted-collision self-test does NOT go through Checker.check (check resets the state), so it is informational only; a 5 mm down or 10 mm down shift of the end pose was rejected in the reviewer's check, a 20 mm shift in +y was accepted; (b) finger opening during release (knots 78 to 83) is not modelled, applying it lowers the release hand clearance from 7.53 to 5.67 mm, still above 3 mm; (c) implied joint speeds along the chain reach 3.30 rad/s (shoulder pitch, knot 49 to 50), while the reference chain peaks at 1.53 rad/s, so the route is NOT executable at the knot timing as is; (d) 'shelf' matches all 11 shelf geoms, not only the part's own shelf (no effect on E4); (e) group_of labels elbow/rack and shoulder/rack pairs as arm_arm (reporting only); (f) TH_ARM_BODY is an experiment knob and must be recorded in any output (default unset).
7. Front improvement (arm to body): search with arm-body threshold 5 gives front starts with minimum 5.08 to 5.41 mm (seeds 1 to 4; best 5.41 at seed 4); threshold 8 and 10 give no roots at knot 18. The 10 mm goal is not reachable at this stance with the current root set. The chain arm-to-body minimum is 7.46 mm (torso_link vs right_shoulder_pitch_link).
8. The route file route_E4_a0fd.npz (wrist poses in the target_cart frame, arm, waist yaw, roll, pitch, section, knot) is a geometry-only export of the E4 route; it is NOT set down on the shelf, NOT speed-checked, and wrist poses are only verified under joint-linear interpolation.
9. Knots 28 and 32 seed 1 found no path in 300 s; not pursued (per coordinator).

No other claim is made: no balance, no tracking, no hardware speed limit, no part slip in the hand.

## Addendum 28 (2026-12-22): withdrawal of the X-10 and X-20 blocker; the joint-margin 0.012 is an IK clip

Withdrawn: the result that the base x -0.41 (X-10) and x -0.42 (X-20) reach only knot 45 and 44, blocked by a joint limit. The
blocker was the solver, not the geometry. trimstack/motion.py _Arm.solve clips every IK solution to the joint range plus or minus
0.012 rad (lines 412 and 422: lo + .012, hi - .012). Every corridor node therefore sits at least 0.012 rad from its limit, and
the nodes at exactly 0.012 are clipped solutions. The 0.03 margin rule could not be met by the clipped solver, and the earlier
'0.012 at a limit' statement describes the clip.
Test (arc_m03.py, same corridor script with the solver range shrunk by 0.018 rad, so the clip sits at 0.03; motion.py not
changed): x -0.40, y 0, yaw 20, roll ramp to -0.20, DZ 20 mm, E4 release. Chain from knot 15 to REL with joint margin >= 0.03 and
wrist-yaw margin >= 0.2 at every knot; largest margin per knot 0.24 to 0.30 rad at knots 15-30; whole robot to rack >= 60 mm on the
chain (cut-off). The X-10 and X-20 blocker is withdrawn as a geometric result.
Consequence: the goal sets (raise/gs_*.npz) and the cell results of addenda 22 to 27 used the clipped solver. Their margin values
are conservative; their connectivity is superseded by the arc_m03 corridors. Whether the E4 path of ad5ce5820e43267d6 has joints
below 0.03 rad: to be confirmed on that path (the dense check of addendum 23 gave 0.069 rad minimum, but that path was checked with
the clipped goals and the 0.03 check used the true limits).
Control: pads_ctrl.control (loaded grip, knot-83 arm) PASS in each process that uses the new corridors (thumb_2 -0.87,
middle_1 -0.19, index_1 -0.12 mm).
Open: corridors arc_m03 at x -0.45 to -0.35 (10 mm steps) with per-x chain, hand, wrist, whole-robot minima; y and yaw axes and
corners after the x result.

## Addendum 28 (2026-12-22T22:02Z; x -0.40, y 0, yaw 20, DZ 20 mm; geometry and timing only; no balance, no part motion in the hand; NOT verified until the opening is joined and reviewed)

Corrections to Addendum 27 (append only):
1. Arm-to-body: the "10 mm is not reachable" finding is withdrawn as a goal. The three neighbour pairs torso_link vs right_shoulder_pitch/roll/yaw link are 8.6, 9.7 and 9.2 mm apart in the neutral pose (coordinator check, tmp/lead/shoulder_gap.py), so they are reported separately as the "shoulder joint gap", with a hard limit of 5 mm. Real arm-to-body clearance without them (verify2 group arm_body_nosh): search 89.7 mm (torso vs right_elbow_link); all other arm links stay at least 90 mm from the body.
2. Front root: seed 4 (search min shoulder gap 5.41 mm, torso vs right_shoulder_roll_link) joins to the E4 chain with the same largest arm step (0.1485 rad) and 1 more row. Used in joined_s4_e4.npz. Dense check: 1058 points, 0 invalid (search 255, entry 639, release 164). Seed 1 (5.22 mm) is superseded.
3. Shoulder gap in release and entry: 7.46 mm (torso vs right_shoulder_pitch_link).
4. Set-down: E4 part stays 3.63 to 3.71 mm above target_row1_shelf (two distance computations: verify2 prefilter 0.012 m gives 3.63; route_v3 gives 3.68 minimum over rows and 3.71 at the last row). E4 does not touch the shelf. The part drops about 3.7 mm at the release: stated property, to be judged on the bench.
5. The dz field is replaced by two named fields in route_v3 files: height_above_end_mm (FK part origin z minus its z at the last row; last row 0.0, row 0 4.14 mm) and gap_to_shelf_mm (min distance part to target_row1_shelf geoms, per row). The field dz is not to be read as contact.
6. Timing: retime.py gives per-row times t_s with speed limit 1.0 rad/s and acceleration limit 5 rad/s^2. These are DESIGN values, not from a G1 datasheet (the MuJoCo model has no joint velocity or acceleration limits; checked). Constant-acceleration segments; total 5.23 s for 79 rows, max joint speed 1.0 rad/s, max scalar acceleration 5.0 rad/s^2. The 3.30 rad/s of the reference knot timing does not apply to this route. The balance test S0 uses 0.5 s per knot; this route is retimed, not re-timed to S0.
7. Planted collisions through Checker.check (planted_test.py, planted_partbody.py): clean states at row 0, row 30 and the last row pass. Planted part-rack: part moved 4 mm down into the shelf at the last row, flagged (part vs target_cart, -0.29 mm). Planted part-body: part moved 180 mm in +y at row 0, flagged (body vs part, torso_link vs part_S15, -0.61 mm). Planted hand-rack: arm joint 4 offset by +0.2 rad at the last row, flagged (rack vs right_wrist_yaw_link, 2.57 mm). Planted arm-body: arm joint 1 offset by +0.1 rad at row 0, flagged (body vs right_shoulder_roll_link, 1.21 mm). The planted part offset is applied in Checker.set_state (part_offset attribute, test use only). Previous self-test planted check (Addendum 27) was informational only and is replaced by this.
8. Fingers: qpos order (thumb0, thumb1, thumb2, middle0, middle1, index0, index1) by joint name. The exit route from a62531692eaddbaeb listed index before middle; this was reported to that agent as a swap, to be corrected there.
9. Opening and retreat (the exit of a62531692eaddbaeb: opening from the grip, straight retreat in direction 48, 160 mm) are NOT yet joined; the join and the release check with the real finger opening are pending. Two cases to check: part still raised, and part at its rest height, both with the hand on the raised path.

## Addendum 29 (2026-12-22T22:50Z; x -0.40, y 0, yaw 20, DZ 20 mm; geometry and timing only; no balance; NOT verified for opening and retreat)

State after the last round, stated as checked. Nothing here is a "route is clear" claim.

1. Entry (search + chain to REL 83, seed-1 route joined_k18s1_e4): dense verify2 earlier VERIFIED (0 invalid over 1021 points). The seed-4 variant (5.41 mm shoulder gap) fails the direction rule (search lead not monotone); it is not used.
2. Shoulder gap (torso vs right_shoulder_pitch/roll/yaw link): reported separately with a 5 mm hard limit: 5.22 mm (search, roll link) for seed 1; 7.46 mm (entry, pitch link). Arm to body without these pairs: at least 89 mm (elbow). The 10 mm goal is withdrawn (Addendum 28).
3. Retiming: retime2.py (stop at every row, rest-to-rest per segment, per-column limits: arm 1.0 rad/s and 5 rad/s^2 design values; waist yaw 0.1 rad/s from the yaw9 header; waist roll 0.1 rad/s and 1.0 rad/s^2 conservative, unsourced). Measured over 9 columns: peak speed within limits, peak accel 5.0 on arm columns, waist yaw 1.63. Total 16.8 s for the entry (seed 1). retime.py of Addendum 27 is withdrawn: its joint accelerations were unbounded at rows (up to 197 rad/s^2 in the sampled check).
4. Part frozen after release (opening and retreat rows): case A = release pose (last entry row), case B = rest pose (release pose lowered by the 3.71 mm gap to the shelf). Hand-part pairs checked in retreat rows only (part vs hand 3 mm, wristyaw 3 mm, wrist/elbow/rsh 5 mm). Grip control at the last entry row with the loaded grip: thumb -0.87 mm, middle -0.19 mm, index -0.12 mm (reproduced by two independent calculations, including a62531692eaddbaeb).
5. Opening and retreat from the exit agent (a62531692eaddbaeb): NOT valid. Findings:
   a. The retreat penetrates the frozen part: part vs right_hand_middle_1_link (pad_middle), minimum -10.8 mm (case A, row 128) and -11.6 mm (case B, row 127). The released pose used by the exit generator (a rolled rest pose) clears (+6 mm), so the physical release pose is unresolved.
   b. Row-level and timed checks: 19 (B) and 20 (A) invalid rows in the retreat, all part|hand. Timed: 199 (B) and 210 (A) invalid samples at 19.3 to 21.4 s.
   c. The file of the exit agent has a 0.3076 rad finger step (middle_1, rows 39 to 40 of its opening); join_any.py asserts the 0.05 rad limit and rejects it. The exit agent has said that this file must not be joined; a corrected file is pending.
   d. Fingers are not retimed (retime2 times arm and waist only); the timed check holds the fingers of the segment start row.
   e. Planted tests (planted_test3.py): part|hand, part|rack, body|part, body|rsh, body|elbow, hand|rack, hand|rsh flagged; rack|wrist, rack|wristyaw, rack|elbow, rack|rsh, body|wrist, body|hand, body|wristyaw NOT flagged. The part|rack hit in that run came from an arm offset, not the part drop; a finger-state bug was found in the scan and is fixed in the copy here (not yet rerun). The 7 unflagged classes remain open; none is relaxed.
   f. Distance reporting: the checker returns the first failing pair, not the minimum; use verify2-style minima for reporting.
6. Not done: the release-pose question (which part pose applies after release), finger retiming, joint subdivision of the opening, grip-to-opening contact limits, neighbouring parts (class other) not checked.

Nothing in this addendum supports a route claim for opening or retreat. The entry is the only segment with a verified dense check.

## Addendum 30 (2026-12-22T23:26Z; E4 entry route joined_k18s1_e4; geometry and timing only; no balance, no part motion in the hand)

1. Entry geometry: dense check (verify2, 1021 points) gives 0 invalid over search, entry and release sections, with per-class minima reported. This is a geometry result for the checked classes only; it is not a balance or motion claim.
2. Planted classes (planted_class.py, planted_class_more.py): all 7 previously unflagged classes now have a planted state with negative distance (rack|wrist -0.49, rack|wristyaw -0.41, rack|elbow -0.07, rack|rsh -0.11, body|wrist -29.5, body|hand -0.03, body|wristyaw -15.8 mm). Reviewer caveats, NOT yet fixed: (a) the "independent" minimum uses the same class lists and mj_geomDistance, so the agreement is not an independent check; (b) the 'body' class includes left-arm, hand and leg geoms, so body|wrist was planted against the left shoulder pitch link (a torso state exists and must be used instead); (c) the checker's own PAIRS entry was run only for five of the classes; (d) part|hand is not planted (grip already -0.87 mm); body|elbow (planted by the reviewer state), body|rack, part|rsh, part|wrist, part|elbow, arm-arm and floor are not planted in these scripts. The control (wrist vs rack, 12.79 mm for the wrist-yaw link) is printed without an assert.
3. Timing, zigzag analysis: search rows are straight (sum|dq|/net = 1.0 for all arm columns). Chain rows are not (wrist roll 17, shoulder pitch 6, shoulder yaw 5). chain_dp.py gives a least-motion chain through the goal set (arm motion 10.9 rad against 11.4 rad for the current chain), but the timed route does not get faster (17.0 s against 16.8 s). The waist yaw total (0.35 rad) at 0.1 rad/s is 3.5 s, not binding against 16.8 s.
4. Spline timing (smooth_time.py): NOT accepted. T = 24.96 s comes from a conservative global rescale of a forward/backward pass that ignores the acceleration limit where it is infeasible (reviewer: 1420 of 6000 grid points infeasible; rescale factor about 3.7). The spline starts 2.4 mrad away from the first row and deviates up to 2.6 mm in wrist position from the row path, so the 0.5 mm rule is not met between rows. Its 0 invalid over 2497 samples at 100 Hz holds for the spline only.
5. Usable timing for the E4 entry: stop-at-every-row retime2, 16.8 s with design limits arm 1.0 rad/s and 5 rad/s^2, waist yaw 0.1 rad/s (yaw9 header), waist roll 0.1 rad/s and 1.0 rad/s^2 (no source). A time-optimal non-stop profile with corner blending is NOT done.
6. Not done (time-box): shortcut and least-squares smoothing of the front section; node choice in the chain under the 0.5 mm rule; denser chain rows for a spline; the fixes in items 2 and 4.
