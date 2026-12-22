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
