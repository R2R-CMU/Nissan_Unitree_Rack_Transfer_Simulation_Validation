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

(one section per task, each with the commit it belongs to; filled in as each task is committed)
