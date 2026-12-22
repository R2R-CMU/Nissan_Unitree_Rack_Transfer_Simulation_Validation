# Self-clearance audit (retroactive, offline, evaluator-only)

Purpose: find robot-on-robot overlaps the models never check. Robot links do not collide with each other in the
models (contype/conaffinity), so a plan can pass every rack check while a link is inside the body. This audit replays
recorded joint states and measures the smallest signed distance between link groups. It changes no result.

## Method
- Model: the bench model (S15 scene, rack geometry included but not used for the pairs).
- Replay: recorded joint states (7 base + 43 joints, the evaluator-only qpos field), one state per sample.
- Geometry: COLLISION geoms only (contype or conaffinity non-zero). Visual-only geoms are excluded.
- Groups: right arm (shoulder, elbow, wrist, hand), left arm (same), torso, pelvis, legs (hips, knees, ankles), head/camera
  (no collision geoms in this model: the head pairs are not available).
- Pairs: right arm to torso, pelvis, legs, left arm, head; left arm to torso, pelvis, legs; legs to legs.
- Adjacent bodies (same body, parent or child) are skipped (they touch by design).
- Distance: mujoco mj_geomDistance (signed; negative = overlap), capped at 50 mm (50 means no pair closer than 50 mm).
- Sampling: 20 Hz (nearest recorded state on a 50 ms grid). Durations are counted as samples x 0.05 s.

## Validation (known postures)
- Zero joints, standing: right arm to torso 9.16 mm (expected about +9 mm).
- Raised hold of the settle capture (14.70 s, insertion run record): right shoulder roll link to torso 24.03 mm (expected +24 mm).
  The same posture gives left thumb to left hip pitch link -1.45 mm (not in the expected list; flagged below).

## Batch (4): insertion bench runs and stand tests (16 records with recorded joint states from 14.70 s)
Table: minimum per pair over the audited window; overlaps only; durations below 0 and below 5 mm.

| Run | Worst pair | Min mm | Link pair | Phase | t (s) | s < 0 | s < 5 |
|---|---|---|---|---|---|---|---|
| R6 (fall, legs hold) | left arm to legs | -24.82 | left wrist yaw / left hip pitch | refused hold | 15.80 | 0.85 | 1.10 |
| 12d-3 (roll only) | left arm to legs | -18.83 | left wrist yaw / left hip pitch | stand ramp | 18.75 | 13.25 | 14.35 |
| b6 (run 3, 41 s hold) | left arm to legs | -8.89 | left thumb 1 / left hip pitch | planning hold | 25.40 | 13.70 | 19.20 |
| 12c-3 (control) | left arm to legs | -3.41 | left thumb 1 / left hip pitch | stand hold | 28.40 | 17.15 | 17.15 |
| A1 (waist hold) | left arm to legs | -4.52 | left thumb 1 / left hip pitch | planning hold | 15.15 | 0.90 | 2.50 |
| R-wv0.10 (R1) | left arm to legs | -4.52 | same | planning hold | 15.15 | 0.90 | 2.00 |
| b7h3 | left arm to legs | -4.52 | same | planning hold | 15.15 | 0.90 | 2.00 |
| 12a (waist only) | left arm to legs | -2.16 | same | stand ramp | 15.00 | 0.65 | 1.10 |
| 12c-1 (frozen ref) | left arm to legs | -2.07 | same | stand ramp | 14.95 | 0.60 | 1.15 |
| 12d-1 (yaw only) | left arm to legs | -2.30 | same | stand ramp | 15.00 | 0.70 | 1.40 |
| 12d-2 (pitch only) | left arm to legs | -2.03 | same | stand ramp | 15.00 | 0.65 | 1.25 |
| R3 (arm only, zero waist) | left arm to legs | -2.43 | same | planning hold | 15.05 | 1.60 | 1.60 |
| R3b (latched waist) | left arm to legs | -2.51 | same | planning hold | 15.35 | 3.95 | 3.95 |
| R3c (gate log-only) | left arm to legs | -2.51 | same | planning hold | 15.35 | 3.20 | 3.40 |
| R5 (frozen ref, stop at align) | left arm to legs | -2.47 | same | planning hold | 17.25 | 3.20 | 3.40 |
| run 4 family (a) | left arm to legs | -4.52 | same | replan refused hold | 15.15 | 0.90 | 0.95 |

Counts (16 records, all audited):
- Any pair below 0 mm: 16 of 16. Any pair below 5 mm: 16 of 16. The left thumb / left hip pitch link pair alone is below 0 mm in 14 of 16 (the other two are the R6 fall and the 12d-3 wrist case, both with the same pair deeper).
- Excluding the left arm to legs pair: below 0 mm in 1 of 16 (R6, the fall, right hand to torso -0.67 mm); below 5 mm in 1 of 16 (the same run).
- Right arm to torso: the smallest value in a non-fall run is 12.2 mm; in R6 it is -0.67 mm (right hand middle to torso, during the fall).

## Reading (one seed, 9312; not yet a verdict)
- The left thumb link overlaps the left hip pitch link in the holds at about -2 to -4.5 mm, for 1 to 3 s in the planning holds and for the whole control hold in 12c-3. The pair is not a planner check.
- The check covers only the records with recorded joint states (from 14.70 s on). Earlier phases have no joint record here.
- The head group has no collision geoms in this model: head clearances are not measured.

## Not yet audited
- Batch (1) (short-trim extraction runs, 20 Hz), batch (2) (long-trim held-out, 46 runs) and batch (3) (carry runs 9312, 7, 9001): the store locations were not given to me; requested from the coordinator.
- A proposal for planner and engine checks (planner constraint and evaluator-only audit field) follows after the first batches.

## Full audit of the carry, short-trim and long-trim batches (110 runs) and the second short-trim batch (60 runs)
Method (replaces the earlier sample table): `trajectory.npz` qpos at 20 Hz; collision geoms only for the minimum; the visual value is
the minimum over VISUAL-only geoms of the same two bodies, evaluated at the same tick as the collision minimum. Earlier runner bug:
the visual value had been evaluated at the last pose of the run; fixed, and the earlier visual figures (+38 mm long trim, -7 mm carry)
are void.

Geometry check: left_hip_pitch_link and left_hand_thumb_2_link have the same mesh asset for collision and visual (MuJoCo meshes are
convex hulls), so for that pair there is no collision-vs-visual thickness. Independent check at one instant (short trim, first record,
9.48 s): all thumb hull vertices lie inside the hip-pitch hull (deepest 33.9 mm from the surface); the reverse is 0 of 1811 vertices.
Surface test (coordinator, triangle surface): thumb_2 100 % inside the hip-pitch surface at 9.5 s and 14 s (short trim) and at 14 s and
50 s (carry 9312); 89 % at 1.9 s and 35 % at 8 s in the long-trim run 701. Real in the model, not a hull effect.

Left arm (worst pair in every run: left thumb 2 / left hip pitch link; the left arm is commanded at the start-state posture, so the
overlap is set by the waist and leg posture, see the slot note):
| Batch | Runs | Overlap runs | Depth (mm) min / median / max | Duration (s) min / median / max | Phase at worst |
|---|---|---|---|---|---|
| Carry (3 records) | 3 | 3 | -48.8 / -43.3 / -41.4 | 50.4 / 53.0 / 53.9 | carry walk |
| Short trim, first set (13 set) | 60 | 59 | -37.8 / -22.8 (median over all) / +25.9 | 9.4 max | turn trim downward |
| Long trim (second set, one per store) | 47 | 44 | -32.6 (all) | 13.4 max | orient torso |
| Short trim, second set (heldout_v2) | 60 | 60 | -37.8 at slots S13 to S18, -7.8 at S19 to S24 | 9.35 (S13-S18); 8.95 (S19-S24) | turn trim downward |
Depth is the collision value; the visual value at the same tick is identical for this pair. The 4 long-trim runs with no overlap ended at
0.64 s (the arm had not moved yet). The heldout_v2 run in slot S23 (one of the 60) has a 2.05 s overlap duration; the others are as shown.

Slot pattern (heldout_v2, one run per slot at the worst instant): S13: waist yaw -0.20, roll 0.00, pitch 0.00; left hip pitch -0.10,
left knee 0.30, left ankle -0.20. S19: waist yaw +0.32 (outside the +0.20 brief range), roll -0.16, pitch -0.05; left hip pitch -0.35,
left knee 0.80, left ankle -0.45. The left shoulder is the same in both (roll 0.12, pitch 0.36, elbow 1.12). So the deep overlap
tracks the waist yaw and the left hip/knee posture of the turn; the shallow one at S19 to S24 has the larger waist yaw and the bent knee.
One instant per slot; a systematic regression would need the full sweep (not done).

Right arm (no overlap in any run; collision minimum never below 11.7 mm):
| Batch | Collision min (mm) | Visual min (mm) | Visual min instant |
|---|---|---|---|
| Carry | 17.08 | 3.54 | settle at source, 0.08 s |
| Short trim, first set | 14.88 | 2.98 | start (Initializing), S19 slot |
| Long trim | 11.72 | 2.60 | release 1 / stow arm, 11.56 s |
| Short trim, second set | 14.88 | 2.98 | start (Initializing), S19 slot |
A 3 mm visual gap is not an overlap, but it is small: the right shoulder roll link is 3 mm from the torso mesh at the start of the S19
runs and 2.6 mm at the stow in the long trim. Collision primitives on the shoulder give 12 to 17 mm there; the visual surfaces are the
closer measure. Named as a margin, not a clearance.

Long-trim runs with no right-arm to torso pair (no sample within 50 mm, so the pair is not reported): 5 records. Three end at 0.64 s
(13 samples), one at 7.2 s, one at 7.7 s. They end before the arm approaches the torso.

Timing (audit.json wall_seconds): short-trim set 613 s median per run (60 runs, about 9.9 h serial); heldout_v2 700 s median (59 runs
with timing, 11.4 h); long trim 306 s median (45 with timing, 3.4 h).

## Left-arm rest posture, roll sweep (offline, not switched on)
Replay of all recorded samples at 0.5 s (about 9500 samples from 170 runs), with only the left shoulder roll replaced by the value shown;
other joints as recorded. Minimum left-arm distance to each group over all phases:
| Roll (rad) | Legs (mm) | Phase at legs minimum | Pelvis | Torso (mm) | Source cart (rack) |
|---|---|---|---|---|---|
| 0.12 (recorded start) | -48.1 | carry walk | > 50 | 14.6 | > 50 |
| 0.30 | -8.3 | carry walk | > 50 | 22.4 | > 50 |
| 0.35 | +11.3 | carry walk | > 50 | 24.6 | > 50 |
| 0.40 | +30.7 | carry walk | > 50 | 26.8 | > 50 |
| 0.45 | +44.4 | turn trim downward | > 50 | 29.1 | > 50 |
| 0.50 | > 50 | | > 50 | 31.3 | > 50 |
Proposal: roll 0.35 rad (smallest tested value with at least 10 mm to legs and pelvis in every phase); 0.40 for more margin.
Other joints unchanged (shoulder pitch 0.36, yaw 0, elbow 1.12, wrist as recorded). Limits of the replay: the walk arm is moved by SONIC
(recorded roll 0.16 in the walk), so a replay with the roll replaced does not show the SONIC response; the pilot is the test for that.
The arm does not come within 50 mm of the source cart at any tested roll, so it cannot brace on the rack.
Centre of mass: the change moves the robot centre of mass by 5.9 mm (x 4.8, y 3.2, z 1.3 mm) at a standing pose of a carry record (robot
mass 34.4 kg).
Where it is set: the left arm is commanded at the start-state posture (`q_hold = START_STATE` in insert_bench.py, the left-arm term of
the composer); no phase sets it, and SONIC does not move the left arm by choice. The option is a constant offset on that term.
Code: trimstack/left_rest.py (helper, default off; offset = target minus start roll, so 0.35 from 0.12 is +0.23 on
--left-offset-joints left_shoulder_roll_joint) and trimstack/test_left_rest.py. The insert_bench hook is NOT added (another agent is
editing that file); the hook is a flag that calls roll_offset() and passes the result to the existing left-offset option.

## Pilots (registered, not run; the coordinator decides)
P1: short trim, first set (recorded revision 2ecfe7f8), the record of the first slot-13 run. Option off: re-run and compare trajectory qpos
bit for bit with the record (reproduction check). Option on, roll 0.35: one run, same seed and settings. Audit both.
P2: long trim (recorded revision 027993d9), the slot-07 record. Same two runs.
P3: carry, the 9312 record (recorded revision d7b5273c). Same two runs.
Each pilot: 2 runs, about 20 to 25 min of compute in total per pilot, one process at a time. Seeds: the recorded ones; no reserved seeds.

## Paired re-measurement (draft, not run; the coordinator decides)
Not a held-out test any more (voting and banks changed since the originals), so the claim is a paired change only: same seeds and settings
as each original batch, run at the original commit with only the left-arm option added.
Commits: short trim first set 2ecfe7f8 (60 runs); heldout_v2 50b2dc12 (60 runs); long trim 027993d9 (47 runs, one per store); carry as
recorded per record. Total 167 option-on runs, about 24.7 h serial (the off arm is the original batch, valid only once the pilot P1
bit-for-bit check passes for that commit).
Statistic: per run, pass (the batch's recorded pass field) with the option off against on; exact McNemar test on the discordant pairs
(pass to fail, fail to pass). Reserved seeds stay untouched for any claim on the improved pipeline.
Review of the helper (reviewer): the composer limit |offset| <= 0.3 rad means targets 0.45 and 0.50 cannot be reached through
--left-offset-joints from the 0.12 start roll (the helper refuses them); 0.35 and 0.40 can. The hook covers the bench from the stand
stage onward only; carry's own left hold is not covered (see trimstack/left_rest.py).
