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
