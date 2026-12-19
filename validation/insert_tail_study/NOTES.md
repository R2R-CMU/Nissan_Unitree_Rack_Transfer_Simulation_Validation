# Insertion tail study, part1 / 66784 / D01 (numbers only)

Scope: planner geometry and kinematics; one physics result (release map, from the earlier round) cited for context.
Tools: tools/insert_study/ (source_tail_exposure.py, palm_under_tail.py, tail_regrasp.py, depth_binding.py, release_map.py,
candidate_depth_sweep.py, fingertip_push_reach.py, slide_then_push.py).

## Release map (physics, free part1, settle-study harness, earlier round)
- Trailing end -90 mm: stable, one repeatable tail-down rest (pad -79, lowest -132, elevation 16.6 deg).
- Trailing end -20 mm and above: both pads over the floor (pad >= +5 mm from about -25 mm), resting lean 15-17 deg to -Y, partner 30-33 mm.

## F2 source check (geometry only)
- Source S15 and S13 (part1, roll 90, scene.json placements). Trailing tab tail points: 240 (within 15 mm of the end, CAD x <= -211).
- Free first-hit distances from the tail tab (min over tail points): -x open (no hit); +z 112 mm; -y 32 mm; +y 63 mm; -z 34 mm; +x 803 mm.
- Conclusion: the trailing tab is exposed from -x and from above at the source. The region CAD x <= -211 is graspable from -x or above
  with >= 30 mm free to the sides and below. Not checked: a hand IK for a grasp in that region at the source.

## F2 rule (insertion-aware carry grasp)
- Open fingers must stay at x < 0 (the rack cheeks and shelf start at x = 0). Contact CAD x must satisfy s <= -231 - t_release (mm),
  t_release = trailing end at release. For -20 mm: s <= -211. For -90 mm: s <= -141.
- Library and generator 37-8290 family: most leading contact -131 to -176 mm. None within -211. Approximate, about 15 mm.

## F3 palm under the tail (kinematic; stand-in pose from the release map)
- Palm/wrist under the hanging tail at the tail-down rest: feasible at wrist x -120 mm, z floor -80 to -100 mm, pitch 45 deg (wrist touches the tail 1-5 mm; rack clearance 10-13 mm).
- Wrist x -100 to -20 mm at low z is blocked: the wrist link vs target_cheek1_1 (front face at x = 0), -4 to -30 mm.
- Push path with the palm under the tail at the flat pose: IK holds for wrist x -110 to -40 (rack 6-13 mm); IK fails for wrist x >= -30 mm.
  The palm cannot follow the tail to -20 mm. F3 fails kinematically at the last step.

## F1 tail re-grasp (generator family part1-37-8290: contacts thumb -203, index -176 mm CAD)
- Generator: grasps.generate(root, 'part1', seed=37, count=12000, validate=False) reproduces the family (4 candidates).
- Wrist transform inferred with H from 66784 (as in candidate_depth_sweep).
- Tail-down pose: IK ok; rack clearance 33-40 mm (c42/c80/c120).
- Slide path to the flat pose with the tail at -20 mm: IK ok all the way; hand-rack clearance goes negative in the middle:
  -16.5 mm (c80), -16.1 (c42), -17.6 (c120); binding index_1 link vs target_row1_shelf at tail x -30 mm.
  With the lift completed at -60 mm: -10.6 mm (index_1 vs target_row1_shelf at tail x -65 mm).
- F1 fails kinematically for these grasps. Binding: the index finger under the row-1 shelf.

## Open items
- F2 at the source: no hand IK checked for the -211 region.
- F1: other generator programs (wide 83, tucked 123) and grasps with contacts further -x not run.
- Per-slot torso/base (D02-D06): IK fails at the first step of the shifted stop; not fixed.
