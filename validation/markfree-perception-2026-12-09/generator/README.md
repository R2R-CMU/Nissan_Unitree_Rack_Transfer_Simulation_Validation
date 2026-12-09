# Grasp-library generator (CPU, Dex3 rig): status and limits

Ranking prefilter only. The rig does not reproduce the pipeline's lift outcome, and the hand-made references score 0 here,
so none of the numbers below say that generated entries beat the shipped ones.

## Method
- Candidates (`gen.py`): wrist rotations in a bounded cone around identity (75 orientations) x 3 closing postures
  (block wrap = physics.HAND_ANGLES, flange wrap = FLANGE_FINGERS, pinch = study PINCH_Q + OVERSHOOT, clamped to joint
  limits). Grasp points are random interior points (seed 20261209) whose chord along the closing axis is antipodal
  (both ends within 30 deg of the axis, length 5-140 mm). The entry pick is the grasp_center site (part frame).
- Corridor (`rig.kin_sweep`): open hand along the pipeline path reach_pre -> enter (travel .175, the value the recorded run
  used) -> reach. Reported at 0 mm (strict) and 5 mm penetration tolerance (calibrated on the recorded successes, whose
  rig penetrations reach 4.2 mm).
- Robustness (`trial.Dyn`): close / lift / extract in the rig with the rack and part in the pocket. Perturbations
  (fixed LHS): seat +-10 mm x,y, yaw +-12 deg, pick error +-5 mm per axis. Pass = lifted 20 mm, extracted 250 mm, and
  slip <= 10 mm and rotation <= 10 deg from the grasp reference at 5.5 s. Stage A: 9 trials per survivor (cap 60 per
  posture). Stage B: 27 fresh trials for the top 15 and the hand-made reference.
- Part: the scene's collidable box geoms (friction 1.7/.015/.001, mass from the scene); pads 1.7/.015/.001; finger PD kp=4.2g,
  kd=.052 sqrt(g) (onboard_recovery). Seats: part_01 (back door), part_02 (pillar), part_03 (hatch), top row.

## Results (v2, after the review fixes; `out/*.json`)

| family | candidates | corridor strict / 5 mm | stage A survivors | hand-made ref A / B | top-3 B (generated) |
|---|---|---|---|---|---|
| pillar | 22,114 | 977 / 2,031 | 180 | 0.00 / 0.00 | 1.00, 1.00, 0.74 |
| back door | 18,985 | 576 / 1,323 | 180 | 0.00 / 0.00 | 0.96, 0.81, 0.67 |
| hatch | 18,031 | 500 / 1,212 | 180 | 0.00 / 0.00 | 0.89, 0.89, 0.78 |

Top entries (part frame; pick = site, wrist diagonal): pillar pinch L 33 mm at (1, -6, 12) mm; back door block_wrap
L 61 mm at (21, 10, 21) mm; hatch pinch L 40 mm at (5, 3, 28) mm.

Runtime: about 210 s per family on 30 workers (shared machine), ~3.5 min each.

## What the references show
- The hand-made entries score 0 even with no perturbation: in-hand rotation 22-53 deg during extraction. The recorded run
  extracted 5/5 back door, 4/5 pillar, 5/5 hatch. So the rig is harsher than the pipeline at the lift.
- Hand-made grasps fail the strict corridor (crossmember contact of the wrist camera case at the enter height); the
  recorded run touches the same crossmember at about 0 mm.

## Known gaps (from the review, not all fixed)
- Fixed in v2: the lift branch was dead code (hand jumped 41 mm); chord + end off by one; pinch target outside the joint
  limit (clamped now).
- Not fixed: the face normal test is coarse on rotated faces (back door, hatch bow segments); slip is measured at the
  part origin; only enter travel .175 is checked (the pipeline may leave enter up to .215); the seat is used once per
  family (no seat extremes); arm reach/IK is not checked; the contact tolerance for the full corridor is tuned.
- Frames: recorded close-phase grasp sites differ from the commanded pick by ~10-15 mm (x) and ~12 mm (z) for the block
  families (`measured_grasps.json`); unresolved whether perception bias or arm tracking.

## Needed next
1. Make the rig reproduce the recorded outcomes (references should score close to 4/5, 5/5, 5/5 extraction) before any
   ranking is trusted; the lift/friction mismatch is the first suspect.
2. Validate the top entries by single-part lane runs in the pipeline (the real arbiter).
