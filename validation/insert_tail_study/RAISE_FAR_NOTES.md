# Raise with a still waist, far stance (x -0.54, y 0, yaw 20 deg)

Status: kinematic and quasi-static only. No physics run. Route file and checks are unreviewed by the caller's rules until the
reviewer result is recorded below. Scripts and route files are in the scratch folder for this job, not in the repository.

## 1. Setup

- Waist held at yaw 0, roll 0, pitch 0.005 for the whole motion (no waist motion). The carry waist is about (-0.0007, 0.0029,
  -0.0006), so the start has a 5.6 mrad pitch offset to the carry value.
- Arm chain: knots 10 to 46 from the far-stance arm solutions (frozen waist, wrist lift schedule as in the arc script).
- Rules per sample: right arm to torso, pelvis, legs and left arm at least 5 mm; joint margin 0.03 rad; wrist yaw margin 0.2 rad;
  robot to rack at least 30 mm; hand and wrist to rack at least 5 mm; part to rack above 0; singular value at least 0.045;
  neighbouring samples at most 0.005 rad apart.

## 2. Straight line and intermediate posture

- Straight joint line from the carry arm to the knot-10 node (node 78 of the far-stance file): all rules pass except part to
  rack. Part to rack goes to -2.2 to -3.4 mm between s 0.604 and 0.615 of the line (blocking pair: part and rack; arm to torso
  stays at 7.5 mm there).
- Intermediate posture (one, found by random search around the joint midpoint, both segments dense-checked): arm
  [1.1342, -0.4080, -1.5116, -0.1915, -0.7672, -0.4551, -0.6361] rad. Part to rack at least 15.6 mm on both segments.

## 3. Route

- Stop version (one stop per knot, quintic segments at 0.9 rad/s peak): 22.81 s. Kept as a scratch file.
- Smooth version (final, one motion): 11.497 s, no stops except start and end. Via point at 2.15 s, knot 10 at 4.21 s, knot 46 at
  11.50 s. Speed at most 0.632 rad/s; second-difference acceleration at most 1.32 rad/s^2 at dt 0.005 s. Path geometry: the
  checked polyline with 0.05 rad joint-space corner blends. A full cubic spline through the same waypoints failed the arm to torso
  rule (-1.6 mm at 3.23 s) and was dropped.
- Dense check of all 2301 samples of the smooth route: every rule passes. Actual minima: arm to torso and other bodies 5.49 mm
  (binding, knot 10 at 4.16 s, shoulder roll link to torso; 0.49 mm above the rule); joint margin 0.19 rad; wrist yaw margin 0.69
  rad; singular value 0.0612; part to rack 15.6 mm (min at knot 10, 3.34 s); hand/wrist and robot to rack at or above the 60 mm
  read cap (capped, lower bound).
- Binding joint (old stop route, same rule and knot): shoulder roll, -0.70 mm per degree. Sensitivity on the smooth route is not
  recomputed (estimate: about 0.7 degree to use up the 0.49 mm reserve).

## 4. Grip moment (gravity about the grip, same definition as the earlier study)

- Control: carry posture 0.1395 N m (reproduced).
- Stop route and smooth route: 0.2547 N m at every knot 10 to 46 (1.83 times carry). Raise maximum: 0.2572 N m at 1.21 s (smooth
  route; 1.84 times carry; stop route 0.2572 at 3.21 s).
- Task 2b (ranking of the grasp library by moment at insertion) is not done. Notes search: candidate 66784-c80 is recorded as failing
  the retention screen (validation/december/retention/FINDINGS.md:109); 66784-c42 is pooled with c80 in STUDY_PLAN.md:101; the other
  candidates have no per-candidate extraction result in the notes. The library flags bench_full for three candidates conflict with
  FINDINGS.md:109 for 66784-c80 and are not reconciled. The near-centre-of-mass regrasp study is labelled inconclusive
  (retention/FINDINGS.md:58): the bench failed its own positive controls.

## 5. Sway (base offsets, arm not compensated; part to rack in mm, minimum per section, smooth route, every 6th sample)

Sections: raise = before knot-10 arrival (4.214 s); mouth = knots 10 to 16; inside = knots 17 to 46.

| offset | raise | mouth | inside |
|---|---|---|---|
| nominal | 15.9 | 16.5 | 16.8 |
| x -30 / -20 / -10 mm | 37.0 / 29.4 / 22.9 | 16.5 | 16.8 |
| x +10 / +20 / +30 mm | 6.0 / -2.2 / -11.6 | 15.1 | 16.8 |
| y -30 / -20 / -10 mm | -3.8 / 1.2 / 9.4 | -11.8 / -3.6 / 6.5 | -12.4 / -3.2 / 6.8 |
| y +10 / +20 / +30 mm | 15.9 / 15.9 / 8.9 | 17.1 / 17.1 / 7.1 | 26.2 / 16.2 / 6.2 |
| yaw -5 / -2 deg | 25.0 / 10.1 | -16.5 / -3.6 | -24.7 / -11.7 |
| yaw +2 / +5 deg | 3.7 / -11.5 | 15.2 / -12.0 | 8.5 / -24.0 |

x and y rows are from the corrected run (a units error in the first run was fixed; its rows are not used).

Combined (x +-20 mm, y +-10 mm, yaw +-3 deg; eight corners), part to rack, raise / mouth / inside: the worst corner is
x +20, y -10, yaw +3 (-13.2 / 15.1 / 4.5) and x +20, y +10, yaw +3 (-13.2 / -2.3 / -14.8). Negative values are part|rack penetration.

Nominal base y scan (y0 0 to 20 mm; heading 20 deg +-3; y error +-10 and +-20 mm; worst case, raise / mouth / inside):
y0 0: -8.6 / -16.5 / -24.9; y0 5: -10.3 / -16.6 / -24.9; y0 10: -10.7 / -18.6 / -26.3; y0 15: -15.7 / -20.7 / -29.0;
y0 20: -17.2 / -23.8 / -29.0. No y0 gives non-negative room; y0 0 is the least negative.

## 6. Open points

- Task 2b (grasp library ranking) not done; see section 4.
- The raise touches the rack at x +20 (-2.2 mm); moving the raise further back or changing the approach was not tested.
- Reviewer result: two blocking findings on the first version (x/y sway units, which are fixed; acceleration in the first time
  law, which is fixed by exact constant-acceleration sampling). The reviewer's remaining minor points are recorded above
  (reserve vs minimum wording, the hard-coded section time).
- Not done: RRT (not needed, the intermediate posture passed); balance under dynamics; slip; the carry waist offset (5.6 mrad)
  is not modelled as a motion.
