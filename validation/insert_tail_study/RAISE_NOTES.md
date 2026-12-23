# RAISE_NOTES: raise move from the carry posture to route E4 row 0 (branch dev/raise-move)

Scope: offline, kinematic and quasi-static only. No simulation was stepped; mj_kinematics, mj_forward (contacts for the
grip point), mj_geomDistance and mj_comPos were used. Gate: no pass is claimed. Numbers marked "unreviewed" were not yet
checked by the reviewer when written.

## 0. Inputs and endpoint checks

- Carry posture (start): row 488 of the recorded walk ctl-s9312-off (phase "Carry posture", t 19.52 s). Its arm
  differences to route row 0 are +1.102, +0.448, -0.498, -0.212, -1.739, +0.434, -1.583 rad and waist yaw and roll -0.199 and
  -0.203, which reproduces the stated difference vector. The walk's pelvis at row 488 is at x -0.530, y 0.988, yaw 0.02 deg
  (near the source cart bounds). The destination arrival (about row 1500, x -0.49, y 0.11, yaw 3 deg) was still moving at the last rows, so
  the arm and waist of row 488 are used (the arm at the last carry-walk row differs from row 488 by at most 0.007 rad).
- Row 0 of route_E4_timed_v3.npz: arm (2.15042, -0.10279, -0.97671, -0.35581, -1.74422, 0.41176, -1.58194), waist yaw -0.20,
  roll -0.20, pitch -0.08 (fixed by the route, not in its array). Right wrist yaw joint: row 0 margin to the limit 0.0325 rad.
- Waist pitch conflict: the carry posture has pitch -0.0006, row 0 has -0.08. The brief says "pitch fixed", so the plan
  ramps pitch first (quintic, 1.49 s, 0.1 rad/s limit) and then holds it. Main must decide if the bench (which fixes -0.08)
  takes this ramp.
- Fingers: the recorded carry fingers differ from the route's fixed grip by up to 0.04 rad (index 0 joint 0.109 against
  0.133, etc.). All states here use the route's fixed grip (GRIP_QPOS).
- Frame: rack plane is x = 0 (the target cart's collision centres start at x = 0.017 m; mouth_x = 0 in the planner).
  Robot at x = -range, y = 0, z = 0.78, yaw = heading.
- Model: TRIM_ROOT/g1_free.xml (the engine stocked scene). The recorded walk scene gives identical clearances at the carry
  posture (7.51 mm rsh|torso, 143.49 mm part|rack, 149.61 mm elbow|torso). The model has no head body; no head check.

## 1. Checker (raise_core.py, verify_checker.py)

Classes (every collision geom has one class; 4202 collision geoms, 81 visual geoms not checked, 0 unclassified). Collision
geom counts: part (part_S15) 146, hand 10, wrist 2, wristyaw 2, elbow 1, rsh 3 (right arm links), larm (left arm) 15, torso
(pelvis, waist, torso) 4, leg (hips, knees, ankles) 18, rack (target_cart and source_cart) 168, floor 1, other (other parts
part_S01..S30 and the rest, not checked) 3832.

Thresholds written before the results (metres): arm, hand and part to rack 0.030; body (torso, leg) to rack 0.030;
arm and hand to torso, leg, left arm 0.010; part to torso, leg, left arm 0.015; part to right shoulder, elbow, wrist 0.010.
In-hand pairs (hand to part, wrist yaw to part) are not checked.

Verification (verify_checker.py, output in scratch):
- Planted overlaps, all detected with negative minimum on the right class pair: part|torso -62.9 mm, part|leg -50.8 mm,
  hand|torso -82.9 mm, arm|left arm -60.0 mm, part|rack -21.8 mm, hand|rack -29.5 mm.
- Agreement against a brute-force minimum over all geom pairs of the two classes (no prefilter), at the carry posture and
  at a planted state (torso geom moved to a 15 mm crossing of a part geom): worst difference 0.0 mm for every class pair,
  compared up to threshold + 20 mm (the checker reports values above that cap).
- A first positive-control design (bisection on one geom pair) was dropped: mj_geomDistance is not monotonic along the
  line, and the class minimum is set by other pairs. Replaced by the brute-force agreement above.

## 2. Step 1: clearance by range (step1_sweep.py; scratch JSON)

Ranges 0.40 to 1.20 m, 0.1 m steps, base yaw 0. Start (carry), raise (straight joint line, 0.01 rad per sample) and row 0
were checked; the step-in from the range to x -0.40 with yaw 0 to 20 deg, arm at row 0.

- Rack pairs: no rack pair is below 30 mm at any range 0.40 to 1.20 for the start, the raise or row 0. Minimum part|rack
  is 143.5 mm (start), 137.4 mm (row 0), 122.0 mm (raise, straight line). The clearance grows with range, so the smallest
  range is 0.40 m (the first in the sweep). Rack clearance is NOT the limiting constraint in this range.
- Step-in (row 0 posture, x -0.40 to base): part|rack falls with yaw: 43.9 mm at yaw 20 deg (x -0.40), 137 mm at yaw 0.
- Base sensitivity at the final stance (row 0 posture, yaw 20): part|rack 43.9 mm nominal; x shift toward the rack by 10 mm
  gives 34.3 mm; by 20 mm gives 24.8 mm (30 mm limit reached at about 14 mm of toward-rack error). Yaw plus or minus 2 deg
  changes it by about 7.5 mm. The bench's pre-raise base error (39bk: x -32 mm, y +8 mm, yaw +1.3 deg) would violate
  the 30 mm rule at the final stance if it is not measured out first.

## 3. Endpoint finding (blocks the 10 mm body rule)

- Shoulder pitch link to torso: 7.51 mm at the carry posture (start). The right shoulder roll link to torso is 5.22 mm at
  row 0. Both are below the 10 mm rule (brief item 2) at the endpoints. They do not depend on range. The planner cannot
  fix an endpoint; the plan keeps this pair at or above its endpoint values (minimum 5.22 mm at row 0).
- The route E4 was checked with arm-to-body thresholds of 5 mm (tree_planner, TH table). Under the 10 mm rule the
  entry route row 0 fails. Main decision needed.

## 4. Raise alternatives (plan_raise.py; dt 0.01 s; limits as brief)

All joints move with quintic profiles (zero velocity and acceleration at both ends). Pitch ramp first (quintic, 1.49 s).
Alternatives (base x -0.40, yaw 0; from carry to row 0; the moment is about the measured grip, see section 5):

| alt | T (s) | max arm vel (rad/s) | max arm acc (rad/s^2) | min part\|rack (mm) | peak moment (N m) | peak / carry | peak - row0 static (N m) | max dir rate (deg/s) | hull margin min (mm) | notes |
|---|---|---|---|---|---|---|---|---|---|---|
| sync (all joints, 1x limit) | 5.29 | 0.857 | 0.69 | 122.0 | 0.2633 | 1.89 | +0.009 | 119.6 | 53.3 | joint margin 0.0325 |
| sync_slow (all joints, 2x) | 9.09 | 0.428 | 0.17 | 122.0 | 0.2585 | 1.85 | +0.004 | 51.7 | 53.3 | chosen |
| wrist_first (wrist, then lift) | 8.55 | 1.000 | 0.94 | 13.1 (FAIL, part vs target_divider_D01 at 3.85 s) | 0.2598 | 1.86 | +0.005 | 76.2 | 55.1 | rejected |
| lift_first (lift, then wrist) | 8.55 | 1.000 | 0.94 | 122.0 | 0.2702 | 1.94 | +0.016 | 111.2 | 51.1 | |

The planned route is the sync_slow row (route file: scratch, route_raise_sync_slow.npz, 910 rows at 0.01 s, E4-style keys
plus a pitch array and explicit column names). Rate checks on the file: arm velocity 0.43 rad/s, acceleration 0.17 rad/s^2,
waist 0.05 rad/s, pitch 0.10 rad/s (at the limit), step 0.0043 rad, both ends at zero velocity. The file matches the planner
run exactly (max difference 0.0 rad).

No RRT was needed: the straight joint line is clear of every checked pair except the endpoint body pair in section 3.
The old raise segment (insert_plan.py, step-servo worktree, lines 716 to 752, "raise trim") is an insertion stage: it
pitches the wrist about world y and then translates along the IK track with the insertion hold and the mouth as the goal.
It is not a free-space joint path, it reads the insertion planner's rack model and hold posture, and 39bk records a 61 mm
y and 11.6 deg yaw drift during that raise. Verdict: not reused; the joint-line raise above was written from scratch.

## 5. Grip moment about the grip (raise_eval.py)

- Grip point: mean of 11 part-to-hand contact points at the carry posture (mj_forward), in the wrist frame
  (0.151, 0.040, 0.015) m. The COM-to-grip vector at carry is horizontal 105 mm (not 80 mm as in the brief), giving a
  gravity moment of 0.1395 N m (carry reference used for all ratios). The brief's 0.106 N m assumed 80 mm.
- Moment = (c - g) x m(g - a) - I alpha (gravity, inertia from finite differences at 0.01 s), expressed in the hand frame.
- Static moment at row 0 = 0.2547 N m, which is 1.83 times the carry value. Therefore "the moment does not grow above its
  carry value" cannot be met at row 0 itself. The best achievable is an overshoot above the row-0 static value: sync_slow
  gives +0.004 N m (1.5%), sync +0.009 N m, lift_first +0.016 N m.
- Direction rate: sync_slow 51.7 deg/s (max), sync 119.6 deg/s, lift_first 111.2 deg/s, wrist_first 76.2 deg/s.

## 6. Balance (quasi-static)

- Whole-body CoM including the carried part; support polygon from the sole points of both feet (convex hull, 6 points).
- sync_slow: CoM x from 0 to -13.6 mm, y from 0 to +30.8 mm relative to the start. Minimum signed margin to the
  support boundary 53.3 mm (start 66.9 mm).

## 7. Robustness (robust.py; scratch JSON; alt sync_slow)

- Start postures of the four walks (carry rows): ctl-s9312-off and ctl-s9312-on give the same arm (identical results);
  ctl-s9001-on part|rack 124.6 mm; ctl-s7-on 127.4 mm. Peak moment ratio 1.83 to 1.85 (per walk).
- In-hand turn about the grip by plus or minus 13 deg about each hand axis: part|rack minimum 51.8 mm (y -13 deg, worst),
  111.7 mm (x +13), 158.4 mm (y +13), 134.4 mm (z +13), 125.4 mm (z -13), 130.2 mm (x -13). Moment peak ratio per variant
  (relative to that variant's own carry value) 1.46 to 2.69; the variant with z +13 deg shows the largest ratio.
- Every case: joint margin 0.0325 rad, hull margin 53 mm or more, the same endpoint body violation (section 3).

## 8. Not done / caveats

- Kinematic and quasi-static only. No slip, no contact force, no balance under dynamics. Finger contacts are not modelled
  as forces; the grip is assumed rigid, so the in-hand rotation seen in the walks (1.7 to 2.4 deg in 1.5 s) is not
  reproduced here.
- Waist pitch: the plan ramps pitch from the carry value to -0.08 (section 0). The brief said pitch fixed.
- Other parts (part_S01..S30 except the carried one) are not checked; the destination pigeonhole contents are not in this
  model's classes.
- The head is not in the model.
- No review result is quoted here until the reviewer's report is recorded below.

## 9. Review 1 (checker and step-1 sweep): corrections that supersede the text above

Reviewer 1 (independent, read-only) found blocking issues; the corrections are below.

- Cap semantics: the checker evaluates only pairs whose bounding-sphere distance is within threshold + 20 mm. A reported
  value below that cap is the exact minimum. A reported value at or above the cap is only a lower bound (the true minimum
  is at or above the cap). Therefore every "part|rack 143.5 / 137.4 / 122.0 mm", "elbow|torso 90.9", "hand|torso 148.2",
  and the 51.8 mm in-hand case must be read as ">= 50 mm" (part|rack, cap 50 mm) or ">= 50 mm / >= 30 mm" as stated. The
  30 mm pass/fail conclusions hold, because any pair at or above the cap is above 30 mm. Exact values below the cap are:
  part|rack 43.89 mm (step-in, yaw 20 deg, row 0), 13.1 mm (wrist-first, rejected), 7.51 and 5.22 mm (rsh|torso endpoints).
- Added pair: left arm (larm) to destination rack, 30 mm, added after review. Result: every state at or above the cap
  (reported 200 mm); no violation. The sweep was rerun (scratch s1_sweep2.json); the other sweep numbers are unchanged.
- rsh|torso: the brief asks 10 mm; the earlier route planner used 5 mm for body-arm pairs. Both 7.51 mm (start) and 5.22 mm
  (row 0) are below 10 mm and above 5 mm for the start only. Under the 5 mm rule row 0 would still be 0.22 mm above it.
  The first_violation field records only the first sample (always the start); the onset of later violations per pair is
  NOT recorded. This is a known gap in the outputs.
- Verifier: the agreement and planted tests load the same cached model object for both sides of the walk-scene comparison,
  so the "stocked vs walk scene" identity is not an independent cross-check. The planted moves are real (evaluate reads the
  changed geometry). The agreement comparison is capped at threshold + 20 mm on both sides (it compares cap with cap for
  values above the cap), so it only verifies the sub-cap values. No asserts; output is in scratch, not saved in the repo.
- Step-in sampling: 21 samples from x -r to -0.40 and yaw 0 to 20 deg. The minimum 43.89 mm is at the final stance (a
  sample), so it is exact; between-sample values are not bounded. Step 1 is therefore a sampled result.
- Base height: the sweep uses z 0.78; the route E4 base uses z 0.775. Not rerun at 0.775 (open).
- Joint limits are checked for the planned path (section 4), not inside the sweep (JOINT_MARGIN is used only in the planner).
- Arm-arm, floor and hand-to-floor pairs are not checked by the sweep; the planner uses the same class table.
- Left arm to rack: no violation. Pelvis or torso to rack beyond the cap: not measured below the cap.

## 10. Review 2 (planner, function, route): pending

The second reviewer's report on the planner, function and route file was still running when this section was written.
Results in sections 4 to 7 are provisional until that report is recorded here.

## 11. Coordinator items (after review 1): what changed and the numbers

1. Body rule: the project rule for right arm to body is 5 mm at every sample. The arm-to-torso/leg/left-arm threshold is now
   5 mm (was 10 mm; part-to-body stays 15 mm, part-to-rack and arm-to-rack 30 mm, larm-to-rack 30 mm). Path minimum:
   5.22 mm at route row 0, shoulder roll link to torso; no violation along the path. The start is 7.51 mm.
   Reserve at row 0: 0.22 mm. Shoulder budget at row 0 (finite differences, 1e-4 rad): right shoulder roll sensitivity
   -0.676 mm per deg, so 0.33 deg of roll error uses the 0.22 mm reserve (the binding joint). Shoulder pitch: 55 deg of
   error before the same limit (sensitivity -0.004 mm/deg). Shoulder yaw and elbow: no effect on this pair.
2. Waist pitch: the pitch ramp is its own section before the arm moves: quintic from the carry value (-0.00061) to -0.08 at
   at most 0.05 rad/s (about 3.0 s), then 2 s rest with the arm held, then the main move. During insertion pitch stays
   -0.08. The bench can judge the balance effect of the pitch section alone (the first 3 s, arm still).
   Measured in the plan: pitch velocity max 0.05 rad/s.
3. Grip moment along the route: static moment about the grip for the 78 E4 rows (pitch -0.08, fixed grip, base
   independent): 0.2517 to 0.2547 N m, carry 0.1395 N m, ratio 1.80 to 1.83. Direction in the hand frame is constant
   (about (0.10, -0.94, -0.32)); the largest change between consecutive rows is 0.71 deg. So the 1.83 ratio is set by the
   posture of the route (the part orientation in the opening), not by row 0 alone: it holds for the insertion section.
   Prediction (not validated; assumes creep proportional to the grip moment, which I have not checked against
   CREEP_NOTES): creep of 4.3 deg in 10 s and 8.5 deg in 30 s at the carry moment would become about 7.9 deg in 10 s and
   about 15.5 deg in 30 s at 1.83 times the moment, unloaded history. The bench should check this before relying on it.
4. Lever: the bench agent's 80 mm and this plan's 105 mm differ. This plan uses the centroid of the 11 part-to-right-hand
   contacts at the carry posture (mj_forward). The definition is being settled with the bench agent (message sent with the
   route file; no reply recorded here).
5. Rack, with the walk-in and sway (analysis_extra.py; 27-point grid of base x, y +-30 mm and yaw +-5 deg around the stance):
   - Final stance (x -0.40, yaw 20, row 0 posture): minimum part to rack is -10.9 mm (a penetration) at x +30, y +30,
     yaw +5 deg. The nominal 43.9 mm is therefore NOT safe under the stated sway. Walk-in to the final stance is the
     binding case, because every walk-in ends there.
   - Range 0.40, yaw 0, row 0 posture: minimum 80.9 mm (a lower bound, above the 50 mm cap) under the same sway. The raise
     itself is clear at 0.40 with the sway.
   - Smallest range for the raise: 0.40 m (the smallest in the sweep), with the raise at yaw 0. The walk-in to the final
     stance with +-30 mm / +-5 deg sway is NOT clear; the stance tolerance needed is not met by the nominal 43.9 mm.
     This needs base control at the final stance (about 10 mm in x at yaw 20) or a different walk-in plan; not solved here.
- Route file: route_raise_sync_slow.npz, 1259 rows, T 12.58 s (pitch 3.0 s + rest 2.0 s + main 7.61 s); rate checks:
  arm velocity 0.43 rad/s, acceleration 0.17 rad/s^2, waist 0.05 rad/s, pitch 0.05 rad/s, step 0.0043 rad.

## 12. Notes on the reviews

- Review 1 (checker and sweep) is recorded in section 9. Its blocking items are corrected (cap semantics, larm|rack, the
  rsh|torso limit now 5 mm per the project rule).
- Review 2 (planner, function, route) was started on the pre-change code (before the 5 mm rule, the pitch section and
  the route regeneration). Its report is not recorded here; the changes since then are the threshold, pitch timing and
  route-generator text, all rechecked by reruns (rate checks and planner equality, 0.0 rad).

Supersession: where sections 3 to 7 give the 10 mm arm-to-body rule, the 1.49 s pitch ramp at 0.1 rad/s, the 9.09 s duration, or the 122 mm / 7.5 mm figures, section 11 governs (5 mm, 3.0 s ramp + 2 s rest, 12.58 s). Exact checker values below the cap are unchanged.

## 13. Corrections after review 2 (supersede sections 4 to 7 where they differ)

- Inertia: the body-frame rotation was applied twice (ximat already includes body_iquat). Fixed in raise_eval.py. Static
  moments (0.1395 carry, 0.2547 row 0, route E4 0.2517 to 0.2547) are unaffected (no angular acceleration). Peak values move
  in the 4th decimal. The omitted gyroscopic term (omega x I omega) is NOT included; it is small at these rates but not
  quantified here.
- Corrected alternatives (pitch section and 5 mm rule in force; scratch v3 JSON):

| alt | T (s) | peak moment (N m) | peak / carry | peak - row-0 static (N m) | max dir rate (deg/s) | min part\|rack (mm) |
|---|---|---|---|---|---|---|
| sync (1x) | 8.78 | 0.2634 | 1.89 | +0.009 | 121 | >= 50 |
| sync_slow (2x, chosen) | 12.58 | 0.2585 | 1.85 | +0.004 | 52 | >= 50 |
| wrist_first | 12.04 | 0.2611 | 1.87 | +0.006 | 78 | 13.1 (FAIL) |
| lift_first | 12.04 | 0.2700 | 1.94 | +0.015 | 113 | >= 50 |

  The chosen sync_slow still has the lowest peak among the four. Alternatives run at 1x limits (sync, wrist_first,
  lift_first) differ in speed from sync_slow; the reviewer's point that the comparison is not equal-speed is accepted.
  Whether any profile can remove the +0.004 N m above row 0 is not shown: part of the overshoot is static (the posture
  passes through a larger moment arm), so this is only "best of four", not a bound.
- Robustness (robust_v3.json, corrected): all starts and all in-hand turns have no violation of the 5 mm arm-to-body
  rule, peak moment 0.257 to 0.260 N m (absolute), so the spread of ratios in section 7 is a carry-denominator effect.
  Part to rack per case is at or above 50 mm (51.8 mm worst, in-hand turn about y -13 deg; reported values are upper
  bounds, see below).
- Cap semantics, corrected: the checker takes the exact minimum over the candidate pairs (bounding sphere within threshold
  + 20 mm). If that reported value is below the cap it is exact. If it is at or above the cap, the true minimum lies
  between the cap and the reported value (excluded pairs are at least the cap away; the reported value can be larger than
  the true minimum). The 30 mm verdicts hold because the true minimum is at least the cap (50 mm for part|rack).
- Robustness summary keys: only the listed pairs are printed; first_violation records only the first sample. Other
  violating pairs would not be listed; in the corrected run no violation was found for the listed pairs and the full
  clearance_worst dict is in the JSON.
- Pitch: pitch0 equal to pitch1 is guarded (no NaN). The route generator uses the pitch section timing (3.0 s ramp, 2 s rest).
- Hull: the support hull uses the foot contact-sphere centres (radius 5 mm), slightly conservative, not mesh vertices.
  The hull_margin magnitude for points outside the hull is not defined (never triggered).
- Route file: frame_note mentions the walk name only; no absolute paths. True route duration 12.58 s; the final row equals
  route E4 row 0 within 2.4e-8 rad.
- Head: the G1 has a head collision geom on torso_link, so it is checked as torso (not separately).
- Grip point: contacts on the right hand bodies only; the palm geom is on right_wrist_yaw_link and is excluded. Unweighted
  mean. Definition agreed in principle with the bench agent: unweighted centroid of all part-to-right-hand contacts at a
  given posture, with the force-weighted centroid reported beside it. Carry: 105 mm horizontal (unweighted, 11 contacts).
  The bench's 80 mm is a force-weighted balance-run value at about 5 s (different posture); not the same quantity.
- Overshoot caveat (reviewer): separating static and dynamic parts of the saved sync and sync_slow arrays gives a static
  path maximum of about 0.257 N m, above row 0 already. So the posture itself, not only the dynamics, produces a
  moment above row 0 in the middle of the raise. Section 5's "best achievable" is not proven.
- Review 2 status: report received (Opus reviewer, read-only). Findings 1 (inertia), 2 (pitch guard), and the robustness
  summary limits are addressed above. The reviewer's statement that the cap value is an upper bound (not a lower bound)
  is correct and is used here.
