# Pillar cover, part 3: public copy of sections 56.43 to 56.45

Public copy: local folder and store names replaced by run names. Content identical to PART3_NOTES.md sections 56.43 to 56.45.

## 56.43 Per-finger closing versus common closing, same wrists (offline, unreviewed beyond one review round)

Script: scripts/part3_regrip_closing.py (sample, halfstep, limit_sample modes). Overlap limit 2.6 mm. Pairs W, T, N only (B, E, H not used).
Each sample: a pair, a placement (roll, tilt), IK at the placed wrist (t=0), then up to six pre-drawn wrist jitters (+-3 mm, +-3 deg).
Both methods are tried on every wrist of the sample:
- common: all digits move on one fraction f (closure, 100 steps);
- per-finger: each digit closes alone in 0.01 steps and stops at its own first contact (torque-limit analogue).
A success needs closure (every digit of the pattern touching, overlap <= 2.6 mm) and clearance (wrist front >= 10 mm, rack >= 5 mm, no rack or
neighbour contact). Revision 1 accepted a per-finger hand with a digit that never touched; fixed in revision 2 (counts below are from revision 2 data,
with the fix applied to the stored records by the same rule).

Counts (1000 samples per pull, seeds 21, 22, 23; orig = placed wrist only; retry = any of the 7 wrists):

| Pull | IK | Pattern | common orig / retry | per-finger orig / retry |
|---|---|---|---|---|
| 0.22 | 793 | TI  | 0 / 5 | 0 / 5 |
| 0.22 | 793 | TIM | 0 / 0 | 0 / 2 |
| 0.26 | 547 | TI  | 0 / 5 | 0 / 5 |
| 0.26 | 547 | TIM | 0 / 0 | 0 / 0 |
| 0.30 | 617 | TI  | 0 / 7 | 0 / 8 |
| 0.30 | 617 | TIM | 0 / 0 | 0 / 0 |

Before the fix the per-finger TIM retry counts were 5, 5, 7; after it they are 2, 0, 0. Common closure is unchanged (it already requires every digit).
Family: at 0.22 m the closings are W or T; at 0.26 and 0.30 m the pairs are all N (near-COM band).
Most attempts (about 99.8%) are refused as "contact in open posture" for both methods at the placed pose; the wrist link is often the deepest body.
So the per-finger closing does not fix the open-pose overlap, and retries (wrist moves of a few mm and degrees) are what produce the closings.

Lambda >= 1 with clearance (outer bound, coupled cone), all closings at 2.6 mm:
- 0.22 m: W TIM (site 3936, per-finger, t=2) 2.49; T TI (site 4275, common, t=2) 1.09; T TIM (site 4275, per-finger, t=2) 1.16; T TIM (site 4275, per-finger, t=5) 1.02.
- 0.30 m: N TI (site 3976, common, t=6) 1.06.
- 0.26 m: none.

Half-step check (closing steps 0.005 from the stop posture, continuing while the overlap stays <= 2.6 mm; "run" = steps with lambda >= 1 and clear):
- 3936 W TIM: 3 steps, lambda >= 2.49 throughout; finger-body travel 1.76 mm (middle) at most. Max overlap reached 2.25 mm.
- 4275 T TI common: 12 steps, lambda >= 1.08; travel 0.58 mm (thumb), 0.42 mm (index) on fixed body points.
- 4275 T TIM per-finger t=2: 2 steps; travel 0.99 mm (middle), 0.05 (thumb), 0.04 (index).
- 4275 T TIM per-finger t=5: 3 steps; travel 1.98 mm (middle), 0.11 (thumb), 0.08 (index).
- 3976 N TI common: 46 steps, lambda >= 1.016; travel 2.58 mm (thumb), 2.36 mm (index) on fixed body points.
Rule ambiguity: the coordinator's "at least 0.5 mm of closing" is read here as the largest body-fixed displacement of any digit (above: all pass).
If it means every digit must move 0.5 mm, only 3976 (N TI common) passes. Lambda is reported as a static LP value; the candidates are not grips.

Limit sensitivities (one hand each; lambda base, friction x2, joint limits x2, lever zero):
- 3936 W TIM t=2: 2.49, 3.52, 4.97, 2.13. Joint limits x2 gives exactly x2, so the joint torque limit is the active term; friction x2 gives x1.42.
- 4320 T TIM 0.23 m (from 56.42): 0.82, 1.55, 1.63, 8.8 (lever zero). Friction and joint limits both bind.
- Lever zero is not an upper bound: lambda with the load at the contact mean (s=0) is lower than at the COM (s=1) for 3936 (2.13 vs 2.49). Not used in any count.
Interpretation of the lever-zero case is open; do not read "the lever costs X" from it.

Answer to the coordinator's four items, status:
1. Overlap limit stays 2.6 mm. All values in this section are at or below 2.6 mm.
2. Per-finger closing: counts above (same wrists, same samples). It adds TIM closings that common closure does not get on the same wrists, but few (2, 0, 0).
3. Half-step repeat: done for all candidates at or above 1.0 (5 traces). Whether they pass depends on the travel rule above.
4. Limiting quantity for the best W TIM hand: joint torque limit (doubling it doubles lambda). Friction contributes too. The lever arm (0.07 m) is not shown to bind. Nearer-COM grips at 0.26 to 0.30 m gave lambda <= 1.06 with few closings, so no search at 0.26 to 0.30 m is justified yet.

Not done: arm and wrist reaction, self-collision, transit; full retry denominator (per sample only 1 IK at t=0 is checked, the 6 jitters are drawn regardless).
Provenance: samp files carry the closing script hash from before revision 2's never-touch fix; the counts above are recomputed from those files with the fix's rule. Re-running the sample with the fixed script is the cleanest check and is not done.

## 56.44 Robustness, open-pose approach and arm checks for the four candidates (offline, unreviewed)

Decision recorded (coordinator, 2026-12-24): "the hand closes" means every digit that carries load must move at least 0.5 mm under its
closing torque, with the overlap never above 2.6 mm; digits without load do not matter. Implemented in scripts/part3_hold_robust.py:
each load-carrying digit closes alone from its stop (0.005 steps) and its first contact point (body frame) must travel 0.5 mm while
the overlap stays at or below 2.6 mm. Digits not in contact at the stop are not tested.

Scripts (new, unreviewed): part3_hold_robust.py (robust and nominal), part3_hold_approach.py, part3_hold_arm.py,
part3_hold_arm_rows.py. Outputs are in the run scratch folder (not committed).

### Step 1, robustness (200 placements, +-3 mm per axis, +-3 deg per axis, around each candidate's wrist)
Columns: closes within 2.6 mm and clear and load rule met; of those, lambda > 1.0 / lambda > 1.5.
- 3936 W TIM 0.22 m (per-finger): 10 / 8 / 5 (median lambda 1.87, max 2.36).
- 4275 T TI 0.22 m (common): 33 / 7 / 0 (median 0.84, max 1.47).
- 4275 T TIM 0.22 m (per-finger, t=2): 101 / 26 / 0 (median 0.68, max 1.43).
- 3976 N TI 0.30 m (common): 19 / 1 / 0 (max 1.06).
So 3936 is not a single-sample result: 5 of 200 placements keep lambda above 1.5. The others do not reach 1.5 at all.

### Step 2, open-pose approach for 3936
- The open hand at the candidate's own grip wrist is clear (no part contact, front margin 11.2 mm, rack 10.3 mm).
- 200 straight-line approach directions, standoffs 80, 70, ..., 10 mm: 17 directions are clear at every standoff. So an approach exists;
  the open pose is not the blocker for this candidate.
- The 99.8 percent open-pose refusals in the earlier counts are for sampled placements, not for this candidate's grip wrist.
- Labels in the JSON: the key names "clear to 20 mm" in the first run were wrong (the criterion is 80 to 10 mm); the script was relabelled after the run.
  The count (17) is for the 80-to-10 mm criterion.

### Step 3, arm (inverse kinematics with 0.05 rad margin, self-collision, torque)
- The solver's joint margin is set by a module constant of 0.03 rad. The nominal 3936 solution sits at 0.03 rad on right_wrist_yaw_joint (the clamp).
- With the solver margin at 0.05 rad: the nominal 3936 placement does NOT close (fails). The five robust passes, re-solved at 0.05 rad,
  give three that close, clear and have lambda 1.87, 1.87 and 2.37 (margin satisfied); two no longer close.
- Self-collision at the nominal grip: no robot-robot contact (n = 0).
- Torque: the static estimate for a 4.5 N load at the wrist gives waist roll 1.25 N m and waist pitch 1.01 N m. This check cannot be judged:
  the model's arm and waist actuators have a force range of 0 to 0 (no limit in the file), so no limit is available to compare against.
- Clearance to the rack along the 0.22 m pull: only the clearance at the grip (rack distance 5 mm rule) was checked, not along the path.

### Step 4 (hold test)
Not run. The condition (steps 1 to 3 positive) is not met for the nominal 3936 grip: its arm margin fails at 0.05 rad, and the torque
check is indeterminate. Three of the robust placements do meet the margin, closure and lambda criteria, and could be registered as
alternative candidates with a prediction for the hold test, if the coordinator confirms.

### Status
No claim of a grip. The candidates are static LP results on hand-only contacts. The fresh reviewer for the final fix was not run because step 4 was not reached; these scripts are unreviewed.

## 56.45 Hold-test status, neighbourhood share, pull clearance, and corrections to 56.44 (offline, unreviewed beyond the chain review)

Chain review (Opus reviewer, read-only): no blocking code bug in closure, load rule, lambda (outer bound, LP 'ok'), clearance or joint-margin override.
Corrections to 56.44 from that review:
- At the solver margin 0.05 rad the full rule passes 4 of 200 placements (rows 16, 57, 61, 196), not 3. The row 43 and 79 passes at 0.03 do not close at 0.05.
- Lambda of the three rows (16, 57, 196) is 1.93, 1.87, 2.37 (56.44 wrote 1.87 for the first). The median lambda for 3936 in step 1 was misquoted (true median 1.66).
- "Open hand at the grip wrist is clear" holds at the 0.03 solver margin only by 0.0095 mm (open index gap); at 0.05 the open index overlaps by 0.08 mm and the grip is refused in the open posture. The open-pose clearance of the candidate is therefore at the IK tolerance (0.18 mm) and not robust.
- Solver margin check in part3_hold_arm_rows.py always reads 5 of 5 (the clip is at the margin); its margin_ok flag is not a test.

Hold test (step 2 of the coordinator's request): NOT RUN. The existing hold script (S15 fixture run, hold_path.py) is built on the fixture of a part S15
snapshot and a route file (cand2 route, pelvis snapshot pose); no S25 snapshot of these grips exists. Using it would need a new S25 fixture
(robot state, finger servo targets, part snapshot) that has not been validated. No prediction was registered. Decision needed: build that fixture, or stop at the offline checks.

Neighbourhood share (step 3): 15 centres (the three placements 16, 57, 196 and four jittered neighbours each, +-2 mm, +-2 deg), 200 variations per centre
(+-3 mm, +-3 deg per axis), solver margin 0.05 rad, criteria: closure <= 2.6 mm, clear, load rule, lambda > 1.5.
- Best share 2.0 percent (centre p196_n3, 4 of 200). Placements themselves: 0.5 percent (16), 0.5 percent (57), 0.5 percent (196).
- The target (above 30 percent) is NOT met. Median lambda of closing hands at the centres is about 0.9 to 1.2, so lambda 1.5 is rarely reached at this spread.
- Finer spread (reviewer, +-0.5 mm, +-0.5 deg, 100 draws, margin 0.05): pass share 30 percent (16), 30 (57), 16 (61), 40 (196). The share falls
  steeply with the spread: at the 3 mm placement error that matters for perception the share is 0.5 to 2 percent.

Pull clearance and arm end (step 4; scripts part3_hold_pull.py): the hand moves rigidly with the part over 0.22 m past the grip (pull 0.22 to 0.44 m).
- Part-to-rack minimum distance: about 0 mm (the part rests on the support, which ends at 0.358 m) for pulls 0.22 to 0.352 m; 1.5 mm at 0.374 m;
  3.8 mm at 0.396 m; 6.5 mm at 0.418 m; 9.3 mm at 0.44 m (nominal and the three placements the same to 0.01 mm).
- Arm at its end: right_wrist_yaw_joint sits on its 0.05 rad margin at every step of the pull. The IK is saturated there (the wrist yaw
  has no spare range along this path). Other arm and waist joints keep at least 0.5 rad margin.
- Hand-to-rack clearance along the path was not computed (only part-to-rack); the reviewer noted leg posture (knees and feet below the floor in the
  evaluated posture) makes leg clearance not meaningful.
