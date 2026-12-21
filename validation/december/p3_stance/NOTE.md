# Part3 off-shelf grasp: stance and posture search (planner only; development; gate pending)

Script: `validation/december/p3_stance/p3_stance_search.py` on branch dev/p3-stance (6fb823c1). That branch was cut from dev/extract-p23 at c4d253c6 and does not include the unpushed 8292af4f. Results: `p3_stance_results_20261220.json`. The `status` field in that file says which grids are complete.

## What was searched

- Inputs: the 25 generated part3 off-shelf candidates at their own pulls (d1 0.21, 0.25, 0.30 and 0.35 m), each at its bench-settled pulled pose. The S28 poses are the S25 settle translated by dz = -0.086 m.
- Stance grid:
  - base dx -0.10 to +0.10 m (negative steps back from the rack);
  - base dy +0.05 to -0.30 m;
  - yaw -30° to +30°;
  - crouch at the two designed dock heights, 0.6719 and 0.6217 m. 0.6217 is the deepest designed stance and the deepest SONIC has stood in stored runs.
- Waist: yaw, roll and pitch are free IK joints, held 0.05 rad inside their limits. The right arm only.
- Checks:
  - reach filter;
  - grasp IK;
  - 8 cm approach from the pre-grasp, then closing the hand;
  - withdraw with the part attached until it is fully out of the slot (a small lift, then -x);
  - `_Arm.ff` at every knot (contact, lateral support, torque);
  - clearances by inside test (parity-signed PartSDF, not motion.PartNear): open hand to part, rest of robot to part ≥ 10 mm, right side to rack, part to rack, and fore-aft COM.

## Findings (complete at the 0.6217 crouch for both slots)

**S28, deep crouch 0.6217 (5000/5000): no reachable pair.**
- At most stances the grasp IK or the approach IK fails, because the cradle wrist sits about 0.51 m high.
- Where the arm does reach, the hand and wrist hit the robot's own hips (hip roll/yaw links) on the approach or the withdraw.
- At 0.6719 (partial, 1402 rows) there is also no reachable pair.

**S25, deep crouch 0.6217 (5000 base rows plus 1000 extension rows at dx -0.15/-0.20): 108 ok pairs, covering 10 of the 25 candidates.**
- The ok pairs are spread over dx -0.15 to +0.10. They are not only at the grid edge.
- Pairs per candidate (W1 bench passes: hold / withdraw, out of 4 each):

| candidate | d1 (m) | ok pairs | W1 bench |
|---|---|---|---|
| wc37-705 | 0.25 | 51 | 0/4, 1/4 |
| wc37-2256 | 0.25 | 18 | 0/4, 0/4 |
| wc37-1946 | 0.30 | 9 | 0/4, 0/4 |
| wc37-2472 | 0.35 | 8 | 1/4, 1/4 |
| wc37-3642 | 0.21 | 6 | 0/4, 0/4 |
| wc37-1252 | 0.35 | 5 | 0/4, 1/4 |
| wc37-964 | 0.30 | 5 | 0/4, 0/4 |
| wc37-1462 | 0.30 | 3 | 0/4, 0/4 |
| wc37-1511 | 0.30 | 2 | 0/4, 0/4 |
| wc37-3129 | 0.25 | 1 | 0/4, 1/4 |

- **Comfortable posture for wc37-705.** At (dx +0.10, dy 0, yaw 0) the waist is yaw 0.05, roll 0.36, pitch 0.16 rad, and the waist does not move on the approach or the withdraw.
  - The smallest joint margin is 0.16 rad.
  - Clearances: robot to part 16.5 mm, open hand to part 7.7 mm, hand to rack 4.0 mm.
- **Postures across all ok rows.**
  - Waist yaw ranges from -0.82 to 1.98 rad.
  - In 52 of the 108 rows, waist pitch is at its floor (+0.47 rad).
  - 66 rows move the waist on the approach and 65 on the withdraw.
- **Clearances on every ok row.**
  - Part to resting rack is -2.9 to -3.0 mm, which sits at the graze tolerance.
  - Part to the other rack boxes is at least 1.5 mm.
- **wc37-2472 (d1 0.35) is the only reachable candidate with any bench hold pass (1/4).**
  - Its best row is at (+0.05, +0.05, -30).
  - The open hand passes the part at only 1.0 mm, and the smallest joint margin is 0.028 rad.
- **wc37-2415, the bench-passing cradle (3/4 hold, 3/4 withdraw), is unreachable in every one of its 267 S25 rows and at S28.**
  - In 191 of the 267 rows the grasp pose itself solves.
  - In all 191, the approach from the pre-grasp 8 cm below fails: in 57 the arm or hand touches the row-6 shelf, in 35 the hand or wrist hits the robot's hips, and in 63 the IK does not converge.
  - So the blocker is the candidate's approach direction, not the reach to the grasp pose.

**Crouch bound.** `crouch_legs` with the feet held converges at 0.60 m and fails at 0.59 m.

**No overlap with stroke stances.** The stroke-capable part3 stances in NOTES §11 reach 0.35 m only from (-0.05, +0.15, +15) at the S25 crouch. The grasps here need the 0.6217 crouch, and at dy +0.15 they were not searched. A re-stance and a crouch change are needed between the last stroke and the grasp, with the part left on the shelf at the candidate d1.

**Next candidate to try.** wc37-2415 with a different pre-grasp/approach, one that clears the row-6 shelf and the hips: a shorter approach, or one tilted toward -x. Second choice: wc37-2472, but its bench hold is only 1/4 and its open-hand clearance is about 1 mm.

## Open items

- **The 0.60–0.6217 m crouch band is unrated for SONIC and has not been searched.**
  - `crouch_legs` with the feet held converges there, but no SONIC stance has been rated or used in that band.
  - So the search is not exhausted until that band is rated and searched (or ruled out).
- The S25 grid at the 0.6719 crouch is partial, and so is the S28 grid at 0.6719.
- Lateral offsets dy beyond +0.05 were not searched (the stroke stance is at +0.15).
- Dynamics: SONIC balance at these postures, and the crouch change from 0.6719 to 0.6217 while the part rests on the shelf.

## Not checked

- Dynamics, and SONIC balance and tracking at these extreme waist postures.
- The torso move from the dock posture to the grasp posture.
- The closed hand against the part.
- The strokes that bring the part to d1.
- Perception error.
- The NOTES claim "wc37-705 at 1 of 36 S28-posture stances" was not reproduced with the planner's arm-only ik_check (0 of 90; their grid is unknown). With the waist free, this search finds wc37-705 at 51 S25 stances at the S28 crouch depth, which agrees with it qualitatively.
