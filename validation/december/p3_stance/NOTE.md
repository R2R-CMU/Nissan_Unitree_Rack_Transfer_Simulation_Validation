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

## Findings so far

- **S28 (deep crouch 0.6217, full grid 5000/5000): no reachable pair.**
  - At most stances the grasp IK or the approach IK fails: the cradle wrist sits about 0.51 m high, below where the arm and waist reach.
  - Where it does reach, the hand and wrist collide with the robot's own hips (right/left hip roll and yaw links) during the approach or the withdraw.
  - At the shallower 0.6719 crouch (partial grid) there is also nothing.
- **S25 at 0.6217 (partial): 9 ok pairs, all at dx -0.10, the edge of the grid.**
  - Two candidates: part3-wc37-705 (d1 0.25; at dy -0.05, yaw -30 to +30) and part3-wc37-964 (d1 0.30; at dy +0.05 or 0, yaw -30 or -15).
  - Clearances: robot to part 14.5–41.7 mm; open hand to part 6.2–7.7 mm; hand to rack 3.9 mm for 705 and ≥ 45 mm for 964; part to resting box -3.0 mm (at the graze tolerance); part to other boxes 1.9–2.1 mm.
  - Joint margins are at their floors: several arm joints at 0.012 rad and waist pitch at 0.05 rad (+0.47 rad forward lean) on every ok row. For 964 the waist roll is also at its floor and the waist yaw is 0.96–1.54 rad. These are boundary postures.
  - Every ok pair moves the waist on the withdraw, and most also move it on the approach.
- **Both reachable candidates failed the bench (W1):** 705 hold 0/4 and withdraw 1/4; 964 0/8.
- **The bench-passing cradle wc37-2415 (d1 0.25) is not reachable anywhere searched so far.** At some S25/S28 stances its grasp pose solves, but the approach from its pre-grasp 8 cm below does not.
- **Crouch bound:** `crouch_legs` with the feet held converges down to 0.60 m and fails at 0.59 m. The range 0.60–0.6217 is unrated for SONIC and was not searched.
- **No overlap with stroke stances:** the stroke-capable stances near the found ones (NOTES §11) reach only 0.085–0.12 m pulls. A re-stance is needed, with the part left on the shelf at the candidate d1.

## Not checked

- Dynamics, and SONIC balance and tracking at these extreme waist postures.
- The torso move from the dock posture to the grasp posture.
- The closed hand against the part.
- The strokes that bring the part to d1.
- Perception error.
- The NOTES claim "wc37-705 at 1 of 36 S28 stances" was not reproduced (0 of 90 with ik_check over a similar grid; their exact grid is unknown).
