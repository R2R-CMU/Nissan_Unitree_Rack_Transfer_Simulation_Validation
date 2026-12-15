# Positive control for the planted pull reach (S13 short trim vs S01–S12 long trim)

Simulation only. Kinematic checks of the right arm. No dynamics, no part contact, no robot command. Data: `REACH_POSITIVE_CONTROL.json`. This revision corrects the first commit on this file.

## Question
`REACH_PULL_KINEMATIC.md` reports the long trim (part2) pullable only 0.11–0.12 m from the recorded docked stance. The controller withdrew the short trim (part1) about 0.51 m at S13 with planted feet. Is the reach script wrong, or is the long-trim limit real?

## Positive control: the script on the S13 short-trim grasp
- Script `reach_pull.py`, unchanged, same solver and settings (10 mm stroke, IK 2 mm and 1°, joint buffer 0.03 rad).
- Stance: the run's docked stance. Grasp posture: the controller's close posture, which includes the torso turn made in the orient-torso phase.
- Result: **0.40 m**, stopped by IK residual at the joint buffer. The controller achieved about 0.51 m.
- The script holds the waist fixed. The controller sweeps the torso during the withdraw. With the controller's sweep (completed over the full pull) and its 0.012 rad joint buffer, the script reaches **0.51 m** with no further change. Lift, drift and wrist pitch are not needed for this result.
- Sanity: the script on the recorded long-trim record returns 0.11 m, matching `REACH_PULL_KINEMATIC`.

The S13 gap is therefore a waist-use difference in the script, not a grasp or stance-geometry problem.

## Long trim (S01): the same controller settings do not extend it
- Torso sweep with the 0.012 rad buffer: 0.12–0.13 m (script, 0.36 m and 0.865 m requests).
- Base step-back with the script (same posture re-solved from the shifted base):
  - −0.05 m: pull 0.165 m (no sweep) and 0.18 m (sweep).
  - −0.10 m and beyond: grasp IK fails (25 mm and 63 mm residual).
- The controller planner cannot be evaluated for S01 here. The part2 pose at S01 is not in the records. A pose derived from the reach target and candidate 13 fails the planner's own open-hand collision check at 0.10 m for every stance tried.
- A short-trim posture with the target raised to the S01 row height fails grasp IK (34 mm residual). The row-height and stance effects are not separated.

## Whole-body step-back for long-trim extraction
**Not supported.** The step-back helps by about 0.05 m (0.12 to 0.18 m) and the grasp fails at 0.10 m in this solver. The torso sweep and buffer that explain the S13 result do not move the long trim. No tested variant gets near the 0.865 m full pull. The controller planner's S01 result is inconclusive, so this verdict rests on the script.

## Limits
- Kinematic only. No balance, contact or part model.
- Planner acceptance failures are the controller's checks, not measured physical limits.
- The run's exit check reports cleared False. The 0.51 m figure is the controller's planned and reported withdraw.
- The earlier first commit on this file had invalid long-trim planner rows (an S13-derived pose translated to S01) and a coordinate label. Both are removed in this revision.
