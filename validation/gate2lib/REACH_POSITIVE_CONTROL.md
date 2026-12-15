# Positive control for the planted pull reach (S13 short trim vs S01–S12 long trim)

Simulation only. Kinematic checks of the right arm. No dynamics, no part contact, no robot command. Data: `REACH_POSITIVE_CONTROL.json`.

## Question
`REACH_PULL_KINEMATIC.md` reports the long trim (part2) pullable only 0.11–0.12 m from the recorded docked stance. The controller withdrew the short trim (part1) about 0.51 m at S13 with planted feet. Is the reach script wrong, or is the long-trim limit real?

## Positive control (same script, same solver, S13 short-trim grasp)
- Script: the reach-pull script used for `REACH_PULL_KINEMATIC`, run unchanged. Stroke step 10 mm, IK residual ≤ 2 mm and ≤ 1°, joint buffer 0.03 rad.
- Stance: the run's docked stance. Grasp posture: the controller's own close posture, which includes the torso turn made in the orient-torso phase.
- Result: **max planted pull 0.40 m**, stopped by IK residual at the 0.03 rad joint buffer. Grasp residual 0.0 mm.
- The controller achieved about 0.51 m. The script under-reports by about 0.11 m.
- Sanity: the same script on the recorded long-trim S01 record returns 0.11 m, matching `REACH_PULL_KINEMATIC`. The harness reproduces the earlier number.

Two things the script does not reproduce:
1. The grasp is not reachable from the recorded stance with the torso unturned (IK residual 234 mm). The controller's grasp needs a torso turn of about 0.85 rad yaw.
2. The stance differs. The run's docked base is about 0.16 m further from the rack than the `reach.json` stance, which the controller builds from its observe step.

## What the controller does differently (trimstack/motion.py, `_Arm.plan`)
Short trim (S13) is hang-mode. Long trim (S01–S12) is insert-mode. The controller uses different withdraw logic for them.

Controller parameters for the S13 withdraw (hang mode, full pull): a 14 mm lift with a wrist pitch ramp, a constant −0.05 rad wrist pitch, a 6 mm lateral drift, a 0.012 rad joint buffer, and a torso sweep from the grasp turn to the exit posture during long pulls.

## Results
| Case | Max planted pull |
|---|---|
| Script, controller grasp posture (positive control) | 0.40 m (IK residual, buffer 0.03) |
| Script + controller lift, drift, pitch, buffer 0.012, torso sweep | 0.44 m |
| Controller planner, S13, planned pull 0.510 m | ok; scan max pass 0.52 m (fails 0.32–0.48, its clearance check) |
| Controller planner, S01 long trim, dock stance | 0.14 m (fails at 0.16, "discontinuous withdraw") |
| Controller planner, S01 with 0.12 m base step-back | 0.24 m (fails at 0.26, "wrist IK") |
| Controller planner, S01 with S13-style torso turn | grasp IK fails (no pull possible) |

The torso sweep alone changes the script result very little (0.40 → 0.42 m with buffer 0.03). Lift, drift and pitch together with the 0.012 buffer reach 0.44 m. About 0.08 m of the gap to the controller planner's 0.52 m remains unexplained. The link-origin target variant collides at the first lift in this model convention and is inconclusive.

## Interpretation
- The script is pessimistic at S13 by about 0.1 m. Its missing ingredients are the torso turn, the stance, and the controller's withdraw parameters. It does not explain the whole gap.
- The 0.11–0.12 m long-trim figure is consistent with the controller planner (0.14 m). The script is not the cause of the long-trim limit.
- The long-trim limit comes from the insert-slot geometry. The torso turn that helps at S13 cannot be used there (grasp IK fails). The planner's own checks stop the pull at 0.14 m.

## Whole-body step-back for long-trim extraction
**Partly supported, not sufficient.** Shifting the base about 0.12 m away from the rack is the largest lever found for the long trim. It raises the controller planner's stroke from 0.14 to 0.24 m. No tested variant reaches the 0.865 m full pull. The step-back is therefore a partial lever only. The statement that a step-back is needed to reach full extraction is not established by these runs.

Note on `REACH_PULL_KINEMATIC.md`: its statement that a −0.1 m base step-back makes the grasp unreachable at every slot is contradicted here. The controller planner solves the grasp with the step-back, so that result is a solver artifact of the check_reach search.

## Limits
- Kinematic only. No balance, contact or part model.
- The S01 part pose was approximated from the S13 estimate, translated to the S01 slot centre.
- The planner's failure reasons ("discontinuous withdraw", "insufficient predicted clearance", "wrist IK") are its own acceptance checks, not measured physical limits.
- The run's exit check reports cleared False. The 0.51 m figure is the controller's planned and reported withdraw, not a verified clearance.
