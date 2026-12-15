# Pillar trim (part3) extraction: feasibility, questions 1-2 (simulation only)

Branch `dev/pillar` from `main` (cef65812). Geometry, static physics and kinematic reach only. No dynamic bench was run. Sanitized numbers only: `PILLAR_FEASIBILITY.json`. Sources: workcell `scene.json`, `motion.py`, `reach.json`, the grasp library `pinch_01/part3.json` (dev store), and the study tools in private stores.

## Decision
The end-grasp path is a **static no-go past about 0.244 m** of pull. Pillar extraction from the S25–S30 docked stance cannot be completed with the current end grasps. A near-CoM regrasp path is not yet generated, so Q3 (floating-hand dynamic bench) is **not run**.

## 1. Geometry and physics
- Pillar: 0.494 (X, into rack) x 0.244 (Y) x 0.071 m (Z); mass 0.459 kg (weight 4.50 N); CoM 0.21 m from the grasp candidates.
- Slot (`insert`): 0.824 x 0.275 x 0.080 m. Vertical lift room **8.7 mm**; side room 31.4 mm total.
- Full extraction distance, `motion.py` (`size[0] + 0.0585`): **0.553 m**. This is a planner-side formula, not a reach limit. The formula is applied only to sling (`hang`) slots, so the insert-mode default pull is 0.085 m.
- Tipping point: the CoM crosses the shelf front plane (x = 0, shelf geom spans 0–0.824 m) after **0.244 m** of pull.
- Library: 6 experimental candidates in two families (113-1 thumb+middle, 357-0 thumb+index), all at the same end about 0.21 m from the CoM. Status: diagnostic draws only; `validated` false, `bench_full` false, `bench_short` true, adverse pass false, no holdout.
- Static LP, once shelf support ends:
  - Gate friction profile (mu_s 1.7, mu_t 0.015, `lp.py`): zero residual, but only with a minimum total normal force of **123 N** (113 family) or **162 N** (357 family).
  - Material friction (0.65): no zero-residual solution. Residual **0.33 N·m** (113) and **0.66 N·m** (357), against a gravity moment of about 0.95 N·m.
- Hand force bound (optimistic): the Dex3 joint actuator limits (thumb_0 2.45 N·m; other joints 1.4 N·m) give at most about **78 N** of summed pad normal force for the 357 grasp. That is roughly half the 162 N required. The bound ignores force direction and coupling, so the real capacity is lower.

## 2. Kinematic reach (check_reach solver, empty rack, recorded docked stance, closed finger posture)
- 357 family: grasp IK solves at all six slots (residual ≤ 0.2 mm), with no closed-hand collision at the grasp.
- Planted pull, 357 family:
  - Rows 5 (S25–S27): **0.462 m**, stopped by IK residual.
  - Rows 6 (S28–S30): **0.231 m**, stopped by self-collision (right hip roll / right middle finger).
  - Full extraction is 0.553 m, so the stroke falls short in both rows.
- 113 family: grasp IK failed from 12 seeds (the recorded qpos plus 11 recorded arm rows) at S25 and S28. This is "IK failed from recorded-approach seeds", not proof of unreachability.
- Frame check: with the candidate's `open` and `close` finger joints set by name, the pad geometry lies 8–16 mm from the contact points. The earlier shelf-collision claim came from the generic finger posture and is withdrawn.

## Discrepancy to note
The library records positive sampled rack clearance (2–5 mm). The closed-posture check in the station model now shows no collision for the 357 family. The two agree at the grasp.

## Not done / next steps
- A near-CoM regrasp candidate set is not generated. `grasp_pinch.py` builds grasps at near-mouth sections, and the REGION hook only changes the surface sampling window. A new target set is needed, followed by the cheap checks: min-squeeze LP, open and closed clearance, finger overhang at d1, and remaining-pull reach from the regrasp pose.
- No dynamic bench, pre-registration or sims were run.
